# Copyright 2026 Duatic AG
#
# Redistribution and use in source and binary forms, with or without modification, are permitted provided that
# the following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice, this list of conditions, and
#    the following disclaimer.
#
# 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions, and
#    the following disclaimer in the documentation and/or other materials provided with the distribution.
#
# 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or
#    promote products derived from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED
# WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
# PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
# ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
# TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
# HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
# NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Topics read on demand: the newest message when it is asked for, not a callback per message.

A subscription that no executor spins still receives. The middleware keeps the newest messages in
its own thread, and nothing runs in Python until a read takes them. For a topic at the controller
rate that is the difference between a few percent of a core and half of one. Use a callback where
every message matters instead, such as TF or events, since a read only sees what is still queued.
"""

import threading
import time

import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

# How often a read that waits for a new message looks again.
POLL_S = 0.001
# Messages kept per joint state topic: half a second at 1 kHz, so a slow publisher's joints are
# still queued when a fast one floods the topic between two reads.
JOINT_STATES_DEPTH = 500
# How long a joint state subscription listens from its first message before a read may call the
# joints complete: long enough to hear every publisher of 5 Hz or more.
JOINT_STATES_SETTLE_S = 0.2
# How long a read without required joints waits for a joint while others arrive, before it takes
# that joint's publisher to have stopped: two and a half periods of a 5 Hz publisher.
JOINT_STATES_QUIET_S = 0.5


class _Sampled:
    """One topic: its subscription, the newest message read so far, and a lock for reading.

    :ivar released: Set under lock once the subscription is destroyed, so a reader that got this
        topic before that looks it up again instead of taking from a destroyed subscription.
    :ivar first_at: When the first message arrived, on time.monotonic(), or None before that.
    """

    def __init__(self, subscription, depth: int):
        self.subscription = subscription
        self.depth = depth
        self.first_at = None
        self.last = None
        self.released = False
        self.lock = threading.Lock()

    def take_all(self) -> list:
        """Take every message queued since the last take.

        :returns: The messages, oldest first.
        """
        taken = []
        sub = self.subscription
        # Bounded, so a topic faster than this loop cannot keep it going forever.
        for _ in range(4 * self.depth):
            with sub.handle:
                message = sub.handle.take_message(sub.msg_type, False)
            if message is None:
                break
            taken.append(message[0])
        if taken:
            self.last = taken[-1]
            if self.first_at is None:
                self.first_at = time.monotonic()
        return taken


class TopicSampler:
    """Reads topics on demand through subscriptions on a node of its own that no executor spins.

    A topic is subscribed on its first read and stays subscribed until release(). Reads are safe
    from several threads; reads of one topic take turns. After destroy() every read raises.

    The node is created without the process's global arguments, so remaps given to the process
    (``-r /joint_states:=...``) do not apply to it: name the topic as it is in the graph. Without
    a qos, a topic is subscribed best effort and volatile, so a latched message published before
    the subscription is not received. The first read of a topic decides its qos; a later read
    with a different one keeps the existing subscription, unless it needs a longer queue.
    """

    def __init__(self, name: str, context=None, namespace: str = ""):
        self._name = name
        self._context = context
        self._namespace = namespace
        self._node = None
        self._destroyed = False
        self._lock = threading.Lock()
        self._topics: dict = {}
        # topic -> joint name -> position, see latest_joints()
        self._joints: dict = {}
        # topic -> joints whose publisher stopped, not waited for until they are heard again
        self._quiet: dict = {}

    def latest(
        self,
        msg_type,
        topic: str,
        fresh: bool = True,
        timeout: float = 1.0,
        depth: int = 1,
        qos=None,
    ):
        """Read the newest message on the topic.

        :param msg_type: The topic's message type.
        :param topic: The topic name as it is in the graph.
        :param fresh: Only a message that arrives after this call, so never one that was already
            waiting. Otherwise the newest one known, waiting only while there is none.
        :param timeout: How long to wait for a message, in seconds.
        :param depth: How many messages the subscription queues.
        :param qos: The subscription's QoS, which overrides depth. Best effort when None.
        :returns: The message, or None if none arrives within the timeout.
        :raises RuntimeError: After destroy().
        """

        def read(sampled):
            sampled.take_all()
            if not fresh and sampled.last is not None:
                return sampled.last
            deadline = time.monotonic() + timeout
            while True:
                if sampled.take_all():
                    return sampled.last
                if time.monotonic() >= deadline:
                    return None
                time.sleep(POLL_S)

        return self._read(msg_type, topic, depth, qos, read)

    def subscribe(self, msg_type, topic: str, depth: int = 1, qos=None) -> None:
        """Subscribe now rather than on the first read, so the first read finds it connected.

        :param msg_type: The topic's message type.
        :param topic: The topic name as it is in the graph.
        :param depth: How many messages the subscription queues.
        :param qos: The subscription's QoS, which overrides depth. Best effort when None.
        :raises RuntimeError: After destroy().
        """
        self._sampled(msg_type, topic, depth, qos)

    def subscribe_joints(
        self, topic: str = "/joint_states", depth: int = JOINT_STATES_DEPTH
    ) -> None:
        """Subscribe for latest_joints() now, with the queue it reads with.

        :param topic: The joint state topic.
        :param depth: How many messages the subscription queues.
        :raises RuntimeError: After destroy().
        """
        from sensor_msgs.msg import JointState

        self._sampled(JointState, topic, depth, None)

    def messages(self, msg_type, topic: str, depth: int = 10, qos=None) -> list:
        """Read every message since the last read of the topic, without waiting.

        :param msg_type: The topic's message type.
        :param topic: The topic name as it is in the graph.
        :param depth: How many messages the subscription queues, the most one read returns.
        :param qos: The subscription's QoS, which overrides depth. Best effort when None.
        :returns: The messages, oldest first.
        :raises RuntimeError: After destroy().
        """
        return self._read(msg_type, topic, depth, qos, _Sampled.take_all)

    def latest_joints(
        self,
        topic: str = "/joint_states",
        required=None,
        timeout: float = 1.0,
        depth: int = JOINT_STATES_DEPTH,
        settle: float = JOINT_STATES_SETTLE_S,
        quiet: float = JOINT_STATES_QUIET_S,
    ) -> dict:
        """Read the newest position of every joint heard on the topic.

        A joint state topic often has several publishers, each with only its own joints, so the
        positions are merged across messages. The read waits until every joint in required has
        arrived after this call. Without required it waits until the subscription has listened
        for settle since its first message, so a slower publisher has been heard too, and then
        until every joint heard so far has arrived after this call. A joint that has not arrived
        within quiet while others did is taken to have lost its publisher: the read returns
        without it, and later reads do not wait for it until it is heard again.

        :param topic: The joint state topic.
        :param required: Joint names the read waits for. None waits for every joint heard.
        :param timeout: How long to wait, in seconds.
        :param depth: How many messages the subscription queues. It must hold a message of every
            publisher between two reads, or a fast publisher pushes out a slow one's.
        :param settle: How long a new subscription listens from its first message before a read
            without required calls the joints complete, in seconds.
        :param quiet: How long a read without required waits for a joint while others arrive, in
            seconds.
        :returns: {name: position} of every joint heard, those in no fresh message with their
            last known position.
        :raises TimeoutError: When a joint the read waits for does not arrive, naming it.
        :raises RuntimeError: After destroy().
        """
        from sensor_msgs.msg import JointState

        def read(sampled):
            known = self._joints.setdefault(topic, {})
            silent = self._quiet.setdefault(topic, set())
            for msg in sampled.take_all():
                silent.difference_update(_merge(known, msg))
            fresh: set = set()
            started = time.monotonic()
            deadline = started + timeout
            while True:
                for msg in sampled.take_all():
                    arrived = _merge(known, msg)
                    fresh.update(arrived)
                    silent.difference_update(arrived)
                now = time.monotonic()
                if required:
                    needed = set(required)
                elif sampled.first_at is not None and now - sampled.first_at >= settle:
                    needed = set(known) - silent
                else:
                    needed = None
                if needed is not None and needed <= fresh:
                    return dict(known)
                if not required and needed is not None and fresh and now - started >= quiet:
                    silent.update(needed - fresh)
                    return dict(known)
                if now >= deadline:
                    # Still settling: what arrived is all there is to go on.
                    if needed is None and fresh:
                        return dict(known)
                    stale = sorted((needed or set()) - fresh) or ["any joint"]
                    raise TimeoutError(f"No {topic} within {timeout:.1f} s for {', '.join(stale)}")
                time.sleep(POLL_S)

        return self._read(JointState, topic, depth, None, read)

    def known_joints(self, topic: str = "/joint_states") -> dict:
        """Read the joints latest_joints() has heard on the topic, with what is queued now.

        It does not wait and does not subscribe.

        :param topic: The joint state topic.
        :returns: {name: position} of every joint heard, empty when none was.
        """
        with self._lock:
            sampled = self._topics.get(topic)
        known = self._joints.setdefault(topic, {})
        silent = self._quiet.setdefault(topic, set())
        if sampled is not None:
            with sampled.lock:
                if not sampled.released:
                    for msg in sampled.take_all():
                        silent.difference_update(_merge(known, msg))
        return dict(known)

    def release(self) -> None:
        """Unsubscribe from every topic and forget what was read. The next read subscribes again."""
        with self._lock:
            topics, self._topics = self._topics, {}
            self._joints = {}
            self._quiet = {}
            for sampled in topics.values():
                with sampled.lock:
                    self._node.destroy_subscription(sampled.subscription)
                    sampled.released = True

    def destroy(self) -> None:
        """release(), and the node goes too. Every read afterwards raises RuntimeError."""
        self.release()
        with self._lock:
            self._destroyed = True
            if self._node is not None:
                self._node.destroy_node()
                self._node = None

    def _read(self, msg_type, topic: str, depth: int, qos, read):
        """Run read on the topic's _Sampled under its lock, looking it up again if it was released.

        :returns: What read returns.
        :raises RuntimeError: After destroy().
        """
        while True:
            sampled = self._sampled(msg_type, topic, depth, qos)
            with sampled.lock:
                if not sampled.released:
                    return read(sampled)

    def _sampled(self, msg_type, topic: str, depth: int, qos) -> _Sampled:
        """Look up the topic's subscription, creating the node and the subscription as needed.

        :returns: The topic's _Sampled.
        :raises ValueError: When the topic is read as another type already.
        :raises RuntimeError: After destroy().
        """
        if qos is not None:
            depth = qos.depth
        with self._lock:
            if self._destroyed:
                raise RuntimeError(f"TopicSampler '{self._name}' is destroyed")
            sampled = self._topics.get(topic)
            if sampled is not None:
                if sampled.subscription.msg_type is not msg_type:
                    raise ValueError(
                        f"{topic} is read as {sampled.subscription.msg_type.__name__} already"
                    )
                if sampled.depth >= depth:
                    return sampled
                # A read that needs more queued messages than an earlier one subscribes again: with
                # too short a queue, one publisher's messages push out another's.
                with sampled.lock:
                    self._node.destroy_subscription(sampled.subscription)
                    sampled.released = True
                del self._topics[topic]
            if self._node is None:
                # Without the process's global arguments: a global __node remap would give this
                # node the name of the process's own.
                self._node = rclpy.create_node(
                    self._name,
                    namespace=self._namespace,
                    context=self._context,
                    use_global_arguments=False,
                    enable_rosout=False,
                    start_parameter_services=False,
                )
            if qos is None:
                # Best effort matches every publisher, reliable or not.
                qos = QoSProfile(
                    history=HistoryPolicy.KEEP_LAST,
                    depth=depth,
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                    durability=DurabilityPolicy.VOLATILE,
                )
            subscription = self._node.create_subscription(msg_type, topic, lambda _msg: None, qos)
            sampled = _Sampled(subscription, qos.depth)
            self._topics[topic] = sampled
            return sampled


def _merge(known: dict, msg) -> list:
    """Fold a joint state message into known.

    :param known: {name: position}, updated in place.
    :param msg: A sensor_msgs/JointState.
    :returns: The names of the joints it carried a position for.
    """
    names = list(msg.name[: len(msg.position)])
    for name, position in zip(names, msg.position):
        known[name] = position
    return names
