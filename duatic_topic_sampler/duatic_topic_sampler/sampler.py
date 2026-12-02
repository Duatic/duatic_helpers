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
# How long a joint state subscription listens before a read may call the joints complete: long
# enough to hear every publisher of 5 Hz or more.
JOINT_STATES_SETTLE_S = 0.2


class _Sampled:
    """One topic: its subscription, the newest message read so far, and a lock for reading."""

    def __init__(self, subscription, depth: int):
        self.subscription = subscription
        self.depth = depth
        self.subscribed_at = time.monotonic()
        self.last = None
        self.lock = threading.Lock()

    def take_all(self) -> list:
        """Every message queued since the last take, oldest first."""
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
        return taken


class TopicSampler:
    """Reads topics on demand through subscriptions on a node of its own that no executor spins.

    A topic is subscribed on its first read and stays subscribed until release(). Reads are safe
    from several threads; reads of one topic take turns.
    """

    def __init__(self, name: str, context=None, namespace: str = ""):
        self._name = name
        self._context = context
        self._namespace = namespace
        self._node = None
        self._lock = threading.Lock()
        self._topics: dict = {}
        # topic -> joint name -> position, see latest_joints()
        self._joints: dict = {}

    def latest(
        self,
        msg_type,
        topic: str,
        fresh: bool = True,
        timeout: float = 1.0,
        depth: int = 1,
        qos=None,
    ):
        """The newest message on the topic, or None if none arrives within the timeout.

        fresh: only a message that arrives after this call, so never one that was already
        waiting. Otherwise the newest one known, waiting only while there is none.
        """
        sampled = self._sampled(msg_type, topic, depth, qos)
        with sampled.lock:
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

    def subscribe(self, msg_type, topic: str, depth: int = 1, qos=None) -> None:
        """Subscribe now rather than on the first read, so the first read finds it connected."""
        self._sampled(msg_type, topic, depth, qos)

    def subscribe_joints(
        self, topic: str = "/joint_states", depth: int = JOINT_STATES_DEPTH
    ) -> None:
        """subscribe() for latest_joints(), with the queue it reads with."""
        from sensor_msgs.msg import JointState

        self._sampled(JointState, topic, depth, None)

    def messages(self, msg_type, topic: str, depth: int = 10, qos=None) -> list:
        """Every message since the last read of the topic, oldest first, at most depth of them."""
        sampled = self._sampled(msg_type, topic, depth, qos)
        with sampled.lock:
            return sampled.take_all()

    def latest_joints(
        self,
        topic: str = "/joint_states",
        required=None,
        timeout: float = 1.0,
        depth: int = JOINT_STATES_DEPTH,
        settle: float = JOINT_STATES_SETTLE_S,
    ) -> dict:
        """The newest position of every joint heard on the topic, as {name: position}.

        A joint state topic often has several publishers, each with only its own joints, so the
        positions are merged across messages. The read waits until every joint in required has
        arrived after this call. Without required it waits for any message, and on a subscription
        younger than settle also until settle has passed, so a slower publisher has been heard
        too. Joints not in a fresh message keep their last known position. depth must hold a
        message of every publisher. Raises TimeoutError naming what did not arrive.
        """
        from sensor_msgs.msg import JointState

        sampled = self._sampled(JointState, topic, depth, None)
        with sampled.lock:
            known = self._joints.setdefault(topic, {})
            for msg in sampled.take_all():
                _merge(known, msg)
            needed = set(required or ())
            fresh: set = set()
            deadline = time.monotonic() + timeout
            while True:
                for msg in sampled.take_all():
                    fresh.update(_merge(known, msg))
                now = time.monotonic()
                settled = now - sampled.subscribed_at >= settle
                if (needed and needed <= fresh) or (not needed and fresh and settled):
                    return dict(known)
                if now >= deadline:
                    if not needed and fresh:
                        return dict(known)
                    missing = ", ".join(sorted(needed - fresh)) if needed else "any joint"
                    raise TimeoutError(f"No {topic} within {timeout:.1f} s for {missing}")
                time.sleep(POLL_S)

    def known_joints(self, topic: str = "/joint_states") -> dict:
        """The joints latest_joints() has heard on the topic, with what is queued now, without waiting."""
        with self._lock:
            sampled = self._topics.get(topic)
        known = self._joints.setdefault(topic, {})
        if sampled is not None:
            with sampled.lock:
                for msg in sampled.take_all():
                    _merge(known, msg)
        return dict(known)

    def release(self) -> None:
        """Unsubscribe from every topic and forget what was read. The next read subscribes again."""
        with self._lock:
            topics, self._topics = self._topics, {}
            self._joints = {}
            for sampled in topics.values():
                with sampled.lock:
                    self._node.destroy_subscription(sampled.subscription)

    def destroy(self) -> None:
        """release(), and the node goes too."""
        self.release()
        with self._lock:
            if self._node is not None:
                self._node.destroy_node()
                self._node = None

    def _sampled(self, msg_type, topic: str, depth: int, qos) -> _Sampled:
        if qos is not None:
            depth = qos.depth
        with self._lock:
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
    """Fold a joint state message into known, returning the joints it carried a position for."""
    names = list(msg.name[: len(msg.position)])
    for name, position in zip(names, msg.position):
        known[name] = position
    return names
