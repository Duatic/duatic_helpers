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

"""TopicSampler against real rclpy subscriptions, kept off the network."""

import os
import threading
import time

import pytest
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from duatic_topic_sampler import TopicSampler

os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "OFF"


@pytest.fixture
def ros():
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node("test_topic_sampler_pub", context=context)
    sampler = TopicSampler("test_topic_sampler", context=context)
    yield node, sampler
    sampler.destroy()
    node.destroy_node()
    rclpy.shutdown(context=context)


def _connected(pub, sampler, msg_type, topic):
    """Subscribes the sampler and waits until the publisher sees it."""
    sampler.latest(msg_type, topic, timeout=0.0)
    deadline = time.monotonic() + 5.0
    while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        time.sleep(0.01)
    assert pub.get_subscription_count() > 0


def _publish_later(pub, msg, delay=0.1):
    timer = threading.Timer(delay, lambda: pub.publish(msg))
    timer.start()
    return timer


def test_a_fresh_read_skips_what_was_waiting(ros):
    node, sampler = ros
    pub = node.create_publisher(String, "/sampled", 10)
    _connected(pub, sampler, String, "/sampled")
    pub.publish(String(data="old"))
    time.sleep(0.1)
    _publish_later(pub, String(data="new"))
    assert sampler.latest(String, "/sampled").data == "new"


def test_a_read_that_need_not_be_fresh_takes_the_newest_waiting(ros):
    node, sampler = ros
    pub = node.create_publisher(String, "/sampled", 10)
    _connected(pub, sampler, String, "/sampled")
    for data in ("a", "b", "c"):
        pub.publish(String(data=data))
    time.sleep(0.1)
    assert sampler.latest(String, "/sampled", fresh=False).data == "c"
    assert sampler.latest(String, "/sampled", fresh=False).data == "c"


def test_nothing_within_the_timeout_reads_none(ros):
    _node, sampler = ros
    started = time.monotonic()
    assert sampler.latest(String, "/silent", timeout=0.2) is None
    assert time.monotonic() - started >= 0.2


def test_messages_are_everything_since_the_last_read(ros):
    node, sampler = ros
    pub = node.create_publisher(String, "/sampled", 10)
    sampler.messages(String, "/sampled", depth=10)
    deadline = time.monotonic() + 5.0
    while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        time.sleep(0.01)
    for i in range(5):
        pub.publish(String(data=str(i)))
    time.sleep(0.1)
    assert [m.data for m in sampler.messages(String, "/sampled", depth=10)] == [
        "0",
        "1",
        "2",
        "3",
        "4",
    ]
    assert sampler.messages(String, "/sampled", depth=10) == []


def _joints(names, positions):
    return JointState(name=names, position=positions)


def test_joints_are_merged_across_publishers(ros):
    node, sampler = ros
    arm = node.create_publisher(JointState, "/joint_states", 10)
    head = node.create_publisher(JointState, "/joint_states", 10)
    _connected(arm, sampler, JointState, "/joint_states")
    stop = threading.Event()

    def publish():
        while not stop.is_set():
            arm.publish(_joints(["elbow", "wrist"], [1.0, 2.0]))
            head.publish(_joints(["head_pitch"], [0.5]))
            time.sleep(0.005)

    thread = threading.Thread(target=publish)
    thread.start()
    try:
        joints = sampler.latest_joints(required=["elbow", "head_pitch"])
    finally:
        stop.set()
        thread.join()
    assert joints == {"elbow": 1.0, "wrist": 2.0, "head_pitch": 0.5}


def test_a_first_read_also_hears_a_slower_publisher(ros):
    node, sampler = ros
    arm = node.create_publisher(JointState, "/joint_states", 10)
    head = node.create_publisher(JointState, "/joint_states", 10)
    stop = threading.Event()

    def publish():
        n = 0
        while not stop.is_set():
            arm.publish(_joints(["elbow"], [1.0]))
            if n % 50 == 0:
                head.publish(_joints(["head_pitch"], [0.5]))
            n += 1
            time.sleep(0.001)

    thread = threading.Thread(target=publish)
    thread.start()
    try:
        sampler.subscribe_joints()
        joints = sampler.latest_joints()
    finally:
        stop.set()
        thread.join()
    assert joints == {"elbow": 1.0, "head_pitch": 0.5}


def test_a_required_joint_that_does_not_arrive_is_named(ros):
    node, sampler = ros
    pub = node.create_publisher(JointState, "/joint_states", 10)
    _connected(pub, sampler, JointState, "/joint_states")
    _publish_later(pub, _joints(["elbow"], [1.0]), 0.05)
    with pytest.raises(TimeoutError, match="head_pitch"):
        sampler.latest_joints(required=["elbow", "head_pitch"], timeout=0.3)
    assert sampler.known_joints() == {"elbow": 1.0}


def test_release_unsubscribes(ros):
    node, sampler = ros
    pub = node.create_publisher(String, "/sampled", 10)
    _connected(pub, sampler, String, "/sampled")
    sampler.release()
    deadline = time.monotonic() + 5.0
    while pub.get_subscription_count() > 0 and time.monotonic() < deadline:
        time.sleep(0.01)
    assert pub.get_subscription_count() == 0


def test_a_read_that_needs_a_longer_queue_subscribes_again(ros):
    node, sampler = ros
    pub = node.create_publisher(String, "/sampled", 10)
    _connected(pub, sampler, String, "/sampled")
    sampler.messages(String, "/sampled", depth=10)
    deadline = time.monotonic() + 5.0
    while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        time.sleep(0.01)
    for i in range(5):
        pub.publish(String(data=str(i)))
    time.sleep(0.1)
    assert len(sampler.messages(String, "/sampled", depth=10)) == 5


def test_a_topic_keeps_its_type(ros):
    _node, sampler = ros
    sampler.latest(String, "/sampled", timeout=0.0)
    with pytest.raises(ValueError):
        sampler.latest(JointState, "/sampled", timeout=0.0)


def test_a_destroyed_sampler_refuses_to_read(ros):
    _node, sampler = ros
    sampler.latest(String, "/sampled", timeout=0.0)
    sampler.destroy()
    with pytest.raises(RuntimeError, match="destroyed"):
        sampler.latest(String, "/sampled", timeout=0.0)
    assert sampler._node is None


def test_a_read_racing_a_release_subscribes_again(ros, monkeypatch):
    _node, sampler = ros
    real = sampler._sampled
    raced = []

    def released_meanwhile(*args):
        sampled = real(*args)
        if not raced:
            raced.append(sampled)
            sampler.release()
        return sampled

    monkeypatch.setattr(sampler, "_sampled", released_meanwhile)
    assert sampler.latest(String, "/sampled", timeout=0.0) is None
    assert raced[0].released


def _publish_until(stop, rates):
    """Publishes each (publisher, names, period, first) at its period from first seconds on, with
    the publish time as every position."""

    def run():
        started = time.monotonic()
        due = [started + rate[3] for rate in rates]
        while not stop.is_set():
            now = time.monotonic()
            for i, (pub, names, period, _first) in enumerate(rates):
                if now >= due[i]:
                    try:
                        pub.publish(_joints(names, [now] * len(names)))
                        due[i] = now + period
                    except Exception:
                        # Destroyed by the test: that publisher goes quiet.
                        due[i] = float("inf")
            time.sleep(0.0005)

    thread = threading.Thread(target=run)
    thread.start()
    return thread


def test_without_required_a_slow_publisher_pushed_out_of_the_queue_is_waited_for(ros):
    node, sampler = ros
    arm = node.create_publisher(JointState, "/joint_states", 10)
    gripper = node.create_publisher(JointState, "/joint_states", 10)
    stop = threading.Event()
    thread = _publish_until(stop, [(arm, ["elbow"], 0.001, 0.0), (gripper, ["finger"], 0.1, 0.0)])
    try:
        sampler.latest_joints(depth=20)
        # Out of step with the gripper, so its next message is not due just as the read asks.
        time.sleep(0.55)
        asked = time.monotonic()
        joints = sampler.latest_joints(depth=20)
    finally:
        stop.set()
        thread.join()
    assert joints["finger"] >= asked
    assert joints["elbow"] >= asked


def test_settling_counts_from_the_first_message(ros):
    node, sampler = ros
    arm = node.create_publisher(JointState, "/joint_states", 10)
    head = node.create_publisher(JointState, "/joint_states", 10)
    sampler.subscribe_joints()
    time.sleep(0.3)
    stop = threading.Event()
    thread = _publish_until(stop, [(arm, ["elbow"], 0.001, 0.0), (head, ["head_pitch"], 0.1, 0.05)])
    try:
        joints = sampler.latest_joints()
    finally:
        stop.set()
        thread.join()
    assert set(joints) == {"elbow", "head_pitch"}


def test_a_joint_whose_publisher_stopped_is_waited_for_once_without_required(ros):
    node, sampler = ros
    arm = node.create_publisher(JointState, "/joint_states", 10)
    head = node.create_publisher(JointState, "/joint_states", 10)
    stop = threading.Event()
    thread = _publish_until(stop, [(arm, ["elbow"], 0.001, 0.0), (head, ["head_pitch"], 0.05, 0.0)])
    try:
        sampler.latest_joints()
        node.destroy_publisher(head)
        time.sleep(0.1)
        started = time.monotonic()
        joints = sampler.latest_joints(timeout=2.0, quiet=0.3)
        first = time.monotonic() - started
        started = time.monotonic()
        again = sampler.latest_joints(timeout=2.0, quiet=0.3)
        second = time.monotonic() - started
    finally:
        stop.set()
        thread.join()
    assert set(joints) == set(again) == {"elbow", "head_pitch"}, "the last position stays known"
    assert 0.3 <= first < 1.0
    assert second < 0.1


def test_a_joint_heard_again_is_waited_for_again(ros):
    node, sampler = ros
    arm = node.create_publisher(JointState, "/joint_states", 10)
    head = node.create_publisher(JointState, "/joint_states", 10)
    stop = threading.Event()
    threads = [
        _publish_until(stop, [(arm, ["elbow"], 0.001, 0.0), (head, ["head_pitch"], 0.05, 0.0)])
    ]
    try:
        sampler.latest_joints()
        node.destroy_publisher(head)
        time.sleep(0.1)
        sampler.latest_joints(quiet=0.3)
        back = node.create_publisher(JointState, "/joint_states", 10)
        threads.append(_publish_until(stop, [(back, ["head_pitch"], 0.05, 0.0)]))
        time.sleep(0.5)
        asked = time.monotonic()
        joints = sampler.latest_joints(timeout=2.0)
    finally:
        stop.set()
        for thread in threads:
            thread.join()
    assert joints["head_pitch"] >= asked


def test_a_required_joint_whose_publisher_stopped_is_still_named(ros):
    node, sampler = ros
    arm = node.create_publisher(JointState, "/joint_states", 10)
    head = node.create_publisher(JointState, "/joint_states", 10)
    stop = threading.Event()
    thread = _publish_until(stop, [(arm, ["elbow"], 0.001, 0.0), (head, ["head_pitch"], 0.05, 0.0)])
    try:
        sampler.latest_joints()
        node.destroy_publisher(head)
        with pytest.raises(TimeoutError, match="head_pitch"):
            sampler.latest_joints(required=["elbow", "head_pitch"], timeout=0.6, quiet=0.2)
    finally:
        stop.set()
        thread.join()
