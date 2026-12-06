"""Live recorder node vs offline bag evaluation of the same messages: equal reports (CPU time excluded)."""

import json
import threading
import time

from builtin_interfaces.msg import Time
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from synth import in_stream_order, scenario

from delivery_bot_evaluation import events as ev
from delivery_bot_evaluation import recorder
from delivery_bot_evaluation.metrics import Params
from delivery_bot_interfaces.msg import TrackedObstacle


def stamp(ns_):
    return Time(sec=ns_ // 1_000_000_000, nanosec=ns_ % 1_000_000_000)


def quaternion(msg, yaw):
    import math
    msg.z, msg.w = math.sin(yaw / 2), math.cos(yaw / 2)


def to_msg(event: ev.Event):
    """The ROS message of a synthetic event."""
    msg = recorder.message_types()[event.topic]()
    msg.header.stamp = stamp(event.stamp)
    msg.header.frame_id = 'map'
    d = event.data
    if event.topic in (ev.TRUTH, ev.ODOM, ev.POSE):
        msg.pose.pose.position.x, msg.pose.pose.position.y = d.x, d.y
        quaternion(msg.pose.pose.orientation, d.yaw)
    elif event.topic in (ev.OBJECTS, ev.TRACKS):
        for o in d:
            t = TrackedObstacle(id=o.id, radius=o.radius)
            t.position.x, t.position.y = o.x, o.y
            msg.obstacles.append(t)
    elif event.topic == ev.PLAN:
        from geometry_msgs.msg import PoseStamped
        for x, y in d:
            p = PoseStamped()
            p.pose.position.x, p.pose.position.y = x, y
            msg.poses.append(p)
    elif event.topic == ev.STATE:
        msg.state, msg.state_name, msg.detail = d.state, d.name, d.detail
        msg.step_index, msg.replans, msg.yields = d.step_index, d.replans, d.yields
        msg.goal.header.frame_id = 'map'
        msg.goal.pose.position.x, msg.goal.pose.position.y = d.goal
    elif event.topic == ev.COLLISIONS:
        msg.robot_link, msg.other_object, msg.other_tag, msg.impulse = (d.robot_link, d.other_object, d.other_tag,
                                                                        d.impulse)
    return msg


SHIFT = 5_000_000_000  # the synthetic run starts at t = 0 with samples from -1 s; bags need positive stamps


def recording():
    """Messages in arrival order: stamp order, as a recorder subscribed to everything would get them."""
    shifted = [ev.Event(e.stamp + SHIFT, e.topic, e.data) for e in scenario(rate=25.0)]
    return [(e.topic, to_msg(e), e.stamp) for e in in_stream_order(shifted)]


def write_bag(path, messages):
    import rosbag2_py
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = recorder.message_types()
    for i, topic in enumerate(types):
        writer.create_topic(rosbag2_py.TopicMetadata(id=i, name=topic, serialization_format='cdr',
                                                     type=f'{types[topic].__module__.split(".")[0]}/msg/'
                                                          f'{types[topic].__name__}'))
    for topic, msg, t in messages:
        writer.write(topic, serialize_message(msg), t)
    del writer


def comparable(result):
    out = dict(result)
    out.pop('source')
    out['metrics'] = {k: v for k, v in result['metrics'].items() if k != 'cpu_s'}
    return out


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def test_live_and_bag_give_the_same_report(ros, tmp_path):
    messages = recording()
    write_bag(tmp_path / 'bag', messages)
    offline = recorder.evaluate_bag(str(tmp_path / 'bag'), Params())
    assert [r['outcome'] for r in offline] == ['done']

    node = recorder.Recorder(parameter_overrides=[Parameter('use_sim_time', value=True),
                                                  Parameter('output_dir', value=str(tmp_path / 'live'))])
    feeder = Node('feeder')
    latched = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    stream = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE)
    pubs = {topic: feeder.create_publisher(t, topic, latched if topic in (ev.STATE, ev.MAP) else stream)
            for topic, t in recorder.message_types().items()}
    clock = feeder.create_publisher(Clock, '/clock', 10)
    live = []
    feeder.create_subscription(String, recorder.LIVE_TOPIC, lambda m: live.append(json.loads(m.data)), 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(feeder)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        deadline = time.monotonic() + 10.0
        while node.count_publishers(ev.STATE) == 0 or feeder.count_subscribers(ev.TRUTH) == 0:
            assert time.monotonic() < deadline
            time.sleep(0.05)
        time.sleep(0.5)
        for topic, msg, t in messages:
            clock.publish(Clock(clock=stamp(t)))
            pubs[topic].publish(msg)
            time.sleep(0.0005)
        clock.publish(Clock(clock=stamp(messages[-1][2] + 2_000_000_000)))
        deadline = time.monotonic() + 15.0
        while not node.written or not live:
            assert time.monotonic() < deadline, 'no live report'
            time.sleep(0.1)
    finally:
        executor.shutdown()
        thread.join(timeout=5.0)
        node.destroy_node()
        feeder.destroy_node()

    written = json.loads(open(node.written[0]).read())
    assert written['source'] == 'live'
    assert comparable(written) == comparable(offline[0])
    assert 'runs_started' in live[-1]
