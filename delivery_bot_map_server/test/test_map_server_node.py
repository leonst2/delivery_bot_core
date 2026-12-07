import math
import os
import time

from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from delivery_bot_interfaces.msg import Heartbeat
from delivery_bot_interfaces.srv import LoadMap
from delivery_bot_map_server.map_data import MapData, save_map
from delivery_bot_map_server.map_server import MapServer


@pytest.fixture
def ros():
    os.environ['ROS_DOMAIN_ID'] = '135'
    rclpy.init()
    server = MapServer()
    client = Node('map_test_client')
    executor = SingleThreadedExecutor()
    executor.add_node(server)
    executor.add_node(client)
    yield server, client, executor
    executor.remove_node(client)
    executor.remove_node(server)
    executor.shutdown()
    client.destroy_node()
    server.destroy_node()
    rclpy.shutdown()


def spin_until(executor, condition, timeout=5):
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
    assert condition()


def test_service_swap_failure_preserves_map_and_latched_publication(ros, tmp_path):
    _, node, executor = ros
    first = tmp_path / 'first.yaml'
    second = tmp_path / 'second.yaml'
    save_map(MapData(np.array([[0, 100, -1], [100, 0, 0]], dtype=np.int8), 0.1, (2, 3, 0.7)), first)
    save_map(MapData(np.array([[100, 0, -1]], dtype=np.int8), 0.2, (-1, 1, -0.5)), second)
    client = node.create_client(LoadMap, '/load_map')
    heartbeats = []
    heartbeat_sub = node.create_subscription(Heartbeat, '/heartbeat', heartbeats.append, 10)
    spin_until(executor, client.service_is_ready)
    spin_until(executor, lambda: bool(heartbeats))
    assert heartbeats[-1].node == 'map_server'
    assert heartbeats[-1].status == Heartbeat.WARN

    def request(path):
        req = LoadMap.Request()
        req.map_path = str(path)
        future = client.call_async(req)
        spin_until(executor, future.done)
        return future.result()

    assert request(first).success
    spin_until(executor, lambda: heartbeats[-1].status == Heartbeat.OK)
    assert not request(tmp_path / 'missing.yaml').success
    received = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    subscription = node.create_subscription(OccupancyGrid, '/map', received.append, qos)
    spin_until(executor, lambda: len(received) == 1)
    assert (received[0].info.width, received[0].info.height) == (3, 2)
    assert list(received[0].data) == [0, 100, -1, 100, 0, 0]
    assert received[0].info.origin.orientation.z == pytest.approx(math.sin(0.35))
    assert request(second).success
    spin_until(executor, lambda: len(received) == 2)
    assert (received[-1].info.width, received[-1].info.height) == (3, 1)
    assert list(received[-1].data) == [100, 0, -1]
    assert subscription is not None
    assert heartbeat_sub is not None
