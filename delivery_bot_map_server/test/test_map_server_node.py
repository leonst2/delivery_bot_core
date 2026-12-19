import math
import os
import threading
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
import delivery_bot_map_server.map_server as map_server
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
    executor.shutdown(timeout_sec=1)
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


def test_slow_load_keeps_heartbeats_and_serializes_requests(ros, tmp_path, monkeypatch):
    server, node, executor = ros
    paths = [tmp_path / f'{index}.yaml' for index in range(3)]
    for index, path in enumerate(paths):
        save_map(MapData(np.array([[100 if index == 1 else 0]], dtype=np.int8), 0.1, (index, 0, 0)), path)
    client = node.create_client(LoadMap, '/load_map')
    heartbeats = []
    subscription = node.create_subscription(
        Heartbeat, '/heartbeat', lambda msg: heartbeats.append(time.monotonic()), 10)
    spin_until(executor, client.service_is_ready)

    def request(path):
        req = LoadMap.Request()
        req.map_path = str(path)
        return client.call_async(req)

    first = request(paths[0])
    spin_until(executor, first.done)
    assert first.result().success
    original = server._current
    started = threading.Event()
    release = threading.Event()
    real_load = map_server.load_map

    def slow_load(path):
        if path == str(paths[1]):
            started.set()
            assert release.wait(5)
        return real_load(path)

    monkeypatch.setattr(map_server, 'load_map', slow_load)
    try:
        second = request(paths[1])
        spin_until(executor, started.is_set)
        third = request(paths[2])
        start = time.monotonic()
        heartbeats.clear()
        spin_until(executor, lambda: time.monotonic() - start > 1.2)
        assert len(heartbeats) >= 3
        assert max(b - a for a, b in zip([start, *heartbeats], [*heartbeats, time.monotonic()], strict=True)) < 1.0
        assert server._current is original
        assert not second.done()
        assert not third.done()
    finally:
        release.set()
    spin_until(executor, second.done)
    spin_until(executor, third.done)
    assert second.result().success
    assert third.result().success
    assert server._current.info.origin.position.x == 2.0
    assert subscription is not None


def test_slow_startup_load_keeps_heartbeats(tmp_path, monkeypatch):
    path = tmp_path / 'map.yaml'
    save_map(MapData(np.array([[0]], dtype=np.int8), 0.1, (0, 0, 0)), path)
    started = threading.Event()
    release = threading.Event()
    real_load = map_server.load_map

    def slow_load(map_path):
        started.set()
        assert release.wait(5)
        return real_load(map_path)

    monkeypatch.setattr(map_server, 'load_map', slow_load)
    os.environ['ROS_DOMAIN_ID'] = '136'
    rclpy.init(args=['--ros-args', '-p', f'map_path:={path}'])
    server = MapServer()
    node = Node('startup_map_test_client')
    executor = SingleThreadedExecutor()
    executor.add_node(server)
    executor.add_node(node)
    heartbeats = []
    subscription = node.create_subscription(Heartbeat, '/heartbeat', heartbeats.append, 10)
    try:
        spin_until(executor, started.is_set)
        start = time.monotonic()
        spin_until(executor, lambda: time.monotonic() - start > 1.2)
        assert len(heartbeats) >= 3
        assert all(message.status == Heartbeat.WARN for message in heartbeats)
        assert server._current is None
        release.set()
        spin_until(executor, lambda: server._current is not None)
        spin_until(executor, lambda: heartbeats[-1].status == Heartbeat.OK)
        assert subscription is not None
    finally:
        release.set()
        executor.remove_node(node)
        executor.remove_node(server)
        executor.shutdown(timeout_sec=0)
        node.destroy_node()
        server.destroy_node()
        rclpy.shutdown()


def test_chunked_map_window_follows_the_robot(tmp_path):
    """delivery_bot_core#73: /load_map by name, /map is the window, /map/coarse the whole map, TF moves the window."""
    from geometry_msgs.msg import TransformStamped
    from test_chunked_map import N, RES, write_map
    from tf2_msgs.msg import TFMessage

    write_map(tmp_path / 'maps' / 'town')
    single = tmp_path / 'single.yaml'
    save_map(MapData(np.array([[0, 100]], dtype=np.int8), 0.1, (0, 0, 0)), single)
    os.environ['ROS_DOMAIN_ID'] = '137'
    rclpy.init(args=['--ros-args', '-p', f'maps_dir:={tmp_path / "maps"}', '-p', 'chunk_hysteresis:=0.4'])
    server = MapServer()
    node = Node('chunked_map_test_client')
    executor = SingleThreadedExecutor()
    executor.add_node(server)
    executor.add_node(node)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    maps, coarse = [], []
    subscriptions = [node.create_subscription(OccupancyGrid, '/map', maps.append, qos),
                     node.create_subscription(OccupancyGrid, '/map/coarse', coarse.append, qos)]
    tf = node.create_publisher(TFMessage, '/tf', 10)
    client = node.create_client(LoadMap, '/load_map')

    def request(name):
        req = LoadMap.Request()
        req.map_path = name
        future = client.call_async(req)
        spin_until(executor, future.done)
        return future.result()

    def move(x, y):
        t = TransformStamped()
        t.header.frame_id = 'map'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.rotation.w = 1.0
        tf.publish(TFMessage(transforms=[t]))

    try:
        spin_until(executor, client.service_is_ready)
        assert not request('nowhere').success
        assert request('town').success
        spin_until(executor, lambda: maps and coarse)
        # No pose yet: the window is centred on the chunk of the map origin, (0, 1) (x [-1, 1), y [-1, 1)).
        assert (maps[-1].info.width, maps[-1].info.height) == (3 * N, 3 * N)
        assert maps[-1].info.resolution == pytest.approx(RES)
        assert (maps[-1].info.origin.position.x, maps[-1].info.origin.position.y) == (-3.0, -3.0)
        assert (coarse[-1].info.width, coarse[-1].info.height) == (8, 6)
        count = len(maps)
        move(0.5, 0.5)  # same chunk
        move(1.3, 0.5)  # past the border, inside the hysteresis
        for _ in range(10):
            executor.spin_once(timeout_sec=0.05)
        assert len(maps) == count
        move(1.5, 2.5)  # chunk (1, 2)
        spin_until(executor, lambda: len(maps) > count)
        assert (maps[-1].info.origin.position.x, maps[-1].info.origin.position.y) == (-1.0, -1.0)
        assert sorted(server._chunked[0].loaded) == [(0, 2), (1, 1), (1, 2), (1, 3), (2, 2)]
        assert request(str(single)).success
        spin_until(executor, lambda: coarse[-1].info.width == 0)
        assert (maps[-1].info.width, maps[-1].info.height) == (2, 1)
        assert subscriptions
    finally:
        executor.remove_node(node)
        executor.remove_node(server)
        executor.shutdown(timeout_sec=0)
        node.destroy_node()
        server.destroy_node()
        rclpy.shutdown()


def test_zone_layer_is_published_with_the_window(tmp_path):
    """delivery_bot_sim#108: /map/zones has /map's geometry, is published right before it and moves with it."""
    from geometry_msgs.msg import TransformStamped
    from test_chunked_map import N, write_map, zone
    from tf2_msgs.msg import TFMessage

    write_map(tmp_path / 'maps' / 'zoned', zones=True)
    write_map(tmp_path / 'maps' / 'plain')
    os.environ['ROS_DOMAIN_ID'] = '138'
    rclpy.init(args=['--ros-args', '-p', f'maps_dir:={tmp_path / "maps"}', '-p', 'chunk_hysteresis:=0.4'])
    server = MapServer()
    node = Node('zone_map_test_client')
    executor = SingleThreadedExecutor()
    executor.add_node(server)
    executor.add_node(node)
    order = []  # topics in publication order
    for publisher in (server._publisher, server._zones_publisher, server._zones_coarse_publisher):
        def record(message, publish=publisher.publish, topic=publisher.topic_name):
            order.append(topic)
            publish(message)
        publisher.publish = record
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    maps, zones, coarse_zones = [], [], []
    subscriptions = [node.create_subscription(OccupancyGrid, '/map', maps.append, qos),
                     node.create_subscription(OccupancyGrid, '/map/zones', zones.append, qos),
                     node.create_subscription(OccupancyGrid, '/map/zones/coarse', coarse_zones.append, qos)]
    tf = node.create_publisher(TFMessage, '/tf', 10)
    client = node.create_client(LoadMap, '/load_map')

    def request(name):
        req = LoadMap.Request()
        req.map_path = name
        future = client.call_async(req)
        spin_until(executor, future.done)
        return future.result()

    def same_geometry(a, b):
        return ((a.info.width, a.info.height, a.info.resolution, a.info.origin.position.x, a.info.origin.position.y)
                == (b.info.width, b.info.height, b.info.resolution, b.info.origin.position.x, b.info.origin.position.y))

    try:
        spin_until(executor, client.service_is_ready)
        assert request('zoned').success
        spin_until(executor, lambda: maps and zones and coarse_zones)
        assert order == ['/map/zones/coarse', '/map/zones', '/map']
        assert same_geometry(zones[-1], maps[-1])
        assert (coarse_zones[-1].info.width, coarse_zones[-1].info.height) == (8, 6)
        # Window centred on chunk (0, 1): its fine cells carry the chunk's zone code, row -1 (outside) is 0.
        cells = np.array(zones[-1].data, dtype=np.int8).reshape(3 * N, 3 * N)
        assert (cells[:N, :] == 0).all()
        assert cells[N + 1, N + 1] == zone(0, 1)
        assert cells[N + 1, 2 * N + 1] == zone(0, 2)
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = 'map', 'base_link'
        t.transform.translation.x, t.transform.translation.y = 1.5, 2.5  # chunk (1, 2)
        t.transform.rotation.w = 1.0
        tf.publish(TFMessage(transforms=[t]))
        spin_until(executor, lambda: len(maps) > 1 and len(zones) > 1)
        assert order[-2:] == ['/map/zones', '/map']
        assert same_geometry(zones[-1], maps[-1])
        assert (maps[-1].info.origin.position.x, maps[-1].info.origin.position.y) == (-1.0, -1.0)
        assert request('plain').success  # layers: []: the zone topics become empty
        spin_until(executor, lambda: zones[-1].info.width == 0 and coarse_zones[-1].info.width == 0)
        assert maps[-1].info.width == 3 * N
        assert subscriptions
    finally:
        executor.remove_node(node)
        executor.remove_node(server)
        executor.shutdown(timeout_sec=0)
        node.destroy_node()
        server.destroy_node()
        rclpy.shutdown()
