"""The costmap node against fake inputs: /map, /occupancy/local, /tracked_obstacles, TF and the update barrier."""

import os
import subprocess
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from delivery_bot_interfaces.msg import Heartbeat, TrackedObstacle, TrackedObstacleArray

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def spin_until(node, predicate, timeout=8):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if predicate():
            return
    raise AssertionError('timed out waiting for the costmap node')


def spin_for(node, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)


def grid(width, height, resolution, x, y, data, stamp_sec=0):
    message = OccupancyGrid()
    message.header.frame_id = 'map'
    message.header.stamp.sec = stamp_sec
    message.info.width = width
    message.info.height = height
    message.info.resolution = resolution
    message.info.origin.position.x = x
    message.info.origin.position.y = y
    message.info.origin.orientation.w = 1.0
    message.data = data
    return message


def cell(message, x, y):
    """Value at world (x, y)."""
    info = message.info
    column = int((x - info.origin.position.x) / info.resolution)
    row = int((y - info.origin.position.y) / info.resolution)
    return message.data[row * info.width + column]


def test_update_waits_for_observations(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '89')  # unique per node test: colcon runs packages in parallel
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    args = [os.environ['COSTMAP_EXECUTABLE'], '--ros-args', '-p', 'local_size:=2.0', '-p', 'update_timeout:=1.0']
    process = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    rclpy.init()
    node = rclpy.create_node('costmap_test')
    global_maps, local_maps, heartbeats = [], [], []
    subscriptions = [
        node.create_subscription(OccupancyGrid, '/costmap/global', global_maps.append, LATCHED),
        node.create_subscription(OccupancyGrid, '/costmap/local', local_maps.append, LATCHED),
        node.create_subscription(Heartbeat, '/heartbeat', heartbeats.append, 10),
    ]
    map_pub = node.create_publisher(OccupancyGrid, '/map', LATCHED)
    occupancy_pub = node.create_publisher(OccupancyGrid, '/occupancy/local', 1)
    tracks_pub = node.create_publisher(TrackedObstacleArray, '/tracked_obstacles', 10)
    points_pub = node.create_publisher(PointCloud2, '/perception/points', qos_profile_sensor_data)
    tf_pub = node.create_publisher(TFMessage, '/tf_static', QoSProfile(
        depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    client = node.create_client(Trigger, '/costmap/update')

    def update():
        future = client.call_async(Trigger.Request())
        spin_until(node, future.done)
        return future.result()

    def perceive(sec):
        cloud = PointCloud2()
        cloud.header.frame_id = 'base_link'
        cloud.header.stamp.sec = sec
        points_pub.publish(cloud)

    try:
        spin_until(node, lambda: client.service_is_ready() and points_pub.get_subscription_count() > 0
                   and occupancy_pub.get_subscription_count() > 0 and tracks_pub.get_subscription_count() > 0)
        result = update()
        assert not result.success and result.message == 'no /map'
        spin_until(node, lambda: any(h.node == 'costmap' and h.status == Heartbeat.OK and h.detail == 'waiting for /map'
                                     for h in heartbeats))

        # 4 x 4 m at 0.1 m, a wall cell at (0.05, 0.05); the robot at (2, 2).
        data = [0] * 1600
        data[0] = 100
        map_pub.publish(grid(40, 40, 0.1, 0.0, 0.0, data))
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = 2.0
        transform.transform.translation.y = 2.0
        transform.transform.rotation.w = 1.0
        tf_pub.publish(TFMessage(transforms=[transform]))
        spin_until(node, lambda: bool(global_maps))
        assert cell(global_maps[-1], 0.05, 0.05) == 100
        assert 0 < cell(global_maps[-1], 0.15, 0.05) < 100
        spin_for(node, 0.3)

        # Without perception the update runs at once.
        result = update()
        assert result.success, result.message
        spin_until(node, lambda: bool(local_maps))
        assert local_maps[-1].info.width == 20

        # A cloud at t = 10 s: the update waits until occupancy and tracks have caught up.
        perceive(10)
        spin_for(node, 0.3)
        global_maps.clear()
        future = client.call_async(Trigger.Request())
        spin_for(node, 0.3)
        assert not future.done()
        observation = [0] * 400
        observation[5 * 20 + 15] = 100  # world (3.05, 2.55)
        occupancy_pub.publish(grid(20, 20, 0.1, 1.5, 2.0, observation, stamp_sec=9))  # too old
        spin_for(node, 0.3)
        assert not future.done()
        occupancy_pub.publish(grid(20, 20, 0.1, 1.5, 2.0, observation, stamp_sec=10))
        tracks = TrackedObstacleArray()
        tracks.header.frame_id = 'map'
        tracks.header.stamp.sec = 10
        tracks.obstacles = [TrackedObstacle(id=1, radius=0.2)]
        tracks.obstacles[0].position.x = 1.0
        tracks.obstacles[0].position.y = 3.0
        tracks.obstacles[0].velocity.x = 4.0
        tracks.obstacles[0].predicted_position.x = 3.0
        tracks.obstacles[0].predicted_position.y = 3.0
        tracks_pub.publish(tracks)
        spin_until(node, future.done)
        assert future.result().success, future.result().message
        spin_until(node, lambda: bool(global_maps))
        costs = global_maps[-1]
        assert cell(costs, 3.05, 2.55) == 100  # sensed obstacle
        assert cell(costs, 1.05, 3.05) == 100  # track disc
        assert 0 < cell(costs, 2.55, 3.05) < 100  # predicted corridor (and inflation)
        assert cell(local_maps[-1], 2.55, 2.55) == cell(costs, 2.55, 2.55)

        # The map window moves (a chunked map, delivery_bot_core#73): new origin, the obstacle layer stays.
        global_maps.clear()
        map_pub.publish(grid(40, 40, 0.1, 1.0, 1.0, [0] * 1600))
        spin_until(node, lambda: bool(global_maps))
        moved = global_maps[-1]
        assert (moved.info.origin.position.x, moved.info.origin.position.y) == (1.0, 1.0)
        assert cell(moved, 3.05, 2.55) == 100  # sensed obstacle kept
        assert cell(moved, 1.05, 3.05) == 100  # track disc kept

        # Nothing catches up with a newer cloud: the update fails and names the late topics.
        perceive(20)
        spin_for(node, 0.3)
        result = update()
        assert not result.success
        assert result.message == 'timed out waiting for /occupancy/local, /tracked_obstacles'
        assert subscriptions
    finally:
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        output, _ = process.communicate(timeout=10)
        assert process.returncode in (0, -15), output


def test_forbidden_zones_are_lethal(monkeypatch):
    """delivery_bot_core#65: /map/zones cells outside zones.allowed are lethal, once zones and map match."""
    monkeypatch.setenv('ROS_DOMAIN_ID', '91')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    args = [os.environ['COSTMAP_EXECUTABLE'], '--ros-args', '-p', 'zones.allowed:=[3, 4]']
    process = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    rclpy.init()
    node = rclpy.create_node('costmap_zone_test')
    global_maps, heartbeats = [], []
    subscriptions = [
        node.create_subscription(OccupancyGrid, '/costmap/global', global_maps.append, LATCHED),
        node.create_subscription(Heartbeat, '/heartbeat', heartbeats.append, 10),
    ]
    map_pub = node.create_publisher(OccupancyGrid, '/map', LATCHED)
    zones_pub = node.create_publisher(OccupancyGrid, '/map/zones', LATCHED)

    def zones(x, y):
        """4 x 4 m at 0.1 m: sidewalk (3) below y = 2 m, street (2) above, a traffic island (6) at the top right."""
        data = [3] * 800 + [2] * 800
        data[39 * 40 + 39] = 6
        return grid(40, 40, 0.1, x, y, data)

    try:
        spin_until(node, lambda: map_pub.get_subscription_count() > 0 and zones_pub.get_subscription_count() > 0)
        zones_pub.publish(zones(0.0, 0.0))
        map_pub.publish(grid(40, 40, 0.1, 0.0, 0.0, [0] * 1600))
        spin_until(node, lambda: global_maps and cell(global_maps[-1], 1.05, 3.05) == 100)
        costs = global_maps[-1]
        assert cell(costs, 1.05, 2.05) == 100  # street
        assert cell(costs, 3.95, 3.95) == 100  # traffic island: not in zones.allowed here
        assert 0 < cell(costs, 1.05, 1.95) < 100  # sidewalk next to the street: inflated
        assert cell(costs, 1.05, 0.05) < cell(costs, 1.05, 1.55)

        # The window moves: the map first, its zones after. The costs wait for the matching zones.
        global_maps.clear()
        map_pub.publish(grid(40, 40, 0.1, 2.0, 0.0, [0] * 1600))
        spin_until(node, lambda: any(h.node == 'costmap' and h.status == Heartbeat.WARN
                                     and h.detail == 'waiting for /map/zones matching /map' for h in heartbeats))
        assert not global_maps
        zones_pub.publish(zones(2.0, 0.0))
        spin_until(node, lambda: bool(global_maps))
        assert global_maps[-1].info.origin.position.x == 2.0
        assert cell(global_maps[-1], 3.05, 3.05) == 100

        # The map has no zone layer any more (an empty grid): only the static map counts.
        global_maps.clear()
        zones_pub.publish(grid(0, 0, 0.1, 0.0, 0.0, []))
        spin_until(node, lambda: bool(global_maps))
        assert cell(global_maps[-1], 3.05, 3.05) == 0
        spin_until(node, lambda: heartbeats and heartbeats[-1].node == 'costmap'
                   and heartbeats[-1].status == Heartbeat.OK)
        assert subscriptions
    finally:
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        output, _ = process.communicate(timeout=10)
        assert process.returncode in (0, -15), output
