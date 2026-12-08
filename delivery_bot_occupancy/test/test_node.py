import os
from pathlib import Path
import resource
import signal
import struct
import subprocess
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
import yaml

from delivery_bot_interfaces.msg import Heartbeat


def spin_until(node, predicate, timeout=8):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if predicate():
            return
    raise AssertionError('timed out waiting for occupancy node')


def test_full_mapping_and_save(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '86')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    save_path = tmp_path / 'result'
    args = [os.environ['OCCUPANCY_EXECUTABLE'], '--ros-args', '-p', 'mapping:=full',
            '-p', 'resolution:=1.0', '-p', 'local_width:=20', '-p', 'local_height:=20',
            '-p', 'global_width:=20', '-p', 'global_height:=20', '-p', 'stereo_enabled:=true',
            '-p', 'global_origin_x_cells:=-10',
            '-p', 'global_origin_y_cells:=-10', '-p', f'save_path:={save_path}']
    process = subprocess.Popen(
        args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        preexec_fn=lambda: signal.signal(signal.SIGXFSZ, signal.SIG_IGN))
    rclpy.init()
    node = rclpy.create_node('occupancy_test')
    local, global_maps, heartbeats = [], [], []
    subscriptions = [
        node.create_subscription(OccupancyGrid, '/occupancy/local', local.append, 10),
        node.create_subscription(OccupancyGrid, '/occupancy/global', global_maps.append, 10),
        node.create_subscription(Heartbeat, '/heartbeat', heartbeats.append, 10),
    ]
    static_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
    tf_pub = node.create_publisher(TFMessage, '/tf_static', static_qos)
    cloud_pub = node.create_publisher(PointCloud2, '/perception/points', qos_profile_sensor_data)
    clearing_pub = node.create_publisher(PointCloud2, '/perception/clearing_points', qos_profile_sensor_data)
    stereo_pub = node.create_publisher(PointCloud2, '/stereo/points', qos_profile_sensor_data)
    client = node.create_client(Trigger, '/occupancy/save_map')
    try:
        spin_until(node, lambda: client.service_is_ready() and cloud_pub.get_subscription_count() > 0
                   and stereo_pub.get_subscription_count() > 0)
        future = client.call_async(Trigger.Request())
        spin_until(node, future.done)
        assert not future.result().success
        spin_until(node, lambda: any(heartbeat.node == 'occupancy' and heartbeat.status == Heartbeat.OK
                                     and heartbeat.detail == 'Waiting for point clouds and transforms'
                                     for heartbeat in heartbeats))
        cloud = PointCloud2()
        cloud.header.frame_id = 'base_link'
        cloud.height = 1
        cloud.width = 1
        cloud.fields = [PointField(name=name, offset=offset, datatype=PointField.FLOAT32, count=1)
                        for name, offset in [('x', 0), ('y', 4), ('z', 8)]]
        cloud.point_step = 12
        cloud.row_step = 12
        cloud.data = struct.pack('<fff', 2.5, 0.5, 0.0)
        cloud_pub.publish(cloud)
        spin_until(node, lambda: any(heartbeat.node == 'occupancy' and heartbeat.status == Heartbeat.WARN
                                     for heartbeat in heartbeats))
        transforms = []
        for parent, child in [('map', 'base_link'), ('base_link', 'lidar_link'),
                              ('base_link', 'stereo_left_camera_optical_frame')]:
            transform = TransformStamped()
            transform.header.frame_id = parent
            transform.child_frame_id = child
            transform.transform.rotation.w = 1.0
            transforms.append(transform)
        tf_pub.publish(TFMessage(transforms=transforms))
        spin_until(node, lambda: tf_pub.get_subscription_count() > 0)
        time.sleep(0.3)
        cloud_pub.publish(cloud)
        spin_until(node, lambda: bool(local) and bool(global_maps))
        grid = local[-1]
        index = (0 - round(grid.info.origin.position.y)) * grid.info.width + (2 - round(grid.info.origin.position.x))
        assert grid.data[index] > 50
        spin_until(node, lambda: any(heartbeat.node == 'occupancy' and heartbeat.status == Heartbeat.OK
                                     and heartbeat.detail == 'Mapping point clouds'
                                     for heartbeat in heartbeats))
        cloud.data = struct.pack('<fff', -2.5, 0.5, 0.0)
        stereo_pub.publish(cloud)
        spin_until(node, lambda: any(m.data[10 * 20 + 7] > 50 for m in global_maps))
        heartbeats.clear()
        spin_until(node, lambda: any(heartbeat.node == 'occupancy' and heartbeat.status == Heartbeat.WARN
                                     for heartbeat in heartbeats))
        future = client.call_async(Trigger.Request())
        spin_until(node, future.done)
        assert future.result().success, future.result().message
        yaml_path = Path(f'{save_path}.yaml')
        original_yaml = yaml_path.read_bytes()
        metadata = yaml.safe_load(original_yaml)
        assert metadata['origin'] == [-10, -10, 0.0]
        image_path = yaml_path.parent / metadata['image']
        data = image_path.read_bytes()
        raster = data.split(b'\n', 3)[3]
        assert raster[(19 - 10) * 20 + 12] == 0

        # A failed image write must leave the published snapshot untouched.
        original_files = set(tmp_path.iterdir())
        limits = resource.prlimit(process.pid, resource.RLIMIT_FSIZE)
        try:
            resource.prlimit(process.pid, resource.RLIMIT_FSIZE, (128, limits[1]))
            future = client.call_async(Trigger.Request())
            spin_until(node, future.done)
            assert not future.result().success
        finally:
            resource.prlimit(process.pid, resource.RLIMIT_FSIZE, limits)
        assert yaml_path.read_bytes() == original_yaml
        assert image_path.read_bytes() == data
        assert set(tmp_path.iterdir()) == original_files

        future = client.call_async(Trigger.Request())
        spin_until(node, future.done)
        assert future.result().success, future.result().message
        new_metadata = yaml.safe_load(yaml_path.read_bytes())
        assert new_metadata['image'] != metadata['image']
        assert (yaml_path.parent / new_metadata['image']).read_bytes() == data
        assert image_path.read_bytes() == data

        # A failed metadata replacement must remove the unpublished snapshot.
        saved_yaml = yaml_path.read_bytes()
        yaml_path.unlink()
        yaml_path.mkdir()
        original_files = set(tmp_path.iterdir())
        future = client.call_async(Trigger.Request())
        spin_until(node, future.done)
        assert not future.result().success
        assert yaml_path.is_dir()
        assert set(tmp_path.iterdir()) == original_files
        yaml_path.rmdir()
        yaml_path.write_bytes(saved_yaml)
        spin_until(node, lambda: clearing_pub.get_subscription_count() > 0)
        cloud.data = struct.pack('<fff', 8.5, 0.5, 0.0)
        for _ in range(3):
            previous = local[-1].data[index]
            clearing_pub.publish(cloud)
            spin_until(node, lambda: local[-1].data[index] < previous)
        assert local[-1].data[index] < 50
        endpoint = (0 - round(grid.info.origin.position.y)) * grid.info.width + (8 - round(grid.info.origin.position.x))
        assert 0 <= local[-1].data[endpoint] < 50
        assert subscriptions
    finally:
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        output, _ = process.communicate(timeout=10)
        assert process.returncode in (0, -15), output


def test_save_requires_observed_global_cells(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '84')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    save_path = tmp_path / 'result'
    pgm_path = Path(f'{save_path}.pgm')
    yaml_path = Path(f'{save_path}.yaml')
    pgm_path.write_bytes(b'previous image')
    yaml_path.write_bytes(b'previous metadata')
    args = [os.environ['OCCUPANCY_EXECUTABLE'], '--ros-args', '-p', 'mapping:=full',
            '-p', 'resolution:=1.0', '-p', 'local_width:=20', '-p', 'local_height:=20',
            '-p', 'global_width:=20', '-p', 'global_height:=20',
            '-p', 'global_origin_x_cells:=5', '-p', 'global_origin_y_cells:=0',
            '-p', f'save_path:={save_path}']
    process = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    rclpy.init()
    node = rclpy.create_node('occupancy_empty_global_test')
    local = []
    subscription = node.create_subscription(OccupancyGrid, '/occupancy/local', local.append, 10)
    static_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
    tf_pub = node.create_publisher(TFMessage, '/tf_static', static_qos)
    cloud_pub = node.create_publisher(PointCloud2, '/perception/points', qos_profile_sensor_data)
    client = node.create_client(Trigger, '/occupancy/save_map')
    try:
        spin_until(node, lambda: client.service_is_ready() and cloud_pub.get_subscription_count() > 0
                   and tf_pub.get_subscription_count() > 0)
        transforms = []
        for parent, child in [('map', 'base_link'), ('base_link', 'lidar_link')]:
            transform = TransformStamped()
            transform.header.frame_id = parent
            transform.child_frame_id = child
            transform.transform.rotation.w = 1.0
            transforms.append(transform)
        tf_pub.publish(TFMessage(transforms=transforms))
        cloud = PointCloud2()
        cloud.header.frame_id = 'base_link'
        cloud.height = 1
        cloud.fields = [PointField(name=name, offset=offset, datatype=PointField.FLOAT32, count=1)
                        for name, offset in [('x', 0), ('y', 4), ('z', 8)]]
        cloud.point_step = 12

        def integrate(seconds, point):
            cloud.header.stamp.sec = seconds
            cloud.width = int(point is not None)
            cloud.row_step = 12 * cloud.width
            cloud.data = b'' if point is None else struct.pack('<fff', point, 0.5, 0.0)

            def publish_until_integrated():
                cloud_pub.publish(cloud)
                return any(grid.header.stamp.sec == seconds for grid in local)

            spin_until(node, publish_until_integrated)

        for seconds, point in [(1, None), (2, 2.5)]:
            integrate(seconds, point)
            future = client.call_async(Trigger.Request())
            spin_until(node, future.done)
            assert not future.result().success
            assert pgm_path.read_bytes() == b'previous image'
            assert yaml_path.read_bytes() == b'previous metadata'

        integrate(3, 6.5)
        future = client.call_async(Trigger.Request())
        spin_until(node, future.done)
        assert future.result().success, future.result().message
        assert pgm_path.read_bytes() == b'previous image'
        metadata = yaml.safe_load(yaml_path.read_bytes())
        assert metadata['origin'] == [5, 0, 0.0]
        image = (yaml_path.parent / metadata['image']).read_bytes()
        header, width_height, max_value, raster = image.split(b'\n', 3)
        assert (header, width_height, max_value) == (b'P5', b'20 20', b'255')
        assert len(raster) == 20 * 20
        assert raster[19 * 20 + 1] == 0
        assert subscription
    finally:
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        output, _ = process.communicate(timeout=10)
        assert process.returncode in (0, -15), output


def test_cloud_order_and_clock_rewind(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '85')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    args = [os.environ['OCCUPANCY_EXECUTABLE'], '--ros-args', '-p', 'use_sim_time:=true',
            '-p', 'resolution:=1.0', '-p', 'local_width:=20', '-p', 'local_height:=20',
            '-p', 'stereo_enabled:=true']
    process = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    rclpy.init()
    node = rclpy.create_node('occupancy_order_test')
    local, heartbeats = [], []
    subscriptions = [
        node.create_subscription(OccupancyGrid, '/occupancy/local', local.append, 10),
        node.create_subscription(Heartbeat, '/heartbeat', heartbeats.append, 10),
    ]
    clock_pub = node.create_publisher(Clock, '/clock', 10)
    tf_pub = node.create_publisher(TFMessage, '/tf', 10)
    static_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
    static_pub = node.create_publisher(TFMessage, '/tf_static', static_qos)
    lidar_pub = node.create_publisher(PointCloud2, '/perception/points', qos_profile_sensor_data)
    stereo_pub = node.create_publisher(PointCloud2, '/stereo/points', qos_profile_sensor_data)

    def set_clock(seconds):
        clock = Clock()
        clock.clock.sec = seconds
        heartbeats.clear()

        def clock_seen():
            clock_pub.publish(clock)
            return any(msg.node == 'occupancy' and msg.header.stamp.sec == seconds for msg in heartbeats)

        spin_until(node, clock_seen)

    def transform(parent, child, seconds=0, x=0.0):
        result = TransformStamped()
        result.header.frame_id = parent
        result.header.stamp.sec = seconds
        result.child_frame_id = child
        result.transform.translation.x = x
        result.transform.rotation.w = 1.0
        return result

    def cloud(seconds, x):
        result = PointCloud2()
        result.header.frame_id = 'base_link'
        result.header.stamp.sec = seconds
        result.height = result.width = 1
        result.fields = [PointField(name=name, offset=offset, datatype=PointField.FLOAT32, count=1)
                         for name, offset in [('x', 0), ('y', 4), ('z', 8)]]
        result.point_step = result.row_step = 12
        result.data = struct.pack('<fff', x, 0.5, 0.0)
        return result

    try:
        spin_until(node, lambda: clock_pub.get_subscription_count() > 0 and tf_pub.get_subscription_count() > 0
                   and static_pub.get_subscription_count() > 0 and lidar_pub.get_subscription_count() > 0
                   and stereo_pub.get_subscription_count() > 0)
        static_pub.publish(TFMessage(transforms=[
            transform('base_link', 'lidar_link'),
            transform('base_link', 'stereo_left_camera_optical_frame'),
        ]))
        set_clock(20)
        poses = TFMessage(transforms=[transform('map', 'base_link', 10),
                                      transform('map', 'base_link', 20, 5.0)])
        newest = cloud(20, 2.5)

        def publish_newest():
            tf_pub.publish(poses)
            lidar_pub.publish(newest)
            return any(grid.header.stamp.sec == 20 for grid in local)

        spin_until(node, publish_newest)
        assert local[-1].info.origin.position.x == -5.0

        # An older stereo cloud must not shift the rolling window or its published stamp.
        old = cloud(10, -2.5)
        local.clear()
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            stereo_pub.publish(old)
            rclpy.spin_once(node, timeout_sec=0.05)
        assert local
        assert all(grid.header.stamp.sec == 20 and grid.info.origin.position.x == -5.0
                   and grid.data[10 * 20 + 2] == -1 for grid in local)

        # Equal timestamps from the two sensors are both accepted.
        same_time = cloud(20, -2.5)

        def publish_same_time():
            stereo_pub.publish(same_time)
            return any(grid.data[10 * 20 + 7] > 50 for grid in local)

        spin_until(node, publish_same_time)

        # Observe the rewind even when the clock advances again before the next cloud.
        set_clock(5)
        set_clock(30)
        local.clear()
        rewind_pose = TFMessage(transforms=[transform('map', 'base_link', 5, 2.0)])
        rewind_cloud = cloud(5, 2.5)

        def publish_rewound():
            tf_pub.publish(rewind_pose)
            lidar_pub.publish(rewind_cloud)
            return any(grid.header.stamp.sec == 5 and grid.info.origin.position.x == -8.0 for grid in local)

        spin_until(node, publish_rewound)
        assert subscriptions
    finally:
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        output, _ = process.communicate(timeout=10)
        assert process.returncode in (0, -15), output
