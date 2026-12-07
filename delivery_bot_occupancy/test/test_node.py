import os
from pathlib import Path
import struct
import subprocess
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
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
    process = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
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
        metadata = yaml.safe_load(Path(f'{save_path}.yaml').read_text(encoding='utf-8'))
        assert metadata['origin'] == [-10, -10, 0.0]
        data = Path(f'{save_path}.pgm').read_bytes()
        raster = data.split(b'\n', 3)[3]
        assert raster[(19 - 10) * 20 + 12] == 0
        assert subscriptions
    finally:
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        output, _ = process.communicate(timeout=10)
        assert process.returncode in (0, -15), output
