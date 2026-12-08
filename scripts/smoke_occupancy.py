"""Supply synthetic occupancy input while checking the stack's health."""

import struct
import subprocess
import time

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from tf2_msgs.msg import TFMessage

from delivery_bot_interfaces.msg import Heartbeat


def main():
    rclpy.init()
    node = rclpy.create_node('smoke_occupancy')
    static_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
    tf_pub = node.create_publisher(TFMessage, '/tf_static', static_qos)
    cloud_pub = node.create_publisher(PointCloud2, '/perception/points', qos_profile_sensor_data)
    mapping = False

    def on_heartbeat(message):
        nonlocal mapping
        if message.node == 'occupancy':
            mapping = message.status == Heartbeat.OK and message.detail == 'Mapping point clouds'

    node.create_subscription(Heartbeat, '/heartbeat', on_heartbeat, 10)
    transforms = []
    for parent, child, x in [('map', 'base_link', 0.0), ('base_link', 'lidar_link', 0.455)]:
        transform = TransformStamped()
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.transform.translation.x = x
        transform.transform.rotation.w = 1.0
        transforms.append(transform)
    tf_pub.publish(TFMessage(transforms=transforms))

    cloud = PointCloud2()
    cloud.header.frame_id = 'base_link'
    cloud.height = 1
    cloud.width = 1
    cloud.fields = [PointField(name=name, offset=offset, datatype=PointField.FLOAT32, count=1)
                    for name, offset in [('x', 0), ('y', 4), ('z', 8)]]
    cloud.point_step = 12
    cloud.row_step = 12
    cloud.data = struct.pack('<fff', 2.5, 0.5, 0.0)

    deadline = time.monotonic() + 30
    health_check = None
    try:
        while time.monotonic() < deadline:
            cloud.header.stamp = node.get_clock().now().to_msg()
            cloud_pub.publish(cloud)
            rclpy.spin_once(node, timeout_sec=0.1)
            if mapping and health_check is None:
                health_check = subprocess.Popen(
                    ['ros2', 'run', 'delivery_bot_bringup', 'health_check',
                     '--timeout', str(max(0.0, deadline - time.monotonic()))])
            if health_check is not None and health_check.poll() is not None:
                return 0 if health_check.returncode == 0 and mapping else 1
        print('Timed out waiting for occupancy mapping and stack health', flush=True)
        return 1
    finally:
        if health_check is not None and health_check.poll() is None:
            health_check.terminate()
            health_check.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
