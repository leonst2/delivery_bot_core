"""Publish a static map and replace it atomically when /load_map succeeds."""

from array import array
import math

from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from delivery_bot_bringup.heartbeat import HeartbeatPublisher
from delivery_bot_interfaces.msg import Heartbeat
from delivery_bot_interfaces.srv import LoadMap
from delivery_bot_map_server.map_data import load_map


class MapServer(Node):
    def __init__(self):
        super().__init__('map_server')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self._publisher = self.create_publisher(OccupancyGrid, '/map', qos)
        self._service = self.create_service(LoadMap, '/load_map', self._load)
        self._heartbeat = HeartbeatPublisher(self)
        self._current = None
        path = self.declare_parameter('map_path', '').value
        if path:
            try:
                self._replace(path)
            except (OSError, ValueError) as exc:
                self._heartbeat.set_status(Heartbeat.ERROR, str(exc))
                self.get_logger().error(f'Could not load map {path}: {exc}')
        else:
            self._heartbeat.set_status(Heartbeat.WARN, 'no map loaded')

    def _replace(self, path):
        if not path or not path.strip():
            raise ValueError('map_path must not be empty')
        grid = load_map(path)
        message = OccupancyGrid()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.info.map_load_time = message.header.stamp
        if grid.resolution > 3.402823466e38:
            raise ValueError('resolution exceeds the OccupancyGrid float32 range')
        message.info.resolution = grid.resolution
        message.info.height, message.info.width = grid.cells.shape
        message.info.origin.position.x = grid.origin[0]
        message.info.origin.position.y = grid.origin[1]
        message.info.origin.orientation.z = math.sin(grid.origin[2] / 2)
        message.info.origin.orientation.w = math.cos(grid.origin[2] / 2)
        message.data = array('b', grid.cells.tobytes())
        self._publisher.publish(message)
        self._current = message
        self._heartbeat.set_status(Heartbeat.OK, f'loaded {path}')
        self.get_logger().info(f'Loaded map {path}: {message.info.width} x {message.info.height}')

    def _load(self, request, response):
        try:
            self._replace(request.map_path)
        except (OSError, ValueError) as exc:
            response.success = False
            response.message = f'Could not load map: {exc}'
            self.get_logger().error(response.message)
            return response
        response.success = True
        response.message = f'Loaded {request.map_path}'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = MapServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
