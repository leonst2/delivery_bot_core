"""Publish a static map and replace it atomically when /load_map succeeds.

A chunked map (delivery_bot_core#73) is published as a window: ``/map`` holds the 3 x 3 chunks around the robot (the
robot's chunk and its 4 edge neighbours at the fine resolution, the corners from the coarse map), ``/map/coarse``
the whole area at the coarse resolution. The window follows ``map -> base_link`` (and ``/initialpose``) and moves
once the robot is ``chunk_hysteresis`` m past a chunk border; only then are chunks read from disk or dropped. A
single map is published whole on ``/map``, and ``/map/coarse`` is then empty (width 0).

If the chunked map has a zone layer (``layers: [zones]``, delivery_bot_sim#108), ``/map/zones`` is its window, with
the same geometry as ``/map`` and switched with it in the same worker call, published right before ``/map``, and
``/map/zones/coarse`` its coarse map. Without one, both are empty (width 0) once they were published before.
"""

from array import array
from concurrent.futures import ThreadPoolExecutor
import math
import os
from pathlib import Path
import threading

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from tf2_msgs.msg import TFMessage

from delivery_bot_bringup.heartbeat import HeartbeatPublisher
from delivery_bot_executive.planar_tf import PlanarTf, yaw_from_quaternion
from delivery_bot_interfaces.msg import Heartbeat
from delivery_bot_interfaces.srv import LoadMap
from delivery_bot_map_server.chunked_map import chunk_name, ChunkedMap, ChunkTracker, is_chunked, ZONES
from delivery_bot_map_server.map_data import load_map
from delivery_bot_planner.steps import Pose2


def default_maps_dir():
    try:
        return os.path.join(get_package_share_directory('delivery_bot_map_server'), 'maps')
    except PackageNotFoundError:
        return ''


def resolve_map_path(value, maps_dir):
    """A map path (YAML file or directory) as given, else a map name in ``maps_dir``."""
    if not value or not value.strip():
        raise ValueError('map_path must not be empty')
    path = Path(value)
    if path.exists():
        return str(path)
    if maps_dir and not path.is_absolute() and len(path.parts) == 1:
        named = Path(maps_dir) / value
        if named.exists():
            return str(named)
    raise ValueError(f'no map {value!r} (not a path, and not a map name in {maps_dir or "the maps directory"})')


def _load(path, centre_xy, hysteresis):
    """Worker: the map at ``path``, as ('single', grid) or ('chunked', ChunkedMap, zones, ChunkTracker, windows).

    ``zones`` is the ChunkedMap of the zone layer or None; ``windows`` is (map window, zone window or None).
    """
    if not is_chunked(path):
        return ('single', load_map(path))
    chunked = ChunkedMap(path)
    zones = ChunkedMap(path, ZONES) if ZONES in chunked.index.layers else None
    tracker = ChunkTracker(chunked.index, hysteresis)
    centre = tracker.update(*centre_xy)
    return ('chunked', chunked, zones, tracker, _windows(chunked, zones, centre)[0])


def _windows(chunked, zones, centre):
    """Worker: activates ``centre`` in the map and its zone layer; ((window, zone window or None), loaded, dropped)."""
    loaded, dropped = chunked.activate(centre)
    zone_window = None
    if zones is not None:
        zones.activate(centre)
        zone_window = zones.window(centre)
    return (chunked.window(centre), zone_window), loaded, dropped


class MapServer(Node):
    def __init__(self):
        super().__init__('map_server')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self._publisher = self.create_publisher(OccupancyGrid, '/map', qos)
        self._coarse_publisher = self.create_publisher(OccupancyGrid, '/map/coarse', qos)
        self._zones_publisher = self.create_publisher(OccupancyGrid, '/map/zones', qos)
        self._zones_coarse_publisher = self.create_publisher(OccupancyGrid, '/map/zones/coarse', qos)
        self._load_group = MutuallyExclusiveCallbackGroup()
        self._worker = ThreadPoolExecutor(max_workers=1)
        self._service = self.create_service(LoadMap, '/load_map', self._load, callback_group=self._load_group)
        self._heartbeat = HeartbeatPublisher(self)
        self._maps_dir = self.declare_parameter('maps_dir', default_maps_dir()).value
        self._map_frame = self.declare_parameter('map_frame', 'map').value
        self._base_frame = self.declare_parameter('base_frame', 'base_link').value
        self._hysteresis = float(self.declare_parameter('chunk_hysteresis', 1.0).value)
        self._tf = PlanarTf()
        self._lock = threading.Lock()
        self._position = None  # newest robot position in map, from TF or /initialpose
        self._chunked = None  # (ChunkedMap, zone ChunkedMap or None, ChunkTracker, name) of the loaded chunked map
        self._generation = 0  # bumped by every load: a window switch for an older map is discarded
        self._switching = False
        self._coarse_published = False
        self._zones_published = False
        self._current = None
        self.create_subscription(TFMessage, '/tf', self._on_tf, 100)
        self.create_subscription(
            TFMessage, '/tf_static', self._on_tf,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self._on_initial_pose, 1)
        path = self.declare_parameter('map_path', '').value
        if path:
            self._heartbeat.set_status(Heartbeat.WARN, f'loading {path}')
            self._startup_timer = self.create_timer(
                0.001, self._load_startup, callback_group=self._load_group,
                clock=Clock(clock_type=ClockType.STEADY_TIME))
        else:
            self._heartbeat.set_status(Heartbeat.WARN, 'no map loaded')

    async def _load_startup(self):
        self._startup_timer.cancel()
        path = self.get_parameter('map_path').value
        try:
            await self._replace(path)
        except (OSError, ValueError) as exc:
            self._heartbeat.set_status(Heartbeat.ERROR, str(exc))
            self.get_logger().error(f'Could not load map {path}: {exc}')

    def _message(self, grid):
        message = OccupancyGrid()
        message.header.frame_id = self._map_frame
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
        return message

    async def _replace(self, value):
        path = resolve_map_path(value, self._maps_dir)
        with self._lock:
            centre_xy = self._position or (0.0, 0.0)
        ready = Future()
        self._worker.submit(_load, path, centre_xy, self._hysteresis).add_done_callback(ready.set_result)
        loaded = (await ready).result()
        coarse = zone_message = zone_coarse = None
        if loaded[0] == 'single':
            message = self._message(loaded[1])
        else:
            _, chunked, zones, tracker, (window, zone_window) = loaded
            message = self._message(window)
            coarse = self._message(chunked.coarse)
            if zones is not None:
                zone_message = self._message(zone_window)
                zone_coarse = self._message(zones.coarse)
        with self._lock:
            self._generation += 1
            self._chunked = None if coarse is None else (chunked, zones, tracker, value)
            if zone_message is not None:
                self._zones_coarse_publisher.publish(zone_coarse)
                self._zones_published = True
            elif self._zones_published:
                empty = OccupancyGrid(header=message.header)  # no zone layer any more
                self._zones_coarse_publisher.publish(empty)
                self._zones_publisher.publish(empty)
                self._zones_published = False
            if coarse is not None:
                self._coarse_publisher.publish(coarse)
                self._coarse_published = True
            elif self._coarse_published:
                self._coarse_publisher.publish(OccupancyGrid(header=message.header))  # no coarse map any more
                self._coarse_published = False
            if zone_message is not None:
                self._zones_publisher.publish(zone_message)  # right before /map, so subscribers have it first
            self._publisher.publish(message)
            self._current = message
        if coarse is None:
            self._heartbeat.set_status(Heartbeat.OK, f'loaded {value}')
            self.get_logger().info(f'Loaded map {path}: {message.info.width} x {message.info.height}')
        else:
            self._heartbeat.set_status(Heartbeat.OK, f'loaded {value}, window {chunk_name(*tracker.centre)}')
            self.get_logger().info(
                f'Loaded chunked map {path}: {chunked.index.cols} x {chunked.index.rows} chunks, window '
                f'{chunk_name(*tracker.centre)} ({message.info.width} x {message.info.height}), coarse '
                f'{coarse.info.width} x {coarse.info.height}, {"with" if zones else "no"} zone layer')
            self._follow()  # the robot may have moved while the map was loading

    async def _load(self, request, response):
        try:
            await self._replace(request.map_path)
        except (OSError, ValueError) as exc:
            response.success = False
            response.message = f'Could not load map: {exc}'
            self.get_logger().error(response.message)
            return response
        response.success = True
        response.message = f'Loaded {request.map_path}'
        return response

    def _on_tf(self, message):
        for t in message.transforms:
            r, p = t.transform.rotation, t.transform.translation
            self._tf.set(t.header.frame_id, t.child_frame_id, Pose2(p.x, p.y, yaw_from_quaternion(r.x, r.y, r.z, r.w)))
        pose = self._tf.lookup(self._map_frame, self._base_frame)
        if pose is not None:
            self._set_position(pose.x, pose.y)

    def _on_initial_pose(self, message):
        if message.header.frame_id.lstrip('/') == self._map_frame:
            self._set_position(message.pose.pose.position.x, message.pose.pose.position.y)

    def _set_position(self, x, y):
        with self._lock:
            self._position = (x, y)
        self._follow()

    def _follow(self):
        """Moves the window if the robot left its chunk; the chunks are read in the worker."""
        with self._lock:
            if self._chunked is None or self._switching or self._position is None:
                return
            chunked, zones, tracker, name = self._chunked
            centre = tracker.update(*self._position)
            if centre is None:
                return
            self._switching = True
            generation = self._generation
        self._worker.submit(_windows, chunked, zones, centre).add_done_callback(
            lambda future: self._on_switched(future, generation, name, centre))

    def _on_switched(self, future, generation, name, centre):
        try:
            (window, zone_window), loaded, dropped = future.result()
            message = self._message(window)
            zone_message = None if zone_window is None else self._message(zone_window)
        except (OSError, ValueError) as exc:
            with self._lock:
                self._switching = False
            self._heartbeat.set_status(Heartbeat.ERROR, f'window {chunk_name(*centre)}: {exc}')
            self.get_logger().error(f'Could not move the map window to {chunk_name(*centre)}: {exc}')
            return
        with self._lock:
            self._switching = False
            if generation != self._generation:
                return  # another map was loaded meanwhile
            if zone_message is not None:
                self._zones_publisher.publish(zone_message)  # right before /map, with the same geometry
            self._publisher.publish(message)
            self._current = message
        self._heartbeat.set_status(Heartbeat.OK, f'loaded {name}, window {chunk_name(*centre)}')
        self.get_logger().info(
            f'Map window moved to {chunk_name(*centre)}: loaded {", ".join(chunk_name(*c) for c in loaded) or "-"}, '
            f'dropped {", ".join(chunk_name(*c) for c in dropped) or "-"}')
        self._follow()  # the robot may already be past the next border

    def destroy_node(self):
        self._worker.shutdown(wait=True)
        return super().destroy_node()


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
