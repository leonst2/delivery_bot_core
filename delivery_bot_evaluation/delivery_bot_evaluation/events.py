"""Plain, rclpy-free records of the recorder's input messages.

The metric code only sees these, so it runs the same on a live stream, on a rosbag and on synthetic test data.
Every record carries its header stamp in nanoseconds; the stream is ordered by (stamp, topic order, arrival).
"""

from dataclasses import dataclass, field
import math

import numpy as np

TRUTH = '/ground_truth/odom'
OBJECTS = '/ground_truth/dynamic_objects'
COLLISIONS = '/sim/collisions'
POSE = '/pose'
ODOM = '/odom'
PLAN = '/plan'
STATE = '/grid_step/state'
TRACKS = '/tracked_obstacles'
DRIVE_CMD = '/drive_cmd'
MAP = '/map'
ZONES = '/map/zones'

# Tie-break for equal stamps: the run boundary (state) first, then the plan, then the samples.
TOPICS = (MAP, ZONES, STATE, PLAN, TRUTH, OBJECTS, POSE, ODOM, TRACKS, COLLISIONS, DRIVE_CMD)
TOPIC_ORDER = {topic: index for index, topic in enumerate(TOPICS)}

# GridStepState constants (delivery_bot_interfaces/msg/GridStepState.msg).
IDLE, HALT, PERCEIVE, UPDATE_MAP, PLAN_STATE, YIELD, MOVE_ONE_STEP, DONE, FAILED = range(9)
TERMINAL = (DONE, FAILED)
NEW_GOAL_DETAIL = 'new goal'  # detail of the HALT the executive enters for a new goal (loop.py _begin)


@dataclass(frozen=True)
class Pose2:
    x: float
    y: float
    yaw: float = 0.0


@dataclass(frozen=True)
class State:
    state: int
    name: str
    detail: str
    step_index: int
    replans: int
    yields: int
    goal: tuple[float, float] | None


@dataclass(frozen=True)
class Obstacle:
    id: int
    x: float
    y: float
    radius: float


@dataclass(frozen=True)
class Collision:
    robot_link: str
    other_object: str
    other_tag: str
    impulse: float


@dataclass(frozen=True, eq=False)
class OccupancyMap:
    """Occupied cells of a map: `occupied[row, col]` (numpy bool, height x width). The origin is the lower left
    corner of cell (0, 0); the map is assumed unrotated (origin yaw 0), as the stack's maps are."""

    resolution: float
    origin: Pose2
    occupied: object = field(repr=False)


@dataclass(frozen=True, eq=False)
class ZoneMap:
    """A /map/zones window: `codes[row, col]` (numpy int8, height x width), row 0 at the lowest y. The origin is the
    lower left corner of cell (0, 0); the window is assumed unrotated, as the map server's are."""

    resolution: float
    origin: Pose2
    codes: object = field(repr=False)


@dataclass(frozen=True)
class Event:
    stamp: int  # ns
    topic: str
    data: object
    seq: int = 0  # arrival index, last tie-break

    def key(self):
        return (self.stamp, TOPIC_ORDER.get(self.topic, len(TOPICS)), self.seq)


def stamp_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pose2(pose) -> Pose2:
    return Pose2(float(pose.position.x), float(pose.position.y), yaw_of(pose.orientation))


def convert(topic: str, msg, occupied_threshold: int = 65) -> Event | None:
    """The record of one ROS message on one of the recorder's topics; None for an unknown topic."""
    stamp = stamp_ns(msg.header.stamp)
    if topic in (TRUTH, ODOM):
        return Event(stamp, topic, pose2(msg.pose.pose))
    if topic == POSE:
        return Event(stamp, topic, pose2(msg.pose.pose))
    if topic in (OBJECTS, TRACKS):
        return Event(stamp, topic, tuple(Obstacle(int(o.id), float(o.position.x), float(o.position.y),
                                                  float(o.radius)) for o in msg.obstacles))
    if topic == PLAN:
        return Event(stamp, topic, tuple((float(p.pose.position.x), float(p.pose.position.y)) for p in msg.poses))
    if topic == STATE:
        goal = None
        if msg.goal.header.frame_id:
            goal = (float(msg.goal.pose.position.x), float(msg.goal.pose.position.y))
        return Event(stamp, topic, State(int(msg.state), str(msg.state_name), str(msg.detail), int(msg.step_index),
                                         int(msg.replans), int(msg.yields), goal))
    if topic == COLLISIONS:
        return Event(stamp, topic, Collision(str(msg.robot_link), str(msg.other_object), str(msg.other_tag),
                                             float(msg.impulse)))
    if topic == DRIVE_CMD:
        return Event(stamp, topic, (float(msg.speed), float(msg.steering_angle)))
    if topic == MAP:
        info = msg.info
        cells = np.asarray(msg.data, dtype=np.int16).reshape(int(info.height), int(info.width))
        return Event(stamp, topic, OccupancyMap(float(info.resolution), pose2(info.origin),
                                                cells >= occupied_threshold))
    if topic == ZONES:
        return Event(stamp, topic, zone_map(msg))
    return None


def zone_map(msg) -> ZoneMap | None:
    """The zone window of a /map/zones message; None for "no window" (width 0 is the map server's "no zone layer",
    and like the sim's MissionStats.SetZoneWindow a window without cells, a bad resolution or origin, or too little
    data counts as none). Extra data beyond width x height is ignored."""
    info = msg.info
    width, height, resolution = int(info.width), int(info.height), float(info.resolution)
    x, y = float(info.origin.position.x), float(info.origin.position.y)
    if (width <= 0 or height <= 0 or not resolution > 0.0 or not all(map(math.isfinite, (x, y, resolution)))
            or len(msg.data) < width * height):
        return None
    codes = np.asarray(msg.data, dtype=np.int8)[:width * height].reshape(height, width)
    return ZoneMap(resolution, Pose2(x, y, yaw_of(info.origin.orientation)), codes)
