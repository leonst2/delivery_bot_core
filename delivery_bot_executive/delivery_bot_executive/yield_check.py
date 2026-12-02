"""YIELD check: does a tracked obstacle's predicted motion cross the next step's swept footprint?

Conservative on purpose: an obstacle is the capsule it sweeps over the whole step duration (its disc moving from
``position`` to ``position + velocity * horizon``), and the robot is its padded footprint at every pose of the step,
whatever the time. The step's poses come from the planner, 5 cm apart, so the padding covers the gaps.
"""

from dataclasses import dataclass
import math

from delivery_bot_planner.steps import Pose2


@dataclass(frozen=True)
class Footprint:
    """Rectangle in base_link (m), as the planner's ``footprint.*`` parameters."""

    x_min: float = -0.085
    x_max: float = 0.575
    y_min: float = -0.27
    y_max: float = 0.27
    padding: float = 0.05

    def bounds(self) -> tuple[float, float, float, float]:
        p = self.padding
        return self.x_min - p, self.x_max + p, self.y_min - p, self.y_max + p


@dataclass(frozen=True)
class Track:
    id: int
    x: float  # m, map
    y: float
    vx: float  # m/s
    vy: float
    radius: float  # m

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)


def step_duration(length: float, max_speed: float, accel: float, decel: float) -> float:
    """Nominal time (s) to drive ``length`` from standstill to standstill, as the step controller's profile."""
    length = abs(length)
    if length == 0.0:
        return 0.0
    ramp_up = max_speed * max_speed / (2.0 * accel)
    ramp_down = max_speed * max_speed / (2.0 * decel)
    if ramp_up + ramp_down <= length:
        return max_speed / accel + max_speed / decel + (length - ramp_up - ramp_down) / max_speed
    peak = math.sqrt(2.0 * length / (1.0 / accel + 1.0 / decel))
    return peak / accel + peak / decel


def _point_segment_distance(px, py, ax, ay, bx, by) -> float:
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0.0 else min(max(((px - ax) * dx + (py - ay) * dy) / length2, 0.0), 1.0)
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _segment_hits_box(ax, ay, bx, by, x0, x1, y0, y1) -> bool:
    """Liang-Barsky: does the segment a-b touch the box [x0, x1] x [y0, y1]?"""
    t0, t1 = 0.0, 1.0
    dx, dy = bx - ax, by - ay
    for p, q in ((-dx, ax - x0), (dx, x1 - ax), (-dy, ay - y0), (dy, y1 - ay)):
        if p == 0.0:
            if q < 0.0:
                return False
        else:
            t = q / p
            if p < 0.0:
                t0 = max(t0, t)
            else:
                t1 = min(t1, t)
            if t0 > t1:
                return False
    return True


def _point_box_distance(px, py, x0, x1, y0, y1) -> float:
    return math.hypot(max(x0 - px, 0.0, px - x1), max(y0 - py, 0.0, py - y1))


def segment_footprint_distance(a: tuple[float, float], b: tuple[float, float], pose: Pose2,
                               footprint: Footprint) -> float:
    """Exact distance (m) between the segment a-b (map) and the padded footprint at ``pose``; 0 if they touch."""
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)

    def local(p):
        dx, dy = p[0] - pose.x, p[1] - pose.y
        return c * dx + s * dy, -s * dx + c * dy

    (ax, ay), (bx, by) = local(a), local(b)
    x0, x1, y0, y1 = footprint.bounds()
    if _segment_hits_box(ax, ay, bx, by, x0, x1, y0, y1):
        return 0.0
    # Apart: the closest pair has an endpoint of the segment or a corner of the box.
    return min(
        _point_box_distance(ax, ay, x0, x1, y0, y1),
        _point_box_distance(bx, by, x0, x1, y0, y1),
        *(_point_segment_distance(x, y, ax, ay, bx, by) for x in (x0, x1) for y in (y0, y1)),
    )


def first_conflict(poses: list[Pose2], tracks: list[Track], footprint: Footprint, horizon: float,
                   padding: float) -> Track | None:
    """The lowest-id track whose capsule over ``horizon`` (s), grown by ``padding`` (m), reaches the footprint."""
    for track in sorted(tracks, key=lambda t: t.id):
        a = (track.x, track.y)
        b = (track.x + track.vx * horizon, track.y + track.vy * horizon)
        reach = track.radius + padding
        if any(segment_footprint_distance(a, b, pose, footprint) <= reach for pose in poses):
            return track
    return None


class StationaryTracker:
    """Remembers since when (s) each track has been slower than ``speed``. Tracks that disappear are forgotten."""

    def __init__(self, speed: float):
        self._speed = speed
        self._since: dict[int, float] = {}

    def clear(self):
        self._since.clear()

    def update(self, stamp: float, tracks: list[Track]):
        since = {}
        for track in tracks:
            if track.speed < self._speed:
                since[track.id] = self._since.get(track.id, stamp)
        self._since = since

    def stationary_for(self, track_id: int, stamp: float) -> float:
        """Seconds the track has been stationary at ``stamp``, 0 if it is moving or unknown."""
        start = self._since.get(track_id)
        return 0.0 if start is None else max(stamp - start, 0.0)
