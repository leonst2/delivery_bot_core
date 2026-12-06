"""Planar geometry for the metrics: angles, pose interpolation, polylines and the robot footprint."""

import bisect
from dataclasses import dataclass
import math

import numpy as np

from delivery_bot_evaluation.events import OccupancyMap, Pose2


def wrap(angle: float) -> float:
    """Angle in [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class Trajectory:
    """Time-ordered poses with interpolation between neighbouring samples."""

    def __init__(self, samples: list[tuple[int, Pose2]]):
        self.stamps = [s for s, _ in samples]
        self.poses = [p for _, p in samples]

    def __len__(self):
        return len(self.stamps)

    def at(self, stamp: int, max_gap_ns: int) -> Pose2 | None:
        """Pose at `stamp`: linear in position, shortest arc in yaw. None outside the samples or when the two
        neighbouring samples are more than `max_gap_ns` apart."""
        i = bisect.bisect_left(self.stamps, stamp)
        if i < len(self.stamps) and self.stamps[i] == stamp:
            return self.poses[i]
        if i == 0 or i == len(self.stamps):
            return None
        t0, t1 = self.stamps[i - 1], self.stamps[i]
        if t1 - t0 > max_gap_ns:
            return None
        a, b = self.poses[i - 1], self.poses[i]
        f = (stamp - t0) / (t1 - t0)
        return Pose2(a.x + f * (b.x - a.x), a.y + f * (b.y - a.y), wrap(a.yaw + f * wrap(b.yaw - a.yaw)))

    def between(self, start: int, end: int) -> list[Pose2]:
        """Samples with start <= stamp <= end."""
        return self.poses[bisect.bisect_left(self.stamps, start):bisect.bisect_right(self.stamps, end)]


def arc_length(points) -> float:
    total = 0.0
    for (x0, y0), (x1, y1) in zip(points, points[1:], strict=False):
        total += math.hypot(x1 - x0, y1 - y0)
    return total


def polyline_distance(x: float, y: float, points) -> float | None:
    """Distance from (x, y) to a polyline; None for an empty one."""
    if not points:
        return None
    if len(points) == 1:
        return math.hypot(x - points[0][0], y - points[0][1])
    best = math.inf
    for (x0, y0), (x1, y1) in zip(points, points[1:], strict=False):
        dx, dy = x1 - x0, y1 - y0
        length2 = dx * dx + dy * dy
        t = 0.0 if length2 == 0.0 else min(max(((x - x0) * dx + (y - y0) * dy) / length2, 0.0), 1.0)
        best = min(best, math.hypot(x - (x0 + t * dx), y - (y0 + t * dy)))
    return best


@dataclass(frozen=True)
class Footprint:
    """Axis-aligned rectangle in base_link: `length` along x centred at `center_x`, `width` along y."""

    length: float
    width: float
    center_x: float

    def distance(self, pose: Pose2, xs, ys):
        """Distance (m) from the footprint at `pose` to map points, 0 inside. Accepts scalars or numpy arrays."""
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        dx = np.asarray(xs, dtype=float) - pose.x
        dy = np.asarray(ys, dtype=float) - pose.y
        lx = c * dx + s * dy - self.center_x
        ly = -s * dx + c * dy
        ox = np.maximum(np.abs(lx) - 0.5 * self.length, 0.0)
        oy = np.maximum(np.abs(ly) - 0.5 * self.width, 0.0)
        return np.hypot(ox, oy)

    def reach(self) -> float:
        """Distance from base_link to the farthest footprint corner."""
        return math.hypot(abs(self.center_x) + 0.5 * self.length, 0.5 * self.width)


def map_clearance(footprint: Footprint, pose: Pose2, grid: OccupancyMap, search: float) -> float:
    """Distance from the footprint to the nearest occupied cell (its centre minus half a cell), searched within
    `search` m of the footprint; `search` when nothing is that close. Cells outside the map are ignored."""
    res = grid.resolution
    rows, cols = grid.occupied.shape
    reach = footprint.reach() + search
    c0 = max(int(math.floor((pose.x - reach - grid.origin.x) / res)), 0)
    c1 = min(int(math.ceil((pose.x + reach - grid.origin.x) / res)), cols)
    r0 = max(int(math.floor((pose.y - reach - grid.origin.y) / res)), 0)
    r1 = min(int(math.ceil((pose.y + reach - grid.origin.y) / res)), rows)
    if c0 >= c1 or r0 >= r1:
        return search
    rr, cc = np.nonzero(grid.occupied[r0:r1, c0:c1])
    if rr.size == 0:
        return search
    xs = grid.origin.x + (cc + c0 + 0.5) * res
    ys = grid.origin.y + (rr + r0 + 0.5) * res
    d = float(np.min(footprint.distance(pose, xs, ys))) - 0.5 * res
    return min(max(d, 0.0), search)
