"""Step segmentation of planned paths (delivery_bot_core#18).

The executive (delivery_bot_core#21) cuts the next ``step_size`` arc off the planned path with :func:`segment` and
hands it to ``ExecuteStep``. While a step drives, :func:`continuation_poses` joins the next step to it
(delivery_bot_core#68). It relies on how the planner resamples a path: the poses are spaced uniformly within each
direction run, the yaw is the robot heading, and at a cusp (direction change) the pose appears twice, once as the end
of one run and once as the start of the next. The pose also appears twice where the route guide (poses without
kinematics) follows the kinematic part, so no step runs into it (delivery_bot_core#84).
"""

from dataclasses import dataclass
import math

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

CUSP_TOLERANCE = 1e-9  # m: two consecutive poses closer than this mark a cusp
END_TOLERANCE = 1e-9  # m: a step ending this close to the end of its run ends exactly there


@dataclass(frozen=True)
class Pose2:
    x: float
    y: float
    yaw: float  # rad, robot heading


@dataclass(frozen=True)
class Run:
    """The poses ``first..last`` (inclusive) driven in one direction."""

    first: int
    last: int
    start_s: float  # m, arc length at the first pose
    end_s: float  # m, arc length at the last pose
    direction: int  # +1 forward, -1 reverse


@dataclass(frozen=True)
class StepPoses:
    poses: list[Pose2]
    start_s: float  # m, arc length along the whole path where the step starts
    end_s: float  # m, ... and ends
    direction: int  # +1 forward, -1 reverse


@dataclass(frozen=True)
class Step:
    path: Path  # the step's poses, same header as the planned path
    start_s: float  # m, arc length along the planned path where the step starts
    end_s: float  # m, ... and ends; the step is end_s - start_s long
    direction: int  # +1 forward, -1 reverse


def arc_lengths(poses: list[Pose2]) -> list[float]:
    """Arc length at every pose: the summed distances between consecutive poses (0 across a cusp)."""
    s = [0.0]
    for a, b in zip(poses, poses[1:], strict=False):
        s.append(s[-1] + math.hypot(b.x - a.x, b.y - a.y))
    return s


def _direction(a: Pose2, b: Pose2) -> int:
    # Forward if the robot moves along its heading, reverse if against it.
    return 1 if (b.x - a.x) * math.cos(a.yaw) + (b.y - a.y) * math.sin(a.yaw) >= 0.0 else -1


def runs(poses: list[Pose2], s: list[float] | None = None) -> list[Run]:
    """The direction runs of a resampled path, split where a pose repeats. Runs without length are dropped."""
    if s is None:
        s = arc_lengths(poses)
    out = []
    first = 0
    for i in range(1, len(poses) + 1):
        if i == len(poses) or s[i] - s[i - 1] < CUSP_TOLERANCE:
            last = i - 1
            if s[last] - s[first] >= CUSP_TOLERANCE:
                out.append(Run(first, last, s[first], s[last], _direction(poses[first], poses[first + 1])))
            first = i
    return out


def _angle_diff(a: float, b: float) -> float:
    return math.remainder(a - b, 2.0 * math.pi)


def _interpolate(poses: list[Pose2], s: list[float], run: Run, at: float) -> Pose2:
    # The pose at arc length `at` within `run`: linear in x and y, the shorter way round in yaw.
    k = run.first
    while k + 1 < run.last and s[k + 1] <= at:
        k += 1
    a, b = poses[k], poses[k + 1]
    t = min(max((at - s[k]) / (s[k + 1] - s[k]), 0.0), 1.0)
    return Pose2(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.yaw + t * _angle_diff(b.yaw, a.yaw))


def segment_poses(poses: list[Pose2], start_s: float, step_size: float) -> StepPoses | None:
    """The step from ``start_s``: ``step_size`` long, or shorter at the end of its run, and never across a cusp.

    A ``start_s`` exactly on a cusp belongs to the run after it. Returns None at or after the end of the path.
    The step's poses are the interpolated poses at both ends plus the path's poses in between, so the length of the
    polyline is exactly ``end_s - start_s``.
    """
    if not step_size > 0.0:
        raise ValueError('step_size must be > 0')
    s = arc_lengths(poses)
    start_s = max(start_s, 0.0)
    run = next((r for r in runs(poses, s) if r.start_s <= start_s < r.end_s - END_TOLERANCE), None)
    if run is None:
        return None
    end_s = min(start_s + step_size, run.end_s)
    if run.end_s - end_s < END_TOLERANCE:
        end_s = run.end_s
    inner = [poses[k] for k in range(run.first, run.last + 1) if start_s < s[k] < end_s]
    out = [_interpolate(poses, s, run, start_s), *inner, _interpolate(poses, s, run, end_s)]
    return StepPoses(out, start_s, end_s, run.direction)


@dataclass(frozen=True)
class Continuation:
    """The goal that replaces a running step (continuous driving, delivery_bot_core#68): the fresh plan from the
    robot's pose (s = 0) to the end of the next step, which starts where the running step ends."""

    poses: list[Pose2]
    next_start_s: float  # m, arc length along the fresh plan where the running step ends and the next step begins
    end_s: float  # m, ... where the next step ends; the goal's path is end_s long
    direction: int  # +1 forward, -1 reverse


def _project(poses: list[Pose2], s: list[float], run: Run, x: float, y: float) -> tuple[float, float]:
    """(arc length, distance) of the point of ``run`` closest to (x, y); ties keep the first segment."""
    best_s, best_d = run.start_s, math.inf
    for k in range(run.first, run.last):
        a, b = poses[k], poses[k + 1]
        dx, dy = b.x - a.x, b.y - a.y
        length2 = dx * dx + dy * dy
        t = 0.0 if length2 == 0.0 else min(max(((x - a.x) * dx + (y - a.y) * dy) / length2, 0.0), 1.0)
        d = math.hypot(x - (a.x + t * dx), y - (a.y + t * dy))
        if d < best_d:
            best_s, best_d = s[k] + t * (s[k + 1] - s[k]), d
    return best_s, best_d


def continuation_poses(poses: list[Pose2], step_end: Pose2, direction: int, step_size: float,
                       max_offset: float = 0.3, max_heading_error: float = 0.5) -> Continuation | None:
    """The next step joined to the running one, on a plan made from the robot's pose while it drives.

    ``step_end`` is the end pose of the running step and ``direction`` its direction. The next step begins at the
    point of the plan's first run closest to ``step_end`` and is ``step_size`` long, or shorter at the end of the
    run. Returns None (the robot then stops at the end of the running step, as without continuous driving) when the
    plan leaves ``step_end`` by more than ``max_offset`` m or ``max_heading_error`` rad, when its first run goes the
    other way, or when the run ends at ``step_end`` (the goal or a cusp is there).
    """
    if not step_size > 0.0:
        raise ValueError('step_size must be > 0')
    s = arc_lengths(poses)
    path_runs = runs(poses, s)
    if not path_runs or path_runs[0].start_s > END_TOLERANCE or path_runs[0].direction != direction:
        return None
    run = path_runs[0]
    next_start, offset = _project(poses, s, run, step_end.x, step_end.y)
    if offset > max_offset or run.end_s - next_start < END_TOLERANCE:
        return None
    heading = _interpolate(poses, s, run, next_start).yaw
    if abs(_angle_diff(heading, step_end.yaw)) > max_heading_error:
        return None
    step = segment_poses(poses, 0.0, next_start + step_size)
    if step is None:
        return None
    return Continuation(step.poses, next_start, step.end_s, step.direction)


def _to_pose2(stamped: PoseStamped) -> Pose2:
    q = stamped.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return Pose2(stamped.pose.position.x, stamped.pose.position.y, yaw)


def _to_stamped(pose: Pose2, path: Path) -> PoseStamped:
    stamped = PoseStamped()
    stamped.header = path.header
    stamped.pose.position.x = pose.x
    stamped.pose.position.y = pose.y
    stamped.pose.orientation.z = math.sin(pose.yaw / 2.0)
    stamped.pose.orientation.w = math.cos(pose.yaw / 2.0)
    return stamped


def segment(path: Path, start_s: float, step_size: float) -> Step | None:
    """:func:`segment_poses` on a planned ``nav_msgs/Path`` (planar: x, y and the yaw of each pose)."""
    step = segment_poses([_to_pose2(p) for p in path.poses], start_s, step_size)
    if step is None:
        return None
    out = Path()
    out.header = path.header
    out.poses = [_to_stamped(p, path) for p in step.poses]
    return Step(out, step.start_s, step.end_s, step.direction)
