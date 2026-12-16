"""Per-run metrics: pure functions of a run's states and the time-ordered events around it.

Every formula is documented in the package README. A metric without data is None and adds a note.
"""

import bisect
from dataclasses import asdict, dataclass
import math

from delivery_bot_evaluation import events as ev
from delivery_bot_evaluation.geometry import arc_length, Footprint, map_clearance, polyline_distance, Trajectory, wrap
from delivery_bot_evaluation.matching import match
from delivery_bot_evaluation.runs import Run

NS = 1e-9


@dataclass(frozen=True)
class Params:
    step_size: float = 0.5  # m, the executive's step (common.yaml)
    goal_tolerance: float = 0.25  # m, the executive's default
    footprint_length: float = 0.66  # m, URDF base_link collision box
    footprint_width: float = 0.54  # m
    footprint_center_x: float = 0.245  # m, box centre ahead of base_link
    match_gate: float = 1.0  # m, track-to-truth matching distance
    tracking_range: float = 8.0  # m, true objects closer than this to the robot should be tracked
    truth_sync: float = 0.06  # s, largest stamp difference to a true-object sample
    interpolation_gap: float = 0.1  # s, largest gap between truth samples to interpolate across
    collision_merge: float = 0.5  # s, contacts with the same object closer in time are one collision
    clearance_search: float = 3.0  # m, static clearance is capped here
    margin: float = 0.5  # s, events this long before/after a run are kept for interpolation

    def footprint(self) -> Footprint:
        return Footprint(self.footprint_length, self.footprint_width, self.footprint_center_x)

    def as_dict(self) -> dict:
        return asdict(self)


def _stats(values: list[float]) -> tuple[float | None, float | None]:
    if not values:
        return None, None
    return sum(values) / len(values), max(values)


def _rms(values: list[float]) -> float | None:
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else None


class _Inputs:
    """The run's events split by topic, as (stamp, data) lists in stream order."""

    def __init__(self, events: list[ev.Event]):
        self.by_topic: dict[str, list[tuple[int, object]]] = {topic: [] for topic in ev.TOPICS}
        for event in events:
            self.by_topic.setdefault(event.topic, []).append((event.stamp, event.data))

    def within(self, topic: str, start: int, end: int):
        return [(s, d) for s, d in self.by_topic[topic] if start <= s <= end]


def _intervals(run: Run):
    """(state, start, end) for every state of the run; a state lasts until the next one, the last until run end."""
    states = run.states
    for i, (stamp, state) in enumerate(states):
        end = states[i + 1][0] if i + 1 < len(states) else run.end
        yield state, stamp, end


def _entries(run: Run, value: int) -> list[tuple[int, int]]:
    """(start, end) of every stretch of consecutive states with this value."""
    out, previous = [], None
    for state, start, end in _intervals(run):
        if state.state == value:
            if previous == value:
                out[-1] = (out[-1][0], end)
            else:
                out.append((start, end))
        previous = state.state
    return out


def compute(run: Run, events: list[ev.Event], grid: ev.OccupancyMap | list[ev.OccupancyMap] | None, params: Params,
            cpu: dict[str, float] | None = None) -> tuple[dict, list[str]]:
    """Metrics of one closed run from the events between run start - margin and run end + margin (any order)."""
    notes: list[str] = []
    ordered = sorted(events, key=ev.Event.key)
    inputs = _Inputs(ordered)
    start, end = run.start, run.end
    gap = int(params.interpolation_gap * 1e9)
    truth = Trajectory(inputs.by_topic[ev.TRUTH])
    truth_in_run = truth.between(start, end)
    footprint = params.footprint()
    m: dict = {}

    # Outcome.
    final = truth.at(end, gap) or (truth_in_run[-1] if truth_in_run else None)
    goal_error = None
    if run.goal is not None and final is not None:
        goal_error = math.hypot(final.x - run.goal[0], final.y - run.goal[1])
    if final is None:
        notes.append('no /ground_truth/odom during the run')
    m['success'] = run.outcome == 'done' and goal_error is not None and goal_error <= params.goal_tolerance
    m['goal_error_m'] = goal_error
    m['time_to_goal_s'] = (end - start) * NS

    # Path length.
    driven = arc_length([(p.x, p.y) for p in truth_in_run]) if len(truth_in_run) >= 2 else None
    plans = inputs.within(ev.PLAN, start, end)
    planned = arc_length(plans[0][1]) if plans else None
    if not plans:
        notes.append('no /plan during the run')
    m['path'] = {'driven_m': driven, 'planned_m': planned,
                 'ratio': driven / planned if driven is not None and planned else None}

    # Loop counters and state times.
    last = run.last
    m['steps'], m['replans'], m['yields'] = last.step_index, last.replans, last.yields
    m['yield_time_s'] = sum((e - s) * NS for s, e in _entries(run, ev.YIELD))
    plan_times = [(e - s) * NS for s, e in _entries(run, ev.PLAN_STATE)]
    mean, peak = _stats(plan_times)
    m['planning_time'] = {'count': len(plan_times), 'mean_s': mean, 'max_s': peak}

    # Steps: from entering MOVE_ONE_STEP until the loop leaves the HALT that follows (the robot has stopped).
    moves = _move_windows(run)
    step_errors = []
    for move_start, settle_end, last_step in moves:
        if last_step:
            continue  # the final step is cut to the remaining distance
        poses = truth.between(move_start, settle_end)
        if len(poses) >= 2:
            step_errors.append(arc_length([(p.x, p.y) for p in poses]) - params.step_size)
    mean, _ = _stats(step_errors)
    m['step_length'] = {'count': len(step_errors), 'mean_error_m': mean, 'rms_error_m': _rms(step_errors),
                        'max_abs_error_m': max((abs(e) for e in step_errors), default=None)}

    # Cross-track error while moving, against the newest /plan.
    plan_stamps = [s for s, _ in inputs.by_topic[ev.PLAN]]
    cross = []
    for move_start, move_end in _entries(run, ev.MOVE_ONE_STEP):
        first = bisect.bisect_left(truth.stamps, move_start)
        last = bisect.bisect_right(truth.stamps, move_end)
        for stamp, pose in zip(truth.stamps[first:last], truth.poses[first:last], strict=True):
            i = bisect.bisect_right(plan_stamps, stamp) - 1
            if i >= 0:
                d = polyline_distance(pose.x, pose.y, inputs.by_topic[ev.PLAN][i][1])
                if d is not None:
                    cross.append(d)
    m['cross_track'] = {'count': len(cross), 'rms_m': _rms(cross), 'max_m': max(cross, default=None)}

    # Clearance.
    dynamic = []
    for stamp, objects in inputs.within(ev.OBJECTS, start, end):
        pose = truth.at(stamp, gap)
        if pose is not None and objects:
            d = footprint.distance(pose, [o.x for o in objects], [o.y for o in objects])
            dynamic.append(min(float(di) - o.radius for di, o in zip(d, objects, strict=True)))
    static = None
    grids = [] if grid is None else (list(grid) if isinstance(grid, list) else [grid])
    if grids and truth_in_run:
        static = min(map_clearance(footprint, p, _grid_at(grids, p), params.clearance_search) for p in truth_in_run)
    elif not grids:
        notes.append('no /map: static clearance not computed')
    m['clearance'] = {'dynamic_min_m': min(dynamic, default=None), 'static_min_m': static}

    # Collisions.
    merge = int(params.collision_merge * 1e9)
    last_contact: dict[str, int] = {}
    counts: dict[tuple[str, str], int] = {}
    for stamp, c in inputs.within(ev.COLLISIONS, start, end):
        previous = last_contact.get(c.other_object)
        last_contact[c.other_object] = stamp
        if previous is not None and stamp - previous <= merge:
            continue
        counts[(c.other_object, c.other_tag)] = counts.get((c.other_object, c.other_tag), 0) + 1
    m['collisions'] = {'count': sum(counts.values()),
                       'objects': [{'object': o, 'tag': t, 'count': n} for (o, t), n in sorted(counts.items())]}

    # Localization.
    pos_err, yaw_err = [], []
    for stamp, pose in inputs.within(ev.POSE, start, end):
        true = truth.at(stamp, gap)
        if true is not None:
            pos_err.append(math.hypot(pose.x - true.x, pose.y - true.y))
            yaw_err.append(abs(wrap(pose.yaw - true.yaw)))
    pm, px = _stats(pos_err)
    ym, yx = _stats(yaw_err)
    m['localization'] = {'count': len(pos_err), 'mean_position_error_m': pm, 'max_position_error_m': px,
                         'mean_yaw_error_rad': ym, 'max_yaw_error_rad': yx}

    m['odometry'] = _odometry(inputs.within(ev.ODOM, start, end), truth, gap)
    m['tracking'] = _tracking(inputs, truth, start, end, gap, params)
    m['cpu_s'] = cpu
    for topic in (ev.POSE, ev.TRACKS):
        if not inputs.within(topic, start, end):
            notes.append(f'no {topic} during the run')
    return m, notes


def _grid_at(grids: list[ev.OccupancyMap], pose) -> ev.OccupancyMap:
    """The newest map that contains `pose` (a chunked map's windows, delivery_bot_core#73), else the newest."""
    for grid in reversed(grids):
        rows, cols = grid.occupied.shape
        if (0 <= pose.x - grid.origin.x < cols * grid.resolution
                and 0 <= pose.y - grid.origin.y < rows * grid.resolution):
            return grid
    return grids[-1]


def _move_windows(run: Run):
    """(move start, settle end, final step) per MOVE_ONE_STEP entry. Settle end is the first later state that is
    neither MOVE_ONE_STEP nor HALT; a final step is one the run ends after (DONE/FAILED or run end)."""
    out = []
    states = run.states
    i = 0
    while i < len(states):
        stamp, state = states[i]
        if state.state != ev.MOVE_ONE_STEP or (i > 0 and states[i - 1][1].state == ev.MOVE_ONE_STEP):
            i += 1
            continue
        j = i + 1
        while j < len(states) and states[j][1].state in (ev.MOVE_ONE_STEP, ev.HALT):
            j += 1
        if j < len(states):
            settle, final = states[j][0], states[j][1].state in ev.TERMINAL
        else:
            settle, final = run.end, True
        out.append((stamp, settle, final))
        i = j
    return out


def _odometry(odom, truth: Trajectory, gap: int) -> dict:
    """/odom aligned to the truth at its first sample in the run: T = truth_0 * odom_0^-1 applied to every sample."""
    out = {'final_position_error_m': None, 'final_yaw_error_rad': None, 'max_position_error_m': None,
           'drift_per_metre': None}
    anchored = ((stamp, pose, truth.at(stamp, gap)) for stamp, pose in odom)
    anchor = next((a for a in anchored if a[2] is not None), None)
    if anchor is None:
        return out
    s0, o0, t0 = anchor
    dyaw = wrap(t0.yaw - o0.yaw)
    c, s = math.cos(dyaw), math.sin(dyaw)
    errors, final, path = [], None, [(t0.x, t0.y)]
    for stamp, o in odom:
        if stamp < s0:
            continue
        true = truth.at(stamp, gap)
        if true is None:
            continue
        x = t0.x + c * (o.x - o0.x) - s * (o.y - o0.y)
        y = t0.y + s * (o.x - o0.x) + c * (o.y - o0.y)
        err = math.hypot(x - true.x, y - true.y)
        errors.append(err)
        final = (err, abs(wrap(o.yaw + dyaw - true.yaw)))
        path.append((true.x, true.y))
    distance = arc_length(path)
    out['final_position_error_m'], out['final_yaw_error_rad'] = final
    out['max_position_error_m'] = max(errors)
    out['drift_per_metre'] = final[0] / distance if distance > 0.0 else None
    return out


def _tracking(inputs: _Inputs, truth: Trajectory, start: int, end: int, gap: int, params: Params) -> dict:
    objects = inputs.by_topic[ev.OBJECTS]
    object_stamps = [s for s, _ in objects]
    sync = int(params.truth_sync * 1e9)
    frames = matches = false_tracks = missed = 0
    errors = []
    for stamp, tracks in inputs.within(ev.TRACKS, start, end):
        robot = truth.at(stamp, gap)
        i = bisect.bisect_left(object_stamps, stamp)
        best = min((k for k in (i - 1, i) if 0 <= k < len(objects)), key=lambda k: abs(object_stamps[k] - stamp),
                   default=None)
        if robot is None or best is None or abs(object_stamps[best] - stamp) > sync:
            continue
        truths = objects[best][1]
        pairs, unmatched_tracks, unmatched_truths = match(tracks, truths, params.match_gate)
        frames += 1
        matches += len(pairs)
        errors += [d for _, _, d in pairs]
        false_tracks += len(unmatched_tracks)
        missed += sum(1 for t in unmatched_truths
                      if math.hypot(t.x - robot.x, t.y - robot.y) <= params.tracking_range)
    return {'frames': frames, 'matches': matches, 'position_rmse_m': _rms(errors), 'false_tracks': false_tracks,
            'missed_tracks': missed, 'false_per_frame': false_tracks / frames if frames else None,
            'missed_per_frame': missed / frames if frames else None}
