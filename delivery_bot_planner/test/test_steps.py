"""segment() on straight, S-curve and U-turn paths, resampled the way the planner does it."""

import math

from nav_msgs.msg import Path
import pytest

from delivery_bot_planner.steps import (
    _to_stamped,
    arc_lengths,
    continuation_poses,
    Pose2,
    runs,
    segment,
    segment_poses,
)

RES = 0.05
STEP = 0.5


def advance(p: Pose2, curvature: float, length: float) -> Pose2:
    # Constant-curvature motion of signed length (< 0 = reverse), as delivery_bot_geometry::advance.
    dtheta = curvature * length
    if abs(dtheta) < 1e-12:
        chord = length
    else:
        chord = length * math.sin(dtheta / 2.0) / (dtheta / 2.0)
    heading = p.yaw + dtheta / 2.0
    return Pose2(p.x + chord * math.cos(heading), p.y + chord * math.sin(heading), p.yaw + dtheta)


def resampled(start: Pose2, segments: list[tuple[float, float]]) -> list[Pose2]:
    """Poses of (curvature, signed length) segments, uniform per direction run, cusp poses repeated."""
    groups: list[list[tuple[float, float]]] = []
    for seg in segments:
        if groups and (groups[-1][-1][1] < 0) == (seg[1] < 0):
            groups[-1].append(seg)
        else:
            groups.append([seg])
    poses = []
    pose = start
    for group in groups:
        total = sum(abs(length) for _, length in group)
        steps = max(1, math.ceil(total / RES - 1e-9))
        for k in range(steps + 1):
            s = total * k / steps
            p, travelled = pose, 0.0
            for curvature, length in group:
                d = min(abs(length), s - travelled)
                if d <= 0.0:
                    break
                p = advance(p, curvature, math.copysign(d, length))
                travelled += abs(length)
            poses.append(p)
        pose = poses[-1]
    return poses


def all_steps(poses: list[Pose2]):
    steps, s = [], 0.0
    while (step := segment_poses(poses, s, STEP)) is not None:
        steps.append(step)
        s = step.end_s
    return steps


def polyline_length(poses: list[Pose2]) -> float:
    return arc_lengths(poses)[-1]


def test_straight_path_gives_exact_steps():
    poses = resampled(Pose2(1.0, 2.0, 0.0), [(0.0, 2.3)])
    steps = all_steps(poses)
    assert [round(st.end_s - st.start_s, 12) for st in steps] == [0.5, 0.5, 0.5, 0.5, 0.3]
    for st in steps:
        assert st.direction == 1
        assert polyline_length(st.poses) == pytest.approx(st.end_s - st.start_s, abs=1e-12)
    assert steps[-1].poses[-1] == poses[-1]
    assert steps[0].poses[0] == poses[0]


def test_s_curve_steps_follow_the_path():
    poses = resampled(Pose2(0.0, 0.0, 0.3), [(0.8, 1.7), (-0.8, 1.9), (0.0, 0.6)])
    steps = all_steps(poses)
    total = arc_lengths(poses)[-1]
    assert sum(st.end_s - st.start_s for st in steps) == pytest.approx(total, abs=1e-12)
    for st in steps[:-1]:
        assert st.end_s - st.start_s == pytest.approx(STEP, abs=1e-12)
    # Consecutive steps join: the end pose of one is the start pose of the next.
    for a, b in zip(steps, steps[1:], strict=False):
        assert a.poses[-1] == b.poses[0]


def test_u_turn_never_crosses_a_cusp():
    # Forward 1.2 m, reverse arc 1.0 m, forward 0.7 m: three runs.
    poses = resampled(Pose2(4.0, 5.0, 0.0), [(0.8, 1.2), (-0.8, -1.0), (0.8, 0.7)])
    assert [r.direction for r in runs(poses)] == [1, -1, 1]
    steps = all_steps(poses)
    # A run's last piece is what is left of it, measured along the 5 cm chords (on these R = 1.25 m arcs each chord
    # is 3 um shorter than its arc, so a 1.0 m run measures 0.99993 m).
    lengths = [st.end_s - st.start_s for st in steps]
    assert lengths == pytest.approx([0.5, 0.5, 0.2, 0.5, 0.5, 0.5, 0.2], abs=1e-3)
    # Steps 2, 4 and 6 end their runs; the others are cut from the middle of a run and exact.
    assert [lengths[i] for i in (0, 1, 3, 5)] == pytest.approx([0.5] * 4, abs=1e-12)
    assert [st.direction for st in steps] == [1, 1, 1, -1, -1, 1, 1]
    for st in steps:
        r = next(r for r in runs(poses) if r.start_s <= st.start_s < r.end_s)
        assert st.end_s <= r.end_s + 1e-12
    # In a reverse step the robot moves against its heading.
    reverse = steps[3]
    a, b = reverse.poses[0], reverse.poses[1]
    assert (b.x - a.x) * math.cos(a.yaw) + (b.y - a.y) * math.sin(a.yaw) < 0.0


def test_start_mid_path_on_a_cusp_and_at_the_end():
    poses = resampled(Pose2(0.0, 0.0, 0.0), [(0.0, 1.2), (0.0, -1.0)])
    mid = segment_poses(poses, 0.33, STEP)
    assert mid.start_s == 0.33
    assert mid.end_s == pytest.approx(0.83, abs=1e-12)
    assert mid.poses[0].x == pytest.approx(0.33, abs=1e-12)
    # 1.2 is the cusp: the step belongs to the reverse run.
    on_cusp = segment_poses(poses, 1.2, STEP)
    assert on_cusp.direction == -1
    assert on_cusp.end_s == pytest.approx(1.7, abs=1e-12)
    assert on_cusp.poses[-1].x == pytest.approx(0.7, abs=1e-12)
    assert segment_poses(poses, 2.2, STEP) is None
    assert segment_poses(poses, 5.0, STEP) is None
    assert segment_poses(poses, -1.0, STEP).start_s == 0.0
    with pytest.raises(ValueError):
        segment_poses(poses, 0.0, 0.0)


def test_degenerate_paths():
    assert segment_poses([Pose2(1.0, 1.0, 0.0)], 0.0, STEP) is None
    assert segment_poses([], 0.0, STEP) is None


def test_nav_msgs_wrapper():
    poses = resampled(Pose2(1.0, 2.0, 0.4), [(0.5, 1.4)])
    path = Path()
    path.header.frame_id = 'map'
    path.poses = [_to_stamped(p, path) for p in poses]
    step = segment(path, 0.0, STEP)
    assert step.path.header.frame_id == 'map'
    assert step.direction == 1
    assert step.end_s == pytest.approx(STEP, abs=1e-12)
    first, last = step.path.poses[0].pose, step.path.poses[-1].pose
    assert first.position.x == pytest.approx(1.0, abs=1e-12)
    expected = segment_poses(poses, 0.0, STEP).poses[-1]
    assert last.position.x == pytest.approx(expected.x, abs=1e-12)
    assert 2.0 * math.atan2(last.orientation.z, last.orientation.w) == pytest.approx(expected.yaw, abs=1e-12)
    assert segment(path, 10.0, STEP) is None


# ---- continuation_poses (delivery_bot_core#68) ----------------------------------------------------------------------


def test_continuation_joins_the_next_step_to_the_running_one():
    # Plan made 0.2 m into a step that ends at x = 0.5: the next step runs from 0.3 to 0.8 m along the plan.
    poses = resampled(Pose2(0.2, 0.0, 0.0), [(0.0, 3.0)])
    c = continuation_poses(poses, Pose2(0.5, 0.0, 0.0), 1, STEP)
    assert c is not None
    assert c.next_start_s == pytest.approx(0.3)
    assert c.end_s == pytest.approx(0.8)
    assert c.direction == 1
    assert (c.poses[0].x, c.poses[-1].x) == (pytest.approx(0.2), pytest.approx(1.0))
    assert arc_lengths(c.poses)[-1] == pytest.approx(0.8)


def test_continuation_follows_a_curve_and_tolerates_a_small_offset():
    poses = resampled(Pose2(0.0, 0.0, 0.0), [(0.0, 0.3), (0.8, 2.0)])
    end = segment_poses(poses, 0.0, 0.5).poses[-1]
    shifted = Pose2(end.x - 0.05 * math.sin(end.yaw), end.y + 0.05 * math.cos(end.yaw), end.yaw + 0.05)
    c = continuation_poses(poses, shifted, 1, STEP)
    assert c is not None
    assert c.next_start_s == pytest.approx(0.5, abs=1e-3)
    assert c.end_s == pytest.approx(1.0, abs=1e-3)


def test_continuation_ends_at_the_run_end():
    poses = resampled(Pose2(0.0, 0.0, 0.0), [(0.0, 0.8)])
    c = continuation_poses(poses, Pose2(0.5, 0.0, 0.0), 1, STEP)
    assert c is not None and c.end_s == pytest.approx(0.8)
    # The plan ends where the running step ends (the goal is there): no next step.
    assert continuation_poses(poses, Pose2(0.8, 0.0, 0.0), 1, STEP) is None


def test_no_continuation_across_a_cusp_or_against_the_direction():
    poses = resampled(Pose2(0.0, 0.0, 0.0), [(0.0, 0.5), (0.0, -1.0)])
    assert continuation_poses(poses, Pose2(0.5, 0.0, 0.0), 1, STEP) is None  # the run reverses at the step end
    reverse = resampled(Pose2(0.0, 0.0, 0.0), [(0.0, -2.0)])
    assert continuation_poses(reverse, Pose2(-0.5, 0.0, 0.0), 1, STEP) is None
    c = continuation_poses(reverse, Pose2(-0.5, 0.0, 0.0), -1, STEP)
    assert c is not None and c.direction == -1 and c.end_s == pytest.approx(1.0)


def test_no_continuation_when_the_plan_left_the_step():
    poses = resampled(Pose2(0.0, 0.0, 0.0), [(0.0, 3.0)])
    assert continuation_poses(poses, Pose2(0.5, 0.4, 0.0), 1, STEP) is None  # 0.4 m beside the plan
    assert continuation_poses(poses, Pose2(0.5, 0.0, 1.0), 1, STEP) is None  # heading 1 rad off
    assert continuation_poses(poses, Pose2(0.5, 0.2, 0.0), 1, STEP, max_offset=0.3) is not None
    assert continuation_poses([], Pose2(0.0, 0.0, 0.0), 1, STEP) is None
    with pytest.raises(ValueError):
        continuation_poses(poses, Pose2(0.5, 0.0, 0.0), 1, 0.0)


# ---- every step passes the step controller's reference check (delivery_bot_core#84) --------------------------------

MAX_DEVIATION = 0.02  # m, as delivery_bot_step_controller/src/reference.rs


def rebuild_error(poses: list[Pose2]) -> float:
    """The step controller's reference check (``Reference::from_poses``) ported: every interval becomes the arc whose
    chord it is and whose turn is the yaw change, the arcs are chained from the first pose, and the result is the
    largest distance of a rebuilt pose to its pose. The controller refuses a step above MAX_DEVIATION."""
    rebuilt, worst = poses[0], 0.0
    for a, b in zip(poses, poses[1:], strict=False):
        chord = math.hypot(b.x - a.x, b.y - a.y)
        if chord < 1e-6:
            continue
        turn = math.remainder(b.yaw - a.yaw, 2.0 * math.pi)
        mean = a.yaw + 0.5 * turn
        direction = 1.0 if (b.x - a.x) * math.cos(mean) + (b.y - a.y) * math.sin(mean) >= 0.0 else -1.0
        half = 0.5 * turn
        sinc = 1.0 - half * half / 6.0 if abs(half) < 1e-4 else math.sin(half) / half
        length = direction * chord / sinc
        rebuilt = advance(rebuilt, turn / length, length)
        worst = max(worst, math.hypot(rebuilt.x - b.x, rebuilt.y - b.y))
    return worst


# Spawn_East -> Goal_West on the Augsburg map (offline, common.yaml): the first plan's kinematic part ends at the
# subgoal (110.36, -20.69) on the window edge, poses[14]; the route guide follows without kinematics (on the 2D route,
# yaw = the route direction over 2 m). The step controller refused the steps across it in every CitySim run.
AUGSBURG_SUBGOAL = 14
AUGSBURG = [Pose2(*p) for p in [
    (111.022347, -20.919351, 2.808401), (110.975119, -20.903005, 2.808401), (110.927891, -20.886660, 2.808401),
    (110.880663, -20.870315, 2.808401), (110.833436, -20.853969, 2.808401), (110.786208, -20.837624, 2.808401),
    (110.738980, -20.821279, 2.808401), (110.691752, -20.804933, 2.808401), (110.644524, -20.788588, 2.808401),
    (110.597296, -20.772243, 2.808401), (110.550068, -20.755898, 2.808401), (110.502840, -20.739552, 2.808401),
    (110.455612, -20.723207, 2.808401), (110.408340, -20.706993, 2.823312), (110.360573, -20.692307, 2.863293),
    (110.310573, -20.692307, 2.863293), (110.260573, -20.692307, 2.863293), (110.210573, -20.692307, 2.863293),
    (110.160573, -20.692307, 2.863293), (110.110573, -20.692307, 2.863293), (110.079323, -20.661057, 2.863293),
    (110.048073, -20.629807, 2.863293), (110.016823, -20.598557, 2.863293), (109.985573, -20.567307, 2.863293),
    (109.954323, -20.536057, 2.863293), (109.923073, -20.504807, 2.863293), (109.891823, -20.473557, 2.863293),
    (109.860573, -20.442307, 2.863293),
]]


def with_route_marker(poses: list[Pose2], kinematic_end: int) -> list[Pose2]:
    """The poses as the planner emits them since delivery_bot_core#84: the kinematic part's end pose repeated before
    the route guide."""
    return poses[:kinematic_end + 1] + poses[kinematic_end:]


def executive_steps(plan: list[Pose2]):
    """Every step the executive builds from a fresh plan: the first step (from HALT) and the joined next step for
    running steps that end 0.05 .. 0.8 m along the plan (continuous driving)."""
    steps = [segment_poses(plan, 0.0, STEP)]
    s = arc_lengths(plan)
    for k in range(1, len(plan)):
        if s[k] > 0.8:
            break
        c = continuation_poses(plan, plan[k], 1, STEP)
        if c is not None:
            steps.append(c)
    return [step for step in steps if step is not None]


def plans_along(poses: list[Pose2]):
    """The plans from every pose of a route the planner keeps (reused, delivery_bot_core#67): its suffixes."""
    return [poses[i:] for i in range(len(poses) - 1)]


def test_steps_into_the_route_guide_fail_the_reference_check():
    # The regression of delivery_bot_core#84: without the marker the executive's step runs into the route guide, whose
    # yaws don't match its motion (2.86 rad while it moves at pi, then 3/4 pi).
    worst = max(rebuild_error(step.poses) for plan in plans_along(AUGSBURG) for step in executive_steps(plan))
    assert worst > 0.05
    step = segment_poses(AUGSBURG[AUGSBURG_SUBGOAL - 4:], 0.0, STEP)
    assert rebuild_error(step.poses) > MAX_DEVIATION


def test_no_step_leaves_the_kinematic_part():
    poses = with_route_marker(AUGSBURG, AUGSBURG_SUBGOAL)
    subgoal = AUGSBURG[AUGSBURG_SUBGOAL]
    for plan in plans_along(poses[:AUGSBURG_SUBGOAL + 1]):
        plan = plan + poses[AUGSBURG_SUBGOAL + 1:]
        for step in executive_steps(plan):
            assert rebuild_error(step.poses) <= MAX_DEVIATION
            assert not set(step.poses) & set(AUGSBURG[AUGSBURG_SUBGOAL + 1:])  # no route guide pose
    # A running step that ends at the subgoal has no next step: the robot stops there and plans again.
    assert continuation_poses(poses[AUGSBURG_SUBGOAL - 5:], subgoal, 1, STEP) is None


ROUTE_GUIDE = [(0.6, 0.0), (0.6, 0.3), (0.9, 0.3), (1.2, 0.55), (1.5, 0.55)]  # an 8-connected route, offsets in m


@pytest.mark.parametrize('segments', [
    [(0.0, 2.0)],
    [(0.8, 1.2), (0.0, 0.4), (-0.8, 1.5)],
    [(0.0, -0.6), (-0.8, -0.7), (0.8, 2.2)],  # reverse out, cusp, forward
    [(0.8, 0.9), (0.0, 0.03), (-0.8, 0.9), (0.0, 0.5)],
    [(0.0, 1.0), (0.8, -0.8), (0.0, 1.3)],  # ends reversing: the marker is the cusp too
])
def test_every_executive_step_passes_the_reference_check(segments):
    """Property: on a planned path (kinematic part resampled as the planner does it, then the marker and a route guide
    without kinematics), every step the executive builds from the plan from any of its poses passes the reference
    check."""
    kinematic = resampled(Pose2(1.0, -2.0, 0.4), segments)
    end = kinematic[-1]
    c, s = math.cos(end.yaw), math.sin(end.yaw)
    route = [Pose2(end.x + c * dx - s * dy, end.y + s * dx + c * dy, end.yaw + 0.3) for dx, dy in ROUTE_GUIDE]
    for plan in plans_along(kinematic):
        plan = plan + [end] + route
        for direction in (1, -1):
            s_plan = arc_lengths(plan)
            ends = [plan[k] for k in range(1, len(plan)) if s_plan[k] <= 0.8]
            steps = [segment_poses(plan, 0.0, STEP)] + [continuation_poses(plan, e, direction, STEP) for e in ends]
            for step in steps:
                if step is not None:
                    assert rebuild_error(step.poses) <= MAX_DEVIATION
