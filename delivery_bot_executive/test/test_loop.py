"""Every transition of the grid-step loop, with scripted events instead of ROS."""

import dataclasses

import pytest

from delivery_bot_executive.loop import (
    CancelPlan,
    CancelStep,
    Config,
    Error,
    ExecuteStep,
    Finish,
    Goal,
    GridStepLoop,
    Plan,
    PlanResult,
    PublishState,
    State,
    StepResult,
    UpdateCostmap,
)
from delivery_bot_executive.yield_check import Track
from delivery_bot_executive.zones import ZoneGrid, ZoneLayer
from delivery_bot_planner.steps import Pose2

SCAN, STEREO, TRACKS = '/scan/filtered', '/stereo/points', '/tracked_obstacles'
GOAL = Goal(Pose2(3.0, 0.0, 0.0), 0.0, handle='g1')


def straight(x0: float, x1: float) -> PlanResult:
    n = round((x1 - x0) / 0.05)
    poses = [Pose2(x0 + (x1 - x0) * i / n, 0.0, 0.0) for i in range(n + 1)]
    return PlanResult(True, poses, x1 - x0)


class Run:
    """Drives a loop and records every effect."""

    def __init__(self, **config):
        self.loop = GridStepLoop(Config(**config))
        self.t = 0.0
        self.x = 0.0
        self.effects = []

    def do(self, effects):
        self.effects += effects
        return effects

    def states(self):
        return [e.state for e in self.effects if isinstance(e, PublishState)]

    def last(self, kind):
        return [e for e in self.effects if isinstance(e, kind)][-1]

    def start(self, goal=GOAL):
        self.goal = goal
        self.do(self.loop.pose(Pose2(self.x, 0.0, 0.0)))
        return self.do(self.loop.start(goal, self.t))

    def halt(self, speed=0.0, duration=0.3):
        """Odometry at 50 Hz for `duration` s."""
        out = []
        for _ in range(round(duration / 0.02)):
            self.t += 0.02
            out += self.do(self.loop.odom(self.t, speed))
        return out

    def perceive(self, topics=(SCAN, STEREO), tracks=()):
        self.t += 0.05
        out = []
        for topic in topics:
            out += self.do(self.loop.input(topic, self.t))
        out += self.do(self.loop.obstacles(self.t, list(tracks)))
        return out

    def step_ok(self):
        step = self.last(ExecuteStep).step
        self.x += step.end_s - step.start_s
        self.t += 2.0
        self.do(self.loop.pose(Pose2(self.x, 0.0, 0.0)))
        return self.do(self.loop.step_done(StepResult(True, travelled=step.end_s - step.start_s)))

    def cycle(self):
        """One full cycle with nothing in the way: halt, perceive, costmap, plan, step."""
        self.halt()
        self.perceive()
        self.do(self.loop.costmap_done(True))
        self.do(self.loop.plan_done(straight(self.x, self.goal.pose.x)))
        return self.step_ok()


def test_starts_idle_and_a_goal_halts_first():
    run = Run()
    assert run.loop.state == State.IDLE
    run.start()
    assert run.states() == [State.HALT]
    assert run.loop.waiting_for() == (0.0, 'robot at rest (/odom)')


def test_halt_needs_slow_odometry_for_the_whole_duration():
    run = Run()
    run.start()
    run.halt(speed=0.03, duration=1.0)  # too fast
    assert run.loop.state == State.HALT
    run.halt(speed=0.01, duration=0.1)  # slow, but not long enough
    assert run.loop.state == State.HALT
    run.halt(speed=0.01, duration=0.12)
    assert run.loop.state == State.PERCEIVE


def test_halt_restarts_when_the_robot_moves_again():
    run = Run()
    run.start()
    run.halt(speed=0.0, duration=0.1)
    run.halt(speed=0.1, duration=0.02)
    run.halt(speed=0.0, duration=0.18)
    assert run.loop.state == State.HALT
    run.halt(speed=0.0, duration=0.04)
    assert run.loop.state == State.PERCEIVE


def test_halt_waits_for_the_pose():
    run = Run()
    run.do(run.loop.start(GOAL, 0.0))  # no pose yet
    run.halt()
    assert run.loop.state == State.HALT
    assert run.loop.waiting_for()[1] == 'robot pose (map -> base_link)'
    run.do(run.loop.pose(Pose2(0.0, 0.0, 0.0)))
    assert run.loop.state == State.PERCEIVE


def test_goal_within_tolerance_is_done_without_moving():
    run = Run()
    run.x = 2.8
    run.start()
    run.halt()
    assert run.states() == [State.HALT, State.DONE]
    finish = run.last(Finish)
    assert (finish.success, finish.error, finish.steps, finish.goal) == (True, Error.NONE, 0, GOAL)
    assert run.loop.goal is None


def test_the_goal_tolerance_comes_from_the_goal_if_set():
    run = Run()
    run.x = 2.0
    run.start(Goal(Pose2(3.0, 0.0, 0.0), 1.5))
    run.halt()
    assert run.loop.state == State.DONE


def test_perceive_waits_for_messages_from_after_the_halt():
    run = Run()
    run.start()
    run.do(run.loop.input(SCAN, 0.01))  # before the robot was still
    run.halt()
    assert run.loop.state == State.PERCEIVE
    assert run.loop.waiting_for()[1] == ', '.join(sorted([SCAN, STEREO, TRACKS]))
    run.t += 0.05
    run.do(run.loop.input(SCAN, run.t))
    run.do(run.loop.input(STEREO, run.t))
    assert run.loop.waiting_for()[1] == TRACKS
    run.do(run.loop.obstacles(run.t, []))
    assert run.loop.state == State.UPDATE_MAP
    assert isinstance(run.effects[-1], UpdateCostmap)


def test_messages_received_during_the_halt_count():
    run = Run()
    run.start()
    run.halt(duration=0.1)
    run.perceive()  # still in HALT, but after the robot stopped
    run.halt(duration=0.2)
    assert run.loop.state == State.UPDATE_MAP


def test_disabled_inputs_are_not_awaited():
    run = Run(perceive_topics=(), update_costmap=False)
    run.start()
    run.halt()
    assert run.states() == [State.HALT, State.PERCEIVE, State.PLAN]
    assert run.last(Plan).goal == GOAL


def test_full_run_to_the_goal():
    run = Run()
    run.start()
    for _ in range(6):
        run.cycle()
    run.halt()
    cycle = [State.HALT, State.PERCEIVE, State.UPDATE_MAP, State.PLAN, State.MOVE_ONE_STEP]
    assert run.states() == cycle * 6 + [State.HALT, State.DONE]
    finish = run.last(Finish)
    assert (finish.success, finish.steps, finish.replans, finish.yields) == (True, 6, 5, 0)
    steps = [e for e in run.effects if isinstance(e, ExecuteStep)]
    assert [round(e.step.end_s - e.step.start_s, 9) for e in steps] == [0.5] * 6
    assert all(e.step_size == 0.5 and e.max_speed == 0.5 for e in steps)


def test_last_step_is_shorter():
    run = Run()
    run.start(Goal(Pose2(0.7, 0.0, 0.0), 0.05))
    run.cycle()
    run.cycle()
    run.halt()
    steps = [e.step for e in run.effects if isinstance(e, ExecuteStep)]
    assert [round(s.end_s - s.start_s, 9) for s in steps] == [0.5, 0.2]
    assert run.loop.state == State.DONE


def test_distance_remaining():
    run = Run()
    run.start()
    assert run.loop.distance_remaining() == pytest.approx(3.0)  # straight line before the first plan
    run.halt()
    run.perceive()
    run.do(run.loop.costmap_done(True))
    run.do(run.loop.plan_done(PlanResult(True, straight(0.0, 3.0).poses, 3.4)))
    assert run.loop.distance_remaining() == pytest.approx(3.4)
    run.step_ok()
    assert run.loop.distance_remaining() == pytest.approx(2.9)


def test_costmap_failure_retries_then_fails():
    run = Run()
    run.start()
    for i in range(3):
        run.halt()
        run.perceive()
        assert run.loop.state == State.UPDATE_MAP
        run.do(run.loop.costmap_done(False, 'no map'))
        assert run.loop.state == (State.HALT if i < 2 else State.FAILED)
    finish = run.last(Finish)
    assert (finish.success, finish.error) == (False, Error.INTERNAL)
    assert 'no map' in finish.message


def test_plan_failure_reperceives_then_fails_with_no_path():
    run = Run()
    run.start()
    for i in range(3):
        run.halt()
        run.perceive()
        run.do(run.loop.costmap_done(True))
        run.do(run.loop.plan_done(PlanResult(False, message='no path')))
        assert run.loop.state == (State.HALT if i < 2 else State.FAILED)
    finish = run.last(Finish)
    assert (finish.error, finish.replans) == (Error.NO_PATH, 2)


def test_a_successful_plan_resets_the_failure_count():
    run = Run(max_replan_failures=2)
    run.start()
    for result in (PlanResult(False), straight(0.0, 3.0), PlanResult(False)):
        run.halt()
        run.perceive()
        run.do(run.loop.costmap_done(True))
        run.do(run.loop.plan_done(result))
        if result.ok:
            run.step_ok()
    assert run.loop.state == State.HALT


def test_unusable_path_fails():
    run = Run()
    run.start()
    run.halt()
    run.perceive()
    run.do(run.loop.costmap_done(True))
    run.do(run.loop.plan_done(PlanResult(True, [Pose2(0.0, 0.0, 0.0)], 0.0)))
    assert run.last(Finish).error == Error.INTERNAL


CROSSING = Track(4, 0.6, 2.0, 0.0, -1.0, 0.3)  # crosses the next step within its duration
PARKED = Track(5, 0.8, 0.0, 0.0, 0.0, 0.3)  # parked on the next step


def plan_with(run, tracks):
    run.halt()
    run.perceive(tracks=tracks)
    run.do(run.loop.costmap_done(True))
    run.do(run.loop.plan_done(straight(run.x, 3.0)))


def test_crossing_track_yields_and_perceives_again():
    run = Run()
    run.start()
    plan_with(run, [CROSSING])
    assert run.states()[-2:] == [State.YIELD, State.PERCEIVE]
    assert run.loop.yields == 1
    assert 'track 4' in run.last(PublishState).detail or 'track 4' in run.effects[-2].detail
    # Gone in the next perception: map, plan, move.
    run.perceive(tracks=[])
    run.do(run.loop.costmap_done(True))
    run.do(run.loop.plan_done(straight(0.0, 3.0)))
    assert run.loop.state == State.MOVE_ONE_STEP
    assert run.loop.replans == 1


def test_yield_needs_fresh_perception():
    run = Run()
    run.start()
    plan_with(run, [CROSSING])
    # Same stamps again don't count.
    run.do(run.loop.input(SCAN, run.t))
    run.do(run.loop.input(STEREO, run.t))
    run.do(run.loop.obstacles(run.t, []))
    assert run.loop.state == State.PERCEIVE


def test_parked_track_yields_until_it_is_left_to_the_costmap():
    run = Run()
    run.start()
    plan_with(run, [PARKED])
    assert run.loop.state == State.PERCEIVE  # yielded
    t_parked = run.t
    while run.t - t_parked < 2.0:
        run.perceive(tracks=[PARKED])
        run.do(run.loop.costmap_done(True))
        run.do(run.loop.plan_done(straight(0.0, 3.0)))
    run.perceive(tracks=[PARKED])
    run.do(run.loop.costmap_done(True))
    run.do(run.loop.plan_done(straight(0.0, 3.0)))
    assert run.loop.state == State.MOVE_ONE_STEP


def test_yield_timeout_fails_blocked():
    run = Run(stationary_timeout=1000.0, yield_timeout=5.0)
    run.start()
    plan_with(run, [PARKED])
    while run.loop.state != State.FAILED:
        run.t += 0.5
        run.do(run.loop.tick(run.t))
        run.perceive(tracks=[PARKED])
        run.do(run.loop.costmap_done(True))
        run.do(run.loop.plan_done(straight(0.0, 3.0)))
        assert run.t < 10.0
    finish = run.last(Finish)
    assert finish.error == Error.BLOCKED
    assert finish.yields > 1


def test_no_yield_check_without_the_tracks_topic():
    run = Run(perceive_topics=(SCAN,))
    run.start()
    run.do(run.loop.obstacles(0.0, [PARKED]))
    run.halt()
    run.perceive(topics=(SCAN,))
    run.do(run.loop.costmap_done(True))
    run.do(run.loop.plan_done(straight(0.0, 3.0)))
    assert run.loop.state == State.MOVE_ONE_STEP


def test_step_failure_replans_then_fails_blocked():
    run = Run()
    run.start()
    for i in range(3):
        plan_with(run, [])
        run.do(run.loop.step_done(StepResult(False, message='tracking lost')))
        assert run.loop.state == (State.HALT if i < 2 else State.FAILED)
    finish = run.last(Finish)
    assert (finish.error, finish.steps) == (Error.BLOCKED, 0)
    assert 'tracking lost' in finish.message


def test_steps_without_progress_fail_blocked():
    # The planner keeps returning a path whose first run is shorter than the controller's tolerance: the step
    # "succeeds" without moving, the pose doesn't change, and the next plan is the same (delivery_bot_core#43).
    micro = PlanResult(True, [Pose2(0.0, 0.0, 0.0), Pose2(0.026, 0.0, 0.0), Pose2(0.026, 0.0, 0.0),
                              Pose2(-0.5, 0.0, 0.0)], 0.552)
    run = Run()
    run.start()
    for i in range(3):
        run.halt()
        run.perceive()
        run.do(run.loop.costmap_done(True))
        run.do(run.loop.plan_done(micro))
        assert round(run.last(ExecuteStep).step.end_s, 9) == 0.026
        run.do(run.loop.step_done(StepResult(True, travelled=0.0)))
        assert run.loop.state == (State.HALT if i < 2 else State.FAILED)
    finish = run.last(Finish)
    assert (finish.error, finish.steps) == (Error.BLOCKED, 0)
    assert 'no progress (0.000 m of 0.026 m)' in finish.message


def test_short_steps_that_move_count():
    run = Run()
    run.start(Goal(Pose2(0.53, 0.0, 0.0), 0.01))
    run.cycle()
    run.halt()
    run.perceive()
    run.do(run.loop.costmap_done(True))
    run.do(run.loop.plan_done(straight(0.5, 0.53)))
    run.do(run.loop.step_done(StepResult(True, travelled=0.02)))  # 0.03 m step, 0.02 m >= half of it
    assert run.loop.steps == 2
    assert run.loop.state == State.HALT


def test_unknown_travel_is_not_checked():
    run = Run()
    run.start()
    plan_with(run, [])
    run.do(run.loop.step_done(StepResult(True)))
    assert run.loop.steps == 1


def test_new_goal_during_a_step_cancels_it_and_waits_for_the_result():
    run = Run()
    run.start()
    plan_with(run, [])
    goal2 = Goal(Pose2(-2.0, 0.0, 0.0), 0.0, handle='g2')
    effects = run.do(run.loop.start(goal2, run.t))
    assert effects == [CancelStep()]
    assert run.loop.state == State.MOVE_ONE_STEP
    effects = run.do(run.loop.step_done(StepResult(False, cancelled=True)))
    finish = effects[0]
    assert (finish.goal, finish.error) == (GOAL, Error.CANCELLED)
    assert run.loop.state == State.HALT
    assert run.loop.goal == goal2
    assert (run.loop.steps, run.loop.replans) == (0, 0)


def test_new_goal_during_planning_cancels_the_plan():
    run = Run()
    run.start()
    run.halt()
    run.perceive()
    run.do(run.loop.costmap_done(True))
    goal2 = Goal(Pose2(-2.0, 0.0, 0.0), 0.0)
    assert run.do(run.loop.start(goal2, run.t)) == [CancelPlan()]
    run.do(run.loop.plan_done(straight(0.0, 3.0)))  # finished anyway: ignored, the new goal starts
    assert run.loop.goal == goal2
    assert run.loop.state == State.HALT
    assert not any(isinstance(e, ExecuteStep) for e in run.effects)


def test_new_goal_during_a_costmap_update_waits_for_it():
    run = Run()
    run.start()
    run.halt()
    run.perceive()
    goal2 = Goal(Pose2(-2.0, 0.0, 0.0), 0.0)
    assert run.do(run.loop.start(goal2, run.t)) == []  # a service call can't be cancelled
    run.do(run.loop.costmap_done(True))
    assert run.loop.goal == goal2
    assert run.loop.state == State.HALT


def test_new_goal_while_halted_switches_right_away():
    run = Run()
    run.start()
    goal2 = Goal(Pose2(-2.0, 0.0, 0.0), 0.0)
    effects = run.do(run.loop.start(goal2, run.t))
    assert effects[0] == Finish(GOAL, False, Error.CANCELLED, 'pre-empted by a new goal', 0, 0, 0)
    assert effects[1].state == State.HALT and effects[1].goal == goal2


def test_goal_superseded_while_waiting_for_a_cancel():
    run = Run()
    run.start()
    plan_with(run, [])
    goal2 = Goal(Pose2(-2.0, 0.0, 0.0), 0.0, handle='g2')
    goal3 = Goal(Pose2(-3.0, 0.0, 0.0), 0.0, handle='g3')
    run.do(run.loop.start(goal2, run.t))
    effects = run.do(run.loop.start(goal3, run.t))
    assert effects == [Finish(goal2, False, Error.CANCELLED, 'pre-empted before it started', 0, 0, 0)]
    run.do(run.loop.step_done(StepResult(False, cancelled=True)))
    assert run.loop.goal == goal3


def test_cancel_during_a_step_ends_idle():
    run = Run()
    run.start()
    plan_with(run, [])
    assert run.do(run.loop.cancel(run.t)) == [CancelStep()]
    run.do(run.loop.step_done(StepResult(True)))  # it may still have finished
    assert run.last(Finish).error == Error.CANCELLED
    assert run.loop.state == State.IDLE
    assert run.loop.goal is None
    assert run.loop.steps == 0


def test_cancel_when_idle_does_nothing():
    run = Run()
    assert run.loop.cancel(0.0) == []


def test_safety_stop_during_a_step_fails_the_goal_after_the_step_ends():
    run = Run()
    run.start()
    plan_with(run, [])
    assert run.do(run.loop.safety_stop('obstacle 0.20 m ahead', run.t)) == [CancelStep()]
    run.do(run.loop.step_done(StepResult(False, cancelled=True)))
    finish = run.last(Finish)
    assert (finish.goal, finish.success, finish.error) == (GOAL, False, Error.BLOCKED)
    assert finish.message == 'safety stop: obstacle 0.20 m ahead'
    assert run.loop.state == State.FAILED
    assert run.loop.goal is None


def test_safety_stop_while_halted_fails_at_once():
    run = Run()
    run.start()
    run.do(run.loop.safety_stop('obstacle', run.t))
    assert run.last(Finish).error == Error.BLOCKED
    assert run.loop.state == State.FAILED


def test_safety_stop_without_a_goal_does_nothing():
    run = Run()
    assert run.do(run.loop.safety_stop('obstacle', run.t)) == []
    assert run.loop.state == State.IDLE


def test_a_new_goal_wins_over_a_safety_stop():
    run = Run()
    run.start()
    plan_with(run, [])
    goal2 = Goal(Pose2(-2.0, 0.0, 0.0), 0.0, handle='g2')
    run.do(run.loop.start(goal2, run.t))
    run.do(run.loop.safety_stop('obstacle', run.t))
    run.do(run.loop.step_done(StepResult(False, cancelled=True)))
    assert run.last(Finish).error == Error.CANCELLED
    assert run.loop.goal == goal2


def test_results_without_a_request_are_ignored():
    run = Run()
    run.start()
    assert run.loop.plan_done(straight(0.0, 3.0)) == []
    assert run.loop.step_done(StepResult(True)) == []
    assert run.loop.costmap_done(True) == []
    assert run.loop.state == State.HALT


def test_counters_are_published():
    run = Run()
    run.start()
    run.cycle()
    plan_with(run, [CROSSING])
    yield_state = [e for e in run.effects if isinstance(e, PublishState) and e.state == State.YIELD][0]
    assert (yield_state.step_index, yield_state.replans, yield_state.yields, yield_state.goal) == (1, 1, 1, GOAL)


def scenario():
    run = Run()
    run.start()
    run.cycle()
    plan_with(run, [CROSSING])
    run.perceive(tracks=[])
    run.do(run.loop.costmap_done(True))
    run.do(run.loop.plan_done(straight(run.x, 3.0)))
    run.step_ok()
    plan_with(run, [])
    run.do(run.loop.step_done(StepResult(False, message='tracking lost')))
    for _ in range(4):
        run.cycle()
    run.halt()
    return run.effects


def test_deterministic():
    first, second = scenario(), scenario()
    assert first == second
    assert first[-1].state == State.DONE


def test_clock_reset_forgets_old_stamps():
    run = Run()
    run.start()
    run.t = 100.0
    run.halt()
    run.perceive()  # used stamps around 100 s
    run.do(run.loop.costmap_done(True))
    run.do(run.loop.plan_done(straight(0.0, 3.0)))
    run.step_ok()
    run.do(run.loop.clock_reset())
    run.t = 0.0
    run.halt()
    run.perceive()  # stamps near 0 s count again
    assert run.loop.state == State.UPDATE_MAP


def test_config_is_validated():
    with pytest.raises(ValueError):
        Config(step_size=0.0)
    with pytest.raises(ValueError):
        Config(max_replan_failures=0)


# ---- continuous driving (delivery_bot_core#68) ----------------------------------------------------------------------


def first_step(run, goal=GOAL):
    """Start, halt, perceive, costmap, plan: the first step drives (from x = 0)."""
    run.start(goal)
    run.halt()
    run.perceive()
    run.do(run.loop.costmap_done(True))
    run.do(run.loop.plan_done(straight(run.x, goal.pose.x)))
    assert run.loop.state == State.MOVE_ONE_STEP


def lookahead(run, x, goal_x=3.0, tracks=()):
    """While the step drives (robot at x): fresh perception, costmap and a plan from x. Returns the new effects."""
    run.x = x
    n = len(run.effects)
    run.perceive(tracks=tracks)
    run.do(run.loop.costmap_done(True))
    run.do(run.loop.plan_done(straight(x, goal_x)))
    return run.effects[n:]


def test_the_next_step_is_joined_while_one_drives():
    run = Run()
    first_step(run)
    effects = lookahead(run, 0.2)
    assert [type(e) for e in effects if not isinstance(e, PublishState)] == [UpdateCostmap, Plan, ExecuteStep]
    joined = run.last(ExecuteStep)
    assert joined.replace
    assert (joined.step.poses[0].x, joined.step.poses[-1].x) == (pytest.approx(0.2), pytest.approx(1.0))
    assert joined.step_size == pytest.approx(0.8)
    assert run.loop.steps == 1
    assert run.loop.state == State.MOVE_ONE_STEP
    assert State.HALT not in run.states()[1:]
    # And the one after: joined again from x = 0.7, to the end of the third step at 1.5.
    lookahead(run, 0.7)
    assert run.last(ExecuteStep).step.poses[-1].x == pytest.approx(1.5)
    assert run.loop.steps == 2
    assert run.loop.replans == 2
    # Without a further join the running step stops at its end: HALT as usual.
    run.x = 1.5
    run.do(run.loop.pose(Pose2(1.5, 0.0, 0.0)))
    run.do(run.loop.step_done(StepResult(True, travelled=0.8)))
    assert run.loop.state == State.HALT
    assert run.loop.steps == 3
    assert run.loop.distance_remaining() == pytest.approx(1.5)


def test_lookahead_needs_perception_from_after_the_step_started():
    run = Run()
    first_step(run)
    n = len(run.effects)
    run.do(run.loop.input(SCAN, run.t - 0.1))  # from before the step started
    run.do(run.loop.input(STEREO, run.t - 0.1))
    run.do(run.loop.obstacles(run.t - 0.1, []))
    assert not any(isinstance(e, UpdateCostmap) for e in run.effects[n:])


def test_continuous_off_halts_after_every_step():
    run = Run(continuous=False)
    first_step(run)
    n = len(run.effects)
    run.perceive()
    assert not any(isinstance(e, (UpdateCostmap, Plan)) for e in run.effects[n:])


def test_a_crossing_track_stops_the_chain():
    run = Run()
    first_step(run)
    crossing = Track(7, 1.0, -1.5, 0.0, 1.0, 0.3)  # walks across x = 1 within the horizon
    effects = lookahead(run, 0.2, tracks=[crossing])
    assert not any(isinstance(e, ExecuteStep) for e in effects)
    assert run.loop.yields == 0  # counted by the yield check after the halt, not here
    run.do(run.loop.step_done(StepResult(True, travelled=0.5)))
    assert run.loop.state == State.HALT


def test_a_failed_lookahead_plan_stops_the_chain_without_counting():
    run = Run()
    first_step(run)
    run.x = 0.2
    run.perceive()
    run.do(run.loop.costmap_done(True))
    run.do(run.loop.plan_done(PlanResult(False, message='no path')))
    assert run.last(ExecuteStep).replace is False
    run.do(run.loop.step_done(StepResult(True, travelled=0.5)))
    assert run.loop.state == State.HALT
    assert run.loop.goal is not None


def test_no_join_when_the_goal_is_inside_the_running_step():
    goal = Goal(Pose2(0.5, 0.0, 0.0), 0.0, handle='near')
    run = Run()
    first_step(run, goal)
    effects = lookahead(run, 0.2, goal_x=0.5)
    assert not any(isinstance(e, ExecuteStep) for e in effects)


def test_a_step_ending_during_the_lookahead_plan_cancels_it():
    run = Run()
    first_step(run)
    run.x = 0.2
    run.perceive()
    run.do(run.loop.costmap_done(True))
    assert run.last(Plan)
    out = run.do(run.loop.step_done(StepResult(True, travelled=0.5)))
    assert any(isinstance(e, CancelPlan) for e in out)
    assert run.loop.state == State.HALT
    # The cancelled plan's result is not a failure of the next cycle.
    run.do(run.loop.plan_done(PlanResult(False, message='cancelled')))
    assert run.loop.state == State.HALT
    run.x = 0.5
    run.cycle()
    assert run.loop.goal is not None and run.loop.steps == 2


def test_a_step_ending_during_the_lookahead_costmap_skips_its_result():
    run = Run()
    first_step(run)
    run.x = 0.2
    run.perceive()  # lookahead costmap update requested
    run.do(run.loop.step_done(StepResult(True, travelled=0.5)))
    run.do(run.loop.pose(Pose2(0.5, 0.0, 0.0)))
    run.halt()
    run.perceive()  # the cycle's own costmap update
    assert run.loop.state == State.UPDATE_MAP
    run.do(run.loop.costmap_done(False, 'stale lookahead result'))  # answers the lookahead's call first
    assert run.loop.state == State.UPDATE_MAP
    run.do(run.loop.costmap_done(True))
    assert run.loop.state == State.PLAN


def test_a_new_goal_during_the_lookahead_is_not_joined():
    run = Run()
    first_step(run)
    run.x = 0.2
    run.perceive()
    run.do(run.loop.costmap_done(True))
    out = run.do(run.loop.start(Goal(Pose2(-2.0, 0.0, 0.0), 0.0, handle='g2'), run.t))
    assert any(isinstance(e, CancelStep) for e in out)
    run.do(run.loop.plan_done(straight(0.2, 3.0)))
    assert not run.last(ExecuteStep).replace


def test_continuous_run_is_deterministic():
    def chain():
        run = Run()
        first_step(run)
        for x in (0.2, 0.7, 1.2):
            lookahead(run, x)
        return run.effects

    assert chain() == chain()


# ---- replans (delivery_bot_core#67) ---------------------------------------------------------------------------------


def reused(result: PlanResult) -> PlanResult:
    return dataclasses.replace(result, reused=True)


def test_a_kept_route_is_not_a_replan():
    run = Run(continuous=False)
    run.start()
    run.cycle()  # first plan
    for _ in range(3):
        run.halt()
        run.perceive()
        run.do(run.loop.costmap_done(True))
        run.do(run.loop.plan_done(reused(straight(run.x, 3.0))))
        run.step_ok()
    assert (run.loop.steps, run.loop.replans) == (4, 0)
    assert not any('replanned' in e.detail for e in run.effects if isinstance(e, PublishState))


def test_a_search_is_a_replan_and_shows_its_reason():
    run = Run(continuous=False)
    run.start()
    run.cycle()
    run.halt()
    run.perceive()
    run.do(run.loop.costmap_done(True))
    run.do(run.loop.plan_done(dataclasses.replace(straight(run.x, 3.0), reason='blocked 2.3 m ahead')))
    assert run.loop.replans == 1
    published = run.last(PublishState)
    assert (published.state, published.detail) == (State.MOVE_ONE_STEP, 'replanned: blocked 2.3 m ahead')
    assert published.replans == 1
    run.step_ok()
    assert 'replanned' not in run.last(PublishState).detail  # shown once


def test_the_lookahead_counts_only_searches():
    run = Run()
    first_step(run)
    run.x = 0.2
    run.perceive()
    run.do(run.loop.costmap_done(True))
    run.do(run.loop.plan_done(reused(straight(0.2, 3.0))))
    assert (run.loop.steps, run.loop.replans) == (1, 0)
    assert run.last(PublishState).detail == 'step 2 joined'
    run.x = 0.7
    run.perceive()
    run.do(run.loop.costmap_done(True))
    run.do(run.loop.plan_done(dataclasses.replace(straight(0.7, 3.0), reason='off the path (0.40 m, 3 deg)')))
    assert (run.loop.steps, run.loop.replans) == (2, 1)
    assert run.last(PublishState).detail == 'step 3 joined; replanned: off the path (0.40 m, 3 deg)'


# ---- zones (delivery_bot_core#66) -----------------------------------------------------------------------------------


def zone_grid(street, width=200, height=120, origin=(-2.0, -3.0), resolution=0.05, fill=3):
    """Sidewalk (3), and the zone code ``street(x, y)`` returns where it isn't None (by the cell centre)."""
    data = bytearray([fill] * (width * height))
    for iy in range(height):
        for ix in range(width):
            code = street(origin[0] + (ix + 0.5) * resolution, origin[1] + (iy + 0.5) * resolution)
            if code is not None:
                data[iy * width + ix] = code
    return ZoneGrid(origin[0], origin[1], resolution, width, height, bytes(data))


# The street comes within 0.30 m of the path from x = 1.2 on: the robot's half width (0.27 m) + margin touches it.
NARROWING = zone_grid(lambda x, y: 2 if y > 0.30 and x > 1.2 else None)


def plan_cycle(run, result=None):
    run.halt()
    run.perceive()
    run.do(run.loop.costmap_done(True))
    return run.do(run.loop.plan_done(result or straight(run.x, run.goal.pose.x)))


def test_a_step_that_leaves_the_allowed_zones_is_replanned_then_fails():
    run = Run(continuous=False)
    run.do(run.loop.zones(ZoneLayer(NARROWING)))
    run.start()
    run.cycle()  # 0 -> 0.5 stays on the sidewalk
    for i in range(3):
        n = len(run.effects)
        plan_cycle(run, reused(straight(run.x, 3.0)))  # the planner keeps its route
        assert not any(isinstance(e, ExecuteStep) for e in run.effects[n:])
        assert run.loop.state == (State.HALT if i < 2 else State.FAILED)
        published = run.last(PublishState)
        assert published.detail.startswith(f'step leaves the allowed zones ({i + 1}/3): zone 2 at (')
        # The plan after a rejected step is a replan, even though the planner kept its route.
        assert published.replans == i
        assert published.detail.endswith('; replanned: step leaves the allowed zones') == (i > 0)
    finish = run.last(Finish)
    assert (finish.success, finish.error, finish.steps, finish.replans) == (False, Error.NO_PATH, 1, 2)


def test_the_replan_after_a_rejected_step_shows_the_planners_reason_too():
    run = Run(continuous=False)
    run.do(run.loop.zones(ZoneLayer(NARROWING)))
    run.start()
    run.cycle()
    plan_cycle(run, reused(straight(run.x, 3.0)))
    plan_cycle(run, dataclasses.replace(straight(run.x, 3.0), reason='blocked 0.7 m ahead'))
    assert run.loop.replans == 1
    assert run.last(PublishState).detail.startswith('step leaves the allowed zones (2/3)')
    halt = [e for e in run.effects if isinstance(e, PublishState) and e.state == State.HALT][-1]
    assert halt.detail.endswith('; replanned: step leaves the allowed zones, blocked 0.7 m ahead')


def test_a_step_that_passes_resets_the_zone_rejections():
    run = Run(continuous=False, max_replan_failures=2)
    run.do(run.loop.zones(ZoneLayer(NARROWING)))
    run.start()
    run.cycle()
    plan_cycle(run)  # rejected (1/2)
    assert run.loop.state == State.HALT
    run.do(run.loop.zones(ZoneLayer(None)))  # the window moved: no zones here
    plan_cycle(run)
    run.step_ok()
    run.do(run.loop.zones(ZoneLayer(NARROWING)))
    plan_cycle(run)  # rejected (1/2) again, not 2/2
    assert run.loop.state == State.HALT
    assert '(1/2)' in run.last(PublishState).detail


def test_steps_are_not_checked_without_zones_or_when_disabled():
    for run in (Run(continuous=False), Run(continuous=False, zones_enabled=False)):
        if not run.loop.config.zones_enabled:
            run.do(run.loop.zones(ZoneLayer(NARROWING)))
        run.start()
        for _ in range(6):
            run.cycle()
        run.halt()
        assert run.last(Finish).success


def test_a_joined_step_that_leaves_the_allowed_zones_is_not_joined():
    run = Run()
    run.do(run.loop.zones(ZoneLayer(NARROWING)))
    first_step(run)
    effects = lookahead(run, 0.2)  # the joined step would run to 1.0: its front reaches the narrowing
    assert not any(isinstance(e, ExecuteStep) for e in effects)
    assert not any('allowed zones' in e.detail for e in effects if isinstance(e, PublishState))  # not counted
    run.do(run.loop.step_done(StepResult(True, travelled=0.5)))
    assert run.loop.state == State.HALT


def test_a_goal_on_the_street_is_moved_to_the_sidewalk():
    street = zone_grid(lambda x, y: 2 if y > 1.0 else None)
    run = Run(continuous=False)
    run.do(run.loop.zones(ZoneLayer(street)))
    goal = Goal(Pose2(3.0, 2.0, 0.5), 0.0, handle='street')
    run.start(goal)
    detail = run.last(PublishState).detail
    assert detail.startswith('new goal; goal moved from (3.00, 2.00) (zone 2) to (3.03, ')
    moved = run.loop.goal
    assert moved.handle == 'street' and moved.pose.yaw == 0.5
    assert moved.pose.y < 1.0
    run.halt()
    run.perceive()
    run.do(run.loop.costmap_done(True))
    assert run.last(Plan).goal == moved


def test_a_goal_without_allowed_zones_nearby_is_rejected():
    water = zone_grid(lambda x, y: 9 if x > 0.0 else None)
    run = Run(goal_snap_radius=1.0)
    run.do(run.loop.zones(ZoneLayer(water)))
    run.start()
    finish = run.last(Finish)
    assert (finish.success, finish.error, finish.goal) == (False, Error.NO_PATH, GOAL)
    assert finish.message == ('goal (3.00, 0.00) in zone 9: no allowed cell where the robot fits within 1.0 m '
                              '(fine zones)')
    assert run.states() == [State.FAILED]
    assert run.loop.goal is None and not any(isinstance(e, Plan) for e in run.effects)


def test_a_goal_in_no_data_is_kept():
    unknown = zone_grid(lambda x, y: 0 if x > 2.0 else 2)
    run = Run()
    run.do(run.loop.zones(ZoneLayer(unknown)))
    run.start()
    assert run.loop.goal == GOAL and run.last(PublishState).detail == 'new goal'


def test_a_goal_checked_on_the_coarse_zones_is_checked_again_on_the_window():
    # The coarse zones ("allowed wins") let a crosswalk-edge goal through that the fine window puts on the street.
    coarse = zone_grid(lambda x, y: None, width=40, height=40, origin=(-5.0, -5.0), resolution=0.25)
    run = Run(continuous=False)
    run.do(run.loop.zones(ZoneLayer(None, coarse)))
    run.start()
    assert run.loop.goal == GOAL
    run.do(run.loop.zones(ZoneLayer(zone_grid(lambda x, y: 2 if x > 2.5 else None), coarse)))
    run.halt()
    run.perceive()
    run.do(run.loop.costmap_done(True))
    published = run.last(PublishState)
    assert published.state == State.PLAN
    assert published.detail.startswith('goal moved from (3.00, 0.00) (zone 2) to (')
    assert run.last(Plan).goal.pose.x == pytest.approx(2.5 - 0.625)  # the padded footprint ends at the street
    # Checked on the window now: not again.
    run.do(run.loop.plan_done(straight(0.0, run.loop.goal.pose.x)))
    run.step_ok()
    plan_cycle(run)
    assert 'goal moved' not in run.last(PublishState).detail


def test_zone_checks_are_deterministic():
    def scenario():
        run = Run(continuous=False)
        run.do(run.loop.zones(ZoneLayer(NARROWING)))
        run.start(Goal(Pose2(3.0, 0.5, 0.0), 0.0, handle='g'))
        run.cycle()
        plan_cycle(run)
        return run.effects

    assert scenario() == scenario()


def test_a_snapped_goal_is_reachable_through_the_step_check():
    run = Run(continuous=False)
    run.do(run.loop.zones(ZoneLayer(zone_grid(lambda x, y: 2 if x > 2.5 else None))))
    run.start()
    goal_x = run.loop.goal.pose.x
    assert goal_x == pytest.approx(1.875)
    for _ in range(4):
        plan_cycle(run, reused(straight(run.x, goal_x)))
        run.step_ok()
    run.halt()
    finish = run.last(Finish)
    assert (finish.success, finish.steps, finish.replans) == (True, 4, 0)
