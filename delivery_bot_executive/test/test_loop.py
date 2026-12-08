"""Every transition of the grid-step loop, with scripted events instead of ROS."""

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
