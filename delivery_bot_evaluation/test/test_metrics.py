"""Every metric against a hand-computed value on the synthetic 4-step run (synth.py)."""

import math

import numpy as np
import pytest
from synth import feed, ns, scenario, state

from delivery_bot_evaluation import events as ev
from delivery_bot_evaluation.evaluator import Evaluator
from delivery_bot_evaluation.geometry import Footprint
from delivery_bot_evaluation.metrics import compute, Params
from delivery_bot_evaluation.runs import Run


def evaluate(events):
    reports = feed(Evaluator(Params(), 'bag'), events)
    assert len(reports) == 1
    return reports[0]


@pytest.fixture(scope='module')
def result():
    return evaluate(scenario())


def test_outcome_time_and_path(result):
    m = result['metrics']
    assert result['outcome'] == 'done'
    assert m['success'] is True
    assert m['goal_error_m'] == pytest.approx(0.1)  # final (2.0, 0.1), goal (2.0, 0.0)
    assert m['time_to_goal_s'] == pytest.approx(8.2)
    assert m['path'] == pytest.approx({'driven_m': 2.0, 'planned_m': 2.0, 'ratio': 1.0})


def test_loop_counters_and_state_times(result):
    m = result['metrics']
    assert (m['steps'], m['replans'], m['yields'], m['yield_time_s']) == (4, 3, 0, 0.0)
    assert m['planning_time'] == pytest.approx({'count': 4, 'mean_s': 0.2, 'max_s': 0.2})


def test_step_length_excludes_the_final_step(result):
    assert result['metrics']['step_length'] == pytest.approx(
        {'count': 3, 'mean_error_m': 0.0, 'rms_error_m': 0.0, 'max_abs_error_m': 0.0}, abs=1e-6)
    longer = evaluate(scenario(travel=0.55))['metrics']['step_length']
    assert longer == pytest.approx({'count': 3, 'mean_error_m': 0.05, 'rms_error_m': 0.05, 'max_abs_error_m': 0.05})


def test_cross_track_against_the_plan(result):
    assert result['metrics']['cross_track']['rms_m'] == pytest.approx(0.1)
    assert result['metrics']['cross_track']['max_m'] == pytest.approx(0.1)
    assert result['metrics']['cross_track']['count'] > 0


def test_localization_error(result):
    loc = result['metrics']['localization']
    assert loc['count'] == 83  # 10 Hz over 0 .. 8.2 s
    assert loc['mean_position_error_m'] == pytest.approx(0.05)
    assert loc['max_position_error_m'] == pytest.approx(0.05)
    assert loc['mean_yaw_error_rad'] == pytest.approx(0.01)


def test_odometry_drift_after_alignment(result):
    odom = result['metrics']['odometry']
    assert odom['final_position_error_m'] == pytest.approx(0.02)  # 1 % of 2 m
    assert odom['max_position_error_m'] == pytest.approx(0.02)
    assert odom['drift_per_metre'] == pytest.approx(0.01)
    assert odom['final_yaw_error_rad'] == pytest.approx(0.0, abs=1e-9)


def test_tracking(result):
    t = result['metrics']['tracking']
    assert (t['frames'], t['matches'], t['false_tracks'], t['missed_tracks']) == (83, 83, 83, 83)
    assert t['position_rmse_m'] == pytest.approx(0.3)
    assert (t['false_per_frame'], t['missed_per_frame']) == (1.0, 1.0)


def test_collisions_are_merged_per_object(result):
    c = result['metrics']['collisions']
    assert c['count'] == 3
    assert c['objects'] == [{'object': 'car', 'tag': 'Vehicle', 'count': 1},
                            {'object': 'pole', 'tag': 'Untagged', 'count': 2}]


def test_clearance(result):
    footprint = Footprint(0.66, 0.54, 0.245)
    # Closest at the end: robot (2.0, 0.1), object 1 at (5, 1) with r = 0.3.
    expected = float(footprint.distance(ev.Pose2(2.0, 0.1, 0.0), 5.0, 1.0)) - 0.3
    assert result['metrics']['clearance']['dynamic_min_m'] == pytest.approx(expected, abs=1e-6)
    assert result['metrics']['clearance']['static_min_m'] is None
    assert 'no /map: static clearance not computed' in result['notes']


def test_static_clearance_with_a_map():
    occupied = np.zeros((200, 200), dtype=bool)  # 10 m x 10 m from (-5, -5)
    occupied[:, 160] = True  # a wall at x = -5 + 160.5 * 0.05 = 3.025
    events = scenario() + [ev.Event(0, ev.MAP, ev.OccupancyMap(0.05, ev.Pose2(-5.0, -5.0), occupied))]
    static = evaluate(events)['metrics']['clearance']['static_min_m']
    assert static == pytest.approx(3.025 - 2.575 - 0.025)



def test_static_clearance_uses_the_window_that_contains_the_robot():
    """delivery_bot_core#73: a chunked map's /map window moves; a later window elsewhere must not hide the wall."""
    occupied = np.zeros((200, 200), dtype=bool)
    occupied[:, 160] = True
    windows = [ev.Event(0, ev.MAP, ev.OccupancyMap(0.05, ev.Pose2(-5.0, -5.0), occupied)),
               ev.Event(0, ev.MAP, ev.OccupancyMap(0.05, ev.Pose2(100.0, -5.0), np.zeros((200, 200), dtype=bool)))]
    static = evaluate(scenario() + windows)['metrics']['clearance']['static_min_m']
    assert static == pytest.approx(3.025 - 2.575 - 0.025)

def test_cpu_is_passed_through_and_failed_runs_are_not_successful():
    run = Run(0, 0, (2.0, 0.0), [(0, state(0, ev.HALT, detail='new goal').data),
                                  (ns(1), state(1, ev.FAILED).data)], ns(1), 'failed')
    truth = [ev.Event(ns(t / 10), ev.TRUTH, ev.Pose2(2.0, 0.0)) for t in range(-5, 16)]
    m, notes = compute(run, truth, None, Params(), cpu={'planner': 1.5})
    assert m['success'] is False and m['goal_error_m'] == 0.0
    assert m['cpu_s'] == {'planner': 1.5}
    assert 'no /plan during the run' in notes


def test_yield_time():
    states = [state(0, ev.HALT, detail='new goal'), state(1, ev.PLAN_STATE), state(1.5, ev.YIELD, yields=1),
              state(2.0, ev.YIELD, yields=1), state(3.25, ev.PLAN_STATE, replans=1, yields=1),
              state(3.5, ev.MOVE_ONE_STEP, replans=1, yields=1), state(4.5, ev.HALT, 1, 1, 1),
              state(5.0, ev.DONE, 1, 1, 1)]
    run = Run(0, 0, (0.0, 0.0), [(e.stamp, e.data) for e in states], ns(5), 'done')
    m, _ = compute(run, [], None, Params())
    assert m['yield_time_s'] == pytest.approx(1.75)
    assert m['yields'] == 1
    assert m['planning_time'] == pytest.approx({'count': 2, 'mean_s': 0.375, 'max_s': 0.5})
    assert m['success'] is False  # no ground truth
    assert math.isclose(m['time_to_goal_s'], 5.0)
