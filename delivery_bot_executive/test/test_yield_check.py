import math

import pytest

from delivery_bot_executive.yield_check import (
    first_conflict,
    Footprint,
    segment_footprint_distance,
    StationaryTracker,
    step_duration,
    Track,
)
from delivery_bot_planner.steps import Pose2

BOX = Footprint(x_min=0.0, x_max=1.0, y_min=-0.5, y_max=0.5, padding=0.0)
ORIGIN = Pose2(0.0, 0.0, 0.0)


def test_segment_crossing_the_box_touches_it():
    assert segment_footprint_distance((-1.0, 0.0), (2.0, 0.0), ORIGIN, BOX) == 0.0


def test_segment_inside_the_box_touches_it():
    assert segment_footprint_distance((0.2, 0.1), (0.3, 0.1), ORIGIN, BOX) == 0.0


def test_point_beside_the_box():
    assert segment_footprint_distance((0.5, 1.5), (0.5, 1.5), ORIGIN, BOX) == pytest.approx(1.0)


def test_point_off_a_corner():
    assert segment_footprint_distance((2.0, 1.5), (2.0, 1.5), ORIGIN, BOX) == pytest.approx(math.sqrt(2.0))


def test_segment_passing_a_corner_diagonally():
    # The closest point is the box corner (1, 0.5) against the segment's interior.
    d = segment_footprint_distance((1.0, 1.5), (2.0, 0.5), ORIGIN, BOX)
    assert d == pytest.approx(math.sqrt(0.5))


def test_segment_on_the_edge_touches():
    assert segment_footprint_distance((0.0, 0.5), (1.0, 0.5), ORIGIN, BOX) == 0.0


def test_rotated_pose():
    pose = Pose2(1.0, 1.0, math.pi / 2.0)  # box now spans x 0.5..1.5, y 1..2 in map
    assert segment_footprint_distance((1.0, 1.5), (1.0, 1.5), pose, BOX) == 0.0
    assert segment_footprint_distance((1.0, 0.0), (1.0, 0.0), pose, BOX) == pytest.approx(1.0)
    assert segment_footprint_distance((2.0, 1.5), (2.0, 1.5), pose, BOX) == pytest.approx(0.5)


def test_padding_grows_the_box():
    padded = Footprint(x_min=0.0, x_max=1.0, y_min=-0.5, y_max=0.5, padding=0.25)
    assert segment_footprint_distance((0.5, 1.5), (0.5, 1.5), ORIGIN, padded) == pytest.approx(0.75)


def test_default_footprint_is_the_padded_urdf_box():
    assert Footprint().bounds() == pytest.approx((-0.135, 0.625, -0.32, 0.32))


STEP = [Pose2(0.05 * i, 0.0, 0.0) for i in range(11)]  # 0.5 m straight ahead
FOOT = Footprint()


def test_obstacle_crossing_ahead_conflicts():
    # 2 m to the left, moving right at 1 m/s: within 3 s it crosses the step.
    crossing = Track(1, 0.6, 2.0, 0.0, -1.0, 0.3)
    assert first_conflict(STEP, [crossing], FOOT, horizon=3.0, padding=0.2) == crossing


def test_obstacle_moving_away_does_not_conflict():
    away = Track(1, 0.6, 2.0, 0.0, 1.0, 0.3)
    assert first_conflict(STEP, [away], FOOT, horizon=3.0, padding=0.2) is None


def test_slow_obstacle_that_does_not_reach_the_step():
    slow = Track(1, 0.6, 2.0, 0.0, -0.1, 0.3)
    assert first_conflict(STEP, [slow], FOOT, horizon=3.0, padding=0.2) is None


def test_parked_obstacle_on_the_step_conflicts():
    parked = Track(1, 1.2, 0.0, 0.0, 0.0, 0.3)
    assert first_conflict(STEP, [parked], FOOT, horizon=3.0, padding=0.2) == parked


def test_lowest_id_is_reported():
    a = Track(7, 1.2, 0.0, 0.0, 0.0, 0.3)
    b = Track(3, 1.3, 0.0, 0.0, 0.0, 0.3)
    assert first_conflict(STEP, [a, b], FOOT, horizon=3.0, padding=0.2).id == 3


def test_step_duration_trapezoid_and_triangle():
    # 0.5 m/s at 0.5 m/s²: 0.25 m up, 0.25 m down; 1 m = 1 + 1 + 0.5 / 0.5 s.
    assert step_duration(1.0, 0.5, 0.5, 0.5) == pytest.approx(3.0)
    # 0.5 m is exactly the triangle: peak 0.5 m/s, 2 s.
    assert step_duration(0.5, 0.5, 0.5, 0.5) == pytest.approx(2.0)
    # 0.25 m: peak sqrt(0.125), t = 2 * peak / 0.5.
    assert step_duration(0.25, 0.5, 0.5, 0.5) == pytest.approx(4.0 * math.sqrt(0.125))
    assert step_duration(-1.0, 0.5, 0.5, 0.5) == pytest.approx(3.0)
    assert step_duration(0.0, 0.5, 0.5, 0.5) == 0.0


def test_stationary_tracker():
    tracker = StationaryTracker(speed=0.1)
    tracker.update(10.0, [Track(1, 0, 0, 0.0, 0.0, 0.3), Track(2, 0, 0, 1.0, 0.0, 0.3)])
    tracker.update(12.5, [Track(1, 0, 0, 0.05, 0.0, 0.3), Track(2, 0, 0, 0.0, 0.0, 0.3)])
    assert tracker.stationary_for(1, 12.5) == pytest.approx(2.5)
    assert tracker.stationary_for(2, 12.5) == 0.0
    assert tracker.stationary_for(3, 12.5) == 0.0
    tracker.update(13.0, [Track(1, 0, 0, 0.5, 0.0, 0.3)])  # moves again
    assert tracker.stationary_for(1, 13.0) == 0.0
    assert tracker.stationary_for(2, 13.0) == 0.0  # gone
