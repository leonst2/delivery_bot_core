import math

import numpy as np
import pytest

from delivery_bot_evaluation.events import OccupancyMap, Pose2
from delivery_bot_evaluation.geometry import arc_length, Footprint, map_clearance, polyline_distance, Trajectory, wrap

FOOTPRINT = Footprint(0.66, 0.54, 0.245)


def test_wrap():
    assert wrap(3 * math.pi) == pytest.approx(-math.pi)
    assert wrap(-0.5) == pytest.approx(-0.5)
    assert wrap(2 * math.pi + 0.25) == pytest.approx(0.25)


def test_interpolation_is_linear_and_takes_the_short_arc():
    trajectory = Trajectory([(0, Pose2(0.0, 0.0, math.pi - 0.1)), (100, Pose2(1.0, 2.0, -math.pi + 0.1))])
    mid = trajectory.at(50, max_gap_ns=1000)
    assert (mid.x, mid.y) == pytest.approx((0.5, 1.0))
    assert abs(wrap(mid.yaw - math.pi)) == pytest.approx(0.0, abs=1e-12)
    assert trajectory.at(0, 1000) == Pose2(0.0, 0.0, math.pi - 0.1)


def test_interpolation_refuses_gaps_and_extrapolation():
    trajectory = Trajectory([(0, Pose2(0.0, 0.0)), (100, Pose2(1.0, 0.0))])
    assert trajectory.at(50, max_gap_ns=99) is None
    assert trajectory.at(-1, 1000) is None
    assert trajectory.at(101, 1000) is None


def test_between_is_inclusive():
    trajectory = Trajectory([(t, Pose2(float(t), 0.0)) for t in range(5)])
    assert [p.x for p in trajectory.between(1, 3)] == [1.0, 2.0, 3.0]


def test_arc_length_and_polyline_distance():
    points = [(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)]
    assert arc_length(points) == pytest.approx(7.0)
    assert polyline_distance(1.0, 1.0, points) == pytest.approx(1.0)
    assert polyline_distance(4.0, 2.0, points) == pytest.approx(1.0)
    assert polyline_distance(-3.0, -4.0, points) == pytest.approx(5.0)  # beyond the first end point
    assert polyline_distance(0.0, 1.0, [(0.0, 0.0)]) == pytest.approx(1.0)
    assert polyline_distance(0.0, 1.0, []) is None


def test_footprint_distance_in_the_robot_frame():
    # The box spans x in [-0.085, 0.575], y in [-0.27, 0.27] around base_link.
    pose = Pose2(0.0, 0.0, 0.0)
    assert float(FOOTPRINT.distance(pose, 1.575, 0.0)) == pytest.approx(1.0)
    assert float(FOOTPRINT.distance(pose, 0.2, 0.0)) == 0.0
    assert float(FOOTPRINT.distance(pose, -1.085, 1.27)) == pytest.approx(math.sqrt(2.0))
    turned = Pose2(10.0, 0.0, math.pi / 2)  # facing +y: the front is at y = 0.575
    assert float(FOOTPRINT.distance(turned, 10.0, 1.575)) == pytest.approx(1.0)
    assert float(FOOTPRINT.distance(turned, 10.0, -1.085)) == pytest.approx(1.0)


def test_map_clearance():
    occupied = np.zeros((100, 100), dtype=bool)  # 5 m x 5 m, 0.05 m cells, origin (-2.5, -2.5)
    occupied[50, 70] = True  # cell centre x = -2.5 + 70.5 * 0.05 = 1.025, y = 0.025
    grid = OccupancyMap(0.05, Pose2(-2.5, -2.5), occupied)
    d = map_clearance(FOOTPRINT, Pose2(0.0, 0.025, 0.0), grid, search=3.0)
    assert d == pytest.approx(1.025 - 0.575 - 0.025)
    assert map_clearance(FOOTPRINT, Pose2(0.0, 0.025, 0.0), grid, search=0.2) == pytest.approx(0.2)
    assert map_clearance(FOOTPRINT, Pose2(50.0, 50.0, 0.0), grid, search=3.0) == pytest.approx(3.0)
    occupied[50, 52] = True  # inside the footprint
    assert map_clearance(FOOTPRINT, Pose2(0.0, 0.025, 0.0), grid, search=3.0) == 0.0
