"""The zone checks (delivery_bot_core#66): the step footprint check and goal snapping, without ROS."""

import math

import pytest

from delivery_bot_executive.zones import (
    Box,
    footprint_cells,
    sample_step,
    snap_goal,
    step_conflict,
    ZoneGrid,
    ZoneLayer,
)
from delivery_bot_planner.steps import Pose2

SIDEWALK, CROSSWALK, STREET, WATER, NO_DATA = 3, 4, 2, 9, 0
ALLOWED = frozenset({3, 4, 6, 10})
ROBOT = Box(-0.085, 0.575, -0.27, 0.27)  # unpadded URDF box
PADDED = Box(-0.135, 0.625, -0.32, 0.32)  # with the planner's 0.05 m


def grid(width=200, height=200, resolution=0.05, origin=(-5.0, -5.0), fill=SIDEWALK, cells=None):
    """A sidewalk; ``cells(x, y) -> code or None`` overrides cells by their centre (map)."""
    data = bytearray([fill] * (width * height))
    if cells is not None:
        for iy in range(height):
            for ix in range(width):
                x = origin[0] + (ix + 0.5) * resolution
                y = origin[1] + (iy + 0.5) * resolution
                code = cells(x, y)
                if code is not None:
                    data[iy * width + ix] = code
    return ZoneGrid(origin[0], origin[1], resolution, width, height, bytes(data))


def street_above(y0, code=STREET):
    return lambda x, y: code if y > y0 else None


def straight(x0, x1, y=0.0, yaw=0.0):
    n = round(abs(x1 - x0) / 0.05)
    return [Pose2(x0 + (x1 - x0) * i / n, y, yaw) for i in range(n + 1)]


def arc(radius, length, left=True):
    """A forward arc from the origin heading +x."""
    n = round(length / 0.05)
    sign = 1.0 if left else -1.0
    out = []
    for i in range(n + 1):
        a = length * i / n / radius
        out.append(Pose2(radius * math.sin(a), sign * radius * (1.0 - math.cos(a)), sign * a))
    return out


# ---- the grid and the footprint -------------------------------------------------------------------------------------


def test_grid_cells_and_codes():
    g = grid(cells=lambda x, y: STREET if (x, y) == (-4.975, -4.975) else None)
    assert g.cell(-5.0, -5.0) == (0, 0)
    assert g.cell(-4.951, -5.0) == (0, 0)
    assert g.cell(-4.949, -5.0) == (1, 0)
    assert g.code(0, 0) == STREET
    assert g.code(-1, 0) == NO_DATA  # outside
    assert g.contains(4.99, 4.99) and not g.contains(5.0, 0.0)
    with pytest.raises(ValueError):
        ZoneGrid(0.0, 0.0, 0.05, 2, 2, bytes(3))


def test_footprint_cells_of_an_axis_aligned_box():
    g = grid(resolution=0.1, origin=(0.0, 0.0), width=10, height=10)
    cells = footprint_cells(g, Pose2(0.0, 0.0, 0.0), Box(0.05, 0.25, 0.05, 0.15))
    assert cells == [(0, 0), (1, 0), (2, 0), (0, 1), (1, 1), (2, 1)]
    # Touching a cell's edge doesn't count.
    assert footprint_cells(g, Pose2(0.0, 0.0, 0.0), Box(0.1, 0.2, 0.1, 0.2)) == [(1, 1)]


def test_footprint_cells_of_a_rotated_box_skip_the_corners_of_its_bounding_box():
    g = grid(resolution=0.1, origin=(-1.0, -1.0), width=20, height=20)
    box = Box(-0.5, 0.5, -0.05, 0.05)  # a thin bar at 45 degrees
    cells = footprint_cells(g, Pose2(0.0, 0.0, math.pi / 4), box)
    ixs = {ix for ix, _ in cells}
    assert len(cells) < len(ixs) ** 2 / 2  # a diagonal band, not the whole bounding box
    assert (g.cell(0.3, 0.3)) in cells and g.cell(0.3, -0.3) not in cells


def test_samples_cover_rotation_too():
    poses = [Pose2(0.0, 0.0, 0.0), Pose2(0.05, 0.0, 0.2)]
    samples = sample_step(poses, 1.0)
    assert len(samples) == 6  # 0.05 m + 0.2 rad x 1 m = 0.25 m
    assert samples[-1] == (pytest.approx(0.05), Pose2(0.05, 0.0, 0.2))


# ---- the step check -------------------------------------------------------------------------------------------------


def test_a_step_on_the_sidewalk_passes():
    g = grid(cells=street_above(1.0))
    assert step_conflict(g, straight(0.0, 0.5), ROBOT, ALLOWED) is None


def test_a_step_whose_arc_cuts_onto_the_street_is_rejected():
    # The street begins 0.40 m left of the start: the footprint (0.27 m + margin) touches it on a left arc.
    g = grid(cells=street_above(0.40))
    assert step_conflict(g, straight(0.0, 0.5), ROBOT, ALLOWED) is None
    conflict = step_conflict(g, arc(1.25, 0.5), ROBOT, ALLOWED)
    assert conflict is not None
    assert conflict.code == STREET
    assert conflict.y > 0.40
    assert 0.0 < conflict.s <= 0.5
    # A right arc goes away from it.
    assert step_conflict(g, arc(1.25, 0.5, left=False), ROBOT, ALLOWED) is None


def test_the_margin_and_the_sweep_padding_count():
    # The street begins at y = 0.30 m, ahead of the robot. 0.27 m half width + 0.025 m sweep padding stays off it,
    # a 0.03 m margin on top reaches it.
    g = grid(cells=lambda x, y: STREET if y > 0.30 and x > 0.7 else None)
    assert step_conflict(g, straight(0.0, 0.5), ROBOT, ALLOWED) is None
    conflict = step_conflict(g, straight(0.0, 0.5), ROBOT.grown(0.03), ALLOWED)
    assert (conflict.x, conflict.y) == (pytest.approx(0.725), pytest.approx(0.325))
    assert conflict.s == pytest.approx(0.1)  # the front (0.575 + 0.03 + 0.025 m) passes 0.70 m after 0.07 m


def test_cells_under_the_start_pose_are_exempt():
    # The robot already stands 2 cm on the street: driving along it is fine, cutting deeper is not.
    g = grid(cells=street_above(0.25))
    assert step_conflict(g, straight(0.0, 0.5), ROBOT, ALLOWED) is not None  # new street cells ahead
    g = grid(cells=lambda x, y: STREET if y > 0.25 and -0.15 < x < 0.62 else None)  # only the patch under the robot
    assert step_conflict(g, straight(0.0, -0.5), ROBOT, ALLOWED) is None  # reversing off it


def test_the_escape_band_lets_a_robot_leave_a_border_it_lies_over():
    # The robot ended a step 3 cm too far left: its step box (0.27 + 0.025 + 0.025 m) reaches 2 cm over the street
    # border at y = 0.30 m, along its whole side. Turning away still touches new cells of the border row at first.
    g = grid(cells=street_above(0.30))
    away = arc(1.25, 0.5, left=False)
    assert step_conflict(g, away, ROBOT.grown(0.025), ALLOWED) is not None
    assert step_conflict(g, away, ROBOT.grown(0.025), ALLOWED, escape_band=0.1) is None
    # The band doesn't let it drive onto the street: deeper than the band is still a conflict.
    into = arc(1.25, 0.5, left=True)
    assert step_conflict(g, into, ROBOT.grown(0.025), ALLOWED, escape_band=0.1) is not None
    # A robot clear of the street gets no band: a step that touches the street 5 cm away is rejected.
    clear = grid(cells=street_above(0.35))
    assert step_conflict(clear, into, ROBOT.grown(0.025), ALLOWED, escape_band=0.1) is not None


def test_no_data_and_outside_the_grid_are_not_forbidden():
    g = grid(cells=street_above(0.40, code=NO_DATA))
    assert step_conflict(g, arc(1.25, 0.5), ROBOT, ALLOWED) is None
    small = grid(width=20, height=20, origin=(-0.5, -0.5))  # 1 m: the step leaves it
    assert step_conflict(small, straight(0.0, 1.0), ROBOT, ALLOWED) is None
    assert step_conflict(None, arc(1.25, 0.5), ROBOT, ALLOWED) is None


def test_crosswalk_is_allowed_water_is_not():
    assert step_conflict(grid(cells=street_above(0.40, CROSSWALK)), arc(1.25, 0.5), ROBOT, ALLOWED) is None
    assert step_conflict(grid(cells=street_above(0.40, WATER)), arc(1.25, 0.5), ROBOT, ALLOWED).code == WATER


def test_the_step_check_reports_the_first_cell_deterministically():
    g = grid(cells=street_above(0.40))
    first = step_conflict(g, arc(1.25, 0.5), ROBOT, ALLOWED)
    assert all(step_conflict(g, arc(1.25, 0.5), ROBOT, ALLOWED) == first for _ in range(3))


# ---- goal snapping --------------------------------------------------------------------------------------------------


def test_a_goal_on_the_sidewalk_stays():
    layer = ZoneLayer(grid(cells=street_above(1.0)))
    snap = snap_goal(layer, Pose2(0.0, 0.0, 0.3), PADDED, ALLOWED, 5.0)
    assert (snap.pose, snap.moved, snap.grid) == (Pose2(0.0, 0.0, 0.3), False, 'fine')


def test_a_goal_on_the_street_moves_to_the_nearest_sidewalk_cell_where_the_robot_fits():
    layer = ZoneLayer(grid(cells=street_above(1.0)))
    snap = snap_goal(layer, Pose2(0.0, 2.0, 0.0), PADDED, ALLOWED, 5.0)
    assert snap.moved and snap.code == STREET
    assert snap.pose.yaw == 0.0  # the heading stays
    assert snap.pose.x == pytest.approx(0.025)  # straight down from the goal's cell
    # The padded footprint (0.32 m to the left) must stay off the street that begins at y = 1.0.
    assert snap.pose.y == pytest.approx(0.675)
    assert snap.distance == pytest.approx(math.hypot(0.025, 1.325))
    assert not footprint_cells(layer.fine, snap.pose, PADDED, lambda ix, iy: layer.fine.code(ix, iy) == STREET)


def test_a_goal_at_the_edge_of_the_sidewalk_moves_inside():
    # The cell is sidewalk, but the robot's footprint would hang over the street.
    layer = ZoneLayer(grid(cells=street_above(1.0)))
    snap = snap_goal(layer, Pose2(0.0, 0.9, 0.0), PADDED, ALLOWED, 5.0)
    assert snap.moved and snap.code == SIDEWALK
    assert snap.pose.y == pytest.approx(0.675)


def test_snapping_ties_break_by_row_then_column():
    # A street column with sidewalk on both sides at the same distance: the lower-left wins, by (row, column).
    g = grid(resolution=0.1, origin=(-5.0, -5.0), width=100, height=100,
             cells=lambda x, y: STREET if abs(x) < 1.0 else None)
    snap = snap_goal(ZoneLayer(g), Pose2(-0.05, 0.05, math.pi / 2), Box(-0.05, 0.05, -0.05, 0.05), ALLOWED, 5.0)
    assert snap.moved
    assert (snap.pose.x, snap.pose.y) == (pytest.approx(-1.05), pytest.approx(0.05))
    again = snap_goal(ZoneLayer(g), Pose2(-0.05, 0.05, math.pi / 2), Box(-0.05, 0.05, -0.05, 0.05), ALLOWED, 5.0)
    assert again == snap


def test_no_allowed_cell_within_the_radius_rejects_the_goal():
    layer = ZoneLayer(grid(cells=street_above(1.0, code=WATER)))
    snap = snap_goal(layer, Pose2(0.0, 4.0, 0.0), PADDED, ALLOWED, 2.0)
    assert snap.pose is None and snap.code == WATER
    assert snap_goal(layer, Pose2(0.0, 4.0, 0.0), PADDED, ALLOWED, 3.5).pose is not None


def test_a_goal_in_no_data_or_without_zones_is_kept():
    layer = ZoneLayer(grid(cells=street_above(1.0, code=NO_DATA)))
    assert snap_goal(layer, Pose2(0.0, 2.0, 0.0), PADDED, ALLOWED, 5.0).pose == Pose2(0.0, 2.0, 0.0)
    assert snap_goal(ZoneLayer(), Pose2(0.0, 2.0, 0.0), PADDED, ALLOWED, 5.0) == \
        snap_goal(ZoneLayer(), Pose2(0.0, 2.0, 0.0), PADDED, ALLOWED, 5.0)
    assert snap_goal(ZoneLayer(), Pose2(0.0, 2.0, 0.0), PADDED, ALLOWED, 5.0).grid == ''
    outside = snap_goal(ZoneLayer(grid()), Pose2(50.0, 2.0, 0.0), PADDED, ALLOWED, 5.0)
    assert (outside.pose, outside.grid) == (Pose2(50.0, 2.0, 0.0), '')


def test_the_coarse_zones_serve_goals_outside_the_window():
    fine = grid(cells=street_above(1.0))
    coarse = grid(width=400, height=400, resolution=0.25, origin=(-50.0, -50.0),
                  cells=lambda x, y: STREET if 20.0 < y < 22.0 else None)
    snap = snap_goal(ZoneLayer(fine, coarse), Pose2(30.0, 21.0, 0.0), PADDED, ALLOWED, 5.0)
    assert snap.grid == 'coarse' and snap.moved
    # The nearest coarse cell where the 0.32 m half width fits: 22.25 ... 22.5 above the street (1.25 m from the
    # goal's cell), not 19.5 ... 19.75 below it (1.5 m).
    assert snap.pose.y == pytest.approx(22.375)
    inside = snap_goal(ZoneLayer(fine, coarse), Pose2(0.0, 2.0, 0.0), PADDED, ALLOWED, 5.0)
    assert inside.grid == 'fine'
