import math
import os
import re

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped, Vector3
import pytest
from sensor_msgs.msg import Imu
from std_msgs.msg import Header
from visualization_msgs.msg import Marker

from delivery_bot_interfaces.msg import (
    AckermannCommand,
    CollisionEvent,
    GridStepState,
    TrackedObstacle,
    TrackedObstacleArray,
)
from delivery_bot_viz import markers


def track(track_id, x=1.0, y=2.0, vx=0.5, vy=0.0, cov=(0.04, 0.0, 0.0, 0.01), horizon=2.0):
    return TrackedObstacle(
        id=track_id, position=Point(x=x, y=y), velocity=Vector3(x=vx, y=vy), radius=0.3,
        position_covariance=list(cov), predicted_position=Point(x=x + vx * horizon, y=y + vy * horizon),
        prediction_horizon=horizon, age=4.0)


def by_id(array):
    return {m.id: m for m in array.markers if m.action == Marker.ADD}


def test_every_array_starts_with_delete_all():
    header = Header(frame_id='map')
    arrays = [
        markers.tracked_obstacles(TrackedObstacleArray(header=header)),
        markers.grid_step(GridStepState(header=header)),
        markers.footprint(header, **markers.FOOTPRINT_DEFAULTS),
        markers.drive_command(AckermannCommand(header=header), markers.WHEELBASE_DEFAULT),
        markers.imu(Imu(header=header)),
        markers.collision(CollisionEvent(header=header)),
    ]
    for array in arrays:
        assert array.markers[0].action == Marker.DELETEALL


def test_empty_track_array_only_clears():
    array = markers.tracked_obstacles(TrackedObstacleArray(header=Header(frame_id='map')))
    assert len(array.markers) == 1


def test_track_markers_have_stable_ids_and_geometry():
    msg = TrackedObstacleArray(header=Header(frame_id='map'), obstacles=[track(3), track(7, x=-1.0)])
    first, again = markers.tracked_obstacles(msg), markers.tracked_obstacles(msg)
    assert first == again
    ids = by_id(first)
    assert {3 * 8 + k for k in range(6)} <= set(ids)
    body = ids[3 * 8]
    assert body.type == Marker.CYLINDER
    assert body.scale.x == pytest.approx(0.6)
    arrow = ids[3 * 8 + 1]
    assert arrow.points[1].x - arrow.points[0].x == pytest.approx(0.5)
    ghost = ids[3 * 8 + 3]
    assert ghost.pose.position.x == pytest.approx(2.0)
    assert ids[3 * 8 + 5].text.startswith('#3 0.5 m/s')


def test_standing_track_has_no_arrow_and_no_prediction():
    msg = TrackedObstacleArray(header=Header(frame_id='map'), obstacles=[track(1, vx=0.0, horizon=0.0)])
    ids = by_id(markers.tracked_obstacles(msg))
    assert 8 + 1 not in ids and 8 + 2 not in ids and 8 + 3 not in ids


def test_covariance_ellipse_axes():
    # Variances 0.04 along x and 0.01 along y: 2 sigma half axes 0.4 and 0.2.
    outline = markers.covariance_ellipse(0.04, 0.0, 0.01)
    assert max(abs(x) for x, _ in outline) == pytest.approx(0.4)
    assert max(abs(y) for _, y in outline) == pytest.approx(0.2, abs=1e-3)
    assert outline[0] == pytest.approx(outline[-1])
    # Rotated: equal variances with correlation put the major axis on the diagonal.
    x, y = markers.covariance_ellipse(0.02, 0.01, 0.02)[0]
    assert math.atan2(y, x) == pytest.approx(math.pi / 4)
    assert math.hypot(x, y) == pytest.approx(2 * math.sqrt(0.03))


@pytest.mark.parametrize('cov', [(0.0, 0.0, 0.0), (0.01, 0.1, 0.01), (math.nan, 0.0, 0.01)])
def test_degenerate_covariance_gives_no_ellipse(cov):
    assert markers.covariance_ellipse(*cov) == []


def test_ground_truth_is_drawn_as_rings():
    msg = TrackedObstacleArray(header=Header(frame_id='map'), obstacles=[track(2)])
    ids = by_id(markers.tracked_obstacles(msg, ns='ground_truth', outline_only=True))
    assert [m.type for m in ids.values()] == [Marker.LINE_STRIP]


def test_grid_step_text_colour_and_goal():
    goal = PoseStamped(header=Header(frame_id='map'))
    goal.pose.position.x = 5.0
    msg = GridStepState(state=GridStepState.FAILED, state_name='FAILED', step_index=4, replans=2, yields=1,
                        goal=goal, detail='no path')
    ids = by_id(markers.grid_step(msg))
    text = ids[0]
    assert text.header.frame_id == 'base_link'
    assert text.text == 'FAILED | step 4 | replans 2 | yields 1\nno path'
    assert (text.color.r, text.color.g) == pytest.approx((1.0, 0.2))
    assert ids[1].header.frame_id == 'map'
    assert ids[1].pose.position.x == 5.0


def test_grid_step_without_goal_has_only_text():
    assert set(by_id(markers.grid_step(GridStepState(state=GridStepState.IDLE, state_name='IDLE')))) == {0}


def test_footprint_outlines():
    ids = by_id(markers.footprint(Header(frame_id='base_link'), 0.0, 1.0, -0.5, 0.5, 0.1))
    body, padded = ids[0], ids[1]
    assert [(p.x, p.y) for p in body.points] == [(0.0, -0.5), (1.0, -0.5), (1.0, 0.5), (0.0, 0.5), (0.0, -0.5)]
    assert (padded.points[0].x, padded.points[0].y) == pytest.approx((-0.1, -0.6))


def test_drive_arc_matches_the_bicycle_model():
    straight = markers.drive_arc(0.0, 0.49)
    assert straight[-1] == pytest.approx((markers.ARC_LENGTH, 0.0))
    # 15 deg left: radius L / tan(15 deg); the end point lies on that circle around (0, R).
    radius = 0.49 / math.tan(math.radians(15.0))
    for x, y in markers.drive_arc(math.radians(15.0), 0.49):
        assert math.hypot(x, y - radius) == pytest.approx(radius)
    assert markers.drive_arc(math.radians(15.0), 0.49)[-1][1] > 0.0
    assert markers.drive_arc(0.0, 0.49, reverse=True)[-1][0] == pytest.approx(-markers.ARC_LENGTH)


def test_drive_command_reverses_behind_the_robot():
    ids = by_id(markers.drive_command(AckermannCommand(speed=-0.3, steering_angle=0.1), 0.49))
    assert ids[0].header.frame_id == 'base_link'
    assert ids[0].points[-1].x < 0.0
    assert ids[1].text.startswith('-0.30 m/s')


def test_imu_arrows_scale():
    msg = Imu()
    msg.linear_acceleration.z = 9.81
    msg.angular_velocity.z = 1.0
    ids = by_id(markers.imu(msg))
    assert ids[0].points[1].z - ids[0].points[0].z == pytest.approx(0.981)
    assert ids[1].points[1].z - ids[1].points[0].z == pytest.approx(0.5)


def test_collision_text_has_a_lifetime():
    ids = by_id(markers.collision(CollisionEvent(robot_link='base_link', other_object='Bollard', impulse=2.5)))
    assert ids[0].text == 'hit Bollard with base_link (2.5 N s)'
    assert ids[0].lifetime.sec == int(markers.COLLISION_LIFETIME)


def _header_value(package, relative, pattern):
    prefix = get_package_prefix(package)
    for root in (os.path.join(prefix, 'include', package), os.path.join(prefix, 'include')):
        path = os.path.join(root, relative)
        if os.path.exists(path):
            with open(path, encoding='utf-8') as f:
                return float(re.search(pattern, f.read()).group(1))
    raise FileNotFoundError(relative)


@pytest.mark.parametrize('key', sorted(markers.FOOTPRINT_DEFAULTS))
def test_footprint_defaults_match_the_planner(key):
    value = _header_value('delivery_bot_collision', 'delivery_bot_collision/footprint.hpp',
                          rf'double {key}\{{(-?[0-9.]+)\}}')
    assert markers.FOOTPRINT_DEFAULTS[key] == value


def test_wheelbase_default_matches_the_geometry_library():
    value = _header_value('delivery_bot_geometry', 'delivery_bot_geometry/primitives.hpp',
                          r'double wheelbase\{([0-9.]+)\}')
    assert markers.WHEELBASE_DEFAULT == value


def test_pose_covariance_uses_only_the_planar_part():
    msg = PoseWithCovarianceStamped(header=Header(frame_id='map'))
    msg.pose.pose.position.x = 3.0
    msg.pose.pose.orientation.w = 1.0
    cov = [0.0] * 36
    cov[0], cov[7], cov[35] = 0.04, 0.01, 0.01
    cov[14] = cov[21] = cov[28] = 1e6  # z, roll, pitch unknown, as localization reports them
    msg.pose.covariance = cov
    ids = by_id(markers.pose_covariance(msg))
    ellipse, wedge = ids[0], ids[1]
    assert max(p.x for p in ellipse.points) == pytest.approx(3.4)
    assert max(abs(p.z) for p in ellipse.points) < 0.1
    # Yaw: 2 sigma = 0.2 rad either side of the heading.
    ends = [p for i, p in enumerate(wedge.points) if i % 2 == 1]
    assert sorted(math.atan2(p.y, p.x - 3.0) for p in ends) == pytest.approx([-0.2, 0.2])


def test_status_markers_use_the_latest_transform():
    # A latched state stamped long ago must not be looked up at its stamp (it would fall out of the TF buffer).
    state = GridStepState(state=GridStepState.PLAN, state_name='PLAN')
    state.header.stamp.sec = 10
    state.goal.header.frame_id = 'map'
    state.goal.header.stamp.sec = 10
    for marker in markers.grid_step(state).markers:
        assert (marker.header.stamp.sec, marker.header.stamp.nanosec) == (0, 0)
    event = CollisionEvent()
    event.header.stamp.sec = 10
    assert markers.collision(event).markers[1].header.stamp.sec == 0


def test_markers_are_frame_locked():
    # Otherwise RViz transforms them once on arrival: the latched footprint would stay where the robot was.
    array = markers.footprint(Header(frame_id='base_link'), **markers.FOOTPRINT_DEFAULTS)
    assert all(m.frame_locked for m in array.markers if m.action == Marker.ADD)
