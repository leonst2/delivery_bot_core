import math

import pytest

from delivery_bot_executive.planar_tf import compose, inverse, PlanarTf, yaw_from_quaternion
from delivery_bot_planner.steps import Pose2


def close(a: Pose2, b: Pose2):
    assert (a.x, a.y, math.remainder(a.yaw - b.yaw, 2.0 * math.pi)) == pytest.approx((b.x, b.y, 0.0), abs=1e-12)


def test_compose_and_inverse():
    a = Pose2(1.0, 2.0, 0.7)
    close(compose(a, inverse(a)), Pose2(0.0, 0.0, 0.0))
    close(compose(Pose2(1.0, 0.0, math.pi / 2.0), Pose2(1.0, 0.0, 0.0)), Pose2(1.0, 1.0, math.pi / 2.0))


def test_chain_map_odom_base_link():
    tf = PlanarTf()
    tf.set('map', 'odom', Pose2(10.0, 0.0, math.pi / 2.0))
    tf.set('odom', 'base_link', Pose2(1.0, 0.0, 0.0))
    tf.set('base_link', 'lidar_link', Pose2(0.455, 0.0, 0.0))  # static
    close(tf.lookup('map', 'base_link'), Pose2(10.0, 1.0, math.pi / 2.0))
    close(tf.lookup('base_link', 'map'), inverse(Pose2(10.0, 1.0, math.pi / 2.0)))
    close(tf.lookup('odom', 'lidar_link'), Pose2(1.455, 0.0, 0.0))
    close(tf.lookup('lidar_link', 'base_link'), Pose2(-0.455, 0.0, 0.0))
    close(tf.lookup('map', 'map'), Pose2(0.0, 0.0, 0.0))


def test_latest_transform_wins():
    tf = PlanarTf()
    tf.set('odom', 'base_link', Pose2(1.0, 0.0, 0.0))
    tf.set('/odom', 'base_link', Pose2(2.0, 0.0, 0.0))
    close(tf.lookup('odom', 'base_link'), Pose2(2.0, 0.0, 0.0))


def test_unconnected_frames():
    tf = PlanarTf()
    tf.set('odom', 'base_link', Pose2(1.0, 0.0, 0.0))
    assert tf.lookup('map', 'base_link') is None
    assert tf.lookup('map', 'nothing') is None
    tf.clear()
    assert tf.lookup('odom', 'base_link') is None


def test_yaw_from_quaternion():
    yaw = 2.5
    assert yaw_from_quaternion(0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)) == pytest.approx(yaw)
