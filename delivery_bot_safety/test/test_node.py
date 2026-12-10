"""The safety node on its own (no planner, no executive): forwarding, the scan stop and its latency, the latch."""

import math
import os
import statistics
import subprocess
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from delivery_bot_interfaces.msg import AckermannCommand

LIDAR_X = 0.455  # lidar_fallback_x: no /tf_static in this test
FRONT = 0.625  # padded footprint front edge in base_link


def spin_until(node, predicate, timeout=8.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.01)
        if predicate():
            return
    raise AssertionError('timed out waiting for the safety node')


def scan(obstacle_ahead=None):
    """A 360-beam scan in lidar_link, empty except one return straight ahead `obstacle_ahead` m from the front."""
    message = LaserScan()
    message.header.frame_id = 'lidar_link'
    message.angle_min = -math.pi
    message.angle_increment = 2.0 * math.pi / 360
    message.angle_max = message.angle_min + 359 * message.angle_increment
    message.range_min = 0.05
    message.range_max = 20.0
    message.ranges = [math.inf] * 360
    if obstacle_ahead is not None:
        message.ranges[180] = FRONT + obstacle_ahead - LIDAR_X
    return message


def command(speed, steering=0.0):
    message = AckermannCommand()
    message.header.frame_id = 'base_link'
    message.speed = speed
    message.steering_angle = steering
    return message


def odom(speed):
    message = Odometry()
    message.twist.twist.linear.x = speed
    return message


def test_scan_stop_latch_and_release(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '88')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    process = subprocess.Popen([os.environ['SAFETY_EXECUTABLE']], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               text=True)
    rclpy.init()
    node = rclpy.create_node('safety_test')
    out, states = [], []
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscriptions = [
        node.create_subscription(AckermannCommand, '/drive_cmd', out.append, 10),
        node.create_subscription(String, '/safety/state', lambda m: states.append(m.data), latched),
    ]
    raw_pub = node.create_publisher(AckermannCommand, '/drive_cmd_raw', 10)
    scan_pub = node.create_publisher(LaserScan, '/scan/filtered', qos_profile_sensor_data)
    odom_pub = node.create_publisher(Odometry, '/odom', 10)
    release = node.create_client(Trigger, '/safety/release')

    def call_release():
        future = release.call_async(Trigger.Request())
        spin_until(node, future.done)
        return future.result()

    def drive_clear():
        """Clear scan, robot moving at 1 m/s, a 1 m/s command forwarded unchanged.

        Repeated until it is: topics aren't ordered against each other, and on a loaded machine the clear scan can
        arrive after the command. The node then rightly holds the robot, without a scan (NO_SCAN) or, with the last
        trial's obstacle still its newest scan, latched (released here, the obstacle is beyond the margin)."""
        deadline = time.monotonic() + 8.0
        while True:
            odom_pub.publish(odom(1.0))
            scan_pub.publish(scan())
            rclpy.spin_once(node, timeout_sec=0.05)
            out.clear()
            raw_pub.publish(command(1.0))
            spin_until(node, lambda: bool(out))
            if out[-1].speed == 1.0:
                return
            assert time.monotonic() < deadline, f'clear 1 m/s command not forwarded: {out[-1].speed}, {states[-1]}'
            if states[-1].startswith('STOPPED_LATCHED'):
                call_release()

    def wait_latched(obstacle_ahead):
        """The stop zone hit latches only while the robot moves. The odometry can arrive after the scan, and the node
        then sees the robot at rest and blocks instead (BLOCKED, not latched): resend both until it latches."""
        deadline = time.monotonic() + 8.0
        while not states[-1].startswith('STOPPED_LATCHED'):
            assert time.monotonic() < deadline, f'not latched: {states[-1]}'
            if states[-1].startswith('BLOCKED'):
                odom_pub.publish(odom(1.0))
                scan_pub.publish(scan(obstacle_ahead))
            rclpy.spin_once(node, timeout_sec=0.05)

    try:
        spin_until(node, lambda: release.service_is_ready() and raw_pub.get_subscription_count() > 0
                   and scan_pub.get_subscription_count() > 0 and odom_pub.get_subscription_count() > 0)
        spin_until(node, lambda: any(s.startswith('FORWARDING') for s in states))

        # Scan -> stop latency, ten times: each time a moving robot sees an obstacle 0.2 m ahead.
        latencies = []
        for _ in range(10):
            drive_clear()
            out.clear()
            t0 = time.monotonic()
            scan_pub.publish(scan(obstacle_ahead=0.2))
            spin_until(node, lambda: bool(out), timeout=2.0)
            latencies.append(time.monotonic() - t0)
            assert out[-1].speed == 0.0
            wait_latched(0.2)
            # Latched: the controller's commands don't move the robot, even with the obstacle gone.
            odom_pub.publish(odom(0.0))
            scan_pub.publish(scan())
            rclpy.spin_once(node, timeout_sec=0.05)
            out.clear()
            raw_pub.publish(command(0.5))
            spin_until(node, lambda: bool(out))
            assert out[-1].speed == 0.0
            result = call_release()
            assert result.success, result.message
        print(f'scan -> stop latency: median {statistics.median(latencies) * 1e3:.1f} ms')
        if 'CI' not in os.environ:  # wall-clock limits aren't asserted on shared runners
            assert statistics.median(latencies) < 0.020, latencies

        # No release while the obstacle is still right in front.
        drive_clear()
        scan_pub.publish(scan(obstacle_ahead=0.05))
        wait_latched(0.05)
        odom_pub.publish(odom(0.0))
        rclpy.spin_once(node, timeout_sec=0.05)
        result = call_release()
        assert not result.success
        assert result.message == 'obstacle within the stop margin ahead'
        assert subscriptions
    finally:
        node.destroy_node()
        rclpy.shutdown()
        process.terminate()
        output, _ = process.communicate(timeout=10)
        assert process.returncode in (0, -15), output
