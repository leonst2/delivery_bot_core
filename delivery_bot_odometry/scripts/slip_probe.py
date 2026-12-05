#!/usr/bin/env python3
"""slip_probe: drives fixed speed profiles in the simulation and measures wheel slip and its effect on /odom
(delivery_bot_core#47).

Drives `/drive_cmd` directly, so start it while the stack is idle (no goal; the step controller only publishes while it
executes a step). Commands are clocked by the /joint_states stamps (sim time). Per profile it compares:

- true distance (ground truth, signed along the heading)
- rear-wheel distance (encoder positions x wheel radius)
- /odom distance (signed along its heading)
- slide: true distance while both rear wheels stand still (locked wheels)
- spin: wheel distance while the body stands still
- zero-velocity updates during a slide: /odom speed 0 while the true speed is above 0.05 m/s

and prints one table row per profile (plus --csv for the raw samples).

  python3 delivery_bot_odometry/scripts/slip_probe.py --ros-args -p use_sim_time:=true

Uses ground truth, so it is evaluation only.
"""

import argparse
import math
import sys

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState

from delivery_bot_interfaces.msg import AckermannCommand

WHEEL_RADIUS = 0.085
STILL = 0.02  # m/s
REAR = ('rear_left_wheel_joint', 'rear_right_wheel_joint')
MAX_STEER = math.radians(20.0)


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def ramp(t, t0, t1, v0, v1):
    if t <= t0:
        return v0
    if t >= t1:
        return v1
    return v0 + (v1 - v0) * (t - t0) / (t1 - t0)


def grid_steps(stop_ramp):
    """Four 0.5 m grid steps like the step controller: up at 0.5 m/s² to 0.6 m/s, then an instant (or ramped) stop."""
    up = 1.2  # s to 0.6 m/s
    cruise = 0.35
    down = 1.2 if stop_ramp else 0.0
    period = up + cruise + down + 1.5

    def speed(t):
        k, u = divmod(t, period)
        if k >= 4:
            return None
        if u < up:
            return 0.5 * u
        if u < up + cruise:
            return 0.6
        if u < up + cruise + down:
            return 0.6 - 0.5 * (u - up - cruise)
        return 0.0
    return speed


def profile(segments):
    """(duration, speed or (v0, v1) ramp, steering) segments; returns speed, steering by time."""
    def command(t):
        start = 0.0
        for duration, v, steer in segments:
            if t < start + duration:
                if isinstance(v, tuple):
                    return ramp(t, start, start + duration, v[0], v[1]), steer
                return v, steer
            start += duration
        return None
    return command


def steps_profile(stop_ramp):
    speed = grid_steps(stop_ramp)
    return lambda t: None if speed(t) is None else (speed(t), 0.0)


PROFILES = [
    ('grid steps, instant stop', steps_profile(False)),
    ('grid steps, ramped stop', steps_profile(True)),
    ('instant stop from 1.0 m/s', profile([(2.0, (0.0, 1.0), 0.0), (1.0, 1.0, 0.0), (2.0, 0.0, 0.0)])),
    ('instant start to 0.6 m/s', profile([(2.0, 0.6, 0.0), (2.0, (0.6, 0.0), 0.0), (1.0, 0.0, 0.0)])),
    ('reverse, instant start and stop', profile([(2.5, -0.5, 0.0), (2.0, 0.0, 0.0)])),
    ('three-point turn', profile([
        (2.5, 0.5, MAX_STEER), (1.5, 0.0, MAX_STEER),
        (2.5, -0.5, -MAX_STEER), (1.5, 0.0, -MAX_STEER),
        (2.5, 0.5, MAX_STEER), (1.5, 0.0, 0.0)])),
]


class Probe(Node):
    def __init__(self, settle, csv):
        super().__init__('slip_probe')
        self.settle = settle
        self.csv = csv
        self.truth = {}  # stamp -> (x, y, yaw, forward speed)
        self.odom = {}  # stamp -> (x, y, yaw, speed)
        self.accel = {}  # stamp -> longitudinal specific force
        self.rows = []  # per joint state while a profile runs
        self.index = 0
        self.t0 = None
        self.pause_until = None
        self.prev_wheel = None
        self.results = []
        self.pub = self.create_publisher(AckermannCommand, '/drive_cmd', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 200)
        self.create_subscription(Odometry, '/odom', self.on_odom, 200)
        self.create_subscription(Imu, '/imu', lambda m: self.accel.__setitem__(
            stamp_ns(m.header.stamp), m.linear_acceleration.x), 200)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 200)

    def on_truth(self, msg):
        p = msg.pose.pose
        yaw = yaw_of(p.orientation)
        # The twist is in base_link (child frame), so linear.x is the forward speed.
        self.truth[stamp_ns(msg.header.stamp)] = (p.position.x, p.position.y, yaw, msg.twist.twist.linear.x)

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom[stamp_ns(msg.header.stamp)] = (p.position.x, p.position.y, yaw_of(p.orientation),
                                                 msg.twist.twist.linear.x)

    def send(self, speed, steer):
        msg = AckermannCommand()
        msg.speed = float(speed)
        msg.steering_angle = float(steer)
        self.pub.publish(msg)

    def on_joints(self, msg):
        t = stamp_ns(msg.header.stamp)
        index = {name: k for k, name in enumerate(msg.name)}
        if not all(name in index for name in REAR):
            return
        wheel = sum(msg.position[index[name]] for name in REAR) * 0.5 * WHEEL_RADIUS
        wheel_v = sum(msg.velocity[index[name]] for name in REAR) * 0.5 * WHEEL_RADIUS
        if self.index >= len(PROFILES):
            return
        if self.pause_until is not None:
            self.send(0.0, 0.0)
            if t < self.pause_until:
                return
            self.pause_until = None
            self.t0 = None
        if self.t0 is None:
            self.t0 = t
            self.rows = []
        name, command = PROFILES[self.index]
        out = command((t - self.t0) * 1e-9)
        if out is None:
            self.send(0.0, 0.0)
            self.finish(name)
            self.index += 1
            self.pause_until = t + int(self.settle * 1e9)
            return
        self.send(*out)
        self.rows.append((t, out[0], wheel, wheel_v))

    def finish(self, name):
        samples = [(t, cmd, w, wv, self.truth[t], self.odom[t], self.accel.get(t))
                   for t, cmd, w, wv in self.rows if t in self.truth and t in self.odom]
        if len(samples) < 2:
            self.get_logger().warn(f'{name}: no matched samples')
            return
        true_d = wheel_d = odom_d = slide = spin = 0.0
        zupt_slide = 0
        for (t0, _, w0, _, g0, o0, _), (t1, _, w1, wv1, g1, o1, _) in zip(samples, samples[1:], strict=False):
            dg = (g1[0] - g0[0]) * math.cos(g0[2]) + (g1[1] - g0[1]) * math.sin(g0[2])
            do = (o1[0] - o0[0]) * math.cos(o0[2]) + (o1[1] - o0[1]) * math.sin(o0[2])
            dw = w1 - w0
            true_d += abs(dg)
            wheel_d += abs(dw)
            odom_d += abs(do)
            dt = (t1 - t0) * 1e-9
            if abs(wv1) < STILL and abs(dg) / dt > STILL:
                slide += abs(dg)
            if abs(dg) / dt < STILL and abs(dw) / dt > STILL:
                spin += abs(dw)
            if g1[3] and abs(g1[3]) > 0.05 and o1[3] == 0.0:
                zupt_slide += 1
        err = 100.0 * (odom_d - true_d) / true_d if true_d > 0 else float('nan')
        self.results.append((name, true_d, wheel_d, odom_d, err, slide, spin, zupt_slide))
        if self.csv:
            with open(self.csv, 'a') as f:
                for t, cmd, w, wv, g, o, a in samples:
                    f.write(f'{name.replace(",", ";")},{t * 1e-9:.3f},{cmd:.3f},{w:.4f},{wv:.4f},{g[0]:.4f},{g[1]:.4f},'
                            f'{g[3]:.4f},{o[0]:.4f},{o[1]:.4f},{o[3]:.4f},{a if a is not None else ""}\n')

    def report(self):
        print(f'{"profile":34} {"true m":>7} {"wheel m":>8} {"odom m":>7} {"odom err":>9} {"slide m":>8} '
              f'{"spin m":>7} {"ZUPT in slide":>13}')
        for name, true_d, wheel_d, odom_d, err, slide, spin, zupt in self.results:
            print(f'{name:34} {true_d:7.3f} {wheel_d:8.3f} {odom_d:7.3f} {err:8.1f}% {slide:8.3f} {spin:7.3f} '
                  f'{zupt:13d}')
        return 0 if self.results else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--settle', type=float, default=2.0, help='s (sim) of standstill between profiles')
    parser.add_argument('--csv', default='', help='append the raw samples to this file')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = Probe(args.settle, args.csv)
    try:
        while rclpy.ok() and node.index < len(PROFILES):
            rclpy.spin_once(node, timeout_sec=0.1)
        for _ in range(20):
            node.send(0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    status = node.report()
    node.destroy_node()
    rclpy.try_shutdown()
    return status


if __name__ == '__main__':
    sys.exit(main())
