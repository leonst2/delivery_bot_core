#!/usr/bin/env python3
"""loc_eval: /pose against the simulation's /ground_truth/odom (delivery_bot_core#8).

For checks in the simulation, until the metrics recorder (#23) exists. Every /pose (one per filter update, stamped
with its scan) is compared with the ground truth at the nearest stamp (within one physics step). A jump of the ground
truth by more than --jump m between two samples, or its clock going back, is a teleport (/sim/reset): from there on
the script counts the updates until the estimate is within the tracking accuracy again and stays there. Prints:

- updates, mean and largest position and yaw error (from the first update within the accuracy on)
- share of updates whose true error lies within 3 sigma of the reported covariance (x, y and yaw, all three)
- per teleport: updates until recovered (or "not recovered")
- /pose rate

  python3 delivery_bot_localization/scripts/loc_eval.py --duration 120 --ros-args -p use_sim_time:=true

Uses ground truth, so it is evaluation only: the stack never reads this topic in mcl mode.
"""

import argparse
import bisect
import math
import sys
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node

STEP_NS = 25_000_000  # a little more than one 50 Hz physics step


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class LocEval(Node):
    def __init__(self, jump, max_position, max_yaw_deg, verbose=False):
        super().__init__('loc_eval')
        self.verbose = verbose
        self.jump = jump
        self.max_position = max_position
        self.max_yaw = math.radians(max_yaw_deg)
        self.truth_stamps = []
        self.truth = []  # (x, y, yaw), parallel to truth_stamps
        self.pending = []  # /pose messages waiting for ground truth past their stamp
        self.samples = []  # (t, position error, yaw error, within 3 sigma)
        self.teleports = []  # index into samples where each teleport starts
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 200)
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self.on_pose, 50)

    def on_truth(self, msg):
        t = stamp_ns(msg.header.stamp)
        p = msg.pose.pose
        sample = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.truth_stamps:
            last_t, last = self.truth_stamps[-1], self.truth[-1]
            if t < last_t - 1_000_000_000 or math.hypot(sample[0] - last[0], sample[1] - last[1]) > self.jump:
                self.teleports.append(len(self.samples))
                self.truth_stamps.clear()
                self.truth.clear()
                self.pending.clear()
            elif t <= last_t:
                return
        self.truth_stamps.append(t)
        self.truth.append(sample)
        if len(self.truth_stamps) > 5000:
            del self.truth_stamps[:1000]
            del self.truth[:1000]
        self.match()

    def on_pose(self, msg):
        self.pending.append(msg)
        self.match()

    def match(self):
        if not self.truth_stamps:
            return
        newest = self.truth_stamps[-1]
        keep = []
        for msg in self.pending:
            t = stamp_ns(msg.header.stamp)
            if t > newest:
                keep.append(msg)
                continue
            i = bisect.bisect_left(self.truth_stamps, t)
            best = min((j for j in (i - 1, i) if 0 <= j < len(self.truth_stamps)),
                       key=lambda j: abs(self.truth_stamps[j] - t), default=None)
            if best is None or abs(self.truth_stamps[best] - t) > STEP_NS:
                continue
            x, y, yaw = self.truth[best]
            p = msg.pose.pose
            ex, ey = p.position.x - x, p.position.y - y
            eyaw = wrap(yaw_of(p.orientation) - yaw)
            c = msg.pose.covariance
            sx, sy, syaw = (math.sqrt(max(c[k], 1e-12)) for k in (0, 7, 35))
            within = abs(ex) <= 3 * sx and abs(ey) <= 3 * sy and abs(eyaw) <= 3 * syaw
            self.samples.append((t * 1e-9, math.hypot(ex, ey), abs(eyaw), within))
            if self.verbose:
                print(f'{t * 1e-9:.3f}: truth ({x:.2f}, {y:.2f}, {math.degrees(yaw):.1f} deg), error '
                      f'{math.hypot(ex, ey):.3f} m / {math.degrees(abs(eyaw)):.2f} deg', flush=True)
        self.pending = keep

    def ok(self, sample):
        return sample[1] < self.max_position and sample[2] < self.max_yaw

    def settle(self, samples):
        """Updates until the estimate is within the accuracy and stays there (None: not at the end)."""
        last_bad = max((k for k, s in enumerate(samples) if not self.ok(s)), default=-1)
        return last_bad + 2 if last_bad + 1 < len(samples) else None

    def report(self):
        if not self.samples:
            print('no /pose matched with /ground_truth/odom')
            return 1
        segments = [0, *self.teleports, len(self.samples)]
        tracked = []
        for start, end in zip(segments, segments[1:], strict=False):
            part = self.samples[start:end]
            first_ok = next((k for k, s in enumerate(part) if self.ok(s)), None)
            if first_ok is not None:
                tracked.extend(part[first_ok:])
        print(f'updates: {len(self.samples)}')
        if tracked:
            n = len(tracked)
            print(f'tracking ({n} updates): mean error {sum(s[1] for s in tracked) / n:.3f} m / '
                  f'{math.degrees(sum(s[2] for s in tracked) / n):.2f} deg, largest '
                  f'{max(s[1] for s in tracked):.3f} m / {math.degrees(max(s[2] for s in tracked)):.2f} deg')
        print(f'within 3 sigma: {100.0 * sum(s[3] for s in self.samples) / len(self.samples):.1f} %')
        for k, start in enumerate(self.teleports):
            end = segments[k + 2]
            n = self.settle(self.samples[start:end])
            print(f'teleport {k + 1}: ' + (f'recovered after {n} updates' if n else 'not recovered'))
        span = self.samples[-1][0] - self.samples[0][0]
        if span > 0:
            print(f'/pose rate: {(len(self.samples) - 1) / span:.1f} Hz (sim time)')
        return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--duration', type=float, default=60.0, help='s of wall time to record')
    parser.add_argument('--jump', type=float, default=1.0, help='m, ground-truth jump that counts as a teleport')
    parser.add_argument('--max-position', type=float, default=0.15, help='m, tracking accuracy')
    parser.add_argument('--max-yaw', type=float, default=2.0, help='deg, tracking accuracy')
    parser.add_argument('--verbose', action='store_true', help='print every matched update')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = LocEval(args.jump, args.max_position, args.max_yaw, args.verbose)
    deadline = time.monotonic() + args.duration
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    status = node.report()
    node.destroy_node()
    rclpy.try_shutdown()
    return status


if __name__ == '__main__':
    sys.exit(main())
