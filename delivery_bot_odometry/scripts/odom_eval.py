#!/usr/bin/env python3
"""odom_eval: /odom against the simulation's /ground_truth/odom (delivery_bot_core#7).

For checks in the simulation, until the metrics recorder (#23) exists. The first /odom message with a ground-truth
sample of the same stamp anchors odom in map; after that, every /odom pose is compared with the ground truth at its
stamp. Start it together with the odometry node (or after /sim/reset), because it takes the odometry's covariance
as the uncertainty since the anchor. Prints:

- distance travelled (ground truth), final position error and drift in % of the distance
- final and largest yaw error
- share of samples whose true error lies within 3 sigma of the reported covariance (x, y and yaw, all three)
- standstill latency: time from the ground truth dropping below --standstill m/s to /odom doing so
- /odom rate

  python3 delivery_bot_odometry/scripts/odom_eval.py --duration 120 --ros-args -p use_sim_time:=true

Uses ground truth, so it is evaluation only: the stack never reads this topic.
"""

import argparse
import math
import sys

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class OdomEval(Node):
    def __init__(self, standstill):
        super().__init__('odom_eval')
        self.standstill = standstill
        self.truth = {}  # stamp ns -> (x, y, yaw, speed)
        self.pending = []  # /odom messages waiting for their ground truth
        self.anchor = None  # (odom pose, map pose) of the first matched sample
        self.samples = []  # (t, error x, error y, error yaw, sx, sy, syaw, truth speed, odom speed)
        self.distance = 0.0
        self.last_truth = None
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 200)
        self.create_subscription(Odometry, '/odom', self.on_odom, 200)

    def on_truth(self, msg):
        p = msg.pose.pose
        sample = (p.position.x, p.position.y, yaw_of(p.orientation), msg.twist.twist.linear.x)
        self.truth[stamp_ns(msg.header.stamp)] = sample
        self.match()

    def on_odom(self, msg):
        self.pending.append(msg)
        self.match()

    def match(self):
        keep = []
        for msg in self.pending:
            stamp = stamp_ns(msg.header.stamp)
            truth = self.truth.pop(stamp, None)
            if truth is None:
                keep.append(msg)
                continue
            self.add(stamp, msg, truth)
        self.pending = keep[-500:]
        if len(self.truth) > 2000:
            for stamp in sorted(self.truth)[:-1000]:
                del self.truth[stamp]

    def add(self, stamp, msg, truth):
        p = msg.pose.pose
        odom = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.anchor is None:
            self.anchor = (odom, truth[:3])
        (ox, oy, oyaw), (mx, my, myaw) = self.anchor
        # Ground truth expressed in the odom frame: undo the map pose of the anchor, apply the odom pose of it.
        dx, dy = truth[0] - mx, truth[1] - my
        c, s = math.cos(myaw - oyaw), math.sin(myaw - oyaw)
        tx = ox + c * dx + s * dy
        ty = oy - s * dx + c * dy
        tyaw = wrap(truth[2] - myaw + oyaw)

        if self.last_truth is not None:
            self.distance += math.hypot(truth[0] - self.last_truth[0], truth[1] - self.last_truth[1])
        self.last_truth = truth

        cov = msg.pose.covariance
        sigma = (math.sqrt(max(cov[0], 0.0)), math.sqrt(max(cov[7], 0.0)), math.sqrt(max(cov[35], 0.0)))
        self.samples.append((stamp * 1e-9, odom[0] - tx, odom[1] - ty, wrap(odom[2] - tyaw), *sigma,
                             truth[3], msg.twist.twist.linear.x))

    def report(self):
        if len(self.samples) < 2:
            return 'not enough matched samples (is the simulation running and publishing /ground_truth/odom?)'
        first, last = self.samples[0], self.samples[-1]
        duration = last[0] - first[0]
        final_error = math.hypot(last[1], last[2])
        max_yaw = max(abs(s[3]) for s in self.samples)
        inside = sum(1 for s in self.samples
                     if abs(s[1]) <= 3 * s[4] and abs(s[2]) <= 3 * s[5] and abs(s[3]) <= 3 * s[6])

        latencies = []
        for i in range(1, len(self.samples)):
            if abs(self.samples[i][7]) < self.standstill <= abs(self.samples[i - 1][7]):
                t0 = self.samples[i][0]
                for s in self.samples[i:]:
                    if abs(s[8]) < self.standstill:
                        latencies.append(s[0] - t0)
                        break

        drift = 100.0 * final_error / self.distance if self.distance > 0 else float('nan')
        lines = [
            f'samples:           {len(self.samples)} over {duration:.1f} s ({len(self.samples) / duration:.1f} Hz)',
            f'distance:          {self.distance:.2f} m',
            f'final error:       {final_error:.3f} m = {drift:.2f} % of the distance',
            f'yaw error:         final {math.degrees(abs(last[3])):.2f} deg, max {math.degrees(max_yaw):.2f} deg',
            f'final sigma:       x {last[4]:.3f} m, y {last[5]:.3f} m, yaw {math.degrees(last[6]):.2f} deg',
            f'within 3 sigma:    {100.0 * inside / len(self.samples):.2f} %',
        ]
        if latencies:
            lines.append(f'standstill:        {len(latencies)} stops, latency max {max(latencies):.2f} s, '
                         f'mean {sum(latencies) / len(latencies):.2f} s')
        else:
            lines.append('standstill:        no stops seen')
        return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--duration', type=float, default=120.0, help='s of wall time to record')
    parser.add_argument('--standstill', type=float, default=0.02, help='m/s, standstill threshold')
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=[sys.argv[0], *ros_args])
    node = OdomEval(args.standstill)
    clock = rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME)
    end = clock.now().nanoseconds + int(args.duration * 1e9)
    try:
        while rclpy.ok() and clock.now().nanoseconds < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    print(node.report())
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
