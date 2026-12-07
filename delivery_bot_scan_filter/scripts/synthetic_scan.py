#!/usr/bin/env python3
"""Publishes synthetic noisy LaserScans on /scan and checks /scan/filtered and /perception/points against the card.

Run it while the scan_filter node runs, with the Unity simulation stopped (it would publish /scan as well):

    ros2 run delivery_bot_scan_filter synthetic_scan.py --scans 300

Exit code 0 when every check passes.
"""

import argparse
import math
import random
import struct
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2

BEAMS = 360
RANGE_MIN, RANGE_MAX = 0.05, 12.0
LIDAR = (0.455, 0.0)  # base_link x, y of lidar_link (URDF); yaw 0
FOOTPRINT = (-0.085, 0.575, -0.27, 0.27)  # x_min, x_max, y_min, y_max of the chassis box
VALID, SPURIOUS, INVALID = 0, 1, 2


def room_ranges():
    """A 10 x 10 m room around the lidar (x -4 ... 6, y -5 ... 5 in the lidar frame)."""
    ranges = []
    for i in range(BEAMS):
        angle = -math.pi + i * 2.0 * math.pi / BEAMS
        c, s = math.cos(angle), math.sin(angle)
        tx = 1e9 if abs(c) < 1e-9 else (6.0 / c if c > 0.0 else -4.0 / c)
        ty = 1e9 if abs(s) < 1e-9 else (5.0 / s if s > 0.0 else -5.0 / s)
        ranges.append(min(tx, ty))
    return ranges


def noisy_scan(truth, rng):
    ranges, kinds = [], []
    for true_range in truth:
        u = rng.random()
        if u < 0.05:  # spurious return at least 1 m off the wall
            spike = rng.uniform(0.5, 11.5)
            while abs(spike - true_range) < 1.0:
                spike = rng.uniform(0.5, 11.5)
            ranges.append(spike)
            kinds.append(SPURIOUS)
        elif u < 0.07:
            ranges.append(float('nan'))
            kinds.append(INVALID)
        elif u < 0.09:
            ranges.append(float('inf'))
            kinds.append(INVALID)
        elif u < 0.11:
            ranges.append(rng.choice([0.01, 60.0]))
            kinds.append(INVALID)
        else:
            ranges.append(true_range + rng.gauss(0.0, 0.01))
            kinds.append(VALID)
    return ranges, kinds


class Checker(Node):
    def __init__(self, scans):
        super().__init__('scan_filter_check')
        self.total = scans
        self.rng = random.Random(42)
        self.truth = room_ranges()
        self.kinds = {}
        self.stats = dict(spurious=0, spurious_kept=0, valid=0, valid_lost=0, invalid=0, invalid_kept=0,
                          scans=0, bad_points=0, body_points=0, point_mismatch=0, bad_frame=0)
        self.scan_counts = {}
        self.cloud_counts = {}
        self.sent = 0
        self.publisher = self.create_publisher(LaserScan, '/scan', 10)
        self.filtered_sub = self.create_subscription(LaserScan, '/scan/filtered', self.on_filtered, 10)
        self.points_sub = self.create_subscription(PointCloud2, '/perception/points', self.on_points, 10)
        self.timer = self.create_timer(0.02, self.publish)

    def publish(self):
        if (self.sent >= self.total or self.publisher.get_subscription_count() == 0
                or self.filtered_sub.get_publisher_count() == 0 or self.points_sub.get_publisher_count() == 0):
            return
        ranges, kinds = noisy_scan(self.truth, self.rng)
        message = LaserScan()
        message.header.frame_id = 'lidar_link'
        message.header.stamp.sec = self.sent
        message.angle_min = -math.pi
        message.angle_max = math.pi - 2.0 * math.pi / BEAMS
        message.angle_increment = 2.0 * math.pi / BEAMS
        message.range_min, message.range_max = RANGE_MIN, RANGE_MAX
        message.ranges = ranges
        message.intensities = [100.0] * BEAMS
        self.kinds[self.sent] = kinds
        self.sent += 1
        self.publisher.publish(message)

    def on_filtered(self, message):
        s = self.stats
        kinds = self.kinds.get(message.header.stamp.sec)
        if kinds is None or message.header.frame_id != 'lidar_link':
            s['bad_frame'] += 1
            return
        if message.header.stamp.sec in self.scan_counts or len(message.ranges) != BEAMS:
            s['point_mismatch'] += 1
            return
        s['scans'] += 1
        finite = 0
        for value, kind in zip(message.ranges, kinds, strict=True):
            kept = math.isfinite(value)
            if kept and not RANGE_MIN <= value <= RANGE_MAX:
                s['bad_points'] += 1
            finite += kept
            if kind == SPURIOUS:
                s['spurious'] += 1
                s['spurious_kept'] += kept
            elif kind == INVALID:
                s['invalid'] += 1
                s['invalid_kept'] += kept
            else:
                s['valid'] += 1
                s['valid_lost'] += not kept
        self.scan_counts[message.header.stamp.sec] = finite

    def on_points(self, message):
        s = self.stats
        if message.header.frame_id != 'base_link':
            s['bad_frame'] += 1
        names = [f.name for f in message.fields]
        if names != ['x', 'y', 'z', 'intensity']:
            s['bad_points'] += 1
            return
        count = message.width * message.height
        if message.header.stamp.sec not in self.kinds or message.header.stamp.sec in self.cloud_counts:
            s['point_mismatch'] += 1
            return
        for i in range(count):
            x, y, z, _ = struct.unpack_from('<4f', message.data, i * message.point_step)
            if not all(math.isfinite(v) for v in (x, y, z)):
                s['bad_points'] += 1
            if FOOTPRINT[0] <= x <= FOOTPRINT[1] and FOOTPRINT[2] <= y <= FOOTPRINT[3]:
                s['body_points'] += 1
        self.cloud_counts[message.header.stamp.sec] = count

    def done(self):
        return (self.sent >= self.total and len(self.scan_counts) >= self.total
                and len(self.cloud_counts) >= self.total)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scans', type=int, default=300)
    parser.add_argument('--timeout', type=float, default=60.0)
    args = parser.parse_args()

    rclpy.init()
    node = Checker(args.scans)
    deadline = time.monotonic() + args.timeout
    while rclpy.ok() and not node.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    time.sleep(0.2)
    rclpy.spin_once(node, timeout_sec=0.05)
    s = node.stats
    node.destroy_node()
    rclpy.shutdown()

    if s['scans'] == 0:
        print('FAIL: no /scan/filtered received (is scan_filter running, and is the simulation stopped?)')
        return 1
    removed = 1.0 - s['spurious_kept'] / max(s['spurious'], 1)
    lost = s['valid_lost'] / max(s['valid'], 1)
    matching_clouds = (node.scan_counts == node.cloud_counts and len(node.cloud_counts) == args.scans)
    checks = [
        ('invalid readings in the outputs == 0', s['invalid_kept'] == 0 and s['bad_points'] == 0),
        (f'spurious removed {removed:.2%} >= 99%', removed >= 0.99),
        (f'valid lost {lost:.2%} < 1%', lost < 0.01),
        ('no point inside the robot footprint', s['body_points'] == 0),
        ('cloud matches the filtered scan, frames correct',
         matching_clouds and s['point_mismatch'] == 0 and s['bad_frame'] == 0),
        (f'all {args.scans} scans answered ({s["scans"]})', s['scans'] >= args.scans),
    ]
    for text, ok in checks:
        print(('PASS  ' if ok else 'FAIL  ') + text)
    return 0 if all(ok for _, ok in checks) else 1


if __name__ == '__main__':
    sys.exit(main())
