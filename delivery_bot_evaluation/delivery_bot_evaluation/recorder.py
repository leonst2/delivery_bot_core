"""metrics_recorder: per-run metrics against the simulation's ground truth (delivery_bot_core#23).

Live (needs the simulation's /clock):
  ros2 run delivery_bot_evaluation metrics_recorder --ros-args -p use_sim_time:=true -p output_dir:=/tmp/eval
From a recording (no ROS graph needed; same reports, without CPU time):
  ros2 run delivery_bot_evaluation metrics_recorder --bag <bag dir> [--output-dir DIR] [-p name=value ...]

Uses ground truth, so it is evaluation only: the stack never reads these topics. Formulas: README.md.
"""

import argparse
from dataclasses import fields, replace
import json
import os
import sys

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

from delivery_bot_evaluation import events as ev
from delivery_bot_evaluation import report
from delivery_bot_evaluation.cpu import cpu_seconds
from delivery_bot_evaluation.evaluator import Evaluator
from delivery_bot_evaluation.metrics import Params
from delivery_bot_interfaces.msg import AckermannCommand, CollisionEvent, GridStepState, TrackedObstacleArray

DEFAULT_OUTPUT = os.path.join(os.path.expanduser('~'), '.ros', 'evaluation')
LIVE_TOPIC = '/evaluation/live'
DEFAULT_TIMEOUT = 900.0  # s, a run without DONE/FAILED is closed as timeout after this; 0 = never
DEFAULT_OCCUPIED = 65  # /map cells at or above this are obstacles


def message_types() -> dict:
    return {ev.TRUTH: Odometry, ev.OBJECTS: TrackedObstacleArray, ev.COLLISIONS: CollisionEvent,
            ev.POSE: PoseWithCovarianceStamped, ev.ODOM: Odometry, ev.PLAN: Path, ev.STATE: GridStepState,
            ev.TRACKS: TrackedObstacleArray, ev.DRIVE_CMD: AckermannCommand, ev.MAP: OccupancyGrid,
            ev.ZONES: OccupancyGrid}


def headline(result: dict) -> str:
    m = result['metrics']
    return (f'{result["run_id"]}: {result["outcome"]}, success {m["success"]}, {m["time_to_goal_s"]:.1f} s, '
            f'{m["steps"]} steps, {m["replans"]} replans, {m["yields"]} yields, '
            f'{m["collisions"]["count"]} collisions')


def _write(result: dict, output_dir: str, log) -> str:
    report.validate(result)
    path = report.write(result, output_dir)
    log(f'{headline(result)} -> {path}')
    return path


# ---- live ------------------------------------------------------------------------------------------------------


class Recorder(Node):
    """The live recorder node. Timers run on the steady clock; stream time is the node clock (/clock in sim)."""

    def __init__(self, **kwargs):
        super().__init__('metrics_recorder', **kwargs)
        defaults = Params()
        values = {f.name: self.declare_parameter(f.name, _ros_value(getattr(defaults, f.name))).value
                  for f in fields(Params)}
        self.params = Params(**values)
        self.output_dir = self.declare_parameter('output_dir', DEFAULT_OUTPUT).value
        timeout = self.declare_parameter('run_timeout_s', DEFAULT_TIMEOUT).value
        self.occupied_threshold = self.declare_parameter('occupied_threshold', DEFAULT_OCCUPIED).value
        self.written: list[str] = []
        self.evaluator = Evaluator(self.params, 'live', timeout, cpu_seconds)
        latched = QoSProfile(depth=100, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        stream = QoSProfile(depth=500, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
        for topic, msg_type in message_types().items():
            qos = latched if topic in (ev.STATE, ev.MAP, ev.ZONES) else stream
            self.create_subscription(msg_type, topic, lambda m, t=topic: self._on_message(t, m), qos)
        self.live_pub = self.create_publisher(String, LIVE_TOPIC, 10)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self._tick, clock=steady)
        self.create_timer(1.0, self._publish_live, clock=steady)
        self.get_logger().info(f'recording runs to {self.output_dir}')

    def _on_message(self, topic, msg):
        event = ev.convert(topic, msg, self.occupied_threshold)
        if event is not None:
            self.evaluator.add(event)

    def _now(self) -> int:
        return self.get_clock().now().nanoseconds

    def _tick(self):
        for result in self.evaluator.ready(self._now()):
            self.written.append(_write(result, self.output_dir, self.get_logger().info))

    def _publish_live(self):
        self.live_pub.publish(String(data=json.dumps(self.evaluator.summary(self._now()), sort_keys=True)))

    def finish(self):
        for result in self.evaluator.finish():
            self.written.append(_write(result, self.output_dir, self.get_logger().info))


def run_live(args: list[str]):
    rclpy.init(args=args)
    node = Recorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.finish()
        node.destroy_node()
        rclpy.try_shutdown()


# ---- bag -------------------------------------------------------------------------------------------------------


def _ros_value(value):
    """A Params default as a ROS parameter value (a tuple becomes an integer array)."""
    return list(value) if isinstance(value, tuple) else value


def parse_overrides(pairs: list[str]) -> dict:
    """name=value pairs for Params fields, converted to the field's type (a tuple from comma-separated integers,
    e.g. zones_allowed=3,4,6,10)."""
    types = {f.name: type(getattr(Params(), f.name)) for f in fields(Params)}
    out = {}
    for pair in pairs:
        name, _, value = pair.partition('=')
        if name not in types:
            raise SystemExit(f'unknown parameter {name}; known: {", ".join(sorted(types))}')
        if types[name] is tuple:
            out[name] = tuple(int(v) for v in value.split(',') if v.strip())
        else:
            out[name] = types[name](value)
    return out


def read_bag(uri: str):
    """(topic, message) of the recorder's topics in recording order."""
    import rosbag2_py

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=uri, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    types = message_types()
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in types]))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic in types:
            yield topic, deserialize_message(data, types[topic])


def evaluate_bag(uri: str, params: Params, timeout_s: float = DEFAULT_TIMEOUT,
                 occupied_threshold: int = DEFAULT_OCCUPIED) -> list[dict]:
    evaluator = Evaluator(params, 'bag', timeout_s)
    results = []
    for topic, msg in read_bag(uri):
        event = ev.convert(topic, msg, occupied_threshold)
        if event is None:
            continue
        evaluator.add(event)
        if evaluator.clock is not None:  # the truth follows the simulation clock, like /clock in the live node
            results += evaluator.ready(evaluator.clock)
    return results + evaluator.finish()


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if '--bag' not in argv:
        run_live(['metrics_recorder', *argv])
        return
    parser = argparse.ArgumentParser(prog='metrics_recorder', description='Run metrics from a rosbag2 recording.')
    parser.add_argument('--bag', required=True, help='rosbag2 directory')
    parser.add_argument('--output-dir', default=DEFAULT_OUTPUT)
    parser.add_argument('--run-timeout', type=float, default=DEFAULT_TIMEOUT, help='s, 0 = none')
    parser.add_argument('-p', '--param', action='append', default=[], metavar='NAME=VALUE')
    opts = parser.parse_args(argv)
    params = replace(Params(), **parse_overrides(opts.param))
    for result in evaluate_bag(opts.bag, params, opts.run_timeout):
        _write(result, opts.output_dir, print)


if __name__ == '__main__':
    main()
