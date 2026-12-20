"""Mission manager (delivery_bot_core#22): runs multi-stop missions through the executive's NavigateToGoal action.

The node only translates: /mission/start and /mission/cancel, action results and timer ticks become MissionRunner
inputs, and its effects become action goals, cancels and /mission/state documents. Every callback runs in the node's
default (mutually exclusive) callback group, so events reach the runner one at a time.
"""

import json
import math
import os

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from delivery_bot_bringup.heartbeat import HeartbeatPublisher
from delivery_bot_interfaces.action import NavigateToGoal
from delivery_bot_interfaces.msg import Heartbeat
from delivery_bot_interfaces.srv import StartMission
from delivery_bot_planner.steps import Pose2

from . import loop as gs
from . import mission as ms
from .executive import _ActionRequest, _status_name, to_pose_stamped
from .planar_tf import PlanarTf, yaw_from_quaternion

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
TF_STATIC = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
ERROR_NAMES = {getattr(NavigateToGoal.Result, n): n for n in dir(NavigateToGoal.Result) if n.startswith('ERROR_')}


def default_missions_dir() -> str:
    try:
        return os.path.join(get_package_share_directory('delivery_bot_executive'), 'missions')
    except PackageNotFoundError:
        return ''


def goal_result(accepted: bool, status, result) -> ms.GoalResult:
    """A NavigateToGoal outcome as a GoalResult. Only a succeeded goal with success counts as reached. A goal that
    ended with ERROR_CANCELLED was pre-empted by another goal (a /goal_pose): our own cancels end the mission before
    their result arrives, so the runner ignores those results."""
    if not accepted:
        return ms.GoalResult(False, 'NavigateToGoal rejected')
    if result is None:
        return ms.GoalResult(False, f'NavigateToGoal {_status_name(status)} without a result')
    ok = status == GoalStatus.STATUS_SUCCEEDED and result.success
    error = ERROR_NAMES.get(result.error_code, f'error {result.error_code}')
    message = result.message if ok or not result.message else f'{error}: {result.message}'
    if not ok and not result.message:
        message = error
    preempted = not ok and result.error_code == NavigateToGoal.Result.ERROR_CANCELLED
    return ms.GoalResult(ok, message, int(result.steps), int(result.replans), int(result.yields), preempted)


class MissionManager(Node):
    def __init__(self, **kwargs):
        super().__init__('mission_manager', **kwargs)
        self.missions_dir = self.declare_parameter('missions_dir', default_missions_dir()).value
        self.goal_tolerance = self.declare_parameter('goal_tolerance', gs.Config().goal_tolerance).value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        tick_rate = self.declare_parameter('tick_rate', 10.0).value

        self.runner = ms.MissionRunner()
        self.tf = PlanarTf()
        self._counter = 0
        self._last_now = None
        self._request: _ActionRequest | None = None
        self._request_token = 0

        self.state_pub = self.create_publisher(String, '/mission/state', LATCHED)
        self.nav_client = ActionClient(self, NavigateToGoal, '/navigate_to_goal')
        self.create_service(StartMission, '/mission/start', self._on_start)
        self.create_service(Trigger, '/mission/cancel', self._on_cancel)
        self.create_subscription(TFMessage, '/tf', self._on_tf, 100)
        self.create_subscription(TFMessage, '/tf_static', self._on_tf, TF_STATIC)

        self.heartbeat = HeartbeatPublisher(self)
        self.create_timer(1.0 / tick_rate, self._on_tick)
        # Steady clock: the heartbeat status must stay current while sim time stands still.
        self.create_timer(0.25, self._update_heartbeat, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._publish(self.runner.state_dict())
        self.get_logger().info(f'ready: missions from {self.missions_dir or "(no missions_dir)"}')

    # ---- time and TF -------------------------------------------------------------------------------------------

    def _now(self) -> float:
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._last_now is not None and now < self._last_now - 1e-3:
            self.get_logger().warn(f'clock jumped back {self._last_now - now:.2f} s, clearing transforms')
            self.tf.clear()
        self._last_now = now
        return now

    def _on_tf(self, msg: TFMessage):
        for t in msg.transforms:
            r, p = t.transform.rotation, t.transform.translation
            self.tf.set(t.header.frame_id, t.child_frame_id, Pose2(p.x, p.y, yaw_from_quaternion(r.x, r.y, r.z, r.w)))

    # ---- services ----------------------------------------------------------------------------------------------

    def _load(self, request) -> ms.Mission:
        if request.mission_json.strip():
            return ms.parse_mission_json(request.mission_json, self.goal_tolerance)
        name = request.name.strip()
        if not name:
            raise ms.MissionError('give a mission name or mission_json')
        ms.check_mission_name(name)
        path = os.path.join(self.missions_dir, f'{name}.yaml')
        try:
            with open(path, encoding='utf-8') as f:
                text = f.read()
        except OSError as e:
            raise ms.MissionError(f'no mission {name!r} in {self.missions_dir or "(no missions_dir)"}: '
                                  f'{e.strerror}') from e
        except UnicodeDecodeError as e:
            raise ms.MissionError(f'mission {name!r}: {path} is not UTF-8 ({e.reason} at byte {e.start})') from e
        return ms.parse_mission_yaml(text, self.goal_tolerance, name)

    def _on_start(self, request, response):
        try:
            return self._start(request, response)
        except Exception as e:  # noqa: BLE001  a bad request must not take the node down (it isn't respawned)
            self.get_logger().error(f'/mission/start failed (name {request.name!r}, '
                                    f'{len(request.mission_json)} chars of mission_json): {type(e).__name__}: {e}')
            response.accepted = False
            response.message = f'internal error: {type(e).__name__}: {e}'
            response.mission_id = ''
            return response

    def _start(self, request, response):
        if self.runner.running():
            response.accepted = False
            response.message = f'mission {self.runner.mission_id} running, cancel first'
            return response
        try:
            mission = self._load(request)
            start = self.tf.lookup(self.map_frame, self.base_frame)
            if start is not None and not all(map(math.isfinite, (start.x, start.y, start.yaw))):
                start = None
            if mission.needs_start_pose() and start is None:
                raise ms.MissionError(f'return_to_start needs the start pose, but {self.map_frame} → '
                                      f'{self.base_frame} is unknown')
        except ms.MissionError as e:
            self.get_logger().warn(f'mission rejected: {e}')
            response.accepted = False
            response.message = str(e)
            return response
        self._counter += 1
        mission_id = f'{mission.name}-{self._counter}'
        self.get_logger().info(f'mission {mission_id}: {len(mission.steps)} steps, on failure {mission.policy}')
        self._run(self.runner.start(mission, mission_id, start, self._now()))
        response.accepted = True
        response.message = f'started {len(mission.steps)} steps'
        response.mission_id = mission_id
        return response

    def _on_cancel(self, request, response):
        try:
            return self._cancel(response)
        except Exception as e:  # noqa: BLE001  see _on_start
            self.get_logger().error(f'/mission/cancel failed: {type(e).__name__}: {e}')
            response.success = False
            response.message = f'internal error: {type(e).__name__}: {e}'
            return response

    def _cancel(self, response):
        if not self.runner.running():
            response.success = False
            response.message = 'no mission running'
            return response
        mission_id = self.runner.mission_id
        self._run(self.runner.cancel(self._now()))
        response.success = True
        response.message = f'mission {mission_id} cancelled'
        return response

    # ---- loop --------------------------------------------------------------------------------------------------

    def _on_tick(self):
        self._run(self.runner.tick(self._now()))
        if self._request is not None:
            self._request.try_send()

    def _update_heartbeat(self):
        state = self.runner.state
        if self._request is not None and not self._request.sent:
            self.heartbeat.set_status(Heartbeat.WARN, f'{state}: no /navigate_to_goal server')
        elif self.runner.running():
            self.heartbeat.set_status(Heartbeat.OK, f'{self.runner.mission_id} step {self.runner.current}')
        else:
            self.heartbeat.set_status(Heartbeat.OK, f'{state} (no mission)')

    def _run(self, effects):
        for effect in effects:
            match effect:
                case ms.SendGoal():
                    self._send(effect)
                case ms.CancelGoal():
                    if self._request is not None and self._request_token == effect.token:
                        self._request.cancel()
                case ms.PublishState():
                    self._publish(effect.state)

    def _send(self, effect: ms.SendGoal):
        goal = NavigateToGoal.Goal()
        goal.goal = to_pose_stamped(effect.pose, self.map_frame, self.get_clock().now().to_msg())
        goal.goal_tolerance = float(effect.tolerance)
        self.get_logger().info(f'goal {effect.token}: ({effect.pose.x:.2f}, {effect.pose.y:.2f}, '
                               f'{effect.pose.yaw:.2f})')
        request = _ActionRequest(self.nav_client, goal, None)
        request.on_result = lambda *args, t=effect.token: self._on_result(t, *args)
        self._request, self._request_token = request, effect.token
        request.try_send()

    def _on_result(self, token, accepted, status, result):
        if token == self._request_token:
            self._request, self._request_token = None, 0
        outcome = goal_result(accepted, status, result)
        if not outcome.success:
            self.get_logger().warn(f'goal {token} failed: {outcome.message}')
        self._run(self.runner.goal_result(token, outcome, self._now()))

    def _publish(self, state: dict):
        self.state_pub.publish(String(data=json.dumps(state)))
        current = state['current']
        self.get_logger().info(f'mission {state["mission_id"] or "-"}: {state["state"]}'
                               f'{f" step {current}" if current >= 0 else ""} ({state["message"]})')


def main():
    rclpy.init()
    node = MissionManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
