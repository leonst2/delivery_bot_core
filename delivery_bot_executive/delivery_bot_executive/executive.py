"""Grid-step executive (delivery_bot_core#21): the NavigateToGoal action around the GridStepLoop.

The node only translates: messages and results become loop events, loop effects become publications, service calls
and action goals. Every callback runs in the node's default (mutually exclusive) callback group, so events reach the
loop one at a time.
"""

import array
import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from delivery_bot_bringup.heartbeat import HeartbeatPublisher
from delivery_bot_interfaces.action import ExecuteStep, NavigateToGoal, PlanPath
from delivery_bot_interfaces.msg import GridStepState, Heartbeat, TrackedObstacleArray
from delivery_bot_planner.steps import Pose2

from . import loop as gs
from .planar_tf import PlanarTf, yaw_from_quaternion
from .yield_check import Footprint, Track
from .zones import ZoneGrid, ZoneLayer

SENSOR_TYPES = {'/scan/filtered': LaserScan, '/stereo/points': PointCloud2, '/perception/side_points': PointCloud2}
DEFAULT_PERCEIVE_TOPICS = ['/scan/filtered', '/stereo/points', gs.TRACKS_TOPIC]
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
TF_STATIC = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def to_pose2(pose) -> Pose2:
    q = pose.orientation
    return Pose2(pose.position.x, pose.position.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))


def to_zone_grid(msg: OccupancyGrid) -> ZoneGrid | None:
    """A zone layer message as a ZoneGrid; None for an empty one (width 0: the map has no zone layer)."""
    info = msg.info
    if info.width == 0 or info.height == 0:
        return None
    q = info.origin.orientation
    if abs(yaw_from_quaternion(q.x, q.y, q.z, q.w)) > 1e-6:
        raise ValueError('origin yaw must be 0')
    return ZoneGrid(info.origin.position.x, info.origin.position.y, info.resolution, info.width, info.height,
                    array.array('b', msg.data).tobytes())


def to_pose_stamped(pose: Pose2, frame: str, stamp) -> PoseStamped:
    msg = PoseStamped()
    msg.header.frame_id = frame
    msg.header.stamp = stamp
    msg.pose.position.x = pose.x
    msg.pose.position.y = pose.y
    msg.pose.orientation.z = math.sin(pose.yaw / 2.0)
    msg.pose.orientation.w = math.cos(pose.yaw / 2.0)
    return msg


class _ActionRequest:
    """One goal to an action server: sent once the server is ready, cancelled on request, one result callback."""

    def __init__(self, client: ActionClient, goal, on_result):
        self.client = client
        self.goal = goal
        self.on_result = on_result  # (accepted: bool, status, result or None)
        self.sent = False
        self.cancel_requested = False
        self.handle = None
        self.done = False

    def try_send(self) -> bool:
        if self.sent or self.done:
            return True
        if self.cancel_requested:  # cancelled before it was sent
            self._finish(False, GoalStatus.STATUS_CANCELED, None)
            return True
        if not self.client.server_is_ready():
            return False
        self.sent = True
        self.client.send_goal_async(self.goal).add_done_callback(self._accepted)
        return True

    def cancel(self):
        self.cancel_requested = True
        if self.handle is not None:
            self.handle.cancel_goal_async()
        elif not self.sent:
            self.try_send()

    def _accepted(self, future):
        handle = future.result()
        if handle is None or not handle.accepted:
            self._finish(False, GoalStatus.STATUS_ABORTED, None)
            return
        self.handle = handle
        if self.cancel_requested:
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(self._result)

    def _result(self, future):
        response = future.result()
        self._finish(True, response.status, response.result)

    def _finish(self, accepted, status, result):
        if not self.done:
            self.done = True
            self.on_result(accepted, status, result)


class Executive(Node):
    def __init__(self, **kwargs):
        super().__init__('executive', **kwargs)
        self.loop = gs.GridStepLoop(self._read_config())
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.plan_time_limit = self.declare_parameter('plan_time_limit', 1.0).value
        self.input_warn_after = self.declare_parameter('input_warn_after', 2.0).value
        tick_rate = self.declare_parameter('tick_rate', 20.0).value

        self.tf = PlanarTf()
        self._last_now = None
        self._goal_futures: dict[int, Future] = {}  # id(action goal handle) -> future of its Finish
        self._action_goal = None  # the action goal handle the loop runs, for feedback
        self._plan_request: _ActionRequest | None = None
        self._step_request: _ActionRequest | None = None
        self._costmap_pending = False  # UpdateCostmap waits for the service
        self._costmap_future = None

        self.state_pub = self.create_publisher(GridStepState, '/grid_step/state', LATCHED)
        self.plan_client = ActionClient(self, PlanPath, '/plan_path')
        self.step_client = ActionClient(self, ExecuteStep, '/execute_step')
        self.costmap_client = self.create_client(Trigger, '/costmap/update')
        self.safety_release_client = self.create_client(Trigger, '/safety/release')
        self._safety_latched = False
        self.server = ActionServer(self, NavigateToGoal, '/navigate_to_goal', self._execute,
                                   goal_callback=self._on_goal_request, cancel_callback=self._on_cancel_request)

        self.create_subscription(Odometry, '/odom', self._on_odom, 50)
        self.create_subscription(TFMessage, '/tf', lambda m: self._on_tf(m, False), 100)
        self.create_subscription(TFMessage, '/tf_static', lambda m: self._on_tf(m, True), TF_STATIC)
        self.create_subscription(TrackedObstacleArray, gs.TRACKS_TOPIC, self._on_tracks, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self._on_goal_pose, 10)
        self.create_subscription(String, '/safety/state', self._on_safety_state, LATCHED)
        self._zone_grids = {'fine': None, 'coarse': None}
        if self.loop.config.zones_enabled:
            for which, name, default in (('fine', 'zones_topic', '/map/zones'),
                                         ('coarse', 'coarse_zones_topic', '/map/zones/coarse')):
                topic = self.declare_parameter(name, default).value
                if topic:
                    self.create_subscription(OccupancyGrid, topic, lambda m, w=which, t=topic: self._on_zones(w, t, m),
                                             LATCHED)
        for topic in self.loop.config.perceive_topics:
            if topic == gs.TRACKS_TOPIC:
                continue
            msg_type = SENSOR_TYPES.get(topic)
            if msg_type is None:
                raise ValueError(f'perceive_topics: unknown topic {topic} (known: {sorted(SENSOR_TYPES)})')
            self.create_subscription(msg_type, topic, lambda m, t=topic: self._on_input(t, m), qos_profile_sensor_data)

        self.heartbeat = HeartbeatPublisher(self)
        self.create_timer(1.0 / tick_rate, self._on_tick)
        # Steady clock: the heartbeat status must stay current while sim time stands still.
        self.create_timer(0.25, self._update_heartbeat, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._publish_state(gs.PublishState(gs.State.IDLE, 'waiting for a goal', 0, 0, 0, None))
        topics = ', '.join(self.loop.config.perceive_topics) or 'nothing'
        costmap = 'on' if self.loop.config.update_costmap else 'off'
        self.get_logger().info(f'ready: perceives {topics}, costmap update {costmap}')

    # ---- parameters --------------------------------------------------------------------------------------------

    def _read_config(self) -> gs.Config:
        d = gs.Config()
        f = Footprint()

        def p(name, default):
            return self.declare_parameter(name, default).value

        self.declare_parameter('perceive_topics', DEFAULT_PERCEIVE_TOPICS)
        try:
            topics = self.get_parameter('perceive_topics').value
        except ParameterUninitializedException:  # `perceive_topics:=[]` arrives without a type
            topics = []
        return gs.Config(
            step_size=p('step_size', d.step_size),
            goal_tolerance=p('goal_tolerance', d.goal_tolerance),
            max_replan_failures=p('max_replan_failures', d.max_replan_failures),
            max_step_failures=p('max_step_failures', d.max_step_failures),
            min_step_progress=p('min_step_progress', d.min_step_progress),
            halt_speed=p('halt_speed', d.halt_speed),
            halt_duration=p('halt_duration', d.halt_duration),
            perceive_topics=tuple(t for t in topics if t),
            update_costmap=p('update_costmap', d.update_costmap),
            stationary_speed=p('stationary_speed', d.stationary_speed),
            stationary_timeout=p('stationary_timeout', d.stationary_timeout),
            yield_timeout=p('yield_timeout', d.yield_timeout),
            yield_padding=p('yield_padding', d.yield_padding),
            yield_time_margin=p('yield_time_margin', d.yield_time_margin),
            max_speed=p('max_speed', d.max_speed),
            accel=p('accel', d.accel),
            decel=p('decel', d.decel),
            footprint=Footprint(p('footprint.x_min', f.x_min), p('footprint.x_max', f.x_max),
                                p('footprint.y_min', f.y_min), p('footprint.y_max', f.y_max),
                                p('footprint.padding', f.padding)),
            continuous=p('continuous', d.continuous),
            continuation_offset=p('continuation_offset', d.continuation_offset),
            zones_enabled=p('zones.enabled', d.zones_enabled),
            zones_allowed=tuple(p('zones.allowed', list(d.zones_allowed))),
            goal_snap_radius=p('zones.goal_snap_radius', d.goal_snap_radius),
            zone_step_margin=p('zones.step_margin', d.zone_step_margin),
            zone_escape_band=p('zones.escape_band', d.zone_escape_band),
        )

    # ---- time --------------------------------------------------------------------------------------------------

    def _now(self) -> float:
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._last_now is not None and now < self._last_now - 1e-3:
            # Clock reset (simulation reset): old stamps and transforms are from another timeline.
            self.get_logger().warn(f'clock jumped back {self._last_now - now:.2f} s, clearing stamps and transforms')
            self.tf.clear()
            self._run(self.loop.clock_reset())
        self._last_now = now
        return now

    # ---- subscriptions -----------------------------------------------------------------------------------------

    def _on_odom(self, msg: Odometry):
        self._now()
        self._run(self.loop.odom(seconds(msg.header.stamp), msg.twist.twist.linear.x))

    def _on_tf(self, msg: TFMessage, is_static: bool):
        for t in msg.transforms:
            r, p = t.transform.rotation, t.transform.translation
            self.tf.set(t.header.frame_id, t.child_frame_id, Pose2(p.x, p.y, yaw_from_quaternion(r.x, r.y, r.z, r.w)))
        self._run(self.loop.pose(self.tf.lookup(self.map_frame, self.base_frame)))

    def _on_input(self, topic: str, msg):
        self._run(self.loop.input(topic, seconds(msg.header.stamp)))

    def _on_tracks(self, msg: TrackedObstacleArray):
        tracks = [Track(o.id, o.position.x, o.position.y, o.velocity.x, o.velocity.y, o.radius)
                  for o in msg.obstacles]
        self._run(self.loop.obstacles(seconds(msg.header.stamp), tracks))

    def _on_zones(self, which: str, topic: str, msg: OccupancyGrid):
        try:
            grid = to_zone_grid(msg)
        except ValueError as e:
            self.get_logger().warn(f'{topic} ignored: {e}')
            grid = None
        self._zone_grids[which] = grid
        size = 'empty' if grid is None else f'{grid.width} x {grid.height} at {grid.resolution:.2f} m'
        self.get_logger().info(f'zones from {topic}: {size}')
        self._run(self.loop.zones(ZoneLayer(self._zone_grids['fine'], self._zone_grids['coarse'])))

    def _on_goal_pose(self, msg: PoseStamped):
        if not self._goal_frame_ok(msg):
            self.get_logger().warn(f'/goal_pose ignored: frame "{msg.header.frame_id}", expected {self.map_frame}')
            return
        self.get_logger().info(f'goal from /goal_pose: ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f})')
        self._release_safety()
        self._run(self.loop.start(gs.Goal(to_pose2(msg.pose), 0.0), self._now()))

    def _release_safety(self):
        """A new goal starts over after a safety stop: release the latch (#20). Refused while an obstacle is still in
        front of the robot; then the goal's steps fail as BLOCKED like any blocked step."""
        if not self.safety_release_client.service_is_ready():
            self.get_logger().debug('no /safety/release service: nothing to release')
            return

        def done(future):
            response = future.result()
            if response is not None and not response.success:
                self.get_logger().warn(f'/safety/release refused: {response.message}')

        self.safety_release_client.call_async(Trigger.Request()).add_done_callback(done)

    def _on_safety_state(self, msg: String):
        latched = msg.data.startswith('STOPPED_LATCHED')
        if latched and not self._safety_latched:
            reason = msg.data.partition(':')[2].strip() or msg.data
            self.get_logger().warn(f'safety stop: {reason}')
            self._run(self.loop.safety_stop(reason, self._now()))
        self._safety_latched = latched

    def _goal_frame_ok(self, msg: PoseStamped) -> bool:
        p = msg.pose.position
        return msg.header.frame_id.lstrip('/') in ('', self.map_frame) and all(map(math.isfinite, (p.x, p.y)))

    def _on_tick(self):
        self._run(self.loop.tick(self._now()))
        for request in (self._plan_request, self._step_request):
            if request is not None:
                request.try_send()
        if self._costmap_pending:
            self._send_costmap_update()
        if self._action_goal is not None and self.loop.busy():
            feedback = NavigateToGoal.Feedback()
            feedback.state = self._state_msg(self._last_state)
            feedback.distance_remaining = float(self.loop.distance_remaining())
            self._action_goal.publish_feedback(feedback)

    def _update_heartbeat(self):
        problems = []
        waiting = self.loop.waiting_for()
        if waiting is not None and self._last_now is not None and self._last_now - waiting[0] > self.input_warn_after:
            problems.append(f'waiting for {waiting[1]}')
        if self._plan_request is not None and not self._plan_request.sent:
            problems.append('no /plan_path server')
        if self._step_request is not None and not self._step_request.sent:
            problems.append('no /execute_step server')
        if self._costmap_pending:
            problems.append('no /costmap/update service')
        state = self.loop.state.name
        if problems:
            self.heartbeat.set_status(Heartbeat.WARN, f'{state}: {"; ".join(problems)}')
        else:
            self.heartbeat.set_status(Heartbeat.OK, state if self.loop.busy() else f'{state} (no goal)')

    # ---- NavigateToGoal ----------------------------------------------------------------------------------------

    def _on_goal_request(self, request):
        if not self._goal_frame_ok(request.goal):
            self.get_logger().warn(f'goal rejected: frame "{request.goal.header.frame_id}", expected {self.map_frame}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel_request(self, goal_handle):
        if self.loop.goal is not None and self.loop.goal.handle is goal_handle:
            self._run(self.loop.cancel(self._now()))
        return CancelResponse.ACCEPT

    async def _execute(self, goal_handle):
        request = goal_handle.request
        future = Future()
        self._goal_futures[id(goal_handle)] = future
        goal = gs.Goal(to_pose2(request.goal.pose), max(float(request.goal_tolerance), 0.0), goal_handle)
        self.get_logger().info(f'goal: ({goal.pose.x:.2f}, {goal.pose.y:.2f})')
        self._release_safety()
        self._run(self.loop.start(goal, self._now()))
        finish: gs.Finish = await future
        self._goal_futures.pop(id(goal_handle), None)
        if self._action_goal is goal_handle:
            self._action_goal = None
        result = NavigateToGoal.Result(success=finish.success, error_code=int(finish.error), message=finish.message,
                                       steps=finish.steps, replans=finish.replans, yields=finish.yields)
        if finish.success:
            goal_handle.succeed()
        elif goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return result

    # ---- effects -----------------------------------------------------------------------------------------------

    _last_state = gs.PublishState(gs.State.IDLE, '', 0, 0, 0, None)

    def _run(self, effects):
        for effect in effects:
            match effect:
                case gs.PublishState():
                    self._publish_state(effect)
                case gs.UpdateCostmap():
                    self._costmap_pending = True
                    self._send_costmap_update()
                case gs.Plan():
                    self._send_plan(effect.goal)
                case gs.ExecuteStep():
                    self._send_step(effect)
                case gs.CancelPlan():
                    if self._plan_request is not None:
                        self._plan_request.cancel()
                case gs.CancelStep():
                    if self._step_request is not None:
                        self._step_request.cancel()
                case gs.Finish():
                    self._finish(effect)

    def _state_msg(self, effect: gs.PublishState) -> GridStepState:
        msg = GridStepState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = int(effect.state)
        msg.state_name = effect.state.name
        msg.step_index = effect.step_index
        msg.replans = effect.replans
        msg.yields = effect.yields
        if effect.goal is not None:
            msg.goal = to_pose_stamped(effect.goal.pose, self.map_frame, msg.header.stamp)
        msg.detail = effect.detail
        return msg

    def _publish_state(self, effect: gs.PublishState):
        self._last_state = effect
        self._action_goal = None if effect.goal is None else effect.goal.handle
        self.state_pub.publish(self._state_msg(effect))
        detail = f' ({effect.detail})' if effect.detail else ''
        self.get_logger().info(f'{effect.state.name}{detail} step {effect.step_index}, '
                               f'replans {effect.replans}, yields {effect.yields}')

    def _send_costmap_update(self):
        if self._costmap_future is not None or not self.costmap_client.service_is_ready():
            return
        self._costmap_pending = False
        self._costmap_future = self.costmap_client.call_async(Trigger.Request())
        self._costmap_future.add_done_callback(self._on_costmap_done)

    def _on_costmap_done(self, future):
        self._costmap_future = None
        response = future.result()
        ok = response is not None and response.success
        self._run(self.loop.costmap_done(ok, '' if response is None else response.message))

    def _send_plan(self, goal: gs.Goal):
        request = PlanPath.Goal()
        request.start.header.frame_id = ''  # the current pose
        request.goal = to_pose_stamped(goal.pose, self.map_frame, self.get_clock().now().to_msg())
        request.time_limit = float(self.plan_time_limit)
        self._plan_request = _ActionRequest(self.plan_client, request, None)
        self._plan_request.on_result = lambda *args, r=self._plan_request: self._on_plan_result(r, *args)
        self._plan_request.try_send()

    def _on_plan_result(self, request, accepted, status, result):
        if request is not self._plan_request:
            return  # a cancelled lookahead plan, superseded by a newer request
        self._plan_request = None
        if not accepted or status != GoalStatus.STATUS_SUCCEEDED or result is None or result.error_code != 0:
            code = '' if result is None else f' (error {result.error_code})'
            message = f'PlanPath {"rejected" if not accepted else _status_name(status)}{code}'
            self._run(self.loop.plan_done(gs.PlanResult(False, message=message)))
            return
        poses = [to_pose2(p.pose) for p in result.path.poses]
        if not result.reused:
            self.get_logger().info(f'planner searched: {result.replan_reason or "no reason given"}')
        self._run(self.loop.plan_done(gs.PlanResult(True, poses, float(result.length), reused=bool(result.reused),
                                                    reason=str(result.replan_reason))))

    def _send_step(self, effect: gs.ExecuteStep):
        request = ExecuteStep.Goal()
        stamp = self.get_clock().now().to_msg()
        request.path = Path()
        request.path.header.frame_id = self.map_frame
        request.path.header.stamp = stamp
        request.path.poses = [to_pose_stamped(p, self.map_frame, stamp) for p in effect.step.poses]
        request.step_size = float(effect.step_size)
        request.max_speed = float(effect.max_speed)
        # A replacing step (continuous driving) pre-empts the running goal in the step controller; the replaced goal's
        # result (cancelled) is not reported to the loop.
        self._step_request = _ActionRequest(self.step_client, request, None)
        self._step_request.on_result = lambda *args, r=self._step_request: self._on_step_result(r, *args)
        self._step_request.try_send()

    def _on_step_result(self, request, accepted, status, result):
        if request is not self._step_request:
            return
        self._step_request = None
        if accepted and status == GoalStatus.STATUS_SUCCEEDED and result is not None and result.success:
            travelled = abs(float(result.distance_travelled))
            self._run(self.loop.step_done(gs.StepResult(True, travelled=travelled)))
            return
        cancelled = status == GoalStatus.STATUS_CANCELED or (
            result is not None and result.error_code == ExecuteStep.Result.ERROR_CANCELLED)
        code = '' if result is None else f' (error {result.error_code}, {result.distance_travelled:.2f} m)'
        message = f'ExecuteStep {"rejected" if not accepted else _status_name(status)}{code}'
        self._run(self.loop.step_done(gs.StepResult(False, cancelled, message)))

    def _finish(self, finish: gs.Finish):
        text = (f'{finish.error.name} {finish.message} '
                f'(steps {finish.steps}, replans {finish.replans}, yields {finish.yields})')
        # rclpy fixes a call site's severity at its first call, so one call per level.
        if finish.success:
            self.get_logger().info(f'goal reached: {text}')
        else:
            self.get_logger().warn(f'goal failed: {text}')
        if finish.goal is None or finish.goal.handle is None:
            return
        future = self._goal_futures.get(id(finish.goal.handle))
        if future is not None and not future.done():
            future.set_result(finish)


def _status_name(status) -> str:
    names = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_ABORTED: 'aborted',
             GoalStatus.STATUS_CANCELED: 'cancelled'}
    return names.get(status, f'status {status}')


def main():
    rclpy.init()
    node = Executive()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
