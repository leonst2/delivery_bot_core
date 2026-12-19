"""The executive node in-process against a fake world: PlanPath, ExecuteStep, /costmap/update, TF, odometry, sensors."""

import os
import threading
import time

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from delivery_bot_executive.executive import Executive
from delivery_bot_interfaces.action import ExecuteStep, NavigateToGoal, PlanPath
from delivery_bot_interfaces.msg import GridStepState, TrackedObstacleArray

S = GridStepState
# Records every transition: a depth-1 subscription can drop states under load.
STATE_LOG = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def pose_stamped(x, y, frame='map'):
    msg = PoseStamped()
    msg.header.frame_id = frame
    msg.pose.position.x = x
    msg.pose.position.y = y
    msg.pose.orientation.w = 1.0
    return msg


class FakeWorld(Node):
    """A robot on the x axis that teleports to the end of each step."""

    def __init__(self):
        super().__init__('fake_world')
        self.x = 0.0
        self.block_steps = False
        self.slow_steps = False  # drive each step at 0.5 m/s; a newer step goal replaces the running one
        self.stopping = False
        self.step_cancelled = threading.Event()
        self.steps = []
        self.states = []
        group = ReentrantCallbackGroup()
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan/filtered', 10)
        self.points_pub = self.create_publisher(PointCloud2, '/stereo/points', 10)
        self.tracks_pub = self.create_publisher(TrackedObstacleArray, '/tracked_obstacles', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.safety_pub = self.create_publisher(String, '/safety/state', STATE_LOG)
        self.create_subscription(GridStepState, '/grid_step/state', lambda m: self.states.append(m), STATE_LOG)
        self.create_timer(0.02, self._publish)
        ActionServer(self, PlanPath, '/plan_path', self._plan, callback_group=group)
        ActionServer(self, ExecuteStep, '/execute_step', self._step, callback_group=group,
                     cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_service(Trigger, '/costmap/update', self._update, callback_group=group)
        self.releases = 0
        self.planned_goal = None
        self.create_service(Trigger, '/safety/release', self._release, callback_group=group)
        self.nav = ActionClient(self, NavigateToGoal, '/navigate_to_goal', callback_group=group)

    def state_names(self):
        return [m.state_name for m in self.states]

    def _publish(self):
        stamp = self.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'map'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.rotation.w = 1.0
        self.tf_pub.publish(TFMessage(transforms=[t]))
        odom = Odometry()
        odom.header.stamp = stamp
        self.odom_pub.publish(odom)
        for pub, msg in ((self.scan_pub, LaserScan()), (self.points_pub, PointCloud2()),
                         (self.tracks_pub, TrackedObstacleArray())):
            msg.header.stamp = stamp
            pub.publish(msg)

    def _plan(self, goal_handle):
        goal_x = goal_handle.request.goal.pose.position.x
        n = max(1, round(abs(goal_x - self.x) / 0.05))
        result = PlanPath.Result()
        result.path.header.frame_id = 'map'
        result.path.poses = [pose_stamped(self.x + (goal_x - self.x) * i / n, 0.0) for i in range(n + 1)]
        result.length = abs(goal_x - self.x)
        # Like the planner: the route to an unchanged goal is kept (delivery_bot_core#67).
        result.reused = goal_x == self.planned_goal
        result.replan_reason = '' if result.reused else 'first plan'
        self.planned_goal = goal_x
        goal_handle.succeed()
        return result

    def _step(self, goal_handle):
        path = goal_handle.request.path
        self.steps.append([p.pose.position.x for p in path.poses])
        result = ExecuteStep.Result()
        if self.block_steps:
            while not goal_handle.is_cancel_requested and not self.stopping:
                time.sleep(0.01)
            self.step_cancelled.set()
            goal_handle.canceled()
            result.error_code = ExecuteStep.Result.ERROR_CANCELLED
            return result
        start = self.x
        if self.slow_steps:
            index = len(self.steps)
            end = path.poses[-1].pose.position.x
            while abs(end - self.x) > 1e-9:
                if len(self.steps) > index or self.stopping:  # replaced by the next step
                    goal_handle.abort()
                    result.error_code = ExecuteStep.Result.ERROR_CANCELLED
                    return result
                time.sleep(0.01)
                self.x += max(-0.005, min(0.005, end - self.x))
            goal_handle.succeed()
            result.success = True
            result.distance_travelled = abs(self.x - start)
            return result
        self.x = path.poses[-1].pose.position.x
        goal_handle.succeed()
        result.success = True
        result.distance_travelled = abs(self.x - start)
        return result

    def _update(self, request, response):
        response.success = True
        return response

    def _release(self, request, response):
        self.releases += 1
        response.success = True
        return response


@pytest.fixture
def ros():
    """The fake world spins in a background thread; the executive on a single-threaded executor, as in production."""
    os.environ['ROS_DOMAIN_ID'] = '121'  # apart from other packages' node tests running at the same time
    rclpy.init()
    world_executor = MultiThreadedExecutor()
    executive_executor = SingleThreadedExecutor()
    nodes = []
    world = FakeWorld()
    nodes.append(world)
    world_executor.add_node(world)
    thread = threading.Thread(target=world_executor.spin, daemon=True)
    thread.start()

    def add_executive(**kwargs):
        # The fake world's steps end at once or block, so most tests drive with the halting loop.
        overrides = list(kwargs.pop('parameter_overrides', []))
        if not any(p.name == 'continuous' for p in overrides):
            overrides.append(Parameter('continuous', value=False))
        node = Executive(parameter_overrides=overrides, **kwargs)
        nodes.append(node)
        executive_executor.add_node(node)
        return node

    def spin_until(condition, timeout=20.0):
        deadline = time.monotonic() + timeout
        while not condition():
            assert time.monotonic() < deadline, 'timed out'
            executive_executor.spin_once(timeout_sec=0.01)

    yield world, add_executive, spin_until
    world.stopping = True
    executive_executor.shutdown()
    world_executor.shutdown()
    thread.join(timeout=5.0)
    for node in nodes:
        node.destroy_node()
    rclpy.shutdown()


def navigate(world, spin_until, x, tolerance=0.05, frame='map'):
    spin_until(lambda: world.nav.server_is_ready())
    goal = NavigateToGoal.Goal(goal=pose_stamped(x, 0.0, frame), goal_tolerance=tolerance)
    future = world.nav.send_goal_async(goal)
    spin_until(future.done)
    return future.result()


def result_of(handle, spin_until):
    future = handle.get_result_async()
    spin_until(future.done)
    return future.result()


def test_drives_to_the_goal_step_by_step(ros):
    world, add, spin_until = ros
    add()
    handle = navigate(world, spin_until, 1.2)
    assert handle.accepted
    response = result_of(handle, spin_until)
    result = response.result
    assert (result.success, result.error_code, result.steps, result.replans) == (True, 0, 3, 0)
    assert world.x == pytest.approx(1.2)
    assert [round(s[-1] - s[0], 6) for s in world.steps] == [0.5, 0.5, 0.2]
    cycle = ['HALT', 'PERCEIVE', 'UPDATE_MAP', 'PLAN', 'MOVE_ONE_STEP']
    spin_until(lambda: world.state_names()[-1:] == ['DONE'])
    assert world.state_names() == ['IDLE'] + cycle * 3 + ['HALT', 'DONE']
    assert world.states[-1].step_index == 3
    assert world.states[-1].goal.pose.position.x == pytest.approx(1.2)


def test_goal_pose_without_perception_or_costmap(ros):
    world, add, spin_until = ros
    add(parameter_overrides=[Parameter('perceive_topics', value=['']), Parameter('update_costmap', value=False)])
    spin_until(lambda: world.state_names() == ['IDLE'])
    world.goal_pub.publish(pose_stamped(0.5, 0.0))
    spin_until(lambda: world.state_names()[-1:] == ['DONE'])
    assert world.state_names() == ['IDLE', 'HALT', 'PERCEIVE', 'PLAN', 'MOVE_ONE_STEP', 'HALT', 'DONE']


def test_new_goal_cancels_the_running_step_first(ros):
    world, add, spin_until = ros
    add()
    world.block_steps = True
    first = navigate(world, spin_until, 3.0)
    spin_until(lambda: world.state_names()[-1:] == ['MOVE_ONE_STEP'] and len(world.steps) == 1)
    world.goal_pub.publish(pose_stamped(0.5, 0.0))
    spin_until(world.step_cancelled.is_set)
    world.block_steps = False
    response = result_of(first, spin_until)
    assert (response.result.success, response.result.error_code) == (False, NavigateToGoal.Result.ERROR_CANCELLED)
    spin_until(lambda: world.state_names()[-1:] == ['DONE'])
    names = world.state_names()
    assert names[names.index('MOVE_ONE_STEP') + 1] == 'HALT'
    assert world.x == pytest.approx(0.5)


def test_cancel_ends_idle(ros):
    world, add, spin_until = ros
    add()
    world.block_steps = True
    handle = navigate(world, spin_until, 3.0)
    spin_until(lambda: world.state_names()[-1:] == ['MOVE_ONE_STEP'])
    cancel = handle.cancel_goal_async()
    spin_until(cancel.done)
    response = result_of(handle, spin_until)
    assert response.result.error_code == NavigateToGoal.Result.ERROR_CANCELLED
    spin_until(lambda: world.state_names()[-1:] == ['IDLE'])
    assert world.step_cancelled.is_set()


def test_every_new_goal_releases_the_safety_latch_once(ros):
    world, add, spin_until = ros
    executive = add()
    spin_until(executive.safety_release_client.service_is_ready)
    response = result_of(navigate(world, spin_until, 0.5), spin_until)
    assert response.result.success
    spin_until(lambda: world.releases >= 1)
    world.goal_pub.publish(pose_stamped(1.0, 0.0))
    spin_until(lambda: world.state_names()[-1:] == ['DONE'] and world.x == pytest.approx(1.0))
    spin_until(lambda: world.releases >= 2)
    time.sleep(0.2)
    assert world.releases == 2


def test_a_safety_latch_fails_the_goal_as_blocked(ros):
    world, add, spin_until = ros
    add()
    world.block_steps = True
    handle = navigate(world, spin_until, 3.0)
    spin_until(lambda: world.state_names()[-1:] == ['MOVE_ONE_STEP'])
    world.safety_pub.publish(String(data='STOPPED_LATCHED: obstacle 0.20 m ahead'))
    response = result_of(handle, spin_until)
    assert (response.result.success, response.result.error_code) == (False, NavigateToGoal.Result.ERROR_BLOCKED)
    assert world.step_cancelled.is_set()
    spin_until(lambda: world.state_names()[-1:] == ['FAILED'])
    assert world.states[-1].detail == 'safety stop: obstacle 0.20 m ahead'


def test_goal_in_another_frame_is_rejected(ros):
    world, add, spin_until = ros
    add()
    assert not navigate(world, spin_until, 1.0, frame='odom').accepted


def test_unknown_perceive_topic_is_an_error(ros):
    _, add, _ = ros
    with pytest.raises(ValueError):
        add(parameter_overrides=[Parameter('perceive_topics', value=['/nothing'])])


def test_state_values_match_the_message():
    from delivery_bot_executive.loop import Error, State
    for state in State:
        assert getattr(S, state.name) == state.value
    for error in Error:
        assert getattr(NavigateToGoal.Result, f'ERROR_{error.name}') == error.value


def test_continuous_steps_are_joined_without_halting(ros):
    world, add, spin_until = ros
    add(parameter_overrides=[Parameter('continuous', value=True)])
    world.slow_steps = True
    handle = navigate(world, spin_until, 2.0)
    response = result_of(handle, spin_until)
    assert response.result.success
    assert world.x == pytest.approx(2.0)
    spin_until(lambda: world.state_names()[-1:] == ['DONE'])
    names = world.state_names()
    assert names.count('HALT') == 2, names  # at the start and at the goal only
    assert len(world.steps) >= 2
    assert response.result.steps == len(world.steps)
    # Every later goal starts where the robot was when it was planned, before the end of the step it replaced.
    for previous, step in zip(world.steps, world.steps[1:], strict=False):
        assert step[0] < previous[-1] - 1e-6
        assert step[-1] > previous[-1] + 0.1


# ---- zones (delivery_bot_core#66) -----------------------------------------------------------------------------------


def zone_grid(code_at, width=200, height=100, origin=(-2.0, -2.5), resolution=0.05):
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.resolution = resolution
    msg.info.width, msg.info.height = width, height
    msg.info.origin.position.x, msg.info.origin.position.y = origin
    msg.info.origin.orientation.w = 1.0
    msg.data = [code_at(origin[0] + (ix + 0.5) * resolution, origin[1] + (iy + 0.5) * resolution)
                for iy in range(height) for ix in range(width)]
    return msg


def publish_zones(world, msg):
    pub = world.create_publisher(OccupancyGrid, '/map/zones', STATE_LOG)
    pub.publish(msg)
    return pub


def test_a_goal_on_the_street_is_moved_to_the_sidewalk(ros):
    world, add, spin_until = ros
    executive = add()
    pub = publish_zones(world, zone_grid(lambda x, y: 2 if x > 1.5 else 3))  # street from x = 1.5 m
    spin_until(lambda: executive.loop._zones.fine is not None)
    handle = navigate(world, spin_until, 2.0)
    response = result_of(handle, spin_until)
    assert response.result.success
    # The padded footprint reaches 0.625 m ahead of base_link: the goal moves back to x = 0.875 m.
    assert world.planned_goal == pytest.approx(0.875)
    assert world.x == pytest.approx(0.875)
    moved = [m.detail for m in world.states if 'goal moved' in m.detail]
    assert moved and moved[0].startswith('new goal; goal moved from (2.00, 0.00) (zone 2) to (0.88, ')
    world.destroy_publisher(pub)


def test_a_goal_in_the_water_is_rejected(ros):
    world, add, spin_until = ros
    executive = add(parameter_overrides=[Parameter('zones.goal_snap_radius', value=1.0)])
    pub = publish_zones(world, zone_grid(lambda x, y: 9 if x > 1.0 else 3))
    spin_until(lambda: executive.loop._zones.fine is not None)
    response = result_of(navigate(world, spin_until, 4.0), spin_until)
    assert (response.result.success, response.result.error_code) == (False, NavigateToGoal.Result.ERROR_NO_PATH)
    assert 'no allowed cell where the robot fits within 1.0 m' in response.result.message
    assert world.steps == []
    world.destroy_publisher(pub)


def test_zones_disabled_ignore_the_zone_layer(ros):
    world, add, spin_until = ros
    executive = add(parameter_overrides=[Parameter('zones.enabled', value=False)])
    pub = publish_zones(world, zone_grid(lambda x, y: 9 if x > 1.0 else 3))
    response = result_of(navigate(world, spin_until, 1.2), spin_until)
    assert response.result.success
    assert executive.loop._zones.fine is None
    world.destroy_publisher(pub)
