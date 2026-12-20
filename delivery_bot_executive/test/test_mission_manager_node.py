"""The mission manager node in-process against a fake NavigateToGoal server and TF."""

import json
import os
import threading
import time

from geometry_msgs.msg import TransformStamped
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from delivery_bot_executive.mission_manager import MissionManager
from delivery_bot_interfaces.action import NavigateToGoal
from delivery_bot_interfaces.srv import StartMission

STATE_LOG = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
MISSIONS_DIR = os.path.join(os.path.dirname(__file__), '..', 'missions')


class FakeNav(Node):
    """NavigateToGoal: teleports the robot to the goal, or fails/blocks as scripted. Publishes map → base_link."""

    def __init__(self):
        super().__init__('fake_nav')
        self.x, self.y = 1.0, 2.0
        self.goals = []
        self.outcomes = []  # 'ok', 'fail', 'block' (until cancelled) or 'preempted', per goal; 'ok' when empty
        self.cancelled = threading.Event()
        self.blocking = threading.Event()
        self.stopping = False
        self.publish_tf = True
        self.states = []
        group = ReentrantCallbackGroup()
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 10)
        self.create_timer(0.02, self._publish)
        self.create_subscription(String, '/mission/state', lambda m: self.states.append(json.loads(m.data)), STATE_LOG)
        ActionServer(self, NavigateToGoal, '/navigate_to_goal', self._navigate, callback_group=group,
                     cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.start_client = self.create_client(StartMission, '/mission/start', callback_group=group)
        self.cancel_client = self.create_client(Trigger, '/mission/cancel', callback_group=group)

    def _publish(self):
        if not self.publish_tf:
            return
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'base_link'
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        t.transform.rotation.w = 1.0
        self.tf_pub.publish(TFMessage(transforms=[t]))

    def _navigate(self, goal_handle):
        request = goal_handle.request
        p = request.goal.pose.position
        frame = request.goal.header.frame_id
        self.goals.append((round(p.x, 6), round(p.y, 6), round(request.goal_tolerance, 6), frame))
        outcome = self.outcomes.pop(0) if self.outcomes else 'ok'
        result = NavigateToGoal.Result(steps=2, replans=1)
        if outcome == 'block':
            self.blocking.set()
            while not goal_handle.is_cancel_requested and not self.stopping:
                time.sleep(0.01)
            self.cancelled.set()
            goal_handle.canceled()
            result.error_code = NavigateToGoal.Result.ERROR_CANCELLED
            result.message = 'cancelled'
            return result
        if outcome == 'preempted':  # what the executive reports when a /goal_pose pre-empts the action goal
            goal_handle.abort()
            result.error_code = NavigateToGoal.Result.ERROR_CANCELLED
            result.message = 'pre-empted by a new goal'
            return result
        if outcome == 'fail':
            goal_handle.abort()
            result.error_code = NavigateToGoal.Result.ERROR_NO_PATH
            result.message = 'no path'
            return result
        self.x, self.y = p.x, p.y
        goal_handle.succeed()
        result.success = True
        return result

    def last_state(self):
        return self.states[-1] if self.states else None


@pytest.fixture
def ros():
    os.environ['ROS_DOMAIN_ID'] = '122'  # apart from other packages' node tests running at the same time
    rclpy.init()
    world_executor = MultiThreadedExecutor()
    manager_executor = SingleThreadedExecutor()
    nodes = []
    world = FakeNav()
    nodes.append(world)
    world_executor.add_node(world)
    thread = threading.Thread(target=world_executor.spin, daemon=True)
    thread.start()

    def add_manager(*overrides, missions_dir=MISSIONS_DIR):
        node = MissionManager(parameter_overrides=[Parameter('missions_dir', value=missions_dir), *overrides])
        nodes.append(node)
        manager_executor.add_node(node)
        return node

    def spin_until(condition, timeout=20.0):
        deadline = time.monotonic() + timeout
        while not condition():
            assert time.monotonic() < deadline, 'timed out'
            manager_executor.spin_once(timeout_sec=0.01)

    def call(client, request):
        spin_until(client.service_is_ready)
        future = client.call_async(request)
        spin_until(future.done)
        return future.result()

    def start(manager=None, name='', mission=None, wait_for_tf=True):
        if wait_for_tf and manager is not None:
            spin_until(lambda: manager.tf.lookup('map', 'base_link') is not None)
        text = '' if mission is None else json.dumps(mission)
        return call(world.start_client, StartMission.Request(name=name, mission_json=text))

    def cancel():
        return call(world.cancel_client, Trigger.Request())

    def wait_state(state):
        spin_until(lambda: world.last_state() is not None and world.last_state()['state'] == state)
        return world.last_state()

    yield world, add_manager, spin_until, start, cancel, wait_state
    world.stopping = True
    manager_executor.shutdown()
    world_executor.shutdown()
    thread.join(timeout=5.0)
    for node in nodes:
        node.destroy_node()
    rclpy.shutdown()


def test_idle_state_is_latched_at_startup(ros):
    world, add, _, _, _, wait_state = ros
    add()
    state = wait_state('idle')
    assert state == {'mission_id': '', 'name': '', 'state': 'idle', 'current': -1, 'message': 'waiting for a mission',
                     'steps': []}


def test_inline_mission_runs_in_order_and_returns_to_start(ros):
    world, add, _, start, _, wait_state = ros
    manager = add()
    response = start(manager, mission={'name': 'flow', 'steps': [
        {'type': 'goto', 'x': 3.0, 'y': 0.0, 'yaw': 1.0, 'label': 'A'},
        {'type': 'wait', 'seconds': 0.2},
        {'type': 'goto', 'x': 4.0, 'y': -1.0},
        {'type': 'return_to_start'},
    ]})
    assert (response.accepted, response.mission_id) == (True, 'flow-1'), response.message
    state = wait_state('succeeded')
    assert world.goals == [(3.0, 0.0, 0.25, 'map'), (4.0, -1.0, 0.25, 'map'), (1.0, 2.0, 0.25, 'map')]
    assert [s['status'] for s in state['steps']] == ['succeeded'] * 4
    assert state['steps'][0]['label'] == 'A'
    assert (state['steps'][0]['steps'], state['steps'][0]['replans']) == (2, 1)
    wait = state['steps'][1]
    assert wait['end_time'] - wait['start_time'] >= 0.2 - 1e-6
    assert [s['state'] for s in world.states if s['state'] != 'idle'][-1] == 'succeeded'


def test_mission_file_and_mission_ids(ros):
    world, add, _, start, _, wait_state = ros
    manager = add()
    first = start(manager, name='augsburg_west')
    assert (first.accepted, first.mission_id) == (True, 'augsburg_west-1'), first.message
    wait_state('succeeded')
    assert world.goals[0] == (-103.5, 84.5, 0.3, 'map')
    assert world.goals[-1] == (1.0, 2.0, 0.3, 'map')  # back to where it started
    second = start(manager, name='augsburg_west')
    assert second.mission_id == 'augsburg_west-2'


def test_start_is_rejected_while_running_and_cancel_halts(ros):
    world, add, spin_until, start, cancel, wait_state = ros
    manager = add()
    world.outcomes = ['block']
    assert start(manager, mission={'name': 'm', 'steps': [{'type': 'goto', 'x': 9, 'y': 0},
                                                          {'type': 'goto', 'x': 10, 'y': 0}]}).accepted
    spin_until(world.blocking.is_set)
    busy = start(manager, mission={'steps': [{'type': 'wait', 'seconds': 1}]})
    assert (busy.accepted, busy.mission_id) == (False, '')
    assert 'running, cancel first' in busy.message
    response = cancel()
    assert response.success
    state = wait_state('cancelled')
    assert [s['status'] for s in state['steps']] == ['cancelled', 'cancelled']
    spin_until(world.cancelled.is_set)
    assert len(world.goals) == 1
    again = cancel()
    assert (again.success, again.message) == (False, 'no mission running')


def test_retry_then_abort(ros):
    world, add, _, start, _, wait_state = ros
    manager = add()
    world.outcomes = ['fail', 'fail', 'fail']
    steps = [{'type': 'goto', 'x': 5, 'y': 0}, {'type': 'wait', 'seconds': 1}]
    assert start(manager, mission={'on_failure': {'policy': 'retry', 'retries': 2}, 'steps': steps}).accepted
    state = wait_state('failed')
    assert len(world.goals) == 3 and len(set(world.goals)) == 1
    assert state['steps'][0]['attempts'] == 3
    assert state['message'] == 'step 0 failed after 3 attempts: ERROR_NO_PATH: no path'
    assert [s['status'] for s in state['steps']] == ['failed', 'cancelled']


@pytest.mark.parametrize('policy', [{'policy': 'skip'}, {'policy': 'retry', 'retries': 3}])
def test_a_goal_pre_empted_by_goal_pose_cancels_the_mission(ros, policy):
    """An operator's /goal_pose wins: no retry, no skip."""
    world, add, _, start, _, wait_state = ros
    manager = add()
    world.outcomes = ['preempted']
    assert start(manager, mission={'on_failure': policy, 'steps': [
        {'type': 'goto', 'x': 5, 'y': 0}, {'type': 'goto', 'x': 6, 'y': 0}]}).accepted
    state = wait_state('cancelled')
    assert state['message'] == 'pre-empted by another goal (/goal_pose)'
    assert [s['status'] for s in state['steps']] == ['cancelled', 'cancelled']
    assert len(world.goals) == 1


def test_a_failed_goal_is_a_step_failure_under_the_policy(ros):
    world, add, _, start, _, wait_state = ros
    manager = add()
    world.outcomes = ['fail']
    assert start(manager, mission={'on_failure': {'policy': 'skip'}, 'steps': [
        {'type': 'goto', 'x': 5, 'y': 0}, {'type': 'goto', 'x': 6, 'y': 0}]}).accepted
    state = wait_state('partial')
    assert [s['status'] for s in state['steps']] == ['skipped', 'succeeded']
    assert state['steps'][0]['message'] == 'ERROR_NO_PATH: no path'


@pytest.mark.parametrize('request_kwargs, error', [
    ({'name': 'nothing_here'}, "no mission 'nothing_here'"),
    ({'name': '../augsburg_west'}, 'only letters'),
    ({}, 'give a mission name or mission_json'),
    ({'mission': {'steps': []}}, '"steps" is empty'),
    ({'mission': {'steps': [{'type': 'jump'}]}}, "unknown type 'jump'"),
])
def test_invalid_starts_are_rejected(ros, request_kwargs, error):
    world, add, _, start, _, _ = ros
    manager = add()
    response = start(manager, **request_kwargs)
    assert not response.accepted
    assert error in response.message
    assert world.goals == []


def test_return_to_start_without_a_pose_is_rejected(ros):
    world, add, _, start, _, _ = ros
    world.publish_tf = False
    manager = add()
    response = start(manager, mission={'steps': [{'type': 'return_to_start'}]}, wait_for_tf=False)
    assert not response.accepted
    assert 'needs the start pose' in response.message
    ok = start(manager, mission={'steps': [{'type': 'goto', 'x': 1, 'y': 1}]}, wait_for_tf=False)
    assert ok.accepted  # a mission without return_to_start doesn't need it


@pytest.mark.parametrize('text', [
    '{"steps": [{"type": "goto", "x": ' + '9' * 400 + ', "y": 0}]}',  # int too large for a float
    '{"steps": [{"type": "goto", "x": ' + '9' * 5000 + ', "y": 0}]}',  # more digits than int() allows
    '[' * 100000,  # nested too deeply
])
def test_a_crashing_payload_is_rejected_and_the_node_keeps_serving(ros, text):
    world, add, spin_until, _, _, wait_state = ros
    manager = add()
    spin_until(world.start_client.service_is_ready)
    future = world.start_client.call_async(StartMission.Request(mission_json=text))
    spin_until(future.done)
    assert not future.result().accepted
    assert future.result().message.startswith('mission_json:') or 'must be finite' in future.result().message
    ok = world.start_client.call_async(StartMission.Request(mission_json=json.dumps(
        {'steps': [{'type': 'goto', 'x': 1, 'y': 1}]})))
    spin_until(ok.done)
    assert ok.result().accepted
    wait_state('succeeded')
    assert manager.runner.state == 'succeeded'


def test_a_mission_file_that_is_not_utf8_is_rejected(ros, tmp_path):
    world, add, _, start, _, _ = ros
    (tmp_path / 'broken.yaml').write_bytes(b'name: broken\nsteps: [{type: goto, x: 1, y: 1, label: \xff\xfe}]\n')
    manager = add(missions_dir=str(tmp_path))
    response = start(manager, name='broken')
    assert not response.accepted
    assert 'is not UTF-8' in response.message
    assert start(manager, mission={'steps': [{'type': 'wait', 'seconds': 0.1}]}).accepted
