"""The mission parser and the MissionRunner, without ROS."""

import glob
import json
import os

import pytest

from delivery_bot_executive import mission as ms
from delivery_bot_planner.steps import Pose2

MISSIONS_DIR = os.path.join(os.path.dirname(__file__), '..', 'missions')
START = Pose2(1.0, 2.0, 0.5)
OK = ms.GoalResult(True, 'reached', steps=4, replans=1, yields=0)
FAIL = ms.GoalResult(False, 'ERROR_NO_PATH: no path', steps=1, replans=3, yields=0)


def mission(steps, **top):
    return ms.parse_mission({'name': 'm', 'steps': steps, **top}, 0.25)


def goto(x, y=0.0, **extra):
    return {'type': 'goto', 'x': x, 'y': y, **extra}


def sends(effects):
    return [e for e in effects if isinstance(e, ms.SendGoal)]


def last_state(effects):
    states = [e.state for e in effects if isinstance(e, ms.PublishState)]
    assert states, effects
    return states[-1]


def statuses(runner):
    return [s['status'] for s in runner.state_dict()['steps']]


# ---- parsing ---------------------------------------------------------------------------------------------------------


def test_parse_defaults():
    m = mission([goto(1.0, 2.0), {'type': 'wait', 'seconds': 3}, {'type': 'return_to_start'}])
    assert (m.name, m.frame, m.goal_tolerance, m.policy, m.retries) == ('m', 'map', 0.25, 'abort', 0)
    assert [s.type for s in m.steps] == ['goto', 'wait', 'return_to_start']
    assert m.steps[0].pose == Pose2(1.0, 2.0, 0.0)
    assert [s.label for s in m.steps] == ['(1.0, 2.0)', 'wait 3 s', 'start']
    assert m.steps[1].seconds == 3.0
    assert m.needs_start_pose()


def test_parse_everything():
    m = mission([goto(1, 2, yaw=0.5, label='A')], goal_tolerance=0.4, frame='map',
                on_failure={'policy': 'retry', 'retries': 3})
    assert (m.goal_tolerance, m.policy, m.retries) == (0.4, 'retry', 3)
    assert m.steps[0].label == 'A' and m.steps[0].pose.yaw == 0.5
    assert not m.needs_start_pose()
    assert ms.parse_mission({'steps': [goto(0)]}, 0.25).name == 'mission'
    assert mission([goto(0)], on_failure={'policy': 'retry'}).retries == 1


@pytest.mark.parametrize('data, error', [
    ([], 'must be a mapping'),
    ({'name': 'm'}, '"steps" must be a list'),
    ({'steps': []}, '"steps" is empty'),
    ({'steps': [goto(0)], 'speed': 1}, 'unknown field(s) speed'),
    ({'steps': [goto(0)], 'frame': 'odom'}, 'frame must be "map"'),
    ({'steps': [goto(0)], 'name': 3}, '"name" must be a string'),
    ({'steps': [goto(0)], 'goal_tolerance': 0}, '"goal_tolerance" must be > 0'),
    ({'steps': [goto(0)], 'goal_tolerance': '1'}, '"goal_tolerance" must be a number'),
    ({'steps': [goto(0)], 'on_failure': 'skip'}, 'on_failure: must be a mapping'),
    ({'steps': [goto(0)], 'on_failure': {'policy': 'ignore'}}, "unknown policy 'ignore'"),
    ({'steps': [goto(0)], 'on_failure': {'policy': 'retry', 'retries': -1}}, '"retries" must be >= 0'),
    ({'steps': [goto(0)], 'on_failure': {'policy': 'retry', 'retries': 1.5}}, '"retries" must be an integer'),
    ({'steps': [goto(0)], 'on_failure': {'policy': 'retry', 'retries': True}}, '"retries" must be an integer'),
    ({'steps': [goto(0)], 'on_failure': {'when': 1}}, 'unknown field(s) when'),
    ({'steps': ['goto']}, 'step 0: must be a mapping'),
    ({'steps': [{'type': 'fly'}]}, "step 0: unknown type 'fly'"),
    ({'steps': [{'x': 1}]}, 'step 0: unknown type None'),
    ({'steps': [goto(0), {'type': 'goto', 'x': 1}]}, 'step 1 (goto): missing "y"'),
    ({'steps': [goto(float('nan'))]}, '"x" must be finite'),
    ({'steps': [goto(0, float('inf'))]}, '"y" must be finite'),
    ({'steps': [goto(True)]}, '"x" must be a number, not bool'),
    ({'steps': [goto(0, yaw='north')]}, '"yaw" must be a number'),
    ({'steps': [goto(0, label=1)]}, '"label" must be a string'),
    ({'steps': [goto(0, seconds=1)]}, 'unknown field(s) seconds'),
    ({'steps': [{'type': 'wait'}]}, 'step 0 (wait): missing "seconds"'),
    ({'steps': [{'type': 'wait', 'seconds': 0}]}, '"seconds" must be > 0'),
    ({'steps': [{'type': 'wait', 'seconds': -1}]}, '"seconds" must be > 0'),
    ({'steps': [{'type': 'return_to_start', 'x': 1}]}, 'unknown field(s) x'),
    ({'steps': [goto(10 ** 400)]}, '"x" must be finite'),  # int too large for a float
    ({'steps': [goto(0)], 'goal_tolerance': 10 ** 400}, '"goal_tolerance" must be finite'),
    ({'steps': [{'type': 'wait', 'seconds': 10 ** 400}]}, '"seconds" must be finite'),
    ({'steps': [goto(1e6 + 1)]}, '"x" must be within'),
    ({'steps': [goto(0, -2e6)]}, '"y" must be within'),
])
def test_invalid_missions_are_rejected(data, error):
    with pytest.raises(ms.MissionError) as info:
        ms.parse_mission(data, 0.25)
    assert error in str(info.value)


def test_json_and_yaml_give_the_same_mission():
    steps = [goto(1, 2, yaw=0.1), {'type': 'wait', 'seconds': 2}]
    data = {'name': 'm', 'on_failure': {'policy': 'skip'}, 'steps': steps}
    yaml_text = 'name: m\non_failure: {policy: skip}\nsteps:\n  - {type: goto, x: 1, y: 2, yaw: 0.1}\n' \
                '  - {type: wait, seconds: 2}\n'
    assert ms.parse_mission_json(json.dumps(data), 0.25) == ms.parse_mission_yaml(yaml_text, 0.25, 'file')


def test_bad_json_and_yaml_are_mission_errors():
    with pytest.raises(ms.MissionError, match='mission_json'):
        ms.parse_mission_json('{"steps": [', 0.25)
    with pytest.raises(ms.MissionError, match='finite'):
        ms.parse_mission_json('{"steps": [{"type": "goto", "x": NaN, "y": 0}]}', 0.25)
    with pytest.raises(ms.MissionError, match='YAML'):
        ms.parse_mission_yaml('steps: [', 0.25, 'f')
    assert ms.parse_mission_yaml('steps: [{type: goto, x: 0, y: 0}]', 0.25, 'file').name == 'file'


def test_coordinates_up_to_the_bound_are_accepted():
    assert mission([goto(1e6, -1e6)]).steps[0].pose == Pose2(1e6, -1e6, 0.0)


@pytest.mark.parametrize('text', [
    '{"steps": [{"type": "goto", "x": ' + '9' * 5000 + ', "y": 0}]}',  # more digits than int() allows
    '[' * 100000,  # nested too deeply
    '{"steps": ' + '[' * 100000 + ']' * 100000 + '}',
])
def test_json_that_would_crash_the_parser_is_a_mission_error(text):
    with pytest.raises(ms.MissionError, match='mission_json'):
        ms.parse_mission_json(text, 0.25)


@pytest.mark.parametrize('text', [
    '[' * 100000,
    'a: ' + '[' * 100000,
    'steps: [{type: goto, x: ' + '9' * 5000 + ', y: 0}]',
])
def test_yaml_that_would_crash_the_parser_is_a_mission_error(text):
    with pytest.raises(ms.MissionError):
        ms.parse_mission_yaml(text, 0.25, 'f')


@pytest.mark.parametrize('name', ['../etc/passwd', 'a/b', '', 'a b', 'x.yaml'])
def test_mission_names_can_not_leave_the_missions_dir(name):
    with pytest.raises(ms.MissionError):
        ms.check_mission_name(name)


def test_example_missions_are_valid():
    paths = sorted(glob.glob(os.path.join(MISSIONS_DIR, '*.yaml')))
    assert paths
    for path in paths:
        name = os.path.splitext(os.path.basename(path))[0]
        ms.check_mission_name(name)
        with open(path) as f:
            m = ms.parse_mission_yaml(f.read(), 0.25, name)
        assert m.name == name


# ---- the runner ------------------------------------------------------------------------------------------------------


def test_idle_document():
    assert ms.MissionRunner().state_dict() == {'mission_id': '', 'name': '', 'state': 'idle', 'current': -1,
                                               'message': 'waiting for a mission', 'steps': []}


def test_steps_run_in_order_with_dwell():
    runner = ms.MissionRunner()
    m = mission([goto(1.0, label='A'), {'type': 'wait', 'seconds': 2.0}, goto(2.0, 1.0, yaw=0.5)])
    effects = runner.start(m, 'm-1', None, 10.0)
    assert sends(effects) == [ms.SendGoal(1, Pose2(1.0, 0.0, 0.0), 0.25)]
    state = last_state(effects)
    assert (state['mission_id'], state['name'], state['state'], state['current']) == ('m-1', 'm', 'running', 0)
    assert statuses(runner) == ['active', 'pending', 'pending']

    effects = runner.goal_result(1, OK, 15.0)
    assert sends(effects) == []
    assert runner.current == 1 and statuses(runner) == ['succeeded', 'active', 'pending']
    assert runner.tick(16.9) == []
    effects = runner.tick(17.0)
    assert sends(effects) == [ms.SendGoal(2, Pose2(2.0, 1.0, 0.5), 0.25)]
    effects = runner.goal_result(2, OK, 20.0)
    state = last_state(effects)
    assert (state['state'], state['current'], state['message']) == ('succeeded', -1, 'all steps done')
    a, wait, b = state['steps']
    assert a == {'type': 'goto', 'label': 'A', 'status': 'succeeded', 'attempts': 1, 'message': 'reached', 'steps': 4,
                 'replans': 1, 'yields': 0, 'start_time': 10.0, 'end_time': 15.0,
                 'goal': {'x': 1.0, 'y': 0.0, 'yaw': 0.0}}
    assert (wait['status'], wait['start_time'], wait['end_time'], wait['goal']) == ('succeeded', 15.0, 17.0, None)
    assert (b['status'], b['start_time'], b['end_time']) == ('succeeded', 17.0, 20.0)
    assert runner.tick(30.0) == [] and not runner.running()


def test_state_is_published_on_every_change_and_is_json():
    runner = ms.MissionRunner()
    effects = runner.start(mission([goto(1), goto(2)]), 'm-1', None, 0.0)
    effects += runner.goal_result(1, OK, 1.0)
    effects += runner.goal_result(2, OK, 2.0)
    published = [e.state for e in effects if isinstance(e, ms.PublishState)]
    assert [(s['state'], s['current']) for s in published] == [('running', 0), ('running', 1), ('succeeded', -1)]
    for state in published:
        assert json.loads(json.dumps(state)) == state


def test_a_dwell_restarts_when_the_clock_jumps_back():
    runner = ms.MissionRunner()
    runner.start(mission([{'type': 'wait', 'seconds': 5.0}]), 'm-1', None, 100.0)
    assert runner.tick(2.0) == []  # sim reset
    assert runner.tick(6.9) == []
    assert last_state(runner.tick(7.0))['state'] == 'succeeded'


def test_abort_policy_fails_the_mission():
    runner = ms.MissionRunner()
    runner.start(mission([goto(1), goto(2)]), 'm-1', None, 0.0)
    effects = runner.goal_result(1, FAIL, 3.0)
    assert sends(effects) == []
    state = last_state(effects)
    assert (state['state'], state['current']) == ('failed', -1)
    assert state['message'] == 'step 0 failed: ERROR_NO_PATH: no path'
    assert statuses(runner) == ['failed', 'cancelled']
    assert state['steps'][0]['message'] == 'ERROR_NO_PATH: no path'
    assert state['steps'][1]['message'] == 'not run'


def test_skip_policy_ends_partial():
    runner = ms.MissionRunner()
    runner.start(mission([goto(1), goto(2), goto(3)], on_failure={'policy': 'skip'}), 'm-1', None, 0.0)
    effects = runner.goal_result(1, OK, 1.0)
    effects = runner.goal_result(2, FAIL, 2.0)
    assert sends(effects) == [ms.SendGoal(3, Pose2(3.0, 0.0, 0.0), 0.25)]
    effects = runner.goal_result(3, OK, 3.0)
    state = last_state(effects)
    assert (state['state'], state['message']) == ('partial', '1 of 3 steps skipped')
    assert statuses(runner) == ['succeeded', 'skipped', 'succeeded']


def test_retry_resends_the_same_goal_then_succeeds():
    runner = ms.MissionRunner()
    runner.start(mission([goto(1)], on_failure={'policy': 'retry', 'retries': 2}), 'm-1', None, 0.0)
    effects = runner.goal_result(1, FAIL, 1.0)
    assert sends(effects) == [ms.SendGoal(2, Pose2(1.0, 0.0, 0.0), 0.25)]
    step = last_state(effects)['steps'][0]
    assert (step['status'], step['attempts'], step['message']) == ('active', 2, 'retry 1 of 2: ERROR_NO_PATH: no path')
    assert runner.goal_result(1, OK, 1.5) == []  # stale token
    effects = runner.goal_result(2, OK, 2.0)
    state = last_state(effects)
    assert state['state'] == 'succeeded'
    assert (state['steps'][0]['attempts'], state['steps'][0]['steps'], state['steps'][0]['replans']) == (2, 5, 4)


def test_retry_aborts_after_the_last_retry():
    runner = ms.MissionRunner()
    runner.start(mission([goto(1), goto(2)], on_failure={'policy': 'retry', 'retries': 2}), 'm-1', None, 0.0)
    assert len(sends(runner.goal_result(1, FAIL, 1.0))) == 1
    assert len(sends(runner.goal_result(2, FAIL, 2.0))) == 1
    effects = runner.goal_result(3, FAIL, 3.0)
    assert sends(effects) == []
    state = last_state(effects)
    assert state['state'] == 'failed'
    assert state['message'] == 'step 0 failed after 3 attempts: ERROR_NO_PATH: no path'
    assert statuses(runner) == ['failed', 'cancelled']


def test_retry_zero_is_abort():
    runner = ms.MissionRunner()
    runner.start(mission([goto(1)], on_failure={'policy': 'retry', 'retries': 0}), 'm-1', None, 0.0)
    assert last_state(runner.goal_result(1, FAIL, 1.0))['state'] == 'failed'


def test_cancel_during_a_goal():
    runner = ms.MissionRunner()
    runner.start(mission([goto(1), {'type': 'wait', 'seconds': 1}]), 'm-1', None, 0.0)
    effects = runner.cancel(2.0)
    assert effects[0] == ms.CancelGoal(1)
    state = last_state(effects)
    assert (state['state'], state['current'], state['message']) == ('cancelled', -1, 'cancelled')
    assert statuses(runner) == ['cancelled', 'cancelled']
    assert state['steps'][0]['end_time'] == 2.0
    assert runner.goal_result(1, FAIL, 2.5) == []  # the cancelled goal's result
    assert runner.cancel(3.0) == []  # nothing running


def test_cancel_during_a_wait_sends_no_goal_cancel():
    runner = ms.MissionRunner()
    runner.start(mission([{'type': 'wait', 'seconds': 10}]), 'm-1', None, 0.0)
    effects = runner.cancel(1.0)
    assert not any(isinstance(e, ms.CancelGoal) for e in effects)
    assert runner.tick(20.0) == []
    assert runner.state == 'cancelled'


@pytest.mark.parametrize('policy', [{'policy': 'skip'}, {'policy': 'retry', 'retries': 5}, {'policy': 'abort'}])
def test_a_pre_empted_goal_cancels_the_mission_whatever_the_policy(policy):
    runner = ms.MissionRunner()
    runner.start(mission([goto(1), goto(2)], on_failure=policy), 'm-1', None, 0.0)
    effects = runner.goal_result(1, ms.GoalResult(False, 'ERROR_CANCELLED: pre-empted by a new goal', preempted=True),
                                 1.0)
    assert sends(effects) == []
    state = last_state(effects)
    assert (state['state'], state['message']) == ('cancelled', 'pre-empted by another goal (/goal_pose)')
    assert statuses(runner) == ['cancelled', 'cancelled']


def test_return_to_start_goes_to_the_start_pose():
    runner = ms.MissionRunner()
    m = mission([goto(5), {'type': 'return_to_start'}])
    runner.start(m, 'm-1', START, 0.0)
    effects = runner.goal_result(1, OK, 1.0)
    assert sends(effects) == [ms.SendGoal(2, START, 0.25)]
    assert last_state(effects)['steps'][1]['goal'] == {'x': 1.0, 'y': 2.0, 'yaw': 0.5}


def test_return_to_start_needs_the_start_pose():
    with pytest.raises(ms.MissionError):
        ms.MissionRunner().start(mission([{'type': 'return_to_start'}]), 'm-1', None, 0.0)


def test_a_running_mission_can_not_be_started_again_but_a_finished_one_can():
    runner = ms.MissionRunner()
    m = mission([goto(1)])
    runner.start(m, 'm-1', None, 0.0)
    with pytest.raises(RuntimeError):
        runner.start(m, 'm-2', None, 0.0)
    runner.goal_result(1, OK, 1.0)
    effects = runner.start(m, 'm-2', None, 2.0)
    assert sends(effects) == [ms.SendGoal(2, Pose2(1.0, 0.0, 0.0), 0.25)]
    assert last_state(effects)['mission_id'] == 'm-2'
    assert statuses(runner) == ['active']


def test_deterministic():
    def run():
        runner = ms.MissionRunner()
        m = mission([goto(1), {'type': 'wait', 'seconds': 1}, goto(2), {'type': 'return_to_start'}],
                    on_failure={'policy': 'retry', 'retries': 1})
        effects = runner.start(m, 'm-1', START, 0.0)
        effects += runner.goal_result(1, FAIL, 1.0)
        effects += runner.goal_result(2, OK, 2.0)
        effects += runner.tick(2.5) + runner.tick(3.0)
        effects += runner.goal_result(3, FAIL, 4.0)
        effects += runner.goal_result(4, FAIL, 5.0)
        return [json.dumps(e.state) if isinstance(e, ms.PublishState) else repr(e) for e in effects]

    assert run() == run()
