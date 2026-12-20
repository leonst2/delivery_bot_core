"""Missions (delivery_bot_core#22): parsing, validation and the MissionRunner state machine, without ROS.

A mission is a list of steps (go to a pose, wait, return to the start pose) run in order. The runner takes every time
from its caller and returns effects (send a goal, cancel it, publish the state), so the same events always give the
same effects and the same state documents.
"""

from dataclasses import dataclass, field
import json
import math
import re

import yaml

from delivery_bot_planner.steps import Pose2

MAP_FRAME = 'map'
POLICIES = ('abort', 'skip', 'retry')
STEP_TYPES = ('goto', 'wait', 'return_to_start')
MISSION_KEYS = ('name', 'frame', 'goal_tolerance', 'on_failure', 'steps')
STEP_KEYS = {
    'goto': ('type', 'x', 'y', 'yaw', 'label'),
    'wait': ('type', 'seconds', 'label'),
    'return_to_start': ('type', 'label'),
}
NAME_PATTERN = re.compile(r'[A-Za-z0-9_-]+')  # a mission file name: no paths
MAX_COORDINATE = 1e6  # m, |x| and |y| of a goto step
PREEMPTED_MESSAGE = 'pre-empted by another goal (/goal_pose)'


class MissionError(ValueError):
    """An invalid mission. The message says what is wrong and where."""


@dataclass(frozen=True)
class Step:
    type: str  # one of STEP_TYPES
    label: str
    pose: Pose2 | None = None  # goto
    seconds: float = 0.0  # wait


@dataclass(frozen=True)
class Mission:
    name: str
    steps: tuple[Step, ...]
    goal_tolerance: float  # m, sent with every goal
    policy: str = 'abort'  # one of POLICIES
    retries: int = 0  # retry: resend a failed goal up to this many more times, then abort
    frame: str = MAP_FRAME

    def needs_start_pose(self) -> bool:
        return any(step.type == 'return_to_start' for step in self.steps)


# ---- parsing ---------------------------------------------------------------------------------------------------------


def _is_number(value) -> bool:
    return isinstance(value, int | float) and not isinstance(value, bool)


def _number(data: dict, key: str, where: str, default=None) -> float:
    if key not in data:
        if default is None:
            raise MissionError(f'{where}: missing "{key}"')
        return default
    value = data[key]
    if not _is_number(value):
        raise MissionError(f'{where}: "{key}" must be a number, not {type(value).__name__}')
    try:
        number = float(value)  # an int too large for a float raises OverflowError
    except (OverflowError, ValueError, TypeError):
        number = math.inf
    if not math.isfinite(number):
        raise MissionError(f'{where}: "{key}" must be finite')
    return number


def _string(data: dict, key: str, where: str, default: str) -> str:
    value = data.get(key, default)
    if value is None:
        return default
    if not isinstance(value, str):
        raise MissionError(f'{where}: "{key}" must be a string, not {type(value).__name__}')
    return value


def _check_keys(data: dict, allowed, where: str):
    unknown = sorted(str(k) for k in data if k not in allowed)
    if unknown:
        raise MissionError(f'{where}: unknown field(s) {", ".join(unknown)} (allowed: {", ".join(allowed)})')


def _parse_step(data, index: int) -> Step:
    where = f'step {index}'
    if not isinstance(data, dict):
        raise MissionError(f'{where}: must be a mapping, not {type(data).__name__}')
    kind = data.get('type')
    if kind not in STEP_TYPES:
        raise MissionError(f'{where}: unknown type {kind!r} (known: {", ".join(STEP_TYPES)})')
    where = f'step {index} ({kind})'
    _check_keys(data, STEP_KEYS[kind], where)
    if kind == 'goto':
        x, y = _number(data, 'x', where), _number(data, 'y', where)
        for key, value in (('x', x), ('y', y)):
            if abs(value) > MAX_COORDINATE:
                raise MissionError(f'{where}: "{key}" must be within ±{MAX_COORDINATE:.0e} m')
        yaw = _number(data, 'yaw', where, 0.0)
        return Step(kind, _string(data, 'label', where, f'({x:.1f}, {y:.1f})'), pose=Pose2(x, y, yaw))
    if kind == 'wait':
        seconds = _number(data, 'seconds', where)
        if seconds <= 0.0:
            raise MissionError(f'{where}: "seconds" must be > 0')
        return Step(kind, _string(data, 'label', where, f'wait {seconds:g} s'), seconds=seconds)
    return Step(kind, _string(data, 'label', where, 'start'))


def parse_mission(data, default_tolerance: float, default_name: str = 'mission') -> Mission:
    """A validated Mission from the decoded YAML or JSON document. Raises MissionError."""
    if not isinstance(data, dict):
        raise MissionError(f'a mission must be a mapping, not {type(data).__name__}')
    _check_keys(data, MISSION_KEYS, 'mission')
    name = _string(data, 'name', 'mission', default_name) or default_name
    frame = _string(data, 'frame', 'mission', MAP_FRAME)
    if frame.lstrip('/') != MAP_FRAME:
        raise MissionError(f'mission: frame must be "{MAP_FRAME}", not "{frame}"')
    tolerance = _number(data, 'goal_tolerance', 'mission', default_tolerance)
    if tolerance <= 0.0:
        raise MissionError('mission: "goal_tolerance" must be > 0')

    on_failure = data.get('on_failure', {})
    if on_failure is None:
        on_failure = {}
    if not isinstance(on_failure, dict):
        raise MissionError(f'on_failure: must be a mapping, not {type(on_failure).__name__}')
    _check_keys(on_failure, ('policy', 'retries'), 'on_failure')
    policy = _string(on_failure, 'policy', 'on_failure', 'abort')
    if policy not in POLICIES:
        raise MissionError(f'on_failure: unknown policy {policy!r} (known: {", ".join(POLICIES)})')
    retries = on_failure.get('retries', 1 if policy == 'retry' else 0)
    if not isinstance(retries, int) or isinstance(retries, bool):
        raise MissionError(f'on_failure: "retries" must be an integer, not {type(retries).__name__}')
    if retries < 0:
        raise MissionError('on_failure: "retries" must be >= 0')

    steps = data.get('steps')
    if not isinstance(steps, list):
        raise MissionError('mission: "steps" must be a list of steps')
    if not steps:
        raise MissionError('mission: "steps" is empty')
    return Mission(name, tuple(_parse_step(s, i) for i, s in enumerate(steps)), tolerance, policy, retries, MAP_FRAME)


def parse_mission_json(text: str, default_tolerance: float) -> Mission:
    try:
        data = json.loads(text)
    except RecursionError as e:
        raise MissionError('mission_json: nested too deeply') from e
    except ValueError as e:  # JSONDecodeError, or an integer with too many digits
        raise MissionError(f'mission_json: {e}') from e
    return parse_mission(data, default_tolerance)


def parse_mission_yaml(text: str, default_tolerance: float, default_name: str) -> Mission:
    try:
        data = yaml.safe_load(text)
    except RecursionError as e:
        raise MissionError('YAML: nested too deeply') from e
    except (yaml.YAMLError, ValueError) as e:
        raise MissionError(f'YAML: {e}') from e
    return parse_mission(data, default_tolerance, default_name)


def check_mission_name(name: str):
    """A mission file name: letters, digits, '_' and '-' only, so it can't leave missions_dir."""
    if not NAME_PATTERN.fullmatch(name):
        raise MissionError(f'mission name {name!r}: only letters, digits, "_" and "-"')


# ---- the runner ------------------------------------------------------------------------------------------------------


class MissionState:
    IDLE = 'idle'
    RUNNING = 'running'
    SUCCEEDED = 'succeeded'
    PARTIAL = 'partial'  # finished, with skipped steps
    FAILED = 'failed'
    CANCELLED = 'cancelled'


class StepStatus:
    PENDING = 'pending'
    ACTIVE = 'active'
    SUCCEEDED = 'succeeded'
    FAILED = 'failed'
    SKIPPED = 'skipped'
    CANCELLED = 'cancelled'


@dataclass(frozen=True)
class SendGoal:
    token: int  # pass it back with goal_result; results of other tokens are ignored
    pose: Pose2
    tolerance: float


@dataclass(frozen=True)
class CancelGoal:
    token: int


@dataclass(frozen=True)
class PublishState:
    state: dict


@dataclass(frozen=True)
class GoalResult:
    success: bool
    message: str = ''
    steps: int = 0
    replans: int = 0
    yields: int = 0
    preempted: bool = False  # ended because another goal (a /goal_pose) replaced it, not by our cancel


@dataclass
class _StepRun:
    step: Step
    goal: Pose2 | None  # goto and return_to_start
    status: str = StepStatus.PENDING
    attempts: int = 0
    message: str = ''
    steps: int = 0  # NavigateToGoal results, summed over the attempts
    replans: int = 0
    yields: int = 0
    start_time: float | None = None
    end_time: float | None = None

    def to_dict(self) -> dict:
        goal = None if self.goal is None else {'x': self.goal.x, 'y': self.goal.y, 'yaw': self.goal.yaw}
        return {'type': self.step.type, 'label': self.step.label, 'status': self.status, 'attempts': self.attempts,
                'message': self.message, 'steps': self.steps, 'replans': self.replans, 'yields': self.yields,
                'start_time': self.start_time, 'end_time': self.end_time, 'goal': goal}


@dataclass
class MissionRunner:
    """Runs one mission at a time. Inputs: start, goal_result, tick, cancel. Each returns a list of effects."""

    mission_id: str = ''
    mission: Mission | None = None
    state: str = MissionState.IDLE
    current: int = -1
    message: str = 'waiting for a mission'
    _runs: list = field(default_factory=list)
    _token: int = 0  # of the goal the active step waits for, 0 when none
    _tokens: int = 0  # tokens handed out so far

    def running(self) -> bool:
        return self.state == MissionState.RUNNING

    def state_dict(self) -> dict:
        return {'mission_id': self.mission_id, 'name': '' if self.mission is None else self.mission.name,
                'state': self.state, 'current': self.current, 'message': self.message,
                'steps': [run.to_dict() for run in self._runs]}

    # ---- inputs --------------------------------------------------------------------------------------------------

    def start(self, mission: Mission, mission_id: str, start_pose: Pose2 | None, now: float) -> list:
        """Starts `mission`. The caller checks running() and that start_pose is known if the mission needs it."""
        if self.running():
            raise RuntimeError('a mission is running')
        if mission.needs_start_pose() and start_pose is None:
            raise MissionError('return_to_start needs the start pose')
        self.mission, self.mission_id = mission, mission_id
        self._runs = [_StepRun(step, step.pose if step.type == 'goto' else
                               (start_pose if step.type == 'return_to_start' else None))
                      for step in mission.steps]
        self.state, self.current, self.message, self._token = MissionState.RUNNING, -1, 'started', 0
        effects = []
        self._advance(now, effects)
        return effects

    def goal_result(self, token: int, result: GoalResult, now: float) -> list:
        """The result of the goal sent with `token`. Stale results (cancelled or superseded goals) are ignored."""
        if not self.running() or token != self._token or token == 0:
            return []
        self._token = 0
        run = self._runs[self.current]
        run.steps += result.steps
        run.replans += result.replans
        run.yields += result.yields
        run.message = result.message
        effects = []
        if result.preempted:
            # An operator's goal wins over the mission, whatever the policy.
            run.message = PREEMPTED_MESSAGE
            self._end_step(StepStatus.CANCELLED, now)
            self._close_rest(now)
            self._finish(MissionState.CANCELLED, PREEMPTED_MESSAGE, effects)
            return effects
        if result.success:
            self._end_step(StepStatus.SUCCEEDED, now)
            self._advance(now, effects)
            return effects
        policy = self.mission.policy
        if policy == 'retry' and run.attempts <= self.mission.retries:
            self._send(run, effects)
            self._publish(effects)
            return effects
        if policy == 'skip':
            self._end_step(StepStatus.SKIPPED, now)
            self._advance(now, effects)
            return effects
        self._end_step(StepStatus.FAILED, now)
        self._close_rest(now)
        what = f'after {run.attempts} attempts' if run.attempts > 1 else ''
        self._finish(MissionState.FAILED, ' '.join(filter(None, (f'step {self.current} failed', what))) +
                     f': {result.message}', effects)
        return effects

    def tick(self, now: float) -> list:
        """Ends a wait step once its time has passed."""
        if not self.running():
            return []
        run = self._runs[self.current]
        if run.step.type != 'wait':
            return []
        if now < run.start_time - 1e-3:
            run.start_time = now  # the clock jumped back (sim reset): wait the whole time again
        if now < run.start_time + run.step.seconds - 1e-9:
            return []
        run.message = ''
        self._end_step(StepStatus.SUCCEEDED, now)
        effects = []
        self._advance(now, effects)
        return effects

    def cancel(self, now: float) -> list:
        """Cancels the running mission: the active goal is cancelled and every open step ends cancelled."""
        if not self.running():
            return []
        effects = []
        if self._token:
            effects.append(CancelGoal(self._token))
            self._token = 0
        run = self._runs[self.current]
        run.message = 'cancelled'
        self._end_step(StepStatus.CANCELLED, now)
        self._close_rest(now)
        self._finish(MissionState.CANCELLED, 'cancelled', effects)
        return effects

    # ---- internals -----------------------------------------------------------------------------------------------

    def _advance(self, now: float, effects: list):
        """Starts the next step, or finishes the mission after the last one."""
        self.current += 1
        if self.current >= len(self._runs):
            self.current = -1
            skipped = sum(run.status == StepStatus.SKIPPED for run in self._runs)
            if skipped:
                self._finish(MissionState.PARTIAL, f'{skipped} of {len(self._runs)} steps skipped', effects)
            else:
                self._finish(MissionState.SUCCEEDED, 'all steps done', effects)
            return
        run = self._runs[self.current]
        run.status, run.start_time = StepStatus.ACTIVE, now
        if run.step.type == 'wait':
            run.attempts = 1
        else:
            self._send(run, effects)
        self._publish(effects)

    def _send(self, run: _StepRun, effects: list):
        self._tokens += 1
        self._token = self._tokens
        run.attempts += 1
        if run.attempts > 1:
            run.message = f'retry {run.attempts - 1} of {self.mission.retries}: {run.message}'
        effects.append(SendGoal(self._token, run.goal, self.mission.goal_tolerance))

    def _end_step(self, status: str, now: float):
        run = self._runs[self.current]
        run.status, run.end_time = status, now

    def _close_rest(self, now: float):
        for run in self._runs[self.current + 1:]:
            run.status, run.message = StepStatus.CANCELLED, 'not run'

    def _finish(self, state: str, message: str, effects: list):
        self.state, self.message, self.current = state, message, -1
        self._publish(effects)

    def _publish(self, effects: list):
        effects.append(PublishState(self.state_dict()))
