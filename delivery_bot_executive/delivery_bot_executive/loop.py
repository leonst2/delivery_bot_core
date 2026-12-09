"""The grid-step loop as a state machine without ROS (delivery_bot_core#21).

halt -> perceive -> update map -> plan -> yield check -> move one step -> halt ...

The node feeds events in (goals, odometry, sensor stamps, tracks, the robot pose, action and service results, clock
ticks) and carries out the effects that come back (publish the state, call the costmap, plan, drive a step, cancel,
finish a goal). All times are stamps or node-clock times passed in, nothing is random and tracks are visited in id
order, so the same events always give the same effects.
"""

from dataclasses import dataclass, field
from enum import IntEnum
import math

from delivery_bot_planner.steps import Pose2, segment_poses, StepPoses

from .yield_check import first_conflict, Footprint, StationaryTracker, step_duration, Track

TRACKS_TOPIC = '/tracked_obstacles'
DEFAULT_STEP_SPEED = 0.5  # m/s, the step controller's default_speed (used when max_speed is 0)


class State(IntEnum):
    """Same values as delivery_bot_interfaces/GridStepState."""

    IDLE = 0
    HALT = 1
    PERCEIVE = 2
    UPDATE_MAP = 3
    PLAN = 4
    YIELD = 5
    MOVE_ONE_STEP = 6
    DONE = 7
    FAILED = 8


class Error(IntEnum):
    """Same values as the ERROR_ constants of delivery_bot_interfaces/NavigateToGoal."""

    NONE = 0
    NO_PATH = 1
    BLOCKED = 2
    CANCELLED = 3
    INTERNAL = 4


@dataclass(frozen=True)
class Config:
    step_size: float = 0.5  # m
    goal_tolerance: float = 0.25  # m, when the goal doesn't set one
    max_replan_failures: int = 3  # consecutive failed plans (or costmap updates) before FAILED
    max_step_failures: int = 3  # consecutive failed steps before FAILED
    min_step_progress: float = 0.02  # m; a step must travel min(this, half its length), else it failed
    halt_speed: float = 0.02  # m/s
    halt_duration: float = 0.2  # s below halt_speed
    perceive_topics: tuple[str, ...] = ('/scan/filtered', '/stereo/points', TRACKS_TOPIC)
    update_costmap: bool = True
    stationary_speed: float = 0.1  # m/s, a track slower than this is stationary
    stationary_timeout: float = 2.0  # s, stationary tracks older than this are left to the costmap
    yield_timeout: float = 30.0  # s of continuous yielding before FAILED
    yield_padding: float = 0.2  # m added to a track's radius
    yield_time_margin: float = 1.0  # s added to the step duration
    max_speed: float = 0.5  # m/s for the step duration estimate and ExecuteStep (0 = controller default)
    accel: float = 0.5  # m/s², step duration estimate
    decel: float = 0.5
    footprint: Footprint = field(default_factory=Footprint)

    def __post_init__(self):
        if not self.step_size > 0.0:
            raise ValueError('step_size must be > 0')
        if self.min_step_progress < 0.0:
            raise ValueError('min_step_progress must be >= 0')
        if self.max_replan_failures < 1 or self.max_step_failures < 1:
            raise ValueError('max_replan_failures and max_step_failures must be >= 1')
        if self.max_speed < 0.0 or not self.accel > 0.0 or not self.decel > 0.0:
            raise ValueError('max_speed must be >= 0, accel and decel > 0')


@dataclass(frozen=True)
class Goal:
    pose: Pose2  # map
    tolerance: float  # m, 0 = Config.goal_tolerance
    handle: object = None  # the node's reference (action goal handle, None for /goal_pose)


@dataclass(frozen=True)
class PlanResult:
    ok: bool
    poses: list[Pose2] = field(default_factory=list)
    length: float = 0.0
    message: str = ''


@dataclass(frozen=True)
class StepResult:
    ok: bool
    cancelled: bool = False
    message: str = ''
    travelled: float | None = None  # m driven in the step (odometry), None = unknown


# Effects.
@dataclass(frozen=True)
class PublishState:
    state: State
    detail: str
    step_index: int
    replans: int
    yields: int
    goal: Goal | None


@dataclass(frozen=True)
class UpdateCostmap:
    pass


@dataclass(frozen=True)
class Plan:
    goal: Goal


@dataclass(frozen=True)
class ExecuteStep:
    step: StepPoses
    max_speed: float
    step_size: float


@dataclass(frozen=True)
class CancelPlan:
    pass


@dataclass(frozen=True)
class CancelStep:
    pass


@dataclass(frozen=True)
class Finish:
    goal: Goal
    success: bool
    error: Error
    message: str
    steps: int
    replans: int
    yields: int


class GridStepLoop:
    def __init__(self, config: Config):
        self.config = config
        self.state = State.IDLE
        self.goal: Goal | None = None
        self._effects: list = []
        self._now = 0.0
        self._pose: Pose2 | None = None
        self._tracks: list[Track] = []
        self._tracks_stamp = -math.inf
        self._stationary = StationaryTracker(config.stationary_speed)
        self._outstanding = None  # 'costmap', 'plan' or 'step' while a request runs
        self._pending = None  # ('goal', Goal) or ('cancel',) while waiting for the outstanding request
        self._reset_goal_state()

    def _reset_goal_state(self):
        self.steps = 0
        self.replans = 0
        self.yields = 0
        self._plans = 0
        self._plan_failures = 0
        self._map_failures = 0
        self._step_failures = 0
        self._still_since = None  # odom stamp since which the robot has been below halt_speed
        self._halted = False  # still for halt_duration in the current HALT
        self._perceive_after = -math.inf
        self._waiting: set[str] = set()
        self._latest: dict[str, float] = {}  # topic -> newest stamp received
        self._used: dict[str, float] = {}  # topic -> stamp of the message the last PERCEIVE used
        self._step: StepPoses | None = None
        self._plan_length: float | None = None
        self._yield_since: float | None = None
        self._state_since = self._now

    # ---- queries -----------------------------------------------------------------------------------------------

    def waiting_for(self) -> tuple[float, str] | None:
        """(since, what) while the loop waits for an input (HALT, PERCEIVE), else None."""
        if self.state == State.HALT:
            what = 'robot pose (map -> base_link)' if self._pose is None else 'robot at rest (/odom)'
            return self._state_since, what
        if self.state == State.PERCEIVE and self._waiting:
            return self._state_since, ', '.join(sorted(self._waiting))
        return None

    def distance_remaining(self) -> float:
        if self.goal is None:
            return 0.0
        if self._plan_length is not None:
            return max(self._plan_length, 0.0)
        if self._pose is None:
            return 0.0
        return math.hypot(self.goal.pose.x - self._pose.x, self.goal.pose.y - self._pose.y)

    def busy(self) -> bool:
        return self.goal is not None

    # ---- events ------------------------------------------------------------------------------------------------

    def start(self, goal: Goal, now: float) -> list:
        """A new goal. It pre-empts the current one, after its running plan or step has ended."""
        self._now = now
        self._request(('goal', goal))
        return self._drain()

    def safety_stop(self, reason: str, now: float) -> list:
        """The safety supervisor latched a stop (a collision was imminent): the goal fails as BLOCKED at once, after
        its running plan or step has ended. A pending new goal wins: it releases the latch."""
        self._now = now
        if self.goal is not None and self._pending is None:
            self._request(('fail', f'safety stop: {reason}'))
        return self._drain()

    def cancel(self, now: float) -> list:
        """Cancel the current goal; the loop ends in IDLE once its running plan or step has ended."""
        self._now = now
        if self.goal is not None or self._pending is not None:
            self._request(('cancel',))
        return self._drain()

    def tick(self, now: float) -> list:
        self._now = now
        return self._drain()

    def pose(self, pose: Pose2 | None) -> list:
        """The robot's latest pose in map (None while it is unknown)."""
        self._pose = pose
        self._leave_halt()
        return self._drain()

    def odom(self, stamp: float, speed: float) -> list:
        if self.state == State.HALT and not self._halted:
            if abs(speed) < self.config.halt_speed:
                if self._still_since is None or stamp < self._still_since:
                    self._still_since = stamp
                self._halted = stamp - self._still_since >= self.config.halt_duration - 1e-9
                self._leave_halt()
            else:
                self._still_since = None
        return self._drain()

    def input(self, topic: str, stamp: float) -> list:
        """A message on a perceived topic (any but /tracked_obstacles)."""
        self._perceived(topic, stamp)
        return self._drain()

    def obstacles(self, stamp: float, tracks: list[Track]) -> list:
        self._tracks = list(tracks)
        self._tracks_stamp = stamp
        if self.goal is not None:
            self._stationary.update(stamp, self._tracks)
        self._perceived(TRACKS_TOPIC, stamp)
        return self._drain()

    def clock_reset(self) -> list:
        """The clock jumped back (simulation reset): forget every stamp from the old timeline."""
        self._latest.clear()
        self._used.clear()
        self._still_since = None
        self._halted = False
        self._perceive_after = -math.inf
        self._tracks = []
        self._tracks_stamp = -math.inf
        self._stationary.clear()
        self._yield_since = None
        return self._drain()

    def costmap_done(self, ok: bool, message: str = '') -> list:
        if self._outstanding != 'costmap':
            return self._drain()
        self._outstanding = None
        if self._resolve_pending():
            return self._drain()
        if ok:
            self._map_failures = 0
            self._enter(State.PLAN)
        else:
            self._map_failures += 1
            detail = f'costmap update failed ({self._map_failures}/{self.config.max_replan_failures}): {message}'
            if self._map_failures >= self.config.max_replan_failures:
                self._finish(Error.INTERNAL, detail)
            else:
                self._enter(State.HALT, detail)
        return self._drain()

    def plan_done(self, result: PlanResult) -> list:
        if self._outstanding != 'plan':
            return self._drain()
        self._outstanding = None
        if self._resolve_pending():
            return self._drain()
        if not result.ok:
            self._plan_failures += 1
            detail = f'planning failed ({self._plan_failures}/{self.config.max_replan_failures}): {result.message}'
            if self._plan_failures >= self.config.max_replan_failures:
                self._finish(Error.NO_PATH, detail)
            else:
                self._enter(State.HALT, detail)
            return self._drain()
        self._plan_failures = 0
        self._plan_length = result.length
        try:
            step = segment_poses(result.poses, 0.0, self.config.step_size)
        except ValueError as e:
            step = None
            reason = str(e)
        else:
            reason = 'the path has no step'
        if step is None:
            self._finish(Error.INTERNAL, f'{reason} ({len(result.poses)} poses, {result.length:.2f} m)')
            return self._drain()
        self._step = step
        self._yield_check()
        return self._drain()

    def step_done(self, result: StepResult) -> list:
        if self._outstanding != 'step':
            return self._drain()
        self._outstanding = None
        if self._resolve_pending():
            return self._drain()
        if result.ok and not self._made_progress(result):
            result = StepResult(False, message=f'no progress ({result.travelled:.3f} m of {self._step_length():.3f} m)')
        if result.ok:
            self.steps += 1
            self._step_failures = 0
            if self._plan_length is not None and self._step is not None:
                self._plan_length -= self._step.end_s - self._step.start_s
            self._enter(State.HALT)
        else:
            self._step_failures += 1
            detail = f'step failed ({self._step_failures}/{self.config.max_step_failures}): {result.message}'
            if self._step_failures >= self.config.max_step_failures:
                self._finish(Error.BLOCKED, detail)
            else:
                self._enter(State.HALT, detail)
        return self._drain()

    # ---- internals ---------------------------------------------------------------------------------------------

    def _step_length(self) -> float:
        return 0.0 if self._step is None else self._step.end_s - self._step.start_s

    def _made_progress(self, result: StepResult) -> bool:
        """A step that "succeeds" without moving (e.g. shorter than the controller's tolerance) is a failed step, so
        a plan that keeps producing it ends the goal after max_step_failures instead of looping forever."""
        if result.travelled is None:
            return True
        return result.travelled >= min(self.config.min_step_progress, 0.5 * self._step_length())

    def _drain(self) -> list:
        effects, self._effects = self._effects, []
        return effects

    def _publish(self, detail=''):
        self._effects.append(PublishState(self.state, detail, self.steps, self.replans, self.yields, self.goal))

    def _request(self, request):
        """A new goal or a cancel: right away, or once the outstanding plan/step/costmap call has ended."""
        if self._outstanding is None:
            self._pending = request
            self._resolve_pending()
            return
        if self._pending is None:
            if self._outstanding == 'plan':
                self._effects.append(CancelPlan())
            elif self._outstanding == 'step':
                self._effects.append(CancelStep())
        elif self._pending[0] == 'goal':
            # Superseded before it started.
            self._effects.append(Finish(self._pending[1], False, Error.CANCELLED, 'pre-empted before it started',
                                        0, 0, 0))
        self._pending = request

    def _resolve_pending(self) -> bool:
        if self._pending is None:
            return False
        request, self._pending = self._pending, None
        if request[0] == 'fail':
            if self.goal is not None:
                self._finish(Error.BLOCKED, request[1])
            return True
        if self.goal is not None:
            message = 'pre-empted by a new goal' if request[0] == 'goal' else 'cancelled'
            self._finish(Error.CANCELLED, message, publish=False)
        if request[0] == 'goal':
            self._begin(request[1])
        else:
            self._enter(State.IDLE, 'cancelled')
        return True

    def _begin(self, goal: Goal):
        self.goal = goal
        self._reset_goal_state()
        self._stationary.clear()
        self._enter(State.HALT, 'new goal')

    def _finish(self, error: Error, message: str, publish: bool = True):
        goal = self.goal
        self._effects.append(Finish(goal, error == Error.NONE, error, message, self.steps, self.replans,
                                    self.yields))
        if publish:
            self._enter(State.DONE if error == Error.NONE else State.FAILED, message)
        self.goal = None
        self._step = None

    def _enter(self, state: State, detail: str = ''):
        self.state = state
        self._state_since = self._now
        self._publish(detail)
        if state == State.HALT:
            self._still_since = None
            self._halted = False
        elif state == State.PERCEIVE:
            self._waiting = set(self.config.perceive_topics)
            self._advance_perceive()
        elif state == State.UPDATE_MAP:
            self._outstanding = 'costmap'
            self._effects.append(UpdateCostmap())
        elif state == State.PLAN:
            if self._plans > 0:
                self.replans += 1
            self._plans += 1
            self._plan_length = None
            self._outstanding = 'plan'
            self._effects.append(Plan(self.goal))
        elif state == State.MOVE_ONE_STEP:
            self._outstanding = 'step'
            self._effects.append(ExecuteStep(self._step, self.config.max_speed, self.config.step_size))

    def _leave_halt(self):
        """HALT is over once the robot has stood still for halt_duration and its pose is known: goal check."""
        if self.state != State.HALT or not self._halted or self._pose is None:
            return
        tolerance = self.goal.tolerance if self.goal.tolerance > 0.0 else self.config.goal_tolerance
        distance = math.hypot(self.goal.pose.x - self._pose.x, self.goal.pose.y - self._pose.y)
        if distance <= tolerance:
            self._finish(Error.NONE, f'goal reached ({distance:.2f} m from the goal)')
            return
        self._perceive_after = self._still_since
        self._enter(State.PERCEIVE)

    def _perceived(self, topic: str, stamp: float):
        self._latest[topic] = max(stamp, self._latest.get(topic, -math.inf))
        if self.state == State.PERCEIVE:
            self._advance_perceive()

    def _advance_perceive(self):
        """Takes every awaited topic whose newest message is from after the halt and newer than the one used last."""
        for topic in sorted(self._waiting):
            stamp = self._latest.get(topic, -math.inf)
            if stamp >= self._perceive_after and stamp > self._used.get(topic, -math.inf):
                self._used[topic] = stamp
                self._waiting.discard(topic)
        if self._waiting:
            return
        self._enter(State.UPDATE_MAP if self.config.update_costmap else State.PLAN)

    def _yield_check(self):
        c = self.config
        if TRACKS_TOPIC in c.perceive_topics and self._tracks:
            moving = [t for t in self._tracks
                      if self._stationary.stationary_for(t.id, self._tracks_stamp) < c.stationary_timeout]
            length = self._step.end_s - self._step.start_s
            speed = c.max_speed if c.max_speed > 0.0 else DEFAULT_STEP_SPEED
            horizon = step_duration(length, speed, c.accel, c.decel) + c.yield_time_margin
            track = first_conflict(self._step.poses, moving, c.footprint, horizon, c.yield_padding)
            if track is not None:
                if self._yield_since is None:
                    self._yield_since = self._now
                self.yields += 1
                waited = self._now - self._yield_since
                if waited > c.yield_timeout:
                    self._finish(Error.BLOCKED, f'blocked by track {track.id} for {waited:.1f} s')
                    return
                self._enter(State.YIELD, f'track {track.id} crosses the next step')
                self._enter(State.PERCEIVE)
                return
        self._yield_since = None
        self._enter(State.MOVE_ONE_STEP)
