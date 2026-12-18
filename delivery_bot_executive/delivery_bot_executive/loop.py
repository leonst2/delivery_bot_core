"""The grid-step loop as a state machine without ROS (delivery_bot_core#21).

halt -> perceive -> update map -> plan -> yield check -> move one step -> halt ...

Continuous driving (delivery_bot_core#68, ``Config.continuous``): while a step drives, the loop prepares the next one
with the same checks (perception from after the step started, costmap update, plan, yield check) and sends it as a
goal that replaces the running step, joined to it by ``continuation_poses``. The robot then doesn't stop between
steps. Whenever no next step is ready in time (a yield, a failed plan, a cusp, the goal), the running step brakes to
a stop and the loop goes on through HALT as without continuous driving.

The node feeds events in (goals, odometry, sensor stamps, tracks, the robot pose, action and service results, clock
ticks) and carries out the effects that come back (publish the state, call the costmap, plan, drive a step, cancel,
finish a goal). All times are stamps or node-clock times passed in, nothing is random and tracks are visited in id
order, so the same events always give the same effects.
"""

from dataclasses import dataclass, field, replace
from enum import IntEnum
import math

from delivery_bot_planner.steps import continuation_poses, Pose2, segment_poses, StepPoses

from .yield_check import first_conflict, Footprint, StationaryTracker, step_duration, Track
from .zones import Box, SAMPLE_STEP, snap_goal, step_conflict, StepConflict, ZoneLayer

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
    continuous: bool = True  # prepare the next step while one drives and join it, instead of halting after each
    continuation_offset: float = 0.3  # m, max distance between a fresh plan and the running step's end to join them
    zones_enabled: bool = True  # check steps and goals against the zone layer (delivery_bot_core#66)
    zones_allowed: tuple[int, ...] = (3, 4, 6, 10)  # zone codes the robot may drive on, as the costmap and planner
    goal_snap_radius: float = 5.0  # m, a goal in a forbidden zone moves to the nearest allowed cell within this
    zone_step_margin: float = 0.025  # m around the robot's (unpadded) footprint for the step's tracking error
    # m: a step from a pose on forbidden cells may also touch the forbidden cells this close around it (the planner's
    # start escape, start_escape.band)
    zone_escape_band: float = 0.1

    def __post_init__(self):
        if not self.step_size > 0.0:
            raise ValueError('step_size must be > 0')
        if self.min_step_progress < 0.0:
            raise ValueError('min_step_progress must be >= 0')
        if self.max_replan_failures < 1 or self.max_step_failures < 1:
            raise ValueError('max_replan_failures and max_step_failures must be >= 1')
        if self.max_speed < 0.0 or not self.accel > 0.0 or not self.decel > 0.0:
            raise ValueError('max_speed must be >= 0, accel and decel > 0')
        if self.goal_snap_radius < 0.0 or self.zone_step_margin < 0.0 or self.zone_escape_band < 0.0:
            raise ValueError('goal_snap_radius, zone_step_margin and zone_escape_band must be >= 0')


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
    reused: bool = False  # the planner kept the route to this goal (no search, delivery_bot_core#67)
    reason: str = ''  # why it searched, when not reused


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
    replace: bool = False  # replaces the running step (continuous driving); its result is not reported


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
        self._speed = 0.0
        self._pose: Pose2 | None = None
        self._tracks: list[Track] = []
        self._tracks_stamp = -math.inf
        self._stationary = StationaryTracker(config.stationary_speed)
        self._outstanding = None  # 'costmap', 'plan' or 'step' while a request runs
        self._stale_costmaps = 0  # costmap updates of a dropped lookahead whose results are still to come
        self._pending = None  # ('goal', Goal) or ('cancel',) while waiting for the outstanding request
        self._zones = ZoneLayer()
        self._allowed = frozenset(config.zones_allowed)
        f = config.footprint
        robot = Box(f.x_min, f.x_max, f.y_min, f.y_max)
        self._step_box = robot.grown(config.zone_step_margin)  # step_conflict adds half its sample spacing
        # A snapped goal must pass the planner's goal check (padded footprint) and the last step's zone check.
        self._goal_box = robot.grown(max(f.padding, config.zone_step_margin + 0.5 * SAMPLE_STEP))
        self._reset_goal_state()

    def _reset_goal_state(self):
        self.steps = 0
        self.replans = 0
        self.yields = 0
        self._plans = 0
        self._replan_note = ''
        self._plan_failures = 0
        self._map_failures = 0
        self._step_failures = 0
        self._zone_rejections = 0  # consecutive steps rejected by the zone check
        self._forced_replan = ''  # why the next plan is a replan whatever the planner does (a rejected step)
        self._requested: Goal | None = None  # the goal as requested, before snapping
        self._snapped_on = ''  # grid the goal was last checked on: 'fine', 'coarse' or '' (no zone data)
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
        self._ahead: str | None = None  # lookahead for the next step: 'perceive', 'costmap' or 'plan'
        self._ahead_after = -math.inf
        self._ahead_waiting: set[str] = set()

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
        self._speed = speed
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

    def zones(self, layer: ZoneLayer) -> list:
        """The latest zone layer (``/map/zones`` and ``/map/zones/coarse``); an empty layer turns the checks off."""
        self._zones = layer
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
        if self._ahead == 'perceive':
            self._ahead_after = -math.inf
        return self._drain()

    def costmap_done(self, ok: bool, message: str = '') -> list:
        if self._stale_costmaps > 0:  # the update of a dropped lookahead (the service answers in order)
            self._stale_costmaps -= 1
            return self._drain()
        if self._ahead == 'costmap':
            self._ahead = None
            if ok:
                self._ahead_plan()
            return self._drain()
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
        if self._ahead == 'plan':
            self._ahead = None
            replan = self._count_plan(result)
            if result.ok:
                self._join_next_step(result, replan)
            return self._drain()
        if self._outstanding != 'plan':
            return self._drain()
        self._outstanding = None
        if self._resolve_pending():
            return self._drain()
        replan = self._count_plan(result)
        if not result.ok:
            self._plan_failures += 1
            detail = f'planning failed ({self._plan_failures}/{self.config.max_replan_failures}): {result.message}'
            if self._plan_failures >= self.config.max_replan_failures:
                self._finish(Error.NO_PATH, detail)
            else:
                self._enter(State.HALT, detail)
            return self._drain()
        self._plan_failures = 0
        self._replan_note = replan  # shown with the next state (MOVE_ONE_STEP or YIELD)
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
        conflict = self._zone_conflict(step)
        if conflict is not None:
            self._reject_step(conflict)
            return self._drain()
        self._zone_rejections = 0
        self._yield_check()
        return self._drain()

    def step_done(self, result: StepResult) -> list:
        if self._outstanding != 'step':
            return self._drain()
        self._outstanding = None
        self._drop_ahead()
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
        if self._replan_note:
            detail = f'{detail}; {self._replan_note}' if detail else self._replan_note
            self._replan_note = ''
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
        self._requested = goal
        ok, note = self._snap_goal()
        if not ok:
            self._finish(Error.NO_PATH, note)
            return
        self._enter(State.HALT, f'new goal; {note}' if note else 'new goal')

    def _finish(self, error: Error, message: str, publish: bool = True):
        goal = self.goal
        self._effects.append(Finish(goal, error == Error.NONE, error, message, self.steps, self.replans,
                                    self.yields))
        if publish:
            self._enter(State.DONE if error == Error.NONE else State.FAILED, message)
        self.goal = None
        self._step = None

    def _enter(self, state: State, detail: str = ''):
        if state == State.PLAN:
            ok, note = self._resnap_goal()
            if not ok:
                self._finish(Error.NO_PATH, note)
                return
            detail = f'{detail}; {note}' if detail and note else detail or note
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
            self._plan_length = None
            self._outstanding = 'plan'
            self._effects.append(Plan(self.goal))
        elif state == State.MOVE_ONE_STEP:
            self._outstanding = 'step'
            self._effects.append(ExecuteStep(self._step, self.config.max_speed, self.config.step_size))
            self._arm_ahead()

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
        elif self._ahead == 'perceive':
            self._advance_ahead()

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

    def _crossing_track(self, step: StepPoses) -> Track | None:
        """The first moving track that crosses ``step`` while the robot drives it (from standstill, a conservative
        horizon for a joined step too), or None."""
        c = self.config
        if TRACKS_TOPIC not in c.perceive_topics or not self._tracks:
            return None
        moving = [t for t in self._tracks
                  if self._stationary.stationary_for(t.id, self._tracks_stamp) < c.stationary_timeout]
        speed = c.max_speed if c.max_speed > 0.0 else DEFAULT_STEP_SPEED
        horizon = step_duration(step.end_s - step.start_s, speed, c.accel, c.decel) + c.yield_time_margin
        return first_conflict(step.poses, moving, c.footprint, horizon, c.yield_padding)

    def _yield_check(self):
        track = self._crossing_track(self._step)
        if track is not None:
            if self._yield_since is None:
                self._yield_since = self._now
            self.yields += 1
            waited = self._now - self._yield_since
            if waited > self.config.yield_timeout:
                self._finish(Error.BLOCKED, f'blocked by track {track.id} for {waited:.1f} s')
                return
            self._enter(State.YIELD, f'track {track.id} crosses the next step')
            self._enter(State.PERCEIVE)
            return
        self._yield_since = None
        self._enter(State.MOVE_ONE_STEP)

    # ---- continuous driving: the next step while one drives ----------------------------------------------------

    def _arm_ahead(self):
        """Starts preparing the next step: perception from after now (the running step's start or join)."""
        if not self.config.continuous or self._outstanding != 'step':
            return
        self._ahead = 'perceive'
        self._ahead_after = self._now
        self._ahead_waiting = set(self.config.perceive_topics)
        self._advance_ahead()

    def _advance_ahead(self):
        for topic in sorted(self._ahead_waiting):
            stamp = self._latest.get(topic, -math.inf)
            if stamp >= self._ahead_after and stamp > self._used.get(topic, -math.inf):
                self._used[topic] = stamp
                self._ahead_waiting.discard(topic)
        if self._ahead_waiting:
            return
        if self.config.update_costmap:
            self._ahead = 'costmap'
            self._effects.append(UpdateCostmap())
        else:
            self._ahead_plan()

    def _ahead_plan(self):
        if self._outstanding != 'step' or self._pending is not None:
            return
        ok, note = self._resnap_goal()
        if not ok:  # the running step stops at its end, and the next PLAN fails the goal
            return
        if note:
            self._publish(note)
        self._ahead = 'plan'
        self._effects.append(Plan(self.goal))

    def _drop_ahead(self):
        """The running step ended: whatever the lookahead still waits for is no longer needed."""
        if self._ahead == 'plan':
            self._effects.append(CancelPlan())
        elif self._ahead == 'costmap':
            self._stale_costmaps += 1
        self._ahead = None
        self._ahead_waiting = set()

    def _count_plan(self, result: PlanResult) -> str:
        """Counts a plan result (failed searches too). Returns the detail for a replan, a search after the goal's
        first plan, else ''. Plans that keep the route (``reused``) aren't replans (delivery_bot_core#67)."""
        first = self._plans == 0
        self._plans += 1
        forced, self._forced_replan = self._forced_replan, ''
        if forced and not first:
            self.replans += 1
            return f'replanned: {forced}' + ('' if result.reused or not result.reason else f', {result.reason}')
        if first or result.reused:
            return ''
        self.replans += 1
        return f'replanned: {result.reason or "search"}'

    def _join_next_step(self, result: PlanResult, replan: str = ''):
        """Joins the next step to the running one, unless the step has ended, a request is pending, the plan doesn't
        continue it, or a moving track crosses it. Then the running step stops at its end."""
        c = self.config
        if self._outstanding != 'step' or self._pending is not None or self._step is None:
            return
        joined = continuation_poses(result.poses, self._step.poses[-1], self._step.direction, c.step_size,
                                    c.continuation_offset)
        if joined is None:
            return
        step = StepPoses(joined.poses, 0.0, joined.end_s, joined.direction)
        if self._crossing_track(step) is not None or self._zone_conflict(step) is not None:
            return
        self.steps += 1
        self._step = step
        self._plan_length = result.length
        self._publish(f'step {self.steps + 1} joined' + (f'; {replan}' if replan else ''))
        self._effects.append(ExecuteStep(step, c.max_speed, joined.end_s, replace=True))
        self._arm_ahead()

    # ---- zones: steps that leave the allowed zones, goals in forbidden zones (delivery_bot_core#66) --------------

    def _zone_conflict(self, step: StepPoses) -> StepConflict | None:
        """The first forbidden zone cell the robot would touch while it drives ``step``, on the fine window."""
        if not self.config.zones_enabled:
            return None
        return step_conflict(self._zones.fine, step.poses, self._step_box, self._allowed,
                             escape_band=self.config.zone_escape_band)

    def _reject_step(self, conflict: StepConflict):
        """A step that would leave the allowed zones is not driven: replan from HALT (the next plan counts as a
        replan, also when the planner keeps its route), FAILED (``ERROR_NO_PATH``) after ``max_replan_failures`` such
        steps in a row."""
        self._zone_rejections += 1
        self._forced_replan = 'step leaves the allowed zones'
        limit = self.config.max_replan_failures
        detail = (f'step leaves the allowed zones ({self._zone_rejections}/{limit}): zone {conflict.code} at '
                  f'({conflict.x:.2f}, {conflict.y:.2f}), {conflict.s:.2f} m into the step')
        self._step = None
        if self._zone_rejections >= limit:
            self._finish(Error.NO_PATH, detail)
        else:
            self._enter(State.HALT, detail)

    def _snap_goal(self) -> tuple[bool, str]:
        """Checks the requested goal against the zones and moves it out of a forbidden zone. Returns (ok, note):
        not ok if no allowed cell is within ``goal_snap_radius``; the note describes a move or the rejection."""
        goal = self._requested
        if not self.config.zones_enabled or goal is None:
            return True, ''
        snap = snap_goal(self._zones, goal.pose, self._goal_box, self._allowed, self.config.goal_snap_radius)
        self._snapped_on = snap.grid
        where = f'({goal.pose.x:.2f}, {goal.pose.y:.2f})'
        if snap.pose is None:
            return False, (f'goal {where} in zone {snap.code}: no allowed cell where the robot fits within '
                           f'{self.config.goal_snap_radius:.1f} m ({snap.grid} zones)')
        if snap.pose != self.goal.pose:
            self.goal = replace(self.goal, pose=snap.pose)
        if not snap.moved:
            return True, ''
        return True, (f'goal moved from {where} (zone {snap.code}) to ({snap.pose.x:.2f}, {snap.pose.y:.2f}), '
                      f'{snap.distance:.2f} m ({snap.grid} zones)')

    def _resnap_goal(self) -> tuple[bool, str]:
        """A goal checked on the coarse zones (or without zone data) is checked again once the fine window contains
        it: the coarse zones were downsampled with "allowed wins"."""
        goal = self._requested
        fine = self._zones.fine
        if not self.config.zones_enabled or goal is None or self._snapped_on == 'fine' or fine is None or \
                not fine.contains(goal.pose.x, goal.pose.y):
            return True, ''
        return self._snap_goal()
