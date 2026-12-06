"""Cuts the /grid_step/state stream into navigation runs (one per goal)."""

from dataclasses import dataclass, field

from delivery_bot_evaluation.events import DONE, FAILED, HALT, IDLE, NEW_GOAL_DETAIL, State

CLOCK_JUMP_NS = 1_000_000_000  # a state this much older than the previous one means the sim clock was reset


@dataclass
class Run:
    index: int
    start: int  # ns, stamp of the 'new goal' HALT
    goal: tuple[float, float] | None
    states: list[tuple[int, State]] = field(default_factory=list)
    end: int | None = None
    outcome: str = ''  # done, failed, cancelled, preempted, timeout, clock_reset, incomplete
    notes: list[str] = field(default_factory=list)

    @property
    def last(self) -> State:
        return self.states[-1][1]

    @property
    def run_id(self) -> str:
        return f'run{self.index:03d}_{self.start}'


class RunSegmenter:
    """A run starts at the HALT the executive enters for a new goal (detail 'new goal') and ends at DONE, FAILED,
    IDLE (cancelled), the next new goal (pre-empted), a clock reset or `timeout_ns` after its start.
    States outside a run (the latched state of an earlier run, a run already under way) are ignored."""

    def __init__(self, timeout_ns: int = 0):
        self.timeout_ns = timeout_ns
        self.active: Run | None = None
        self.count = 0
        self._last_stamp: int | None = None

    def feed(self, stamp: int, state: State) -> list[Run]:
        """Feeds one state (in publication order). Returns the runs this closed."""
        closed = []
        if self._last_stamp is not None and stamp < self._last_stamp - CLOCK_JUMP_NS and self.active:
            closed.append(self._close(self._last_stamp, 'clock_reset', 'the state stamps jumped back'))
        self._last_stamp = stamp
        closed += self.check(stamp)
        if state.state == HALT and state.detail == NEW_GOAL_DETAIL:
            if self.active:
                closed.append(self._close(stamp, 'preempted'))
            self.active = Run(self.count, stamp, state.goal)
            self.count += 1
        if self.active is None:
            return closed
        self.active.states.append((stamp, state))
        if state.state in (DONE, FAILED):
            closed.append(self._close(stamp, 'done' if state.state == DONE else 'failed'))
        elif state.state == IDLE:
            closed.append(self._close(stamp, 'cancelled'))
        return closed

    def check(self, stamp: int) -> list[Run]:
        """Closes the active run once it has run longer than the timeout."""
        if self.active and self.timeout_ns > 0 and stamp - self.active.start > self.timeout_ns:
            return [self._close(self.active.start + self.timeout_ns, 'timeout', 'no DONE/FAILED within run_timeout_s')]
        return []

    def close_active(self, stamp: int) -> list[Run]:
        """Ends the active run at the end of the input (bag end, shutdown)."""
        if self.active is None:
            return []
        return [self._close(max(stamp, self.active.start), 'incomplete', 'the input ended during the run')]

    def _close(self, stamp: int, outcome: str, note: str = '') -> Run:
        run, self.active = self.active, None
        run.end = stamp
        run.outcome = outcome
        if note:
            run.notes.append(note)
        return run
