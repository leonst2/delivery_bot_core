"""The recorder's engine, without ROS: events in, run reports out.

States go to the run segmenter in publication order; all other events are buffered. A closed run is evaluated
once the stream has passed its end by twice the margin: its window reaches one margin past the end, and samples
that arrive up to one margin late still count. The
live node and the bag reader feed the same engine, which is why both give the same reports.
"""

from collections.abc import Callable

from delivery_bot_evaluation import events as ev
from delivery_bot_evaluation import metrics, report
from delivery_bot_evaluation.runs import Run, RunSegmenter

MAX_GRIDS = 16  # /map windows kept for the static clearance, and /map/zones windows for the zone metrics
LATCHED = (ev.MAP, ev.ZONES)


class Evaluator:
    def __init__(self, params: metrics.Params, source: str, timeout_s: float = 0.0,
                 cpu_sampler: Callable[[], dict[str, float]] | None = None):
        self.params = params
        self.source = source
        self.segmenter = RunSegmenter(int(timeout_s * 1e9))
        self.cpu_sampler = cpu_sampler
        self.margin = int(params.margin * 1e9)
        # Every /map seen, newest last: a chunked map's window moves with the robot (delivery_bot_core#73), so a run
        # may span several. Bounded: the oldest are dropped.
        self.grids: list[ev.OccupancyMap] = []
        # Every /map/zones window (None: "no window") with its arrival seq, newest last; each truth sample uses the
        # newest that arrived before it, as the sim's recorder does. Bounded like the grids.
        self.zones: list[tuple[int, ev.ZoneMap | None]] = []
        self.buffer: list[ev.Event] = []
        self.pending: list[tuple[Run, dict | None, dict | None]] = []  # (run, cpu at start, cpu at end)
        self.latest: int | None = None  # newest stamp of any input except /map and /map/zones
        self.clock: int | None = None  # newest /ground_truth/odom stamp: stream time without a /clock (bags)
        self.reports: list[dict] = []
        self._cpu_start: dict | None = None
        self._seq = 0

    # ---- input ---------------------------------------------------------------------------------------------------

    def add(self, event: ev.Event):
        event = ev.Event(event.stamp, event.topic, event.data, self._seq)
        self._seq += 1
        if event.topic not in LATCHED and (self.latest is None or event.stamp > self.latest):
            self.latest = event.stamp  # a latched map may carry any stamp (even wall time), so it doesn't count
        if event.topic == ev.TRUTH and (self.clock is None or event.stamp > self.clock):
            self.clock = event.stamp
        if event.topic == ev.MAP:
            self.grids = [*self.grids[-(MAX_GRIDS - 1):], event.data]
        elif event.topic == ev.ZONES:
            self.zones = [*self.zones[-(MAX_GRIDS - 1):], (event.seq, event.data)]
        elif event.topic == ev.STATE:
            before = self.segmenter.active
            self._closed(self.segmenter.feed(event.stamp, event.data))
            if self.segmenter.active is not None and self.segmenter.active is not before:
                self._cpu_start = self._sample_cpu()
        else:
            self.buffer.append(event)

    # ---- output --------------------------------------------------------------------------------------------------

    def ready(self, now: int) -> list[dict]:
        """Reports of the runs that ended at least two margins before `now` (ns, stream time)."""
        self._closed(self.segmenter.check(now))
        done = [p for p in self.pending if p[0].end + 2 * self.margin <= now]
        self.pending = [p for p in self.pending if p[0].end + 2 * self.margin > now]
        out = [self._evaluate(*p) for p in done]
        self._prune(now)
        return out

    def finish(self) -> list[dict]:
        """End of input: closes the active run and evaluates everything still pending."""
        if self.latest is not None:
            self._closed(self.segmenter.close_active(self.latest))
        out = [self._evaluate(*p) for p in self.pending]
        self.pending = []
        return out

    def summary(self, now: int | None = None) -> dict:
        """Small live view of the active run and the last report."""
        run = self.segmenter.active
        out = {'active': run is not None, 'runs_started': self.segmenter.count, 'reports': len(self.reports)}
        if run is not None:
            state = run.last
            out.update({'run_id': run.run_id, 'state': state.name, 'steps': state.step_index,
                        'replans': state.replans, 'yields': state.yields,
                        'elapsed_s': round(((now if now is not None else self.latest) - run.start) * 1e-9, 3)})
        if self.reports:
            last = self.reports[-1]
            out['last'] = {'run_id': last['run_id'], 'outcome': last['outcome'],
                           'success': last['metrics']['success'], 'time_to_goal_s': last['metrics']['time_to_goal_s']}
        return out

    # ---- internals -----------------------------------------------------------------------------------------------

    def _sample_cpu(self):
        return self.cpu_sampler() if self.cpu_sampler else None

    def _closed(self, runs: list[Run]):
        for run in runs:
            self.pending.append((run, self._cpu_start, self._sample_cpu()))
            self._cpu_start = None

    def _evaluate(self, run: Run, cpu_start: dict | None, cpu_end: dict | None) -> dict:
        lo, hi = run.start - self.margin, run.end + self.margin
        window = [e for e in self.buffer if lo <= e.stamp <= hi]
        cpu = None
        if cpu_start is not None and cpu_end is not None:
            cpu = {node: max(cpu_end[node] - cpu_start[node], 0.0) for node in sorted(cpu_end) if node in cpu_start}
        values, notes = metrics.compute(run, window, self.grids, self.params, cpu, self.zones)
        counts = {topic: 0 for topic in ev.TOPICS if topic not in (*LATCHED, ev.STATE)}
        for e in window:
            if run.start <= e.stamp <= run.end:
                counts[e.topic] = counts.get(e.topic, 0) + 1
        counts[ev.STATE] = len(run.states)
        result = report.build(run, values, notes, self.params.as_dict(), counts, self.source)
        self.reports.append(result)
        return result

    def _prune(self, now: int):
        starts = [p[0].start for p in self.pending]
        if self.segmenter.active is not None:
            starts.append(self.segmenter.active.start)
        keep_from = (min(starts) if starts else now) - 2 * self.margin
        self.buffer = [e for e in self.buffer if e.stamp >= keep_from]
