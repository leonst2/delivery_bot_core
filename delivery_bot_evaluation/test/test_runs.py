from synth import ns, state

from delivery_bot_evaluation import events as ev
from delivery_bot_evaluation.runs import RunSegmenter


def run_through(segmenter, states):
    closed = []
    for e in states:
        closed += segmenter.feed(e.stamp, e.data)
    return closed


def test_done_and_failed_runs():
    seg = RunSegmenter()
    closed = run_through(seg, [state(0, ev.HALT, detail='new goal'), state(1, ev.PLAN_STATE), state(2, ev.DONE),
                               state(3, ev.HALT, detail='new goal', goal=(5.0, 5.0)), state(4, ev.FAILED)])
    assert [(r.index, r.start, r.end, r.outcome) for r in closed] == [(0, 0, ns(2), 'done'),
                                                                      (1, ns(3), ns(4), 'failed')]
    assert closed[1].goal == (5.0, 5.0)
    assert closed[0].run_id == 'run000_0'


def test_latched_state_of_an_earlier_run_and_a_run_under_way_are_ignored():
    seg = RunSegmenter()
    closed = run_through(seg, [state(0, ev.DONE), state(1, ev.MOVE_ONE_STEP), state(2, ev.FAILED)])
    assert closed == [] and seg.active is None and seg.count == 0


def test_new_goal_preempts_and_idle_cancels():
    seg = RunSegmenter()
    closed = run_through(seg, [state(0, ev.HALT, detail='new goal'), state(1, ev.MOVE_ONE_STEP),
                               state(2, ev.HALT, detail='new goal', goal=(3.0, 0.0)), state(3, ev.IDLE)])
    assert [(r.outcome, r.end) for r in closed] == [('preempted', ns(2)), ('cancelled', ns(3))]


def test_clock_reset_timeout_and_end_of_input():
    seg = RunSegmenter(timeout_ns=ns(10))
    closed = run_through(seg, [state(100, ev.HALT, detail='new goal'), state(5, ev.HALT)])
    assert [r.outcome for r in closed] == ['clock_reset']

    closed = run_through(seg, [state(20, ev.HALT, detail='new goal'), state(25, ev.PLAN_STATE)])
    assert closed == []
    timed_out = seg.check(ns(31))
    assert [(r.outcome, r.end) for r in timed_out] == [('timeout', ns(30))]

    run_through(seg, [state(40, ev.HALT, detail='new goal')])
    assert [r.outcome for r in seg.close_active(ns(41))] == ['incomplete']
