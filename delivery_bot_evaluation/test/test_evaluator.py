import random

from synth import in_stream_order, ns, scenario, state

from delivery_bot_evaluation import events as ev
from delivery_bot_evaluation.evaluator import Evaluator
from delivery_bot_evaluation.metrics import Params


def strip(result):
    return {k: v for k, v in result.items() if k != 'source'}


def test_shuffled_arrival_within_the_margin_gives_the_same_report():
    events = scenario()
    reference = Evaluator(Params(), 'bag')
    for e in in_stream_order(events):
        reference.add(e)
    expected = reference.finish()

    rng = random.Random(23)
    jittered = sorted(events, key=lambda e: (e.stamp + (0 if e.topic == ev.STATE else rng.randrange(ns(0.4))),
                                             ev.TOPIC_ORDER[e.topic]))
    live = Evaluator(Params(), 'live')
    reports = []
    for e in jittered:
        live.add(e)
        reports += live.ready(e.stamp)
    reports += live.finish()
    assert [strip(r) for r in reports] == [strip(r) for r in expected]


def test_reports_wait_for_two_margins_and_the_buffer_is_pruned():
    params = Params()
    evaluator = Evaluator(params, 'live')
    for e in in_stream_order(scenario()):
        evaluator.add(e)
    end = ns(8.2)
    assert evaluator.ready(end + ns(2 * params.margin) - 1) == []
    reports = evaluator.ready(end + ns(2 * params.margin))
    assert len(reports) == 1
    assert evaluator.pending == []
    assert evaluator.buffer and all(e.stamp >= end for e in evaluator.buffer)  # now - 2 margins


def test_two_runs_and_the_live_summary():
    evaluator = Evaluator(Params(), 'live', timeout_s=0.0)
    first = scenario()
    second = [ev.Event(e.stamp + ns(20), e.topic, e.data) for e in scenario()]
    for e in in_stream_order(first):
        evaluator.add(e)
    evaluator.add(state(20, ev.HALT, detail='new goal'))
    summary = evaluator.summary(ns(21))
    assert summary['active'] and summary['run_id'] == f'run001_{ns(20)}' and summary['elapsed_s'] == 1.0
    reports = evaluator.ready(ns(21))
    assert [r['run_id'] for r in reports] == ['run000_0']
    assert evaluator.summary(ns(21))['last']['success'] is True
    for e in in_stream_order(second):
        if e.topic != ev.STATE or e.stamp > ns(20):
            evaluator.add(e)
    reports = evaluator.finish()
    assert [(r['run_id'], r['outcome']) for r in reports] == [(f'run001_{ns(20)}', 'done')]
    assert reports[0]['metrics']['path']['driven_m'] == 2.0


def test_cpu_sampler_difference():
    samples = iter([{'planner': 1.0, 'tracker': 2.0}, {'planner': 3.5, 'tracker': 2.0, 'safety': 1.0}])
    evaluator = Evaluator(Params(), 'live', cpu_sampler=lambda: next(samples))
    evaluator.add(state(0, ev.HALT, detail='new goal'))
    evaluator.add(state(1, ev.FAILED))
    assert evaluator.finish()[0]['metrics']['cpu_s'] == {'planner': 2.5, 'tracker': 0.0}
