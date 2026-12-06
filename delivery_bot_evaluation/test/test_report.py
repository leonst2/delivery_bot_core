import copy

import jsonschema
import pytest
from synth import feed, scenario

from delivery_bot_evaluation import report
from delivery_bot_evaluation.evaluator import Evaluator
from delivery_bot_evaluation.metrics import Params


@pytest.fixture(scope='module')
def full():
    return feed(Evaluator(Params(), 'bag'), scenario())[0]


def test_a_full_run_validates(full):
    report.validate(full)
    assert full['schema_version'] == report.SCHEMA_VERSION
    assert full['inputs']['/ground_truth/odom'] > 0


def test_a_run_without_inputs_validates():
    from synth import state

    from delivery_bot_evaluation import events as ev
    reports = feed(Evaluator(Params(), 'bag'), [state(0, ev.HALT, detail='new goal'), state(1, ev.FAILED)])
    report.validate(reports[0])
    assert reports[0]['metrics']['path'] == {'driven_m': None, 'planned_m': None, 'ratio': None}


@pytest.mark.parametrize('breakage', [
    lambda r: r['metrics'].pop('tracking'),
    lambda r: r['metrics'].__setitem__('steps', -1),
    lambda r: r['metrics']['path'].__setitem__('driven_m', 'far'),
    lambda r: r.__setitem__('outcome', 'great'),
    lambda r: r.__setitem__('extra', 1),
])
def test_broken_reports_fail(full, breakage):
    broken = copy.deepcopy(full)
    breakage(broken)
    with pytest.raises(jsonschema.ValidationError):
        report.validate(broken)


def test_rounding_and_files_are_deterministic(full, tmp_path):
    assert report._round({'a': 1.23456789, 'b': [float('nan')], 'c': 2}) == {'a': 1.234568, 'b': [None], 'c': 2}
    path = report.write(full, str(tmp_path))
    again = feed(Evaluator(Params(), 'bag'), scenario())[0]
    assert open(path).read() == report.dumps(again)
    assert path.endswith(f'{full["run_id"]}.json')
