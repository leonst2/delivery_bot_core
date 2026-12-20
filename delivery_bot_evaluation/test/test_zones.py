"""Zone violations (delivery_bot_core#78): the hand-made windows of the sim's MissionStatsTests zone cases
(delivery_bot_sim#109), with the same expected values."""

import math
from pathlib import Path

import numpy as np
import pytest
from synth import feed, ns, scenario
import yaml

from delivery_bot_evaluation import events as ev
from delivery_bot_evaluation import report
from delivery_bot_evaluation.evaluator import Evaluator
from delivery_bot_evaluation.metrics import Params, zone_metrics
from delivery_bot_evaluation.recorder import parse_overrides

RES = 0.05
N = 200  # 10 m x 10 m window, origin (-5, -5)
TICK = 1.0 / 64.0  # exactly representable sample period
EPS = 1e-6
PARAMS = Params()  # allowed 3, 4, 6, 10, like the sim's ZoneCode.DefaultAllowed


def zone_data(fill: int) -> np.ndarray:
    return np.full((N, N), fill, dtype=np.int8)


def rect(d: np.ndarray, x0, x1, y0, y1, code):
    """Sets the cells whose centre lies in [x0, x1) x [y0, y1)."""
    centres = -5.0 + (np.arange(N) + 0.5) * RES
    rows = (centres >= y0) & (centres < y1)
    cols = (centres >= x0) & (centres < x1)
    d[np.ix_(rows, cols)] = code


def window(d: np.ndarray) -> ev.ZoneMap:
    return ev.ZoneMap(RES, ev.Pose2(-5.0, -5.0), d)


def run(d, samples, windows=None):
    """zone_metrics over (t s, x, y, yaw) samples; the window (if any) arrived before the first sample."""
    if windows is None:
        windows = [] if d is None else [(0, window(d))]
    return zone_metrics([(k + 1, ns(t), ev.Pose2(x, y, yaw)) for k, (t, x, y, yaw) in enumerate(samples)],
                        windows, PARAMS)


def pair(d, x0, x1, yaw=0.0):
    """Two samples one second apart, 1 m apart in x."""
    return run(d, [(0.0, x0, 0.0, yaw), (1.0, x1, 0.0, yaw)])


def test_footprint_on_allowed_only_zero_outside():
    z = pair(zone_data(3), 0.0, 1.0)
    assert z == {'zone_outside_s': 0.0, 'zone_outside_m': 0.0, 'zone_excursions': 0, 'zone_centre_outside_s': 0.0,
                 'zone_centre_outside_m': 0.0, 'zone_unknown_s': 0.0, 'has_zone_data': True}


def test_overhang_by_one_cell_footprint_outside_centre_not():
    d = zone_data(3)
    rect(d, -5.0, 5.0, 0.2, 0.25, 1)  # cell centre y = 0.225 lies under the footprint (half width 0.27)
    z = pair(d, 0.0, 0.0)
    assert z['zone_outside_s'] == pytest.approx(1.0, abs=EPS)
    assert z['zone_excursions'] == 1
    assert z['zone_centre_outside_s'] == pytest.approx(0.0, abs=EPS)
    assert z['zone_centre_outside_m'] == pytest.approx(0.0, abs=EPS)


def test_cell_just_outside_footprint_no_violation():
    d = zone_data(3)
    rect(d, -5.0, 5.0, 0.25, 0.3, 1)  # cell centre y = 0.275 lies beyond the half width
    z = pair(d, 0.0, 0.0)
    assert z['zone_outside_s'] == pytest.approx(0.0, abs=EPS)
    assert z['zone_excursions'] == 0


def test_centre_on_forbidden_counts_in_both():
    d = zone_data(3)
    rect(d, 0.2, 0.3, -0.1, 0.1, 1)  # around the footprint centre (0.245, 0)
    z = pair(d, 0.0, 0.0)
    assert z['zone_outside_s'] == pytest.approx(1.0, abs=EPS)
    assert z['zone_centre_outside_s'] == pytest.approx(1.0, abs=EPS)
    assert z['zone_unknown_s'] == pytest.approx(0.0, abs=EPS)


def test_code_zero_under_footprint_is_ignored():
    z = pair(zone_data(0), 0.0, 1.0)
    assert z['zone_outside_s'] == pytest.approx(0.0, abs=EPS)
    assert z['zone_excursions'] == 0
    assert z['zone_unknown_s'] == pytest.approx(1.0, abs=EPS)
    assert z['has_zone_data'] is False


def test_centre_on_zero_unknown_even_when_footprint_allowed():
    d = zone_data(3)
    rect(d, 0.2, 0.3, -0.1, 0.1, 0)
    z = pair(d, 0.0, 0.0)
    assert z['zone_unknown_s'] == pytest.approx(1.0, abs=EPS)
    assert z['zone_outside_s'] == pytest.approx(0.0, abs=EPS)


def test_centre_outside_window_is_unknown():
    z = pair(zone_data(3), 20.0, 20.0)
    assert z['zone_unknown_s'] == pytest.approx(1.0, abs=EPS)
    assert z['zone_outside_s'] == pytest.approx(0.0, abs=EPS)
    assert z['has_zone_data'] is False


def test_no_window_is_unknown_not_violation():
    z = pair(None, 0.0, 1.0)
    assert z['zone_unknown_s'] == pytest.approx(1.0, abs=EPS)
    assert z['zone_outside_s'] == pytest.approx(0.0, abs=EPS)
    assert z['zone_excursions'] == 0
    assert z['has_zone_data'] is False


def test_empty_window_is_no_window():
    from nav_msgs.msg import OccupancyGrid

    empty = OccupancyGrid()  # the map server's "no zone layer": width 0
    empty.info.resolution = RES
    assert ev.zone_map(empty) is None
    assert ev.convert(ev.ZONES, empty).data is None
    z = run(None, [(0.0, 0.0, 0.0, 0.0), (1.0, 1.0, 0.0, 0.0)], windows=[(0, None)])
    assert z['zone_unknown_s'] == pytest.approx(1.0, abs=EPS)
    assert z['has_zone_data'] is False


def test_convert_reads_codes_row_major_from_the_lowest_row():
    from nav_msgs.msg import OccupancyGrid

    msg = OccupancyGrid()
    msg.info.resolution, msg.info.width, msg.info.height = 0.5, 3, 2
    msg.info.origin.position.x, msg.info.origin.position.y = 1.0, 2.0
    msg.info.origin.orientation.w = 1.0
    msg.data = [1, 2, 3, 4, 5, -1]
    z = ev.convert(ev.ZONES, msg).data
    assert (z.resolution, z.origin.x, z.origin.y) == (0.5, 1.0, 2.0)
    assert z.codes.tolist() == [[1, 2, 3], [4, 5, -1]]
    msg.data = [1, 2, 3]  # too little data
    assert ev.zone_map(msg) is None


def test_interval_is_attributed_to_the_later_sample():
    d = zone_data(3)
    rect(d, 1.0, 5.0, -5.0, 5.0, 1)
    # Allowed -> forbidden: the interval counts.
    a = pair(d, 0.0, 2.0)
    assert a['zone_outside_s'] == pytest.approx(1.0, abs=EPS)
    assert a['zone_outside_m'] == pytest.approx(2.0, abs=EPS)
    # Forbidden -> allowed: the interval does not count, but the start outside is an excursion.
    b = pair(d, 2.0, 0.0)
    assert b['zone_outside_s'] == pytest.approx(0.0, abs=EPS)
    assert b['zone_outside_m'] == pytest.approx(0.0, abs=EPS)
    assert b['zone_excursions'] == 1


def test_outside_metres_never_exceed_driven():
    d = zone_data(3)
    rect(d, 1.0, 5.0, -5.0, 5.0, 1)
    samples = [(k * TICK, k * 0.05, 0.0, 0.0) for k in range(65)]
    z = run(d, samples)
    driven = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(samples, samples[1:], strict=False))
    assert z['zone_outside_m'] > 0.0
    assert z['zone_outside_m'] <= driven + EPS
    assert z['zone_centre_outside_m'] <= z['zone_outside_m'] + EPS


def test_excursions_count_transitions_into_outside():
    d = zone_data(3)
    rect(d, 1.0, 2.0, -5.0, 5.0, 1)
    z = run(d, [(float(k), x, 0.0, 0.0) for k, x in enumerate([0.0, 1.5, 1.5, 0.0, 1.5])])
    assert z['zone_excursions'] == 2
    assert z['zone_outside_s'] == pytest.approx(3.0, abs=EPS)


def test_start_outside_counts_one_excursion():
    z = run(zone_data(1), [(0.0, 0.0, 0.0, 0.0), (1.0, 0.5, 0.0, 0.0)])
    assert z['zone_excursions'] == 1
    assert z['zone_outside_s'] == pytest.approx(1.0, abs=EPS)


def test_window_swap_with_same_codes_same_totals():
    d = zone_data(3)
    rect(d, 1.0, 5.0, -5.0, 5.0, 1)
    samples = [(k * TICK, k * 0.1, 0.0, 0.0) for k in range(41)]
    plain = run(d, samples)
    # The copy arrives right before sample 20 (seqs: samples 1..41, the copy between 20 and 21).
    swapped = zone_metrics([(2 * (k + 1), ns(t), ev.Pose2(x, y, yaw)) for k, (t, x, y, yaw) in enumerate(samples)],
                           [(0, window(d)), (41, window(d.copy()))], PARAMS)
    assert swapped == plain


def test_rotated_90_rectangle_edges():
    yaw = math.pi / 2.0  # forward is +y, footprint spans y -0.085..0.575, x +-0.27
    cases = [((-5.0, 5.0, 0.5, 0.55), 1.0),  # centre y 0.525: inside
             ((-5.0, 5.0, 0.6, 0.65), 0.0),  # centre y 0.625: past the front
             ((-5.0, 5.0, -0.1, -0.05), 1.0),  # centre y -0.075: inside
             ((-5.0, 5.0, -0.15, -0.1), 0.0),  # centre y -0.125: past the rear
             ((0.2, 0.25, -5.0, 5.0), 1.0),  # centre x 0.225: inside the width
             ((0.25, 0.3, -5.0, 5.0), 0.0)]  # centre x 0.275: outside
    for bounds, expected in cases:
        d = zone_data(3)
        rect(d, *bounds, 1)
        assert pair(d, 0.0, 0.0, yaw)['zone_outside_s'] == pytest.approx(expected, abs=EPS), bounds


def test_rotated_45_bounding_box_corner_is_not_under_footprint():
    d = zone_data(3)
    # Inside the axis-aligned bounding box of the rotated rectangle, but beyond its front edge.
    rect(d, 0.55, 0.6, 0.55, 0.6, 1)
    assert pair(d, 0.0, 0.0, math.pi / 4.0)['zone_outside_s'] == pytest.approx(0.0, abs=EPS)
    # Straight ahead along the diagonal, well inside.
    e = zone_data(3)
    rect(e, 0.3, 0.35, 0.3, 0.35, 1)
    assert pair(e, 0.0, 0.0, math.pi / 4.0)['zone_outside_s'] == pytest.approx(1.0, abs=EPS)


# ---- through the engine -----------------------------------------------------------------------------------------


def evaluate(events):
    reports = feed(Evaluator(Params(), 'bag'), events)
    assert len(reports) == 1
    report.validate(reports[0])
    return reports[0]


def test_a_run_without_zones_is_not_measured():
    r = evaluate(scenario())
    z = r['metrics']['zones']
    assert z['has_zone_data'] is False and z['zone_outside_s'] == 0.0 and z['zone_excursions'] == 0
    assert z['zone_unknown_s'] == pytest.approx(r['metrics']['time_to_goal_s'])
    assert 'no /map/zones code under the robot: zones not measured' in r['notes']
    assert '/map/zones' not in r['inputs']


def test_the_window_in_effect_is_the_newest_that_arrived_before_the_sample():
    """synth.py drives x 0 -> 2 at y = 0.1 (0.5 m steps starting at t = 0.6, 2.6, 4.6, 6.6 s, 1 s each). The first
    window forbids x >= 1; from t = 5 s (x = 1.2) a window without the band applies. The stamps (wall time, after
    the run) don't matter: arrival order does, as in the sim."""
    banded = zone_data(3)
    rect(banded, 1.0, 5.0, -5.0, 5.0, 1)
    events = sorted(scenario(), key=ev.Event.key)
    wall = ns(1.7e9)
    split = next(i for i, e in enumerate(events) if e.stamp >= ns(5.0))
    events = ([ev.Event(wall, ev.ZONES, window(banded))] + events[:split]
              + [ev.Event(wall, ev.ZONES, window(zone_data(3)))] + events[split:])
    evaluator = Evaluator(Params(), 'bag')
    for e in events:
        evaluator.add(e)
    result = evaluator.finish()[0]
    report.validate(result)
    z = result['metrics']['zones']
    assert z['has_zone_data'] is True
    assert z['zone_unknown_s'] == 0.0
    assert z['zone_excursions'] == 1
    # Footprint: the front edge (x + 0.575) passes the first band cell centre (1.025) at x = 0.45, until x = 1.2.
    assert z['zone_outside_m'] == pytest.approx(1.2 - 0.45, abs=0.02)
    # Centre (x + 0.245) on the band from x = 0.755.
    assert z['zone_centre_outside_m'] == pytest.approx(1.2 - 0.755, abs=0.02)
    assert z['zone_centre_outside_m'] < z['zone_outside_m'] <= result['metrics']['path']['driven_m']


def test_zones_allowed_matches_the_stack():
    from ament_index_python.packages import get_package_share_directory

    common = Path(get_package_share_directory('delivery_bot_bringup')) / 'params' / 'common.yaml'
    allowed = yaml.safe_load(common.read_text())['/planner']['ros__parameters']['zones.allowed']
    assert list(Params().zones_allowed) == allowed


def test_zones_allowed_override_and_report_param():
    assert parse_overrides(['zones_allowed=3,4']) == {'zones_allowed': (3, 4)}
    assert Params(zones_allowed=[3, 4]).zones_allowed == (3, 4)
    r = evaluate(scenario())
    assert r['params']['zones_allowed'] == [3, 4, 6, 10]
