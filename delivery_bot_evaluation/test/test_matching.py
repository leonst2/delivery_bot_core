import pytest

from delivery_bot_evaluation.events import Obstacle
from delivery_bot_evaluation.matching import match


def o(id_, x, y):
    return Obstacle(id_, x, y, 0.3)


def test_closest_pairs_first_within_the_gate():
    tracks = (o(10, 0.0, 0.0), o(11, 1.0, 0.0), o(12, 9.0, 9.0))
    truths = (o(1, 0.9, 0.0), o(2, 0.2, 0.0), o(3, -5.0, 0.0))
    pairs, false_tracks, missed = match(tracks, truths, gate=1.0)
    assert [(t.id, g.id) for t, g, _ in pairs] == [(11, 1), (10, 2)]
    assert [d for _, _, d in pairs] == pytest.approx([0.1, 0.2])
    assert [t.id for t in false_tracks] == [12]
    assert [t.id for t in missed] == [3]


def test_ties_break_by_truth_then_track_id():
    tracks = (o(21, 0.0, 0.0), o(20, 0.0, 0.0))
    truths = (o(2, 0.5, 0.0), o(1, -0.5, 0.0))
    pairs, _, _ = match(tracks, truths, gate=1.0)
    assert [(t.id, g.id) for t, g, _ in pairs] == [(20, 1), (21, 2)]
    reversed_pairs, _, _ = match(tuple(reversed(tracks)), tuple(reversed(truths)), gate=1.0)
    assert [(t.id, g.id) for t, g, _ in reversed_pairs] == [(20, 1), (21, 2)]


def test_empty_inputs():
    assert match((), (o(1, 0.0, 0.0),), 1.0) == ([], [], [o(1, 0.0, 0.0)])
    assert match((o(1, 0.0, 0.0),), (), 1.0) == ([], [o(1, 0.0, 0.0)], [])
