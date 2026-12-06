"""Deterministic matching of tracked obstacles to the true dynamic objects."""

import math

from delivery_bot_evaluation.events import Obstacle


def match(tracks: tuple[Obstacle, ...], truths: tuple[Obstacle, ...], gate: float):
    """Greedy nearest matching within `gate` m: the closest pair first, ties broken by truth id, then track id.

    Returns (pairs [(track, truth, distance)], unmatched tracks, unmatched truths), each in a fixed order.
    """
    candidates = []
    for track in tracks:
        for truth in truths:
            d = math.hypot(track.x - truth.x, track.y - truth.y)
            if d <= gate:
                candidates.append((d, truth.id, track.id, track, truth))
    candidates.sort(key=lambda c: c[:3])
    used_tracks, used_truths, pairs = set(), set(), []
    for d, truth_id, track_id, track, truth in candidates:
        if track_id in used_tracks or truth_id in used_truths:
            continue
        used_tracks.add(track_id)
        used_truths.add(truth_id)
        pairs.append((track, truth, d))
    unmatched_tracks = sorted((t for t in tracks if t.id not in used_tracks), key=lambda t: t.id)
    unmatched_truths = sorted((t for t in truths if t.id not in used_truths), key=lambda t: t.id)
    return pairs, unmatched_tracks, unmatched_truths
