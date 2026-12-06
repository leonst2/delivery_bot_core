"""Synthetic event streams for the tests: a robot driving 4 grid steps along x at y = 0.1 m."""

import math

from delivery_bot_evaluation import events as ev

S = 1_000_000_000
GOAL = (2.0, 0.0)
OFFSET_Y = 0.1  # true y while the plan runs along y = 0


def ns(t: float) -> int:
    return round(t * S)


def state(t, value, step=0, replans=0, yields=0, detail='', goal=GOAL):
    names = ['IDLE', 'HALT', 'PERCEIVE', 'UPDATE_MAP', 'PLAN', 'YIELD', 'MOVE_ONE_STEP', 'DONE', 'FAILED']
    return ev.Event(ns(t), ev.STATE, ev.State(value, names[value], detail, step, replans, yields, goal))


def obstacle(id_, x, y, radius=0.3):
    return ev.Obstacle(id_, x, y, radius)


def steps_states(steps=4, travel=0.5, cycle=2.0):
    """HALT, PERCEIVE, UPDATE_MAP, PLAN, MOVE per step; HALT and DONE after the last. Returns (states, x(t))."""
    states = []
    for k in range(steps):
        base = k * cycle
        states += [state(base, ev.HALT, k, max(k - 1, 0), detail='new goal' if k == 0 else ''),
                   state(base + 0.2, ev.PERCEIVE, k, max(k - 1, 0)),
                   state(base + 0.3, ev.UPDATE_MAP, k, max(k - 1, 0)),
                   state(base + 0.4, ev.PLAN_STATE, k, k),
                   state(base + 0.6, ev.MOVE_ONE_STEP, k, k)]
    end = steps * cycle
    states += [state(end, ev.HALT, steps, steps - 1), state(end + 0.2, ev.DONE, steps, steps - 1)]

    def x_at(t):
        x = 0.0
        for k in range(steps):
            move = k * cycle + 0.6
            x += travel * min(max((t - move) / 1.0, 0.0), 1.0)
        return x
    return states, x_at


def scenario(steps=4, travel=0.5, odom_scale=1.01, rate=50.0):
    """Every input topic of one run. The final position is x = steps * travel."""
    states, x_at = steps_states(steps, travel)
    end = steps * 2.0 + 0.2
    out = list(states)
    out.append(ev.Event(ns(0.45), ev.PLAN, ((0.0, 0.0), (1.0, 0.0), (2.0, 0.0))))
    n = int((end + 2.0) * rate)
    for i in range(-int(rate), n):
        t = i / rate
        x = x_at(t)
        out.append(ev.Event(ns(t), ev.TRUTH, ev.Pose2(x, OFFSET_Y, 0.0)))
        if i % 5 == 0:  # 10 Hz
            out.append(ev.Event(ns(t), ev.POSE, ev.Pose2(x + 0.03, OFFSET_Y + 0.04, 0.01)))
            out.append(ev.Event(ns(t), ev.TRACKS, (obstacle(7, 5.3, 1.0), obstacle(8, 0.0, 20.0))))
        if i % 2 == 0:  # 25 Hz: odometry in its own frame (origin (5, 5), turned 90 deg), 1 % long
            out.append(ev.Event(ns(t), ev.ODOM, ev.Pose2(5.0, 5.0 + odom_scale * x, math.pi / 2)))
        if i % 5 == 0:  # true objects in step with the tracks
            out.append(ev.Event(ns(t), ev.OBJECTS, (obstacle(1, 5.0, 1.0), obstacle(2, 6.0, -1.0),
                                                     obstacle(3, 30.0, 0.0))))
    collision = ev.Collision('base_link', 'pole', 'Untagged', 1.0)
    out += [ev.Event(ns(3.0), ev.COLLISIONS, collision), ev.Event(ns(3.2), ev.COLLISIONS, collision),
            ev.Event(ns(5.0), ev.COLLISIONS, collision),
            ev.Event(ns(4.0), ev.COLLISIONS, ev.Collision('base_link', 'car', 'Vehicle', 2.0))]
    return out


def in_stream_order(events):
    return sorted(events, key=ev.Event.key)


def feed(evaluator, events):
    """All events in stamp order, then the end of input. Returns the reports."""
    for e in in_stream_order(events):
        evaluator.add(e)
    return evaluator.finish()
