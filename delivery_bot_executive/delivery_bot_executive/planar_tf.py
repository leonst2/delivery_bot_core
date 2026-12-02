"""Planar transform tree with the latest transform of every frame.

The executive only needs the robot's current pose in ``map`` for the goal check and the distance to the goal, so
there is no history or interpolation (the planner and step controller do their own lookups).
"""

import math

from delivery_bot_planner.steps import Pose2


def compose(a: Pose2, b: Pose2) -> Pose2:
    """a * b: b expressed in a's parent frame."""
    c, s = math.cos(a.yaw), math.sin(a.yaw)
    return Pose2(a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, a.yaw + b.yaw)


def inverse(a: Pose2) -> Pose2:
    c, s = math.cos(a.yaw), math.sin(a.yaw)
    return Pose2(-c * a.x - s * a.y, s * a.x - c * a.y, -a.yaw)


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class PlanarTf:
    MAX_DEPTH = 64  # guards against cycles in bad TF data

    def __init__(self):
        self._parent: dict[str, tuple[str, Pose2]] = {}  # child -> (parent, child pose in parent)

    def clear(self):
        self._parent.clear()

    def set(self, parent: str, child: str, pose: Pose2):
        self._parent[child.lstrip('/')] = (parent.lstrip('/'), pose)

    def _to_root(self, frame: str) -> list[tuple[str, Pose2]]:
        """[(frame, frame pose in root)] from ``frame`` up to its root."""
        chain = [(frame, Pose2(0.0, 0.0, 0.0))]
        for _ in range(self.MAX_DEPTH):
            entry = self._parent.get(chain[-1][0])
            if entry is None:
                return chain
            parent, pose = entry
            # Every frame so far moves one level up: its pose in `parent` is pose * (its pose in the old frame).
            chain = [(f, compose(pose, p)) for f, p in chain] + [(parent, Pose2(0.0, 0.0, 0.0))]
        return chain

    def lookup(self, target: str, source: str) -> Pose2 | None:
        """Pose of ``source`` in ``target``, or None if they aren't connected."""
        target, source = target.lstrip('/'), source.lstrip('/')
        up_source = self._to_root(source)
        up_target = self._to_root(target)
        if up_source[-1][0] != up_target[-1][0]:
            return None
        return compose(inverse(up_target[0][1]), up_source[0][1])
