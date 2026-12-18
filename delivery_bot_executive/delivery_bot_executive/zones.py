"""Zone checks (delivery_bot_core#66): steps that leave the allowed zones, and goals in forbidden zones.

The zone layer (delivery_bot_core#65) is a grid of zone codes: ``/map/zones`` (the map server's window, the same
geometry as ``/map``) and ``/map/zones/coarse`` (the whole area). A code in ``allowed`` may be driven on, code 0 is
"no data" and never forbidden, every other code is forbidden.

A footprint touches a cell when the rotated rectangle and the cell's square overlap; touching edges don't count, as in
``delivery_bot_collision``. No ROS, nothing random, cells are visited in a fixed order.
"""

from dataclasses import dataclass
import math

from delivery_bot_planner.steps import Pose2

NO_DATA = 0
SAMPLE_STEP = 0.05  # m: no footprint point moves farther than this between two samples of a step
_EPS = 1e-9


@dataclass(frozen=True)
class ZoneGrid:
    """Zone codes in the ``nav_msgs/OccupancyGrid`` layout: row-major from the lower left, origin yaw 0."""

    origin_x: float
    origin_y: float
    resolution: float
    width: int
    height: int
    data: bytes  # width * height zone codes

    def __post_init__(self):
        if not self.resolution > 0.0 or self.width <= 0 or self.height <= 0:
            raise ValueError('a zone grid needs a resolution > 0 and a size > 0')
        if len(self.data) != self.width * self.height:
            raise ValueError(f'zone grid: {len(self.data)} cells, expected {self.width} x {self.height}')

    def cell(self, x: float, y: float) -> tuple[int, int]:
        return (math.floor((x - self.origin_x) / self.resolution), math.floor((y - self.origin_y) / self.resolution))

    def contains(self, x: float, y: float) -> bool:
        ix, iy = self.cell(x, y)
        return 0 <= ix < self.width and 0 <= iy < self.height

    def code(self, ix: int, iy: int) -> int:
        """The zone code of a cell; outside the grid NO_DATA."""
        if 0 <= ix < self.width and 0 <= iy < self.height:
            return self.data[iy * self.width + ix]
        return NO_DATA

    def center(self, ix: int, iy: int) -> tuple[float, float]:
        return (self.origin_x + (ix + 0.5) * self.resolution, self.origin_y + (iy + 0.5) * self.resolution)


@dataclass(frozen=True)
class ZoneLayer:
    fine: ZoneGrid | None = None  # /map/zones, the window around the robot
    coarse: ZoneGrid | None = None  # /map/zones/coarse, the whole area

    def empty(self) -> bool:
        return self.fine is None and self.coarse is None


@dataclass(frozen=True)
class Box:
    """Footprint rectangle in base_link (m), already padded."""

    x_min: float
    x_max: float
    y_min: float
    y_max: float

    def grown(self, by: float) -> 'Box':
        return Box(self.x_min - by, self.x_max + by, self.y_min - by, self.y_max + by)

    def radius(self) -> float:
        """Farthest corner from base_link."""
        return max(math.hypot(x, y) for x in (self.x_min, self.x_max) for y in (self.y_min, self.y_max))


def forbidden(code: int, allowed: frozenset[int]) -> bool:
    return code != NO_DATA and code not in allowed


def footprint_cells(grid: ZoneGrid, pose: Pose2, box: Box, keep=None) -> list[tuple[int, int]]:
    """Every cell (inside or outside the grid) whose square overlaps the footprint at ``pose``, by row, then column.
    With ``keep``, only the cells (ix, iy) for which it is true (tested first, it is cheaper)."""
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    corners = [(pose.x + c * x - s * y, pose.y + s * x + c * y)
               for x in (box.x_min, box.x_max) for y in (box.y_min, box.y_max)]
    r = grid.resolution
    x0 = min(p[0] for p in corners) - grid.origin_x
    x1 = max(p[0] for p in corners) - grid.origin_x
    y0 = min(p[1] for p in corners) - grid.origin_y
    y1 = max(p[1] for p in corners) - grid.origin_y
    half = 0.5 * r * (abs(c) + abs(s))  # half the extent of a cell's square along either footprint axis
    out = []
    for iy in range(math.floor(y0 / r), math.ceil(y1 / r)):
        for ix in range(math.floor(x0 / r), math.ceil(x1 / r)):
            if keep is not None and not keep(ix, iy):
                continue
            # Separating axes: the grid's axes are covered by the bounding box, these are the footprint's.
            dx = grid.origin_x + (ix + 0.5) * r - pose.x
            dy = grid.origin_y + (iy + 0.5) * r - pose.y
            u = c * dx + s * dy
            v = -s * dx + c * dy
            if u - half < box.x_max - _EPS and u + half > box.x_min + _EPS and \
                    v - half < box.y_max - _EPS and v + half > box.y_min + _EPS:
                out.append((ix, iy))
    return out


# ---- the step check ------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class StepConflict:
    x: float  # m, map: the centre of the first forbidden cell
    y: float
    code: int
    s: float  # m along the step where the footprint first touches it


def sample_step(poses: list[Pose2], radius: float, spacing: float = SAMPLE_STEP) -> list[tuple[float, Pose2]]:
    """(arc length, pose) along the step's polyline, so that no point within ``radius`` of base_link moves farther than
    ``spacing`` between two samples (translation plus rotation). Starts at the first pose, ends at the last."""
    out = [(0.0, poses[0])]
    s = 0.0
    for a, b in zip(poses, poses[1:], strict=False):
        length = math.hypot(b.x - a.x, b.y - a.y)
        turn = math.remainder(b.yaw - a.yaw, 2.0 * math.pi)
        n = max(1, math.ceil((length + abs(turn) * radius) / spacing - 1e-9))
        for k in range(1, n + 1):
            t = k / n
            out.append((s + t * length, Pose2(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.yaw + t * turn)))
        s += length
    return out


def step_conflict(grid: ZoneGrid | None, poses: list[Pose2], box: Box, allowed: frozenset[int],
                  spacing: float = SAMPLE_STEP, escape_band: float = 0.0) -> StepConflict | None:
    """The first forbidden zone cell the footprint ``box`` touches while it drives the step ``poses``, or None.

    The footprint is sampled every ``spacing`` (see :func:`sample_step`) and grown by ``spacing / 2``, so the swept
    area between two samples is covered. If the footprint already touches forbidden cells at the step's first pose
    (the robot is there), the forbidden cells under it grown by ``escape_band`` (m) are exempt, so the robot can leave
    a forbidden zone it stands in, also along a border it lies over (the planner's start escape exempts the same
    cells: keep the band equal to its start_escape.band). Outside the grid there is no data.
    """
    if grid is None or len(poses) < 2:
        return None
    swept = box.grown(0.5 * spacing)
    def bad(ix, iy):
        return forbidden(grid.code(ix, iy), allowed)

    exempt = set(footprint_cells(grid, poses[0], swept, bad))
    if exempt and escape_band > 0.0:
        exempt = set(footprint_cells(grid, poses[0], swept.grown(escape_band), bad))
    for s, pose in sample_step(poses, swept.radius(), spacing)[1:]:
        for ix, iy in footprint_cells(grid, pose, swept, lambda ix, iy: bad(ix, iy) and (ix, iy) not in exempt):
            x, y = grid.center(ix, iy)
            return StepConflict(x, y, grid.code(ix, iy), s)
    return None


# ---- goal snapping -------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Snap:
    pose: Pose2 | None  # the goal to drive to; None: rejected (no allowed cell within the radius)
    grid: str  # 'fine', 'coarse' or '' (no zone data at the goal)
    moved: bool = False
    code: int = NO_DATA  # zone code at the requested goal
    distance: float = 0.0  # m the goal was moved


def _fits(grid: ZoneGrid, ix: int, iy: int, offsets: list[tuple[int, int]], allowed: frozenset[int]) -> bool:
    return not any(forbidden(grid.code(ix + dx, iy + dy), allowed) for dx, dy in offsets)


def snap_goal(layer: ZoneLayer, goal: Pose2, box: Box, allowed: frozenset[int], radius: float) -> Snap:
    """Keeps a goal whose footprint ``box`` (at the goal's heading) touches no forbidden cell, else moves it to the
    nearest cell centre whose code is allowed and where the footprint fits, within ``radius`` (m). The heading stays.

    The search runs on the fine window if it contains the goal, else on the coarse map. A goal in a "no data" cell, or
    outside both grids, is kept: the planner decides. Nearest is by the cell offset from the goal's cell (exact
    integers), ties by row offset, then column offset, both ascending.
    """
    grid, name = None, ''
    if layer.fine is not None and layer.fine.contains(goal.x, goal.y):
        grid, name = layer.fine, 'fine'
    elif layer.coarse is not None and layer.coarse.contains(goal.x, goal.y):
        grid, name = layer.coarse, 'coarse'
    if grid is None:
        return Snap(goal, '')
    gx, gy = grid.cell(goal.x, goal.y)
    code = grid.code(gx, gy)
    if code == NO_DATA:
        return Snap(goal, name, code=code)
    if code in allowed and not footprint_cells(grid, goal, box, lambda ix, iy: forbidden(grid.code(ix, iy), allowed)):
        return Snap(goal, name, code=code)
    # The footprint's cells relative to a cell centre are the same for every candidate (same heading).
    cx, cy = grid.center(0, 0)
    offsets = footprint_cells(grid, Pose2(cx, cy, goal.yaw), box)
    reach = int(math.floor(radius / grid.resolution + 1e-9))
    candidates = sorted((dx * dx + dy * dy, dy, dx) for dy in range(-reach, reach + 1)
                        for dx in range(-reach, reach + 1) if dx * dx + dy * dy <= reach * reach)
    for _, dy, dx in candidates:
        ix, iy = gx + dx, gy + dy
        if grid.code(ix, iy) in allowed and _fits(grid, ix, iy, offsets, allowed):
            x, y = grid.center(ix, iy)
            return Snap(Pose2(x, y, goal.yaw), name, True, code, math.hypot(x - goal.x, y - goal.y))
    return Snap(None, name, code=code)
