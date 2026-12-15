"""ROS-independent chunked static map (delivery_bot_core#73).

A chunked map is an index ``map.yaml`` with ``format: chunked``, square chunks of the fine grid in ``chunks/`` and a
coarse map of the whole area (exported by delivery_bot_sim, Tools > City > Export Occupancy Map). Only the robot's
chunk and its 4 edge neighbours are loaded at the fine resolution. The published window is the 3 x 3 chunk box
around the robot's chunk; its 4 diagonal corners come from the coarse map, upsampled, so nothing near the robot is
unknown only because it isn't loaded.

Chunk (row, col) covers x in [origin_x + col * size, + size), y in [origin_y + row * size, + size); row 0 is south,
col 0 west. Chunks outside the grid, or without a file (no ground in them), are unknown.
"""

from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np
import yaml

from delivery_bot_map_server.map_data import load_map, MapData

FORMAT = 'chunked'
_TOLERANCE = 1e-6


def chunk_name(row, col):
    return f'r{row:02d}_c{col:02d}'


def is_chunked(path):
    """True if ``path`` (a YAML file or its directory) is a chunked map index."""
    path = Path(path)
    if path.is_dir():
        path /= 'map.yaml'
    try:
        metadata = yaml.safe_load(path.read_text(encoding='utf-8'))
    except (OSError, yaml.YAMLError):
        return False
    return isinstance(metadata, dict) and metadata.get('format') == FORMAT


def _whole(value, name):
    rounded = round(value)
    if rounded <= 0 or abs(value - rounded) > _TOLERANCE:
        raise ValueError(f'{name} must be a positive whole number, got {value}')
    return int(rounded)


@dataclass(frozen=True)
class ChunkedIndex:
    resolution: float
    chunk_size: float
    rows: int
    cols: int
    origin: tuple[float, float]
    chunk_dir: Path
    chunk_files: frozenset
    coarse_path: Path

    @property
    def cells_per_chunk(self):
        return _whole(self.chunk_size / self.resolution, 'chunk_size / resolution')

    def contains(self, row, col):
        return 0 <= row < self.rows and 0 <= col < self.cols

    def chunk_of(self, x, y):
        """(row, col) of the chunk containing (x, y); may lie outside the grid."""
        return (math.floor((y - self.origin[1]) / self.chunk_size),
                math.floor((x - self.origin[0]) / self.chunk_size))

    def chunk_origin(self, row, col):
        return (self.origin[0] + col * self.chunk_size, self.origin[1] + row * self.chunk_size)


def load_index(path):
    path = Path(path)
    if path.is_dir():
        path /= 'map.yaml'
    try:
        metadata = yaml.safe_load(path.read_text(encoding='utf-8'))
    except yaml.YAMLError as exc:
        raise ValueError(f'invalid YAML: {exc}') from exc
    if not isinstance(metadata, dict) or metadata.get('format') != FORMAT:
        raise ValueError(f'{path} is not a chunked map index')
    try:
        resolution = float(metadata['resolution'])
        chunk_size = float(metadata['chunk_size'])
        rows, cols = int(metadata['rows']), int(metadata['cols'])
        origin = tuple(float(v) for v in metadata['origin'])
        chunks = str(metadata['chunks'])
        files = [str(name) for name in metadata['chunk_files']]
        coarse = str(metadata['coarse'])
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f'invalid or missing chunked map metadata: {exc}') from exc
    if not (math.isfinite(resolution) and resolution > 0 and math.isfinite(chunk_size) and chunk_size > 0):
        raise ValueError('resolution and chunk_size must be positive and finite')
    if rows <= 0 or cols <= 0:
        raise ValueError('rows and cols must be positive')
    if len(origin) != 3 or not all(math.isfinite(v) for v in origin):
        raise ValueError('origin must contain three finite numbers')
    if abs(origin[2]) > _TOLERANCE:
        raise ValueError('a chunked map must not be rotated (origin yaw 0)')
    valid = {chunk_name(r, c) for r in range(rows) for c in range(cols)}
    unknown = sorted(set(files) - valid)
    if unknown:
        raise ValueError(f'chunk_files outside the {rows} x {cols} grid: {", ".join(unknown[:3])}')
    index = ChunkedIndex(resolution, chunk_size, rows, cols, origin[:2], path.parent / chunks,
                         frozenset(files), path.parent / coarse)
    index.cells_per_chunk  # noqa: B018 - validates chunk_size / resolution
    return index


class ChunkedMap:
    """The index, the coarse map and the fine chunks loaded so far."""

    def __init__(self, path):
        self.index = load_index(path)
        self.coarse = load_map(self.index.coarse_path)
        index = self.index
        if abs(self.coarse.origin[0] - index.origin[0]) > _TOLERANCE \
                or abs(self.coarse.origin[1] - index.origin[1]) > _TOLERANCE \
                or abs(self.coarse.origin[2]) > _TOLERANCE:
            raise ValueError('the coarse map origin must equal the index origin')
        self.factor = _whole(self.coarse.resolution / index.resolution, 'coarse resolution / resolution')
        coarse_per_chunk = _whole(index.chunk_size / self.coarse.resolution, 'chunk_size / coarse resolution')
        if self.coarse.cells.shape != (index.rows * coarse_per_chunk, index.cols * coarse_per_chunk):
            raise ValueError(f'coarse map is {self.coarse.cells.shape[1]} x {self.coarse.cells.shape[0]} cells, '
                             f'expected {index.cols * coarse_per_chunk} x {index.rows * coarse_per_chunk}')
        self._coarse_per_chunk = coarse_per_chunk
        self._loaded = {}  # (row, col) -> int8 cells of the chunk, or None (no file: unknown)

    @property
    def loaded(self):
        """The chunks currently held at the fine resolution, sorted."""
        return sorted(self._loaded)

    def active_set(self, centre):
        """The chunk ``centre`` and its 4 edge neighbours that lie in the grid, sorted."""
        row, col = centre
        candidates = [(row, col), (row - 1, col), (row + 1, col), (row, col - 1), (row, col + 1)]
        return sorted(rc for rc in candidates if self.index.contains(*rc))

    def activate(self, centre):
        """Loads the chunks of the active set that aren't loaded and drops the others. Returns (loaded, dropped)."""
        wanted = set(self.active_set(centre))
        dropped = sorted(set(self._loaded) - wanted)
        for rc in dropped:
            del self._loaded[rc]
        added = sorted(wanted - set(self._loaded))
        for rc in added:
            self._loaded[rc] = self._read_chunk(*rc)
        return added, dropped

    def _read_chunk(self, row, col):
        name = chunk_name(row, col)
        if name not in self.index.chunk_files:
            return None
        grid = load_map(self.index.chunk_dir / f'{name}.yaml')
        n = self.index.cells_per_chunk
        x, y = self.index.chunk_origin(row, col)
        if grid.cells.shape != (n, n):
            raise ValueError(f'chunk {name} is {grid.cells.shape[1]} x {grid.cells.shape[0]} cells, expected {n} x {n}')
        if abs(grid.resolution - self.index.resolution) > _TOLERANCE:
            raise ValueError(f'chunk {name} has resolution {grid.resolution}, expected {self.index.resolution}')
        if abs(grid.origin[0] - x) > _TOLERANCE or abs(grid.origin[1] - y) > _TOLERANCE \
                or abs(grid.origin[2]) > _TOLERANCE:
            raise ValueError(f'chunk {name} has origin {grid.origin[:2]}, expected ({x}, {y})')
        return grid.cells

    def _coarse_block(self, row, col):
        if not self.index.contains(row, col):
            return None
        k = self._coarse_per_chunk
        block = self.coarse.cells[row * k:(row + 1) * k, col * k:(col + 1) * k]
        return np.repeat(np.repeat(block, self.factor, axis=0), self.factor, axis=1)

    def window(self, centre):
        """The 3 x 3 chunk window around ``centre`` at the fine resolution. Call ``activate(centre)`` first."""
        row, col = centre
        n = self.index.cells_per_chunk
        cells = np.full((3 * n, 3 * n), -1, dtype=np.int8)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                rc = (row + dr, col + dc)
                if abs(dr) + abs(dc) <= 1:
                    if rc not in self._loaded and self.index.contains(*rc):
                        raise ValueError(f'chunk {chunk_name(*rc)} is not loaded')
                    block = self._loaded.get(rc)
                else:
                    block = self._coarse_block(*rc)
                if block is not None:
                    cells[(dr + 1) * n:(dr + 2) * n, (dc + 1) * n:(dc + 2) * n] = block
        x, y = self.index.chunk_origin(row - 1, col - 1)
        return MapData(cells, self.index.resolution, (x, y, 0.0))


class ChunkTracker:
    """Which chunk the window is centred on. It switches only once the robot is ``hysteresis`` m past a border."""

    def __init__(self, index, hysteresis=1.0):
        if not (math.isfinite(hysteresis) and 0 <= hysteresis < index.chunk_size / 2):
            raise ValueError('hysteresis must be in [0, chunk_size / 2)')
        self._index = index
        self._hysteresis = hysteresis
        self.centre = None

    def update(self, x, y):
        """Returns the new centre chunk if the window has to move to (x, y), else None."""
        if not (math.isfinite(x) and math.isfinite(y)):
            return None
        target = self._index.chunk_of(x, y)
        if self.centre is None:
            self.centre = target
            return target
        if target == self.centre:
            return None
        left, bottom = self._index.chunk_origin(*self.centre)
        size, margin = self._index.chunk_size, self._hysteresis
        inside = (left - margin <= x < left + size + margin) and (bottom - margin <= y < bottom + size + margin)
        if inside:
            return None
        self.centre = target
        return target
