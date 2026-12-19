"""ROS-independent map reader, writer and grid operations."""

from dataclasses import dataclass
import math
from pathlib import Path
import struct
import zlib

import numpy as np
import yaml


@dataclass
class MapData:
    """Cells are int8, indexed [y, x], starting at the lower-left map corner.

    An occupancy map (``raw`` False) holds -1 (unknown), 0 (free) and 100 (occupied). A raw map (YAML ``mode: raw``,
    for example the zone layer of a chunked map) holds the PGM pixel values as they are, 0 ... 100.
    """

    cells: np.ndarray
    resolution: float
    origin: tuple[float, float, float]
    raw: bool = False

    def validate(self):
        if not isinstance(self.cells, np.ndarray) or self.cells.ndim != 2 or not self.cells.size:
            raise ValueError('grid must have two non-empty dimensions')
        if self.raw:
            if self.cells.dtype.kind not in 'iu' or self.cells.min() < 0 or self.cells.max() > 100:
                raise ValueError('raw grid values must be 0 ... 100')
        elif self.cells.dtype.kind not in 'iu' or not np.isin(self.cells, (-1, 0, 100)).all():
            raise ValueError('grid values must be -1, 0 or 100')
        if not math.isfinite(self.resolution) or self.resolution <= 0:
            raise ValueError('resolution must be positive and finite')
        if len(self.origin) != 3 or not all(math.isfinite(value) for value in self.origin):
            raise ValueError('origin must contain three finite numbers')


def _read_pgm(path):
    data = path.read_bytes()
    position = 0

    def token():
        nonlocal position
        while position < len(data):
            if data[position] in b' \t\r\n\v\f':
                position += 1
            elif data[position] == 35:
                end = data.find(b'\n', position)
                position = len(data) if end < 0 else end + 1
            else:
                break
        start = position
        while position < len(data) and data[position] not in b' \t\r\n\v\f#':
            position += 1
        if start == position:
            raise ValueError('truncated PGM header')
        return data[start:position]

    magic = token()
    try:
        width, height, maximum = int(token()), int(token()), int(token())
    except ValueError as exc:
        raise ValueError('invalid PGM dimensions or maximum') from exc
    if magic not in (b'P2', b'P5') or width <= 0 or height <= 0 or maximum != 255:
        raise ValueError('PGM must be P2 or P5 with positive dimensions and maxval 255')
    if magic == b'P5':
        if position >= len(data) or data[position] not in b' \t\r\n\v\f':
            raise ValueError('missing PGM raster separator')
        # A binary pixel may itself be whitespace or '#'; do not skip past the single separator.
        if (data[position:position + 2] == b'\r\n'
                and len(data) - position - 2 == width * height):
            position += 2
        else:
            position += 1
        raster = data[position:]
        if len(raster) != width * height:
            raise ValueError(f'PGM raster has {len(raster)} bytes, expected {width * height}')
        return np.frombuffer(raster, dtype=np.uint8).reshape((height, width))
    values = []
    for _ in range(width * height):
        try:
            value = int(token())
        except ValueError as exc:
            raise ValueError('invalid or truncated P2 raster') from exc
        if not 0 <= value <= maximum:
            raise ValueError('PGM pixel outside 0..255')
        values.append(value)
    while position < len(data) and data[position] in b' \t\r\n\v\f':
        position += 1
    if position < len(data) and data[position] != 35:
        raise ValueError('extra P2 pixel data')
    if position < len(data):
        try:
            token()
        except ValueError:
            pass
        else:
            raise ValueError('extra P2 pixel data')
    return np.asarray(values, dtype=np.uint8).reshape((height, width))


def load_map(path):
    path = Path(path)
    if path.is_dir():
        path /= 'map.yaml'
    try:
        metadata = yaml.safe_load(path.read_text(encoding='utf-8'))
    except yaml.YAMLError as exc:
        raise ValueError(f'invalid YAML: {exc}') from exc
    if not isinstance(metadata, dict):
        raise ValueError('map YAML must contain a mapping')
    mode = metadata.get('mode', 'trinary')
    if mode not in ('trinary', 'raw'):
        raise ValueError(f'mode must be trinary or raw, got {mode!r}')
    if mode == 'raw':
        return _load_raw(path, metadata)
    try:
        image = metadata['image']
        origin = tuple(float(v) for v in metadata['origin'])
        resolution = float(metadata['resolution'])
        occupied = float(metadata['occupied_thresh'])
        free = float(metadata['free_thresh'])
        negate = metadata['negate']
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f'invalid or missing map metadata: {exc}') from exc
    if not isinstance(image, str) or not image:
        raise ValueError('image must be a non-empty path')
    if isinstance(negate, bool) or negate not in (0, 1):
        raise ValueError('negate must be 0 or 1')
    if not (math.isfinite(free) and math.isfinite(occupied) and 0 <= free < occupied <= 1):
        raise ValueError('thresholds must satisfy 0 <= free_thresh < occupied_thresh <= 1')
    pixels = _read_pgm(path.parent / image)
    probability = (pixels if negate else 255 - pixels).astype(np.float64) / 255.0
    cells = np.full(pixels.shape, -1, dtype=np.int8)
    cells[probability < free] = 0
    cells[probability > occupied] = 100
    result = MapData(cells[::-1].copy(), resolution, origin)
    result.validate()
    return result


def _load_raw(path, metadata):
    """``mode: raw``: the cell value is the pixel value (ROS map_server convention); no thresholds, no negate."""
    try:
        image = metadata['image']
        origin = tuple(float(v) for v in metadata['origin'])
        resolution = float(metadata['resolution'])
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f'invalid or missing map metadata: {exc}') from exc
    if not isinstance(image, str) or not image:
        raise ValueError('image must be a non-empty path')
    pixels = _read_pgm(path.parent / image)
    if pixels.max() > 100:
        raise ValueError(f'raw map values must be 0 ... 100, found {int(pixels.max())}')
    result = MapData(pixels[::-1].astype(np.int8), resolution, origin, raw=True)
    result.validate()
    return result


def save_map(grid, path):
    grid.validate()
    path = Path(path)
    if path.suffix.lower() != '.yaml':
        raise ValueError('output must be a .yaml path')
    pgm = path.with_suffix('.pgm')
    if grid.raw:
        pgm.write_bytes(f'P5\n{grid.cells.shape[1]} {grid.cells.shape[0]}\n255\n'.encode('ascii')
                        + grid.cells[::-1].astype(np.uint8).tobytes())
        metadata = {'image': pgm.name, 'mode': 'raw', 'resolution': float(grid.resolution),
                    'origin': list(grid.origin)}
        path.write_text(yaml.safe_dump(metadata, sort_keys=False), encoding='utf-8')
        return
    image = np.full(grid.cells.shape, 205, dtype=np.uint8)
    image[grid.cells == 0] = 254
    image[grid.cells == 100] = 0
    pgm.write_bytes(f'P5\n{image.shape[1]} {image.shape[0]}\n255\n'.encode('ascii') + image[::-1].tobytes())
    metadata = {
        'image': pgm.name, 'resolution': float(grid.resolution), 'origin': list(grid.origin), 'negate': 0,
        'occupied_thresh': 0.65, 'free_thresh': 0.1,
    }
    path.write_text(yaml.safe_dump(metadata, sort_keys=False), encoding='utf-8')


def crop(grid, x, y, width, height):
    grid.validate()
    if (x < 0 or y < 0 or width <= 0 or height <= 0
            or x + width > grid.cells.shape[1] or y + height > grid.cells.shape[0]):
        raise ValueError('crop rectangle must be inside the map')
    ox, oy, yaw = grid.origin
    dx, dy = x * grid.resolution, y * grid.resolution
    origin = (ox + math.cos(yaw) * dx - math.sin(yaw) * dy,
              oy + math.sin(yaw) * dx + math.cos(yaw) * dy, yaw)
    return MapData(grid.cells[y:y + height, x:x + width].copy(), grid.resolution, origin, grid.raw)


def downsample(grid, factor):
    grid.validate()
    if grid.raw:
        raise ValueError('downsample needs an occupancy map, not a raw map')
    height, width = grid.cells.shape
    if factor < 1 or factor > max(height, width):
        raise ValueError('downsample factor must be between 1 and the largest map dimension')
    ys = np.arange(0, height, factor)
    xs = np.arange(0, width, factor)
    occupied = np.maximum.reduceat(np.maximum.reduceat(grid.cells, ys, axis=0), xs, axis=1) == 100
    unknown = np.minimum.reduceat(np.minimum.reduceat(grid.cells, ys, axis=0), xs, axis=1) == -1
    if height % factor:
        unknown[-1, :] = True
    if width % factor:
        unknown[:, -1] = True
    cells = np.where(occupied, 100, np.where(unknown, -1, 0)).astype(np.int8)
    return MapData(cells, grid.resolution * factor, grid.origin)


def diff(left, right):
    left.validate()
    right.validate()
    if (left.cells.shape != right.cells.shape
            or not math.isclose(left.resolution, right.resolution, rel_tol=0, abs_tol=1e-9)
            or any(not math.isclose(a, b, rel_tol=0, abs_tol=1e-9)
                   for a, b in zip(left.origin, right.origin, strict=True))):
        raise ValueError('maps must have identical dimensions, resolution and origin')
    return np.argwhere(left.cells != right.cells)


def render(grid, path, grid_spacing=20):
    grid.validate()
    if grid_spacing <= 0:
        raise ValueError('grid spacing must be positive')
    pixels = np.full((*grid.cells.shape, 3), 205, dtype=np.uint8)
    pixels[grid.cells == 0] = (254, 254, 254)
    pixels[grid.cells == 100] = (0, 0, 0)
    pixels[::grid_spacing, :, :] = (100, 150, 200)
    pixels[:, ::grid_spacing, :] = (100, 150, 200)
    ox, oy, yaw = grid.origin
    gx = int(math.floor((-math.cos(yaw) * ox - math.sin(yaw) * oy) / grid.resolution))
    gy = int(math.floor((math.sin(yaw) * ox - math.cos(yaw) * oy) / grid.resolution))
    height, width = grid.cells.shape
    if 0 <= gx < width and 0 <= gy < height:
        pixels[max(0, gy - 4):min(height, gy + 5), gx] = (255, 0, 0)
        pixels[gy, max(0, gx - 4):min(width, gx + 5)] = (255, 0, 0)
    pixels = pixels[::-1]
    raw = b''.join(b'\0' + row.tobytes() for row in pixels)

    def chunk(kind, payload):
        return struct.pack('>I', len(payload)) + kind + payload + struct.pack('>I', zlib.crc32(kind + payload))

    png = b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0))
    png += chunk(b'IDAT', zlib.compress(raw)) + chunk(b'IEND', b'')
    Path(path).write_bytes(png)
