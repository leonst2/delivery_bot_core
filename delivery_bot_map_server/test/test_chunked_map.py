"""Chunked static map (delivery_bot_core#73): index, active set, hysteresis, window and corner fill."""

from pathlib import Path

import numpy as np
import pytest
import yaml

from delivery_bot_map_server.chunked_map import chunk_name, ChunkedMap, ChunkTracker, is_chunked, load_index, ZONES
from delivery_bot_map_server.map_data import downsample, MapData, save_map

MAPS = Path(__file__).resolve().parent.parent / 'maps'
# The sim's Augsburg maps: folder, chunk grid (rows, cols) and spawn points of the scene (map frame) that lie on
# sidewalk.
# augsburg_koe is a newer snapshot of the augsburg section; augsburg_large is the 1.5 x 1.1 km area with its own origin;
# augsburg_oldtown is the old town as a polygon area (821 of 36 x 40 chunks).
SECTION_SPAWNS = ((-105.5, 54.5), (-212.5, 101.5), (194.5, -41.5))  # CitySim Spawn_Centre, Spawn_West, Spawn_East
AUGSBURG_MAPS = [
    pytest.param(MAPS / 'augsburg', 6, 14, SECTION_SPAWNS, id='augsburg'),
    pytest.param(MAPS / 'augsburg_koe', 6, 14, SECTION_SPAWNS, id='augsburg_koe'),
    # Augsburg_largeSim Spawn_North, Spawn_NorthWest, Spawn_SouthWest
    pytest.param(MAPS / 'augsburg_large', 24, 30, ((-20.125, 369.375), (-484.875, 284.625), (-529.875, -179.375)),
                 id='augsburg_large'),
    # augsburg_oldtown: a polygon area, so only the chunks wholly inside the polygon have files.
    # Augsburg_oldtownSim Spawn_Centre, Spawn_FarWest, Spawn_NorthEast
    pytest.param(MAPS / 'augsburg_oldtown', 36, 40, ((179.80, -282.43), (-786.0, 518.0), (470.0, 368.0)),
                 id='augsburg_oldtown'),
]

# A 3 x 4 chunk test map: chunks 4 x 4 cells at 0.5 m (2 m), coarse 1 m (factor 2).
ROWS, COLS, N, RES, COARSE_RES, ORIGIN = 3, 4, 4, 0.5, 1.0, (-3.0, -1.0)


def value(row, col):
    """Each chunk is filled with a value that identifies it: occupied if (row + col) is odd, else free."""
    return 100 if (row + col) % 2 else 0


def zone(row, col):
    """The zone code of a test chunk: sidewalk (3) where the chunk is free, street (2) where it is occupied."""
    return 2 if (row + col) % 2 else 3


def write_map(directory, missing=(), coarse_shape=None, zones=False, zones_missing=()):
    """The test map; with ``zones`` also its zone layer, without the chunks in ``zones_missing``."""
    directory.mkdir(parents=True, exist_ok=True)
    (directory / 'chunks').mkdir(exist_ok=True)
    names = []
    full = np.full((ROWS * N, COLS * N), -1, dtype=np.int8)
    for r in range(ROWS):
        for c in range(COLS):
            if (r, c) in missing:
                continue
            cells = np.full((N, N), value(r, c), dtype=np.int8)
            cells[0, 0] = -1 if value(r, c) == 0 else 100  # an unknown cell in the free chunks
            full[r * N:(r + 1) * N, c * N:(c + 1) * N] = cells
            origin = (ORIGIN[0] + c * N * RES, ORIGIN[1] + r * N * RES, 0.0)
            save_map(MapData(cells, RES, origin), directory / 'chunks' / f'{chunk_name(r, c)}.yaml')
            names.append(chunk_name(r, c))
    coarse = downsample(MapData(full, RES, (*ORIGIN, 0.0)), int(COARSE_RES / RES))
    if coarse_shape is not None:
        coarse = MapData(np.zeros(coarse_shape, dtype=np.int8), COARSE_RES, (*ORIGIN, 0.0))
    save_map(coarse, directory / 'coarse.yaml')
    if zones:
        (directory / ZONES / 'chunks').mkdir(parents=True, exist_ok=True)
        coarse_zones = np.zeros((ROWS * N // 2, COLS * N // 2), dtype=np.int8)
        for r in range(ROWS):
            for c in range(COLS):
                coarse_zones[r * N // 2:(r + 1) * N // 2, c * N // 2:(c + 1) * N // 2] = zone(r, c)
                if (r, c) in missing or (r, c) in zones_missing:
                    continue
                cells = np.full((N, N), zone(r, c), dtype=np.int8)
                cells[N - 1, N - 1] = 4  # a crosswalk cell in every chunk
                origin = (ORIGIN[0] + c * N * RES, ORIGIN[1] + r * N * RES, 0.0)
                chunk = directory / ZONES / 'chunks' / f'{chunk_name(r, c)}.yaml'
                save_map(MapData(cells, RES, origin, raw=True), chunk)
        save_map(MapData(coarse_zones, COARSE_RES, (*ORIGIN, 0.0), raw=True), directory / ZONES / 'coarse.yaml')
    index = {
        'format': 'chunked', 'resolution': RES, 'chunk_size': N * RES, 'rows': ROWS, 'cols': COLS,
        'origin': [*ORIGIN, 0.0], 'chunks': 'chunks', 'chunk_files': sorted(names), 'coarse': 'coarse.yaml',
        'coarse_resolution': COARSE_RES, 'layers': [ZONES] if zones else [], 'negate': 0, 'occupied_thresh': 0.65,
        'free_thresh': 0.1,
    }
    (directory / 'map.yaml').write_text(yaml.safe_dump(index, sort_keys=False), encoding='utf-8')
    return directory / 'map.yaml', full


def test_is_chunked_tells_the_formats_apart(tmp_path):
    path, _ = write_map(tmp_path / 'chunked')
    save_map(MapData(np.zeros((2, 2), dtype=np.int8), 0.1, (0, 0, 0)), tmp_path / 'single.yaml')
    assert is_chunked(path)
    assert is_chunked(path.parent)
    assert not is_chunked(tmp_path / 'single.yaml')
    assert not is_chunked(tmp_path / 'missing.yaml')


def test_index_reads_the_geometry(tmp_path):
    path, _ = write_map(tmp_path)
    index = load_index(path)
    assert (index.rows, index.cols, index.cells_per_chunk) == (ROWS, COLS, N)
    assert index.chunk_of(-3.0, -1.0) == (0, 0)
    assert index.chunk_of(-1.01, 0.99) == (0, 0)
    assert index.chunk_of(-1.0, 1.0) == (1, 1)
    assert index.chunk_of(-3.5, -1.5) == (-1, -1)
    assert index.chunk_origin(2, 3) == (3.0, 3.0)


@pytest.mark.parametrize('change, message', [
    ({'chunk_size': 1.75}, 'whole number'),
    ({'origin': [0, 0, 0.3]}, 'rotated'),
    ({'chunk_files': ['r09_c00']}, 'outside'),
    ({'rows': 0}, 'positive'),
    ({'layers': 'zones'}, 'list of names'),
    ({'layers': ['../zones']}, 'folder names'),
    ({'layers': [ZONES, ZONES]}, 'distinct'),
])
def test_index_rejects_bad_metadata(tmp_path, change, message):
    path, _ = write_map(tmp_path)
    metadata = yaml.safe_load(path.read_text())
    metadata.update(change)
    path.write_text(yaml.safe_dump(metadata))
    with pytest.raises(ValueError, match=message):
        load_index(path)


def test_coarse_map_must_cover_the_grid(tmp_path):
    path, _ = write_map(tmp_path, coarse_shape=(5, 8))
    with pytest.raises(ValueError, match='coarse map is 8 x 5'):
        ChunkedMap(path)


def test_active_set_is_the_chunk_and_its_edge_neighbours(tmp_path):
    chunked = ChunkedMap(write_map(tmp_path)[0])
    assert chunked.active_set((1, 1)) == [(0, 1), (1, 0), (1, 1), (1, 2), (2, 1)]
    assert chunked.active_set((0, 0)) == [(0, 0), (0, 1), (1, 0)]  # clipped to the grid


def test_chunks_are_loaded_on_entry_and_dropped_on_exit(tmp_path):
    chunked = ChunkedMap(write_map(tmp_path)[0])
    assert chunked.loaded == []
    assert chunked.activate((1, 1)) == ([(0, 1), (1, 0), (1, 1), (1, 2), (2, 1)], [])
    loaded, dropped = chunked.activate((1, 2))
    assert loaded == [(0, 2), (1, 3), (2, 2)]
    assert dropped == [(0, 1), (1, 0), (2, 1)]
    assert chunked.loaded == [(0, 2), (1, 1), (1, 2), (1, 3), (2, 2)]


def test_window_has_fine_edge_chunks_and_coarse_corners(tmp_path):
    path, full = write_map(tmp_path)
    chunked = ChunkedMap(path)
    chunked.activate((1, 1))
    window = chunked.window((1, 1))
    assert window.cells.shape == (3 * N, 3 * N)
    assert window.resolution == RES
    assert window.origin == (-3.0, -1.0, 0.0)
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            block = window.cells[(dr + 1) * N:(dr + 2) * N, (dc + 1) * N:(dc + 2) * N]
            r, c = 1 + dr, 1 + dc
            if abs(dr) + abs(dc) <= 1:  # fine, exactly the chunk
                assert (block == full[r * N:(r + 1) * N, c * N:(c + 1) * N]).all()
            else:  # coarse, upsampled: one value per 2 x 2 fine cells
                expected = np.repeat(np.repeat(chunked.coarse.cells[r * 2:(r + 1) * 2, c * 2:(c + 1) * 2], 2, 0), 2, 1)
                assert (block == expected).all()
    # The free corner chunk (0, 0) has an unknown fine cell: its coarse block is unknown there, the rest free.
    assert window.cells[0, 0] == -1
    assert window.cells[N - 1, N - 1] == 0


def test_window_outside_the_grid_and_missing_chunks_are_unknown(tmp_path):
    path, _ = write_map(tmp_path, missing={(0, 1)})
    chunked = ChunkedMap(path)
    chunked.activate((0, 0))
    window = chunked.window((0, 0))
    assert window.origin == (-5.0, -3.0, 0.0)
    assert (window.cells[:N, :] == -1).all()  # row -1: outside
    assert (window.cells[:, :N] == -1).all()  # col -1: outside
    assert (window.cells[N:2 * N, 2 * N:] == -1).all()  # chunk (0, 1) has no file
    assert (window.cells[N:2 * N, N:2 * N] == 0).sum() == N * N - 1  # chunk (0, 0), fine


def test_window_needs_the_active_chunks(tmp_path):
    chunked = ChunkedMap(write_map(tmp_path)[0])
    with pytest.raises(ValueError, match='not loaded'):
        chunked.window((1, 1))


def test_tracker_switches_only_past_the_hysteresis(tmp_path):
    index = load_index(write_map(tmp_path)[0])  # chunks 2 m; (1, 1) covers x [-1, 1), y [1, 3)
    tracker = ChunkTracker(index, hysteresis=0.4)
    assert tracker.update(0.0, 2.0) == (1, 1)
    assert tracker.update(0.0, 2.0) is None
    assert tracker.update(1.3, 2.0) is None  # past the east border by 0.3 m
    assert tracker.update(1.5, 2.0) == (1, 2)
    assert tracker.update(0.7, 2.0) is None  # back west, 0.3 m: stays
    assert tracker.update(0.5, 2.0) == (1, 1)
    assert tracker.update(1.5, 3.5) == (2, 2)  # diagonal jump: straight to the robot's chunk
    assert tracker.update(float('nan'), 0.0) is None
    with pytest.raises(ValueError):
        ChunkTracker(index, hysteresis=1.0)


def test_tracker_is_deterministic(tmp_path):
    index = load_index(write_map(tmp_path)[0])
    track = [(x * 0.13 - 2.5, 0.07 * x - 0.5) for x in range(60)]
    runs = []
    for _ in range(2):
        tracker = ChunkTracker(index, hysteresis=0.4)
        runs.append([tracker.update(x, y) for x, y in track])
    assert runs[0] == runs[1]


@pytest.mark.parametrize('folder, rows, cols, spawns', AUGSBURG_MAPS)
def test_augsburg_map_is_consistent(folder, rows, cols, spawns):
    if not (folder / 'map.yaml').exists():
        pytest.skip(f'maps/{folder.name} not present')
    chunked = ChunkedMap(folder)
    index = chunked.index
    assert (index.rows, index.cols, index.cells_per_chunk, chunked.factor) == (rows, cols, 1000, 5)
    assert chunked.coarse.cells.shape == (rows * 200, cols * 200)
    centre = index.chunk_of(0.0, 0.0)
    chunked.activate(centre)
    window = chunked.window(centre)
    assert window.cells.shape == (3000, 3000)
    # Every fine chunk agrees with the coarse map under the downsample rule.
    for row, col in chunked.loaded:
        cells = window.cells[(row - centre[0] + 1) * 1000:(row - centre[0] + 2) * 1000,
                             (col - centre[1] + 1) * 1000:(col - centre[1] + 2) * 1000]
        coarse = downsample(MapData(cells, 0.05, (0, 0, 0)), 5).cells
        assert (coarse == chunked.coarse.cells[row * 200:(row + 1) * 200, col * 200:(col + 1) * 200]).all()



@pytest.mark.parametrize('folder, rows, cols, spawns', AUGSBURG_MAPS)
def test_augsburg_zone_layer_matches_the_map(folder, rows, cols, spawns):
    """The sim's zone export (delivery_bot_sim#108): same grid, and the scene's spawn points lie on sidewalk."""
    if not (folder / 'map.yaml').exists():
        pytest.skip(f'maps/{folder.name} not present')
    chunked, zones = ChunkedMap(folder), ChunkedMap(folder, ZONES)
    assert chunked.index.layers == (ZONES,)
    assert zones.coarse.cells.shape == chunked.coarse.cells.shape
    sidewalk = 3
    for x, y in spawns:
        centre = zones.index.chunk_of(x, y)
        zones.activate(centre)
        window = zones.window(centre)
        col = int((x - window.origin[0]) / window.resolution)
        row = int((y - window.origin[1]) / window.resolution)
        assert window.cells[row, col] == sidewalk, (x, y)

def test_index_lists_the_layers(tmp_path):
    assert load_index(write_map(tmp_path / 'plain')[0]).layers == ()
    assert load_index(write_map(tmp_path / 'zoned', zones=True)[0]).layers == (ZONES,)
    path, _ = write_map(tmp_path / 'old')
    metadata = yaml.safe_load(path.read_text())
    del metadata['layers']  # an index from before the layers: none
    path.write_text(yaml.safe_dump(metadata))
    assert load_index(path).layers == ()


def test_zone_layer_window_matches_the_map_window(tmp_path):
    """delivery_bot_sim#108: the zone window has the map window's geometry, raw codes, coarse corners, 0 outside."""
    path, _ = write_map(tmp_path, missing={(0, 1)}, zones=True, zones_missing={(1, 0)})
    chunked, zones = ChunkedMap(path), ChunkedMap(path, ZONES)
    assert zones.coarse.raw and zones.factor == chunked.factor
    for centre in ((1, 1), (0, 0)):
        chunked.activate(centre)
        zones.activate(centre)
        window, zone_window = chunked.window(centre), zones.window(centre)
        assert zone_window.raw
        assert zone_window.cells.shape == window.cells.shape
        assert (zone_window.origin, zone_window.resolution) == (window.origin, window.resolution)
    window = zone_window.cells  # centre (0, 0)
    assert (window[:N, :] == 0).all()  # row -1: outside the grid
    assert (window[:, :N] == 0).all()  # col -1: outside the grid
    assert (window[N:2 * N, N:2 * N] == zone(0, 0)).sum() == N * N - 1  # fine chunk (0, 0)
    assert window[2 * N - 1, 2 * N - 1] == 4  # its crosswalk cell
    assert (window[N:2 * N, 2 * N:3 * N] == 0).all()  # chunk (0, 1): no map chunk, no zone chunk
    assert (window[2 * N:3 * N, N:2 * N] == 0).all()  # chunk (1, 0): no zone chunk
    assert (window[2 * N:, 2 * N:] == zone(1, 1)).all()  # corner (1, 1): coarse zones, upsampled


def test_zone_layer_must_exist_and_be_raw(tmp_path):
    path, _ = write_map(tmp_path / 'plain')
    with pytest.raises(ValueError, match='no layer'):
        ChunkedMap(path, ZONES)
    path, _ = write_map(tmp_path / 'zoned', zones=True)
    chunk = path.parent / ZONES / 'chunks' / f'{chunk_name(1, 1)}.yaml'
    save_map(MapData(np.zeros((N, N), dtype=np.int8), RES, (-1.0, 1.0, 0.0)), chunk)  # an occupancy map
    zones = ChunkedMap(path, ZONES)
    with pytest.raises(ValueError, match='raw'):
        zones.activate((1, 1))
