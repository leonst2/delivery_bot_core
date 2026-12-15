import math
from pathlib import Path
import struct
import zlib

import numpy as np
import pytest

from delivery_bot_map_server import cli
from delivery_bot_map_server.map_data import crop, diff, downsample, load_map, MapData, render, save_map


def grid():
    return MapData(np.array([[0, -1, 100], [100, 0, -1], [0, 100, 0]], dtype=np.int8), 0.05, (1.0, -2.0, 0.5))


def test_round_trip_odd_grid_and_rotated_origin(tmp_path):
    original = grid()
    path = tmp_path / 'map.yaml'
    save_map(original, path)
    loaded = load_map(path)
    np.testing.assert_array_equal(loaded.cells, original.cells)
    assert loaded.origin == original.origin
    assert loaded.resolution == original.resolution
    assert (tmp_path / 'map.pgm').read_bytes().startswith(b'P5\n3 3\n255\n')


def test_p2_comments_and_negation(tmp_path):
    (tmp_path / 'map.yaml').write_text(
        'image: map.pgm\nresolution: 0.1\norigin: [1, 2, 1.2]\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.1\nnegate: 1\n', encoding='utf-8')
    (tmp_path / 'map.pgm').write_bytes(b'P2\n# dimensions\n3 1\n255\n0 255 # comment\n50\n')
    np.testing.assert_array_equal(load_map(tmp_path).cells, [[0, 100, -1]])


def test_binary_raster_may_start_with_whitespace_or_comment_byte(tmp_path):
    (tmp_path / 'map.yaml').write_text(
        'image: map.pgm\nresolution: 0.1\norigin: [0, 0, 0]\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.1\nnegate: 0\n', encoding='utf-8')
    for first in (10, 32, 35):
        (tmp_path / 'map.pgm').write_bytes(b'P5\n2 1\n255\n' + bytes([first, 254]))
        np.testing.assert_array_equal(load_map(tmp_path).cells, [[100, 0]])


@pytest.mark.parametrize('bad', [
    b'P5\n3 2\n255\n\x00',
    b'P5\n3 2\n256\n' + bytes(6),
    b'P2\n2 1\n255\n0 256',
    b'P2\n2 1\n255\n0 254 100',
    b'P5\n0 1\n255\n',
])
def test_invalid_pgm_is_rejected(tmp_path, bad):
    save_map(grid(), tmp_path / 'map.yaml')
    (tmp_path / 'map.pgm').write_bytes(bad)
    with pytest.raises(ValueError):
        load_map(tmp_path / 'map.yaml')


@pytest.mark.parametrize('value', ['[0, 0]', '[0, 0, .nan]', '[0, 0, 1, 2]'])
def test_invalid_origin_rejected(tmp_path, value):
    save_map(grid(), tmp_path / 'map.yaml')
    path = tmp_path / 'map.yaml'
    text = path.read_text(encoding='utf-8')
    # Replace the block-style origin written by safe_dump.
    start = text.index('origin:')
    end = text.index('negate:')
    path.write_text(text[:start] + f'origin: {value}\n' + text[end:], encoding='utf-8')
    with pytest.raises(ValueError):
        load_map(path)


def test_invalid_grid_values_rejected():
    g = grid()
    g.cells[0, 0] = 50
    with pytest.raises(ValueError, match='grid values'):
        g.validate()


def test_crop_rotates_origin_and_downsample_handles_partial_blocks():
    g = grid()
    cut = crop(g, 1, 1, 2, 2)
    np.testing.assert_array_equal(cut.cells, [[0, -1], [100, 0]])
    assert cut.origin[0] == pytest.approx(1 + 0.05 * (math.cos(0.5) - math.sin(0.5)))
    assert cut.origin[1] == pytest.approx(-2 + 0.05 * (math.sin(0.5) + math.cos(0.5)))
    coarse = downsample(g, 2)
    np.testing.assert_array_equal(coarse.cells, [[100, 100], [100, -1]])
    assert coarse.resolution == pytest.approx(0.1)
    with pytest.raises(ValueError):
        crop(g, 2, 2, 2, 2)
    with pytest.raises(ValueError, match='downsample factor'):
        downsample(g, 10**20)
    narrow = MapData(np.zeros((1, 10000), dtype=np.int8), 0.05, (0, 0, 0))
    np.testing.assert_array_equal(downsample(narrow, 10000).cells, [[-1]])


def test_diff_and_incompatible_geometry():
    a = grid()
    b = grid()
    b.cells[2, 1] = -1
    np.testing.assert_array_equal(diff(a, b), [[2, 1]])
    b.origin = (0, 0, 0)
    with pytest.raises(ValueError, match='identical'):
        diff(a, b)
    a.origin = (1e9, 0, 0)
    b.origin = (1e9 + 0.1, 0, 0)
    with pytest.raises(ValueError, match='identical'):
        diff(a, b)


def test_render_is_png_with_map_origin_marker(tmp_path):
    g = MapData(np.zeros((12, 12), dtype=np.int8), 1.0, (-5, -5, 0))
    path = tmp_path / 'map.png'
    render(g, path, grid_spacing=3)
    data = path.read_bytes()
    assert data.startswith(b'\x89PNG\r\n\x1a\n')
    assert struct.unpack_from('>II', data, 16) == (12, 12)
    idat = data.index(b'IDAT')
    compressed_size = struct.unpack_from('>I', data, idat - 4)[0]
    pixels = zlib.decompress(data[idat + 4:idat + 4 + compressed_size])
    marker = (12 - 1 - 5) * (1 + 12 * 3) + 1 + 5 * 3
    assert pixels[marker:marker + 3] == b'\xff\x00\x00'


def test_cli_operations(tmp_path, capsys):
    path = tmp_path / 'input.yaml'
    save_map(grid(), path)
    assert cli.main(['validate', str(path)]) == 0
    assert cli.main(['info', str(path)]) == 0
    assert cli.main(['crop', str(path), str(tmp_path / 'crop.yaml'), '--x', '1', '--y', '1',
                     '--width', '2', '--height', '2']) == 0
    assert cli.main(['downsample', str(path), str(tmp_path / 'small.yaml'), '--factor', '2']) == 0
    assert cli.main(['render', str(path), str(tmp_path / 'image.png')]) == 0
    assert cli.main(['diff', str(path), str(path), '--show-cells']) == 0
    assert 'changed cells: 0 / 9' in capsys.readouterr().out
    assert cli.main(['validate', str(tmp_path / 'missing.yaml')]) == 1


def test_bundled_city_map_loads():
    path = Path(__file__).resolve().parent.parent / 'maps' / 'city' / 'map.yaml'
    city = load_map(path)
    assert city.cells.shape == (2000, 2000)
    assert city.cells[1000, 1000] == 0


def test_raw_mode_keeps_the_pixel_values(tmp_path):
    """delivery_bot_sim#108: zone layers are raw maps, cell value = pixel value, no thresholds or negate."""
    zones = MapData(np.array([[0, 3, 4], [2, 11, 100]], dtype=np.int8), 0.05, (1.0, -2.0, 0.0), raw=True)
    path = tmp_path / 'zones.yaml'
    save_map(zones, path)
    assert 'mode: raw' in path.read_text(encoding='utf-8')
    loaded = load_map(path)
    assert loaded.raw
    np.testing.assert_array_equal(loaded.cells, zones.cells)
    assert loaded.cells.dtype == np.int8
    (tmp_path / 'p2.yaml').write_text('image: p2.pgm\nmode: raw\nresolution: 0.1\norigin: [0, 0, 0]\n',
                                      encoding='utf-8')
    (tmp_path / 'p2.pgm').write_bytes(b'P2\n3 1\n255\n0 3 10\n')
    np.testing.assert_array_equal(load_map(tmp_path / 'p2.yaml').cells, [[0, 3, 10]])
    with pytest.raises(ValueError, match='occupancy map'):
        downsample(loaded, 2)
    assert cli.main(['info', str(path)]) == 0


def test_raw_mode_rejects_values_above_100_and_unknown_modes(tmp_path):
    (tmp_path / 'map.yaml').write_text('image: map.pgm\nmode: raw\nresolution: 0.1\norigin: [0, 0, 0]\n',
                                       encoding='utf-8')
    (tmp_path / 'map.pgm').write_bytes(b'P5\n2 1\n255\n' + bytes([3, 205]))
    with pytest.raises(ValueError, match='0 ... 100'):
        load_map(tmp_path / 'map.yaml')
    (tmp_path / 'map.yaml').write_text('image: map.pgm\nmode: scale\nresolution: 0.1\norigin: [0, 0, 0]\n',
                                       encoding='utf-8')
    with pytest.raises(ValueError, match='mode'):
        load_map(tmp_path / 'map.yaml')
    with pytest.raises(ValueError, match='raw grid values'):
        MapData(np.array([[-1]], dtype=np.int8), 0.1, (0, 0, 0), raw=True).validate()
    # A trinary map still needs -1, 0 or 100, also with an explicit mode.
    save_map(grid(), tmp_path / 'trinary.yaml')
    text = (tmp_path / 'trinary.yaml').read_text(encoding='utf-8')
    (tmp_path / 'trinary.yaml').write_text('mode: trinary\n' + text, encoding='utf-8')
    np.testing.assert_array_equal(load_map(tmp_path / 'trinary.yaml').cells, grid().cells)
