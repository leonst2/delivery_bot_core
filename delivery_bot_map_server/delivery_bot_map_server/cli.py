"""Command-line tools for static occupancy maps."""

import argparse
import sys

import numpy as np

from delivery_bot_map_server.map_data import crop, diff, downsample, load_map, render, save_map


def main(argv=None):
    parser = argparse.ArgumentParser(prog='dbot-map')
    commands = parser.add_subparsers(dest='command', required=True)
    for name in ('validate', 'info'):
        p = commands.add_parser(name)
        p.add_argument('map')
    p = commands.add_parser('crop')
    p.add_argument('map')
    p.add_argument('output')
    p.add_argument('--x', type=int, required=True)
    p.add_argument('--y', type=int, required=True)
    p.add_argument('--width', type=int, required=True)
    p.add_argument('--height', type=int, required=True)
    p = commands.add_parser('downsample')
    p.add_argument('map')
    p.add_argument('output')
    p.add_argument('--factor', type=int, required=True)
    p = commands.add_parser('diff')
    p.add_argument('map')
    p.add_argument('other')
    p.add_argument('--show-cells', action='store_true')
    p = commands.add_parser('render')
    p.add_argument('map')
    p.add_argument('output')
    p.add_argument('--grid-spacing', type=int, default=20)
    args = parser.parse_args(argv)
    try:
        grid = load_map(args.map)
        if args.command == 'validate':
            print(f'Valid: {grid.cells.shape[1]} x {grid.cells.shape[0]}')
        elif args.command == 'info':
            print(f'width: {grid.cells.shape[1]}\nheight: {grid.cells.shape[0]}\nresolution: {grid.resolution}')
            print(f'origin: {list(grid.origin)}')
            if grid.raw:  # mode: raw, e.g. a zone layer: the count of every value
                values, counts = np.unique(grid.cells, return_counts=True)
                for value, count in zip(values, counts, strict=True):
                    print(f'value {value}: {count}')
            else:
                for value, name in ((0, 'free'), (100, 'occupied'), (-1, 'unknown')):
                    print(f'{name}: {np.count_nonzero(grid.cells == value)}')
        elif args.command == 'crop':
            save_map(crop(grid, args.x, args.y, args.width, args.height), args.output)
        elif args.command == 'downsample':
            save_map(downsample(grid, args.factor), args.output)
        elif args.command == 'diff':
            other = load_map(args.other)
            changed = diff(grid, other)
            print(f'changed cells: {len(changed)} / {grid.cells.size}')
            if args.show_cells:
                for y, x in changed:
                    print(f'{x} {y}: {grid.cells[y, x]} -> {other.cells[y, x]}')
        elif args.command == 'render':
            render(grid, args.output, args.grid_spacing)
    except (OSError, ValueError) as exc:
        print(f'dbot-map: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
