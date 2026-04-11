#!/usr/bin/env python3
"""
Create article-style XY trajectory plots from trajectory CSV logs.
"""

import argparse
import csv
from pathlib import Path


try:
    import matplotlib.pyplot as plt
except ImportError as exc:  # pragma: no cover - depends on local environment
    raise SystemExit(
        'matplotlib is required to generate trajectory figures. '
        'Install it with `pip install matplotlib` or `sudo apt install python3-matplotlib`.'
    ) from exc


def choose_columns(fieldnames, x_column: str, y_column: str):
    if x_column != 'auto' or y_column != 'auto':
        if x_column not in fieldnames or y_column not in fieldnames:
            raise SystemExit(
                f'CSV does not contain requested columns: {x_column}, {y_column}'
            )
        return x_column, y_column

    if 'world_x_m' in fieldnames and 'world_y_m' in fieldnames:
        return 'world_x_m', 'world_y_m'

    if 'x_m' in fieldnames and 'y_m' in fieldnames:
        return 'x_m', 'y_m'

    raise SystemExit(
        'CSV must contain either x_m/y_m or world_x_m/world_y_m columns.'
    )


def load_xy(csv_path: Path, x_column: str, y_column: str):
    xs = []
    ys = []
    with csv_path.open('r', newline='', encoding='utf-8') as handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames is None:
            raise SystemExit(f'CSV has no header row: {csv_path}')
        x_name, y_name = choose_columns(reader.fieldnames, x_column, y_column)
        for row in reader:
            xs.append(float(row[x_name]))
            ys.append(float(row[y_name]))
    return xs, ys, x_name, y_name


def parse_args():
    parser = argparse.ArgumentParser(description='Plot XY robot trajectories from CSV logs.')
    parser.add_argument('csvs', nargs='+', help='One or more trajectory CSV files.')
    parser.add_argument(
        '--label',
        action='append',
        default=[],
        help='Legend label for each CSV, in the same order as the input files.',
    )
    parser.add_argument(
        '--output',
        default='results/trajectories/trajectory_plot.png',
        help='PNG output path.',
    )
    parser.add_argument(
        '--title',
        default='Robot trajectory',
        help='Figure title.',
    )
    parser.add_argument(
        '--stride',
        type=int,
        default=5,
        help='Plot every Nth sample to keep the figure readable.',
    )
    parser.add_argument(
        '--mode',
        choices=('scatter', 'line', 'both'),
        default='scatter',
        help='Scatter points, connected line, or both.',
    )
    parser.add_argument(
        '--marker-size',
        type=float,
        default=20.0,
        help='Scatter marker size.',
    )
    parser.add_argument(
        '--x-column',
        default='auto',
        help='CSV column to use for x. Default: auto-detect world_x_m or x_m.',
    )
    parser.add_argument(
        '--y-column',
        default='auto',
        help='CSV column to use for y. Default: auto-detect world_y_m or y_m.',
    )
    parser.add_argument(
        '--swap-axes',
        action='store_true',
        help='Swap the plotted x and y axes.',
    )
    parser.add_argument(
        '--invert-x',
        action='store_true',
        help='Invert the plotted x axis.',
    )
    parser.add_argument(
        '--invert-y',
        action='store_true',
        help='Invert the plotted y axis.',
    )
    return parser.parse_args()


def main():
    args = parse_args()
    stride = max(1, args.stride)
    output_path = Path(args.output).expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)

    labels = list(args.label)
    if labels and len(labels) != len(args.csvs):
        raise SystemExit('Number of --label values must match the number of CSV files.')

    if not labels:
        labels = [Path(path).stem for path in args.csvs]

    fig, ax = plt.subplots(figsize=(9, 6))

    for csv_path_str, label in zip(args.csvs, labels):
        csv_path = Path(csv_path_str).expanduser().resolve()
        xs, ys, x_name, y_name = load_xy(csv_path, args.x_column, args.y_column)
        if args.swap_axes:
            xs, ys = ys, xs
            x_name, y_name = y_name, x_name
        xs = xs[::stride]
        ys = ys[::stride]

        if args.mode in ('line', 'both'):
            ax.plot(xs, ys, linewidth=1.3, alpha=0.85, label=None if args.mode == 'both' else label)

        if args.mode in ('scatter', 'both'):
            ax.scatter(xs, ys, s=args.marker_size, label=label)

    ax.set_title(args.title)
    ax.set_xlabel(f'{x_name} (m)')
    ax.set_ylabel(f'{y_name} (m)')
    ax.grid(True, alpha=0.25)
    ax.axis('equal')
    if args.invert_x:
        ax.invert_xaxis()
    if args.invert_y:
        ax.invert_yaxis()
    ax.legend()
    fig.tight_layout()
    fig.savefig(output_path, dpi=180)
    print(f'Saved plot to {output_path}')


if __name__ == '__main__':
    main()
