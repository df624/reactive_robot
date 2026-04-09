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


def load_xy(csv_path: Path):
    xs = []
    ys = []
    with csv_path.open('r', newline='', encoding='utf-8') as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            xs.append(float(row['x_m']))
            ys.append(float(row['y_m']))
    return xs, ys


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
        xs, ys = load_xy(csv_path)
        xs = xs[::stride]
        ys = ys[::stride]

        if args.mode in ('line', 'both'):
            ax.plot(xs, ys, linewidth=1.3, alpha=0.85, label=None if args.mode == 'both' else label)

        if args.mode in ('scatter', 'both'):
            ax.scatter(xs, ys, s=args.marker_size, label=label)

    ax.set_title(args.title)
    ax.set_xlabel('X position (m)')
    ax.set_ylabel('Y position (m)')
    ax.grid(True, alpha=0.25)
    ax.axis('equal')
    ax.legend()
    fig.tight_layout()
    fig.savefig(output_path, dpi=180)
    print(f'Saved plot to {output_path}')


if __name__ == '__main__':
    main()
