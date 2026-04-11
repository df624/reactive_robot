#!/usr/bin/env python3
"""Convert odom-frame trajectory CSV samples into world-frame coordinates."""

import argparse
import csv
import json
import math
from pathlib import Path


def wrap_angle(theta: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(theta), math.cos(theta))


def parse_args():
    parser = argparse.ArgumentParser(
        description='Convert a trajectory CSV from the odom frame into world coordinates.'
    )
    parser.add_argument('trajectory_csv', help='Input trajectory CSV from trajectory_logger.py.')
    parser.add_argument(
        '--metrics-json',
        help='Optional metrics JSON that contains spawn_pose_world.',
    )
    parser.add_argument(
        '--output-csv',
        help='Optional output CSV path. Defaults to <trajectory>_world.csv.',
    )
    parser.add_argument('--spawn-x', type=float, help='Robot spawn x in world coordinates (m).')
    parser.add_argument('--spawn-y', type=float, help='Robot spawn y in world coordinates (m).')
    parser.add_argument(
        '--spawn-theta',
        type=float,
        help='Robot spawn yaw in world coordinates (rad).',
    )
    return parser.parse_args()


def load_spawn_pose(args):
    if args.metrics_json:
        metrics_path = Path(args.metrics_json).expanduser().resolve()
        with metrics_path.open('r', encoding='utf-8') as handle:
            metrics = json.load(handle)
        pose = metrics.get('spawn_pose_world') or {}
        if {'x_m', 'y_m', 'theta_rad'} <= set(pose):
            return float(pose['x_m']), float(pose['y_m']), float(pose['theta_rad'])
        raise ValueError(f'Metrics file does not contain spawn_pose_world: {metrics_path}')

    if None not in (args.spawn_x, args.spawn_y, args.spawn_theta):
        return float(args.spawn_x), float(args.spawn_y), float(args.spawn_theta)

    raise ValueError(
        'Provide either --metrics-json or all of --spawn-x, --spawn-y, and --spawn-theta.'
    )


def convert_row(row, spawn_x: float, spawn_y: float, spawn_theta: float):
    odom_x = float(row['x_m'])
    odom_y = float(row['y_m'])
    odom_yaw = float(row['yaw_rad'])

    cos_theta = math.cos(spawn_theta)
    sin_theta = math.sin(spawn_theta)

    world_x = spawn_x + cos_theta * odom_x - sin_theta * odom_y
    world_y = spawn_y + sin_theta * odom_x + cos_theta * odom_y
    world_yaw = wrap_angle(spawn_theta + odom_yaw)

    converted = dict(row)
    converted['world_x_m'] = f'{world_x:.6f}'
    converted['world_y_m'] = f'{world_y:.6f}'
    converted['world_yaw_rad'] = f'{world_yaw:.6f}'
    return converted


def main():
    args = parse_args()
    spawn_x, spawn_y, spawn_theta = load_spawn_pose(args)

    input_path = Path(args.trajectory_csv).expanduser().resolve()
    output_path = (
        Path(args.output_csv).expanduser().resolve()
        if args.output_csv
        else input_path.with_name(f'{input_path.stem}_world.csv')
    )

    with input_path.open('r', encoding='utf-8', newline='') as src:
        reader = csv.DictReader(src)
        if reader.fieldnames is None:
            raise ValueError(f'CSV has no header row: {input_path}')

        fieldnames = list(reader.fieldnames)
        for name in ('world_x_m', 'world_y_m', 'world_yaw_rad'):
            if name not in fieldnames:
                fieldnames.append(name)

        with output_path.open('w', encoding='utf-8', newline='') as dst:
            writer = csv.DictWriter(dst, fieldnames=fieldnames)
            writer.writeheader()
            for row in reader:
                writer.writerow(convert_row(row, spawn_x, spawn_y, spawn_theta))

    print(f'Converted {input_path} -> {output_path}')
    print(
        'Used spawn pose: '
        f'x={spawn_x:.3f} m, y={spawn_y:.3f} m, theta={spawn_theta:.6f} rad'
    )


if __name__ == '__main__':
    main()
