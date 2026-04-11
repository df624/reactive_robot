#!/usr/bin/env python3
"""Summarize run-metrics JSON files into a compact article table."""

import argparse
import json
from pathlib import Path


def parse_args():
    parser = argparse.ArgumentParser(description='Summarize run metrics JSON files.')
    parser.add_argument('metrics', nargs='+', help='One or more metrics JSON files.')
    return parser.parse_args()


def load_metrics(path_str):
    path = Path(path_str).expanduser().resolve()
    with path.open('r', encoding='utf-8') as handle:
        data = json.load(handle)
    data['_path'] = path
    return data


def fmt_bool(value):
    return 'yes' if value else 'no'


def fmt_float(value, digits=2):
    if value is None:
        return '-'
    return f'{float(value):.{digits}f}'


def metric_mean(runs, key):
    values = [float(run[key]) for run in runs if run.get(key) is not None]
    return (sum(values) / len(values)) if values else None


def nested_mean(runs, outer_key, inner_key):
    values = []
    for run in runs:
        outer = run.get(outer_key) or {}
        if outer.get(inner_key) is not None:
            values.append(float(outer[inner_key]))
    return (sum(values) / len(values)) if values else None


def print_markdown_table(runs):
    print('| Run | Success | Mission (s) | Path (m) | Avg speed (m/s) | Scan period (ms) | Compute (ms) | Stuck events | Stuck time (s) |')
    print('| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |')
    for run in runs:
        print(
            '| {name} | {success} | {mission} | {path} | {speed} | {scan} | {compute} | {events} | {stuck} |'.format(
                name=run['_path'].stem,
                success=fmt_bool(run.get('goal_reached', False)),
                mission=fmt_float(run.get('mission_time_sec')),
                path=fmt_float(run.get('path_length_m')),
                speed=fmt_float(run.get('average_speed_mps'), 3),
                scan=fmt_float((run.get('scan_period_ms') or {}).get('mean'), 2),
                compute=fmt_float((run.get('control_compute_ms') or {}).get('mean'), 3),
                events=int(run.get('stuck_events', 0)),
                stuck=fmt_float(run.get('stuck_time_sec')),
            )
        )


def print_aggregate(runs):
    successful = [run for run in runs if run.get('goal_reached')]
    population = successful if successful else runs

    print('\nAggregate ({})'.format('successful runs' if successful else 'all runs'))
    print(f'- Runs: {len(population)}')
    print(f'- Mean mission time: {fmt_float(metric_mean(population, "mission_time_sec"))} s')
    print(f'- Mean path length: {fmt_float(metric_mean(population, "path_length_m"))} m')
    print(f'- Mean average speed: {fmt_float(metric_mean(population, "average_speed_mps"), 3)} m/s')
    print(f'- Mean scan period: {fmt_float(nested_mean(population, "scan_period_ms", "mean"), 2)} ms')
    print(f'- Mean control compute time: {fmt_float(nested_mean(population, "control_compute_ms", "mean"), 3)} ms')
    print(f'- Mean stuck time: {fmt_float(metric_mean(population, "stuck_time_sec"))} s')
    print(f'- Total stuck events: {sum(int(run.get("stuck_events", 0)) for run in population)}')


def main():
    args = parse_args()
    runs = [load_metrics(path) for path in args.metrics]
    print_markdown_table(runs)
    print_aggregate(runs)


if __name__ == '__main__':
    main()
