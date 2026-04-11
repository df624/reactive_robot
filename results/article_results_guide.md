# Article Results Guide

This note defines a clean protocol for collecting the article/report results and
records the preliminary numbers already available from the existing trajectory
CSV files.

## Preliminary Results From Existing Runs

These values were computed from:

- `results/trajectories/run1.csv`
- `results/trajectories/run2.csv`
- `results/trajectories/run3.csv`

They include mission time, travelled path, and average speed only. They do not
include loop-time or stuck metrics, because those runs were recorded before the
new metrics logger was added.

| Run | Mission Time (s) | Path Length (m) | Average Speed (m/s) |
| --- | ---: | ---: | ---: |
| `run1.csv` | 104.60 | 18.91 | 0.181 |
| `run2.csv` | 108.15 | 20.02 | 0.185 |
| `run3.csv` | 102.80 | 19.38 | 0.188 |
| **Mean** | **105.18** | **19.44** | **0.185** |

## Recommended Experiment Protocol

Use this protocol for the final article table:

1. Run `10` random trials with the same controller version and the same launch settings.
2. Keep `spawn_mode:=around` for the main experiment table.
3. Do not intervene manually once the run starts.
4. Mark a run as failed if the robot does not reach the goal within a fixed timeout.
   A reasonable timeout is `180 s`.
5. Use the same machine for all timed runs, because loop-time numbers depend on hardware.

Recommended command inside WSL:

```bash
cd /root/reactive_robot
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch reactive_robot simulation.launch.py log_trajectory:=true log_metrics:=true
```

This will auto-generate:

- trajectory CSV files under `results/trajectories/`
- metrics JSON files under `results/metrics/`

## Metrics To Report

The current tooling now supports these article metrics:

- `mission_time_sec`: time from first odometry sample to the goal-reached event
- `path_length_m`: sum of odometry step distances
- `average_speed_mps`: `path_length_m / mission_time_sec`
- `scan_period_ms.mean`: mean time between scan callbacks
- `control_compute_ms.mean`: mean controller compute time per scan
- `control_compute_ms.max`: worst observed controller compute time
- `stuck_events`: number of stall episodes lasting at least `1 s`
- `stuck_time_sec`: cumulative time spent stalled
- `goal_reached`: success/failure flag

## Suggested Article Tables

### Main Per-Run Table

| Run | Success | Mission (s) | Path (m) | Avg Speed (m/s) | Scan Period (ms) | Compute Mean (ms) | Compute Max (ms) | Stuck Events | Stuck Time (s) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |

### Aggregate Table

| Metric | Value |
| --- | --- |
| Success rate | successful runs / total runs |
| Mean mission time | mean ± std |
| Mean travelled path | mean ± std |
| Mean average speed | mean ± std |
| Mean scan period | mean ± std |
| Mean control compute time | mean ± std |
| Worst control compute time | max over all runs |
| Total stuck events | sum over all runs |
| Mean stuck time | mean ± std |

## Summarizing The New Metrics

After collecting the runs, summarize them with:

```bash
python3 src/reactive_robot/scripts/summarize_results.py results/metrics/*.json
```

That script prints:

- a per-run markdown table
- aggregate means for mission time, path length, average speed, scan period, control compute time, and stuck time

## Discussion Points For The Article

### Loop Time

- Distinguish between `scan_period_ms` and `control_compute_ms`.
- `scan_period_ms` is the effective update period of the controller.
- `control_compute_ms` is the computation cost of one reactive cycle.
- If compute time is much smaller than scan period, the controller is lightweight.

### Travelled Path And Performance

- Compare short paths against long paths to discuss efficiency.
- Mission time and path length together show whether a run was direct or hesitant.
- Average speed helps explain whether time differences came from path inefficiency or cautious motion.

### Stuck Robot Discussion

- Use `stuck_events` and `stuck_time_sec` to quantify contact/local-minimum issues.
- In the text, discuss whether stalls happen near corners, near the `5` entrance, or when transitioning between approach and wall-follow.
- Report whether the new curved wander reduced long straight-line drifting before wall acquisition.

### Performance Improvement Discussion

Possible improvements to mention without claiming they were used:

- smoother orient controller near the final tolerance
- more systematic experiment automation
- further reduction of legacy logging noise
- comparison between old straight wander and new curved wander
