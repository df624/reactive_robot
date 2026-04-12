# Reactive Robot in a "5"-Shaped Gazebo World

This repository contains a ROS 2 and Gazebo project for a purely reactive differential-drive robot that must navigate a "5"-shaped environment, enter the circular chamber, move toward its center and finish oriented outward through the opening. The controller follows a subsumption-style design and uses only instantaneous lidar data for online decision making.

## Authors

- Dany Ferreira
- David Gustavo
- Gabriel Boia

## Project Structure

```text
reactive_robot/
|-- Dockerfile
|-- docker/
|   `-- entrypoint.sh
|-- docker-compose.yml
|-- results/
|   |-- article_results_guide.md
|   |-- metrics/                     # created when metrics logging is enabled
|   `-- trajectories/                # created when trajectory logging is enabled
|-- src/
|   `-- reactive_robot/
|       |-- CMakeLists.txt
|       |-- package.xml
|       |-- config/
|       |   |-- bridge.yaml
|       |   `-- reactive_params.yaml
|       |-- description/
|       |   `-- robot.urdf.xacro
|       |-- launch/
|       |   |-- reactive.launch.py
|       |   |-- simulation.launch.py
|       |   `-- wall_follower.launch.py
|       |-- models/
|       |   |-- number_five/
|       |   `-- reactive_robot/
|       |-- reactive_robot/
|       |   |-- behaviors.py
|       |   |-- pid.py
|       |   |-- reactive_node.py
|       |   |-- run_metrics_logger.py
|       |   |-- subsumption_node.py
|       |   |-- trajectory_logger.py
|       |   `-- wall_follower_node.py
|       |-- scripts/
|       |   |-- convert_odom_to_world.py
|       |   |-- generate_number_five_sdf.py
|       |   |-- plot_trajectories.py
|       |   `-- summarize_results.py
|       |-- test/
|       |   |-- test_pid.py
|       |   `-- test_subsumption_logic.py
|       `-- worlds/
|           `-- five_world.world
|-- .dockerignore
`-- .gitignore
```

## Main Components

- `worlds/five_world.world`: Gazebo world definition, scene configuration, and static world entities.
- `models/number_five/`: SDF geometry for the "5"-shaped wall structure.
- `models/reactive_robot/`: robot model, drive plugin, and lidar sensor.
- `launch/simulation.launch.py`: main entry point that starts Gazebo, the bridge, the robot, and the subsumption controller.
- `reactive_robot/subsumption_node.py`: main reactive controller node.
- `reactive_robot/trajectory_logger.py`: optional CSV logger for odometry-based trajectory analysis.
- `config/bridge.yaml`: ROS 2 <-> Gazebo topic bridge configuration.

## Requirements

### Recommended Platform

- Ubuntu 22.04 on native Linux is the smoothest option.
- WSL2 on Windows works, but Gazebo GUI forwarding needs an X server such as `VcXsrv`.

### Software Versions

- ROS 2 Humble
- Gazebo Fortress / Ignition Gazebo 6
- Ubuntu Jammy base image when using Docker: `ros:humble-ros-base-jammy`
- CMake 3.8 or newer
- Python 3.10 or newer on Ubuntu 22.04 / ROS 2 Humble systems
- Docker Engine / Docker Compose v2 if you use the container workflow

### ROS 2 Package Dependencies

Declared in `src/reactive_robot/package.xml`:

- `rclpy`
- `geometry_msgs`
- `sensor_msgs`
- `std_msgs`
- `robot_state_publisher`
- `nav_msgs`
- `tf2_msgs`
- `xacro`
- `ros_gz_sim`
- `ros_gz_bridge`
- `ros2launch`

### Build and Runtime Dependencies Installed in Docker

Defined in `Dockerfile`:

- `python3-colcon-common-extensions`
- `python3-rosdep`
- `ros-humble-robot-state-publisher`
- `ros-humble-ros-gz-bridge`
- `ros-humble-ros-gz-sim`
- `ros-humble-xacro`
- `xauth`
- `libegl1-mesa`
- `libgl1-mesa-dri`
- `libgl1-mesa-glx`
- `mesa-utils`

## Native Build and Run

### 1. Install dependencies

On Ubuntu 22.04 with ROS 2 Humble already installed:

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-rosdep
sudo rosdep init
rosdep update --rosdistro humble
```

From the workspace root:

```bash
cd /path/to/reactive_robot
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
```

### 2. Compile

```bash
cd /path/to/reactive_robot
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 3. Source the workspace

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

### 4. Execute the full simulation

```bash
ros2 launch reactive_robot simulation.launch.py
```

This launch file starts:

- Gazebo with `five_world.world`
- `robot_state_publisher`
- `ros_gz_bridge`
- robot spawning
- `subsumption_node.py`

### Useful launch examples

Fixed spawn pose:

```bash
ros2 launch reactive_robot simulation.launch.py x:=0.0 y:=4.2 theta:=0.0
```

Trajectory logging enabled:

```bash
ros2 launch reactive_robot simulation.launch.py log_trajectory:=true
```

Trajectory logging with custom output path:

```bash
ros2 launch reactive_robot simulation.launch.py \
  log_trajectory:=true \
  trajectory_csv:=/absolute/path/trajectory.csv \
  trajectory_stride:=1
```

Trajectory plus metrics logging for article tables:

```bash
ros2 launch reactive_robot simulation.launch.py \
  log_trajectory:=true \
  log_metrics:=true
```

Available main launch arguments:

- `x`: spawn x coordinate, default `random`
- `y`: spawn y coordinate, default `random`
- `theta`: spawn heading, default `random`
- `spawn_mode`: `around`, `mixed`, or `inside`; default `around`
- `log_trajectory`: `true` or `false`; default `false`
- `trajectory_csv`: output CSV path; default empty, which auto-generates a file under `results/trajectories/`
- `trajectory_stride`: odometry subsampling factor; default `1`

### Optional controller-only launches

These are available for experiments, but the main entry point is still `simulation.launch.py`.

```bash
ros2 launch reactive_robot reactive.launch.py
ros2 launch reactive_robot wall_follower.launch.py
```

## Docker Build and Run

The image builds the ROS 2 workspace, sources it automatically on container
startup, and launches `simulation.launch.py` by default.

### Quick start

From the repository root:

```bash
docker compose up --build
```

The compose setup:

- builds the image from `Dockerfile`
- stores generated trajectories and outputs under `./results`
- forwards X11 so Gazebo can open its window when the host is configured for GUI forwarding

### Linux GUI setup

Allow local Docker containers to talk to your X server before starting the stack.

```bash
xhost +local:docker
docker compose up --build
```

When finished, you can revoke that permission with `xhost -local:docker`.

### Windows + WSL2 GUI setup

If you use Docker Desktop with WSL2, Gazebo's GUI needs either WSLg or an X
server such as `VcXsrv` or `X410`.

1. Start `VcXsrv` on Windows with TCP enabled.
2. In your shell, set `DISPLAY` and start the stack:

```bash
export DISPLAY=${DISPLAY:-host.docker.internal:0.0}
docker compose up --build
```

If `host.docker.internal` does not resolve correctly in your WSL setup, use the
Windows gateway IP instead:

```bash
export DISPLAY=$(ip route | awk '/default/ {print $3; exit}'):0.0
docker compose up --build
```

### Manual Docker commands

Build the image:
```bash
docker build -t reactive_robot:latest .
```
Run it manually with persisted results:

```bash
docker run --rm -it \
  -e DISPLAY=${DISPLAY:-host.docker.internal:0.0} \
  -v "$(pwd)/results:/ws/results" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  --add-host host.docker.internal:host-gateway \
  reactive_robot:latest
```

## Testing

Run the ROS 2 / Python test suite from the workspace root:

```bash
source /opt/ros/humble/setup.bash
colcon test
colcon test-result --verbose
```

The repository currently includes:

- `test_pid.py`
- `test_subsumption_logic.py`

## Offline Results and Report Assets

- Trajectory CSV files are written under `results/trajectories/` when logging is enabled.
- `src/reactive_robot/scripts/plot_trajectories.py` can be used to visualize saved trajectories.

## Troubleshooting

### Gazebo opens but the robot does not move

- Make sure you built from the workspace root and sourced the workspace:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select reactive_robot --symlink-install
source install/setup.bash
```

- In another terminal, verify that ROS nodes and scan topics are alive:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 node list
ros2 topic list
```

- If launch reports `executable 'subsumption_node.py' not found`, restore executable permissions on the Python entrypoints and rebuild:

```bash
chmod +x src/reactive_robot/reactive_robot/subsumption_node.py
chmod +x src/reactive_robot/reactive_robot/trajectory_logger.py
chmod +x src/reactive_robot/reactive_robot/run_metrics_logger.py
chmod +x src/reactive_robot/scripts/*.py
rm -rf build install log
colcon build --packages-select reactive_robot --symlink-install
source install/setup.bash
```

### Gazebo opens but the window is blank

- On WSL/X11, use `VcXsrv` with `-nowgl`.
- Make sure `DISPLAY` points to the Windows gateway IP, not necessarily `host.docker.internal`.
- If needed, restart the stack with:

```bash
docker compose down --remove-orphans
docker compose up --build --force-recreate
```

## License

The ROS 2 package declares the `Apache-2.0` license in `src/reactive_robot/package.xml`.


