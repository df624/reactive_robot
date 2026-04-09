# Reactive Robot in a "5"-Shaped Gazebo World

This repository contains a ROS 2 and Gazebo project for a purely reactive differential-drive robot that must navigate a "5"-shaped environment, enter the circular chamber, move toward its center and finish oriented outward through the opening. The controller follows a subsumption-style design and uses only instantaneous lidar data for online decision making.

## Authors

- Dany Ferreira
- David Gustavo
- Gabriel Boia

## Project Structure

```text
tri-main/
|-- Dockerfile
|-- docker-compose.yml
|-- results/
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
|       |   |-- subsumption_node.py
|       |   |-- trajectory_logger.py
|       |   `-- wall_follower_node.py
|       |-- scripts/
|       |   |-- generate_number_five_sdf.py
|       |   `-- plot_trajectories.py
|       |-- test/
|       |   |-- test_pid.py
|       |   `-- test_subsumption_logic.py
|       `-- worlds/
|           `-- five_world.world
`-- .dockerignore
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

Declared in [`src/reactive_robot/package.xml`](/C:/Users/ASUS/Downloads/tri-main/tri-main/src/reactive_robot/package.xml):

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

Defined in [`Dockerfile`](/C:/Users/ASUS/Downloads/tri-main/tri-main/Dockerfile):

- `python3-colcon-common-extensions`
- `python3-rosdep`
- `ros-humble-robot-state-publisher`
- `ros-humble-ros-gz-bridge`
- `ros-humble-ros-gz-sim`
- `ros-humble-xacro`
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
cd /path/to/tri-main
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
```

### 2. Compile

```bash
cd /path/to/tri-main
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

### Linux

From the repository root:

```bash
docker compose up --build
```

### Windows + WSL2

Gazebo's GUI needs an X server. A working setup for this repository is:

1. Install and run `VcXsrv` on Windows.
2. Start it with TCP enabled, for example:

```powershell
& "C:\Program Files\VcXsrv\vcxsrv.exe" :0 -multiwindow -clipboard -ac -nowgl -listen tcp
```

3. In WSL, export the Windows host IP as `DISPLAY`:

```bash
cd /mnt/c/Users/ASUS/Downloads/tri-main/tri-main
export HOST=$(ip route | awk '/default/ {print $3; exit}')
export DISPLAY=$HOST:0.0
sudo -E docker compose up --build
```

Notes:

- The current `docker-compose.yml` is tuned for the Windows/WSL path that worked during setup.
- If Docker requires elevated privileges in WSL, use `sudo -E` so the `DISPLAY` variable is preserved.
- GUI performance under WSL + X11 will be noticeably heavier than native Linux.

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

- LaTeX report sources live under [`report/`](/C:/Users/ASUS/Downloads/tri-main/tri-main/report).
- Trajectory CSV files are written under `results/trajectories/` when logging is enabled.
- [`scripts/plot_trajectories.py`](/C:/Users/ASUS/Downloads/tri-main/tri-main/src/reactive_robot/scripts/plot_trajectories.py) can be used to visualize saved trajectories.

## Troubleshooting

### Gazebo opens but the window is blank

- On WSL/X11, use `VcXsrv` with `-nowgl`.
- Make sure `DISPLAY` points to the Windows gateway IP, not necessarily `host.docker.internal`.
- If needed, restart the stack with:

```bash
sudo -E docker compose down --remove-orphans
sudo -E docker compose up --build --force-recreate
```

## License

The ROS 2 package declares the `Apache-2.0` license in [`src/reactive_robot/package.xml`](/C:/Users/ASUS/Downloads/tri-main/tri-main/src/reactive_robot/package.xml).
