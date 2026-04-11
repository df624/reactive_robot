"""
Main launch file — Ignition Gazebo 6 (Fortress) + ros_gz.

Starts:
  1. Ignition Gazebo with five_world.world
  2. robot_state_publisher (URDF → /tf)
  3. ros_gz_bridge         (clock, cmd_vel, scan, odom, tf)
  4. ros_gz_sim create     (spawns robot)
  5. subsumption_node      (reactive controller)

Usage:
  ros2 launch reactive_robot simulation.launch.py
  ros2 launch reactive_robot simulation.launch.py x:=0.0 y:=4.2 theta:=0.0
  ros2 launch reactive_robot simulation.launch.py log_trajectory:=true
  ros2 launch reactive_robot simulation.launch.py log_trajectory:=true log_metrics:=true
"""

import math
import os
import random

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription,
    OpaqueFunction, TimerAction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


# Random start regions around the "5". These stay outside the geometry but
# cover multiple sides, so the robot does not always begin above the top bar.
AROUND_ZONES = [
    {"name": "top",    "x": (-1.8,  2.2), "y": ( 3.2,  4.8)},
    {"name": "left",   "x": (-2.8, -1.7), "y": (-0.2,  2.7)},
    {"name": "right",  "x": ( 2.0,  3.1), "y": (-2.2,  1.4)},
    {"name": "bottom", "x": (-0.6,  1.8), "y": (-3.3, -2.2)},
]

# Bowl centre from generate_number_five_sdf.py.
INSIDE_CIRCLE_CX = 0.30
INSIDE_CIRCLE_CY = -0.95
INSIDE_CIRCLE_SPAWN_R = 0.90

# Keep random starts well clear of the static "5" geometry so Gazebo contact
# jitter does not make the robot begin almost scraping a wall.
ROBOT_BODY_RADIUS = 0.18
SPAWN_CLEARANCE = ROBOT_BODY_RADIUS + 0.18
MAX_SPAWN_ATTEMPTS = 400

# number_five geometry from generate_number_five_sdf.py.
FIVE_STRAIGHT_SEGMENTS = [
    (0.5327, 2.2260, 2.60, 0.525, 0.0),
    (-0.7866, 1.1564, 0.36, 2.64, -0.15),
]
FIVE_BOWL_CX = 0.30
FIVE_BOWL_CY = -0.95
FIVE_BOWL_RADIUS = 1.50
FIVE_BOWL_THICK = 0.30
FIVE_BOWL_N = 72
FIVE_BOWL_ALPHA_START = math.radians(205.0)
FIVE_BOWL_ALPHA_END = math.radians(505.0)


def iter_five_wall_boxes():
    """Yield the current 5-wall boxes as (cx, cy, sx, sy, yaw)."""
    for segment in FIVE_STRAIGHT_SEGMENTS:
        yield segment

    total_arc = FIVE_BOWL_ALPHA_END - FIVE_BOWL_ALPHA_START
    angle_step = total_arc / FIVE_BOWL_N
    tangential = FIVE_BOWL_RADIUS * abs(angle_step) * 1.05
    radial = FIVE_BOWL_THICK

    for index in range(FIVE_BOWL_N):
        alpha = FIVE_BOWL_ALPHA_START + angle_step * (index + 0.5)
        cx = FIVE_BOWL_CX + FIVE_BOWL_RADIUS * math.cos(alpha)
        cy = FIVE_BOWL_CY + FIVE_BOWL_RADIUS * math.sin(alpha)
        yaw = alpha + math.pi / 2.0
        yield (cx, cy, tangential, radial, yaw)


def overlaps_rotated_box(px: float, py: float, cx: float, cy: float,
                         sx: float, sy: float, yaw: float, clearance: float) -> bool:
    """Conservative point-vs-rotated-box overlap with extra clearance."""
    dx = px - cx
    dy = py - cy
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)

    local_x = cos_yaw * dx + sin_yaw * dy
    local_y = -sin_yaw * dx + cos_yaw * dy
    half_x = sx / 2.0 + clearance
    half_y = sy / 2.0 + clearance
    return abs(local_x) <= half_x and abs(local_y) <= half_y


def point_clear_of_five(px: float, py: float, clearance: float = SPAWN_CLEARANCE) -> bool:
    """Return True when the robot centre is safely clear of all 5-wall geometry."""
    for cx, cy, sx, sy, yaw in iter_five_wall_boxes():
        if overlaps_rotated_box(px, py, cx, cy, sx, sy, yaw, clearance):
            return False
    return True


def sample_candidate_xy(spawn_mode: str):
    """Sample a candidate spawn before geometry clearance checks."""
    mode = (spawn_mode or 'around').strip().lower()
    if mode not in ('around', 'mixed', 'inside'):
        mode = 'around'

    if mode == 'inside':
        angle = random.uniform(-math.pi, math.pi)
        radius = INSIDE_CIRCLE_SPAWN_R * math.sqrt(random.random())
        return (
            INSIDE_CIRCLE_CX + radius * math.cos(angle),
            INSIDE_CIRCLE_CY + radius * math.sin(angle),
        )

    zones = list(AROUND_ZONES)
    if mode == 'mixed':
        zones.append({"name": "inside"})

    zone = random.choice(zones)
    if zone["name"] == "inside":
        angle = random.uniform(-math.pi, math.pi)
        radius = INSIDE_CIRCLE_SPAWN_R * math.sqrt(random.random())
        return (
            INSIDE_CIRCLE_CX + radius * math.cos(angle),
            INSIDE_CIRCLE_CY + radius * math.sin(angle),
        )

    return (
        random.uniform(*zone["x"]),
        random.uniform(*zone["y"]),
    )


def sample_random_xy(spawn_mode: str):
    """Sample a random spawn and reject candidates that overlap the 5 walls."""
    for _ in range(MAX_SPAWN_ATTEMPTS):
        candidate_x, candidate_y = sample_candidate_xy(spawn_mode)
        if point_clear_of_five(candidate_x, candidate_y):
            return (candidate_x, candidate_y)

    raise RuntimeError(
        f'Failed to sample a spawn clear of the 5 walls after {MAX_SPAWN_ATTEMPTS} attempts.'
    )


def spawn_and_control(context, *args, **kwargs):
    pkg = get_package_share_directory('reactive_robot')

    x_raw = LaunchConfiguration('x').perform(context)
    y_raw = LaunchConfiguration('y').perform(context)
    theta_raw = LaunchConfiguration('theta').perform(context)
    spawn_mode = LaunchConfiguration('spawn_mode').perform(context)
    log_trajectory = LaunchConfiguration('log_trajectory').perform(context).strip().lower()
    trajectory_csv = LaunchConfiguration('trajectory_csv').perform(context)
    trajectory_stride = int(LaunchConfiguration('trajectory_stride').perform(context))
    log_metrics = LaunchConfiguration('log_metrics').perform(context).strip().lower()
    metrics_json = LaunchConfiguration('metrics_json').perform(context)

    if x_raw == 'random' or y_raw == 'random':
        rx = None
        ry = None
        for _ in range(MAX_SPAWN_ATTEMPTS):
            sample_x, sample_y = sample_random_xy(spawn_mode)
            candidate_x = sample_x if x_raw == 'random' else float(x_raw)
            candidate_y = sample_y if y_raw == 'random' else float(y_raw)
            if point_clear_of_five(candidate_x, candidate_y):
                rx = candidate_x
                ry = candidate_y
                break
        if rx is None or ry is None:
            raise RuntimeError(
                'Failed to find a random spawn pose that is clear of the 5 walls.'
            )
    else:
        rx = float(x_raw)
        ry = float(y_raw)
        if not point_clear_of_five(rx, ry):
            raise RuntimeError(
                f'Chosen fixed spawn pose x={rx:.3f}, y={ry:.3f} overlaps the 5 walls.'
            )

    rtheta = random.uniform(-math.pi, math.pi) if theta_raw == 'random' else float(theta_raw)

    print(f'[simulation.launch] Spawn pose: x={rx:.3f} y={ry:.3f} θ={math.degrees(rtheta):.1f}°')

    model_file = os.path.join(pkg, 'models', 'reactive_robot', 'model.sdf')

    # Spawn robot into Ignition using ros_gz_sim create
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name',  'reactive_robot',
            '-file', model_file,
            '-x', str(rx),
            '-y', str(ry),
            '-z', '0.0',
            '-Y', str(rtheta),
        ],
        output='screen',
    )

    # ros_gz_bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{
            'config_file': os.path.join(pkg, 'config', 'bridge.yaml'),
            'use_sim_time': True,
        }],
    )

    # Subsumption controller (delayed so spawn completes first)
    controller = Node(
        package='reactive_robot',
        executable='subsumption_node.py',
        name='subsumption_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    actions = [
        TimerAction(period=3.0, actions=[spawn]),
        TimerAction(period=4.0, actions=[bridge]),
        TimerAction(period=5.5, actions=[controller]),
    ]

    if log_trajectory in ('1', 'true', 'yes', 'on'):
        trajectory_logger = Node(
            package='reactive_robot',
            executable='trajectory_logger.py',
            name='trajectory_logger',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'output_csv': trajectory_csv,
                'sample_stride': trajectory_stride,
            }],
        )
        actions.append(TimerAction(period=4.8, actions=[trajectory_logger]))

    if log_metrics in ('1', 'true', 'yes', 'on'):
        run_metrics_logger = Node(
            package='reactive_robot',
            executable='run_metrics_logger.py',
            name='run_metrics_logger',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'output_json': metrics_json,
                'spawn_x': rx,
                'spawn_y': ry,
                'spawn_theta': rtheta,
            }],
        )
        actions.append(TimerAction(period=4.6, actions=[run_metrics_logger]))

    return actions


def generate_launch_description():
    pkg = get_package_share_directory('reactive_robot')
    existing_resource_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    model_resource_path = os.path.join(pkg, 'models')
    world_resource_path = os.path.join(pkg, 'worlds')
    resource_path = os.pathsep.join(
        [p for p in [model_resource_path, world_resource_path, existing_resource_path] if p]
    )

    # ── Arguments ──────────────────────────────────────────────────────────
    x_arg = DeclareLaunchArgument('x', default_value='random')
    y_arg = DeclareLaunchArgument('y', default_value='random')
    theta_arg = DeclareLaunchArgument('theta', default_value='random')
    spawn_mode_arg = DeclareLaunchArgument('spawn_mode', default_value='around')
    log_trajectory_arg = DeclareLaunchArgument('log_trajectory', default_value='false')
    trajectory_csv_arg = DeclareLaunchArgument('trajectory_csv', default_value='')
    trajectory_stride_arg = DeclareLaunchArgument('trajectory_stride', default_value='1')
    log_metrics_arg = DeclareLaunchArgument('log_metrics', default_value='false')
    metrics_json_arg = DeclareLaunchArgument('metrics_json', default_value='')

    # ── Ignition Gazebo ────────────────────────────────────────────────────
    world_file = os.path.join(pkg, 'worlds', 'five_world.world')
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch', 'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': f'"{world_file}" -r',   # -r = run immediately
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # ── robot_state_publisher ──────────────────────────────────────────────
    xacro_file = os.path.join(pkg, 'description', 'robot.urdf.xacro')
    # Process the xacro in Python so workspace paths with spaces still work.
    robot_desc = ParameterValue(xacro.process_file(xacro_file).toxml(), value_type=str)

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True,
        }],
    )

    return LaunchDescription([
        x_arg, y_arg, theta_arg, spawn_mode_arg,
        log_trajectory_arg, trajectory_csv_arg, trajectory_stride_arg,
        log_metrics_arg, metrics_json_arg,
        SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=resource_path),
        SetEnvironmentVariable(name='IGN_GAZEBO_RESOURCE_PATH', value=resource_path),
        gz_sim,
        rsp,
        OpaqueFunction(function=spawn_and_control),
    ])
