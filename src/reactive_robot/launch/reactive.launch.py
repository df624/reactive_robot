"""
Launch the reactive obstacle-avoidance controller.
Run this AFTER gazebo.launch.py.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use simulation clock')

    use_sim_time = LaunchConfiguration('use_sim_time')

    reactive_node = Node(
        package='reactive_robot',
        executable='reactive_node.py',
        name='reactive_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'stop_dist':    0.35,
            'warn_dist':    0.70,
            'linear_vel':   0.25,
            'turn_vel':     0.8,
        }],
    )

    return LaunchDescription([
        use_sim_time_arg,
        reactive_node,
    ])
