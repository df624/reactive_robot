"""
Launch the wall-follower controller.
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

    wall_follower_node = Node(
        package='reactive_robot',
        executable='wall_follower_node.py',
        name='wall_follower_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'wall_dist':    0.5,
            'dist_margin':  0.15,
            'linear_vel':   0.20,
            'turn_vel':     0.5,
        }],
    )

    return LaunchDescription([
        use_sim_time_arg,
        wall_follower_node,
    ])
