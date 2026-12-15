"""Launch Gazebo Harmonic simulation together with the autonomous FollowerController."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    package_dir = get_package_share_directory('follow_the_leader')

    desired_distance_arg = DeclareLaunchArgument(
        'desired_distance',
        default_value='0.60',
        description='Target distance to leader in meters',
    )
    follow_mode_arg = DeclareLaunchArgument(
        'follow_mode',
        default_value='direct',
        description='Following mode: direct (Basisaufgabe) or duck_train (Entenzug)',
    )
    start_enabled_arg = DeclareLaunchArgument(
        'start_enabled',
        default_value='true',
        description='Start follower enabled immediately in Gazebo',
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(package_dir, 'launch', 'simulation.launch.py')
        )
    )

    follower = Node(
        package='follow_the_leader',
        executable='follower_controller',
        name='follower_controller',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'start_enabled': LaunchConfiguration('start_enabled'),
            'use_twist_stamped': False,
            'desired_distance': LaunchConfiguration('desired_distance'),
            'kp_distance': 0.70,
            'kp_angle': 1.50,
            'follow_mode': LaunchConfiguration('follow_mode'),
            'distance_mode': 'center',
            'leader_radius': 0.09,
            'scan_topic': '/tb3_2/scan',
            'cmd_vel_topic': '/tb3_2/cmd_vel',
            'base_frame': 'tb3_2/base_link',
            'odom_frame': 'tb3_2/odom',
        }],
    )

    return LaunchDescription([
        desired_distance_arg,
        follow_mode_arg,
        start_enabled_arg,
        simulation,
        follower,
    ])
