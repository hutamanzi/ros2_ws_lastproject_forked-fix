"""Standalone launch file for running follower_controller on a real TurtleBot3 in the lab."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    args = [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('start_enabled', default_value='false',
                              description='Default false for real-robot safety; enable via ~/enable'),
        DeclareLaunchArgument('use_twist_stamped', default_value='true',
                              description='ROS 2 Jazzy real TurtleBot3 turtlebot3_node uses TwistStamped'),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('base_frame', default_value='base_link'),
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        DeclareLaunchArgument('desired_distance', default_value='0.60'),
        DeclareLaunchArgument('max_linear', default_value='0.14'),
        DeclareLaunchArgument('max_angular', default_value='0.75'),
        DeclareLaunchArgument('follow_mode', default_value='direct'),
    ]

    follower = Node(
        package='follow_the_leader',
        executable='follower_controller',
        name='follower_controller',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'start_enabled': LaunchConfiguration('start_enabled'),
            'use_twist_stamped': LaunchConfiguration('use_twist_stamped'),
            'scan_topic': LaunchConfiguration('scan_topic'),
            'cmd_vel_topic': LaunchConfiguration('cmd_vel_topic'),
            'base_frame': LaunchConfiguration('base_frame'),
            'odom_frame': LaunchConfiguration('odom_frame'),
            'desired_distance': LaunchConfiguration('desired_distance'),
            'max_linear': LaunchConfiguration('max_linear'),
            'max_angular': LaunchConfiguration('max_angular'),
            'follow_mode': LaunchConfiguration('follow_mode'),
            'distance_mode': 'center',
            'leader_radius': 0.09,
        }],
    )

    return LaunchDescription([*args, follower])
