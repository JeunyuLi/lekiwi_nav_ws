"""2D mapping from /scan and /camera/imu. Publishes /map and map -> odom -> base_link."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('robot_slam_bringup')
    default_config = PathJoinSubstitution([pkg, 'config', 'cartographer'])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('imu_topic', default_value='/camera/imu'),
        DeclareLaunchArgument('configuration_directory', default_value=default_config),
        DeclareLaunchArgument('resolution', default_value='0.05'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([pkg, 'launch', 'include', 'cartographer.launch.py'])
            ),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'scan_topic': LaunchConfiguration('scan_topic'),
                'imu_topic': LaunchConfiguration('imu_topic'),
                'configuration_directory': LaunchConfiguration('configuration_directory'),
                'configuration_basename': 'mapping.lua',
                'resolution': LaunchConfiguration('resolution'),
            }.items(),
        ),
    ])
