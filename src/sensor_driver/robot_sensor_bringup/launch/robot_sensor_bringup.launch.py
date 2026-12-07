"""Start enabled sensor drivers and the robot model."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    from robot_sensor_bringup.config_loader import default_config_dir

    share = get_package_share_directory("robot_sensor_bringup")
    config_dir = LaunchConfiguration("config_dir")
    launch_arguments = {"config_dir": config_dir}.items()

    def include(name: str) -> IncludeLaunchDescription:
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", name)),
            launch_arguments=launch_arguments,
        )

    description_share = get_package_share_directory("lekiwi_description")
    return LaunchDescription([
        DeclareLaunchArgument("config_dir", default_value=default_config_dir()),
        include("robot_hardware_sensor_driver.launch.py"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(description_share, "launch", "description.launch.py")
            ),
        ),
    ])
