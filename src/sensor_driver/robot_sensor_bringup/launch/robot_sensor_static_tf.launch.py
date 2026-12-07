"""Publish every static transform from the robot sensor config."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _spawn(context):
    from robot_sensor_bringup.config_loader import load_static_transforms

    config_dir = LaunchConfiguration("config_dir").perform(context)
    transforms = load_static_transforms(config_dir)
    return [
        Node(
            package="robot_sensor_bringup",
            executable="static_tf_publisher",
            name="robot_sensor_static_tf",
            output="screen",
            parameters=[{
                "parent_frame": [item["parent_frame"] for item in transforms],
                "child_frame": [item["child_frame"] for item in transforms],
                "x": [float(item["x"]) for item in transforms],
                "y": [float(item["y"]) for item in transforms],
                "z": [float(item["z"]) for item in transforms],
                "roll": [float(item["roll"]) for item in transforms],
                "pitch": [float(item["pitch"]) for item in transforms],
                "yaw": [float(item["yaw"]) for item in transforms],
            }],
        )
    ]


def generate_launch_description() -> LaunchDescription:
    from robot_sensor_bringup.config_loader import default_config_dir

    return LaunchDescription([
        DeclareLaunchArgument("config_dir", default_value=default_config_dir()),
        OpaqueFunction(function=_spawn),
    ])
