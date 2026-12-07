"""Start the LeKiwi base from config/base/lekiwi.yaml."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _spawn(context):
    from lekiwi_ros2.config_loader import load_base, node_parameters

    config_dir = LaunchConfiguration("config_dir").perform(context)
    base = load_base(config_dir)
    if not base["enabled"]:
        return [LogInfo(msg="[bringup] base/lekiwi: disabled")]
    params = node_parameters(base)
    driver = base["driver"]
    return [
        LogInfo(msg=f"[bringup] base/lekiwi: port={params.get('port_name')}"),
        Node(
            package=driver["package"],
            executable=driver["executable"],
            name=base["role"],
            output="screen",
            parameters=[params],
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    from lekiwi_ros2.config_loader import default_config_dir

    return LaunchDescription([
        DeclareLaunchArgument("config_dir", default_value=default_config_dir()),
        OpaqueFunction(function=_spawn),
    ])
