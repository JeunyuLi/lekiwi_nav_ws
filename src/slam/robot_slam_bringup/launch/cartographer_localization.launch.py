"""2D localization on the active map.

The saved pgm is published on ``/map`` by map_server. Cartographer still
matches scans against the frozen pbstream, but its occupancy-grid node is
not started, so the new localization submaps do not appear as a new map.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def default_active_pbstream() -> str:
    """Source-tree active map.

    ``install/<pkg>/share/robot_slam_bringup`` is four levels below the workspace.
    """
    share = Path(get_package_share_directory("robot_slam_bringup"))
    workspace = share.parents[3]
    return str(
        workspace
        / "src"
        / "slam"
        / "robot_maps"
        / "cartographer"
        / "active_map"
        / "my_robot_map.pbstream"
    )


def _launch(context, *args, **kwargs):
    filename = LaunchConfiguration("load_state_filename").perform(context).strip()
    pbstream = Path(filename)
    yaml_path = pbstream.with_suffix(".yaml")
    if not filename or not pbstream.is_file():
        raise RuntimeError(
            "定位地图不存在: "
            f"{filename or '(空)'}。"
            "先运行 src/slam/robot_maps/cartographer/set_active_map.sh，"
            "或传入 load_state_filename。"
        )
    if not yaml_path.is_file():
        raise RuntimeError(
            f"定位栅格不存在: {yaml_path}。generate_map.sh 需要同时生成 pgm 和 yaml。"
        )

    use_sim_time = LaunchConfiguration("use_sim_time")
    config_dir = LaunchConfiguration("configuration_directory").perform(context)
    scan = LaunchConfiguration("scan_topic").perform(context)
    imu = LaunchConfiguration("imu_topic").perform(context)
    return [
        Node(
            package="cartographer_ros",
            executable="cartographer_node",
            name="cartographer_node",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
            arguments=[
                "-configuration_directory", config_dir,
                "-configuration_basename", "localization.lua",
                "-load_state_filename", filename,
            ],
            remappings=[("scan", scan), ("imu", imu)],
        ),
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[{
                "yaml_filename": str(yaml_path),
                "use_sim_time": use_sim_time,
            }],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            output="screen",
            parameters=[{
                "node_names": ["map_server"],
                "use_sim_time": use_sim_time,
                "autostart": True,
                "bond_timeout": 4.0,
            }],
        ),
    ]


def generate_launch_description():
    pkg = FindPackageShare("robot_slam_bringup")
    default_config = PathJoinSubstitution([pkg, "config", "cartographer"])
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("scan_topic", default_value="/scan"),
        DeclareLaunchArgument("imu_topic", default_value="/camera/imu"),
        DeclareLaunchArgument("configuration_directory", default_value=default_config),
        DeclareLaunchArgument("load_state_filename", default_value=default_active_pbstream()),
        OpaqueFunction(function=_launch),
    ])
