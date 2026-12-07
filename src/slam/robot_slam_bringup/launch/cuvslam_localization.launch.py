"""Localize with cuVSLAM on the active map.

Same node as mapping. enable_slam stays on, auto_localize is on, and
map_folder defaults to robot_maps/cuvslam/active_map. The search center is
initial_pose.json in that folder, or a later /initialpose. base.yaml, the mode
file, and localization.yaml are read from the source tree. map_server
publishes active_map/nvblox_map.yaml on /map. The on-disk map is not
rewritten unless /cuvslam/save_map is called.

Every mode starts laser_frame_router. The router feeds laser-off IR to
cuVSLAM and laser-on depth to nvblox. nvblox starts for stereo_imu when
localization.yaml enable_nvblox is true, integrates that depth with
/visual_odom, and publishes /nvblox/esdf_costmap.
"""

import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

_MODE_FILES = {
    "rgbd": "modes/rgbd.yaml",
    "stereo": "modes/stereo.yaml",
    "stereo_imu": "modes/stereo_imu.yaml",
}

def default_active_map_folder() -> str:
    """Source-tree active map directory.

    ``install/<pkg>/share/robot_slam_bringup`` is four levels below the workspace.
    """
    share = Path(get_package_share_directory("robot_slam_bringup"))
    workspace = share.parents[3]
    return str(
        workspace / "src" / "slam" / "robot_maps" / "cuvslam" / "active_map"
    )


def _as_bool(text, fallback):
    if text is None or str(text).strip() == "":
        return bool(fallback)
    return str(text).strip().lower() in ("1", "true", "yes")


def _launch(context, *args, **kwargs):
    map_folder = LaunchConfiguration("map_folder").perform(context).strip()
    map_dir = Path(os.path.expanduser(map_folder))
    data_mdb = map_dir / "data.mdb"
    pose_json = map_dir / "initial_pose.json"
    if not map_dir.is_dir() or not data_mdb.is_file() or data_mdb.stat().st_size == 0:
        raise RuntimeError(
            "定位地图不存在: "
            f"{map_folder or '(空)'}。"
            "先运行 src/slam/robot_maps/cuvslam/set_active_map.sh，"
            "或传入 map_folder。"
        )
    if not pose_json.is_file():
        raise RuntimeError(
            f"定位位姿不存在: {pose_json}。generate_map.sh 需要同时保存 initial_pose.json。"
        )
    grid_yaml = map_dir / "nvblox_map.yaml"
    if not grid_yaml.is_file():
        raise RuntimeError(
            f"定位栅格不存在: {grid_yaml}。generate_map.sh 需要同时保存 nvblox_map.yaml。"
        )

    share = Path(get_package_share_directory("robot_slam_bringup"))
    config_dir = share.parents[3] / "src" / "slam" / "robot_slam_bringup" / "config" / "cuvslam"
    mode = config_dir / "localization.yaml"
    data = yaml.safe_load(mode.read_text(encoding="utf-8")) or {}
    odometry_mode = (
        data.get("cuvslam_node", {})
        .get("ros__parameters", {})
        .get("odometry_mode")
    )
    if odometry_mode not in _MODE_FILES:
        raise RuntimeError(
            "odometry_mode 必须是 rgbd、stereo 或 stereo_imu，"
            f"读到 {odometry_mode!r}，文件 {mode}"
        )
    cuvslam_params = dict(
        data.get("cuvslam_node", {}).get("ros__parameters", {}) or {}
    )
    enable_nvblox = _as_bool(
        LaunchConfiguration("enable_nvblox").perform(context),
        cuvslam_params.get("enable_nvblox", True),
    )
    cuvslam_params.pop("enable_nvblox", None)
    use_sim_time = ParameterValue(
        LaunchConfiguration("use_sim_time"), value_type=bool
    )
    actions = [
        Node(
            package="cuvslam_ros2",
            executable="cuvslam_node",
            name="cuvslam_node",
            output="screen",
            parameters=[
                str(config_dir / "base.yaml"),
                str(config_dir / _MODE_FILES[odometry_mode]),
                cuvslam_params,
                {
                    "map_folder": str(map_dir),
                    "use_sim_time": use_sim_time,
                },
            ],
        ),
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[
                str(mode),
                {
                    "yaml_filename": str(grid_yaml),
                    "use_sim_time": use_sim_time,
                },
            ],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            output="screen",
            parameters=[
                str(mode),
                {"use_sim_time": use_sim_time},
            ],
        ),
    ]
    actions.append(
        Node(
            package="robot_slam_bringup",
            executable="laser_frame_router",
            name="laser_frame_router",
            output="screen",
        )
    )
    if odometry_mode == "stereo_imu" and enable_nvblox:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare("nvblox_ros2"),
                        "launch",
                        "nvblox_mapping.launch.py",
                    ])
                ),
                launch_arguments={
                    "base_params_file": str(config_dir / "base.yaml"),
                    "params_file": str(config_dir / "localization.yaml"),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "ground_constrain": "true",
                    "depth_topic": "/camera/laser_on/depth",
                    "color_topic": "/camera/laser_on/color",
                }.items(),
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "enable_nvblox",
            default_value="",
            description="Start nvblox for stereo_imu. Empty uses localization.yaml.",
        ),
        DeclareLaunchArgument("map_folder", default_value=default_active_map_folder()),
        OpaqueFunction(function=_launch),
    ])
