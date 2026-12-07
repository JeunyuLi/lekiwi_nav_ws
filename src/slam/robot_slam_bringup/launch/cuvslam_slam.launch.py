"""Start cuVSLAM SLAM and, when slam.yaml enable_nvblox is true, nvblox mapping.

Publishes continuous odom -> base_link. Loop closure jumps only on map -> odom.

Source-tree slam.yaml odometry_mode selects modes/rgbd.yaml, modes/stereo.yaml, or modes/stereo_imu.yaml.
Every mode starts laser_frame_router. nvblox integrates the routed laser-on depth only when enabled.
base.yaml, the mode file, and slam.yaml are read from the source tree.
Requires robot_sensor_bringup. This launch does not start the camera.
"""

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


def _source_config_dir() -> Path:
    """Workspace source cuvslam config directory.

    ``install/<pkg>/share/robot_slam_bringup`` is four levels below the workspace.
    """
    share = Path(get_package_share_directory("robot_slam_bringup"))
    return share.parents[3] / "src" / "slam" / "robot_slam_bringup" / "config" / "cuvslam"


def _source_slam_yaml() -> Path:
    return _source_config_dir() / "slam.yaml"


def _node_parameters(config_path: Path, node_name: str) -> dict:
    data = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    params = data.get(node_name, {}).get("ros__parameters", {})
    if not isinstance(params, dict):
        return {}
    return dict(params)


def _as_bool(text, fallback):
    if text is None or str(text).strip() == "":
        return bool(fallback)
    return str(text).strip().lower() in ("1", "true", "yes")


def _odometry_mode(config_path: Path) -> str:
    data = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    mode = (
        data.get("cuvslam_node", {})
        .get("ros__parameters", {})
        .get("odometry_mode")
    )
    if mode not in _MODE_FILES:
        raise RuntimeError(
            "odometry_mode 必须是 rgbd、stereo 或 stereo_imu，"
            f"读到 {mode!r}，文件 {config_path}"
        )
    return mode


def _spawn(context, *args, **kwargs):
    del args, kwargs
    use_sim_time = ParameterValue(
        LaunchConfiguration("use_sim_time"), value_type=bool
    )
    config_dir = _source_config_dir()
    slam = _source_slam_yaml()
    mode = _odometry_mode(slam)
    slam_params = _node_parameters(slam, "cuvslam_node")
    enable_nvblox = _as_bool(
        LaunchConfiguration("enable_nvblox").perform(context),
        slam_params.get("enable_nvblox", True),
    )
    slam_params.pop("enable_nvblox", None)
    actions = [
        Node(
            package="cuvslam_ros2",
            executable="cuvslam_node",
            name="cuvslam_node",
            output="screen",
            parameters=[
                str(config_dir / "base.yaml"),
                str(config_dir / _MODE_FILES[mode]),
                slam_params,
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
    if enable_nvblox:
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
                    "params_file": str(slam),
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
            description="Start nvblox. Empty uses slam.yaml.",
        ),
        OpaqueFunction(function=_spawn),
    ])
