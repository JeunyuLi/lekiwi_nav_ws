"""Start cuVSLAM and, when reconstruction.yaml enable_nvblox is true, nvblox.

Same nodes and laser routing as cuvslam_slam.launch.py. Every mode starts
laser_frame_router. nvblox integrates the routed laser-on depth only when
enabled. reconstruction.yaml odometry_mode selects the sensor mode file.
Shared parameters stay in base.yaml. nvblox keeps the full /visual_odom pose,
including height and pitch, because reconstruction.yaml sets
ground_constrain to false.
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


def _source_reconstruction_yaml() -> Path:
    return _source_config_dir() / "reconstruction.yaml"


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
    reconstruction = _source_reconstruction_yaml()
    mode = _odometry_mode(reconstruction)
    task_params = _node_parameters(reconstruction, "cuvslam_node")
    enable_nvblox = _as_bool(
        LaunchConfiguration("enable_nvblox").perform(context),
        task_params.get("enable_nvblox", True),
    )
    task_params.pop("enable_nvblox", None)
    actions = [
        Node(
            package="cuvslam_ros2",
            executable="cuvslam_node",
            name="cuvslam_node",
            output="screen",
            parameters=[
                str(config_dir / "base.yaml"),
                str(config_dir / _MODE_FILES[mode]),
                task_params,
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
                    "params_file": str(reconstruction),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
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
            description="Start nvblox. Empty uses reconstruction.yaml.",
        ),
        OpaqueFunction(function=_spawn),
    ])
