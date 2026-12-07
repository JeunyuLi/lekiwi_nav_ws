"""Start VINS-Fusion and live nvblox mapping on the Orbbec Gemini 335.

Source-tree slam.yaml selects modes/stereo.yaml or modes/stereo_imu.yaml.
slam.yaml holds both vins_estimator and nvblox_node. Shared parameters are in
base.yaml. The estimator matrices in base.yaml are not valid ROS parameter YAML,
so this launch writes only the nvblox_node section before starting nvblox.
Every mode starts laser_frame_router, which republishes flood IR frames.
This launch does not start the camera. /camera/imu comes from
robot_sensor_bringup's camera_imu_merger.

/visual_odom, /visual_slam_path, and /visual_keyframe are base_link in map.
vins_visual_odom publishes identity map -> odom and 6D odom -> base_link.
With loop closure, each new pose-graph stamp is published once on
/visual_keyframe. When slam.yaml enable_nvblox is true, nvblox integrates
/visual_odom with the routed laser-on depth and color, the same inputs
cuvslam_slam.launch.py passes. When it is false, only the odometry, the loop
path, and the keyframes are published.

Replay a bag with simulation time, including /tf_static, both camera_info
topics, and /camera/depth/metadata so laser-on depth can be routed:

    ros2 launch robot_slam_bringup VINS-Fusion_slam.launch.py use_sim_time:=true
    ros2 bag play data/rosbags/cuvslam_slam --clock
"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

_MODE_FILES = {
    "stereo": "modes/stereo.yaml",
    "stereo_imu": "modes/stereo_imu.yaml",
}

_SCALAR_KEYS = (
    "imu",
    "num_of_cam",
    "imu_topic",
    "image0_topic",
    "image1_topic",
    "cam0_calib",
    "cam1_calib",
    "image_width",
    "image_height",
    "use_gpu",
    "use_gpu_acc_flow",
    "use_gpu_ceres",
    "estimate_extrinsic",
    "multiple_thread",
    "max_cnt",
    "min_dist",
    "freq",
    "F_threshold",
    "show_track",
    "flow_back",
    "max_solver_time",
    "max_num_iterations",
    "keyframe_parallax",
    "acc_n",
    "gyr_n",
    "acc_w",
    "gyr_w",
    "g_norm",
    "estimate_td",
    "td",
    "load_previous_pose_graph",
    "save_image",
    "world_frame_id",
    "body_frame_id",
    "camera_frame_id",
)


def _source_config_dir() -> Path:
    """Workspace source vins config directory.

    ``install/<pkg>/share/robot_slam_bringup`` is four levels below the workspace.
    """
    share = Path(get_package_share_directory("robot_slam_bringup"))
    return share.parents[3] / "src" / "slam" / "robot_slam_bringup" / "config" / "vins"


def _workspace_root() -> Path:
    return Path(get_package_share_directory("robot_slam_bringup")).parents[3]


def _load_vins(path: Path) -> dict:
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    vins = data.get("vins_estimator", {}).get("ros__parameters")
    if not isinstance(vins, dict):
        raise RuntimeError(f"{path} 缺少 vins_estimator 配置")
    return vins


def _as_bool(text, fallback):
    if text is None or str(text).strip() == "":
        return bool(fallback)
    return str(text).strip().lower() in ("1", "true", "yes")


def _resolve_dir(text: str) -> Path:
    path = Path(text).expanduser()
    if not path.is_absolute():
        path = _workspace_root() / path
    return path


def _yaml_scalar(value):
    if isinstance(value, bool):
        return "1" if value else "0"
    if isinstance(value, str):
        return f'"{value}"'
    return str(value)


def _matrix_block(name, rows):
    if len(rows) != 4 or any(len(row) != 4 for row in rows):
        raise RuntimeError(f"{name} 必须是 4x4")
    flat = [float(value) for row in rows for value in row]
    lines = [
        f"{name}: !!opencv-matrix",
        "   rows: 4",
        "   cols: 4",
        "   dt: d",
        "   data: [" + ", ".join(f"{value:.8g}" for value in flat[:4]) + ",",
    ]
    for start in (4, 8):
        lines.append("           " + ", ".join(f"{value:.8g}" for value in flat[start:start + 4]) + ",")
    lines.append("           " + ", ".join(f"{value:.8g}" for value in flat[12:]) + "]")
    return "\n".join(lines)


def _camera_yaml(camera):
    return "\n".join([
        "%YAML:1.0",
        "---",
        "model_type: PINHOLE",
        f"camera_name: {camera['camera_name']}",
        "image_width: 640",
        "image_height: 480",
        "distortion_parameters:",
        f"   k1: {camera['k1']}",
        f"   k2: {camera['k2']}",
        f"   p1: {camera['p1']}",
        f"   p2: {camera['p2']}",
        "projection_parameters:",
        f"   fx: {camera['fx']}",
        f"   fy: {camera['fy']}",
        f"   cx: {camera['cx']}",
        f"   cy: {camera['cy']}",
        "",
    ])


def _write_nvblox_params(sources, output_path: Path) -> Path:
    """Write nvblox_node parameters as a ROS parameter file.

    base.yaml also contains estimator matrices. rcl rejects that file, so
    nvblox only receives the merged nvblox_node section.
    """
    merged = {}
    for path in sources:
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
        params = data.get("nvblox_node", {}).get("ros__parameters", {})
        if isinstance(params, dict):
            merged.update(params)
    if not merged:
        raise RuntimeError("nvblox_node 参数为空")
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(
        yaml.safe_dump(
            {"nvblox_node": {"ros__parameters": merged}},
            sort_keys=False,
        ),
        encoding="utf-8",
    )
    return output_path


def _write_vins_config(merged, output_dir: Path) -> Path:
    output_dir.mkdir(parents=True, exist_ok=True)
    (output_dir / "pose_graph").mkdir(parents=True, exist_ok=True)
    cameras = merged["cameras"]
    (output_dir / "left_ir_pinhole.yaml").write_text(
        _camera_yaml(cameras["left"]), encoding="utf-8"
    )
    (output_dir / "right_ir_pinhole.yaml").write_text(
        _camera_yaml(cameras["right"]), encoding="utf-8"
    )
    lines = ["%YAML:1.0", ""]
    for key in _SCALAR_KEYS:
        if key not in merged:
            continue
        lines.append(f"{key}: {_yaml_scalar(merged[key])}")
    lines.append(f'output_path: "{output_dir.as_posix()}/"')
    lines.append(_matrix_block("body_T_cam0", merged["body_T_cam0"]))
    lines.append(_matrix_block("body_T_cam1", merged["body_T_cam1"]))
    lines.append(
        f'pose_graph_save_path: "{(output_dir / "pose_graph").as_posix()}/"'
    )
    config_path = output_dir / "vins_config.yaml"
    config_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return config_path


def _spawn(context, *args, **kwargs):
    del args, kwargs
    config_dir = _source_config_dir()
    slam = _load_vins(config_dir / "slam.yaml")
    mode_arg = LaunchConfiguration("mode").perform(context).strip()
    mode = mode_arg or slam.get("odometry_mode")
    if mode not in _MODE_FILES:
        raise RuntimeError(
            "odometry_mode 必须是 stereo 或 stereo_imu，"
            f"读到 {mode!r}"
        )
    enable_loop = _as_bool(
        LaunchConfiguration("enable_loop").perform(context),
        slam.get("enable_loop", False),
    )
    enable_nvblox = _as_bool(
        LaunchConfiguration("enable_nvblox").perform(context),
        slam.get("enable_nvblox", True),
    )
    output_arg = LaunchConfiguration("output_dir").perform(context).strip()
    output_root = _resolve_dir(output_arg or slam["output_dir"])
    merged = {}
    merged.update(_load_vins(config_dir / "base.yaml"))
    merged.update(_load_vins(config_dir / _MODE_FILES[mode]))
    for key in (
        "world_frame_id",
        "body_frame_id",
        "camera_frame_id",
        "load_previous_pose_graph",
        "save_image",
    ):
        if key in slam:
            merged[key] = slam[key]
    config_path = _write_vins_config(merged, output_root / mode)

    use_sim_time = ParameterValue(
        LaunchConfiguration("use_sim_time"), value_type=bool
    )
    sim_time = {"use_sim_time": use_sim_time}
    actions = [
        Node(
            package="robot_slam_bringup",
            executable="laser_frame_router",
            name="laser_frame_router",
            output="screen",
            parameters=[sim_time],
        ),
        Node(
            package="vins",
            executable="vins_node",
            name="vins_estimator",
            output="screen",
            parameters=[sim_time],
            arguments=[str(config_path)],
            remappings=[
                ("imu_propagate", "/vins_estimator/imu_propagate"),
                ("path", "/vins_estimator/path"),
                ("odometry", "/vins_estimator/odometry"),
                ("point_cloud", "/vins_estimator/point_cloud"),
                ("margin_cloud", "/vins_estimator/margin_cloud"),
                ("key_poses", "/vins_estimator/key_poses"),
                ("camera_pose", "/vins_estimator/camera_pose"),
                ("camera_pose_visual", "/vins_estimator/camera_pose_visual"),
                ("keyframe_pose", "/vins_estimator/keyframe_pose"),
                ("keyframe_point", "/vins_estimator/keyframe_point"),
                ("extrinsic", "/vins_estimator/extrinsic"),
                ("image_track", "/vins_estimator/image_track"),
            ],
        ),
        Node(
            package="loop_fusion",
            executable="loop_fusion_node",
            name="loop_fusion",
            output="screen",
            condition=IfCondition("true" if enable_loop else "false"),
            parameters=[sim_time],
            arguments=[str(config_path)],
            remappings=[
                ("pose_graph_path", "/vins_estimator/pose_graph_path"),
            ],
        ),
        Node(
            package="robot_slam_bringup",
            executable="vins_visual_odom",
            name="vins_visual_odom",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "odom_topic": "/vins_estimator/odometry",
                "rect_topic": (
                    slam.get("rect_topic", "/odometry_rect") if enable_loop else ""
                ),
                "path_topic": (
                    "/vins_estimator/pose_graph_path"
                    if enable_loop
                    else "/vins_estimator/path"
                ),
                "base_frame": "base_link",
                "odom_frame": slam.get("odom_frame", "odom"),
                "publish_tf": _as_bool(slam.get("publish_tf", True), True),
                "imu_frame": "camera_gyro_optical_frame",
                "map_frame": "map",
                "keyframe_from_path": enable_loop,
            }],
        ),
    ]
    if enable_nvblox:
        nvblox_params = _write_nvblox_params(
            [config_dir / "base.yaml", config_dir / "slam.yaml"],
            output_root / "nvblox.yaml",
        )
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
                    "params_file": str(nvblox_params),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "depth_topic": "/camera/laser_on/depth",
                    "color_topic": "/camera/laser_on/color",
                }.items(),
            )
        )
    if _as_bool(LaunchConfiguration("start_imu_merger").perform(context), False):
        actions.append(
            Node(
                package="robot_sensor_bringup",
                executable="camera_imu_merger",
                name="camera_imu_merger",
                output="screen",
                parameters=[{
                    "use_sim_time": use_sim_time,
                    "gyro_topic": "/camera/gyro/sample",
                    "accel_topic": "/camera/accel/sample",
                    "imu_topic": "/camera/imu",
                    "sync_slop_ms": 4.0,
                }],
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use /clock. Set true when playing a bag with --clock.",
        ),
        DeclareLaunchArgument(
            "mode",
            default_value="",
            description="stereo or stereo_imu. Empty uses slam.yaml.",
        ),
        DeclareLaunchArgument(
            "enable_loop",
            default_value="",
            description="Start loop_fusion. Empty uses slam.yaml.",
        ),
        DeclareLaunchArgument(
            "enable_nvblox",
            default_value="",
            description="Start nvblox. Empty uses slam.yaml.",
        ),
        DeclareLaunchArgument(
            "output_dir",
            default_value="",
            description="Result root. Empty uses slam.yaml. Mode is appended.",
        ),
        DeclareLaunchArgument(
            "start_imu_merger",
            default_value="false",
            description="Merge /camera/gyro/sample and /camera/accel/sample into /camera/imu.",
        ),
        OpaqueFunction(function=_spawn),
    ])
