"""Start the nvblox mapper on the Orbbec Gemini 335.

Requires robot_sensor_bringup and cuvslam_ros2. This launch does not start
the camera, the static TF, or cuVSLAM. Parameters load in order:
base_params_file, params_file, then launch overrides. A non-empty params_file
replaces the built-in parameter dictionary.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _spawn(context, *args, **kwargs):
    params_file = LaunchConfiguration("params_file").perform(context).strip()
    base_params_file = LaunchConfiguration("base_params_file").perform(context).strip()
    use_sim_time = ParameterValue(
        LaunchConfiguration("use_sim_time"), value_type=bool
    )
    ground_constrain_text = LaunchConfiguration("ground_constrain").perform(context).strip()
    files = []
    if base_params_file:
        files.append(base_params_file)
    if params_file:
        files.append(params_file)
        overlay = {"use_sim_time": use_sim_time}
        if ground_constrain_text:
            # Keep the LaunchConfiguration so Jazzy coerces "true"/"false".
            # A performed string is a scalar and fails the bool type check.
            overlay["ground_constrain"] = ParameterValue(
                LaunchConfiguration("ground_constrain"), value_type=bool
            )
        depth_topic = LaunchConfiguration("depth_topic").perform(context).strip()
        color_topic = LaunchConfiguration("color_topic").perform(context).strip()
        if depth_topic:
            overlay["depth_topic"] = depth_topic
        if color_topic:
            overlay["color_topic"] = color_topic
        parameters = files + [overlay]
    else:
        depth_topic = (
            LaunchConfiguration("depth_topic").perform(context).strip()
            or "/camera/depth/image_raw"
        )
        color_topic = (
            LaunchConfiguration("color_topic").perform(context).strip()
            or "/camera/color/image_raw"
        )
        ground_constrain = (
            ParameterValue(LaunchConfiguration("ground_constrain"), value_type=bool)
            if ground_constrain_text
            else True
        )
        parameters = files + [{
            "use_sim_time": use_sim_time,
            "ground_constrain": ground_constrain,
            "voxel_size": ParameterValue(
                LaunchConfiguration("voxel_size"), value_type=float),
            "max_integration_distance": ParameterValue(
                LaunchConfiguration("max_integration_distance"), value_type=float),
            "slice_height": ParameterValue(
                LaunchConfiguration("slice_height"), value_type=float),
            "grid_publish_rate": ParameterValue(
                LaunchConfiguration("grid_publish_rate"), value_type=float),
            "mesh_publish_rate": ParameterValue(
                LaunchConfiguration("mesh_publish_rate"), value_type=float),
            "esdf_publish_rate": ParameterValue(
                LaunchConfiguration("esdf_publish_rate"), value_type=float),
            "esdf_slice_min_height": ParameterValue(
                LaunchConfiguration("esdf_slice_min_height"), value_type=float),
            "esdf_slice_max_height": ParameterValue(
                LaunchConfiguration("esdf_slice_max_height"), value_type=float),
            "reliable_qos": ParameterValue(
                LaunchConfiguration("reliable_qos"), value_type=bool),
            "save_name": LaunchConfiguration("save_name"),
            "depth_topic": depth_topic,
            "color_topic": color_topic,
            "depth_info_topic": LaunchConfiguration("depth_info_topic"),
            "color_info_topic": LaunchConfiguration("color_info_topic"),
            "camera_optical_frame": LaunchConfiguration("camera_optical_frame"),
            "odom_topic": LaunchConfiguration("odom_topic"),
        }]
    return [
        Node(
            package="nvblox_ros2",
            executable="nvblox_node",
            name="nvblox_node",
            output="screen",
            parameters=parameters,
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("base_params_file", default_value=""),
        DeclareLaunchArgument("params_file", default_value=""),
        DeclareLaunchArgument("ground_constrain", default_value=""),
        DeclareLaunchArgument("voxel_size", default_value="0.05"),
        DeclareLaunchArgument("max_integration_distance", default_value="5.0"),
        DeclareLaunchArgument("slice_height", default_value="0.1"),
        DeclareLaunchArgument("grid_publish_rate", default_value="1.0"),
        DeclareLaunchArgument("mesh_publish_rate", default_value="0.5"),
        DeclareLaunchArgument("esdf_publish_rate", default_value="1.0"),
        DeclareLaunchArgument("esdf_slice_min_height", default_value="-0.1"),
        DeclareLaunchArgument("esdf_slice_max_height", default_value="1.5"),
        DeclareLaunchArgument("save_name", default_value="nvblox_map"),
        DeclareLaunchArgument("reliable_qos", default_value="true"),
        DeclareLaunchArgument("depth_topic", default_value=""),
        DeclareLaunchArgument("color_topic", default_value=""),
        DeclareLaunchArgument(
            "depth_info_topic", default_value="/camera/depth/camera_info"),
        DeclareLaunchArgument(
            "color_info_topic", default_value="/camera/color/camera_info"),
        DeclareLaunchArgument(
            "camera_optical_frame", default_value="camera_color_optical_frame"),
        DeclareLaunchArgument("odom_topic", default_value="/visual_odom"),
        OpaqueFunction(function=_spawn),
    ])
