"""Start cuVSLAM without nvblox, then assemble a dense keyframe point cloud.

Includes cuvslam_slam.launch.py with enable_nvblox:=false, so cuvslam_node and
laser_frame_router run and nvblox does not. Does not start the camera.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    cuvslam_launch = PathJoinSubstitution([
        FindPackageShare("robot_slam_bringup"), "launch", "cuvslam_slam.launch.py"
    ])
    dense_config = PathJoinSubstitution([
        FindPackageShare("dense_mapping"), "config", "dense_mapping.yaml"
    ])
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(cuvslam_launch),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "enable_nvblox": "false",
            }.items(),
        ),
        Node(
            package="dense_mapping",
            executable="dense_mapping_node",
            name="dense_mapping",
            output="screen",
            parameters=[dense_config, {"use_sim_time": use_sim_time}],
        ),
    ])
