"""Nav2 for either Cartographer or cuVSLAM localization.

The matching localization launch already publishes ``/map`` and
``map -> odom``. This launch does not start a second map server, the
camera, SLAM, nvblox, or the base.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_SLAM_PARAMS = {
    "cartographer": "cartographer.yaml",
    "cuvslam": "cuvslam.yaml",
}


def _launch(context, *args, **kwargs):
    slam = LaunchConfiguration("slam").perform(context).strip()
    params_name = _SLAM_PARAMS.get(slam)
    if params_name is None:
        choices = ", ".join(sorted(_SLAM_PARAMS))
        raise RuntimeError(
            f"slam 必须是 {choices} 之一，读到 {slam!r}。"
        )
    share = Path(get_package_share_directory("robot_navigation_bringup"))
    params_file = str(share / "config" / params_name)
    bt_xml = str(share / "config" / "navigate_to_pose.xml")
    use_sim_time = LaunchConfiguration("use_sim_time")
    common = [params_file, {"use_sim_time": use_sim_time}]
    return [
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            ros_arguments=["--log-level", "warn"],
            parameters=common,
            remappings=[("/cmd_vel", "/cmd_vel_nav")],
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=common,
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=common,
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[*common, {"default_nav_to_pose_bt_xml": bt_xml}],
        ),
        Node(
            package="nav2_waypoint_follower",
            executable="waypoint_follower",
            name="waypoint_follower",
            output="screen",
            parameters=common,
        ),
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            parameters=common,
            remappings=[
                ("/cmd_vel", "/cmd_vel_nav"),
                ("/cmd_vel_smoothed", "/cmd_vel"),
            ],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "autostart": True,
                "bond_timeout": 4.0,
                "node_names": [
                    "controller_server",
                    "planner_server",
                    "behavior_server",
                    "bt_navigator",
                    "waypoint_follower",
                    "velocity_smoother",
                ],
            }],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("slam", default_value="cartographer"),
        OpaqueFunction(function=_launch),
    ])
