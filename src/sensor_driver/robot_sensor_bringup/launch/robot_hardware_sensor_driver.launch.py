"""Start every enabled sensor driver from the robot sensor config.

Orbbec cameras are included from ``orbbec_camera``'s own launch file.
LD06 is started as a plain node. ``ld06.launch.py`` is not included,
because that file also publishes ``base_link -> base_laser``.
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _imu_merger_node(camera):
    """Merge /<camera>/gyro/sample and /<camera>/accel/sample into /<camera>/imu."""
    from robot_sensor_bringup.config_loader import imu_merger_enabled, imu_merger_topic

    if not imu_merger_enabled(camera):
        return None
    params = (camera.get("driver") or {}).get("params") or {}
    camera_name = params.get("camera_name") or camera["role"]
    prefix = f"/{camera_name}"
    return Node(
        package="robot_sensor_bringup",
        executable="camera_imu_merger",
        name=f"{camera_name}_imu_merger",
        output="screen",
        parameters=[{
            "gyro_topic": f"{prefix}/gyro/sample",
            "accel_topic": f"{prefix}/accel/sample",
            "imu_topic": imu_merger_topic(camera),
        }],
    )


def _spawn(context):
    from ament_index_python.packages import get_package_share_directory

    from robot_sensor_bringup.config_loader import (
        enabled_cameras,
        enabled_lidars,
        imu_merger_enabled,
        orbbec_launch_args,
        orbbec_launch_path,
    )

    config_dir = LaunchConfiguration("config_dir").perform(context)
    actions = []
    orbbec_share = Path(get_package_share_directory("orbbec_camera"))
    for camera in enabled_cameras(config_dir):
        args = orbbec_launch_args(camera)
        launch_file = orbbec_share / "launch" / orbbec_launch_path(camera)
        merger_on = imu_merger_enabled(camera)
        actions.append(LogInfo(
            msg=(
                f"[bringup] orbbec/{camera['role']}: "
                f"enable_laser: {args.get('enable_laser', 'true')}, "
                f"camera_imu_merger: {'on' if merger_on else 'off'}"
            )
        ))
        actions.append(GroupAction(
            scoped=True,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(launch_file)),
                    launch_arguments=args.items(),
                )
            ],
        ))
        merger = _imu_merger_node(camera)
        if merger is not None:
            actions.append(merger)
    for lidar in enabled_lidars(config_dir):
        driver = lidar["driver"]
        actions.append(LogInfo(
            msg=f"[bringup] lidar/{lidar['role']}: port={driver['parameters'].get('port_name')}"
        ))
        actions.append(Node(
            package=driver["package"],
            executable=driver["executable"],
            name=lidar["role"],
            output="screen",
            parameters=[driver["parameters"]],
        ))
    return actions


def generate_launch_description() -> LaunchDescription:
    from robot_sensor_bringup.config_loader import default_config_dir

    return LaunchDescription([
        DeclareLaunchArgument("config_dir", default_value=default_config_dir()),
        OpaqueFunction(function=_spawn),
    ])
