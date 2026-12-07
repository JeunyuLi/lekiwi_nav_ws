"""Start cartographer_node and the occupancy grid from a Lua file in this package."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _spawn(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration('use_sim_time')
    config_dir = LaunchConfiguration('configuration_directory').perform(context)
    basename = LaunchConfiguration('configuration_basename').perform(context)
    load_state = LaunchConfiguration('load_state_filename').perform(context).strip()
    resolution = LaunchConfiguration('resolution').perform(context)
    publish_period = LaunchConfiguration('publish_period_sec').perform(context)
    scan = LaunchConfiguration('scan_topic').perform(context)
    imu = LaunchConfiguration('imu_topic').perform(context)

    arguments = [
        '-configuration_directory', config_dir,
        '-configuration_basename', basename,
    ]
    if load_state:
        arguments += ['-load_state_filename', load_state]

    return [
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=arguments,
            remappings=[('scan', scan), ('imu', imu)],
        ),
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '-resolution', resolution,
                '-publish_period_sec', publish_period,
            ],
        ),
    ]


def generate_launch_description():
    default_config = PathJoinSubstitution([
        FindPackageShare('robot_slam_bringup'), 'config', 'cartographer',
    ])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('imu_topic', default_value='/camera/imu'),
        DeclareLaunchArgument('configuration_directory', default_value=default_config),
        DeclareLaunchArgument('configuration_basename'),
        DeclareLaunchArgument('load_state_filename', default_value=''),
        DeclareLaunchArgument('resolution', default_value='0.05'),
        DeclareLaunchArgument('publish_period_sec', default_value='1.0'),
        OpaqueFunction(function=_spawn),
    ])
