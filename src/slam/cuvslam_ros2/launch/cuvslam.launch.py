"""Start cuVSLAM odometry on the Orbbec Gemini 335.

odometry_mode rgbd needs color, depth, and camera_info.
odometry_mode stereo needs left/right IR and no IMU.
odometry_mode stereo_imu needs left/right IR, accel, and gyro.
Requires robot_sensor_bringup. This launch does not start the camera.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('odometry_mode', default_value='rgbd'),
        DeclareLaunchArgument('use_compressed', default_value='true'),
        DeclareLaunchArgument('reliable_qos', default_value='true'),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        DeclareLaunchArgument('provide_odom_frame', default_value='true'),
        DeclareLaunchArgument('warmup_frames', default_value='30'),
        DeclareLaunchArgument(
            'color_topic', default_value='/camera/color/image_raw/compressed'),
        DeclareLaunchArgument(
            'depth_topic', default_value='/camera/depth/image_raw/compressedDepth'),
        DeclareLaunchArgument(
            'camera_info_topic', default_value='/camera/color/camera_info'),
        DeclareLaunchArgument(
            'camera_optical_frame', default_value='camera_color_optical_frame'),
        Node(
            package='cuvslam_ros2',
            executable='cuvslam_node',
            name='cuvslam_node',
            output='screen',
            parameters=[{
                'odometry_mode': LaunchConfiguration('odometry_mode'),
                'use_compressed': ParameterValue(
                    LaunchConfiguration('use_compressed'), value_type=bool),
                'reliable_qos': ParameterValue(
                    LaunchConfiguration('reliable_qos'), value_type=bool),
                'publish_tf': ParameterValue(
                    LaunchConfiguration('publish_tf'), value_type=bool),
                'provide_odom_frame': ParameterValue(
                    LaunchConfiguration('provide_odom_frame'), value_type=bool),
                'warmup_frames': ParameterValue(
                    LaunchConfiguration('warmup_frames'), value_type=int),
                'color_topic': LaunchConfiguration('color_topic'),
                'depth_topic': LaunchConfiguration('depth_topic'),
                'camera_info_topic': LaunchConfiguration('camera_info_topic'),
                'camera_optical_frame': LaunchConfiguration('camera_optical_frame'),
            }],
        ),
    ])
