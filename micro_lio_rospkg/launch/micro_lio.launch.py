from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    port = LaunchConfiguration('port')
    tof_mode = LaunchConfiguration('tof_mode')
    calibration_file = LaunchConfiguration('calibration_file')
    base_frame = LaunchConfiguration('base_frame')
    laser_frame = LaunchConfiguration('laser_frame')
    imu_frame = LaunchConfiguration('imu_frame')
    imu_yaw = LaunchConfiguration('imu_yaw')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0', description='USB CDC device'),
        DeclareLaunchArgument('tof_mode', default_value='pointcloud', description='pointcloud or raw'),
        DeclareLaunchArgument(
            'calibration_file', default_value='', description='Optional sensor calibration binary; empty uses USB'),
        DeclareLaunchArgument('base_frame', default_value='mlio_link', description='ToF RX optical-axis frame'),
        DeclareLaunchArgument(
            'laser_frame', default_value='mlio_laser_link', description='ToF sensor frame'),
        DeclareLaunchArgument(
            'imu_frame', default_value='mlio_imu_link', description='IMU sensor frame'),
        DeclareLaunchArgument(
            'imu_yaw', default_value='0', description='IMU output yaw relative to ToF in radians'),
        Node(
            package='micro_lio_rospkg',
            executable='micro_lio_driver',
            name='micro_lio_driver',
            output='screen',
            parameters=[{
                'port': ParameterValue(port, value_type=str),
                'tof_mode': ParameterValue(tof_mode, value_type=str),
                'calibration_file': ParameterValue(calibration_file, value_type=str),
                'frame_id': ParameterValue(laser_frame, value_type=str),
                'imu_frame_id': ParameterValue(imu_frame, value_type=str),
            }],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='mlio_laser_tf',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--roll', '0', '--pitch', '0', '--yaw', '0',
                '--frame-id', base_frame, '--child-frame-id', laser_frame,
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='mlio_imu_tf',
            arguments=[
                '--x', '-0.004216', '--y', '0.005643', '--z', '-0.002885',
                '--roll', '0', '--pitch', '0', '--yaw', imu_yaw,
                '--frame-id', base_frame, '--child-frame-id', imu_frame,
            ],
        ),
    ])
