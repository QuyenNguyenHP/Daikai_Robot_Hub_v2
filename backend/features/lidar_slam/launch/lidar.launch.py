"""RPLIDAR A2M12 driver, base_link -> laser transform and laser odometry.

The Hub worker republishes /scan as /scan_filtered without self-hits; rf2o
turns consecutive filtered scans into /odom_rf2o, because the humanoid publishes
no wheel odometry. The Hub worker combines it with the robot IMU heading and
publishes /odom and odom -> base_link (imu_odometry.py).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = {name: LaunchConfiguration(name) for name in ('serial_port', 'x', 'y', 'z', 'yaw', 'roll')}
    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='1.30'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('roll', default_value='0.0'),
        Node(package='sllidar_ros2', executable='sllidar_node', name='sllidar', output='screen',
             parameters=[{'channel_type': 'serial', 'serial_port': args['serial_port'],
                          'serial_baudrate': 256000, 'frame_id': 'laser', 'inverted': False,
                          'angle_compensate': True, 'scan_mode': 'Sensitivity'}]),
        # static_transform_publisher x y z yaw pitch roll parent child (Foxy argument order)
        Node(package='tf2_ros', executable='static_transform_publisher', name='base_to_laser',
             arguments=[args['x'], args['y'], args['z'], args['yaw'], '0', args['roll'], 'base_link', 'laser']),
        # rf2o warns at 10 Hz until the first scan arrives; keep its errors only.
        Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node', name='rf2o_laser_odometry',
             output='screen', arguments=['--ros-args', '--log-level', 'error'],
             parameters=[{'laser_scan_topic': '/scan_filtered', 'odom_topic': '/odom_rf2o', 'publish_tf': False,
                          'base_frame_id': 'base_link', 'odom_frame_id': 'odom', 'init_pose_from_topic': '',
                          'freq': 10.0}]),
    ])
