"""SLAM with slam_toolbox (online async) on /scan_filtered; publishes /map and map -> odom."""
from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node

CONFIG = Path(__file__).resolve().parent / 'config'


def generate_launch_description():
    return LaunchDescription([
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             output='screen', parameters=[str(CONFIG / 'slam_toolbox.yaml')]),
    ])
