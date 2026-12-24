"""Nav2 on a saved map: map_server + amcl (map -> odom) and the navigation servers.

Two map servers: map_server publishes the clean saved map on /map for amcl
(the lidar cannot see keep-out zones, so they must not be in amcl's map);
nav_map_server publishes the same map with keep-out zones painted as walls on
/nav_map for the global costmap, so planned paths go around the zones.

rf2o (lidar.launch.py) supplies odom -> base_link. controller_server publishes
/cmd_vel; the Hub, not ROS, decides whether a velocity reaches the robot.
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONFIG = Path(__file__).resolve().parent / 'config'
PARAMS = str(CONFIG / 'nav2.yaml')
BT = str(CONFIG / 'navigate_no_spin.xml')


def generate_launch_description():
    map_file = LaunchConfiguration('map')
    nav_map_file = LaunchConfiguration('nav_map')
    x, y, yaw = (LaunchConfiguration(n) for n in ('initial_x', 'initial_y', 'initial_yaw'))
    lifecycle = lambda name, nodes: Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager', name=name, output='screen',
        parameters=[{'use_sim_time': False, 'autostart': True, 'node_names': nodes,
                     'bond_timeout': 4.0}])
    return LaunchDescription([
        DeclareLaunchArgument('map'),
        DeclareLaunchArgument('nav_map'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[PARAMS, {'yaml_filename': map_file}]),
        Node(package='nav2_map_server', executable='map_server', name='nav_map_server', output='screen',
             parameters=[{'use_sim_time': False, 'yaml_filename': nav_map_file, 'topic_name': 'nav_map',
                          'frame_id': 'map'}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[PARAMS, {'initial_pose.x': x, 'initial_pose.y': y, 'initial_pose.yaw': yaw}]),
        lifecycle('lifecycle_manager_localization', ['map_server', 'nav_map_server', 'amcl']),
        Node(package='nav2_controller', executable='controller_server', output='screen', parameters=[PARAMS]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='screen', parameters=[PARAMS]),
        Node(package='nav2_recoveries', executable='recoveries_server', name='recoveries_server', output='screen', parameters=[PARAMS]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', output='screen',
             parameters=[PARAMS, {'default_bt_xml_filename': BT}]),
        lifecycle('lifecycle_manager_navigation', ['controller_server', 'planner_server', 'recoveries_server', 'bt_navigator']),
    ])
