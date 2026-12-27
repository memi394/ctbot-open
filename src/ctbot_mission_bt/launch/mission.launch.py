"""Mission BT'yi tek başına başlat (Nav2 sunucuları zaten ayakta olmalı).

Kullanım:
  ros2 launch ctbot_mission_bt mission.launch.py
  ros2 launch ctbot_mission_bt mission.launch.py use_sim_time:=false
  ros2 launch ctbot_mission_bt mission.launch.py \
      waypoints_file:=/yol/waypoints.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ctbot_mission_bt')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'bt_xml',
            default_value=os.path.join(pkg, 'behavior_trees', 'waypoint_mission.xml')),
        DeclareLaunchArgument(
            'waypoints_file',
            default_value=os.path.join(pkg, 'config', 'waypoints.yaml')),
        DeclareLaunchArgument('return_home', default_value='false'),
        DeclareLaunchArgument('on_failure', default_value='retry'),
        DeclareLaunchArgument('max_retries', default_value='2'),
        DeclareLaunchArgument('enable_groot_monitoring', default_value='true'),
        DeclareLaunchArgument('groot_server_port', default_value='1667'),
        Node(
            package='ctbot_mission_bt',
            executable='mission_bt_node',
            name='ctbot_mission_bt',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'bt_xml': LaunchConfiguration('bt_xml'),
                'waypoints_file': LaunchConfiguration('waypoints_file'),
                'return_home': LaunchConfiguration('return_home'),
                'on_failure': LaunchConfiguration('on_failure'),
                'max_retries': LaunchConfiguration('max_retries'),
                'enable_groot_monitoring':
                    LaunchConfiguration('enable_groot_monitoring'),
                'groot_server_port': LaunchConfiguration('groot_server_port'),
            }],
        ),
    ])
