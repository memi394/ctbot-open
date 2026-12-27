"""Simülasyonda tam yığın: Gazebo + robot + lokalizasyon + Nav2 + RViz.

Kullanım:
  ros2 launch ctbot bringup.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ctbot')
    launch_dir = os.path.join(pkg, 'launch')
    rviz_config = os.path.join(pkg, 'config', 'rviz.rviz')

    ctr_arg = DeclareLaunchArgument('controller', default_value='rpp')
    map_arg = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(pkg, 'maps', 'sample_map.yaml'),
        description='AMCL için harita yaml dosyası')
    route_arg = DeclareLaunchArgument(
        'waypoints_file',
        default_value=os.path.join(
            get_package_share_directory('ctbot_mission_bt'),
            'config', 'waypoints.yaml'),
        description='Waypoint senaryosu YAML dosyası')
    bt_xml_arg = DeclareLaunchArgument(
        'bt_xml',
        default_value=os.path.join(
            get_package_share_directory('ctbot_mission_bt'),
            'behavior_trees', 'waypoint_mission.xml'),
        description='Mission BT XML (senaryo modu)')
    mission_arg = DeclareLaunchArgument(
        'mission_bt', default_value='true',
        description='BT mission katmanını başlat')
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='RViz görselleştirmesini başlat (Lichtblick için false)')

    def include(name, extra_args=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, name)),
            launch_arguments=(extra_args or {}).items(),
        )

    sim = include('sim.launch.py')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
        parameters=[{'use_sim_time': True}],
        output='log',
    )

    return LaunchDescription([
        ctr_arg,
        map_arg,
        route_arg,
        bt_xml_arg,
        mission_arg,
        rviz_arg,
        sim,
        TimerAction(period=8.0, actions=[
            include('localization.launch.py', {
                'use_sim_time': 'true',
                'map': LaunchConfiguration('map'),
            }),
        ]),
        TimerAction(period=12.0, actions=[
            include('navigation.launch.py', {
                'use_sim_time': 'true',
                'controller': LaunchConfiguration('controller'),
                'waypoints_file': LaunchConfiguration('waypoints_file'),
                'bt_xml': LaunchConfiguration('bt_xml'),
                'mission_bt': LaunchConfiguration('mission_bt'),
            }),
        ]),
        TimerAction(period=10.0, actions=[rviz],
                    condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
