"""SLAM modu: Gazebo + slam_toolbox + Nav2 + RViz.

Harita çıkarma (mapping) için kullanılır. AMCL/map_server YOKTUR;
haritayı slam_toolbox üretir.

Kullanım:
  ros2 launch ctbot slam_bringup.launch.py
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
    slam_pkg = get_package_share_directory('slam_toolbox')
    launch_dir = os.path.join(pkg, 'launch')
    slam_params = os.path.join(pkg, 'config', 'slam.yaml')
    rviz_config = os.path.join(pkg, 'config', 'rviz.rviz')

    ctr_arg = DeclareLaunchArgument('controller', default_value='rpp')
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='RViz görselleştirmesini başlat (Lichtblick için false)')

    def include(name, extra_args=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, name)),
            launch_arguments=(extra_args or {}).items(),
        )

    sim = include('sim.launch.py')

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_pkg, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'slam_params_file': slam_params,
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
        parameters=[{'use_sim_time': True}],
        output='log',
    )

    return LaunchDescription([
        ctr_arg,
        rviz_arg,
        sim,
        TimerAction(period=6.0, actions=[slam]),
        TimerAction(period=10.0, actions=[
            include('navigation.launch.py', {
                'use_sim_time': 'true',
                'controller': LaunchConfiguration('controller'),
            }),
        ]),
        TimerAction(period=12.0, actions=[rviz],
                    condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
