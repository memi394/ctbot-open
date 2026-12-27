"""Tek komutla otonom haritalama: SLAM + Nav2 + frontier keşfi + RViz.

Kullanım:
  ros2 launch ctbot explore_bringup.launch.py                    # RPP (varsayilan)
  ros2 launch ctbot explore_bringup.launch.py controller:=graceful
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory('ctbot')
    launch_dir = os.path.join(pkg, 'launch')

    ctr_arg = DeclareLaunchArgument('controller', default_value='rpp')

    def include(name, extra_args=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, name)),
            launch_arguments=(extra_args or {}).items(),
        )

    slam = include('slam_bringup.launch.py', {
        'controller': LaunchConfiguration('controller'),
    })

    # Nav2 + SLAM ayağa kalktıktan sonra keşfi başlat (hedef gönderebilsin diye)
    explore = TimerAction(period=20.0, actions=[
        include('explore.launch.py', {'use_sim_time': 'true', 'return_home': 'true'}),
    ])

    return LaunchDescription([ctr_arg, slam, explore])
