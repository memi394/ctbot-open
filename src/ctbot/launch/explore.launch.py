"""Otonom keşif (frontier exploration) — kendi frontier_explorer node'umuz.

Gereksinim: slam_bringup.launch.py çalışıyor olmalı (harita + Nav2 ayakta).

Kullanım (slam_bringup açıkken, ayrı terminalde):
  ros2 launch ctbot explore.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    ret_arg = DeclareLaunchArgument('return_home', default_value='true')

    explore = Node(
        package='ctbot',
        executable='frontier_explorer.py',
        name='frontier_explorer',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'map_topic': '/map',
            'robot_base_frame': 'base_link',
            'min_frontier_size': 0.0,      # kapı ağzındaki küçük kümeler de geçsin
            'min_unknown_area': 0.5,       # kırıntı lidar deliklerini ele
            'min_useful_gain': 0.04,       # çok küçük kazançları ele
            'min_gain_per_m': 0.02,        # uzak + kazançsız hedefleri ele
            'big_unknown_area': 2.0,       # arkası büyükse oda/kapı say
            'approach_unreachable': True,  # kapıdan görünen odaya yaklaş
            'approach_max_gap': 2.0,
            'min_goal_distance': 0.25,
            'standoff_distance': 0.55,   # kapı dibinde inflation'a girmesin
            'goal_timeout': 90.0,
            # S12'deki karar: erken eve donusu engellemek icin 20 s (kod
            # varsayilani ile ayni; iki yerde farkli deger birakmayalim).
            'give_up_after': 20.0,
            # Kapsama %60 altinda kalsa bile 120 s sonra bitir (S14 kilidi).
            'hard_give_up_after': 120.0,
            'relaxed_max_distance': 3.0,
            'return_home': LaunchConfiguration('return_home'),
            'planner_frequency': 0.5,
            'min_coverage_home': 0.6,   # GECICI: %60 altinda eve donme
            'gain_weight': 3.0,
            'cost_weight': 2.0,
            'blacklist_ttl': 180.0,
            'stuck_timeout': 20.0,
            'stuck_move_threshold': 0.20,
        }],
    )

    return LaunchDescription([sim_arg, ret_arg, explore])
