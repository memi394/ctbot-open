import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ctbot')

    default_map = os.path.join(pkg, 'maps', 'sample_map.yaml')
    amcl_params = os.path.join(pkg, 'config', 'amcl.yaml')

    map_arg = DeclareLaunchArgument('map', default_value=default_map,
                                    description='Harita yaml dosyası')
    sim_arg = DeclareLaunchArgument('use_sim_time', default_value='true')

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': LaunchConfiguration('map'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[amcl_params, {'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )

    lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'autostart': True,
            'node_names': ['map_server', 'amcl'],
        }],
    )

    return LaunchDescription([map_arg, sim_arg, map_server, amcl, lifecycle])
