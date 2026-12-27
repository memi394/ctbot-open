import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ctbot')
    xacro_file = os.path.join(pkg, 'urdf', 'robot.urdf.xacro')
    rviz_config = os.path.join(pkg, 'config', 'rviz.rviz')

    robot_description = xacro.process_file(xacro_file, mappings={'use_sim': 'false'}).toxml()

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
    )

    jsp = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        # -f base_link: bu modda map/odom yok; sabit frame robotun kendisi olmalı.
        arguments=(['-d', rviz_config] if os.path.exists(rviz_config) else []) + ['-f', 'base_link'],
        output='log',
    )

    return LaunchDescription([rsp, jsp, rviz])
