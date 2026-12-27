"""GERÇEK ROBOT açılışı: URDF + TF ağacı (PC veya Pi tarafı).

- robot_state_publisher: /robot_description + base_footprint→base_link ve
  sabit eklemler (base_link→lidar, caster). Lidar yaw'ı gerçek montaja
  göre pi (180°) alınır; fiziksel montaj düzeltilirse 0 yapılabilir.
- odom_tf_broadcaster: /odom → odom→base_footprint (ESP32 yalnızca
  odometry yayınlar; TF'i bu node üretir).
- joint_state_publisher: tekerlek joint_states (URDF tekerlekleri için).

Agent, LiDAR sürücüsü ve micro-ROS ayrı süreçlerdir; bu launch onları
başlatmaz.
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ctbot')
    xacro_file = os.path.join(pkg, 'urdf', 'robot.urdf.xacro')

    # use_sim := false → Gazebo eklentileri YOK; odometry ESP32'den gelecek.
    # LiDAR fiziksel olarak 180° ters monte → lidar_yaw=pi.
    robot_description = xacro.process_file(
        xacro_file,
        mappings={'use_sim': 'false', 'lidar_yaw': '3.14159265'}).toxml()

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': False}],
    )

    # /odom -> odom→base_footprint TF köprüsü (URDF kökü base_footprint).
    odom_tf = Node(
        package='ctbot',
        executable='odom_tf_broadcaster.py',
        name='odom_tf_broadcaster',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'odom_topic': '/odom',
            'odom_frame': 'odom',
            'base_frame': 'base_footprint',
        }],
    )

    jsp = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='log',
    )

    return LaunchDescription([rsp, odom_tf, jsp])
