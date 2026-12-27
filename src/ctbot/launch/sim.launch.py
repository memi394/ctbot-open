import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ctbot')
    gz_pkg = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(pkg, 'urdf', 'robot.urdf.xacro')
    world = os.path.join(pkg, 'worlds', 'apartment.sdf')
    robot_description = xacro.process_file(xacro_file, mappings={'use_sim': 'true'}).toxml()

    world_arg = DeclareLaunchArgument(
        'world', default_value=world,
        description='Gazebo dünyası (SDF dosyası)')

    spawn_x_arg = DeclareLaunchArgument('spawn_x', default_value='-3.5')
    spawn_y_arg = DeclareLaunchArgument('spawn_y', default_value='-2.5')
    gui_arg = DeclareLaunchArgument(
        'gui', default_value='true',
        description='Gazebo GUI acilsin mi (false: sadece server, render yuku yok)')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz_pkg, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [
            '-r ', LaunchConfiguration('world'),
            PythonExpression(["' -s' if '", LaunchConfiguration('gui'), "' == 'false' else ''"]),
        ]}.items(),
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'ctbot',
                   '-x', LaunchConfiguration('spawn_x'),
                   '-y', LaunchConfiguration('spawn_y'),
                   '-z', '0.05'],
    )

    # gz tarafı ↔ ROS 2 tarafı köprüsü.
    # '[' = gz → ROS, ']' = ROS → gz
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        ],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([world_arg, spawn_x_arg, spawn_y_arg, gui_arg, gz_sim, rsp, spawn, bridge])
