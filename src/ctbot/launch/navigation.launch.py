import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ctbot')

    sim_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    ctr_arg = DeclareLaunchArgument(
        'controller', default_value='rpp',
        description='Kontrolcu secimi: rpp (varsayilan) veya graceful')
    mission_pkg = get_package_share_directory('ctbot_mission_bt')
    waypoints_arg = DeclareLaunchArgument(
        'waypoints_file',
        default_value=os.path.join(mission_pkg, 'config', 'waypoints.yaml'),
        description='Waypoint senaryosu YAML dosyasi')
    bt_xml_arg = DeclareLaunchArgument(
        'bt_xml',
        default_value=os.path.join(
            mission_pkg, 'behavior_trees', 'waypoint_mission.xml'),
        description='Mission BT XML (senaryo modu)')
    mission_arg = DeclareLaunchArgument(
        'mission_bt', default_value='true',
        description='Waypoint senaryosu mission katmanini baslat')

    def launch_setup(context, *args, **kwargs):
        sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
        name = LaunchConfiguration('controller').perform(context)
        use_mission = LaunchConfiguration('mission_bt').perform(context) == 'true'
        if name == 'rpp':
            params_file = os.path.join(pkg, 'config', 'nav2_params.yaml')
        elif name == 'graceful':
            params_file = os.path.join(pkg, 'config', 'nav2_params_graceful.yaml')
        else:
            raise RuntimeError(f'Bilinmeyen controller secimi: {name}')

        nodes = [
            Node(package='nav2_controller', executable='controller_server',
                 name='controller_server', output='screen',
                 parameters=[params_file, {'use_sim_time': sim_time}]),
            Node(package='nav2_planner', executable='planner_server',
                 name='planner_server', output='screen',
                 parameters=[params_file, {'use_sim_time': sim_time}]),
            Node(package='nav2_smoother', executable='smoother_server',
                 name='smoother_server', output='screen',
                 parameters=[params_file, {'use_sim_time': sim_time}]),
            Node(package='nav2_behaviors', executable='behavior_server',
                 name='behavior_server', output='screen',
                 parameters=[params_file, {'use_sim_time': sim_time}]),
            Node(package='nav2_bt_navigator', executable='bt_navigator',
                 name='bt_navigator', output='screen',
                 parameters=[params_file, {'use_sim_time': sim_time}]),
            Node(package='nav2_waypoint_follower', executable='waypoint_follower',
                 name='waypoint_follower', output='screen',
                 parameters=[params_file, {'use_sim_time': sim_time}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_navigation', output='screen',
                 parameters=[{
                     'use_sim_time': sim_time,
                     'autostart': True,
                     'node_names': ['controller_server', 'planner_server',
                                    'smoother_server',
                                    'behavior_server', 'bt_navigator',
                                    'waypoint_follower'],
                 }]),
            # Güvenlik: /scan kesilirse /cmd_vel'e sıfır basar
            Node(package='ctbot', executable='safety_watchdog.py',
                 name='safety_watchdog', output='screen',
                 parameters=[{'use_sim_time': sim_time, 'scan_timeout': 1.0}]),
        ]

        if use_mission:
            # Rota gorevi: Nav2 action sunuculari uzerinde BT mission katmani.
            # Sunuculara dokunmaz; GUI'den StartRoute action'i ile tetiklenir.
            nodes.append(
                Node(package='ctbot_mission_bt', executable='mission_bt_node',
                     name='ctbot_mission_bt', output='screen',
                     parameters=[{
                         'use_sim_time': sim_time,
                         'bt_xml': LaunchConfiguration('bt_xml'),
                         'waypoints_file':
                             LaunchConfiguration('waypoints_file'),
                         'enable_groot_monitoring': True,
                         'groot_server_port': 1667,
                     }]))
        return nodes

    return LaunchDescription([sim_arg, ctr_arg, waypoints_arg, bt_xml_arg,
                              mission_arg, OpaqueFunction(function=launch_setup)])
