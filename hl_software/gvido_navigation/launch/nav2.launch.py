"""Запускает локализацию и навигацию Gvido с отдельным выходом команд скорости."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Подключает карту, скан и серверы Nav2 для дифференциальной базы."""
    params = LaunchConfiguration('params_file')
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    autostart = LaunchConfiguration('autostart')
    servers = [
        ('nav2_planner', 'planner_server'),
        ('nav2_controller', 'controller_server'),
        ('nav2_behaviors', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator'),
    ]
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('nav2_bringup'), 'launch', 'localization_launch.py',
        ])),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': params,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'autostart': autostart,
            'use_composition': 'False',
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Абсолютный путь к YAML карты Nav2.'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('gvido_navigation'), 'config', 'nav2_diff_drive.yaml',
            ]),
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('convert_cloud', default_value='true'),
        DeclareLaunchArgument('cloud_topic', default_value='/unilidar/cloud'),
        localization,
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            parameters=[params, {'use_sim_time': sim_time}],
            remappings=[('cloud_in', LaunchConfiguration('cloud_topic')), ('scan', '/scan')],
            condition=IfCondition(LaunchConfiguration('convert_cloud')),
        ),
        *[
            Node(
                package=package,
                executable=name,
                name=name,
                output='screen',
                parameters=[params, {'use_sim_time': sim_time}],
                remappings=[('cmd_vel', '/gvido/nav2/cmd_vel')],
            )
            for package, name in servers
        ],
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': sim_time,
                'autostart': ParameterValue(autostart, value_type=bool),
                'node_names': [name for _, name in servers],
            }],
        ),
    ])
