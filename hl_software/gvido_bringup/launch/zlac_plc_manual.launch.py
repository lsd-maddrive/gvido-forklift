"""Запуск ручного управления и Modbus-сервера для проекта CODESYS."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import NotEqualsSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Использует адрес компьютера стенда и нулевой предел скорости по умолчанию."""
    return LaunchDescription([
        DeclareLaunchArgument('input', default_value='xbox', choices=['xbox', 'gui', 'xbox_gui']),
        DeclareLaunchArgument('bind_address', default_value='192.168.1.5'),
        DeclareLaunchArgument('port', default_value='502'),
        DeclareLaunchArgument(
            'lift_max_cm', default_value='150',
            description='Подтверждённая верхняя граница высоты вил в см. Значение -1 отключает выдачу цели.',
        ),
        DeclareLaunchArgument(
            'lift_initial_cm', default_value='0',
            description='Начальная абсолютная цель вил в см. Значение -1 оставляет цель незаданной.',
        ),
        DeclareLaunchArgument(
            'rpm_limit', default_value='0',
            description='Значение в об/мин, соответствующее 100% при ручном управлении.',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('gvido_bringup'), 'launch', 'zlac_xbox_manual.launch.py',
            ])),
            condition=IfCondition(NotEqualsSubstitution(LaunchConfiguration('input'), 'gui')),
        ),
        Node(
            package='gvido_gui',
            executable='zlac_plc_panel',
            condition=IfCondition(NotEqualsSubstitution(LaunchConfiguration('input'), 'xbox')),
            output='screen',
        ),
        Node(
            package='gvido_bringup',
            executable='zlac_modbus',
            parameters=[{
                'bind_address': ParameterValue(LaunchConfiguration('bind_address'), value_type=str),
                'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                'unit_id': 1,
                'rpm_limit': ParameterValue(LaunchConfiguration('rpm_limit'), value_type=int),
                'lift_max_cm': ParameterValue(LaunchConfiguration('lift_max_cm'), value_type=int),
                'lift_initial_cm': ParameterValue(
                    LaunchConfiguration('lift_initial_cm'), value_type=int,
                ),
            }],
            output='screen',
        ),
    ])
