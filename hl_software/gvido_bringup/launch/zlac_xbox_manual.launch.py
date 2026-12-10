"""Запуск драйвера контроллера SDL и узла ручных команд."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Описывает запуск ручного управления с Xbox."""
    return LaunchDescription([
        Node(
            package='joy',
            executable='game_controller_node',
            name='zlac_game_controller',
            parameters=[{'deadzone': 0.12, 'autorepeat_rate': 20.0}],
        ),
        Node(package='gvido_bringup', executable='zlac_xbox'),
    ])
