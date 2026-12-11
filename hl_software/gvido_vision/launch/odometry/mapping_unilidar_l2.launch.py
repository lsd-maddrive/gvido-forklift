"""Запускает оценку одометрии Gvido по облаку и IMU Unitree L2."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Подключает параметры Point-LIO и при необходимости открывает RViz."""
    share = FindPackageShare('gvido_vision')
    rviz = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([share, 'config', 'odometry', 'unilidar_l2.yaml']),
            description='Путь к конфигурации Point-LIO для Unitree L2.',
        ),
        DeclareLaunchArgument('rviz', default_value='false', description='Запустить RViz.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', description='Использовать время из /clock.',
        ),
        Node(
            package='point_lio',
            executable='pointlio_mapping',
            name='laserMapping',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                    'use_imu_as_input': False,
                    'prop_at_freq_of_imu': True,
                    'check_satu': True,
                    'init_map_size': 10,
                    'point_filter_num': 1,
                    'space_down_sample': True,
                    'filter_size_surf': 0.1,
                    'filter_size_map': 0.1,
                    'cube_side_length': 1000.0,
                    'runtime_pos_log_enable': False,
                },
            ],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='point_lio_rviz',
            arguments=['-d', PathJoinSubstitution([share, 'rviz', 'point_lio_unilidar_l2.rviz'])],
            parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
            condition=IfCondition(rviz),
        ),
    ])
