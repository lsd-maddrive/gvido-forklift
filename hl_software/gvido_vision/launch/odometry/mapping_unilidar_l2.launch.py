"""Запускает оценку одометрии Gvido по облаку и IMU Unitree L2."""

from datetime import datetime
from pathlib import Path
from shutil import copy2
from tempfile import mkdtemp

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def pcd_snapshot(directory):
    """Запоминает состояние PCD, чтобы пропустить файлы прошлых записей."""
    snapshot = {}
    for path in directory.glob('scans*.pcd'):
        info = path.stat()
        snapshot[path] = (info.st_ino, info.st_size, info.st_mtime_ns, info.st_ctime_ns)
    return snapshot


def start_mapping(context):
    """Запускает Point-LIO и копирует новые PCD после его штатного выхода."""
    source = Path(LaunchConfiguration('point_lio_pcd_dir').perform(context)).expanduser()
    destination = Path(LaunchConfiguration('pcd_output_dir').perform(context)).expanduser()
    save_pcd = IfCondition(LaunchConfiguration('save_pcd')).evaluate(context)
    if save_pcd:
        source.mkdir(parents=True, exist_ok=True)
    before = pcd_snapshot(source)

    parameters = {
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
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
    }
    if save_pcd:
        parameters['pcd_save.pcd_save_en'] = True
    mapper = Node(
        package='point_lio',
        executable='pointlio_mapping',
        name='laserMapping',
        output='screen',
        parameters=[LaunchConfiguration('params_file'), parameters],
    )

    def export_pcd(event, _context):
        if event.returncode != 0:
            return [LogInfo(msg='Point-LIO завершился с ошибкой. Проверь исходный каталог PCD.')]
        try:
            after = pcd_snapshot(source)
            new_files = sorted(path for path, state in after.items()
                               if state[1] > 0 and state != before.get(path))
            if not new_files:
                if save_pcd:
                    return [LogInfo(msg=f'Новых PCD нет в {source}. Проверь входные данные.')]
                return []
            destination.mkdir(parents=True, exist_ok=True)
            session = Path(mkdtemp(
                prefix=datetime.now().strftime('%Y-%m-%d_%H-%M-%S_'), dir=destination,
            ))
            for path in new_files:
                temporary = session / (path.name + '.part')
                copy2(path, temporary)
                temporary.rename(session / path.name)
        except OSError as error:
            return [LogInfo(msg=f'Не удалось скопировать PCD из {source}: {error}')]
        return [LogInfo(msg=f'Карта сохранена: {session}')]

    return [RegisterEventHandler(OnProcessExit(target_action=mapper, on_exit=export_pcd)), mapper]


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
        DeclareLaunchArgument(
            'save_pcd', default_value='false',
            description='Принудительно включить запись PCD поверх YAML.',
        ),
        DeclareLaunchArgument(
            'point_lio_pcd_dir', default_value='~/ros2_ws/src/point_lio_ros2/PCD',
            description='Каталог записи, заданный при сборке Point-LIO.',
        ),
        DeclareLaunchArgument(
            'pcd_output_dir',
            default_value='~/ros2_ws/src/gvido-forklift/hl_software/gvido_vision/maps/pcd',
            description='Каталог для копий карт. Каждая запись получает свою папку.',
        ),
        OpaqueFunction(function=start_mapping),
        Node(
            package='rviz2',
            executable='rviz2',
            name='point_lio_rviz',
            arguments=['-d', PathJoinSubstitution([share, 'rviz', 'point_lio_unilidar_l2.rviz'])],
            parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
            condition=IfCondition(rviz),
        ),
    ])
