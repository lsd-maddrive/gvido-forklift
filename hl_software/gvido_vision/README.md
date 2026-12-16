# gvido_vision

Пакет восприятия учебного штабеллера Gvido. Он хранит конфигурацию датчиков, launch-файлы одометрии и инструменты калибровки. Управление приводами и ПЛК находится в `gvido_bringup`.

## Структура

| Каталог | Содержимое |
| --- | --- |
| [launch/drivers/camera](launch/drivers/camera) | Драйверы OAK-D Lite и OAK-D Pro |
| [launch/drivers/lidar](launch/drivers/lidar) | Драйвер Unitree LiDAR |
| [launch/odometry](launch/odometry) | Point-LIO для Unitree L2 и экспериментальные запуски RTAB-Map VO и ICP |
| [config/odometry](config/odometry) | Параметры Point-LIO для L2 |
| [config](config) | Конфигурация камеры и IMU |
| [rviz](rviz) | Окна просмотра сырых данных лидара и результата Point-LIO |
| [maps/pcd](maps/pcd) | Трёхмерные карты, по одной папке на запись |
| [maps/maps_2d](maps/maps_2d) | Подготовленные отдельно двумерные карты |
| [gvido_vision/scripts/camera](gvido_vision/scripts/camera) | Получение RGB-кадров OAK через Python SDK |
| [gvido_vision/scripts/measurement](gvido_vision/scripts/measurement) | Измерения по двум точкам |
| [gvido_vision/scripts/calibration](gvido_vision/scripts/calibration) | Экспериментальные инструменты калибровки камеры, лидара и `base_link` |

## Что планируем

1. Получить устойчивую локальную одометрию со штатных облака и IMU Unitree L2. Проверить траекторию на rosbag со стоянкой, поворотами и проездом вдоль стеллажей.
2. Измерить преобразование от блока LiDAR/IMU до `base_link` и согласовать кадры для навигации. Текущий запуск сохраняет кадры Point-LIO `camera_init → aft_mapped`.
3. Подключать OAK-D для RGB-D и AprilTag по мере необходимости. Сравнить Point-LIO с экспериментальной одометрией RTAB-Map на одних и тех же записях. Привязка к глобальной карте остаётся отдельной задачей.

## Установка на ROS 2 Jazzy

### Unitree L2 и Point-LIO

В новом workspace с уже клонированным Gvido добавь два репозитория в `~/ros2_ws/src`. Если они уже есть, пропусти соответствующий `git clone`.

- [dfloreaa/point_lio_ros2](https://github.com/dfloreaa/point_lio_ros2) — пакет ROS `point_lio`, исполняемый файл `pointlio_mapping`. Параметры Gvido основаны на конфигурации L2 из локальной рабочей копии с базовой ревизией `a8e2d0d`. Публикация облака и траектории включена для просмотра в RViz.
- [unitreerobotics/unilidar_sdk2](https://github.com/unitreerobotics/unilidar_sdk2) — драйвер `unitree_lidar_ros2` внутри репозитория SDK.

```bash
cd ~/ros2_ws/src
git clone https://github.com/dfloreaa/point_lio_ros2.git
git clone https://github.com/unitreerobotics/unilidar_sdk2.git

cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
sudo apt install python3-rosdep python3-colcon-common-extensions libeigen3-dev python3-dev
# На новой машине, где rosdep ещё не инициализирован:
# sudo rosdep init
rosdep update
rosdep install --from-paths src/point_lio_ros2 src/unilidar_sdk2 \
  src/gvido-forklift/hl_software/gvido_vision --ignore-src --rosdistro jazzy -r -y
colcon build --base-paths src/point_lio_ros2 src/unilidar_sdk2 \
  src/gvido-forklift/hl_software/gvido_vision --packages-up-to gvido_vision
source install/setup.bash
```

В zsh используй `setup.zsh` вместо `setup.bash`. `rosdep` устанавливает зависимости из манифестов, включая PCL и ROS-интерфейсы. Eigen и заголовки Python добавлены явной командой, потому что CMake установленной версии Point-LIO ищет их отдельно. Для ветки L2 в этой версии специальный драйвер Livox не нужен.

### Камеры OAK и скрипты калибровки

ROS-драйвер и описания камер находятся в [luxonis/depthai-ros, ветка jazzy](https://github.com/luxonis/depthai-ros/tree/jazzy). Добавь их, если будешь запускать OAK через ROS:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
git clone -b jazzy https://github.com/luxonis/depthai-ros.git src/depthai-ros
rosdep install --from-paths src/depthai-ros --ignore-src --rosdistro jazzy -r -y
colcon build --base-paths src/depthai-ros --packages-up-to depthai_ros_driver depthai_descriptions
source install/setup.bash
```

Для доступа к USB-камере без root см. [правила udev проекта](../../scripts/udev_oak_cam.sh). Скрипты RGB, измерения и часть калибровок используют отдельно [DepthAI Python SDK](https://github.com/luxonis/depthai-python), OpenCV и NumPy. Скрипты калибровки LiDAR используют SciPy и пакеты ROS `rclpy`, `sensor_msgs`, `geometry_msgs`, `tf2_ros`. Для графической калибровки нужен PyQt5.

```bash
sudo apt install python3-opencv python3-numpy python3-scipy python3-pyqt5 python3-venv
python3 -m venv --system-site-packages ~/.venvs/gvido-vision
~/.venvs/gvido-vision/bin/python -m pip install 'depthai<3'
```

Скрипты OAK написаны под API DepthAI v2. Для их запуска используй Python из этого окружения. Скрипты, которые импортируют ROS, запускай после подключения окружения workspace.

### Экспериментальные запуски RTAB-Map

Для готовых ROS-пакетов можно поставить `ros-jazzy-rtabmap-ros`, `ros-jazzy-imu-filter-madgwick` и `ros-jazzy-apriltag-ros`. Если нужна сборка RTAB-Map из исходников, в текущем рабочем пространстве используются [introlab/rtabmap](https://github.com/introlab/rtabmap) и [introlab/rtabmap_ros, ветка ros2](https://github.com/introlab/rtabmap_ros/tree/ros2):

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
git clone https://github.com/introlab/rtabmap.git src/rtabmap
git clone -b ros2 https://github.com/introlab/rtabmap_ros.git src/rtabmap_ros
rosdep install --from-paths src/rtabmap src/rtabmap_ros --ignore-src --rosdistro jazzy -r -y
colcon build --base-paths src/rtabmap src/rtabmap_ros --packages-up-to rtabmap_ros
source install/setup.bash
```

Для детектора доступен [исходный репозиторий AprilTag ROS](https://github.com/christianrauch/apriltag_ros). В текущем Gvido VO ссылается на `tag_detector.launch.py`, которого нет в установленной исходной копии этого репозитория. Подключение детектора в VO нужно сверить с выбранной версией. VO также ожидает топик внешней IMU `/imu/data/waveshare` и содержит ссылку на запуск OAK из `forklift_vision`. ICP ссылается на конфиг EKF оттуда же. Локальный источник этих файлов — [ros2-forklift-amr](https://github.com/SemarglPro/ros2-forklift-amr), ветка `high_level/ekaterina_visual_branch`, каталог `high_level/forklift_vision`. Эти зависимости относятся к старым экспериментальным запускам. Для Unitree L2 + Point-LIO достаточно основного набора.

Драйвер внешней IMU находится в [imu_waveshare_ros2_driver](https://github.com/lsd-maddrive/imu_waveshare_ros2_driver). Если нужен именно этот датчик, клонируй драйвер в `src` и следуй его инструкции по сборке пакета `imu` и настройке последовательного порта. Правила udev для стенда лежат в [udev_rules_imu_waveshare.sh](../../scripts/udev_rules_imu_waveshare.sh).

## Запуск Unitree L2 и Point-LIO

Проверь сетевые параметры в [launch драйвера Unitree](launch/drivers/lidar/unitree_lidar_driver.launch.py), в частности `lidar_ip` и `local_ip`. Запусти драйвер и оценку одометрии в разных терминалах с подключённым workspace.

```bash
ros2 launch gvido_vision unitree_lidar_driver.launch.py
```

```bash
ros2 launch gvido_vision mapping_unilidar_l2.launch.py rviz:=true
```

| Интерфейс | Данные |
| --- | --- |
| `/unilidar/cloud` | Входное облако `sensor_msgs/msg/PointCloud2` |
| `/unilidar/imu` | Входная IMU `sensor_msgs/msg/Imu` |
| `/aft_mapped_to_init` | Локальная одометрия `nav_msgs/msg/Odometry` |
| `/cloud_registered`, `/path` | Облако в фиксированном кадре и траектория для RViz |

По умолчанию RViz выключен. Для другого файла параметров передай `params_file:=/полный/путь/к/файлу.yaml`. Для записи с симуляционным временем передай `use_sim_time:=true` и воспроизводи rosbag с `--clock`. Перед включением в навигацию проверь поле времени в точках, согласованность временных меток облака и IMU и калибровку установки датчика. Конфигурация L2 задаёт `timestamp_unit: 0` для относительного времени точек в секундах.

## Запись карты PCD

При работающем драйвере лидара запусти:

```bash
ros2 launch gvido_vision mapping_unilidar_l2.launch.py save_pcd:=true rviz:=true
```

После проезда нажми **Ctrl+C** в терминале картирования и дождись сообщения «Карта сохранена». Point-LIO пишет файлы в каталог своего исходного проекта `PCD`. После штатного выхода launch копирует новые или обновлённые `scans*.pcd` в отдельную папку внутри `maps/pcd`. Старые карты в этой папке сохраняются.

При другой структуре workspace переопредели `point_lio_pcd_dir` и `pcd_output_dir`. Первый параметр сообщает launch, где искать файлы; фактическое место записи определяет сборка Point-LIO. `maps/maps_2d` предназначена для карт занятости, полученных отдельно.

## Конвертация PCD в двумерную карту

Узел `pcd_to_map_2d` принимает бинарный PCD Point-LIO, записывает PGM и YAML и завершает работу. Новые файлы получают имя исходного PCD. Если карта с таким именем уже есть, задай другое имя через `output_name`.

```bash
ros2 run gvido_vision pcd_to_map_2d --ros-args \
  -p input_pcd:="$HOME/ros2_ws/src/gvido-forklift/hl_software/gvido_vision/maps/pcd/test_cir_map.pcd" \
  -p output_name:=test_cir_map_low
```

| Параметр | По умолчанию | Назначение |
| --- | --- | --- |
| `lidar_height` | `1.4` | Высота лидара над полом в метрах |
| `min_height` / `max_height` | `0.15` / `0.40` | Границы среза над предполагаемым полом в метрах |
| `resolution` | `0.05` | Размер ячейки в метрах |
| `min_points` | `3` | Минимальное число точек для занятой ячейки |
| `min_neighbors` | `1` | Сколько из восьми соседних ячеек должны быть заняты. `0` отключает фильтр, `2` убирает также одиночные пары |
| `output_dir` | `maps/maps_2d` для входа из дерева `maps/pcd` | Каталог вывода. Для произвольного входа используется `maps_2d` рядом с PCD |

Расчёт высоты предполагает, что ноль Z в PCD соответствует исходной высоте лидара. Серые ячейки означают неизвестное пространство. Для восстановления свободных проездов нужны наблюдения, позволяющие проследить лучи от датчика.
