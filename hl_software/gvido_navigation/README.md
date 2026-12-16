# gvido_navigation

Конфигурация Nav2 Jazzy для дифференциальной базы Gvido. По аналогии с `forklift_navigation` из соседнего `ros2-forklift-amr` запуск, карта, настройки серверов и обработка облака задаются отдельно. Геометрия и настройки Ackermann из соседнего проекта не используются.

| Файл | Назначение |
| --- | --- |
| [launch/nav2.launch.py](launch/nav2.launch.py) | Сервер карты, AMCL, преобразование облака в скан, планировщик, контроллер и BT Navigator |
| [config/nav2_diff_drive.yaml](config/nav2_diff_drive.yaml) | Два локальных контроллера, глобальный NavFn, карты стоимости и параметры AMCL |

```mermaid
flowchart LR
    L["Unitree L2: /unilidar/cloud"] --> S["2D-срез: /scan"]
    S --> A["AMCL"]
    M["Карта PGM + YAML"] --> A
    M --> G["NavFn и глобальная карта стоимости"]
    A -->|"map → camera_init"| G
    O["Point-LIO: /aft_mapped_to_init"] --> C["Контроллер MPPI или RPP"]
    G --> C
    S --> C
    C --> V["/gvido/nav2/cmd_vel"]
```

## Выбор контроллера

- `FollowPath` — основной MPPI с моделью `DiffDrive`. Он оценивает кандидаты по траектории и использует контур робота для оценки столкновений. [MPPI для Jazzy](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/mppi_controller/configuring_mppic/)
- `RPP` — Regulated Pure Pursuit для сравнительных прогонов. Стандартное дерево Nav2 выбирает один контроллер через `/controller_selector`. Выбери его до отправки цели. [Настройка RPP](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/)

```zsh
ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable \
  /controller_selector std_msgs/msg/String '{data: RPP}'
# Вернуть MPPI
ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable \
  /controller_selector std_msgs/msg/String '{data: FollowPath}'
```

## Сборка и запуск

```zsh
cd ~/ros2_ws
source /opt/ros/jazzy/setup.zsh
rosdep install --from-paths src/gvido-forklift/hl_software/gvido_navigation --ignore-src --rosdistro jazzy -r -y
colcon build --packages-select gvido_navigation
source install/setup.zsh
ros2 launch gvido_navigation nav2.launch.py map:=/полный/путь/к/карте.yaml
```

Перед запуском подготовь цепочку TF `map → camera_init → aft_mapped → base_link` и связь `base_link` с кадром LiDAR. AMCL публикует первый переход после начальной позы в RViz. Point-LIO штатно публикует `camera_init → aft_mapped` и одометрию в `/aft_mapped_to_init`. Фиксированное преобразование от оценочного корпуса Point-LIO до `base_link` нужно измерить на Gvido и опубликовать через URDF или статический TF. Если твой профиль Point-LIO публикует другие кадры, согласуй их с параметрами `odom_frame_id`, `global_frame` локальной карты стоимости и `local_frame`. [Кадры Nav2](https://docs.nav2.org/jazzy/getting_started/navigation_concepts/state_estimation/)

Преобразователь по умолчанию берёт `/unilidar/cloud` и публикует `/scan`. Высоты среза заданы в кадре датчика, поэтому применимы при его горизонтальной установке. Если готовый `/scan` уже публикует другой узел, передай `convert_cloud:=false`. Для rosbag используй `use_sim_time:=true` и воспроизведение с `--clock`.

Текущая тестовая карта `test_cir_map.yaml` содержит занятые и неизвестные ячейки. Её можно открыть для проверки геометрии, но для построения маршрута нужна карта с размеченными свободными проездами. В конфиге глобальный планировщик запрещает путь через неизвестное пространство.

## Что уточнить на роботе

Пометки `TODO(РОБОТ)` стоят рядом с числами, которые нужно заменить или подтвердить:

- Контур корпуса и вил относительно `base_link`, запас с грузом и размер проходов. Обнови контур в обеих картах стоимости.
- Линейные и угловые скорости, разгон и торможение с грузом, минимальная устойчивая скорость и допуски цели.
- Высота и наклон датчика, поле обзора и рабочая дальность среза, шум модели AMCL.
- Набор восстановительных манёвров. Штатные деревья Nav2 включают Spin и BackUp, поэтому перед подключением движения отдельно проверь пригодность этих манёвров и обзор сзади.

Выход Nav2 — `geometry_msgs/msg/Twist` в `/gvido/nav2/cmd_vel`. Текущий шлюз Gvido принимает `/manual_command`, поэтому эти команды пока можно наблюдать без управления приводами. Для подключения понадобятся преобразование Twist в RPM с измеренными радиусом колёс и колеёй, выбор источника между Xbox и Nav2 и тайм-аут автономных команд.
