# Gvido

Gvido — учебный стенд на базе робота-штабеллера. Компьютер с ROS 2 принимает команды из панели или с Xbox и предоставляет их ПЛК через Modbus TCP. ПЛК опрашивает задания и передаёт обратно ошибки и данные колёс.

<img src="docs/images/gvido.jpeg" alt="Учебный стенд — робот-штабеллер Gvido" width="360">

- [Высокоуровневое ПО](hl_software/README.md) — пакеты ROS 2 и их зависимости.
- [Низкоуровневое ПО](ll_software/README.md) — проекты CODESYS и карта Modbus.
- [Параметры запуска и управление](hl_software/gvido_bringup/README.md) — настройки ПЛК, Xbox и стендовые проверки.
- [Панель оператора](hl_software/gvido_gui/README.md) — команды и показания.
- [Сообщения ROS 2](hl_software/gvido_msg/README.md) — контракт команд и обратной связи.
- [Вспомогательные скрипты](scripts/README.md) — установка компонентов и правила udev.

## Сборка

Команды рассчитаны на ROS 2 Jazzy, zsh и репозиторий в `~/ros2_ws/src/gvido-forklift`. Для панели нужен PySide6 (`PySide6-Essentials`), для Xbox — пакет `joy`, для шлюза — PyModbus версии `>=3.13,<4` в окружении Python, из которого ROS запускает узел.

```zsh
cd ~/ros2_ws
source /opt/ros/jazzy/setup.zsh
colcon build --base-paths src/gvido-forklift/hl_software \
  --packages-select gvido_msg gvido_bringup gvido_gui gvido_navigation \
                    gvido_software gvido_teleop gvido_vision
source install/setup.zsh
```

Если после переноса пакетов CMake ищет старый путь `gvido-forklift/gvido_msg`, повтори команду сборки с `--cmake-clean-cache`. После изменения формата сообщения пересобери его потребителей и перезапусти узлы с обновлённым `install/setup.zsh`.

## Локальный запуск

```zsh
ros2 launch gvido_bringup zlac_plc_manual.launch.py input:=xbox_gui \
  bind_address:=127.0.0.1 port:=1502
```

Запускаются панель, драйвер Xbox, обработчик джойстика и Modbus-сервер. По умолчанию потолок скорости равен 0 об/мин, цель вил — 0 см, верхняя граница — 150 см, разрешение вил выключено. Для запуска вместе с реальным ПЛК см. параметры и условия в [README gvido_bringup](hl_software/gvido_bringup/README.md).

```zsh
ros2 topic echo /manual_command
ros2 topic echo /plc_feedback
```

В первом топике идут задания колёс в об/мин и разовые команды настроек. Второй публикуется с частотой 10 Гц и содержит состояние разрешений, ошибки ПЛК, слова обратной связи колёс, принятую цель вил и текущий лимит скорости. В режиме Xbox драйвер также публикует входные данные в `/joy`.
