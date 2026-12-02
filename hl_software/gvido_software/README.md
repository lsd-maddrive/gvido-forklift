# gvido_software

Вспомогательные ROS 2 launch-файлы. Их выбирают по установленному оборудованию и требуемому способу управления.

| Файл | Назначение |
| --- | --- |
| [start_all_drivers.launch.py](launch/start_all_drivers.launch.py) | Сборка стартовой конфигурации датчиков и драйверов. Список запускаемых действий находится в конце файла |
| [tf_transform.launch.py](launch/tf_transform.launch.py) | Статические преобразования координат между компонентами машины |
| [start_full_joy_control.launch.py](launch/start_full_joy_control.launch.py) | Существующий путь ручного управления через CAN |

Конфигурацию датчиков и имена кадров сверяй с текущим оборудованием. Запуск панели и ПЛК описан в [gvido_bringup](../gvido_bringup/README.md).
