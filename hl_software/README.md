# Высокоуровневое ПО Gvido

Пакеты обнаруживаются `colcon` рекурсивно. Команда сборки всего набора приведена в [корневом README](../README.md).

| Пакет | Назначение |
| --- | --- |
| [gvido_bringup](gvido_bringup/README.md) | Запуск Modbus-сервера и Xbox, существующий CAN-узел |
| [gvido_gui](gvido_gui/README.md) | Панель оператора на Qt Quick |
| [gvido_msg](gvido_msg/README.md) | Общие сообщения команд и обратной связи |
| [gvido_navigation](gvido_navigation/README.md) | Заготовка пакета навигации |
| [gvido_software](gvido_software/README.md) | Вспомогательные запуски датчиков, TF и CAN |
| [gvido_teleop](gvido_teleop/README.md) | Заготовка отдельного пакета телеуправления |
| [gvido_vision](gvido_vision/README.md) | Запуски датчиков, калибровка и одометрия |

## Поток данных

Xbox публикует `sensor_msgs/msg/Joy` в `/joy`. Узел `zlac_xbox` и панель формируют команды `gvido_msg/msg/ManualCommand` в `/manual_command`. Узел `zlac_modbus` принимает эти команды и отвечает на запросы ПЛК. Из того же узла панель получает сводку `gvido_msg/msg/PlcFeedback` в `/plc_feedback`.

В режиме `xbox_gui` Xbox управляет ходом, поворотом, лимитом скорости и шагами вил. Панель задаёт абсолютную высоту вил. С обоих устройств доступны Run колёс, Reset и разрешение вил. Панель отображает принятые значения и состояния из `/plc_feedback`. Режим `gui` запускает панель и Modbus-сервер без Xbox.
