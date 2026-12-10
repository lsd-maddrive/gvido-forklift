# gvido_msg

Пакет интерфейсов ROS 2. Его собирают вместе с потребителями `gvido_bringup` и `gvido_gui`.

## `ManualCommand` в `/manual_command`

| Поле | Значение |
| --- | --- |
| `header.stamp` | Время отправки команды |
| `lift_mode`, `lift_cm` | `LIFT_KEEP` сохраняет цель, `LIFT_SET` задаёт высоту в см, `LIFT_STEP` добавляет знаковый шаг в см |
| `rpm_limit_mode`, `rpm_limit_percent` | `RPM_KEEP` сохраняет лимит, `RPM_SET` задаёт 0–100%, `RPM_STEP` добавляет шаг в процентных пунктах |
| `settings_only` | При `true` шлюз применяет шаги или задания лимита и вил без обновления команды хода и её тайм-аута |
| `left_rpm`, `right_rpm` | Знаковые задания левого и правого колёс в об/мин |
| `run_left_mode`, `run_right_mode`, `run_lift_mode` | `RUN_KEEP` сохраняет состояние, `RUN_DISABLE` отключает и `RUN_ENABLE` включает соответствующее разрешение |
| `reset_mode` | `RESET_KEEP` сохраняет сигнал, `RESET_ASSERT` устанавливает ResetZLCA, `RESET_CLEAR` снимает его. После сброса для возобновления хода требуется нейтраль |

## `PlcFeedback` в `/plc_feedback`

- `faults_valid` и четыре булевых флага ошибок ПЛК.
- `wheels_valid` и два необработанных слова `word_0015`, `word_0016`.
- `lift_target_valid`, `lift_target_cm` и `lift_max_cm` для доступности цели, принятой высоты и верхней границы.
- `run_left`, `run_right`, `run_lift` и `reset_active` для флагов шлюза.
- `rpm_limit_percent`, `rpm_limit` и `rpm_ceiling` для процента, соответствующего ему лимита в об/мин и настроенного значения для 100%.

Шлюз публикует сводку каждые 100 мс. Данные ошибок и колёс считаются свежими в течение 500 мс с момента последней Modbus-записи соответствующей группы.

```zsh
ros2 interface show gvido_msg/msg/ManualCommand
ros2 interface show gvido_msg/msg/PlcFeedback
```
