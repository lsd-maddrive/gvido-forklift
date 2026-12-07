# gvido_msg

Пакет интерфейсов ROS 2. Его собирают вместе с потребителями `gvido_bringup` и `gvido_gui`.

## `ManualCommand` в `/manual_command`

| Поле | Значение |
| --- | --- |
| `header.stamp` | Время отправки команды |
| `drive` | `-1` назад, `0` нейтраль, `1` вперёд |
| `steering` | От `-1` вправо до `1` влево |
| `lift_mode`, `lift_cm` | `LIFT_KEEP` сохраняет цель, `LIFT_SET` задаёт высоту в см, `LIFT_STEP` добавляет знаковый шаг в см |
| `rpm_limit_mode`, `rpm_limit_percent` | `RPM_KEEP` сохраняет лимит, `RPM_SET` задаёт 0–100%, `RPM_STEP` добавляет шаг в процентных пунктах |
| `settings_only` | При `true` шлюз применяет шаги или задания лимита и вил без обновления команды хода и её тайм-аута |
| `direct_wheel_rpm`, `left_rpm`, `right_rpm` | При `true` используются отдельные знаковые задания левого и правого колеса в об/мин |
| `reset_mode` | `RESET_KEEP` сохраняет сигнал, `RESET_ASSERT` устанавливает ResetZLCA, `RESET_CLEAR` снимает его. После сброса для возобновления хода требуется нейтраль |

## `PlcFeedback` в `/plc_feedback`

- `faults_valid` и четыре булевых флага ошибок ПЛК.
- `wheels_valid` и два необработанных слова `word_0015`, `word_0016`.
- `lift_target_valid` и `lift_target_cm` для принятой шлюзом цели.
- `rpm_limit_percent`, `rpm_limit` и `rpm_ceiling` для процента, соответствующего ему лимита в об/мин и настроенного значения для 100%.

Шлюз публикует сводку каждые 100 мс. Данные ошибок и колёс считаются свежими в течение 500 мс с момента последней Modbus-записи соответствующей группы.

```zsh
ros2 interface show gvido_msg/msg/ManualCommand
ros2 interface show gvido_msg/msg/PlcFeedback
```
