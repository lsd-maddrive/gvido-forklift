# Флаги ПЛК из дискретных выходов Modbus 0x0011–0x0014.
bool faults_valid
bool engine_error
bool emergency_circuit_error
bool sensor_error
bool basing_error

# Необработанные слова колёс. Порядок колёс и масштаб задаются на стороне ПЛК.
bool wheels_valid
uint16 word_0015
uint16 word_0016

# Принятая шлюзом ROS цель высоты в см.
bool lift_target_valid
uint16 lift_target_cm
# Верхняя граница задания в см. -1 означает, что выдача цели отключена.
int32 lift_max_cm

# Текущий лимит в процентах и об/мин, а также настроенный предел для 100%.
uint8 rpm_limit_percent
uint16 rpm_limit
uint16 rpm_ceiling

# Флаги, которые шлюз выдаёт в Modbus.
bool run_left
bool run_right
bool reset_active
bool run_lift
