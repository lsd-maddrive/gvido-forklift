std_msgs/Header header

# Команда хода. -1 назад, 0 нейтраль, 1 вперёд.
int8 drive
# Нормализованный поворот от -1 вправо до 1 влево.
float32 steering

uint8 LIFT_KEEP=0
uint8 LIFT_SET=1
uint8 LIFT_STEP=2
uint8 lift_mode
# Цель в см для LIFT_SET, знаковый шаг в см для LIFT_STEP. Для LIFT_KEEP поле пропускается.
int32 lift_cm

uint8 RPM_KEEP=0
uint8 RPM_SET=1
uint8 RPM_STEP=2
uint8 rpm_limit_mode
# Процент для RPM_SET или знаковый шаг в процентных пунктах для RPM_STEP.
int16 rpm_limit_percent
# Применить настройки без обновления команды хода и её тайм-аута.
bool settings_only
