# gvido_bringup

Пакет содержит сервер Modbus TCP `zlac_modbus`, обработчик контроллера `zlac_xbox` и существующий CAN-узел `gvido_can_bringup`. В штатном Modbus-обмене ПЛК является клиентом и опрашивает сервер ROS.

## Как устроен пакет

| Файл | Назначение |
| --- | --- |
| [zlac_plc_manual.launch.py](launch/zlac_plc_manual.launch.py) | Собирает ручной запуск. Стартует шлюз и выбирает Xbox, панель или оба источника |
| [zlac_xbox_manual.launch.py](launch/zlac_xbox_manual.launch.py) | Запускает SDL-драйвер `joy/game_controller_node` и обработчик Xbox |
| [zlac_xbox.py](gvido_bringup/scripts/zlac_xbox.py) | Читает `/joy`, рассчитывает знаковые задания колёс и формирует команды кнопок |
| [zlac_modbus.py](gvido_bringup/scripts/zlac_modbus.py) | Принимает команды ROS, хранит задания и отвечает ПЛК. Публикует сводку состояния |
| [gvido_can_bringup.py](gvido_bringup/scripts/gvido_can_bringup.py) | Отдельный путь управления через CAN, который запускается отдельно от ZLAC/Modbus |

Панель `zlac_plc_panel` находится в [gvido_gui](../gvido_gui/README.md). Типы обоих сообщений описаны в [gvido_msg](../gvido_msg/README.md).

```mermaid
flowchart LR
    SDL["Xbox и SDL-драйвер"] -->|"/joy"| XBOX["zlac_xbox"]
    GUI["Панель оператора"] --> CMD["/manual_command"]
    XBOX --> CMD
    CMD --> GW["zlac_modbus · ROS и Modbus TCP"]
    PLC["ПЛК · клиент Modbus"] -->|"FC02, FC03, FC04: запросы чтения"| GW
    GW -->|"Run, Reset, цель вил и RPM"| PLC
    PLC -->|"FC15, FC16: ошибки и данные колёс"| GW
    GW --> FB["/plc_feedback"]
    FB --> GUI
    FB --> XBOX
```

1. Драйвер SDL публикует кнопки и оси в `/joy`. Обработчик Xbox переводит курки и стик в задания для двух колёс. Кнопки переключают флаги, меняют цель вил или лимит скорости.
2. Xbox и панель отправляют `gvido_msg/msg/ManualCommand` в один топик. Шлюз различает команды колёс и команды настроек. Настройки не продлевают тайм-аут команды хода.
3. ПЛК сам открывает TCP-соединение с компьютером. Шлюз возвращает два знаковых задания RPM, цель вил и биты разрешения по запросам ПЛК. Обратные записи ПЛК обновляют ошибки и значения колёс в памяти шлюза.
4. Каждые 100 мс шлюз публикует `gvido_msg/msg/PlcFeedback`. Панель отображает состояние, а Xbox использует принятый лимит и флаги. Ошибки и данные колёс помечаются устаревшими независимо через 500 мс без соответствующей записи.

| Операция ПЛК | Адрес | Что передаётся |
| --- | --- | --- |
| FC02, чтение | `0x0021`–`0x0028` | В частности, Run вил `0x0025`, Reset `0x0026`, левый и правый Run `0x0027`, `0x0028` |
| FC03, чтение | `0x0029`, `0x002A` | Задания левого и правого колёс в об/мин |
| FC04, чтение | `0x0000` | Абсолютная цель вил в сантиметрах |
| FC15, запись | `0x0011`–`0x0014` | Флаги ошибок ПЛК |
| FC16, запись | `0x0015`, `0x0016` | Слова обратной связи колёс в порядке регистров |

## Запуск

После [сборки и подключения окружения](../../README.md) локально можно запустить:

```zsh
ros2 launch gvido_bringup zlac_plc_manual.launch.py input:=xbox_gui \
  bind_address:=127.0.0.1 port:=1502
```

| Аргумент | По умолчанию | Что задаёт |
| --- | --- | --- |
| `input` | `xbox` | `xbox`, `gui` или `xbox_gui` |
| `bind_address` | `192.168.1.5` | Локальный адрес компьютера с ROS |
| `port` | `502` | TCP-порт сервера |
| `rpm_limit` | `0` | Значение в об/мин, соответствующее 100%, от 0 до 195 |
| `lift_max_cm` | `150` | Подтверждённая верхняя граница задания вил. `-1` отключает выдачу цели |
| `lift_initial_cm` | `0` | Начальная абсолютная цель вил. `-1` оставляет цель незаданной до команды |

Сервер использует Unit ID `1`. Перед запуском укажи в `bind_address` локальный IP компьютера с ROS, который ПЛК использует как адрес сервера. Для порта 502 процессу нужно право открыть этот порт. При ошибке bind проверь адрес, занятость порта и порог непривилегированных портов.

```zsh
ip -brief address
ss -ltn 'sport = :502'
sysctl net.ipv4.ip_unprivileged_port_start
```

## Как сохранить доступ к TCP-порту 502 после перезагрузки

В примерах ниже компьютер имеет адрес `192.168.1.5/24`, а ПЛК — `192.168.1.10/24`. В CODESYS в настройке адреса **сервера Modbus** укажи `192.168.1.5:502`, Unit ID `1`. Если на стенде другие адреса, подставь фактические. Выставь адрес компьютера в сохранённом профиле проводного подключения, например в настройках IPv4 выбери «Вручную», укажи адрес и маску, включи автоматическое подключение профиля. Тогда адрес восстановится при загрузке с подключённым Ethernet.

### Вариант 1. Запускать панель, Xbox и шлюз вручную

Создай постоянный файл sysctl и примени его сразу. Значение `502` — это нижняя граница непривилегированных портов. На компьютере обычные процессы смогут открывать весь диапазон TCP/UDP от 502 до 1023, который ранее требовал дополнительных прав. [Параметр ядра](https://docs.kernel.org/networking/ip-sysctl.html#ip-unprivileged-port-start-integer) · [Загрузка настроек sysctl при старте](https://www.freedesktop.org/software/systemd/man/latest/sysctl.d.html)

```bash
printf '%s\n' 'net.ipv4.ip_unprivileged_port_start = 502' |
  sudo tee /etc/sysctl.d/90-gvido-modbus.conf
sudo sysctl -p /etc/sysctl.d/90-gvido-modbus.conf
sysctl -n net.ipv4.ip_unprivileged_port_start
```

После перезагрузки право сохраняется. Порт начнёт слушаться, когда запустится шлюз:

```zsh
source ~/ros2_ws/install/setup.zsh
ros2 launch gvido_bringup zlac_plc_manual.launch.py input:=xbox_gui \
  bind_address:=192.168.1.5 port:=502
```

### Вариант 2. Сервер должен слушать 502 сразу после загрузки

Создай системный сервис `/etc/systemd/system/gvido-modbus.service` через `sudoedit`. В примере сервис работает от пользователя `rei`, а право открывать привилегированные порты выдаётся только процессам этого сервиса. Изменять системный порог из варианта 1 для этого способа не требуется. [Параметры systemd.exec](https://www.freedesktop.org/software/systemd/man/latest/systemd.exec.html)

```ini
[Unit]
Description=Gvido Modbus TCP
Wants=network-online.target
After=network-online.target

[Service]
Type=simple
User=rei
WorkingDirectory=/home/rei/ros2_ws
AmbientCapabilities=CAP_NET_BIND_SERVICE
CapabilityBoundingSet=CAP_NET_BIND_SERVICE
ExecStart=/bin/bash -c 'source /opt/ros/jazzy/setup.bash && source /home/rei/ros2_ws/install/setup.bash && exec ros2 run gvido_bringup zlac_modbus --ros-args -p bind_address:=192.168.1.5 -p port:=502 -p unit_id:=1 -p rpm_limit:=0 -p lift_max_cm:=-1 -p lift_initial_cm:=-1'
Restart=on-failure
RestartSec=5

[Install]
WantedBy=multi-user.target
```

Предел тяги в примере равен нулю, выдача цели вил отключена. После проверки адреса и CODESYS включи сервис:

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now gvido-modbus.service
systemctl status gvido-modbus.service
journalctl -u gvido-modbus.service -b -n 40 --no-pager
ss -ltn 'sport = :502'
```

Строка `LISTEN 192.168.1.5:502` подтверждает, что сервер слушает порт. Если ПЛК подключился, установленное соединение видно в `ss -tn 'sport = :502'`. При отсутствии строки `LISTEN` проверь адрес проводного интерфейса и журнал сервиса. Если строка есть, а соединения нет, проверь адрес назначения в CODESYS, маску сети и правила входящего TCP на компьютере.

При работающем сервисе запускай окно и Xbox отдельно в графическом сеансе. Полный `zlac_plc_manual.launch.py` запустит второй шлюз, который будет конкурировать за тот же порт.

```zsh
# Первый терминал
source ~/ros2_ws/install/setup.zsh
ros2 run gvido_gui zlac_plc_panel

# Второй терминал
source ~/ros2_ws/install/setup.zsh
ros2 launch gvido_bringup zlac_xbox_manual.launch.py
```

## Управление

Разрешение вил при запуске выключено. Шлюз отдаёт его в FC02, а сохранённую цель по-прежнему отдаёт в FC04. ПЛК должен учитывать бит разрешения при выполнении цели.

| Ввод Xbox | Действие |
| --- | --- |
| RT / LT | Вперёд / назад |
| X | Переключить разрешение выполнения задания вил (FC02, бит 0x0025) |
| LB / RB | Переключить левый / правый Run |
| B | Установить Reset и отключить оба Run или снять активный Reset |
| Правый стик по горизонтали | Поворот |
| Крестовина вверх / вниз | Изменить цель вил на +10 / −10 см |
| Y / A | Изменить общий лимит на +10 / −10 процентных пунктов |

Крестовина меняет сохранённую цель, начиная с 0 см при штатном запуске. Панель задаёт абсолютную цель в режимах `gui` и `xbox_gui`. Если явно задано `lift_initial_cm:=-1`, сначала задай допустимую высоту на панели. Кнопки изменения цели и лимита срабатывают один раз на нажатие. LB, RB, B и X переключают состояние по свежему `/plc_feedback`. Панель отображает те же флаги, которые публикует шлюз. Процент лимита при каждом запуске начинается с 0%. Аргумент `rpm_limit` задаёт потолок в об/мин, а Y и A меняют долю от него. Например, `rpm_limit:=100` и 20% дают 20 об/мин. При `rpm_ceiling: 0` итоговый лимит всегда 0 об/мин.

Знаки заданий колёс определяет сочетание хода и поворота. Шлюз ограничивает оба колеса общим лимитом, переводит результат в RPM и передаёт знаковые значения в виде 16-битных слов. При пропадании команды хода шлюз выдаёт 0 RPM после 250 мс, пока ПЛК продолжает опрос. При физическом обрыве Modbus остановка зависит от логики ПЛК. При потере команды хода последняя абсолютная цель вил сохраняется.

Карта регистров приведена в [README низкоуровневого ПО](../../ll_software/README.md). Перед ненулевым лимитом нужна стендовая проверка направлений, концевиков и остановки при потере связи.

## Диагностика

### Флаги RunZLCA

При запуске оба флага включены. Через `/manual_command` можно выключать и включать колёса независимо. Значения полей `run_left_mode` и `run_right_mode` означают: `0` сохранить текущее состояние, `1` выключить, `2` включить.

```zsh
# Выключить оба колеса.
ros2 topic pub --once /manual_command gvido_msg/msg/ManualCommand '{run_left_mode: 1, run_right_mode: 1}'
# Включить левое колесо, сохранив состояние правого.
ros2 topic pub --once /manual_command gvido_msg/msg/ManualCommand '{run_left_mode: 2}'
# Включить оба колеса.
ros2 topic pub --once /manual_command gvido_msg/msg/ManualCommand '{run_left_mode: 2, run_right_mode: 2}'
```

После изменения Run колёс шлюз обнуляет задания и ждёт нейтральную команду перед возобновлением хода. Для выключенного колеса выдаётся 0 об/мин.

Чтобы подать сброс, отправь `{run_left_mode: 1, run_right_mode: 1, reset_mode: 2}` в тот же топик. Когда ПЛК обработает сброс, отправь `{reset_mode: 1}`, чтобы снять сигнал. Значение `0` сохраняет состояние сброса.

```zsh
ros2 launch gvido_bringup zlac_plc_manual.launch.py --show-args
ros2 topic echo /joy
ros2 topic echo /manual_command
ros2 topic echo /plc_feedback
```

Флаги ошибок и слова колёс в `/plc_feedback` имеют независимые признаки свежести. Шлюз публикует принятый лимит, цель вил и разрешения каждые 100 мс. Поле `lift_target_valid` показывает, задана ли цель. При диагностике нулевой скорости проверь `rpm_ceiling`, `rpm_limit`, `run_left`, `run_right`, `reset_active` и задания колёс в `/manual_command`.
