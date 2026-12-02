"""Обслуживает каналы Modbus проекта Gvido в CODESYS со стороны ROS."""

import asyncio
from math import isfinite
from time import monotonic

from gvido_msg.msg import ManualCommand, PlcFeedback
from pymodbus.constants import ExcCodes
from pymodbus.server import ModbusTcpServer
from pymodbus.simulator import DataType, SimData, SimDevice
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


LIFT_ADDRESS = 0x0000
SPEED_ADDRESS = 0x0029
WHEEL_FEEDBACK_ADDRESS = 0x0015
ERROR_ADDRESS = 0x0011
DISCRETE_ADDRESS = 0x0021
# Общая битовая адресация. ResetZLCA (0x26) сброшен, RunZLCA (0x27/0x28) установлены.
RUN_FLAGS_WORD = (1 << (0x0027 % 16)) | (1 << (0x0028 % 16))
COMMAND_TIMEOUT = 0.25
FEEDBACK_TIMEOUT = 0.5
DRIVE_MAX_RPM = 195


def wheel_words(drive, steering, limit):
    """Распределяет команды по колёсам и упаковывает знаковые RPM в слова Modbus."""
    steering = max(-1.0, min(1.0, steering))
    left, right = drive - steering, drive + steering
    scale = limit / max(1.0, abs(left), abs(right))
    return [round(left * scale) & 0xffff, round(right * scale) & 0xffff]


class PlcBridge(Node):
    """Выдаёт задания колёс и передаёт состояние ПЛК в ROS."""

    def __init__(self):
        super().__init__('gvido_modbus')
        self.bind_address = self.declare_parameter('bind_address', '127.0.0.1').value
        self.port = self.declare_parameter('port', 1502).value
        self.unit_id = self.declare_parameter('unit_id', 1).value
        self.rpm_ceiling = self.declare_parameter('rpm_limit', 0).value
        self.rpm_limit_percent = 0
        if not 1 <= self.port <= 65535 or not 0 <= self.unit_id <= 255:
            raise ValueError('Invalid Modbus port or Unit ID')
        if not 0 <= self.rpm_ceiling <= DRIVE_MAX_RPM:
            raise ValueError(f'rpm_limit must be between 0 and {DRIVE_MAX_RPM}')
        self.lift_max_cm = self.declare_parameter('lift_max_cm', -1).value
        initial_cm = self.declare_parameter('lift_initial_cm', -1).value
        if not -1 <= initial_cm <= self.lift_max_cm <= 65535:
            raise ValueError('Expected -1 <= lift_initial_cm <= lift_max_cm <= 65535')
        self.lift_target_cm = initial_cm if initial_cm >= 0 else None
        self.fault_flags = [False] * 4
        self.wheel_words_received = [0, 0]
        self.faults_at = None
        self.wheels_at = None
        self.feedback = self.create_publisher(PlcFeedback, 'plc_feedback', 1)
        self.feedback_timer = self.create_timer(
            0.1, self.publish_feedback, clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self.subscription = self.create_subscription(
            ManualCommand, 'manual_command', self.on_command, 10,
        )
        self.drive = 0
        self.steering = 0.0
        self.command_at = None

    def on_command(self, command):
        if command.rpm_limit_mode == ManualCommand.RPM_SET:
            self.rpm_limit_percent = max(0, min(100, command.rpm_limit_percent))
        elif command.rpm_limit_mode == ManualCommand.RPM_STEP:
            self.rpm_limit_percent = max(
                0, min(100, self.rpm_limit_percent + command.rpm_limit_percent),
            )
        if command.settings_only:
            return
        if command.drive not in (-1, 0, 1) or not isfinite(command.steering):
            self.command_at = None
            return
        self.drive = command.drive
        self.steering = command.steering
        self.command_at = monotonic()
        if command.lift_mode == ManualCommand.LIFT_SET:
            self.apply_lift_setpoint(command.lift_cm)
        elif command.lift_mode == ManualCommand.LIFT_STEP:
            self.apply_lift_step(command.lift_cm)

    @property
    def rpm_limit(self):
        return round(self.rpm_ceiling * self.rpm_limit_percent / 100)

    def publish_feedback(self):
        now = monotonic()
        faults_valid = self.faults_at is not None and now - self.faults_at < FEEDBACK_TIMEOUT
        wheels_valid = self.wheels_at is not None and now - self.wheels_at < FEEDBACK_TIMEOUT
        self.feedback.publish(PlcFeedback(
            faults_valid=faults_valid,
            engine_error=self.fault_flags[0],
            emergency_circuit_error=self.fault_flags[1],
            sensor_error=self.fault_flags[2],
            basing_error=self.fault_flags[3],
            wheels_valid=wheels_valid,
            word_0015=self.wheel_words_received[0],
            word_0016=self.wheel_words_received[1],
            lift_target_valid=self.lift_target_cm is not None,
            lift_target_cm=self.lift_target_cm or 0,
            rpm_limit_percent=self.rpm_limit_percent,
            rpm_limit=self.rpm_limit,
            rpm_ceiling=self.rpm_ceiling,
        ))

    def apply_lift_setpoint(self, height):
        if 0 <= height <= self.lift_max_cm:
            self.lift_target_cm = height
        else:
            self.get_logger().warning(f'Lift target {height} cm outside 0..{self.lift_max_cm}')

    def apply_lift_step(self, delta):
        if self.lift_target_cm is None:
            self.get_logger().warning('Set an initial lift target before using lift steps')
            return
        self.lift_target_cm = max(0, min(self.lift_max_cm, self.lift_target_cm + delta))

    async def on_request(self, function, start, address, count, registers, values):
        """Обслуживает каналы ПЛК и отклоняет запросы вне карты адресов."""
        if function == 3 and SPEED_ADDRESS <= address < address + count <= SPEED_ADDRESS + 2:
            fresh = self.command_at is not None and monotonic() - self.command_at < COMMAND_TIMEOUT
            offset = SPEED_ADDRESS - start
            registers[offset:offset + 2] = (
                wheel_words(self.drive, self.steering, self.rpm_limit) if fresh else [0, 0]
            )
            return None
        if function == 4 and address == LIFT_ADDRESS and count == 1:
            if self.lift_target_cm is None:
                return ExcCodes.ILLEGAL_ADDRESS
            registers[LIFT_ADDRESS - start] = self.lift_target_cm
            return None
        if function == 2 and address == DISCRETE_ADDRESS:
            return None
        if (
            function == 15 and address == ERROR_ADDRESS
            and values is not None and len(values) == 4
        ):
            self.fault_flags = list(values)
            self.faults_at = monotonic()
            return None
        if (
            function == 16 and address == WHEEL_FEEDBACK_ADDRESS
            and count == 2 and values is not None and len(values) == 2
        ):
            self.wheel_words_received = list(values)
            self.wheels_at = monotonic()
            return None
        return ExcCodes.ILLEGAL_ADDRESS

    def make_device(self):
        """Создаёт карту регистров для опроса со стороны ПЛК."""
        return SimDevice(
            id=self.unit_id,
            simdata=[
                SimData(LIFT_ADDRESS, datatype=DataType.REGISTERS, readonly=True),
                SimData(ERROR_ADDRESS // 16, datatype=DataType.REGISTERS),
                SimData(
                    DISCRETE_ADDRESS // 16, values=RUN_FLAGS_WORD,
                    datatype=DataType.REGISTERS, readonly=True,
                ),
                SimData(WHEEL_FEEDBACK_ADDRESS, count=2, datatype=DataType.REGISTERS),
                SimData(SPEED_ADDRESS, count=2, datatype=DataType.REGISTERS, readonly=True),
            ],
            use_bit_addressing=True,
            action=self.on_request,
        )


async def serve(node):
    """Обрабатывает события ROS в цикле Modbus-сервера."""
    server = ModbusTcpServer(
        [node.make_device()], address=(node.bind_address, node.port),
    )
    await server.serve_forever(background=True)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            await asyncio.sleep(0.01)
    finally:
        await server.shutdown()


def main(args=None):
    """Запускает шлюз ПЛК."""
    rclpy.init(args=args)
    node = None
    try:
        node = PlcBridge()
        asyncio.run(serve(node))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
