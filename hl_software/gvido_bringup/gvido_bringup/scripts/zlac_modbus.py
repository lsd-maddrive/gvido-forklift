"""Modbus TCP-сервер для проекта Gvido."""

import asyncio
from time import monotonic

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException

from gvido_msg.msg import ManualCommand, PlcFeedback

from pymodbus.constants import ExcCodes
from pymodbus.server import ModbusTcpServer
from pymodbus.simulator import DataType, SimData, SimDevice


LIFT_ADDRESS = 0x0000
SPEED_ADDRESS = 0x0029
WHEEL_FEEDBACK_ADDRESS = 0x0015
ERROR_ADDRESS = 0x0011
DISCRETE_ADDRESS = 0x0021

RUN_LIFT_ADDRESS = 0x0025
RUN_LIFT_MASK = 1 << (RUN_LIFT_ADDRESS % 16)
RESET_ADDRESS = 0x0026
RESET_MASK = 1 << (RESET_ADDRESS % 16)
RUN_LEFT_MASK = 1 << (0x0027 % 16)
RUN_RIGHT_MASK = 1 << (0x0028 % 16)

COMMAND_TIMEOUT = 0.25
FEEDBACK_TIMEOUT = 0.5
DRIVE_MAX_RPM = 195


def clamp(value, low, high):
    return max(low, min(high, value))


def is_fresh(timestamp, timeout):
    return timestamp is not None and monotonic() - timestamp < timeout


class PlcBridge(Node):

    def __init__(self):
        super().__init__('zlac_modbus')

        # Параметры
        self.bind_address = self.declare_parameter('bind_address', '192.168.1.5').value
        self.port = self.declare_parameter('port', 1502).value
        self.unit_id = self.declare_parameter('unit_id', 1).value
        self.rpm_ceiling = self.declare_parameter('rpm_limit', 0).value
        self.rpm_limit_percent = self.declare_parameter('initial_rpm_percent', 0).value
        self.lift_max_cm = self.declare_parameter('lift_max_cm', 150).value
        initial_cm = self.declare_parameter('lift_initial_cm', 0).value

        # Проверка параметров
        if not 1 <= self.port <= 65535:
            raise ValueError('Invalid Modbus port')
        if not 0 <= self.unit_id <= 255:
            raise ValueError('Invalid Modbus Unit ID')
        if not 0 <= self.rpm_ceiling <= DRIVE_MAX_RPM:
            raise ValueError(f'rpm_limit must be 0..{DRIVE_MAX_RPM}')
        if not 0 <= self.rpm_limit_percent <= 100:
            raise ValueError('initial_rpm_percent must be 0..100')
        if self.lift_max_cm == -1 and initial_cm == 0:
            initial_cm = -1
        if not -1 <= initial_cm <= self.lift_max_cm <= 65535:
            raise ValueError('Invalid lift parameters')

        # Состояние
        self.lift_target_cm = initial_cm if initial_cm >= 0 else None
        self.left_rpm = self.right_rpm = 0
        self.command_at = None

        self.reset = False
        self.run_flags = RUN_LEFT_MASK | RUN_RIGHT_MASK
        self.require_neutral = True

        self.fault_flags = [False] * 4
        self.wheel_words_received = [0, 0]
        self.faults_at = self.wheels_at = None

        # ROS 2
        self.feedback = self.create_publisher(PlcFeedback, 'plc_feedback', 1)

        self.create_subscription(
            ManualCommand, 'manual_command', self.on_manual_command, 10)

        self.create_timer(
            0.1, self.publish_feedback,
            clock=Clock(clock_type=ClockType.STEADY_TIME))

        self.get_logger().info(
            f'Modbus TCP: {self.bind_address}:{self.port}, '
            f'Max RPM: {self.rpm_ceiling}')

    @property
    def rpm_limit(self):
        return round(self.rpm_ceiling * self.rpm_limit_percent / 100)

    def set_reset(self, active):
        """Установка и снятие сигнала ResetZLCA."""
        self.reset = active
        self.left_rpm = self.right_rpm = 0
        self.command_at = None
        self.require_neutral = True

        self.get_logger().info(f'ResetZLCA: {int(self.reset)}')

    def on_manual_command(self, cmd):
        if cmd.run_lift_mode == ManualCommand.RUN_DISABLE:
            self.run_flags &= ~RUN_LIFT_MASK
        elif cmd.run_lift_mode == ManualCommand.RUN_ENABLE:
            self.run_flags |= RUN_LIFT_MASK
        if cmd.run_left_mode != ManualCommand.RUN_KEEP or cmd.run_right_mode != ManualCommand.RUN_KEEP:
            self.set_run_flags(cmd.run_left_mode, cmd.run_right_mode)
            if cmd.reset_mode in (ManualCommand.RESET_ASSERT, ManualCommand.RESET_CLEAR):
                self.set_reset(cmd.reset_mode == ManualCommand.RESET_ASSERT)
            return
        if cmd.reset_mode in (ManualCommand.RESET_ASSERT, ManualCommand.RESET_CLEAR):
            self.set_reset(cmd.reset_mode == ManualCommand.RESET_ASSERT)
            return

        # Ограничение скорости
        if cmd.rpm_limit_mode == ManualCommand.RPM_SET:
            self.rpm_limit_percent = clamp(cmd.rpm_limit_percent, 0, 100)

        elif cmd.rpm_limit_mode == ManualCommand.RPM_STEP:
            self.rpm_limit_percent = clamp(
                self.rpm_limit_percent + cmd.rpm_limit_percent, 0, 100)

        # Управление вилами
        if cmd.lift_mode == ManualCommand.LIFT_SET:
            if 0 <= cmd.lift_cm <= self.lift_max_cm:
                self.lift_target_cm = cmd.lift_cm
            else:
                self.get_logger().warning('Lift target outside limits')

        elif cmd.lift_mode == ManualCommand.LIFT_STEP:
            if self.lift_target_cm is not None:
                self.lift_target_cm = clamp(
                    self.lift_target_cm + cmd.lift_cm, 0, self.lift_max_cm)
            else:
                self.get_logger().warning('Lift target is not initialized')

        if cmd.settings_only:
            return
        self.apply_wheel_rpm(cmd.left_rpm, cmd.right_rpm)

    def set_run_flags(self, left_mode, right_mode):
        flags = self.run_flags
        for mode, mask in ((left_mode, RUN_LEFT_MASK), (right_mode, RUN_RIGHT_MASK)):
            if mode == ManualCommand.RUN_DISABLE:
                flags &= ~mask
            elif mode == ManualCommand.RUN_ENABLE:
                flags |= mask
        if flags != self.run_flags:
            self.run_flags = flags
            self.left_rpm = self.right_rpm = 0
            self.command_at = None
            self.require_neutral = True

    def apply_wheel_rpm(self, left, right):
        if self.reset:
            return

        # После Reset необходимо получить нейтральную команду.
        if self.require_neutral:
            if left == 0 and right == 0:
                self.require_neutral = False
            return

        limit = self.rpm_ceiling
        self.left_rpm = clamp(left, -limit, limit)
        self.right_rpm = clamp(right, -limit, limit)
        self.command_at = monotonic()

    def get_wheel_words(self):
        # Reset и watchdog
        if self.reset or self.require_neutral:
            return [0, 0]

        if not is_fresh(self.command_at, COMMAND_TIMEOUT):
            return [0, 0]

        left, right = self.left_rpm, self.right_rpm
        if not self.run_flags & RUN_LEFT_MASK:
            left = 0
        if not self.run_flags & RUN_RIGHT_MASK:
            right = 0
        peak = max(abs(left), abs(right))
        limit = self.rpm_limit

        if peak > limit:
            scale = limit / peak
            left, right = round(left * scale), round(right * scale)

        return [left & 0xffff, right & 0xffff]

    def publish_feedback(self):
        self.feedback.publish(PlcFeedback(
            faults_valid=is_fresh(self.faults_at, FEEDBACK_TIMEOUT),
            engine_error=self.fault_flags[0],
            emergency_circuit_error=self.fault_flags[1],
            sensor_error=self.fault_flags[2],
            basing_error=self.fault_flags[3],

            wheels_valid=is_fresh(self.wheels_at, FEEDBACK_TIMEOUT),
            word_0015=self.wheel_words_received[0],
            word_0016=self.wheel_words_received[1],

            lift_target_valid=self.lift_target_cm is not None,
            lift_target_cm=self.lift_target_cm or 0,
            lift_max_cm=self.lift_max_cm,

            rpm_limit_percent=self.rpm_limit_percent,
            rpm_limit=self.rpm_limit,
            rpm_ceiling=self.rpm_ceiling,
            run_left=bool(self.run_flags & RUN_LEFT_MASK),
            run_right=bool(self.run_flags & RUN_RIGHT_MASK),
            reset_active=self.reset,
            run_lift=bool(self.run_flags & RUN_LIFT_MASK),
        ))

    async def on_request(self, function, start, address, count, registers, values):

        # FC03: задания скорости колёс
        if function == 3 and SPEED_ADDRESS <= address < address + count <= SPEED_ADDRESS + 2:
            offset = SPEED_ADDRESS - start
            registers[offset:offset + 2] = self.get_wheel_words()
            return None

        # FC04: заданная высота вил
        if function == 4 and address == LIFT_ADDRESS and count == 1:
            if self.lift_target_cm is None:
                return ExcCodes.ILLEGAL_ADDRESS
            registers[LIFT_ADDRESS - start] = self.lift_target_cm
            return None

        # FC02: разрешение вил, ResetZLCA и RunZLCA
        if function == 2 and DISCRETE_ADDRESS <= address < address + count <= DISCRETE_ADDRESS + 8:
            offset = DISCRETE_ADDRESS // 16 - start
            registers[offset] = self.run_flags | (
                RESET_MASK if self.reset else 0)
            return None

        # FC15: флаги ошибок
        if function == 15 and address == ERROR_ADDRESS and values is not None and len(values) == 4:
            self.fault_flags = list(values)
            self.faults_at = monotonic()
            return None

        # FC16: обратная связь колёс
        if function == 16 and address == WHEEL_FEEDBACK_ADDRESS and count == 2 and values is not None and len(values) == 2:
            self.wheel_words_received = list(values)
            self.wheels_at = monotonic()
            return None

        return ExcCodes.ILLEGAL_ADDRESS

    def make_device(self):
        return SimDevice(
            id=self.unit_id,
            simdata=[
                SimData(LIFT_ADDRESS, datatype=DataType.REGISTERS, readonly=True),
                SimData(ERROR_ADDRESS // 16, datatype=DataType.REGISTERS),
                SimData(DISCRETE_ADDRESS // 16, values=self.run_flags,
                        datatype=DataType.REGISTERS, readonly=True),
                SimData(WHEEL_FEEDBACK_ADDRESS, count=2, datatype=DataType.REGISTERS),
                SimData(SPEED_ADDRESS, count=2, datatype=DataType.REGISTERS, readonly=True),
            ],
            use_bit_addressing=True,
            action=self.on_request,
        )


async def serve(node):
    server = ModbusTcpServer(
        [node.make_device()], address=(node.bind_address, node.port))

    await server.serve_forever(background=True)
    node.get_logger().info('Modbus TCP server started')

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            await asyncio.sleep(0.01)
    finally:
        await server.shutdown()


def main(args=None):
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


if __name__ == '__main__':
    main()
