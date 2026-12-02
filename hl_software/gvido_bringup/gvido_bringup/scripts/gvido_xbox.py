"""Преобразует ввод Xbox через SDL в команды ручного управления Gvido."""

from math import isfinite

from gvido_msg.msg import ManualCommand
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy


class XboxTeleop(Node):
    """Публикует ручные команды и выдаёт нейтраль при пропадании джойстика."""

    LEFT_BUMPER = 9
    RIGHT_BUMPER = 10
    BUTTON_A = 0
    BUTTON_Y = 3
    DPAD_UP = 11
    DPAD_DOWN = 12
    RIGHT_STICK_X = 2
    JOY_TIMEOUT_NS = 250_000_000

    def __init__(self):
        super().__init__('gvido_xbox')
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.last_input_ns = None
        self.armed = False
        self.lift_buttons_released = True
        self.rpm_buttons_released = True
        self.command = ManualCommand()
        self.publisher = self.create_publisher(ManualCommand, 'manual_command', 10)
        self.subscription = self.create_subscription(
            Joy, 'joy', self.on_joy, qos_profile_sensor_data,
        )
        self.timer = self.create_timer(0.05, self.publish_command, clock=self.steady_clock)

    def input_expired(self, now_ns):
        return (
            self.last_input_ns is None
            or now_ns - self.last_input_ns >= self.JOY_TIMEOUT_NS
        )

    def on_joy(self, message):
        now_ns = self.steady_clock.now().nanoseconds
        if self.input_expired(now_ns):
            self.armed = False
        if (
            len(message.buttons) <= self.DPAD_DOWN
            or len(message.axes) <= self.RIGHT_STICK_X
            or not isfinite(message.axes[self.RIGHT_STICK_X])
        ):
            self.last_input_ns = None
            self.armed = False
            return

        self.last_input_ns = now_ns
        forward = bool(message.buttons[self.RIGHT_BUMPER])
        reverse = bool(message.buttons[self.LEFT_BUMPER])
        raise_forks = bool(message.buttons[self.DPAD_UP])
        lower_forks = bool(message.buttons[self.DPAD_DOWN])
        increase_rpm = bool(message.buttons[self.BUTTON_Y])
        decrease_rpm = bool(message.buttons[self.BUTTON_A])
        steering = max(-1.0, min(1.0, message.axes[self.RIGHT_STICK_X]))
        if not self.armed:
            self.armed = not (
                forward or reverse or raise_forks or lower_forks
                or increase_rpm or decrease_rpm or steering
            )
            self.lift_buttons_released = self.armed
            self.rpm_buttons_released = self.armed
            self.command = ManualCommand()
            return

        self.command = ManualCommand(
            drive=int(forward) - int(reverse),
            steering=steering,
        )
        lift_step = self.lift_buttons_released and raise_forks != lower_forks
        rpm_step = self.rpm_buttons_released and increase_rpm != decrease_rpm
        self.lift_buttons_released = not (raise_forks or lower_forks)
        self.rpm_buttons_released = not (increase_rpm or decrease_rpm)
        if lift_step or rpm_step:
            self.publish_command(
                lift_mode=ManualCommand.LIFT_STEP if lift_step else ManualCommand.LIFT_KEEP,
                lift_cm=(10 if raise_forks else -10) if lift_step else 0,
                rpm_limit_mode=ManualCommand.RPM_STEP if rpm_step else ManualCommand.RPM_KEEP,
                rpm_limit_percent=(10 if increase_rpm else -10) if rpm_step else 0,
            )

    def publish_command(self, **updates):
        if self.input_expired(self.steady_clock.now().nanoseconds):
            self.armed = False
            self.command = ManualCommand()
        command = ManualCommand(
            drive=self.command.drive,
            steering=self.command.steering,
            **updates,
        )
        command.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(command)


def main(args=None):
    """Запускает узел ручного управления."""
    rclpy.init(args=args)
    node = XboxTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
