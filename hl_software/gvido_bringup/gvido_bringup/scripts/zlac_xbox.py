"""Управление Gvido с джойстика Xbox."""

from math import isfinite

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException

from sensor_msgs.msg import Joy
from gvido_msg.msg import ManualCommand, PlcFeedback


class XboxTeleop(Node):
    LEFT_TRIGGER = 4
    RIGHT_TRIGGER = 5
    RIGHT_STICK_X = 2

    BUTTON_A = 0
    BUTTON_X = 1
    BUTTON_B = 2
    BUTTON_Y = 3
    BUTTON_LB = 9
    BUTTON_RB = 10
    DPAD_UP = 11
    DPAD_DOWN = 12

    JOY_TIMEOUT_NS = 250_000_000
    FEEDBACK_TIMEOUT_NS = 500_000_000
    DEADZONE = 0.05
    MAX_RPM = 195

    def __init__(self):
        super().__init__('zlac_xbox')

        self.clock = Clock(clock_type=ClockType.STEADY_TIME)

        self.last_input = None
        self.last_feedback = None
        self.plc_feedback = None
        self.plc_buttons_held = (False, False, False, False)
        self.armed = False

        self.drive = 0.0
        self.steering = 0.0
        # Use the nominal scale until the gateway reports its configured limit.
        self.rpm_limit = self.MAX_RPM

        self.lift_released = True
        self.rpm_released = True

        self.manual_pub = self.create_publisher(
            ManualCommand, 'manual_command', 10)

        self.joy_sub = self.create_subscription(
            Joy, 'joy', self.on_joy, qos_profile_sensor_data)

        self.feedback_sub = self.create_subscription(
            PlcFeedback, 'plc_feedback', self.on_feedback, 1)

        self.timer = self.create_timer(
            0.05, self.publish_wheels, clock=self.clock)

    def now(self):
        return self.clock.now().nanoseconds

    def expired(self, timestamp, timeout):
        return timestamp is None or self.now() - timestamp >= timeout

    def deadzone(self, value):
        return 0.0 if abs(value) < self.DEADZONE else value

    def on_feedback(self, msg):
        self.last_feedback = self.now()
        self.plc_feedback = msg
        self.rpm_limit = max(0, min(self.MAX_RPM, msg.rpm_limit))

    def on_joy(self, msg):
        if self.expired(self.last_input, self.JOY_TIMEOUT_NS):
            self.armed = False

        if (
            len(msg.axes) <= self.RIGHT_TRIGGER
            or len(msg.buttons) <= self.DPAD_DOWN
            or not all(isfinite(msg.axes[i]) for i in (2, 4, 5))
        ):
            self.last_input = None
            self.armed = False
            self.drive = self.steering = 0.0
            return

        self.last_input = self.now()

        # Курки: 0 — отпущен, -1 — полностью нажат.
        forward = self.deadzone(
            max(0.0, min(1.0, -msg.axes[self.RIGHT_TRIGGER])))

        reverse = self.deadzone(
            max(0.0, min(1.0, -msg.axes[self.LEFT_TRIGGER])))

        steering = self.deadzone(
            max(-1.0, min(1.0, -msg.axes[self.RIGHT_STICK_X])))

        up = bool(msg.buttons[self.DPAD_UP])
        down = bool(msg.buttons[self.DPAD_DOWN])
        increase = bool(msg.buttons[self.BUTTON_Y])
        decrease = bool(msg.buttons[self.BUTTON_A])

        plc_buttons = tuple(
            bool(msg.buttons[index]) for index in
            (self.BUTTON_LB, self.BUTTON_RB, self.BUTTON_B, self.BUTTON_X)
        )
        left_pressed, right_pressed, reset_pressed, lift_pressed = (
            pressed and not held for pressed, held in zip(plc_buttons, self.plc_buttons_held)
        )
        self.plc_buttons_held = plc_buttons

        # Активация только после отпускания органов управления.
        if not self.armed:
            self.armed = not any((
                forward, reverse, steering,
                up, down, increase, decrease, *plc_buttons,
            ))
            self.lift_released = self.armed
            self.rpm_released = self.armed
            self.drive = self.steering = 0.0
            return

        if left_pressed or right_pressed or reset_pressed or lift_pressed:
            if not self.expired(self.last_feedback, self.FEEDBACK_TIMEOUT_NS):
                self.publish_plc_controls(left_pressed, right_pressed, reset_pressed, lift_pressed)
                self.armed = False
                self.drive = self.steering = 0.0
                return

        # Одновременное нажатие курков — остановка.
        if forward > 0 and reverse > 0:
            self.drive = self.steering = 0.0
        else:
            self.drive = forward - reverse
            self.steering = steering

        lift_step = self.lift_released and up != down
        rpm_step = self.rpm_released and increase != decrease

        self.lift_released = not (up or down)
        self.rpm_released = not (increase or decrease)

        if lift_step or rpm_step:
            cmd = ManualCommand(
                settings_only=True,
                lift_mode=(
                    ManualCommand.LIFT_STEP if lift_step
                    else ManualCommand.LIFT_KEEP
                ),
                lift_cm=(10 if up else -10) if lift_step else 0,
                rpm_limit_mode=(
                    ManualCommand.RPM_STEP if rpm_step
                    else ManualCommand.RPM_KEEP
                ),
                rpm_limit_percent=(
                    (10 if increase else -10) if rpm_step else 0
                ),
            )
            cmd.header.stamp = self.get_clock().now().to_msg()
            self.manual_pub.publish(cmd)

    def publish_plc_controls(self, left_pressed, right_pressed, reset_pressed, lift_pressed):
        feedback = self.plc_feedback
        command = ManualCommand(settings_only=True)

        if reset_pressed:
            if feedback.reset_active:
                command.reset_mode = ManualCommand.RESET_CLEAR
            else:
                command.reset_mode = ManualCommand.RESET_ASSERT
                command.run_left_mode = ManualCommand.RUN_DISABLE
                command.run_right_mode = ManualCommand.RUN_DISABLE
        else:
            if lift_pressed:
                command.run_lift_mode = (
                    ManualCommand.RUN_DISABLE if feedback.run_lift else ManualCommand.RUN_ENABLE
                )
            if left_pressed:
                command.run_left_mode = (
                    ManualCommand.RUN_DISABLE if feedback.run_left else ManualCommand.RUN_ENABLE
                )
            if right_pressed:
                command.run_right_mode = (
                    ManualCommand.RUN_DISABLE if feedback.run_right else ManualCommand.RUN_ENABLE
                )

        command.header.stamp = self.get_clock().now().to_msg()
        self.manual_pub.publish(command)

    def calculate_rpm(self):
        left = self.drive - self.steering
        right = self.drive + self.steering

        scale = self.rpm_limit / max(1.0, abs(left), abs(right))

        return round(left * scale), round(right * scale)

    def publish_wheels(self):
        if self.expired(self.last_input, self.JOY_TIMEOUT_NS):
            self.armed = False
            self.drive = self.steering = 0.0

        left, right = self.calculate_rpm() if self.armed else (0, 0)

        self.send_wheels(left, right)

    def send_wheels(self, left, right):
        cmd = ManualCommand(
            left_rpm=left,
            right_rpm=right,
        )
        cmd.header.stamp = self.get_clock().now().to_msg()
        self.manual_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = XboxTeleop()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.send_wheels(0, 0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
