"""Подключает панель Qt Quick к командам и обратной связи ROS 2."""

from pathlib import Path
import sys
from time import monotonic

from ament_index_python.packages import get_package_share_directory
from gvido_msg.msg import ManualCommand, PlcFeedback
from PySide6.QtCore import QObject, Property, QTimer, QUrl, Signal, Slot
from PySide6.QtGui import QGuiApplication
from PySide6.QtQml import QQmlApplicationEngine
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


FEEDBACK_TIMEOUT = 0.5


class PanelBridge(QObject):
    """Передаёт команды и обновляет модель окна по обратной связи шлюза."""

    stateChanged = Signal()
    statusChanged = Signal()

    def __init__(self, node):
        super().__init__()
        self.node = node
        self.publisher = node.create_publisher(ManualCommand, 'manual_command', 10)
        self.subscription = node.create_subscription(
            PlcFeedback, 'plc_feedback', self.receive_feedback, 1,
        )
        self.last_feedback = None
        self.snapshot = {'ready': False}
        self.status_text = ''

    @Property('QVariantMap', notify=stateChanged)
    def state(self):
        return self.snapshot

    @Property(str, notify=statusChanged)
    def status(self):
        return self.status_text

    def receive_feedback(self, message):
        self.last_feedback = monotonic()
        snapshot = {
            'ready': True,
            'faultsValid': message.faults_valid,
            'faults': [
                message.engine_error, message.emergency_circuit_error,
                message.sensor_error, message.basing_error,
            ],
            'wheelsValid': message.wheels_valid,
            'wheelWords': [message.word_0015, message.word_0016],
            'heightValid': message.lift_target_valid,
            'height': message.lift_target_cm,
            'heightMax': message.lift_max_cm,
            'rpmLimit': message.rpm_limit,
            'rpmPercent': message.rpm_limit_percent,
            'leftRun': message.run_left,
            'liftRun': message.run_lift,
            'rightRun': message.run_right,
            'resetting': message.reset_active,
        }
        if snapshot != self.snapshot:
            self.snapshot = snapshot
            self.stateChanged.emit()

    def expire_feedback(self):
        if self.snapshot['ready'] and monotonic() - self.last_feedback >= FEEDBACK_TIMEOUT:
            self.snapshot = {'ready': False}
            self.stateChanged.emit()

    def publish(self, description, **fields):
        if not self.snapshot['ready']:
            return
        command = ManualCommand(settings_only=True, **fields)
        command.header.stamp = self.node.get_clock().now().to_msg()
        self.publisher.publish(command)
        self.status_text = description
        self.statusChanged.emit()

    @Slot(int)
    def setHeight(self, height):
        if self.snapshot['ready'] and 0 <= height <= self.snapshot['heightMax']:
            self.publish('Запрошена высота: {} см'.format(height),
                         lift_mode=ManualCommand.LIFT_SET, lift_cm=height)

    @Slot(int, bool)
    def setRun(self, side, enabled):
        if side in (0, 1):
            field = 'run_left_mode' if side == 0 else 'run_right_mode'
            mode = ManualCommand.RUN_ENABLE if enabled else ManualCommand.RUN_DISABLE
            self.publish('Отправлена команда Run', **{field: mode})

    @Slot(bool)
    def setLiftRun(self, enabled):
        mode = ManualCommand.RUN_ENABLE if enabled else ManualCommand.RUN_DISABLE
        self.publish('Отправлена команда разрешения вил', run_lift_mode=mode)

    @Slot()
    def assertReset(self):
        self.publish(
            'Отправлен Reset с отключением обоих Run',
            run_left_mode=ManualCommand.RUN_DISABLE,
            run_right_mode=ManualCommand.RUN_DISABLE,
            reset_mode=ManualCommand.RESET_ASSERT,
        )

    @Slot()
    def clearReset(self):
        self.publish('Отправлено снятие Reset', reset_mode=ManualCommand.RESET_CLEAR)


def main(args=None):
    """Запускает панель и обрабатывает события ROS в цикле Qt."""
    app = QGuiApplication([sys.argv[0]])
    rclpy.init(args=args)
    node = Node('zlac_plc_panel')
    engine = QQmlApplicationEngine()
    bridge = PanelBridge(node)
    timer = QTimer()

    def poll_ros():
        if not node.context.ok():
            app.quit()
            return
        try:
            rclpy.spin_once(node, timeout_sec=0)
        except ExternalShutdownException:
            app.quit()
            return
        bridge.expire_feedback()

    try:
        engine.setInitialProperties({'bridge': bridge})
        path = Path(get_package_share_directory('gvido_gui')) / 'qml' / 'Main.qml'
        engine.load(QUrl.fromLocalFile(str(path)))
        if not engine.rootObjects():
            return 1
        timer.timeout.connect(poll_ros)
        timer.start(20)
        return app.exec()
    finally:
        timer.stop()
        node.destroy_node()
        rclpy.try_shutdown()
