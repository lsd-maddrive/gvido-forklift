"""Панель ручного управления и обратной связи ПЛК."""

from time import monotonic
import tkinter as tk
from tkinter import ttk

from gvido_msg.msg import ManualCommand, PlcFeedback
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


FAULTS = {
    'engine_error': 'Двигатель',
    'emergency_circuit_error': 'Аварийная цепь',
    'sensor_error': 'Датчики',
    'basing_error': 'Базирование',
}
FEEDBACK_TIMEOUT = 0.5
BACKGROUND = '#12171d'
SURFACE = '#1b232d'
BORDER = '#323d49'
TEXT = '#edf2f7'
MUTED = '#a5b2c2'
ORANGE = '#ff9448'
GREEN = '#79d8ac'
RED = '#ff8590'


class PlcPanel:
    """Обрабатывает события Tk и ROS в одном потоке."""

    def __init__(self, root, node):
        self.root = root
        self.node = node
        self.publisher = node.create_publisher(ManualCommand, 'manual_command', 10)
        self.feedback_subscription = node.create_subscription(
            PlcFeedback, 'plc_feedback', self.on_feedback, 10,
        )
        self.feedback_at = None
        self.wheel_text = tk.StringVar(value='Нет данных колёс')
        self.lift_entry = tk.StringVar()
        self.rpm_status = tk.StringVar(value='Лимит: —')
        self.lift_status = tk.StringVar(value='Задание вил: —')
        self.status = tk.StringVar(value='Готово')
        self.feedback_status = tk.StringVar()
        self.fault_values = {field: tk.StringVar(value='—') for field in FAULTS}
        self.build_window()
        root.after(0, self.update)

    def build_window(self):
        self.root.title('Gvido | Панель штабеллера')
        self.root.configure(background=BACKGROUND)
        self.root.minsize(1000, 640)
        self.root.geometry('1160x660')
        style = ttk.Style(self.root)
        style.theme_use('clam')

        for name, background, foreground, hover in (
            ('Primary', ORANGE, '#16100c', '#ffb375'),
            ('Secondary', '#2b333d', TEXT, '#394655'),
            ('Reset', '#482b32', '#ffdbe1', '#633744'),
        ):
            button = f'{name}.TButton'
            style.configure(button, background=background, foreground=foreground,
                            bordercolor=background, lightcolor=background, darkcolor=background,
                            padding=(12, 9), font=('TkDefaultFont', 10, 'bold'))
            style.map(button, background=[('pressed', BORDER), ('active', hover)])
        style.configure('Height.TEntry', fieldbackground='#11171e', foreground=TEXT,
                        insertcolor=TEXT, bordercolor=BORDER, padding=8)

        layout = tk.Frame(self.root, bg=BACKGROUND, padx=24, pady=20)
        layout.pack(fill='both', expand=True)
        for column, width in enumerate((320, 300, 264)):
            layout.columnconfigure(column, weight=1, minsize=width)
        layout.rowconfigure(1, weight=1)

        header = tk.Frame(layout, bg=BACKGROUND)
        header.grid(row=0, column=0, columnspan=3, sticky='ew', pady=(0, 18))
        name = tk.Frame(header, bg=BACKGROUND)
        name.pack(side='left')
        tk.Label(name, text='Gvido', bg=BACKGROUND, fg=ORANGE,
                 font=('TkDefaultFont', 24, 'bold')).pack(side='left')
        tk.Label(name, text='Панель штабеллера', bg=BACKGROUND, fg=TEXT,
                 font=('TkDefaultFont', 15), padx=14).pack(side='left')
        self.connection_label = tk.Label(header, textvariable=self.feedback_status,
                                         bg=SURFACE, fg=ORANGE, padx=14, pady=8,
                                         font=('TkDefaultFont', 10, 'bold'))
        self.connection_label.pack(side='right')

        controls = tk.Frame(layout, bg=BACKGROUND)
        controls.grid(row=1, column=0, sticky='nsew', padx=(0, 12))

        lift = self.card(controls, 'Высота вил')
        lift.pack(fill='x', pady=(0, 12))
        target = tk.Frame(lift, bg=SURFACE)
        target.pack(fill='x')
        target.columnconfigure(0, weight=1)
        entry = ttk.Entry(target, textvariable=self.lift_entry, width=6,
                          style='Height.TEntry', font=('TkDefaultFont', 20))
        entry.grid(row=0, column=0, sticky='ew')
        entry.bind('<Return>', self.send_lift_target)
        tk.Label(target, text='см', bg=SURFACE, fg=MUTED, padx=8).grid(row=0, column=1)
        ttk.Button(target, text='Задать', style='Primary.TButton',
                   command=self.send_lift_target).grid(row=0, column=2, sticky='ns')
        tk.Label(lift, textvariable=self.lift_status, bg=SURFACE, fg=MUTED).pack(
            anchor='w', pady=(8, 0),
        )

        drive = self.card(controls, 'Разрешение привода')
        drive.pack(fill='x', pady=(0, 12))
        self.lift_run_status = tk.StringVar(value='Вилы · нет данных')
        for side, label in (('left', 'Левый Run'), ('right', 'Правый Run'), ('lift', 'Вилы')):
            row = tk.Frame(drive, bg=SURFACE)
            row.pack(fill='x', pady=3)
            if side == 'lift':
                tk.Label(row, textvariable=self.lift_run_status, bg=SURFACE, fg=TEXT).pack(side='left')
            else:
                tk.Label(row, text=label, bg=SURFACE, fg=TEXT).pack(side='left')
            for enabled, text in ((False, 'Выкл.'), (True, 'Вкл.')):
                ttk.Button(
                    row, text=text, style='Secondary.TButton',
                    command=lambda side=side, enabled=enabled: self.send_run(side, enabled),
                ).pack(side='right', padx=(5, 0))

        reset = self.card(controls, 'Сброс ошибки')
        reset.pack(fill='x')
        actions = tk.Frame(reset, bg=SURFACE)
        actions.pack(fill='x')
        ttk.Button(actions, text='Подать Reset', style='Reset.TButton',
                   command=self.assert_reset).pack(side='left', padx=(0, 8))
        ttk.Button(actions, text='Снять Reset', style='Secondary.TButton',
                   command=self.clear_reset).pack(side='left')
        tk.Label(reset, text='Подача Reset выключает оба Run', bg=SURFACE,
                 fg=MUTED).pack(anchor='w', pady=(8, 0))

        machine = tk.Frame(layout, bg=BACKGROUND, highlightbackground=BORDER,
                           highlightthickness=1)
        machine.grid(row=1, column=1, sticky='nsew')
        self.draw_stacker(machine)

        telemetry = tk.Frame(layout, bg=BACKGROUND)
        telemetry.grid(row=1, column=2, sticky='nsew', padx=(12, 0))
        feedback = self.card(telemetry, 'Диагностика ПЛК')
        feedback.pack(fill='x', pady=(0, 12))
        self.fault_labels = {}
        for field, label in FAULTS.items():
            line = tk.Frame(feedback, bg=SURFACE, pady=8)
            line.pack(fill='x')
            tk.Label(line, text=label, bg=SURFACE, fg=TEXT).pack(side='left')
            value = tk.Label(line, textvariable=self.fault_values[field],
                             bg=SURFACE, fg=MUTED, font=('TkDefaultFont', 10, 'bold'))
            value.pack(side='right')
            self.fault_labels[field] = value

        wheels = self.card(telemetry, 'Колёса')
        wheels.pack(fill='x')
        tk.Label(wheels, text='Обратная связь · WORD', bg=SURFACE, fg=MUTED).pack(anchor='w')
        tk.Label(wheels, textvariable=self.wheel_text, bg=SURFACE, fg=TEXT,
                 font='TkFixedFont').pack(anchor='w', pady=(6, 8))
        tk.Label(wheels, textvariable=self.rpm_status, bg=SURFACE, fg=MUTED).pack(anchor='w')

        tk.Label(layout, textvariable=self.status, bg=SURFACE, fg=TEXT, anchor='w',
                 padx=14, pady=9).grid(
            row=2, column=0, columnspan=3, sticky='ew', pady=(12, 0),
        )

    def card(self, parent, title):
        """Создаёт секцию с заголовком и общими отступами."""
        frame = tk.Frame(parent, bg=SURFACE, padx=14, pady=12,
                         highlightbackground=BORDER, highlightthickness=1)
        tk.Label(frame, text=title, bg=SURFACE, fg=TEXT,
                 font=('TkDefaultFont', 12, 'bold')).pack(anchor='w', pady=(0, 8))
        return frame

    def draw_stacker(self, parent):
        """Рисует мачту, вилы и опорные лапы штабеллера по фото."""
        canvas = tk.Canvas(parent, width=294, height=420, bg=BACKGROUND, highlightthickness=0)
        canvas.pack(expand=True)
        for x in range(15, 290, 22):
            canvas.create_line(x, 16, x, 398, fill='#22272c')
        for y in range(24, 401, 22):
            canvas.create_line(14, y, 280, y, fill='#22272c')
        canvas.create_oval(30, 340, 265, 389, fill='#0e1012', outline='')
        canvas.create_polygon(139, 321, 242, 343, 232, 362, 117, 340,
                              fill='#914420', outline='#c96731', width=2)
        for x, y in ((143, 327), (238, 352)):
            canvas.create_oval(x - 14, y - 17, x + 14, y + 17, fill='#0e1012', outline=BORDER)
            canvas.create_oval(x - 7, y - 10, x + 7, y + 10, fill='#777e86', outline='')

        for x, y in ((143, 50), (233, 73)):
            canvas.create_polygon(x, y, x + 11, y - 4, x + 11, y + 269,
                                  x, y + 277, fill='#d4652a', outline=ORANGE, width=2)
            canvas.create_line(x + 3, y + 10, x + 3, y + 259, fill='#e4b097', width=2)
        canvas.create_polygon(139, 48, 149, 42, 245, 65, 242, 77, 140, 54,
                              fill=ORANGE, outline='#ffc494')
        canvas.create_line(190, 59, 190, 324, fill='#a5adb8', width=3)
        for base_x, base_y in ((152, 333), (206, 347)):
            canvas.create_polygon(base_x, base_y, base_x + 13, base_y + 4,
                                  base_x - 73, base_y + 46, base_x - 89, base_y + 41,
                                  fill='#c45b28', outline='#f08242', width=2)
            canvas.create_oval(base_x - 83, base_y + 42, base_x - 74, base_y + 50,
                               fill='#a5adb8', outline='')
        canvas.create_polygon(138, 210, 165, 219, 176, 232, 222, 243, 231, 236,
                              242, 239, 242, 285, 138, 261, fill='#d4672c',
                              outline=ORANGE, width=2)
        canvas.create_polygon(179, 238, 199, 244, 189, 254, fill=BACKGROUND, outline='')
        for base_x, base_y in ((158, 253), (207, 265)):
            canvas.create_polygon(base_x, base_y, base_x + 15, base_y + 4,
                                  base_x - 74, base_y + 47, base_x - 91, base_y + 42,
                                  fill=ORANGE, outline='#ffc494', width=2)
            canvas.create_line(base_x - 90, base_y + 43, base_x - 74, base_y + 48,
                               fill='#a5adb8', width=3)

    def send_lift_target(self, _event=None):
        try:
            height = int(self.lift_entry.get())
        except ValueError:
            height = -1
        if not 0 <= height <= 65535:
            self.status.set('Введите целое число от 0 до 65535')
            return
        self.publish_command(lift_mode=ManualCommand.LIFT_SET, lift_cm=height)
        self.status.set(f'Запрошена высота {height} см')

    def send_run(self, side, enabled):
        mode = ManualCommand.RUN_ENABLE if enabled else ManualCommand.RUN_DISABLE
        self.publish_command(**{f'run_{side}_mode': mode})
        label = {'left': 'левый Run', 'right': 'правый Run', 'lift': 'разрешение вил'}[side]
        action = 'включить' if enabled else 'выключить'
        self.status.set(f'Отправлена команда {action} {label}')

    def assert_reset(self):
        self.publish_command(
            run_left_mode=ManualCommand.RUN_DISABLE,
            run_right_mode=ManualCommand.RUN_DISABLE,
            reset_mode=ManualCommand.RESET_ASSERT,
        )
        self.status.set('Отправлен Reset с отключением обоих Run')

    def clear_reset(self):
        self.publish_command(reset_mode=ManualCommand.RESET_CLEAR)
        self.status.set('Отправлено снятие Reset')

    def publish_command(self, **fields):
        command = ManualCommand(settings_only=True, **fields)
        command.header.stamp = self.node.get_clock().now().to_msg()
        self.publisher.publish(command)

    def on_feedback(self, message):
        self.feedback_at = monotonic()
        self.lift_run_status.set('Вилы · разрешены' if message.run_lift else 'Вилы · отключены')
        self.show_feedback(message)
        self.rpm_status.set(f'Лимит: {message.rpm_limit_percent}% · {message.rpm_limit} об/мин')

    def show_feedback(self, message):
        connected = message.faults_valid or message.wheels_valid
        self.feedback_status.set('ПЛК · Данные поступают' if connected else 'ПЛК · Нет свежих данных')
        self.connection_label.configure(fg=GREEN if connected else ORANGE)
        for field, variable in self.fault_values.items():
            error = getattr(message, field)
            variable.set(('Ошибка' if error else 'Нет ошибки') if message.faults_valid else '—')
            color = (RED if error else GREEN) if message.faults_valid else MUTED
            self.fault_labels[field].configure(fg=color)
        self.wheel_text.set(
            f'0x0015: {message.word_0015}    0x0016: {message.word_0016}'
            if message.wheels_valid else 'Нет свежих данных колёс',
        )
        self.lift_status.set(
            f'Задание Modbus: {message.lift_target_cm} см'
            if message.lift_target_valid else 'Задание вил: —',
        )

    def update(self):
        if not self.node.context.ok():
            self.root.quit()
            return
        try:
            rclpy.spin_once(self.node, timeout_sec=0)
        except ExternalShutdownException:
            self.root.quit()
            return
        now = monotonic()
        if self.feedback_at is None or now - self.feedback_at >= FEEDBACK_TIMEOUT:
            self.show_feedback(PlcFeedback())
            self.rpm_status.set('Лимит: —')
            self.lift_run_status.set('Вилы · нет данных')
        self.root.after(50, self.update)


def main(args=None):
    """Запускает панель оператора."""
    root = tk.Tk()
    root.protocol('WM_DELETE_WINDOW', root.quit)
    rclpy.init(args=args)
    node = Node('zlac_plc_panel_tk')
    try:
        PlcPanel(root, node)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        root.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
