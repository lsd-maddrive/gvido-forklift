"""Панель ручного управления и обратной связи ПЛК."""

from time import monotonic
import tkinter as tk
from tkinter import ttk

from gvido_msg.msg import ManualCommand, PlcFeedback
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


DRIVE_OPTIONS = {'Назад': -1, 'Нейтраль': 0, 'Вперёд': 1}
FAULTS = {
    'engine_error': 'Двигатель',
    'emergency_circuit_error': 'Аварийная цепь',
    'sensor_error': 'Датчики',
    'basing_error': 'Базирование',
}
FEEDBACK_TIMEOUT = 0.5
BACKGROUND = '#15181b'
SURFACE = '#202428'
BORDER = '#363d44'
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
        self.command_subscription = node.create_subscription(
            ManualCommand, 'manual_command', self.on_command, 1,
        )
        self.feedback_subscription = node.create_subscription(
            PlcFeedback, 'plc_feedback', self.on_feedback, 10,
        )
        self.held = False
        self.command_at = None
        self.feedback_at = None
        self.wheel_text = tk.StringVar(value='Нет данных колёс')
        self.drive = tk.StringVar(value='Нейтраль')
        self.lift_entry = tk.StringVar()
        self.rpm_entry = tk.StringVar()
        self.rpm_status = tk.StringVar(value='Лимит: —')
        self.lift_status = tk.StringVar(value='Задание вил: —')
        self.steering = tk.DoubleVar(value=0)
        self.status = tk.StringVar(value='Готово')
        self.command_text = tk.StringVar()
        self.feedback_status = tk.StringVar()
        self.fault_values = {field: tk.StringVar(value='—') for field in FAULTS}
        self.build_window()
        root.bind('<FocusOut>', self.release)
        root.bind('<Unmap>', self.release)
        root.bind('<Escape>', self.release)
        root.after(0, self.update)

    def build_window(self):
        self.root.title('Gvido | Панель штабеллера')
        self.root.configure(background=BACKGROUND)
        self.root.minsize(1040, 660)
        self.root.geometry('1160x690')
        style = ttk.Style(self.root)
        style.theme_use('clam')
        style.configure('Direction.TRadiobutton', background=SURFACE, foreground=TEXT,
                        indicatorcolor=BORDER, padding=(4, 8))
        style.map('Direction.TRadiobutton', background=[('active', BORDER)],
                  indicatorcolor=[('selected', ORANGE)])
        style.configure('Send.TButton', background=ORANGE, foreground=BACKGROUND,
                        font=('TkDefaultFont', 12, 'bold'), padding=12, borderwidth=0)
        style.map('Send.TButton', background=[('pressed', '#db6c24'), ('active', '#ffb375')])
        style.configure('Set.TButton', background=BORDER, foreground=TEXT, padding=(12, 7))
        style.map('Set.TButton', background=[('active', '#49515a')])
        style.configure('Height.TEntry', fieldbackground=BACKGROUND, foreground=TEXT,
                        insertcolor=TEXT, padding=7)

        layout = tk.Frame(self.root, background=BACKGROUND, padx=24, pady=18)
        layout.pack(fill='both', expand=True)
        layout.columnconfigure(0, weight=3, minsize=340)
        layout.columnconfigure(1, weight=3, minsize=300)
        layout.columnconfigure(2, weight=2, minsize=282)
        layout.rowconfigure(1, weight=1)

        title = tk.Frame(layout, background=BACKGROUND)
        title.grid(row=0, column=0, columnspan=3, sticky='ew', pady=(0, 20))
        tk.Label(title, text='GVIDO', bg=ORANGE, fg=BACKGROUND, padx=10, pady=5,
                 font=('TkDefaultFont', 14, 'bold')).pack(side='left')
        tk.Label(title, text='Панель штабеллера', bg=BACKGROUND, fg=TEXT, padx=12,
                 font=('TkDefaultFont', 19, 'bold')).pack(side='left')
        self.connection_label = tk.Label(title, textvariable=self.feedback_status,
                                         bg=SURFACE, fg=ORANGE, padx=12, pady=7)
        self.connection_label.pack(side='right')

        commands = tk.Frame(layout, bg=SURFACE, padx=18, pady=18,
                            highlightbackground=BORDER, highlightthickness=1)
        commands.grid(row=1, column=0, sticky='nsew', padx=(0, 10))
        commands.columnconfigure(0, weight=1)
        tk.Label(commands, text='Ручное управление', bg=SURFACE, fg=TEXT,
                 font=('TkDefaultFont', 14, 'bold')).grid(row=0, sticky='w')
        group = tk.Frame(commands, bg=SURFACE)
        group.grid(row=1, sticky='ew', pady=(12, 0))
        tk.Label(group, text='Ход', bg=SURFACE, fg=MUTED).pack(anchor='w')
        for option in DRIVE_OPTIONS:
            ttk.Radiobutton(group, text=option, value=option, variable=self.drive,
                            style='Direction.TRadiobutton').pack(side='left', padx=(0, 8))

        steering = tk.Frame(commands, bg=SURFACE)
        steering.grid(row=2, sticky='ew', pady=(12, 0))
        tk.Label(steering, text='Поворот', bg=SURFACE, fg=MUTED).pack(anchor='w')
        tk.Scale(steering, variable=self.steering, from_=-100, to=100,
                 orient='horizontal', resolution=1, highlightthickness=0, bg=SURFACE,
                 fg=TEXT, troughcolor=BORDER, activebackground=ORANGE).pack(fill='x')
        scale_labels = tk.Frame(steering, bg=SURFACE)
        scale_labels.pack(fill='x')
        tk.Label(scale_labels, text='Вправо', bg=SURFACE, fg=MUTED).pack(side='left')
        tk.Label(scale_labels, text='Влево', bg=SURFACE, fg=MUTED).pack(side='right')

        forks = tk.Frame(commands, bg=SURFACE)
        forks.grid(row=3, sticky='ew', pady=(12, 0))
        tk.Label(forks, text='Высота вил, см', bg=SURFACE, fg=MUTED).grid(row=0, sticky='w')
        entry = ttk.Entry(forks, textvariable=self.lift_entry, width=9, style='Height.TEntry')
        entry.grid(row=1, column=0, sticky='w', pady=(4, 0))
        entry.bind('<Return>', self.send_lift_target)
        ttk.Button(forks, text='Задать', command=self.send_lift_target, style='Set.TButton').grid(
            row=1, column=1, padx=(8, 0), pady=(4, 0),
        )
        tk.Label(forks, textvariable=self.lift_status, bg=SURFACE, fg=MUTED).grid(
            row=2, columnspan=2, sticky='w', pady=(4, 0),
        )

        speed = tk.Frame(commands, bg=SURFACE)
        speed.grid(row=4, sticky='ew', pady=(12, 0))
        tk.Label(speed, text='Лимит скорости, %', bg=SURFACE, fg=MUTED).grid(
            row=0, columnspan=2, sticky='w',
        )
        rpm_entry = ttk.Entry(speed, textvariable=self.rpm_entry, width=9, style='Height.TEntry')
        rpm_entry.grid(row=1, column=0, sticky='w', pady=(4, 0))
        rpm_entry.bind('<Return>', self.send_rpm_limit)
        ttk.Button(speed, text='Задать', command=self.send_rpm_limit, style='Set.TButton').grid(
            row=1, column=1, padx=(8, 0), pady=(4, 0),
        )
        tk.Label(speed, textvariable=self.rpm_status, bg=SURFACE, fg=MUTED).grid(
            row=2, columnspan=2, sticky='w', pady=(4, 0),
        )

        send = ttk.Button(commands, text='Удерживать для отправки', takefocus=False,
                          style='Send.TButton')
        send.grid(row=5, sticky='ew', pady=(14, 4))
        send.bind('<ButtonPress-1>', self.press)
        send.bind('<ButtonRelease-1>', self.release)
        send.bind('<Leave>', self.release)
        tk.Label(commands, textvariable=self.status, bg=SURFACE, fg=MUTED,
                 wraplength=300, justify='left').grid(row=6, sticky='w')

        machine = tk.Frame(layout, bg=BACKGROUND, highlightbackground=BORDER,
                           highlightthickness=1)
        machine.grid(row=1, column=1, sticky='nsew')
        self.draw_stacker(machine)
        feedback = tk.Frame(layout, bg=SURFACE, padx=16, pady=18,
                            highlightbackground=BORDER, highlightthickness=1)
        feedback.grid(row=1, column=2, sticky='nsew', padx=(10, 0))
        tk.Label(feedback, text='Обратная связь ПЛК', bg=SURFACE, fg=TEXT,
                 font=('TkDefaultFont', 14, 'bold')).pack(anchor='w', pady=(0, 14))
        self.fault_labels = {}
        for field, label in FAULTS.items():
            line = tk.Frame(feedback, bg=SURFACE, highlightbackground=BORDER,
                            highlightthickness=1, padx=9, pady=4)
            line.pack(fill='x', pady=3)
            tk.Label(line, text=label, bg=SURFACE, fg=TEXT).pack(side='left')
            value = tk.Label(line, textvariable=self.fault_values[field], bg=SURFACE, fg=MUTED)
            value.pack(side='right')
            self.fault_labels[field] = value

        tk.Label(feedback, text='Колёса · значения WORD', bg=SURFACE, fg=MUTED).pack(
            anchor='w', pady=(10, 0),
        )
        tk.Label(feedback, textvariable=self.wheel_text, bg=SURFACE, fg=TEXT).pack(anchor='w')

        tk.Label(layout, textvariable=self.command_text, bg=SURFACE, fg=MUTED,
                 anchor='w', padx=14, pady=9).grid(
            row=2, column=0, columnspan=3, sticky='ew', pady=(12, 0),
        )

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

    def press(self, _event):
        if self.other_command_source():
            self.status.set('Другой источник команд активен')
            return
        self.held = True
        self.status.set('Отправка активна')

    def release(self, _event=None):
        if self.held:
            self.held = False
            if self.node.context.ok() and not self.other_command_source():
                self.publish_command()
            self.status.set('Отправка остановлена')

    def other_command_source(self):
        return self.node.count_publishers(self.publisher.topic_name) > 1

    def send_lift_target(self, _event=None):
        try:
            height = int(self.lift_entry.get())
        except ValueError:
            height = -1
        if not 0 <= height <= 65535:
            self.status.set('Введите целое число от 0 до 65535')
            return
        if self.other_command_source():
            self.status.set('Другой источник команд активен')
            return
        self.status.set(f'Запрошена высота {height} см')
        self.publish_command(ManualCommand.LIFT_SET, height)

    def send_rpm_limit(self, _event=None):
        try:
            percent = int(self.rpm_entry.get())
        except ValueError:
            percent = -1
        if not 0 <= percent <= 100:
            self.status.set('Введите лимит от 0 до 100%')
            return
        command = ManualCommand(
            rpm_limit_mode=ManualCommand.RPM_SET,
            rpm_limit_percent=percent,
            settings_only=True,
        )
        command.header.stamp = self.node.get_clock().now().to_msg()
        self.publisher.publish(command)

    def publish_command(self, lift_mode=ManualCommand.LIFT_KEEP, lift_cm=0):
        command = ManualCommand(lift_mode=lift_mode, lift_cm=lift_cm)
        if self.held:
            command.drive = DRIVE_OPTIONS[self.drive.get()]
            command.steering = self.steering.get() / 100.0
        command.header.stamp = self.node.get_clock().now().to_msg()
        self.publisher.publish(command)

    def on_command(self, message):
        if message.settings_only:
            return
        self.command_at = monotonic()
        drive = next((label for label, value in DRIVE_OPTIONS.items() if value == message.drive), '—')
        self.command_text.set(
            f'/manual_command · Тяга: {drive} · Поворот: {message.steering:+.0%}',
        )

    def on_feedback(self, message):
        self.feedback_at = monotonic()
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
        if self.held:
            if self.other_command_source():
                self.release()
                self.status.set('Другой источник команд активен')
            else:
                self.publish_command()

        now = monotonic()
        if self.feedback_at is None or now - self.feedback_at >= FEEDBACK_TIMEOUT:
            self.show_feedback(PlcFeedback())
            self.rpm_status.set('Лимит: —')
        if self.command_at is None or now - self.command_at >= FEEDBACK_TIMEOUT:
            self.command_text.set('/manual_command · Нет свежих команд')
        self.root.after(50, self.update)


def main(args=None):
    """Запускает панель оператора."""
    root = tk.Tk()
    root.protocol('WM_DELETE_WINDOW', root.quit)
    rclpy.init(args=args)
    node = Node('gvido_plc_panel')
    panel = None
    try:
        panel = PlcPanel(root, node)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if panel is not None:
            panel.release()
        root.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
