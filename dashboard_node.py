import threading
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class DashboardNode(Node):
    def __init__(self):
        super().__init__('dashboard_node')
        self.start_client = self.create_client(Trigger, '/start_cycle')
        self.stop_client = self.create_client(Trigger, '/stop_cycle')
        self.reset_client = self.create_client(Trigger, '/reset_cycle')
        self.create_subscription(String, '/system_state', self.state_callback, 10)
        self.create_subscription(String, '/error_status', self.error_callback, 10)
        self.create_subscription(String, '/process_message', self.message_callback, 10)
        self.state_text = 'UNBEKANNT'
        self.error_text = ''
        self.process_text = 'Verbinde...'
        self.ui_update = None

    def state_callback(self, msg):
        self.state_text = msg.data
        if self.ui_update: self.ui_update()

    def error_callback(self, msg):
        self.error_text = msg.data
        if self.ui_update: self.ui_update()

    def message_callback(self, msg):
        self.process_text = msg.data
        if self.ui_update: self.ui_update()

    def call_trigger(self, client, label):
        if not client.service_is_ready():
            self.process_text = f'{label}: Service nicht erreichbar.'
            if self.ui_update: self.ui_update()
            return
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda f: self.service_result(f, label))

    def service_result(self, future, label):
        try:
            result = future.result()
            self.process_text = f'{label}: {result.message}'
        except Exception as exc:
            self.process_text = f'{label} fehlgeschlagen: {exc}'
        if self.ui_update: self.ui_update()


class DashboardApp:
    def __init__(self, node: DashboardNode):
        self.node = node
        self.root = tk.Tk()
        self.root.title('UR5 Pick-and-Place')
        self.root.geometry('620x360')
        self.root.protocol('WM_DELETE_WINDOW', self.close)

        self.state_var = tk.StringVar(value='UNBEKANNT')
        self.error_var = tk.StringVar(value='Kein Fehler')
        self.message_var = tk.StringVar(value='Verbinde...')

        frame = ttk.Frame(self.root, padding=24)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text='UR5 PICK-AND-PLACE', font=('Arial', 20, 'bold')).pack(pady=(0, 20))
        ttk.Label(frame, text='Aktueller Zustand').pack()
        ttk.Label(frame, textvariable=self.state_var, font=('Arial', 18, 'bold')).pack(pady=6)
        ttk.Label(frame, textvariable=self.message_var, wraplength=540).pack(pady=12)
        ttk.Label(frame, textvariable=self.error_var, foreground='red', wraplength=540).pack(pady=8)

        buttons = ttk.Frame(frame)
        buttons.pack(pady=18)
        ttk.Button(buttons, text='START', command=lambda: node.call_trigger(node.start_client, 'START')).grid(row=0, column=0, padx=8)
        ttk.Button(buttons, text='STOP', command=lambda: node.call_trigger(node.stop_client, 'STOP')).grid(row=0, column=1, padx=8)
        ttk.Button(buttons, text='RESET', command=lambda: node.call_trigger(node.reset_client, 'RESET')).grid(row=0, column=2, padx=8)

        ttk.Label(frame, text='STOP ist nur ein Software-Stopp und kein Not-Halt.', foreground='#8a4b00').pack(pady=8)
        node.ui_update = self.schedule_update

    def schedule_update(self):
        self.root.after(0, self.refresh)

    def refresh(self):
        self.state_var.set(self.node.state_text)
        self.message_var.set(self.node.process_text)
        self.error_var.set(self.node.error_text or 'Kein Fehler')

    def run(self):
        self.root.mainloop()

    def close(self):
        self.root.destroy()


def main(args=None):
    rclpy.init(args=args)
    node = DashboardNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    app = DashboardApp(node)
    try:
        app.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
