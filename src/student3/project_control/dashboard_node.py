import base64
from collections import OrderedDict
import threading
import time
import tkinter as tk
from tkinter import ttk

import cv2
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2DArray


STATUS_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class DashboardNode(Node):
    def __init__(self):
        super().__init__('dashboard_node')
        self.start_client = self.create_client(Trigger, 'start_cycle')
        self.stop_client = self.create_client(Trigger, 'stop_cycle')
        self.reset_client = self.create_client(Trigger, 'reset_cycle')
        self.create_subscription(String, 'system_state', self.state_callback, STATUS_QOS)
        self.create_subscription(String, 'error_status', self.error_callback, STATUS_QOS)
        self.create_subscription(String, 'process_message', self.message_callback, STATUS_QOS)
        # 🟦 STUDENT 4: Regelmaessigen Heartbeat publizieren; Topic/Typ mit dem Adapter abstimmen.
        self.create_subscription(Bool, 'robot_ready', self.robot_ready_callback, 10)
        self.create_subscription(
            Image, 'camera/image_raw', self.image_callback, qos_profile_sensor_data
        )
        self.create_subscription(
            Detection2DArray, 'vision/detections', self.detections_callback, 10
        )
        self.state_text = 'UNBEKANNT'
        self.error_text = ''
        self.process_text = 'Verbinde...'
        self.robot_ready = False
        self.robot_ready_last_seen = None
        self.image_messages = OrderedDict()
        self.latest_detections = None
        self.latest_detections_stamp = None
        self.display_frame = None
        self.declare_parameter('robot_ready_timeout_sec', 1.5)

    def state_callback(self, msg):
        self.state_text = msg.data

    def error_callback(self, msg):
        self.error_text = msg.data

    def message_callback(self, msg):
        self.process_text = msg.data

    def robot_ready_callback(self, msg):
        self.robot_ready = msg.data
        self.robot_ready_last_seen = time.monotonic()

    @staticmethod
    def stamp_key(stamp):
        return stamp.sec, stamp.nanosec

    def image_callback(self, msg):
        stamp = self.stamp_key(msg.header.stamp)
        self.image_messages[stamp] = msg
        while len(self.image_messages) > 5:
            self.image_messages.popitem(last=False)
        if stamp == self.latest_detections_stamp:
            self.display_frame = (msg, self.latest_detections)

    def detections_callback(self, msg):
        stamp = self.stamp_key(msg.header.stamp)
        self.latest_detections = msg
        self.latest_detections_stamp = stamp
        image = self.image_messages.get(stamp)
        self.display_frame = (image, msg) if image is not None else None

    def is_robot_ready(self):
        if not self.robot_ready or self.robot_ready_last_seen is None:
            return False
        timeout = float(self.get_parameter('robot_ready_timeout_sec').value)
        return time.monotonic() - self.robot_ready_last_seen <= timeout

    def call_trigger(self, client, label):
        if not client.service_is_ready():
            self.process_text = f'{label}: Service nicht erreichbar.'
            return
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda completed: self.service_result(completed, label))

    def service_result(self, future, label):
        try:
            result = future.result()
            outcome = 'angenommen' if result.success else 'abgelehnt'
            self.process_text = f'{label} {outcome}: {result.message}'
        except Exception as exc:
            self.process_text = f'{label} fehlgeschlagen: {exc}'


class DashboardApp:
    def __init__(self, node: DashboardNode):
        self.node = node
        self.root = tk.Tk()
        self.root.title('UR5 Pick-and-Place')
        self.root.geometry('1040x720')
        self.root.minsize(860, 600)
        self.root.protocol('WM_DELETE_WINDOW', self.close)

        self.state_var = tk.StringVar(value='UNBEKANNT')
        self.error_var = tk.StringVar(value='Kein Fehler')
        self.message_var = tk.StringVar(value='Verbinde...')
        self.ready_var = tk.StringVar(value='Roboter: NICHT FREIGEGEBEN')

        frame = ttk.Frame(self.root, padding=16)
        frame.pack(fill='both', expand=True)
        header = ttk.Frame(frame)
        header.pack(fill='x')
        ttk.Label(header, text='UR5 PICK-AND-PLACE', font=('Arial', 20, 'bold')).pack(side='left')
        ttk.Label(header, text='Aktueller Zustand').pack(side='left', padx=(32, 8))
        ttk.Label(header, textvariable=self.state_var, font=('Arial', 18, 'bold')).pack(side='left')
        self.ready_label = ttk.Label(frame, textvariable=self.ready_var, foreground='#a33a32')
        self.ready_label.pack(anchor='w', pady=(6, 2))
        ttk.Label(frame, textvariable=self.message_var, wraplength=960).pack(anchor='w', pady=4)
        ttk.Label(frame, textvariable=self.error_var, foreground='red', wraplength=960).pack(
            anchor='w', pady=(0, 6)
        )

        content = ttk.Frame(frame)
        content.pack(fill='both', expand=True, pady=8)
        self.preview_canvas = tk.Canvas(
            content, width=640, height=400, background='#202020', highlightthickness=0
        )
        self.preview_canvas.pack(side='left', fill='both', expand=True)
        self.preview_image_item = self.preview_canvas.create_image(0, 0, anchor='nw')
        self.preview_placeholder = self.preview_canvas.create_text(
            320, 200, text='Warte auf Kamerabild...', fill='white'
        )
        self.preview_canvas.bind('<Configure>', self.preview_resized)

        coordinates = ttk.Frame(content, padding=(16, 0, 0, 0), width=280)
        coordinates.pack(side='right', fill='y')
        coordinates.pack_propagate(False)
        ttk.Label(coordinates, text='Erkennung / Pixelkoordinaten', font=('Arial', 12, 'bold')).pack(
            anchor='w', pady=(4, 12)
        )
        self.coordinates_var = tk.StringVar(value='Warte auf Erkennung...')
        ttk.Label(
            coordinates,
            textvariable=self.coordinates_var,
            justify='left',
            anchor='nw',
            wraplength=250,
        ).pack(fill='x', anchor='nw')
        self.preview_photo = None
        self.displayed_stamp = None

        buttons = ttk.Frame(frame)
        buttons.pack(pady=(8, 0))
        self.start_button = ttk.Button(
            buttons, text='START', command=lambda: node.call_trigger(node.start_client, 'START')
        )
        self.start_button.grid(row=0, column=0, padx=8)
        self.stop_button = ttk.Button(
            buttons, text='STOP', command=lambda: node.call_trigger(node.stop_client, 'STOP')
        )
        self.stop_button.grid(row=0, column=1, padx=8)
        self.reset_button = ttk.Button(
            buttons, text='RESET', command=lambda: node.call_trigger(node.reset_client, 'RESET')
        )
        self.reset_button.grid(row=0, column=2, padx=8)
        ttk.Label(
            frame, text='STOP ist nur ein Software-Stopp und kein Not-Halt.', foreground='#8a4b00'
        ).pack(pady=8)
        self.root.after(100, self.refresh)

    def preview_resized(self, event):
        self.preview_canvas.coords(self.preview_placeholder, event.width // 2, event.height // 2)
        self.displayed_stamp = None

    @staticmethod
    def decode_image(message):
        if message.encoding in ('bgr8', 'rgb8'):
            row_bytes = message.width * 3
            pixels = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
            image = pixels[:, :row_bytes].reshape(message.height, message.width, 3).copy()
            return image, message.encoding
        if message.encoding == 'mono8':
            image = np.frombuffer(message.data, dtype=np.uint8).reshape(
                message.height, message.step
            )[:, :message.width].copy()
            return image, message.encoding
        raise ValueError(f'Nicht unterstütztes Bildformat: {message.encoding}')

    def render_frame(self, image_message, detections_message):
        image, encoding = self.decode_image(image_message)
        coordinates = []
        for detection in detections_message.detections:
            if not detection.results:
                continue
            hypothesis = max(detection.results, key=lambda result: result.hypothesis.score).hypothesis
            center = detection.bbox.center.position
            width = detection.bbox.size_x
            height = detection.bbox.size_y
            x1 = round(center.x - width / 2)
            y1 = round(center.y - height / 2)
            x2 = round(center.x + width / 2)
            y2 = round(center.y + height / 2)
            cv2.rectangle(image, (x1, y1), (x2, y2), (60, 220, 100), 2)
            label = f'{hypothesis.class_id} {hypothesis.score:.2f}'
            cv2.putText(
                image, label, (max(0, x1), max(20, y1 - 8)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (60, 220, 100), 2,
            )
            coordinates.append(
                f'{hypothesis.class_id}\n'
                f'Konfidenz: {hypothesis.score:.3f}\n'
                f'Mittelpunkt: x={center.x:.1f}, y={center.y:.1f} px\n'
                f'Box: {width:.1f} x {height:.1f} px'
            )

        if not coordinates:
            self.coordinates_var.set('Kein Objekt erkannt.')
        else:
            self.coordinates_var.set('\n\n'.join(coordinates))

        canvas_width = max(1, self.preview_canvas.winfo_width())
        canvas_height = max(1, self.preview_canvas.winfo_height())
        scale = min(canvas_width / image.shape[1], canvas_height / image.shape[0], 1.0)
        if scale < 1.0:
            size = (max(1, round(image.shape[1] * scale)), max(1, round(image.shape[0] * scale)))
            image = cv2.resize(image, size, interpolation=cv2.INTER_AREA)
        if encoding == 'bgr8':
            image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        elif encoding == 'mono8':
            image = cv2.cvtColor(image, cv2.COLOR_GRAY2RGB)
        ppm = f'P6\n{image.shape[1]} {image.shape[0]}\n255\n'.encode('ascii') + image.tobytes()
        photo = tk.PhotoImage(data=base64.b64encode(ppm).decode('ascii'), format='PPM')
        self.preview_photo = photo
        self.preview_canvas.itemconfigure(self.preview_image_item, image=photo, state='normal')
        self.preview_canvas.coords(
            self.preview_image_item,
            (canvas_width - image.shape[1]) // 2,
            (canvas_height - image.shape[0]) // 2,
        )
        self.preview_canvas.itemconfigure(self.preview_placeholder, state='hidden')

    def update_preview(self):
        frame = self.node.display_frame
        if frame is None:
            if self.displayed_stamp is not None:
                self.displayed_stamp = None
                self.preview_canvas.itemconfigure(self.preview_image_item, state='hidden')
                self.preview_canvas.itemconfigure(self.preview_placeholder, state='normal')
                self.coordinates_var.set('Warte auf passende Bildaufnahme...')
            return
        image_message, detections_message = frame
        stamp = self.node.stamp_key(image_message.header.stamp)
        if stamp == self.displayed_stamp:
            return
        try:
            self.render_frame(image_message, detections_message)
            self.displayed_stamp = stamp
        except (ValueError, TypeError) as error:
            self.coordinates_var.set(f'Bild konnte nicht angezeigt werden: {error}')

    def refresh(self):
        self.update_preview()
        robot_ready = self.node.is_robot_ready()
        self.state_var.set(self.node.state_text)
        self.message_var.set(self.node.process_text)
        self.error_var.set(self.node.error_text or 'Kein Fehler')
        self.ready_var.set(
            'Roboter: FREIGEGEBEN' if robot_ready else 'Roboter: NICHT FREIGEGEBEN'
        )
        self.ready_label.configure(foreground='#26734d' if robot_ready else '#a33a32')

        active_states = {
            'SEARCH_OBJECT', 'MOVE_TO_OBJECT', 'GRIP_OBJECT', 'MOVE_TO_TARGET',
            'RELEASE_OBJECT', 'RETURN_HOME',
        }
        terminal_states = {'FINISHED', 'STOPPED', 'ERROR'}
        self.start_button.configure(
            state=tk.NORMAL if self.node.state_text == 'IDLE' and robot_ready
            and self.node.start_client.service_is_ready() else tk.DISABLED
        )
        self.stop_button.configure(
            state=tk.NORMAL if self.node.state_text in active_states
            and self.node.stop_client.service_is_ready() else tk.DISABLED
        )
        self.reset_button.configure(
            state=tk.NORMAL if self.node.state_text in terminal_states and robot_ready
            and self.node.reset_client.service_is_ready() else tk.DISABLED
        )
        self.root.after(100, self.refresh)

    def run(self):
        self.root.mainloop()

    def close(self):
        self.root.destroy()


def main(args=None):
    rclpy.init(args=args)
    node = DashboardNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    app = DashboardApp(node)
    try:
        app.run()
    finally:
        executor.shutdown()
        spin_thread.join()
        executor.remove_node(node)
        node.destroy_node()
        rclpy.shutdown()