import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import rclpy
from project_interfaces.action import MoveToPose
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


STATUS_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def cube_test_button_enabled(
    calibration_complete,
    vision_ready,
    service_ready,
    motion_server_ready,
    request_pending,
    motion_active,
):
    return (
        calibration_complete
        and vision_ready
        and service_ready
        and motion_server_ready
        and not request_pending
        and not motion_active
    )


class DashboardNode(Node):
    def __init__(self):
        super().__init__('dashboard_node')
        self.start_client = self.create_client(Trigger, 'start_cycle')
        self.stop_client = self.create_client(Trigger, 'stop_cycle')
        self.reset_client = self.create_client(Trigger, 'reset_cycle')
        self.calibration_client = self.create_client(Trigger, 'calibrate_camera')
        self.cube_test_client = self.create_client(
            Trigger,
            '/move_to_cube_test',
        )
        self.cube_test_stop_client = self.create_client(
            Trigger,
            '/stop_cube_test',
        )
        self.motion_server_client = ActionClient(
            self,
            MoveToPose,
            '/hardware/motion/move_to_pose',
        )
        self.create_subscription(String, 'system_state', self.state_callback, STATUS_QOS)
        self.create_subscription(String, 'error_status', self.error_callback, STATUS_QOS)
        self.create_subscription(String, 'process_message', self.message_callback, STATUS_QOS)
        self.create_subscription(Bool, 'stop_confirmed', self.stop_confirmed_callback, STATUS_QOS)
        self.create_subscription(Bool, 'robot_ready', self.robot_ready_callback, 10)
        self.create_subscription(
            String,
            'calibration_status',
            self.calibration_status_callback,
            STATUS_QOS,
        )
        self.create_subscription(Bool, 'vision_ready', self.vision_ready_callback, 10)
        self.create_subscription(
            String,
            '/cube_position_test_status',
            self.cube_test_status_callback,
            10,
        )
        self.state_text = 'UNBEKANNT'
        self.error_text = ''
        self.process_text = 'Verbinde...'
        self.calibration_text = 'Status wird erwartet...'
        self.cube_test_status = 'Einzeltest wartet auf Kalibrierung.'
        self.cube_test_request_pending = False
        self.robot_ready = False
        self.robot_ready_last_seen = None
        self.vision_ready = False
        self.vision_ready_last_seen = None
        self.stop_confirmed = False
        self.declare_parameter('robot_ready_timeout_sec', 1.5)
        self.declare_parameter('vision_ready_timeout_sec', 1.5)
        self.declare_parameter('single_test_mode', False)
        self.single_test_mode = bool(
            self.get_parameter('single_test_mode').value
        )
        self.calibration_future = None
        self.calibration_timer = None

    def begin_startup_calibration(self):
        if self.calibration_timer is not None or self.calibration_future is not None:
            return
        self.process_text = 'Kamerakalibrierung wird angefordert...'
        self.calibration_timer = self.create_timer(
            0.2,
            self.request_startup_calibration,
        )

    def request_startup_calibration(self):
        if not self.calibration_client.service_is_ready():
            self.get_logger().warning(
                'Kalibrier-Service noch nicht verfügbar; versuche es erneut.',
                throttle_duration_sec=5,
            )
            return

        self.calibration_timer.cancel()
        try:
            self.calibration_future = self.calibration_client.call_async(Trigger.Request())
        except Exception as exc:
            self.process_text = f'Kamerakalibrierung fehlgeschlagen: {exc}'
            self.get_logger().error(self.process_text)
            return
        self.calibration_future.add_done_callback(self.startup_calibration_result)

    def startup_calibration_result(self, future):
        try:
            result = future.result()
        except Exception as exc:
            self.process_text = f'Kamerakalibrierung fehlgeschlagen: {exc}'
            self.get_logger().error(self.process_text)
            return

        if result.success:
            self.process_text = (
                'Kamerakalibrierung abgeschlossen.'
                if self.calibration_text.startswith('Abgeschlossen (')
                else 'Kalibrierung angefordert; warte auf Kalibrierstatus.'
            )
            self.get_logger().info(self.process_text)
        else:
            self.process_text = f'Kamerakalibrierung abgelehnt: {result.message}'
            self.get_logger().error(self.process_text)

    def state_callback(self, msg):
        self.state_text = msg.data

    def error_callback(self, msg):
        self.error_text = msg.data

    def message_callback(self, msg):
        self.process_text = msg.data

    def calibration_status_callback(self, msg):
        self.calibration_text = msg.data
        if (
            msg.data.startswith('Abgeschlossen (')
            and self.process_text.startswith('Kalibrierung angefordert;')
        ):
            self.process_text = 'Kamerakalibrierung abgeschlossen.'

    def cube_test_status_callback(self, msg):
        self.cube_test_status = msg.data
        if msg.data.startswith('REQUESTED:'):
            self.cube_test_request_pending = False

    def stop_confirmed_callback(self, msg):
        self.stop_confirmed = msg.data

    def robot_ready_callback(self, msg):
        self.robot_ready = msg.data
        self.robot_ready_last_seen = time.monotonic()

    def vision_ready_callback(self, msg):
        self.vision_ready = msg.data
        self.vision_ready_last_seen = time.monotonic()

    def is_robot_ready(self):
        if not self.robot_ready or self.robot_ready_last_seen is None:
            return False
        timeout = float(self.get_parameter('robot_ready_timeout_sec').value)
        return time.monotonic() - self.robot_ready_last_seen <= timeout

    def is_vision_ready(self):
        if not self.vision_ready or self.vision_ready_last_seen is None:
            return False
        timeout = float(self.get_parameter('vision_ready_timeout_sec').value)
        return time.monotonic() - self.vision_ready_last_seen <= timeout

    def is_cube_test_active(self):
        return self.cube_test_status.startswith(
            ('REQUESTED:', 'STOP_REQUESTED:')
        )

    def can_request_cube_test(self):
        return cube_test_button_enabled(
            self.calibration_text.startswith('Abgeschlossen (affin)'),
            self.is_vision_ready(),
            self.cube_test_client.service_is_ready(),
            self.motion_server_client.server_is_ready(),
            self.cube_test_request_pending,
            self.is_cube_test_active(),
        )

    def cube_test_waiting_status(self):
        if not self.calibration_text.startswith('Abgeschlossen (affin)'):
            return self.cube_test_status
        if not self.is_vision_ready():
            return 'Warte auf aktuelle Rückmeldung der Würfelerkennung.'
        if not self.cube_test_client.service_is_ready():
            return 'Warte auf den Einzeltest-Service.'
        if not self.motion_server_client.server_is_ready():
            return 'Warte auf /hardware/motion/move_to_pose.'
        return self.cube_test_status

    def request_cube_test(self):
        if not self.can_request_cube_test():
            self.process_text = (
                'Einzeltest nicht verfügbar: Kalibrierung, Erkennung oder '
                'Test-Service ist nicht bereit.'
            )
            return

        self.cube_test_request_pending = True
        try:
            future = self.cube_test_client.call_async(Trigger.Request())
        except RuntimeError as exc:
            self.cube_test_request_pending = False
            self.process_text = f'Einzeltest fehlgeschlagen: {exc}'
            self.get_logger().error(self.process_text)
            return
        future.add_done_callback(self.cube_test_service_result)

    def cube_test_service_result(self, future):
        try:
            result = future.result()
        except Exception as exc:
            self.cube_test_request_pending = False
            self.process_text = f'Einzeltest fehlgeschlagen: {exc}'
            self.get_logger().error(self.process_text)
            return

        outcome = 'angefordert' if result.success else 'abgelehnt'
        if not result.success:
            self.cube_test_request_pending = False
        self.process_text = f'Einzeltest {outcome}: {result.message}'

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
        self.root.geometry('760x480')
        self.root.protocol('WM_DELETE_WINDOW', self.close)

        self.state_var = tk.StringVar(value='UNBEKANNT')
        self.error_var = tk.StringVar(value='Kein Fehler')
        self.message_var = tk.StringVar(value='Verbinde...')
        self.ready_var = tk.StringVar(value='Roboter: NICHT FREIGEGEBEN')
        self.calibration_var = tk.StringVar(value='Kamerakalibrierung: Status wird erwartet...')
        self.vision_var = tk.StringVar(value='Würfelerkennung: keine Rückmeldung')
        self.cube_test_status_var = tk.StringVar(
            value='Einzeltest wartet auf Kalibrierung.'
        )

        frame = ttk.Frame(self.root, padding=24)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text='UR5 PICK-AND-PLACE', font=('Arial', 20, 'bold')).pack(pady=(0, 20))
        ttk.Label(frame, text='Aktueller Zustand').pack()
        ttk.Label(frame, textvariable=self.state_var, font=('Arial', 18, 'bold')).pack(pady=6)
        self.ready_label = ttk.Label(frame, textvariable=self.ready_var, foreground='#a33a32')
        self.ready_label.pack(pady=4)
        self.vision_label = ttk.Label(frame, textvariable=self.vision_var)
        self.vision_label.pack(pady=4)
        ttk.Label(
            frame,
            textvariable=self.calibration_var,
            wraplength=620,
        ).pack(pady=4)
        ttk.Label(frame, textvariable=self.message_var, wraplength=540).pack(pady=12)
        ttk.Label(
            frame,
            textvariable=self.cube_test_status_var,
            wraplength=620,
        ).pack(pady=4)
        ttk.Label(frame, textvariable=self.error_var, foreground='red', wraplength=540).pack(pady=8)

        buttons = ttk.Frame(frame)
        buttons.pack(pady=18)
        self.start_button = ttk.Button(
            buttons, text='START', command=lambda: node.call_trigger(node.start_client, 'START')
        )
        self.start_button.grid(row=0, column=0, padx=8)
        self.stop_button = ttk.Button(
            buttons, text='STOP', command=self.stop_current_action
        )
        self.stop_button.grid(row=0, column=1, padx=8)
        self.reset_button = ttk.Button(
            buttons, text='RESET', command=lambda: node.call_trigger(node.reset_client, 'RESET')
        )
        self.reset_button.grid(row=0, column=2, padx=8)
        self.motion_test_button = ttk.Button(
            buttons,
            text='EINZELTEST ZUM WÜRFEL (10 cm Abstand)',
            command=self.confirm_cube_test,
            state=tk.DISABLED,
        )
        self.motion_test_button.grid(row=1, column=0, columnspan=3, pady=(12, 0))
        ttk.Label(
            frame,
            text=(
                'Vor dem Fahrbefehl erscheint eine Bestätigung. Der TCP fährt '
                'nur zum Prüfpunkt über dem erkannten Würfel; der Greifer bleibt aus.'
            ),
            foreground='#8a4b00',
            wraplength=680,
        ).pack(pady=4)
        ttk.Label(
            frame,
            text='STOP ist nur ein Software-Stopp und kein Not-Halt.',
            foreground='#8a4b00',
        ).pack(pady=8)
        self.root.after(100, self.refresh)

    def confirm_cube_test(self):
        if not self.node.can_request_cube_test():
            self.node.process_text = (
                'Einzeltest nicht verfügbar: Kalibrierung, Erkennung oder '
                'Test-Service ist nicht bereit.'
            )
            return

        confirmed = messagebox.askyesno(
            'Reale Einzelbewegung bestätigen',
            'Der Roboter fährt mit höchstens 10 % Geschwindigkeit zum '
            'Prüfpunkt 10 cm über dem aktuell erkannten Würfel. Der Greifer '
            'bleibt unberührt. Ist der Bewegungsbereich frei und soll die '
            'einmalige Bewegung jetzt angefordert werden?',
            parent=self.root,
        )
        if confirmed:
            self.node.request_cube_test()

    def stop_current_action(self):
        if self.node.is_cube_test_active() or self.node.cube_test_request_pending:
            self.node.call_trigger(
                self.node.cube_test_stop_client,
                'STOP EINZELTEST',
            )
        else:
            self.node.call_trigger(self.node.stop_client, 'STOP')

    def refresh(self):
        robot_ready = self.node.is_robot_ready()
        vision_ready = self.node.is_vision_ready()
        self.state_var.set(self.node.state_text)
        self.message_var.set(self.node.process_text)
        self.calibration_var.set(
            f'Kamerakalibrierung: {self.node.calibration_text}'
        )
        self.vision_var.set(
            'Würfelerkennung: BEREIT' if vision_ready
            else 'Würfelerkennung: NICHT BEREIT / keine aktuelle Rückmeldung'
        )
        self.cube_test_status_var.set(
            f'Einzeltest: {self.node.cube_test_waiting_status()}'
        )
        self.vision_label.configure(foreground='#26734d' if vision_ready else '#a33a32')
        self.error_var.set(self.node.error_text or 'Kein Fehler')
        if self.node.single_test_mode:
            self.ready_var.set('Roboter: EINZELTEST-MODUS (keine automatische Fahrt)')
            self.ready_label.configure(foreground='#8a4b00')
        else:
            self.ready_var.set(
                'Roboter: FREIGEGEBEN'
                if robot_ready else 'Roboter: NICHT FREIGEGEBEN'
            )
            self.ready_label.configure(
                foreground='#26734d' if robot_ready else '#a33a32'
            )

        active_states = {
            'INITIAL_GRIPPER_OPEN', 'MOVE_TO_HOME',
            'SEARCH_OBJECT', 'MOVE_TO_OBJECT', 'GRIP_OBJECT', 'MOVE_TO_TARGET',
            'RELEASE_OBJECT', 'RETURN_HOME',
        }
        terminal_states = {'FINISHED', 'STOPPED', 'ERROR'}
        self.start_button.configure(
            state=tk.NORMAL if self.node.state_text == 'IDLE' and robot_ready
            and self.node.start_client.service_is_ready() else tk.DISABLED
        )
        self.stop_button.configure(
            text=(
                'STOP EINZELTEST'
                if self.node.is_cube_test_active()
                or self.node.cube_test_request_pending
                else 'STOP'
            ),
            state=tk.NORMAL if (
                (
                    self.node.is_cube_test_active()
                    or self.node.cube_test_request_pending
                )
                and self.node.cube_test_stop_client.service_is_ready()
            ) or (
                self.node.state_text in active_states
                and self.node.stop_client.service_is_ready()
            ) else tk.DISABLED,
        )
        self.reset_button.configure(
            state=tk.NORMAL if self.node.state_text in terminal_states and robot_ready
            and self.node.reset_client.service_is_ready()
            and (
                self.node.state_text == 'FINISHED'
                or self.node.stop_confirmed
            ) else tk.DISABLED
        )
        self.motion_test_button.configure(
            state=(
                tk.NORMAL
                if self.node.can_request_cube_test()
                else tk.DISABLED
            )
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
    node.begin_startup_calibration()
    try:
        app.run()
    finally:
        executor.shutdown()
        spin_thread.join()
        executor.remove_node(node)
        node.destroy_node()
        rclpy.shutdown()