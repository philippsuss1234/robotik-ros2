import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from project_control.states import Event, State, StateLogic


STATUS_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class StateMachineNode(Node):
    """Zentrale Ablaufsteuerung; Bewegungsplanung bleibt bei Student 4."""

    def __init__(self):
        super().__init__('state_machine_node')
        self.logic = StateLogic()
        self.error_text = ''
        self.state_entered_at = time.monotonic()
        self.last_object = None
        self.robot_ready = False
        self.robot_ready_last_seen = None

        self.declare_parameter('object_timeout_sec', 10.0)
        self.declare_parameter('action_timeout_sec', 20.0)
        self.declare_parameter('minimum_confidence', 0.70)
        self.declare_parameter('detected_object_topic', 'detected_object')
        self.declare_parameter('robot_ready_topic', 'robot_ready')
        self.declare_parameter('robot_ready_timeout_sec', 1.5)

        self.state_pub = self.create_publisher(String, 'system_state', STATUS_QOS)
        self.error_pub = self.create_publisher(String, 'error_status', STATUS_QOS)
        self.message_pub = self.create_publisher(String, 'process_message', STATUS_QOS)
        self.motion_command_pub = self.create_publisher(String, 'motion_command', 10)
        self.gripper_command_pub = self.create_publisher(String, 'gripper_command', 10)

        # 🟧 STUDENT 2: String durch den Typ aus project_interfaces/msg ersetzen.
        detection_topic = self.get_parameter('detected_object_topic').value
        self.create_subscription(String, detection_topic, self.object_callback, 10)

        # 🟦 STUDENT 4: Status-Topics durch Ergebnisse echter Bewegungs-/Greifer-Actions ersetzen.
        self.create_subscription(String, 'motion_status', self.motion_callback, 10)
        self.create_subscription(String, 'gripper_status', self.gripper_callback, 10)
        self.create_subscription(
            Bool,
            self.get_parameter('robot_ready_topic').value,
            self.robot_ready_callback,
            10,
        )

        self.create_service(Trigger, 'start_cycle', self.start_callback)
        self.create_service(Trigger, 'stop_cycle', self.stop_callback)
        self.create_service(Trigger, 'reset_cycle', self.reset_callback)
        self.create_timer(0.2, self.watchdog)
        self.publish_all('System bereit. Warte auf START.')

    @property
    def state(self):
        return self.logic.state

    def is_robot_ready(self):
        if not self.robot_ready or self.robot_ready_last_seen is None:
            return False
        timeout = float(self.get_parameter('robot_ready_timeout_sec').value)
        return time.monotonic() - self.robot_ready_last_seen <= timeout

    def transition(self, event: Event, message: str):
        try:
            self.logic.apply(event)
        except ValueError as exc:
            self.set_error('E011', str(exc))
            return False
        self.state_entered_at = time.monotonic()
        self.error_text = ''
        self.publish_all(message)
        self.on_state_entered()
        return True

    def on_state_entered(self):
        if self.state == State.MOVE_TO_OBJECT:
            # 🟦 STUDENT 4: Echte Bewegungs-Action mit geprüfter Pose aufrufen.
            self.publish_command(self.motion_command_pub, 'MOVE_TO_OBJECT')
        elif self.state == State.GRIP_OBJECT:
            # 🟦 STUDENT 4: Vereinbarte Greifer-Action aufrufen.
            self.publish_command(self.gripper_command_pub, 'CLOSE')
        elif self.state == State.MOVE_TO_TARGET:
            # 🟦 STUDENT 4: Geprüfte Zielpose und Bewegungs-Action verwenden.
            self.publish_command(self.motion_command_pub, 'MOVE_TO_TARGET')
        elif self.state == State.RELEASE_OBJECT:
            self.publish_command(self.gripper_command_pub, 'OPEN')
        elif self.state == State.RETURN_HOME:
            self.publish_command(self.motion_command_pub, 'RETURN_HOME')

    def start_callback(self, request, response):
        if self.state != State.IDLE:
            response.success = False
            response.message = f'Start nicht erlaubt. Zustand: {self.state.name}'
            return response
        if not self.is_robot_ready():
            response.success = False
            response.message = 'Roboter nicht freigegeben oder Heartbeat veraltet.'
            return response
        response.success = self.transition(Event.START, 'Suche nach einem Objekt.')
        response.message = (
            'Pick-and-Place-Zyklus gestartet.' if response.success else self.error_text
        )
        return response

    def stop_callback(self, request, response):
        if self.state not in self.logic.ACTIVE_STATES and self.state != State.STOPPED:
            response.success = False
            response.message = f'Stopp nicht erforderlich. Zustand: {self.state.name}'
            return response
        self.publish_command(self.motion_command_pub, 'STOP')
        self.publish_command(self.gripper_command_pub, 'STOP')
        if self.state in self.logic.ACTIVE_STATES:
            self.logic.apply(Event.STOP)
        self.state_entered_at = time.monotonic()
        self.publish_all('Software-Stopp angefordert; Stillstand muss der Roboter bestaetigen.')
        response.success = True
        response.message = 'Stopp angefordert; keine Not-Halt-Funktion.'
        return response

    def reset_callback(self, request, response):
        if self.state not in (State.FINISHED, State.STOPPED, State.ERROR):
            response.success = False
            response.message = 'Reset nur aus FINISHED, STOPPED oder ERROR erlaubt.'
            return response
        if not self.is_robot_ready():
            response.success = False
            response.message = 'Reset abgelehnt: Roboterfreigabe fehlt oder ist veraltet.'
            return response
        # 🟦 STUDENT 4: Ready muss einen sicheren, bestaetigten Anlagenzustand bedeuten.
        self.logic.apply(Event.RESET)
        self.error_text = ''
        self.last_object = None
        self.state_entered_at = time.monotonic()
        self.publish_all('System zurueckgesetzt. Warte auf START.')
        response.success = True
        response.message = 'Reset erfolgreich.'
        return response

    def object_callback(self, msg: String):
        if self.state != State.SEARCH_OBJECT:
            return
        if msg.data == 'NOT_FOUND':
            return
        valid, details = self.parse_mock_detection(msg.data)
        if not valid:
            self.get_logger().warning('Ungueltige oder unsichere Erkennung verworfen.')
            return
        self.last_object = details
        # 🟧 STUDENT 2 + 🟦 STUDENT 4: Pose mit Zeitstempel und Frame bis zur Action uebergeben.
        self.transition(Event.OBJECT_FOUND, f'Objekt erkannt: {details.get("class", "unbekannt")}')

    def parse_mock_detection(self, text: str):
        """Parst nur das vereinbarte Testformat FOUND;class=...;confidence=... ."""
        if not text.startswith('FOUND;'):
            return False, {}
        values = {}
        try:
            for part in text.split(';')[1:]:
                key, value = part.split('=', 1)
                values[key] = value
            confidence = float(values.get('confidence', '0'))
        except (ValueError, TypeError):
            return False, {}
        minimum = float(self.get_parameter('minimum_confidence').value)
        return math.isfinite(confidence) and minimum <= confidence <= 1.0, values

    def motion_callback(self, msg: String):
        if self.state not in (State.MOVE_TO_OBJECT, State.MOVE_TO_TARGET, State.RETURN_HOME):
            return
        if msg.data.startswith('FAILED'):
            self.set_error('E005', msg.data)
        elif msg.data == 'SUCCEEDED':
            self.transition(Event.MOTION_SUCCEEDED, 'Bewegung erfolgreich.')

    def gripper_callback(self, msg: String):
        if self.state not in (State.GRIP_OBJECT, State.RELEASE_OBJECT):
            return
        if msg.data.startswith('FAILED'):
            self.set_error('E006', msg.data)
        elif msg.data == 'SUCCEEDED':
            self.transition(Event.GRIPPER_SUCCEEDED, 'Greiferaktion erfolgreich.')

    def robot_ready_callback(self, msg: Bool):
        was_ready = self.is_robot_ready()
        self.robot_ready = msg.data
        self.robot_ready_last_seen = time.monotonic()
        if was_ready and not self.robot_ready and self.state in self.logic.ACTIVE_STATES:
            self.set_error('E009', 'Roboterfreigabe waehrend des Zyklus verloren.')
        elif not was_ready and self.robot_ready:
            self.publish_all('Roboterfreigabe erhalten. START ist moeglich.')

    def watchdog(self):
        if self.robot_ready and not self.is_robot_ready():
            self.robot_ready = False
            self.get_logger().error('Roboterfreigabe-Heartbeat abgelaufen.')
            if self.state in self.logic.ACTIVE_STATES:
                self.set_error('E009', 'Roboterfreigabe-Heartbeat abgelaufen.')

        elapsed = time.monotonic() - self.state_entered_at
        if self.state == State.SEARCH_OBJECT:
            limit = float(self.get_parameter('object_timeout_sec').value)
            if elapsed > limit:
                self.set_error('E002', 'Kein Objekt innerhalb des Zeitlimits erkannt.')
        elif self.state in (
            State.MOVE_TO_OBJECT, State.GRIP_OBJECT, State.MOVE_TO_TARGET,
            State.RELEASE_OBJECT, State.RETURN_HOME
        ):
            limit = float(self.get_parameter('action_timeout_sec').value)
            if elapsed > limit:
                self.set_error('E008', 'Zeitueberschreitung bei Roboter-/Greiferaktion.')

    def set_error(self, code: str, message: str):
        self.logic.fail()
        self.error_text = f'{code}: {message}'
        self.state_entered_at = time.monotonic()
        self.publish_command(self.motion_command_pub, 'STOP')
        self.publish_command(self.gripper_command_pub, 'STOP')
        self.publish_all(self.error_text)
        self.get_logger().error(self.error_text)

    @staticmethod
    def publish_command(publisher, text: str):
        msg = String()
        msg.data = text
        publisher.publish(msg)

    def publish_all(self, process_message: str):
        state_msg = String()
        state_msg.data = self.state.name
        error_msg = String()
        error_msg.data = self.error_text
        process_msg = String()
        process_msg.data = process_message
        self.state_pub.publish(state_msg)
        self.error_pub.publish(error_msg)
        self.message_pub.publish(process_msg)


def main(args=None):
    rclpy.init(args=args)
    node = StateMachineNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()