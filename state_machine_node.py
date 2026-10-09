import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .states import Event, State, StateLogic


class StateMachineNode(Node):
    """Zentrale Ablaufsteuerung. Sie koordiniert, führt aber keine Kinematik aus."""

    def __init__(self):
        super().__init__('state_machine_node')
        self.logic = StateLogic()
        self.error_text = ''
        self.state_entered_at = time.monotonic()
        self.last_object = None

        self.declare_parameter('object_timeout_sec', 10.0)
        self.declare_parameter('action_timeout_sec', 20.0)
        self.declare_parameter('minimum_confidence', 0.70)

        self.state_pub = self.create_publisher(String, '/system_state', 10)
        self.error_pub = self.create_publisher(String, '/error_status', 10)
        self.message_pub = self.create_publisher(String, '/process_message', 10)
        self.motion_command_pub = self.create_publisher(String, '/motion_command', 10)
        self.gripper_command_pub = self.create_publisher(String, '/gripper_command', 10)

        # TODO_STUDENT_2: String durch die echte Custom Message der Bilderkennung ersetzen.
        self.create_subscription(String, '/detected_object', self.object_callback, 10)

        # TODO_STUDENT_4: Status-Topics ggf. durch Ergebnisse echter ROS-2-Actions ersetzen.
        self.create_subscription(String, '/motion_status', self.motion_callback, 10)
        self.create_subscription(String, '/gripper_status', self.gripper_callback, 10)

        self.create_service(Trigger, '/start_cycle', self.start_callback)
        self.create_service(Trigger, '/stop_cycle', self.stop_callback)
        self.create_service(Trigger, '/reset_cycle', self.reset_callback)

        self.create_timer(0.2, self.watchdog)
        self.publish_all('System bereit. Warte auf START.')

    @property
    def state(self):
        return self.logic.state

    def transition(self, event: Event, message: str):
        try:
            self.logic.apply(event)
        except ValueError as exc:
            self.set_error('E011', str(exc))
            return
        self.state_entered_at = time.monotonic()
        self.error_text = ''
        self.publish_all(message)
        self.on_state_entered()

    def on_state_entered(self):
        """Gibt beim Eintritt in einen Zustand den passenden Auftrag aus."""
        if self.state == State.MOVE_TO_OBJECT:
            # TODO_STUDENT_4: Mit echter Move-Action und Pose aus Student-2/4-Schnittstelle ersetzen.
            self.publish_command(self.motion_command_pub, 'MOVE_TO_OBJECT')
        elif self.state == State.GRIP_OBJECT:
            # TODO_STUDENT_4: Mit echter Greifer-Schnittstelle ersetzen.
            self.publish_command(self.gripper_command_pub, 'CLOSE')
        elif self.state == State.MOVE_TO_TARGET:
            # TODO_STUDENT_4: Zielpose/Action mit Student 4 abstimmen.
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
        self.transition(Event.START, 'Suche nach einem Objekt.')
        response.success = True
        response.message = 'Pick-and-Place-Zyklus gestartet.'
        return response

    def stop_callback(self, request, response):
        # Software-Stopp, kein Ersatz für den Hardware-Not-Halt.
        self.publish_command(self.motion_command_pub, 'STOP')
        self.publish_command(self.gripper_command_pub, 'STOP')
        self.logic.apply(Event.STOP)
        self.state_entered_at = time.monotonic()
        self.publish_all('Software-Stopp angefordert.')
        response.success = True
        response.message = 'Stopp angefordert.'
        return response

    def reset_callback(self, request, response):
        if self.state not in (State.FINISHED, State.STOPPED, State.ERROR):
            response.success = False
            response.message = 'Reset nur aus FINISHED, STOPPED oder ERROR erlaubt.'
            return response
        # TODO_STUDENT_4: Vor Reset echten sicheren Roboterzustand/Freigabe prüfen.
        self.logic.apply(Event.RESET)
        self.error_text = ''
        self.last_object = None
        self.state_entered_at = time.monotonic()
        self.publish_all('System zurückgesetzt. Warte auf START.')
        response.success = True
        response.message = 'Reset erfolgreich.'
        return response

    def object_callback(self, msg: String):
        if self.state != State.SEARCH_OBJECT:
            return
        valid, details = self.parse_mock_detection(msg.data)
        if not valid:
            self.get_logger().warning('Ungültige oder unsichere Erkennung verworfen.')
            return
        self.last_object = details
        self.transition(Event.OBJECT_FOUND, f'Objekt erkannt: {details.get("class", "unbekannt")}')

    def parse_mock_detection(self, text: str):
        """Nur Demoformat. TODO_STUDENT_2: Nach Einführung der Custom Message löschen."""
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
        return confidence >= minimum, values

    def motion_callback(self, msg: String):
        if msg.data.startswith('FAILED'):
            self.set_error('E005', msg.data)
            return
        if msg.data != 'SUCCEEDED':
            return
        if self.state in (State.MOVE_TO_OBJECT, State.MOVE_TO_TARGET, State.RETURN_HOME):
            self.transition(Event.MOTION_SUCCEEDED, 'Bewegung erfolgreich.')

    def gripper_callback(self, msg: String):
        if msg.data.startswith('FAILED'):
            self.set_error('E006', msg.data)
            return
        if msg.data != 'SUCCEEDED':
            return
        if self.state in (State.GRIP_OBJECT, State.RELEASE_OBJECT):
            self.transition(Event.GRIPPER_SUCCEEDED, 'Greiferaktion erfolgreich.')

    def watchdog(self):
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
                self.set_error('E008', 'Zeitüberschreitung bei Roboter-/Greiferaktion.')

    def set_error(self, code: str, message: str):
        self.logic.fail()
        self.error_text = f'{code}: {message}'
        self.state_entered_at = time.monotonic()
        self.publish_command(self.motion_command_pub, 'STOP')
        self.publish_command(self.gripper_command_pub, 'STOP')
        self.publish_all(self.error_text)
        self.get_logger().error(self.error_text)

    def publish_command(self, publisher, text: str):
        msg = String()
        msg.data = text
        publisher.publish(msg)

    def publish_all(self, process_message: str):
        state_msg = String(); state_msg.data = self.state.name
        error_msg = String(); error_msg.data = self.error_text
        process_msg = String(); process_msg.data = process_message
        self.state_pub.publish(state_msg)
        self.error_pub.publish(error_msg)
        self.message_pub.publish(process_msg)
        self.get_logger().info(f'{self.state.name}: {process_message}')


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


if __name__ == '__main__':
    main()
