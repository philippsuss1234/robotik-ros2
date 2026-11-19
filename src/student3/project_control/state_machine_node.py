import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from project_interfaces.msg import PickTargetArray

from project_control.states import Event, State, StateLogic


STATUS_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class StateMachineNode(Node):
    """Zentrale Ablaufsteuerung."""

    def __init__(self):
        super().__init__('state_machine_node')

        self.logic = StateLogic()

        self.error_text = ''
        self.state_entered_at = time.monotonic()

        self.robot_ready = False
        self.robot_ready_last_seen = None

        self.latest_target = None
        self.motion_stopped = True
        self.gripper_stopped = True
        self.stop_acknowledged = True

        self.declare_parameter('object_timeout_sec', 10.0)
        self.declare_parameter('action_timeout_sec', 20.0)
        self.declare_parameter('minimum_confidence', 0.70)
        self.declare_parameter('robot_ready_topic', 'robot_ready')
        self.declare_parameter('robot_ready_timeout_sec', 1.5)

        self.state_pub = self.create_publisher(
            String,
            'system_state',
            STATUS_QOS
        )

        self.error_pub = self.create_publisher(
            String,
            'error_status',
            STATUS_QOS
        )

        self.message_pub = self.create_publisher(
            String,
            'process_message',
            STATUS_QOS
        )

        self.stop_confirmed_pub = self.create_publisher(
            Bool,
            'stop_confirmed',
            STATUS_QOS
        )

        self.motion_command_pub = self.create_publisher(
            String,
            'motion_command',
            10
        )

        self.gripper_command_pub = self.create_publisher(
            String,
            'gripper_command',
            10
        )

        # ---------------------------------------------
        # Objektdaten direkt vom Calibration Node
        # ---------------------------------------------
        self.create_subscription(
            PickTargetArray,
            'pick_targets',
            self.pick_target_callback,
            10
        )

        self.create_subscription(
            String,
            'motion_status',
            self.motion_callback,
            10
        )

        self.create_subscription(
            String,
            'gripper_status',
            self.gripper_callback,
            10
        )

        self.create_subscription(
            Bool,
            'motion_stopped',
            self.motion_stopped_callback,
            10
        )

        self.create_subscription(
            Bool,
            'gripper_stopped',
            self.gripper_stopped_callback,
            10
        )

        self.create_subscription(
            Bool,
            self.get_parameter('robot_ready_topic').value,
            self.robot_ready_callback,
            10
        )

        self.create_service(
            Trigger,
            'start_cycle',
            self.start_callback
        )

        self.create_service(
            Trigger,
            'stop_cycle',
            self.stop_callback
        )

        self.create_service(
            Trigger,
            'reset_cycle',
            self.reset_callback
        )

        self.create_timer(
            0.2,
            self.watchdog
        )

        self.publish_all(
            'System bereit. Warte auf START.'
        )
        self.publish_stop_confirmation(True)

    @property
    def state(self):
        return self.logic.state

    def is_robot_ready(self):
        if not self.robot_ready:
            return False

        if self.robot_ready_last_seen is None:
            return False

        timeout = float(
            self.get_parameter(
                'robot_ready_timeout_sec'
            ).value
        )

        return (
            time.monotonic()
            - self.robot_ready_last_seen
            <= timeout
        )

    def transition(
            self,
            event: Event,
            message: str):

        try:
            self.logic.apply(event)

        except ValueError as exc:

            self.set_error(
                'E011',
                str(exc)
            )

            return False

        self.state_entered_at = time.monotonic()
        self.error_text = ''

        self.publish_all(message)

        self.on_state_entered()

        return True

    def on_state_entered(self):

        if self.state == State.INITIAL_GRIPPER_OPEN:
            self.publish_command(
                self.gripper_command_pub,
                'OPEN'
            )

        elif self.state == State.MOVE_TO_HOME:
            self.publish_command(
                self.motion_command_pub,
                'MOVE_HOME'
            )

        elif self.state == State.MOVE_TO_OBJECT:

            self.publish_command(
                self.motion_command_pub,
                'MOVE_TO_OBJECT'
            )

        elif self.state == State.GRIP_OBJECT:

            self.publish_command(
                self.gripper_command_pub,
                'CLOSE'
            )

        elif self.state == State.MOVE_TO_TARGET:

            self.publish_command(
                self.motion_command_pub,
                'MOVE_TO_TARGET'
            )

        elif self.state == State.RELEASE_OBJECT:

            self.publish_command(
                self.gripper_command_pub,
                'OPEN'
            )

        elif self.state == State.RETURN_HOME:

            self.publish_command(
                self.motion_command_pub,
                'RETURN_HOME'
            )

    def start_callback(
            self,
            request,
            response):

        if self.state != State.IDLE:

            response.success = False
            response.message = (
                f'Start nicht erlaubt. '
                f'Zustand: {self.state.name}'
            )

            return response

        if not self.is_robot_ready():

            response.success = False
            response.message = (
                'Roboter nicht freigegeben '
                'oder Heartbeat veraltet.'
            )

            return response

        response.success = self.transition(
            Event.START,
            'Greifer wird geöffnet; Roboter fährt zur Homeposition.'
        )

        response.message = (
            'Pick-and-Place-Zyklus gestartet.'
            if response.success
            else self.error_text
        )

        return response

    def stop_callback(
            self,
            request,
            response):

        if (
            self.state not in self.logic.ACTIVE_STATES
            and self.state != State.STOPPED
        ):

            response.success = False

            response.message = (
                f'Stopp nicht erforderlich. '
                f'Zustand: {self.state.name}'
            )

            return response

        self.request_stop()

        if self.state in self.logic.ACTIVE_STATES:
            self.logic.apply(Event.STOP)

        self.state_entered_at = time.monotonic()

        self.publish_all(
            'Software-Stopp angefordert; '
            'Stillstand muss bestätigt werden.'
        )

        response.success = True

        response.message = (
            'Stopp angefordert; '
            'keine Not-Halt-Funktion.'
        )

        return response

    def reset_callback(
            self,
            request,
            response):

        if self.state not in (
            State.FINISHED,
            State.STOPPED,
            State.ERROR
        ):

            response.success = False
            response.message = (
                'Reset nur aus FINISHED, '
                'STOPPED oder ERROR erlaubt.'
            )

            return response

        if (
            self.state in (State.STOPPED, State.ERROR)
            and not self.stop_acknowledged
        ):
            response.success = False
            response.message = (
                'Reset abgelehnt: Stillstand von Bewegung '
                'und Greifer ist noch nicht bestätigt.'
            )
            return response

        if not self.is_robot_ready():

            response.success = False

            response.message = (
                'Reset abgelehnt: '
                'Roboterfreigabe fehlt.'
            )

            return response

        self.logic.apply(Event.RESET)

        self.error_text = ''
        self.latest_target = None

        self.state_entered_at = time.monotonic()

        self.publish_all(
            'System zurückgesetzt. '
            'Warte auf START.'
        )

        response.success = True
        response.message = 'Reset erfolgreich.'

        return response

    def pick_target_callback(
            self,
            msg: PickTargetArray):

        if self.state != State.SEARCH_OBJECT:
            return

        if not msg.targets:
            return

        minimum_confidence = float(
            self.get_parameter(
                'minimum_confidence'
            ).value
        )

        valid_targets = [
            target
            for target in msg.targets
            if (
                target.detection_id and
                target.class_id and
                target.confidence >= minimum_confidence
            )
        ]

        if not valid_targets:
            return

        best_target = max(
            valid_targets,
            key=lambda target:
            target.confidence
        )

        self.latest_target = best_target

        self.transition(
            Event.OBJECT_FOUND,
            f'Objekt erkannt: '
            f'{best_target.class_id}'
        )

    def motion_callback(
            self,
            msg: String):

        if self.state not in (
            State.INITIAL_GRIPPER_OPEN,
            State.MOVE_TO_HOME,
            State.MOVE_TO_OBJECT,
            State.MOVE_TO_TARGET,
            State.RETURN_HOME
        ):
            return

        if msg.data.startswith('FAILED'):

            self.set_error(
                'E005',
                msg.data
            )

        elif msg.data == 'SUCCEEDED':

            self.transition(
                Event.MOTION_SUCCEEDED,
                'Bewegung erfolgreich.'
            )

    def gripper_callback(
            self,
            msg: String):

        if self.state not in (
            State.INITIAL_GRIPPER_OPEN,
            State.GRIP_OBJECT,
            State.RELEASE_OBJECT
        ):
            return

        if msg.data.startswith('FAILED'):

            self.set_error(
                'E006',
                msg.data
            )

        elif msg.data == 'SUCCEEDED':

            self.transition(
                Event.GRIPPER_SUCCEEDED,
                'Greiferaktion erfolgreich.'
            )

    def robot_ready_callback(
            self,
            msg: Bool):

        was_ready = self.is_robot_ready()

        self.robot_ready = msg.data
        self.robot_ready_last_seen = time.monotonic()

        if (
            was_ready
            and not self.robot_ready
            and self.state in self.logic.ACTIVE_STATES
        ):

            self.set_error(
                'E009',
                'Roboterfreigabe verloren.'
            )

        elif (
            not was_ready
            and self.robot_ready
        ):

            self.publish_all(
                'Roboterfreigabe erhalten. '
                'START ist möglich.'
            )

    def motion_stopped_callback(self, msg: Bool):
        self.motion_stopped = msg.data
        self.update_stop_acknowledgement()

    def gripper_stopped_callback(self, msg: Bool):
        self.gripper_stopped = msg.data
        self.update_stop_acknowledgement()

    def update_stop_acknowledgement(self):
        confirmed = self.motion_stopped and self.gripper_stopped
        if confirmed == self.stop_acknowledged:
            return

        self.stop_acknowledged = confirmed
        self.publish_stop_confirmation(confirmed)
        if confirmed and self.state in (State.STOPPED, State.ERROR):
            self.publish_all('Stillstand bestätigt. RESET ist möglich.')

    def watchdog(self):

        if self.robot_ready and not self.is_robot_ready():

            self.robot_ready = False

            if self.state in self.logic.ACTIVE_STATES:

                self.set_error(
                    'E009',
                    'Heartbeat abgelaufen.'
                )

        elapsed = (
            time.monotonic()
            - self.state_entered_at
        )

        if self.state == State.SEARCH_OBJECT:

            limit = float(
                self.get_parameter(
                    'object_timeout_sec'
                ).value
            )

            if elapsed > limit:

                self.set_error(
                    'E002',
                    'Kein Objekt erkannt.'
                )

        elif self.state in (
            State.INITIAL_GRIPPER_OPEN,
            State.MOVE_TO_HOME,
            State.MOVE_TO_OBJECT,
            State.GRIP_OBJECT,
            State.MOVE_TO_TARGET,
            State.RELEASE_OBJECT,
            State.RETURN_HOME
        ):

            limit = float(
                self.get_parameter(
                    'action_timeout_sec'
                ).value
            )

            if elapsed > limit:

                self.set_error(
                    'E008',
                    'Zeitüberschreitung.'
                )

    def set_error(
            self,
            code,
            message):

        self.logic.fail()

        self.error_text = (
            f'{code}: {message}'
        )

        self.state_entered_at = time.monotonic()

        self.request_stop()

        self.publish_all(
            self.error_text
        )

        self.get_logger().error(
            self.error_text
        )

    def request_stop(self):
        self.motion_stopped = False
        self.gripper_stopped = False
        self.stop_acknowledged = False
        self.publish_stop_confirmation(False)

        self.publish_command(
            self.motion_command_pub,
            'STOP'
        )

        self.publish_command(
            self.gripper_command_pub,
            'STOP'
        )

    @staticmethod
    def publish_command(
            publisher,
            text):

        msg = String()
        msg.data = text
        publisher.publish(msg)

    def publish_stop_confirmation(self, confirmed: bool):
        message = Bool()
        message.data = confirmed
        self.stop_confirmed_pub.publish(message)

    def publish_all(
            self,
            process_message):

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

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
    