"""Mock gripper adapter for the String prototype and the V1 action interface."""
import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool, String

from project_interfaces.action import SetGripper


class ControlMockBridge(Node):
    def __init__(self):
        super().__init__('control_mock_bridge')
        self.sequence = 0
        self.goal_handle = None
        self.goal_pending = False
        self.stop_requested = False
        self.gripper = ActionClient(self, SetGripper, 'gripper/set_state')
        self.declare_parameter('close_force_fraction', 0.15)
        self.declare_parameter('mock_mode', True)
        self.gripper_pub = self.create_publisher(String, 'gripper_status', 10)
        self.stopped_pub = self.create_publisher(Bool, 'gripper_stopped', 10)
        self.create_subscription(String, 'gripper_command', self.on_gripper, 10)

    @staticmethod
    def publish(publisher, text):
        message = String()
        message.data = text
        publisher.publish(message)

    def publish_stopped(self, stopped):
        message = Bool()
        message.data = stopped
        self.stopped_pub.publish(message)

    def on_gripper(self, message):
        if message.data == 'STOP':
            self.stop()
            return

        if message.data not in ('OPEN', 'CLOSE'):
            self.publish(self.gripper_pub, 'FAILED: unknown gripper command')
            return

        goal = SetGripper.Goal()
        goal.mock_mode = bool(self.get_parameter('mock_mode').value)
        goal.command = goal.OPEN if message.data == 'OPEN' else goal.CLOSE
        goal.force_fraction = (
            0.0 if message.data == 'OPEN'
            else float(self.get_parameter('close_force_fraction').value)
        )
        self.send(goal)

    def send(self, goal):
        if self.goal_pending or self.goal_handle is not None:
            self.publish(self.gripper_pub, 'FAILED: gripper action already active')
            return
        if not self.gripper.server_is_ready():
            self.publish(self.gripper_pub, 'FAILED: gripper action server unavailable')
            return

        self.sequence += 1
        sequence = self.sequence
        self.goal_pending = True
        future = self.gripper.send_goal_async(goal)
        future.add_done_callback(
            lambda completed: self.on_accepted(completed, sequence)
        )

    def stop(self):
        self.sequence += 1
        self.stop_requested = True
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            return
        if self.goal_pending:
            return

        self.stop_requested = False
        self.publish_stopped(True)

    def on_accepted(self, future, sequence):
        self.goal_pending = False
        try:
            handle = future.result()
        except Exception as error:
            if self.stop_requested:
                self.get_logger().error(f'Greiferstopp nicht quittiert: {error}')
                return
            if sequence == self.sequence:
                self.publish(self.gripper_pub, f'FAILED: {error}')
            return

        if not handle.accepted:
            if self.stop_requested:
                self.stop_requested = False
                self.publish_stopped(True)
            elif sequence == self.sequence:
                self.publish(self.gripper_pub, 'FAILED: action goal rejected')
            return

        self.goal_handle = handle
        result = handle.get_result_async()
        result.add_done_callback(
            lambda completed: self.on_result(completed, sequence)
        )
        if sequence != self.sequence:
            handle.cancel_goal_async()

    def on_result(self, future, sequence):
        self.goal_handle = None
        try:
            response = future.result()
        except Exception as error:
            if self.stop_requested:
                self.get_logger().error(f'Greiferstillstand nicht bestätigt: {error}')
            elif sequence == self.sequence:
                self.publish(self.gripper_pub, f'FAILED: {error}')
            return

        if self.stop_requested:
            self.stop_requested = False
            self.publish_stopped(
                response.status in (
                    GoalStatus.STATUS_CANCELED,
                    GoalStatus.STATUS_SUCCEEDED,
                    GoalStatus.STATUS_ABORTED,
                )
            )
            return

        if sequence != self.sequence:
            return

        success = (
            response.status == GoalStatus.STATUS_SUCCEEDED
            and response.result.success
            and response.result.error_code == 0
        )
        self.publish(
            self.gripper_pub,
            'SUCCEEDED' if success else f'FAILED: {response.result.message}',
        )


def main(args=None):
    rclpy.init(args=args)
    node = ControlMockBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
