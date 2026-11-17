"""Mock action adapter driven by the central state machine."""
import copy
import math

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool, String

from project_interfaces.action import MoveToPose
from project_interfaces.msg import PickTargetArray


class RobotMotionNode(Node):
    def __init__(self):
        super().__init__('robot_motion_node')
        self.state = ''
        self.selected_target = None
        self.sequence = 0
        self.goal_handle = None
        self.goal_pending = False
        self.stop_requested = False

        self.declare_parameter('target_x', 0.30)
        self.declare_parameter('target_y', 0.20)
        self.declare_parameter('target_z', 0.02)
        self.declare_parameter('home_x', 0.30)
        self.declare_parameter('home_y', 0.0)
        self.declare_parameter('home_z', 0.40)
        self.declare_parameter('minimum_confidence', 0.70)

        self.motion = ActionClient(self, MoveToPose, 'motion/move_to_pose')
        self.status_pub = self.create_publisher(String, 'motion_status', 10)
        self.stopped_pub = self.create_publisher(Bool, 'motion_stopped', 10)
        self.create_subscription(String, 'system_state', self.on_state, 10)
        self.create_subscription(PickTargetArray, 'pick_targets', self.on_targets, 10)
        self.create_subscription(String, 'motion_command', self.on_command, 10)

    def on_state(self, message):
        if message.data == 'SEARCH_OBJECT' and self.state != 'SEARCH_OBJECT':
            self.selected_target = None
        self.state = message.data

    def on_targets(self, message):
        if self.state != 'SEARCH_OBJECT' or not message.is_mock:
            return
        if message.header.frame_id != 'mock_base_link':
            return

        now = self.get_clock().now().nanoseconds
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        if not -0.1 <= (now - stamp) / 10**9 <= 2.0:
            return

        minimum_confidence = float(self.get_parameter('minimum_confidence').value)
        valid = [
            target for target in message.targets
            if (
                target.detection_id
                and target.class_id
                and math.isfinite(target.confidence)
                and minimum_confidence <= target.confidence <= 1.0
                and target.grasp_pose.header.frame_id == 'mock_base_link'
                and target.grasp_pose.header.stamp == message.header.stamp
            )
        ]
        if valid:
            self.selected_target = copy.deepcopy(
                max(valid, key=lambda target: target.confidence)
            )

    def on_command(self, message):
        if message.data == 'STOP':
            self.stop()
            return
        if message.data not in ('MOVE_TO_OBJECT', 'MOVE_TO_TARGET', 'RETURN_HOME'):
            self.publish_status('FAILED: unknown motion command')
            return
        if self.selected_target is None:
            self.publish_status('FAILED: no fresh mock target selected')
            return
        if self.goal_pending or self.goal_handle is not None:
            self.publish_status('FAILED: motion action already active')
            return
        if not self.motion.server_is_ready():
            self.publish_status('FAILED: motion action server unavailable')
            return

        goal = MoveToPose.Goal()
        goal.mock_mode = True
        goal.velocity_scaling = 0.2
        goal.detection_id = self.selected_target.detection_id
        goal.target = copy.deepcopy(self.selected_target.grasp_pose)

        if message.data == 'MOVE_TO_TARGET':
            goal.target.pose.position.x = float(self.get_parameter('target_x').value)
            goal.target.pose.position.y = float(self.get_parameter('target_y').value)
            goal.target.pose.position.z = float(self.get_parameter('target_z').value)
        elif message.data == 'RETURN_HOME':
            goal.target.pose.position.x = float(self.get_parameter('home_x').value)
            goal.target.pose.position.y = float(self.get_parameter('home_y').value)
            goal.target.pose.position.z = float(self.get_parameter('home_z').value)

        goal.target.header.stamp = self.get_clock().now().to_msg()
        self.send_goal(goal)

    def send_goal(self, goal):
        self.sequence += 1
        sequence = self.sequence
        self.goal_pending = True
        future = self.motion.send_goal_async(goal)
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
                self.get_logger().error(f'Bewegungsstopp nicht quittiert: {error}')
                return
            if sequence == self.sequence:
                self.publish_status(f'FAILED: {error}')
            return

        if not handle.accepted:
            if self.stop_requested:
                self.stop_requested = False
                self.publish_stopped(True)
            elif sequence == self.sequence:
                self.publish_status('FAILED: action goal rejected')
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
                self.get_logger().error(f'Bewegungsstillstand nicht bestätigt: {error}')
            elif sequence == self.sequence:
                self.publish_status(f'FAILED: {error}')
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
        self.publish_status(
            'SUCCEEDED' if success else f'FAILED: {response.result.message}'
        )

    def publish_status(self, text):
        message = String()
        message.data = text
        self.status_pub.publish(message)

    def publish_stopped(self, stopped):
        message = Bool()
        message.data = stopped
        self.stopped_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = RobotMotionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
