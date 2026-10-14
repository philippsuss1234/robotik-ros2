"""Mock-only adapter for Student 3's existing String prototype and the V1 interfaces."""
import copy
import math

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from project_interfaces.action import MoveToPose, SetGripper
from project_interfaces.msg import PickTargetArray


class ControlMockBridge(Node):
    def __init__(self):
        super().__init__('control_mock_bridge')
        self.state = ''
        self.latest = None
        self.selected = None
        self.sequence = 0
        self.goal_handle = None
        self.motion = ActionClient(self, MoveToPose, 'motion/move_to_pose')
        self.gripper = ActionClient(self, SetGripper, 'gripper/set_state')
        self.detection_pub = self.create_publisher(String, 'detected_object', 10)
        self.motion_pub = self.create_publisher(String, 'motion_status', 10)
        self.gripper_pub = self.create_publisher(String, 'gripper_status', 10)
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'system_state', self.on_state, status_qos)
        self.create_subscription(PickTargetArray, 'pick_targets', self.on_targets, 10)
        self.create_subscription(String, 'motion_command', self.on_motion, 10)
        self.create_subscription(String, 'gripper_command', self.on_gripper, 10)

    @staticmethod
    def publish(publisher, text):
        message = String()
        message.data = text
        publisher.publish(message)

    def on_state(self, message):
        if message.data == 'SEARCH_OBJECT' and self.state != 'SEARCH_OBJECT':
            self.selected = None
        self.state = message.data
        if self.state == 'SEARCH_OBJECT':
            self.maybe_select()

    def on_targets(self, message):
        self.latest = message
        self.maybe_select()

    def maybe_select(self):
        if self.state != 'SEARCH_OBJECT' or self.selected is not None or self.latest is None:
            return
        message = self.latest
        if not message.is_mock or message.header.frame_id != 'mock_base_link':
            return
        now = self.get_clock().now().nanoseconds
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        if not -0.1 <= (now - stamp) / 10**9 <= 2.0:
            return
        valid = [t for t in message.targets
                 if t.detection_id and t.class_id and ';' not in t.class_id
                 and math.isfinite(t.confidence) and 0.70 <= t.confidence <= 1.0
                 and t.grasp_pose.header.frame_id == 'mock_base_link'
                 and t.grasp_pose.header.stamp == message.header.stamp]
        if not valid:
            return
        self.selected = copy.deepcopy(max(valid, key=lambda target: target.confidence))
        self.publish(self.detection_pub,
                     f'FOUND;class={self.selected.class_id};confidence={self.selected.confidence}')

    def stop(self):
        self.sequence += 1
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    def on_motion(self, message):
        if message.data == 'STOP':
            self.stop()
            return
        if self.selected is None:
            self.publish(self.motion_pub, 'FAILED: no fresh mock target selected')
            return
        goal = MoveToPose.Goal()
        goal.mock_mode = True
        goal.detection_id = self.selected.detection_id
        goal.target = copy.deepcopy(self.selected.grasp_pose)
        if message.data == 'MOVE_TO_TARGET':
            goal.target.pose.position.x, goal.target.pose.position.y = 0.30, 0.20
            goal.target.header.stamp = self.get_clock().now().to_msg()
        elif message.data == 'RETURN_HOME':
            goal.target.pose.position.x, goal.target.pose.position.y = 0.30, 0.0
            goal.target.pose.position.z = 0.40
            goal.target.header.stamp = self.get_clock().now().to_msg()
        elif message.data != 'MOVE_TO_OBJECT':
            self.publish(self.motion_pub, 'FAILED: unknown motion command')
            return
        self.send(self.motion, goal, self.motion_pub)

    def on_gripper(self, message):
        if message.data == 'STOP':
            self.stop()
            return
        goal = SetGripper.Goal()
        goal.mock_mode = True
        if message.data not in ('OPEN', 'CLOSE'):
            self.publish(self.gripper_pub, 'FAILED: unknown gripper command')
            return
        goal.command = goal.OPEN if message.data == 'OPEN' else goal.CLOSE
        self.send(self.gripper, goal, self.gripper_pub)

    def send(self, client, goal, publisher):
        if not client.server_is_ready():
            self.publish(publisher, 'FAILED: action server unavailable')
            return
        self.sequence += 1
        sequence = self.sequence
        future = client.send_goal_async(goal)
        future.add_done_callback(lambda future: self.on_accepted(future, sequence, publisher))

    def on_accepted(self, future, sequence, publisher):
        try:
            handle = future.result()
            if sequence != self.sequence:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                self.publish(publisher, 'FAILED: action goal rejected')
                return
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(
                lambda future: self.on_result(future, sequence, publisher))
        except Exception as error:
            if sequence == self.sequence:
                self.publish(publisher, f'FAILED: {error}')

    def on_result(self, future, sequence, publisher):
        if sequence != self.sequence:
            return
        self.goal_handle = None
        try:
            response = future.result()
            success = (response.status == GoalStatus.STATUS_SUCCEEDED
                       and response.result.success and response.result.error_code == 0)
            self.publish(publisher, 'SUCCEEDED' if success else f'FAILED: {response.result.message}')
        except Exception as error:
            self.publish(publisher, f'FAILED: {error}')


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
