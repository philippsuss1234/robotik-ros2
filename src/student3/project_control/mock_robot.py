import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from project_interfaces.msg import PickTarget, PickTargetArray


class MockRobotNode(Node):
    """Simuliert Detection, Bewegungs-/Greiferergebnisse und Ready-Heartbeat."""

    def __init__(self):
        super().__init__('mock_robot')
        self.declare_parameter('enable_detection', True)
        self.declare_parameter('failure_command', 'none')
        self.declare_parameter('object_confidence', 0.99)
        self.ready_pub = self.create_publisher(Bool, 'robot_ready', 10)
        self.detection_pub = self.create_publisher(PickTargetArray, 'pick_targets', 10)
        self.motion_status_pub = self.create_publisher(String, 'motion_status', 10)
        self.gripper_status_pub = self.create_publisher(String, 'gripper_status', 10)
        self.motion_stopped_pub = self.create_publisher(Bool, 'motion_stopped', 10)
        self.gripper_stopped_pub = self.create_publisher(Bool, 'gripper_stopped', 10)
        self.create_subscription(String, 'system_state', self.state_callback, 10)
        self.create_subscription(String, 'motion_command', self.motion_callback, 10)
        self.create_subscription(String, 'gripper_command', self.gripper_callback, 10)
        self.create_timer(0.5, self.publish_ready)
        self.create_timer(0.1, self.finish_pending_command)
        self.detection_sent = False
        self.pending_command = None
        self.pending_status_pub = None
        self.command_due_at = None

    def publish_ready(self):
        message = Bool()
        message.data = True
        self.ready_pub.publish(message)

    def state_callback(self, message):
        if message.data == 'IDLE':
            self.detection_sent = False
            self.pending_command = None
            self.pending_status_pub = None
            self.command_due_at = None
            return
        if (not self.get_parameter('enable_detection').value
                or message.data != 'SEARCH_OBJECT' or self.detection_sent):
            return
        confidence = float(self.get_parameter('object_confidence').value)
        detection = PickTargetArray()
        detection.header.stamp = self.get_clock().now().to_msg()
        detection.header.frame_id = 'mock_base_link'
        detection.is_mock = True
        target = PickTarget()
        target.detection_id = 'mock_object_1'
        target.class_id = 'demo_object'
        target.confidence = confidence
        target.grasp_pose.header = detection.header
        target.grasp_pose.pose.position.x = 0.4
        target.grasp_pose.pose.position.z = 0.02
        target.grasp_pose.pose.orientation.x = 1.0
        detection.targets.append(target)
        self.detection_pub.publish(detection)
        self.detection_sent = True

    def motion_callback(self, message):
        self.schedule_result(
            message.data,
            self.motion_status_pub,
            self.motion_stopped_pub,
        )

    def gripper_callback(self, message):
        self.schedule_result(
            message.data,
            self.gripper_status_pub,
            self.gripper_stopped_pub,
        )

    def schedule_result(self, command, status_publisher, stopped_publisher):
        if command == 'STOP':
            self.pending_command = None
            self.pending_status_pub = None
            self.command_due_at = None
            stopped = Bool()
            stopped.data = True
            stopped_publisher.publish(stopped)
            return
        self.pending_command = command
        self.pending_status_pub = status_publisher
        self.command_due_at = time.monotonic() + 0.4

    def finish_pending_command(self):
        if self.command_due_at is None or time.monotonic() < self.command_due_at:
            return
        failure_command = self.get_parameter('failure_command').value
        result = String()
        result.data = 'FAILED: mock failure requested' if failure_command == self.pending_command else 'SUCCEEDED'
        self.pending_status_pub.publish(result)
        self.pending_command = None
        self.pending_status_pub = None
        self.command_due_at = None


def main(args=None):
    rclpy.init(args=args)
    node = MockRobotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()