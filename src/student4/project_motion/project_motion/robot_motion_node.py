"""State-machine adapter that forwards validated pose goals to a motion backend."""
import copy
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool, String

from project_interfaces.action import MoveToPose
from project_interfaces.action import SetGripper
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
        self.pending_object_motion = False
        self.gripper_goal_handle = None
        self.gripper_goal_pending = False
        self.gripper_stop_requested = False
        self.gripper_sequence = 0
        self.hardware_motion_ready = False
        self.hardware_motion_ready_last_seen = None
        self.hardware_gripper_ready = False
        self.hardware_gripper_ready_last_seen = None

        self.declare_parameter('target_x', -0.030)
        self.declare_parameter('target_y', 0.300)
        self.declare_parameter('target_z', -0.075)
        self.declare_parameter('home_x', 0.19729)
        self.declare_parameter('home_y', 0.252)
        self.declare_parameter('home_z', 0.03989)
        self.declare_parameter('mock_mode', True)
        self.declare_parameter('robot_frame_id', 'mock_base_link')
        self.declare_parameter('hardware_ready_timeout_sec', 1.5)
        self.declare_parameter('workspace_x_min', -0.040)
        self.declare_parameter('workspace_x_max', 0.265)
        self.declare_parameter('workspace_y_min', 0.200)
        self.declare_parameter('workspace_y_max', 0.660)
        self.declare_parameter('workspace_z_min', -0.095)
        self.declare_parameter('workspace_z_max', 0.200)
        self.declare_parameter(
            'home_joint_names',
            [
                'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint',
            ],
        )
        self.declare_parameter(
            'home_joint_positions',
            [math.radians(value) for value in (-157.9, -112.43, 137.77, -113.0, -85.48, -21.32)],
        )
        self.declare_parameter('minimum_confidence', 0.70)

        self.motion = ActionClient(self, MoveToPose, 'motion/move_to_pose')
        self.gripper = ActionClient(self, SetGripper, 'gripper/set_state')
        self.status_pub = self.create_publisher(String, 'motion_status', 10)
        self.stopped_pub = self.create_publisher(Bool, 'motion_stopped', 10)
        self.gripper_status_pub = self.create_publisher(String, 'gripper_status', 10)
        self.gripper_stopped_pub = self.create_publisher(Bool, 'gripper_stopped', 10)
        self.ready_pub = self.create_publisher(Bool, 'robot_ready', 10)
        self.create_subscription(String, 'system_state', self.on_state, 10)
        self.create_subscription(PickTargetArray, 'pick_targets', self.on_targets, 10)
        self.create_subscription(String, 'motion_command', self.on_command, 10)
        self.create_subscription(
            String, 'gripper_command', self.on_gripper_command, 10
        )
        self.create_subscription(
            Bool,
            '/hardware/robot_ready',
            self.hardware_motion_ready_callback,
            10,
        )
        self.create_subscription(
            Bool,
            '/hardware/gripper_ready',
            self.hardware_gripper_ready_callback,
            10,
        )
        self.create_timer(0.5, self.publish_readiness)

    def on_state(self, message):
        if message.data == 'IDLE':
            self.selected_target = None
            self.pending_object_motion = False
        self.state = message.data

    def on_targets(self, message):
        if self.state not in ('SEARCH_OBJECT', 'MOVE_TO_OBJECT'):
            return
        mock_mode = bool(self.get_parameter('mock_mode').value)
        frame_id = str(self.get_parameter('robot_frame_id').value)
        if message.is_mock != mock_mode or message.header.frame_id != frame_id:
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
                and target.grasp_pose.header.frame_id == frame_id
                and target.grasp_pose.header.stamp == message.header.stamp
            )
        ]
        if valid:
            self.selected_target = copy.deepcopy(
                max(valid, key=lambda target: target.confidence)
            )
            if self.state == 'MOVE_TO_OBJECT' and self.pending_object_motion:
                self.pending_object_motion = False
                self.send_motion_command('MOVE_TO_OBJECT')

    def on_command(self, message):
        if message.data == 'STOP':
            self.stop()
            return
        if message.data not in (
            'MOVE_TO_OBJECT', 'MOVE_TO_TARGET', 'MOVE_HOME', 'RETURN_HOME'
        ):
            self.publish_status('FAILED: unknown motion command')
            return
        if self.selected_target is None and message.data == 'MOVE_TO_OBJECT':
            self.pending_object_motion = True
            return
        self.send_motion_command(message.data)

    def on_gripper_command(self, message):
        if message.data == 'STOP':
            self.stop_gripper()
            return
        if message.data not in ('OPEN', 'CLOSE'):
            self.publish_gripper_status('FAILED: unknown gripper command')
            return
        if self.gripper_goal_pending or self.gripper_goal_handle is not None:
            self.publish_gripper_status('FAILED: gripper action already active')
            return
        if not self.gripper.server_is_ready():
            self.publish_gripper_status('FAILED: gripper action server unavailable')
            return

        goal = SetGripper.Goal()
        goal.command = (
            SetGripper.Goal.OPEN
            if message.data == 'OPEN'
            else SetGripper.Goal.CLOSE
        )
        goal.force_fraction = 0.0 if message.data == 'OPEN' else 0.15
        goal.mock_mode = bool(self.get_parameter('mock_mode').value)
        self.gripper_sequence += 1
        sequence = self.gripper_sequence
        self.gripper_goal_pending = True
        self.publish_gripper_stopped(False)
        future = self.gripper.send_goal_async(goal)
        future.add_done_callback(
            lambda completed: self.on_gripper_accepted(completed, sequence)
        )

    def on_gripper_accepted(self, future, sequence):
        self.gripper_goal_pending = False
        try:
            handle = future.result()
        except Exception as error:
            if self.gripper_stop_requested:
                self.gripper_stop_requested = False
                self.publish_gripper_stopped(True)
            elif sequence == self.gripper_sequence:
                self.publish_gripper_status(f'FAILED: {error}')
                self.publish_gripper_stopped(True)
            return

        if not handle.accepted:
            if self.gripper_stop_requested:
                self.gripper_stop_requested = False
                self.publish_gripper_stopped(True)
            elif sequence == self.gripper_sequence:
                self.publish_gripper_status('FAILED: action goal rejected')
                self.publish_gripper_stopped(True)
            return

        self.gripper_goal_handle = handle
        if self.gripper_stop_requested or sequence != self.gripper_sequence:
            handle.cancel_goal_async()
        result = handle.get_result_async()
        result.add_done_callback(
            lambda completed: self.on_gripper_result(completed, sequence)
        )

    def on_gripper_result(self, future, sequence):
        self.gripper_goal_handle = None
        try:
            response = future.result()
        except Exception as error:
            if self.gripper_stop_requested:
                self.get_logger().error(
                    f'Greiferstillstand nicht bestätigt: {error}'
                )
            elif sequence == self.gripper_sequence:
                self.publish_gripper_status(f'FAILED: {error}')
                self.publish_gripper_stopped(True)
            return

        if self.gripper_stop_requested:
            self.gripper_stop_requested = False
            self.publish_gripper_stopped(
                response.status in (
                    GoalStatus.STATUS_CANCELED,
                    GoalStatus.STATUS_SUCCEEDED,
                    GoalStatus.STATUS_ABORTED,
                )
            )
            return
        if sequence != self.gripper_sequence:
            return

        success = (
            response.status == GoalStatus.STATUS_SUCCEEDED
            and response.result.success
            and response.result.error_code == SetGripper.Result.OK
        )
        self.publish_gripper_status(
            'SUCCEEDED' if success else f'FAILED: {response.result.message}'
        )
        self.publish_gripper_stopped(True)

    def stop_gripper(self):
        self.gripper_sequence += 1
        self.gripper_stop_requested = True
        if self.gripper_goal_handle is not None:
            self.gripper_goal_handle.cancel_goal_async()
            return
        if self.gripper_goal_pending:
            return
        self.gripper_stop_requested = False
        self.publish_gripper_stopped(True)

    def publish_readiness(self):
        if bool(self.get_parameter('mock_mode').value):
            return

        message = Bool()
        action_servers_ready = (
            self.motion.server_is_ready()
            and self.gripper.server_is_ready()
        )
        timeout = float(
            self.get_parameter('hardware_ready_timeout_sec').value
        )
        now = time.monotonic()
        message.data = (
            self.hardware_motion_ready
            and self.hardware_motion_ready_last_seen is not None
            and now - self.hardware_motion_ready_last_seen <= timeout
            and self.hardware_gripper_ready
            and self.hardware_gripper_ready_last_seen is not None
            and now - self.hardware_gripper_ready_last_seen <= timeout
            and action_servers_ready
        )
        self.ready_pub.publish(message)

    def hardware_motion_ready_callback(self, message):
        self.hardware_motion_ready = message.data
        self.hardware_motion_ready_last_seen = time.monotonic()

    def hardware_gripper_ready_callback(self, message):
        self.hardware_gripper_ready = message.data
        self.hardware_gripper_ready_last_seen = time.monotonic()

    def publish_gripper_status(self, text):
        message = String()
        message.data = text
        self.gripper_status_pub.publish(message)

    def publish_gripper_stopped(self, stopped):
        message = Bool()
        message.data = stopped
        self.gripper_stopped_pub.publish(message)

    def send_motion_command(self, command):
        is_home = command in ('MOVE_HOME', 'RETURN_HOME')
        if self.goal_pending or self.goal_handle is not None:
            self.publish_status('FAILED: motion action already active')
            return
        if not self.motion.server_is_ready():
            self.publish_status('FAILED: motion action server unavailable')
            return

        goal = MoveToPose.Goal()
        goal.mock_mode = bool(self.get_parameter('mock_mode').value)
        goal.velocity_scaling = 0.1
        goal.target.header.frame_id = str(self.get_parameter('robot_frame_id').value)
        if self.selected_target is not None:
            goal.detection_id = self.selected_target.detection_id
            goal.target = copy.deepcopy(self.selected_target.grasp_pose)
        goal.target.pose.orientation.x = 1.0
        goal.target.pose.orientation.w = 0.0

        if command == 'MOVE_TO_TARGET':
            goal.target.pose.position.x = float(self.get_parameter('target_x').value)
            goal.target.pose.position.y = float(self.get_parameter('target_y').value)
            goal.target.pose.position.z = float(self.get_parameter('target_z').value)
        elif is_home:
            goal.target.pose.position.x = float(self.get_parameter('home_x').value)
            goal.target.pose.position.y = float(self.get_parameter('home_y').value)
            goal.target.pose.position.z = float(self.get_parameter('home_z').value)
            goal.joint_names = list(self.get_parameter('home_joint_names').value)
            goal.joint_positions = list(
                self.get_parameter('home_joint_positions').value
            )

        if not self.inside_workspace(goal.target.pose.position):
            self.publish_status('FAILED: target lies outside the configured workspace')
            return

        goal.target.header.stamp = self.get_clock().now().to_msg()
        self.send_goal(goal)

    def inside_workspace(self, position):
        bounds = (
            ('workspace_x_min', 'workspace_x_max', position.x),
            ('workspace_y_min', 'workspace_y_max', position.y),
            ('workspace_z_min', 'workspace_z_max', position.z),
        )
        return all(
            math.isfinite(value)
            and float(self.get_parameter(lower).value) < value
            < float(self.get_parameter(upper).value)
            for lower, upper, value in bounds
        )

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
