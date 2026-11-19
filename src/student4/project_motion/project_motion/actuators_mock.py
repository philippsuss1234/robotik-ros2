"""Action servers for integration tests. No UR connection or motor commands."""
import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool
from project_interfaces.action import MoveToPose, SetGripper


class ActuatorsMock(Node):
    def __init__(self):
        super().__init__('actuators_mock')
        self.lock = threading.Lock()
        self.busy = False
        group = ReentrantCallbackGroup()
        self.ready_pub = self.create_publisher(Bool, 'robot_ready', 10)
        self.create_timer(0.5, self.publish_ready)
        self.move_server = ActionServer(
            self, MoveToPose, 'motion/move_to_pose',
            execute_callback=lambda handle: self.execute(handle, MoveToPose),
            goal_callback=self.accept_move, cancel_callback=lambda handle: CancelResponse.ACCEPT,
            callback_group=group)
        self.gripper_server = ActionServer(
            self, SetGripper, 'gripper/set_state',
            execute_callback=lambda handle: self.execute(handle, SetGripper),
            goal_callback=self.accept_gripper, cancel_callback=lambda handle: CancelResponse.ACCEPT,
            callback_group=group)

    def publish_ready(self):
        message = Bool()
        message.data = True  # Only indicates that this synthetic backend is operational.
        self.ready_pub.publish(message)

    def reserve(self, valid):
        with self.lock:
            if not valid or self.busy:
                return GoalResponse.REJECT
            self.busy = True
            return GoalResponse.ACCEPT

    def accept_move(self, request):
        pose = request.target.pose
        xyz = [pose.position.x, pose.position.y, pose.position.z]
        q = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
        valid = (request.mock_mode and request.target.header.frame_id == 'mock_base_link'
                 and all(math.isfinite(value) for value in xyz + q)
                 and abs(sum(value * value for value in q) - 1.0) <= 0.01
                 and math.isfinite(request.velocity_scaling)
                 and 0.0 < request.velocity_scaling <= 1.0)
        return self.reserve(valid)

    def accept_gripper(self, request):
        valid_force = math.isfinite(request.force_fraction) and 0.0 <= request.force_fraction <= 1.0
        return self.reserve(
            request.mock_mode
            and request.command in (request.OPEN, request.CLOSE)
            and valid_force
        )

    def execute(self, handle, action_type):
        result = action_type.Result()
        try:
            for step in range(10):
                if handle.is_cancel_requested:
                    handle.canceled()
                    result.success = False
                    result.error_code = result.CANCELLED
                    result.message = 'Mock action cancelled; no hardware was connected.'
                    return result
                feedback = action_type.Feedback()
                feedback.phase = 'MOCK_EXECUTION'
                feedback.progress = step / 10.0
                handle.publish_feedback(feedback)
                time.sleep(0.1)
            # Check again after the last wait so late cancellation is acknowledged.
            if handle.is_cancel_requested:
                handle.canceled()
                result.error_code = result.CANCELLED
                result.message = 'Mock action cancelled.'
                return result
            result.success = True
            result.error_code = result.OK
            result.message = 'Mock action completed; no hardware was connected.'
            handle.succeed()
            return result
        finally:
            with self.lock:
                self.busy = False


def main(args=None):
    rclpy.init(args=args)
    node = ActuatorsMock()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
