"""Mock adapter between FSM commands and mock action servers."""

import copy
import math

import rclpy

from action_msgs.msg import GoalStatus

from rclpy.action import ActionClient
from rclpy.node import Node

from std_msgs.msg import String

from project_interfaces.action import (
    MoveToPose,
    SetGripper
)

from project_interfaces.msg import (
    PickTargetArray
)


class ControlMockBridge(Node):

    def __init__(self):

        super().__init__('control_mock_bridge')

        self.latest_targets = None

        self.sequence = 0
        self.goal_handle = None

        self.motion = ActionClient(
            self,
            MoveToPose,
            'motion/move_to_pose'
        )

        self.gripper = ActionClient(
            self,
            SetGripper,
            'gripper/set_state'
        )

        self.motion_pub = self.create_publisher(
            String,
            'motion_status',
            10
        )

        self.gripper_pub = self.create_publisher(
            String,
            'gripper_status',
            10
        )

        self.create_subscription(
            PickTargetArray,
            'pick_targets',
            self.on_targets,
            10
        )

        self.create_subscription(
            String,
            'motion_command',
            self.on_motion,
            10
        )

        self.create_subscription(
            String,
            'gripper_command',
            self.on_gripper,
            10
        )

    @staticmethod
    def publish(publisher, text):

        msg = String()
        msg.data = text

        publisher.publish(msg)

    def on_targets(self, msg):
        self.latest_targets = msg

    def get_best_target(self):

        if self.latest_targets is None:
            return None

        valid_targets = []

        for target in self.latest_targets.targets:

            if not target.detection_id:
                continue

            if not target.class_id:
                continue

            if not math.isfinite(target.confidence):
                continue

            if target.confidence < 0.70:
                continue

            valid_targets.append(target)

        if not valid_targets:
            return None

        return max(
            valid_targets,
            key=lambda t: t.confidence
        )

    def stop(self):

        self.sequence += 1

        if self.goal_handle is not None:

            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    def on_motion(self, msg):

        if msg.data == 'STOP':

            self.stop()
            return

        target = self.get_best_target()

        if msg.data == 'MOVE_TO_OBJECT':

            if target is None:

                self.publish(
                    self.motion_pub,
                    'FAILED: no target available'
                )

                return

            goal = MoveToPose.Goal()

            goal.mock_mode = True
            goal.detection_id = target.detection_id

            goal.target = copy.deepcopy(
                target.grasp_pose
            )

            self.send(
                self.motion,
                goal,
                self.motion_pub
            )

            return

        goal = MoveToPose.Goal()

        goal.mock_mode = True
        goal.detection_id = 'system'

        if msg.data == 'MOVE_TO_TARGET':

            goal.target.header.frame_id = (
                'mock_base_link'
            )

            goal.target.header.stamp = (
                self.get_clock().now().to_msg()
            )

            goal.target.pose.position.x = 0.30
            goal.target.pose.position.y = 0.20
            goal.target.pose.position.z = 0.10

            goal.target.pose.orientation.x = 1.0
            goal.target.pose.orientation.y = 0.0
            goal.target.pose.orientation.z = 0.0
            goal.target.pose.orientation.w = 0.0

        elif msg.data == 'RETURN_HOME':

            goal.target.header.frame_id = (
                'mock_base_link'
            )

            goal.target.header.stamp = (
                self.get_clock().now().to_msg()
            )

            goal.target.pose.position.x = 0.30
            goal.target.pose.position.y = 0.00
            goal.target.pose.position.z = 0.40

            goal.target.pose.orientation.x = 1.0
            goal.target.pose.orientation.y = 0.0
            goal.target.pose.orientation.z = 0.0
            goal.target.pose.orientation.w = 0.0

        else:

            self.publish(
                self.motion_pub,
                'FAILED: unknown motion command'
            )

            return

        self.send(
            self.motion,
            goal,
            self.motion_pub
        )

    def on_gripper(self, msg):

        if msg.data == 'STOP':

            self.stop()
            return

        goal = SetGripper.Goal()

        goal.mock_mode = True

        if msg.data == 'OPEN':

            goal.command = goal.OPEN

        elif msg.data == 'CLOSE':

            goal.command = goal.CLOSE

        else:

            self.publish(
                self.gripper_pub,
                'FAILED: unknown gripper command'
            )

            return

        self.send(
            self.gripper,
            goal,
            self.gripper_pub
        )

    def send(
            self,
            client,
            goal,
            publisher):

        if not client.server_is_ready():

            self.publish(
                publisher,
                'FAILED: action server unavailable'
            )

            return

        self.sequence += 1

        sequence = self.sequence

        future = client.send_goal_async(goal)

        future.add_done_callback(
            lambda future:
            self.on_accepted(
                future,
                sequence,
                publisher
            )
        )

    def on_accepted(
            self,
            future,
            sequence,
            publisher):

        try:

            handle = future.result()

            if sequence != self.sequence:

                if handle.accepted:
                    handle.cancel_goal_async()

                return

            if not handle.accepted:

                self.publish(
                    publisher,
                    'FAILED: action goal rejected'
                )

                return

            self.goal_handle = handle

            handle.get_result_async().add_done_callback(
                lambda future:
                self.on_result(
                    future,
                    sequence,
                    publisher
                )
            )

        except Exception as e:

            if sequence == self.sequence:

                self.publish(
                    publisher,
                    f'FAILED: {e}'
                )

    def on_result(
            self,
            future,
            sequence,
            publisher):

        if sequence != self.sequence:
            return

        self.goal_handle = None

        try:

            result = future.result()

            success = (
                result.status ==
                GoalStatus.STATUS_SUCCEEDED
                and
                result.result.success
                and
                result.result.error_code == 0
            )

            self.publish(
                publisher,
                'SUCCEEDED'
                if success
                else f'FAILED: {result.result.message}'
            )

        except Exception as e:

            self.publish(
                publisher,
                f'FAILED: {e}'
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


if __name__ == '__main__':
    main()
    