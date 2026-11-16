import rclpy

from rclpy.node import Node

from rclpy.action import ActionClient

from project_interfaces.action import SetGripper


class SetGripperClient(Node):

    def __init__(self):

        super().__init__("set_gripper_client")

        self.client = ActionClient(
            self,
            SetGripper,
            "gripper/set_state"
        )

    def open(self):

        goal = SetGripper.Goal()

        goal.command = SetGripper.Goal.OPEN

        goal.mock_mode = True

        self.client.wait_for_server()

        self.client.send_goal_async(goal)

    def close(self):

        goal = SetGripper.Goal()

        goal.command = SetGripper.Goal.CLOSE

        goal.mock_mode = True

        self.client.wait_for_server()

        self.client.send_goal_async(goal)


def main(args=None):

    rclpy.init(args=args)

    node = SetGripperClient()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()
