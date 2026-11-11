import rclpy

from rclpy.node import Node

from rclpy.action import ActionClient

from project_interfaces.action import MoveToPose


class MoveToPoseClient(Node):

    def __init__(self):

        super().__init__("move_to_pose_client")

        self.client = ActionClient(
            self,
            MoveToPose,
            "motion/move_to_pose"
        )

    def send_goal(self, pose, detection_id):

        goal = MoveToPose.Goal()

        goal.target = pose

        goal.detection_id = detection_id

        goal.velocity_scaling = 0.2

        goal.mock_mode = True

        self.client.wait_for_server()

        self.client.send_goal_async(goal)


def main(args=None):

    rclpy.init(args=args)

    node = MoveToPoseClient()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()
