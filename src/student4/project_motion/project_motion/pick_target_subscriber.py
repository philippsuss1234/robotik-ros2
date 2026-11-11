import rclpy

from rclpy.node import Node

from project_interfaces.msg import PickTargetArray


class PickTargetSubscriber(Node):

    def __init__(self):

        super().__init__("pick_target_subscriber")

        self.create_subscription(
            PickTargetArray,
            "pick_targets",
            self.callback,
            10
        )

    def callback(self, msg):

        self.get_logger().info(
            f"Empfangen: {len(msg.targets)} PickTargets"
        )

        for target in msg.targets:

            self.get_logger().info(
                f"{target.detection_id}"
            )


def main(args=None):

    rclpy.init(args=args)

    node = PickTargetSubscriber()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()
