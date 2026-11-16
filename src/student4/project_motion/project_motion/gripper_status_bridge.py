import rclpy

from rclpy.node import Node

from std_msgs.msg import String


class GripperStatusBridge(Node):

    def __init__(self):

        super().__init__("gripper_status_bridge")

        self.publisher = self.create_publisher(
            String,
            "gripper_status",
            10
        )

    def publish_success(self):

        msg = String()

        msg.data = "SUCCEEDED"

        self.publisher.publish(msg)

    def publish_failed(self, reason):

        msg = String()

        msg.data = f"FAILED: {reason}"

        self.publisher.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = GripperStatusBridge()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()
