"""Synthetic RGB camera; replace with the actual camera driver for hardware."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


class CameraMock(Node):
    def __init__(self):
        super().__init__('camera_mock')
        self.image_pub = self.create_publisher(Image, 'camera/image_raw', qos_profile_sensor_data)
        self.info_pub = self.create_publisher(
            CameraInfo, 'camera/camera_info',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.5, self.publish)
        self.pixels = bytearray(640 * 480 * 3)
        for row in range(210, 270):
            start = (row * 640 + 280) * 3
            self.pixels[start:start + 80 * 3] = bytes([0, 180, 255]) * 80

    def publish(self):
        image = Image()
        image.header.stamp = self.get_clock().now().to_msg()
        image.header.frame_id = 'camera_mock_optical_frame'
        image.height, image.width = 480, 640
        image.encoding, image.step = 'rgb8', 640 * 3
        image.data = bytes(self.pixels)
        info = CameraInfo()
        info.header = image.header
        info.height, info.width = image.height, image.width
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5
        info.k = [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [500.0, 0.0, 320.0, 0.0, 0.0, 500.0, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.info_pub.publish(info)
        self.image_pub.publish(image)


def main(args=None):
    rclpy.init(args=args)
    node = CameraMock()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
