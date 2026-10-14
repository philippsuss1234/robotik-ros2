"""Student 2 integration example. This publishes known synthetic detections, not AI inference."""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


class VisionMock(Node):
    def __init__(self):
        super().__init__('vision_mock')
        self.publisher = self.create_publisher(Detection2DArray, 'vision/detections', 10)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data)

    def on_image(self, image):
        if image.header.frame_id != 'camera_mock_optical_frame':
            return
        detection = Detection2D()
        detection.header = image.header
        detection.id = 'demo_object_1'
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = 'demo_object'
        hypothesis.hypothesis.score = 0.99
        detection.results = [hypothesis]
        detection.bbox.center.position.x = 320.0
        detection.bbox.center.position.y = 240.0
        detection.bbox.size_x, detection.bbox.size_y = 80.0, 60.0
        message = Detection2DArray()
        message.header = image.header
        message.detections = [detection]
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = VisionMock()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
