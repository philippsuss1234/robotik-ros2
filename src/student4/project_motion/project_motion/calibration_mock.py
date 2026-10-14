"""Fixed synthetic grasp pose; Student 4 must implement real calibration and TF."""
import rclpy
from rclpy.node import Node
from project_interfaces.msg import PickTarget, PickTargetArray
from vision_msgs.msg import Detection2DArray


class CalibrationMock(Node):
    def __init__(self):
        super().__init__('calibration_mock')
        self.publisher = self.create_publisher(PickTargetArray, 'pick_targets', 10)
        self.create_subscription(Detection2DArray, 'vision/detections', self.on_detections, 10)

    def on_detections(self, detections):
        if detections.header.frame_id != 'camera_mock_optical_frame':
            return
        message = PickTargetArray()
        message.header.stamp = detections.header.stamp
        message.header.frame_id = 'mock_base_link'
        message.is_mock = True
        for detection in detections.detections:
            if not detection.results:
                continue
            best = max(detection.results, key=lambda result: result.hypothesis.score)
            target = PickTarget()
            target.detection_id = detection.id
            target.class_id = best.hypothesis.class_id
            target.confidence = best.hypothesis.score
            target.grasp_pose.header = message.header
            target.grasp_pose.pose.position.x = 0.35
            target.grasp_pose.pose.position.z = 0.20
            target.grasp_pose.pose.orientation.w = 1.0
            message.targets.append(target)
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = CalibrationMock()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
