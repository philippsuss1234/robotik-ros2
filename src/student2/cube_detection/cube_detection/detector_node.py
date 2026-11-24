"""YOLO camera/image source with ROS outputs; contains no robot connection."""
import math
from pathlib import Path

import cv2
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Header
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


class CubeDetectorNode(Node):
    def __init__(self):
        super().__init__("cube_detector")
        self.camera = None
        self.show_image = False
        try:
            self.configure()
        except Exception:
            self.destroy_node()
            raise

    def configure(self):
        default_model = str(Path(get_package_share_directory("cube_detection")) /
                            "models" / "cube_detector_best.pt")
        defaults = {
            "model_path": default_model, "camera_index": 0, "image_path": "",
            "confidence_threshold": 0.70, "show_image": False,
            "frame_period": 0.2, "device": "cpu",
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        value = lambda name: self.get_parameter(name).value
        model_path = Path(value("model_path")).expanduser()
        image_path = value("image_path")
        self.confidence_threshold = float(value("confidence_threshold"))
        self.show_image = value("show_image")
        self.device = value("device")
        period = float(value("frame_period"))
        if not math.isfinite(period) or period <= 0:
            raise ValueError("frame_period muss endlich und größer als 0 sein.")
        if not math.isfinite(self.confidence_threshold) or not 0 < self.confidence_threshold <= 1:
            raise ValueError("confidence_threshold muss zwischen 0 (exklusiv) und 1 liegen.")
        if not model_path.is_file():
            raise FileNotFoundError(f"YOLO-Modell nicht gefunden: {model_path}")
        self.static_frame = None
        if image_path:
            self.static_frame = cv2.imread(str(Path(image_path).expanduser()))
            if self.static_frame is None:
                raise ValueError(f"Bilddatei nicht lesbar: {image_path}")
        # Imported only for the actual detector; the ROS-only integration needs no YOLO.
        from ultralytics import YOLO
        self.model = YOLO(str(model_path))
        if self.static_frame is None:
            self.camera = cv2.VideoCapture(value("camera_index"))
            if not self.camera.isOpened():
                raise RuntimeError("Die Webcam konnte nicht geöffnet werden.")
        self.detections_pub = self.create_publisher(Detection2DArray, "vision/detections", 10)
        self.image_pub = self.create_publisher(Image, "camera/image_raw", qos_profile_sensor_data)
        self.vision_ready_pub = self.create_publisher(Bool, "vision_ready", 10)
        self.vision_ready = True
        self.create_timer(0.5, self.publish_vision_ready)
        self.frame_number = 0
        self.create_timer(period, self.process_frame)
        source = "wiederholte Bilddatei" if self.static_frame is not None else "USB-Kamera"
        self.get_logger().info(f"Würfelerkennung bereit: {source}; Bewegung ist hier nicht angebunden.")

    def set_vision_ready(self, ready):
        if self.vision_ready != ready:
            self.vision_ready = ready
            message = "Würfelerkennung bereit." if ready else "Würfelerkennung nicht bereit."
            (self.get_logger().info if ready else self.get_logger().error)(message)

    def publish_vision_ready(self):
        status = Bool()
        status.data = self.vision_ready
        self.vision_ready_pub.publish(status)

    def publish_results(self, results, header):
        array = Detection2DArray()
        array.header = header
        for result in results:
            if result.boxes is None:
                continue
            for box in result.boxes:
                confidence = float(box.conf[0].item())
                x1, y1, x2, y2 = [float(v) for v in box.xyxy[0].tolist()]
                if (not all(math.isfinite(v) for v in (confidence, x1, y1, x2, y2))
                        or not self.confidence_threshold <= confidence <= 1
                        or x2 <= x1 or y2 <= y1):
                    continue
                class_id = str(result.names[int(box.cls[0].item())])
                if not class_id or any(c in class_id for c in ";\r\n"):
                    continue
                detection = Detection2D()
                detection.header = header
                detection.id = f"frame_{self.frame_number}_object_{len(array.detections)}"
                detection.bbox.center.position.x = (x1 + x2) / 2
                detection.bbox.center.position.y = (y1 + y2) / 2
                detection.bbox.size_x = x2 - x1
                detection.bbox.size_y = y2 - y1
                hypothesis = ObjectHypothesisWithPose()
                hypothesis.hypothesis.class_id = class_id
                hypothesis.hypothesis.score = confidence
                detection.results.append(hypothesis)
                array.detections.append(detection)
        self.detections_pub.publish(array)

    def process_frame(self):
        if self.static_frame is not None:
            frame = self.static_frame.copy()
        else:
            success, frame = self.camera.read()
            if not success:
                self.set_vision_ready(False)
                self.get_logger().warning("Kein Kamerabild verfügbar.", throttle_duration_sec=5)
                header = Header(stamp=self.get_clock().now().to_msg(),
                                frame_id="camera_optical_frame")
                self.publish_results([], header)
                return
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id="camera_optical_frame")
        self.frame_number += 1
        image = Image(header=header, height=frame.shape[0], width=frame.shape[1],
                      encoding="bgr8", is_bigendian=0, step=frame.shape[1] * 3,
                      data=frame.tobytes())
        self.image_pub.publish(image)
        try:
            results = self.model.predict(source=frame, conf=self.confidence_threshold,
                                         verbose=False, device=self.device)
            self.publish_results(results, header)
            self.set_vision_ready(True)
        except Exception as error:
            self.set_vision_ready(False)
            self.get_logger().error(f"Erkennung fehlgeschlagen: {error}", throttle_duration_sec=5)
            self.publish_results([], header)
            return
        if self.show_image:
            cv2.imshow("Cube Detection", results[0].plot())
            if cv2.waitKey(1) & 0xFF == ord("q"):
                raise KeyboardInterrupt

    def destroy_node(self):
        if self.camera is not None:
            self.camera.release()
        if self.show_image:
            cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    exit_code = 0
    try:
        node = CubeDetectorNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as error:
        print(f"Erkennung konnte nicht gestartet werden: {error}", flush=True)
        exit_code = 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if exit_code:
        raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
