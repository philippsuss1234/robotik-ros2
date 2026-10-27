
import os
from pathlib import Path

import cv2
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from ultralytics import YOLO


class CubeDetectorNode(Node):
    def __init__(self):
        super().__init__("cube_detector")

        self.declare_parameter("model_path", "")
        self.declare_parameter("camera_index", 0)
        self.declare_parameter("confidence_threshold", 0.70)

        model_path = self.get_parameter("model_path").value
        camera_index = self.get_parameter("camera_index").value
        self.confidence_threshold = (
            self.get_parameter("confidence_threshold").value
        )

        if not model_path or not Path(model_path).is_file():
            raise FileNotFoundError(
                "YOLO-Modell nicht gefunden. "
                "Bitte den Parameter model_path korrekt setzen."
            )

        self.model = YOLO(model_path)
        self.camera = cv2.VideoCapture(camera_index)

        if not self.camera.isOpened():
            raise RuntimeError("Die Webcam konnte nicht geöffnet werden.")

        self.publisher = self.create_publisher(
            String, "detected_object", 10
        )
        self.timer = self.create_timer(0.1, self.process_frame)

        self.get_logger().info("Würfelerkennung gestartet.")

    def process_frame(self):
        success, frame = self.camera.read()
        if not success:
            self.get_logger().warning("Kein Kamerabild verfügbar.")
            return

        results = self.model.predict(
            source=frame,
            conf=self.confidence_threshold,
            verbose=False,
        )

        message = String()
        message.data = "NOT_FOUND"

        for result in results:
            if result.boxes is not None and len(result.boxes) > 0:
                best_index = int(result.boxes.conf.argmax().item())
                confidence = float(
                    result.boxes.conf[best_index].item()
                )
                message.data = (
                    f"FOUND;class=Cube;confidence={confidence:.3f}"
                )
                break

        self.publisher.publish(message)

        display = results[0].plot()
        cv2.imshow("Cube Detection", display)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            self.get_logger().info(
                "Zum Beenden bitte den Prozess im Terminal stoppen."
            )

    def destroy_node(self):
        if hasattr(self, "camera") and self.camera is not None:
            self.camera.release()
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = CubeDetectorNode()
        rclpy.spin(node)
    except (RuntimeError, FileNotFoundError) as error:
        print(f"Fehler: {error}")
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
