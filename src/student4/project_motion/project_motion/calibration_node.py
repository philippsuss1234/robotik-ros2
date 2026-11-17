"""
Kalibrierungs- und Transformationsnode.

AUFGABEN:

1. Empfängt erkannte Objekte von vision/detections
2. Liest die Pixelposition des Objektes aus
3. Transformiert Pixelkoordinaten in Roboterkoordinaten
4. Führt Sicherheitsprüfungen durch
5. Erstellt PickTargets für die weitere Verarbeitung
"""

import math

import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import Detection2DArray

from project_interfaces.msg import (
    PickTarget,
    PickTargetArray,
)


class CalibrationNode(Node):

    def __init__(self):

        super().__init__("calibration_node")

        # --------------------------------------------------
        # Kalibrierparameter
        # --------------------------------------------------

        self.image_size = None
        self.camera_info = None
        self.image_center = None

        # Kameraposition im Robotersystem
        self.declare_parameter("camera_origin_x", 0.40)
        self.declare_parameter("camera_origin_y", 0.00)

        # Skalierung Pixel -> Meter
        self.declare_parameter("pixel_scale_x", 0.0005)
        self.declare_parameter("pixel_scale_y", 0.0005)

        # Greifhöhe über Tisch
        self.declare_parameter("grasp_height", 0.02)

        # Arbeitsraumgrenzen
        self.declare_parameter("workspace_x_min", 0.20)
        self.declare_parameter("workspace_x_max", 0.60)

        self.declare_parameter("workspace_y_min", -0.30)
        self.declare_parameter("workspace_y_max", 0.30)

        # Publisher
        self.publisher = self.create_publisher(
            PickTargetArray,
            "pick_targets",
            10
        )

        # Subscriber
        self.subscription = self.create_subscription(
            Detection2DArray,
            "vision/detections",
            self.on_detections,
            10
        )

        self.create_subscription(
            Image,
            "camera/image_raw",
            self.on_image,
            qos_profile_sensor_data
        )

        self.create_subscription(
            CameraInfo,
            "camera/camera_info",
            self.on_camera_info,
            10
        )

        self.get_logger().info(
            "Calibration Node gestartet."
        )

    # ======================================================
    # Pixel -> Roboterkoordinaten
    # ======================================================

    def on_image(self, image: Image):
        if image.width <= 0 or image.height <= 0:
            return
        self.image_size = (image.width, image.height)
        self.update_image_center()

    def on_camera_info(self, info: CameraInfo):
        valid = (
            info.width > 0
            and info.height > 0
            and len(info.k) == 9
            and all(math.isfinite(info.k[index]) for index in (0, 2, 4, 5))
            and info.k[0] > 0
            and info.k[4] > 0
            and 0 <= info.k[2] <= info.width
            and 0 <= info.k[5] <= info.height
        )
        if not valid:
            self.camera_info = None
            self.update_image_center()
            self.get_logger().warning("Ungültige CameraInfo; verwende Bildmitte.")
            return

        self.camera_info = (info.width, info.height, info.k[2], info.k[5])
        self.update_image_center()

    def update_image_center(self):
        if self.image_size is not None:
            width, height = self.image_size
            if self.camera_info is not None:
                info_width, info_height, center_x, center_y = self.camera_info
                if (info_width, info_height) == self.image_size:
                    self.image_center = (center_x, center_y)
                    return
            self.image_center = (width / 2.0, height / 2.0)
        elif self.camera_info is not None:
            _, _, center_x, center_y = self.camera_info
            self.image_center = (center_x, center_y)

    def pixel_to_robot(self, pixel_x, pixel_y):

        image_center_x, image_center_y = self.image_center

        camera_origin_x = self.get_parameter(
            "camera_origin_x").value

        camera_origin_y = self.get_parameter(
            "camera_origin_y").value

        pixel_scale_x = self.get_parameter(
            "pixel_scale_x").value

        pixel_scale_y = self.get_parameter(
            "pixel_scale_y").value

        # Abstand von Bildmitte berechnen
        delta_x = pixel_x - image_center_x
        delta_y = pixel_y - image_center_y

        # Pixel -> Meter
        robot_x = (
            camera_origin_x +
            delta_x * pixel_scale_x
        )

        robot_y = (
            camera_origin_y +
            delta_y * pixel_scale_y
        )

        return robot_x, robot_y

    # ======================================================
    # Sicherheitsprüfung
    # ======================================================

    def inside_workspace(self, x, y):

        x_min = self.get_parameter(
            "workspace_x_min").value

        x_max = self.get_parameter(
            "workspace_x_max").value

        y_min = self.get_parameter(
            "workspace_y_min").value

        y_max = self.get_parameter(
            "workspace_y_max").value

        if x < x_min:
            return False

        if x > x_max:
            return False

        if y < y_min:
            return False

        if y > y_max:
            return False

        return True

    # ======================================================
    # Erkennung verarbeiten
    # ======================================================

    def on_detections(self, detections):
        if self.image_center is None:
            self.get_logger().warning(
                "Keine Bildgröße oder CameraInfo für die Koordinatenumrechnung verfügbar."
            )
            return

        message = PickTargetArray()

        message.header.stamp = detections.header.stamp
        message.header.frame_id = "mock_base_link"

        #
        # NICHT auf echter Hardware verwendbar
        #
        message.is_mock = True

        for detection in detections.detections:

            if not detection.results:
                continue

            best = max(
                detection.results,
                key=lambda result:
                result.hypothesis.score
            )

            # ----------------------------------
            # Pixelkoordinaten aus YOLO
            # ----------------------------------

            pixel_x = (
                detection.bbox.center.position.x
            )

            pixel_y = (
                detection.bbox.center.position.y
            )

            # ----------------------------------
            # Transformation
            # ----------------------------------

            robot_x, robot_y = self.pixel_to_robot(
                pixel_x,
                pixel_y
            )

            # ----------------------------------
            # Sicherheitsprüfung
            # ----------------------------------

            if not self.inside_workspace(
                    robot_x,
                    robot_y):

                self.get_logger().warning(
                    f"Objekt {detection.id} "
                    f"liegt außerhalb des "
                    f"Arbeitsraums."
                )

                continue

            # ----------------------------------
            # PickTarget erzeugen
            # ----------------------------------

            target = PickTarget()

            target.detection_id = detection.id

            target.class_id = (
                best.hypothesis.class_id
            )

            target.confidence = (
                best.hypothesis.score
            )

            target.grasp_pose.header.stamp = (
                detections.header.stamp
            )

            target.grasp_pose.header.frame_id = (
                "mock_base_link"
            )

            # Position

            target.grasp_pose.pose.position.x = (
                robot_x
            )

            target.grasp_pose.pose.position.y = (
                robot_y
            )

            target.grasp_pose.pose.position.z = (
                self.get_parameter(
                    "grasp_height"
                ).value
            )

            # TCP nach unten

            target.grasp_pose.pose.orientation.x = 1.0
            target.grasp_pose.pose.orientation.y = 0.0
            target.grasp_pose.pose.orientation.z = 0.0
            target.grasp_pose.pose.orientation.w = 0.0

            message.targets.append(target)

        self.publisher.publish(message)


def main(args=None):

    rclpy.init(args=args)

    node = CalibrationNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
