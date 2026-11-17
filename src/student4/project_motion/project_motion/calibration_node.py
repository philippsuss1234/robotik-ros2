"""
Kalibrierungs- und Transformationsnode.

AUFGABEN:

1. Empfängt erkannte Objekte von vision/detections
2. Liest die Pixelposition des Objektes aus
3. Transformiert Pixelkoordinaten in Roboterkoordinaten
4. Führt Sicherheitsprüfungen durch
5. Erstellt PickTargets für die weitere Verarbeitung

Dieser Node ersetzt calibration_mock.py.
"""

import rclpy

from rclpy.node import Node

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

        # Mittelpunkt des Kamerabildes
        self.declare_parameter("image_center_x", 320.0)
        self.declare_parameter("image_center_y", 240.0)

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

        self.get_logger().info(
            "Calibration Node gestartet."
        )

    # ======================================================
    # Pixel -> Roboterkoordinaten
    # ======================================================

    def pixel_to_robot(self, pixel_x, pixel_y):

        image_center_x = self.get_parameter(
            "image_center_x").value

        image_center_y = self.get_parameter(
            "image_center_y").value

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
