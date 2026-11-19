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

from sensor_msgs.msg import Image
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2DArray

from project_motion.calibration import (
    calculate_homography,
    detect_color_markers,
    image_to_bgr,
    transform_pixel,
)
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

        self.declare_parameter("calibration_mode", "markers")
        self.calibration_mode = self.get_parameter("calibration_mode").value
        if self.calibration_mode not in ("markers", "mock"):
            raise ValueError("calibration_mode muss 'markers' oder 'mock' sein.")

        self.image_size = None
        self.image_center = None
        self.homography = None
        self.calibration_requested = self.calibration_mode == "mock"
        self.marker_names = ("green", "pink", "red", "lila")
        default_robot_points = {
            "green": (-0.03969, 0.62510),
            "pink": (0.10741, 0.52075),
            "red": (-0.03770, 0.41643),
            "lila": (0.25618, 0.41778),
        }
        self.robot_points = {}
        default_hues = {"green": 60, "pink": 165, "red": 0, "lila": 130}
        self.marker_hues = {}
        for name in self.marker_names:
            default_x, default_y = default_robot_points[name]
            self.declare_parameter(f"marker_{name}_x", default_x)
            self.declare_parameter(f"marker_{name}_y", default_y)
            self.declare_parameter(f"marker_{name}_hue", default_hues[name])
            point = (
                float(self.get_parameter(f"marker_{name}_x").value),
                float(self.get_parameter(f"marker_{name}_y").value),
            )
            hue = int(self.get_parameter(f"marker_{name}_hue").value)
            if not all(math.isfinite(value) for value in point):
                raise ValueError(f"Roboterkoordinaten der Markierung {name} müssen endlich sein.")
            if not 0 <= hue <= 179:
                raise ValueError(f"HSV-Farbton der Markierung {name} muss zwischen 0 und 179 liegen.")
            self.robot_points[name] = point
            self.marker_hues[name] = hue
        calculate_homography(self.robot_points, self.robot_points)

        self.declare_parameter("marker_hue_tolerance", 6)
        self.declare_parameter("marker_min_saturation", 70)
        self.declare_parameter("marker_min_value", 40)
        self.declare_parameter("marker_min_area_px", 25)
        self.marker_hue_tolerance = int(self.get_parameter("marker_hue_tolerance").value)
        self.marker_min_saturation = int(self.get_parameter("marker_min_saturation").value)
        self.marker_min_value = int(self.get_parameter("marker_min_value").value)
        self.marker_min_area_px = int(self.get_parameter("marker_min_area_px").value)
        if not 0 <= self.marker_hue_tolerance <= 90:
            raise ValueError("marker_hue_tolerance muss zwischen 0 und 90 liegen.")
        if not 0 <= self.marker_min_saturation <= 255:
            raise ValueError("marker_min_saturation muss zwischen 0 und 255 liegen.")
        if not 0 <= self.marker_min_value <= 255:
            raise ValueError("marker_min_value muss zwischen 0 und 255 liegen.")
        if self.marker_min_area_px < 1:
            raise ValueError("marker_min_area_px muss positiv sein.")
        for index, name in enumerate(self.marker_names):
            for other_name in self.marker_names[index + 1:]:
                hue_distance = abs(self.marker_hues[name] - self.marker_hues[other_name])
                hue_distance = min(hue_distance, 180 - hue_distance)
                if hue_distance <= 2 * self.marker_hue_tolerance:
                    raise ValueError(
                        f"HSV-Farbbereiche für {name} und {other_name} überschneiden sich."
                    )

        # Kameraposition im Robotersystem
        self.declare_parameter("camera_origin_x", 0.40)
        self.declare_parameter("camera_origin_y", 0.00)

        # Skalierung Pixel -> Meter
        self.declare_parameter("pixel_scale_x", 0.0005)
        self.declare_parameter("pixel_scale_y", 0.0005)

        # Z-Koordinate der Arbeitsfläche und Greifabstand darüber, in Metern
        self.declare_parameter("work_surface_z", -0.095)
        self.declare_parameter("grasp_height", 0.02)
        work_surface_z = float(self.get_parameter("work_surface_z").value)
        grasp_height = float(self.get_parameter("grasp_height").value)
        if not math.isfinite(work_surface_z) or not math.isfinite(grasp_height):
            raise ValueError("work_surface_z und grasp_height müssen endlich sein.")

        # Arbeitsraumgrenzen
        self.declare_parameter("workspace_x_min", -0.040)
        self.declare_parameter("workspace_x_max", 0.265)
        self.declare_parameter("workspace_y_min", 0.200)
        self.declare_parameter("workspace_y_max", 0.660)
        self.declare_parameter("workspace_z_min", -0.095)
        self.declare_parameter("workspace_z_max", 0.200)
        self.declare_parameter("robot_frame_id", "mock_base_link")
        if not self.get_parameter("robot_frame_id").value:
            raise ValueError("robot_frame_id darf nicht leer sein.")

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
        self.calibration_service = self.create_service(
            Trigger,
            "calibrate_camera",
            self.on_calibrate_camera,
        )

        self.create_subscription(
            Image,
            "camera/image_raw",
            self.on_image,
            qos_profile_sensor_data
        )

        self.get_logger().info(f"Kalibrier-Node gestartet (Modus: {self.calibration_mode}).")

    def on_calibrate_camera(self, request, response):
        del request
        if self.calibration_mode == "mock":
            response.success = True
            response.message = "Mock-Modus: keine Kamerakalibrierung erforderlich."
            return response

        self.homography = None
        self.calibration_requested = True
        response.success = True
        response.message = "Kalibrierung angefordert; warte auf alle vier Farbmarkierungen."
        self.get_logger().info("Neue Kamerakalibrierung angefordert.")
        return response

    # ======================================================
    # Pixel -> Roboterkoordinaten
    # ======================================================

    def on_image(self, image: Image):
        if image.width <= 0 or image.height <= 0:
            return
        self.image_size = (image.width, image.height)
        if self.calibration_mode == "mock":
            self.update_image_center()
            return

        if not self.calibration_requested:
            return

        if self.homography is not None:
            return

        try:
            frame = image_to_bgr(image)
            marker_centers = detect_color_markers(
                frame,
                self.marker_hues,
                self.marker_hue_tolerance,
                self.marker_min_saturation,
                self.marker_min_value,
                self.marker_min_area_px,
            )
        except ValueError as error:
            self.get_logger().warning(
                f"Kalibrierbild kann nicht verarbeitet werden: {error}",
                throttle_duration_sec=5,
            )
            return

        missing = [name for name in self.marker_names if name not in marker_centers]
        if missing:
            self.get_logger().warning(
                f"Warte auf Kalibrierplatte; Markierungen fehlen: {', '.join(missing)}.",
                throttle_duration_sec=5,
            )
            return

        try:
            self.homography = calculate_homography(marker_centers, self.robot_points)
        except ValueError as error:
            self.get_logger().warning(
                f"Kalibrierung noch nicht möglich: {error}",
                throttle_duration_sec=5,
            )
            return

        self.calibration_requested = False
        detected = ", ".join(
            f"{name}=({marker_centers[name][0]:.1f}, {marker_centers[name][1]:.1f}) px"
            for name in self.marker_names
        )
        matrix_rows = "; ".join(
            "[" + ", ".join(f"{value:.8g}" for value in row) + "]"
            for row in self.homography
        )
        self.get_logger().info(
            f"Vierpunktkalibrierung erfolgreich: {detected}; "
            f"Homographie Pixel -> {self.get_parameter('robot_frame_id').value} "
            f"(x/y in Metern): [{matrix_rows}]"
        )

    def update_image_center(self):
        if self.image_size is not None:
            width, height = self.image_size
            self.image_center = (width / 2.0, height / 2.0)

    def pixel_to_robot(self, pixel_x, pixel_y):
        if self.calibration_mode == "mock":
            image_center_x, image_center_y = self.image_center
            delta_x = pixel_x - image_center_x
            delta_y = pixel_y - image_center_y
            robot_x = (
                self.get_parameter("camera_origin_x").value
                + delta_x * self.get_parameter("pixel_scale_x").value
            )
            robot_y = (
                self.get_parameter("camera_origin_y").value
                + delta_y * self.get_parameter("pixel_scale_y").value
            )
            return robot_x, robot_y
        if self.homography is None:
            return None
        return transform_pixel(self.homography, pixel_x, pixel_y)

    # ======================================================
    # Sicherheitsprüfung
    # ======================================================

    def inside_workspace(self, x, y, z):

        x_min = self.get_parameter(
            "workspace_x_min").value

        x_max = self.get_parameter(
            "workspace_x_max").value

        y_min = self.get_parameter(
            "workspace_y_min").value

        y_max = self.get_parameter(
            "workspace_y_max").value
        z_min = self.get_parameter(
            "workspace_z_min").value
        z_max = self.get_parameter(
            "workspace_z_max").value

        return (
            all(math.isfinite(value) for value in (x, y, z))
            and x_min < x < x_max
            and y_min < y < y_max
            and z_min < z < z_max
        )

    # ======================================================
    # Erkennung verarbeiten
    # ======================================================

    def on_detections(self, detections):
        if (self.calibration_mode == "markers" and self.homography is None):
            self.get_logger().warning(
                "PickTargets warten auf die automatische Vierpunktkalibrierung.",
                throttle_duration_sec=5,
            )
            return
        if self.calibration_mode == "mock" and self.image_center is None:
            self.get_logger().warning(
                "Keine Bildgröße für die Mock-Koordinatenumrechnung verfügbar."
            )
            return

        message = PickTargetArray()

        message.header.stamp = detections.header.stamp
        message.header.frame_id = self.get_parameter("robot_frame_id").value

        #
        # NICHT auf echter Hardware verwendbar
        #
        message.is_mock = self.calibration_mode == "mock"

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

            robot_position = self.pixel_to_robot(
                pixel_x,
                pixel_y
            )
            if robot_position is None:
                self.get_logger().warning(
                    f"Objekt {detection.id} konnte nicht in Roboterkoordinaten umgerechnet werden."
                )
                continue
            robot_x, robot_y = robot_position

            # ----------------------------------
            # Sicherheitsprüfung
            # ----------------------------------

            grasp_z = (
                self.get_parameter("work_surface_z").value
                + self.get_parameter("grasp_height").value
            )
            if not self.inside_workspace(robot_x, robot_y, grasp_z):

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
                message.header.frame_id
            )

            # Position

            target.grasp_pose.pose.position.x = (
                robot_x
            )

            target.grasp_pose.pose.position.y = (
                robot_y
            )

            target.grasp_pose.pose.position.z = grasp_z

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
