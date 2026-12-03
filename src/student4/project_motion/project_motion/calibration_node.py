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
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)

from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection2DArray

from project_motion.calibration import (
    calculate_affine_transform,
    detect_color_markers,
    image_to_bgr,
    transform_pixel,
    validate_rgb_colors,
)
from project_interfaces.msg import (
    PickTarget,
    PickTargetArray,
)

CALIBRATION_STATUS_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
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
        self.affine_transform = None
        self.calibration_requested = self.calibration_mode == "mock"
        self.calibration_status_text = ""
        self.marker_names = ("red", "green", "blue", "turquoise", "yellow")
        default_robot_points_mm = {
            "red": (-3.2, 631.0),
            "green": (170.9, 417.3),
            "blue": (76.3, 631.0),
            "turquoise": (115.21, 631.0),
            "yellow": (199.2, 631.0),
        }
        default_rgb_colors = {
            "red": (175, 75, 50),
            "green": (120, 150, 60),
            "blue": (65, 85, 150),
            "turquoise": (110, 190, 215),
            "yellow": (200, 200, 90),
        }
        self.robot_points = {}
        self.marker_rgb_colors = {}
        for name in self.marker_names:
            default_x_mm, default_y_mm = default_robot_points_mm[name]
            default_red, default_green, default_blue = default_rgb_colors[name]
            self.declare_parameter(f"marker_{name}_x_mm", default_x_mm)
            self.declare_parameter(f"marker_{name}_y_mm", default_y_mm)
            self.declare_parameter(f"marker_{name}_r", default_red)
            self.declare_parameter(f"marker_{name}_g", default_green)
            self.declare_parameter(f"marker_{name}_b", default_blue)
            point_mm = (
                float(self.get_parameter(f"marker_{name}_x_mm").value),
                float(self.get_parameter(f"marker_{name}_y_mm").value),
            )
            point = (
                point_mm[0] / 1000.0,
                point_mm[1] / 1000.0,
            )
            if not all(math.isfinite(value) for value in point):
                raise ValueError(f"Roboterkoordinaten der Markierung {name} müssen endlich sein.")
            self.robot_points[name] = point
            self.marker_rgb_colors[name] = (
                int(self.get_parameter(f"marker_{name}_r").value),
                int(self.get_parameter(f"marker_{name}_g").value),
                int(self.get_parameter(f"marker_{name}_b").value),
            )
        calculate_affine_transform(self.robot_points, self.robot_points)

        self.declare_parameter("marker_rgb_tolerance", 20)
        self.declare_parameter("marker_min_area_px", 25)
        self.marker_rgb_tolerance = int(
            self.get_parameter("marker_rgb_tolerance").value
        )
        self.marker_min_area_px = int(self.get_parameter("marker_min_area_px").value)
        if self.marker_min_area_px < 1:
            raise ValueError("marker_min_area_px muss positiv sein.")
        validate_rgb_colors(self.marker_rgb_colors, self.marker_rgb_tolerance)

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
        self.declare_parameter("workspace_x_min", -0.060)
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
        self.calibration_status_pub = self.create_publisher(
            String,
            "calibration_status",
            CALIBRATION_STATUS_QOS,
        )
        self.set_calibration_status(
            "Mock-Modus: Kalibrierung nicht erforderlich."
            if self.calibration_mode == "mock"
            else "Wartet auf Kalibrieranforderung."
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
            self.set_calibration_status(response.message)
            return response

        self.affine_transform = None
        self.calibration_requested = True
        response.success = True
        response.message = "Kalibrierung angefordert; warte auf alle fünf RGB-Farbmarkierungen."
        self.set_calibration_status("Kalibrierung läuft; suche fünf RGB-Farbmarkierungen.")
        self.get_logger().info("Neue Kamerakalibrierung angefordert.")
        return response

    def set_calibration_status(self, text):
        if self.calibration_status_text == text:
            return
        self.calibration_status_text = text
        message = String()
        message.data = text
        self.calibration_status_pub.publish(message)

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

        if self.affine_transform is not None:
            return

        try:
            frame = image_to_bgr(image)
            marker_centers = detect_color_markers(
                frame,
                self.marker_rgb_colors,
                self.marker_rgb_tolerance,
                self.marker_min_area_px,
            )
        except ValueError as error:
            self.set_calibration_status(f"Kalibrierbild ungültig: {error}")
            self.get_logger().warning(
                f"Kalibrierbild kann nicht verarbeitet werden: {error}",
                throttle_duration_sec=5,
            )
            return

        missing = [name for name in self.marker_names if name not in marker_centers]
        if missing:
            self.set_calibration_status(
                f"Kalibrierung läuft; RGB-Farbmarkierungen fehlen: {', '.join(missing)}."
            )
            self.get_logger().warning(
                f"Warte auf Kalibrierplatte; RGB-Markierungen fehlen: {', '.join(missing)}.",
                throttle_duration_sec=5,
            )
            return

        try:
            self.affine_transform = calculate_affine_transform(
                marker_centers,
                self.robot_points,
            )
        except ValueError as error:
            self.set_calibration_status(f"Kalibrierung fehlgeschlagen: {error}")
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
        fit_errors = []
        for name in self.marker_names:
            mapped = transform_pixel(
                self.affine_transform,
                *marker_centers[name],
            )
            expected = self.robot_points[name]
            error_mm = math.hypot(
                mapped[0] - expected[0],
                mapped[1] - expected[1],
            ) * 1000.0
            fit_errors.append(f"{name}={error_mm:.1f} mm")
        matrix_rows = "; ".join(
            "[" + ", ".join(f"{value:.8g}" for value in row) + "]"
            for row in self.affine_transform
        )
        self.get_logger().info(
            f"Fünfpunktkalibrierung erfolgreich (affin): {detected}; "
            f"Abbildung Pixel -> {self.get_parameter('robot_frame_id').value} "
            f"(x/y in Metern): [{matrix_rows}]; "
            f"Fit-Abweichung an den Referenzpunkten: {', '.join(fit_errors)}"
        )
        self.set_calibration_status(
            "Abgeschlossen (affin); Fit-Abweichung: " + ", ".join(fit_errors)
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
        if self.affine_transform is None:
            return None
        return transform_pixel(self.affine_transform, pixel_x, pixel_y)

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
        if (self.calibration_mode == "markers" and self.affine_transform is None):
            self.get_logger().warning(
                "PickTargets warten auf die automatische Fünfpunktkalibrierung.",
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
                x_min = self.get_parameter("workspace_x_min").value
                x_max = self.get_parameter("workspace_x_max").value
                y_min = self.get_parameter("workspace_y_min").value
                y_max = self.get_parameter("workspace_y_max").value
                z_min = self.get_parameter("workspace_z_min").value
                z_max = self.get_parameter("workspace_z_max").value
                self.get_logger().warning(
                    f"Objekt {detection.id}: berechnete Greifposition in "
                    f"{message.header.frame_id} "
                    f"(x={robot_x:.3f}, y={robot_y:.3f}, z={grasp_z:.3f}) m "
                    f"liegt außerhalb des Arbeitsraums "
                    f"(x: {x_min:.3f} < x < {x_max:.3f}, "
                    f"y: {y_min:.3f} < y < {y_max:.3f}, "
                    f"z: {z_min:.3f} < z < {z_max:.3f} m)."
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
