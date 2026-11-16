#!/usr/bin/env python3

"""
Verarbeitet erkannte Objekte aus vision/detections.

Ablauf:

1. Mittelpunkt der Bounding Box bestimmen
2. Pixelkoordinaten in Roboterkoordinaten umrechnen
3. Sicherheitsprüfung durchführen
4. MoveToPose Action senden

Der Code arbeitet mit den bereits vorhandenen Interfaces
im Projekt.
"""

import rclpy

from rclpy.node import Node

from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped

from vision_msgs.msg import Detection2DArray

from project_interfaces.action import MoveToPose


class RobotMotionNode(Node):

    def __init__(self):

        super().__init__("robot_motion_node")

        #
        # ==========================
        # Kalibrierparameter
        # ==========================
        #
        # Diese Werte kommen später aus
        # deiner echten Kamerakalibrierung.
        #

        self.declare_parameter("camera_origin_x", 0.400)
        self.declare_parameter("camera_origin_y", 0.000)

        #
        # Meter pro Pixel
        #
        self.declare_parameter("pixel_scale_x", 0.0005)
        self.declare_parameter("pixel_scale_y", 0.0005)

        #
        # Bildmitte
        #
        self.declare_parameter("image_center_x", 640.0)
        self.declare_parameter("image_center_y", 360.0)

        #
        # Greifhöhe
        #
        self.declare_parameter("pick_height", 0.02)

        #
        # Arbeitsraumgrenzen
        #
        self.declare_parameter("x_min", 0.20)
        self.declare_parameter("x_max", 0.60)

        self.declare_parameter("y_min", -0.30)
        self.declare_parameter("y_max", 0.30)

        self.declare_parameter("z_min", 0.00)
        self.declare_parameter("z_max", 0.25)

        #
        # Subscriber auf den Detector
        #
        self.subscription = self.create_subscription(
            Detection2DArray,
            "vision/detections",
            self.detection_callback,
            10
        )

        #
        # Action Client für die Bewegung
        #
        self.move_client = ActionClient(
            self,
            MoveToPose,
            "motion/move_to_pose"
        )

        self.get_logger().info(
            "Robot Motion Node gestartet."
        )

    # ======================================================
    # Hauptfunktion
    # ======================================================

    def detection_callback(self, msg):

        #
        # Keine Objekte erkannt
        #
        if len(msg.detections) == 0:
            return

        #
        # Erstes Objekt verwenden
        #
        detection = msg.detections[0]

        #
        # Pixelkoordinaten bestimmen
        #
        pixel_x = detection.bbox.center.position.x
        pixel_y = detection.bbox.center.position.y

        #
        # Transformation durchführen
        #
        robot_x, robot_y = self.pixel_to_robot(
            pixel_x,
            pixel_y
        )

        #
        # Zielhöhe
        #
        robot_z = self.get_parameter(
            "pick_height"
        ).value

        #
        # Sicherheitsprüfung
        #
        if not self.is_safe_position(
                robot_x,
                robot_y,
                robot_z):
            self.get_logger().warning(
                "Zielposition liegt außerhalb "
                "des erlaubten Arbeitsbereichs."
            )
            return

        #
        # Pose erzeugen
        #
        target_pose = self.create_target_pose(
            robot_x,
            robot_y,
            robot_z
        )

        #
        # Bewegung starten
        #
        self.send_move_goal(
            target_pose,
            detection.id
        )

    # ======================================================
    # Pixel → Roboter
    # ======================================================

    def pixel_to_robot(
            self,
            pixel_x,
            pixel_y):

        """
        Wandelt Bildkoordinaten in
        Roboterkoordinaten um.

        ACHTUNG:

        Aktuell einfache lineare
        Transformation.

        Später durch Homographie
        ersetzen.
        """

        center_x = self.get_parameter(
            "image_center_x"
        ).value

        center_y = self.get_parameter(
            "image_center_y"
        ).value

        scale_x = self.get_parameter(
            "pixel_scale_x"
        ).value

        scale_y = self.get_parameter(
            "pixel_scale_y"
        ).value

        origin_x = self.get_parameter(
            "camera_origin_x"
        ).value

        origin_y = self.get_parameter(
            "camera_origin_y"
        ).value

        #
        # Pixeloffset zur Bildmitte
        #
        delta_x = pixel_x - center_x
        delta_y = pixel_y - center_y

        #
        # Pixel → Meter
        #
        robot_x = origin_x + delta_x * scale_x
        robot_y = origin_y + delta_y * scale_y

        return robot_x, robot_y

    # ======================================================
    # Sicherheitsprüfung
    # ======================================================

    def is_safe_position(
            self,
            x,
            y,
            z):

        x_min = self.get_parameter(
            "x_min"
        ).value

        x_max = self.get_parameter(
            "x_max"
        ).value

        y_min = self.get_parameter(
            "y_min"
        ).value

        y_max = self.get_parameter(
            "y_max"
        ).value

        z_min = self.get_parameter(
            "z_min"
        ).value

        z_max = self.get_parameter(
            "z_max"
        ).value

        #
        # Arbeitsraum prüfen
        #
        if x < x_min or x > x_max:
            return False

        if y < y_min or y > y_max:
            return False

        if z < z_min or z > z_max:
            return False

        return True

    # ======================================================
    # Pose erstellen
    # ======================================================

    def create_target_pose(
            self,
            x,
            y,
            z):

        pose = PoseStamped()

        #
        # Muss zur Mock-Schnittstelle passen
        #
        pose.header.frame_id = "mock_base_link"

        pose.header.stamp = (
            self.get_clock().now().to_msg()
        )

        #
        # Position
        #
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z

        #
        # Greifer senkrecht nach unten
        #
        pose.pose.orientation.x = 1.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = 0.0
        pose.pose.orientation.w = 0.0

        return pose

    # ======================================================
    # Action senden
    # ======================================================

    def send_move_goal(
            self,
            pose,
            detection_id):

        #
        # Warten bis Server verfügbar
        #
        if not self.move_client.wait_for_server(
                timeout_sec=2.0):

            self.get_logger().error(
                "MoveToPose Server nicht verfügbar."
            )

            return

        goal = MoveToPose.Goal()

        goal.target = pose

        goal.detection_id = detection_id

        #
        # Geschwindigkeit 20 %
        #
        goal.velocity_scaling = 0.2

        #
        # Muss beim Mock TRUE sein
        #
        goal.mock_mode = True

        self.get_logger().info(
            f"Fahre zu Objekt {detection_id}"
        )

        self.move_client.send_goal_async(goal)


def main(args=None):

    rclpy.init(args=args)

    node = RobotMotionNode()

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
