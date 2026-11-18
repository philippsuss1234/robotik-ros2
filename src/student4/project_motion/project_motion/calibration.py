"""Image and geometry helpers for four-color camera calibration."""

import cv2
import numpy as np


def image_to_bgr(image):
    """Convert a packed ROS bgr8/rgb8 image message to a BGR array."""
    if image.width <= 0 or image.height <= 0:
        raise ValueError("Bildgröße muss positiv sein.")
    if image.encoding not in ("bgr8", "rgb8"):
        raise ValueError(f"Nicht unterstütztes Bildformat: {image.encoding}")
    row_bytes = image.width * 3
    if image.step < row_bytes or len(image.data) < image.step * image.height:
        raise ValueError("Bilddaten sind unvollständig oder der Zeilenabstand ist ungültig.")

    rows = np.frombuffer(image.data, dtype=np.uint8, count=image.step * image.height)
    frame = rows.reshape(image.height, image.step)[:, :row_bytes]
    frame = frame.reshape(image.height, image.width, 3)
    if image.encoding == "rgb8":
        return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    return frame.copy()


def detect_color_markers(
    frame,
    hue_centers,
    hue_tolerance,
    min_saturation,
    min_value,
    min_area,
):
    """Return the largest sufficiently large color component center per marker."""
    if frame.ndim != 3 or frame.shape[2] != 3:
        raise ValueError("Kalibrierbild muss ein dreikanaliges BGR-Bild sein.")
    if not 0 <= hue_tolerance <= 90:
        raise ValueError("Hue-Toleranz muss zwischen 0 und 90 liegen.")
    if not 0 <= min_saturation <= 255 or not 0 <= min_value <= 255:
        raise ValueError("Sättigungs- und Helligkeitsschwellen müssen zwischen 0 und 255 liegen.")
    if min_area < 1:
        raise ValueError("Mindestfläche der Markierungen muss positiv sein.")

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    saturation_value_mask = cv2.inRange(
        hsv,
        np.array([0, min_saturation, min_value], dtype=np.uint8),
        np.array([179, 255, 255], dtype=np.uint8),
    )
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    centers = {}
    max_area = frame.shape[0] * frame.shape[1] * 0.1

    for name, hue_center in hue_centers.items():
        if not 0 <= hue_center <= 179:
            raise ValueError(f"HSV-Farbton für {name} muss zwischen 0 und 179 liegen.")
        lower = hue_center - hue_tolerance
        upper = hue_center + hue_tolerance
        hue_mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        if lower < 0:
            hue_mask = cv2.bitwise_or(
                cv2.inRange(hsv, (0, 0, 0), (upper, 255, 255)),
                cv2.inRange(hsv, (180 + lower, 0, 0), (179, 255, 255)),
            )
        elif upper > 179:
            hue_mask = cv2.bitwise_or(
                cv2.inRange(hsv, (lower, 0, 0), (179, 255, 255)),
                cv2.inRange(hsv, (0, 0, 0), (upper - 180, 255, 255)),
            )
        else:
            hue_mask = cv2.inRange(hsv, (lower, 0, 0), (upper, 255, 255))

        mask = cv2.bitwise_and(hue_mask, saturation_value_mask)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        count, _, stats, component_centers = cv2.connectedComponentsWithStats(mask, 8)
        candidates = [
            index for index in range(1, count)
            if min_area <= stats[index, cv2.CC_STAT_AREA] <= max_area
        ]
        if candidates:
            selected = max(candidates, key=lambda index: stats[index, cv2.CC_STAT_AREA])
            centers[name] = tuple(float(value) for value in component_centers[selected])

    return centers


def calculate_homography(marker_centers, robot_points):
    """Map named image marker centers to matching robot-plane coordinates."""
    names = tuple(robot_points)
    if len(names) != 4 or any(name not in marker_centers for name in names):
        raise ValueError("Für die Kalibrierung werden vier erkannte Markierungen benötigt.")

    image_points = np.asarray([marker_centers[name] for name in names], dtype=np.float32)
    robot_points_array = np.asarray([robot_points[name] for name in names], dtype=np.float32)
    if not np.isfinite(image_points).all() or not np.isfinite(robot_points_array).all():
        raise ValueError("Kalibrierpunkte müssen endlich sein.")
    if (np.linalg.matrix_rank(image_points - image_points.mean(axis=0)) < 2
            or np.linalg.matrix_rank(robot_points_array - robot_points_array.mean(axis=0)) < 2):
        raise ValueError("Die vier Kalibrierpunkte dürfen nicht auf einer Geraden liegen.")

    homography = cv2.getPerspectiveTransform(image_points, robot_points_array)
    if not np.isfinite(homography).all() or abs(float(np.linalg.det(homography))) < 1e-12:
        raise ValueError("Aus den Kalibrierpunkten konnte keine gültige Abbildung berechnet werden.")
    return homography


def transform_pixel(homography, pixel_x, pixel_y):
    """Apply a pixel-to-robot homography; return None for an invalid projection."""
    point = homography @ np.asarray([pixel_x, pixel_y, 1.0], dtype=np.float64)
    if not np.isfinite(point).all() or abs(float(point[2])) < 1e-12:
        return None
    robot_x, robot_y = point[:2] / point[2]
    if not np.isfinite(robot_x) or not np.isfinite(robot_y):
        return None
    return float(robot_x), float(robot_y)
