"""Image and geometry helpers for RGB-marker camera calibration."""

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


def validate_rgb_colors(rgb_colors, rgb_tolerance):
    if not 0 <= rgb_tolerance <= 255:
        raise ValueError("RGB-Toleranz muss zwischen 0 und 255 liegen.")

    color_ranges = {}
    for name, color in rgb_colors.items():
        values = np.asarray(color, dtype=np.float64)
        if (
            values.shape != (3,)
            or not np.isfinite(values).all()
            or not np.equal(values, np.floor(values)).all()
            or not np.all((0 <= values) & (values <= 255))
        ):
            raise ValueError(f"RGB-Werte für {name} müssen ganze Zahlen von 0 bis 255 sein.")
        lower = np.maximum(values - rgb_tolerance, 0)
        upper = np.minimum(values + rgb_tolerance, 255)
        color_ranges[name] = (lower, upper)

    names = tuple(color_ranges)
    for index, name in enumerate(names):
        lower, upper = color_ranges[name]
        for other_name in names[index + 1:]:
            other_lower, other_upper = color_ranges[other_name]
            if np.all(np.maximum(lower, other_lower) <= np.minimum(upper, other_upper)):
                raise ValueError(
                    f"RGB-Toleranzbereiche für {name} und {other_name} überschneiden sich."
                )


def detect_color_markers(frame, rgb_colors, rgb_tolerance, min_area):
    """Return the largest sufficiently large RGB component center per marker."""
    if frame.ndim != 3 or frame.shape[2] != 3:
        raise ValueError("Kalibrierbild muss ein dreikanaliges BGR-Bild sein.")
    if min_area < 1:
        raise ValueError("Mindestfläche der Markierungen muss positiv sein.")
    validate_rgb_colors(rgb_colors, rgb_tolerance)

    rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    centers = {}
    max_area = frame.shape[0] * frame.shape[1] * 0.1

    for name, color in rgb_colors.items():
        sample = np.asarray(color, dtype=np.int16)
        lower = np.maximum(sample - rgb_tolerance, 0).astype(np.uint8)
        upper = np.minimum(sample + rgb_tolerance, 255).astype(np.uint8)
        mask = cv2.inRange(rgb_frame, lower, upper)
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


def calculate_affine_transform(marker_centers, robot_points):
    """Fit an affine pixel-to-robot transform from named point correspondences."""
    names = tuple(robot_points)
    if len(names) < 3:
        raise ValueError(
            "Für eine affine Kalibrierung werden mindestens drei Punkte benötigt."
        )
    missing = [name for name in names if name not in marker_centers]
    if missing:
        raise ValueError(
            f"Nicht alle Referenzmarkierungen wurden erkannt: {', '.join(missing)}."
        )

    image_points = np.asarray([marker_centers[name] for name in names], dtype=np.float32)
    robot_points_array = np.asarray([robot_points[name] for name in names], dtype=np.float32)
    if (
        image_points.shape != (len(names), 2)
        or robot_points_array.shape != (len(names), 2)
        or not np.isfinite(image_points).all()
        or not np.isfinite(robot_points_array).all()
    ):
        raise ValueError("Kalibrierpunkte müssen endlich sein.")
    if (np.linalg.matrix_rank(image_points - image_points.mean(axis=0)) < 2
            or np.linalg.matrix_rank(robot_points_array - robot_points_array.mean(axis=0)) < 2):
        raise ValueError("Die Kalibrierpunkte dürfen nicht auf einer Geraden liegen.")

    design_matrix = np.column_stack((
        image_points,
        np.ones(len(image_points), dtype=np.float32),
    ))
    coefficients, _, rank, _ = np.linalg.lstsq(
        design_matrix,
        robot_points_array,
        rcond=None,
    )
    if rank < 3 or not np.isfinite(coefficients).all():
        raise ValueError("Aus den Kalibrierpunkten konnte keine affine Abbildung berechnet werden.")

    affine_transform = np.array([
        [coefficients[0, 0], coefficients[1, 0], coefficients[2, 0]],
        [coefficients[0, 1], coefficients[1, 1], coefficients[2, 1]],
        [0.0, 0.0, 1.0],
    ])
    if abs(float(np.linalg.det(affine_transform))) < 1e-12:
        raise ValueError("Die affine Abbildung ist nicht invertierbar.")
    return affine_transform


def transform_pixel(transform, pixel_x, pixel_y):
    """Apply a homogeneous pixel-to-robot transform."""
    point = transform @ np.asarray([pixel_x, pixel_y, 1.0], dtype=np.float64)
    if not np.isfinite(point).all() or abs(float(point[2])) < 1e-12:
        return None
    robot_x, robot_y = point[:2] / point[2]
    if not np.isfinite(robot_x) or not np.isfinite(robot_y):
        return None
    return float(robot_x), float(robot_y)
