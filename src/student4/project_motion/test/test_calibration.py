import cv2
import numpy as np
import pytest
from sensor_msgs.msg import Image

from project_motion.calibration import (
    calculate_affine_transform,
    detect_color_markers,
    image_to_bgr,
    transform_pixel,
)


MARKER_RGB = {
    "red": (180, 85, 63),
    "green": (115, 160, 100),
    "blue": (65, 85, 140),
    "turquoise": (65, 120, 170),
    "yellow": (200, 200, 90),
}
ROBOT_POINTS = {
    "red": (-0.0032, 0.631),
    "green": (0.036, 0.631),
    "blue": (0.0763, 0.631),
    "turquoise": (-0.051, 0.404),
    "yellow": (0.1992, 0.631),
}
IMAGE_POINTS = {
    "red": (60, 50),
    "green": (170, 50),
    "blue": (280, 50),
    "turquoise": (60, 180),
    "yellow": (450, 50),
}
AFFINE_IMAGE_POINTS = {
    name: (robot_point[0] * 1000 + 100, 700 - robot_point[1] * 1000)
    for name, robot_point in ROBOT_POINTS.items()
}


def calibration_image(with_yellow=True, color_offsets=None):
    image = np.full((240, 520, 3), 255, dtype=np.uint8)
    for name, (x, y) in IMAGE_POINTS.items():
        if name == "yellow" and not with_yellow:
            continue
        rgb = np.asarray(MARKER_RGB[name], dtype=np.int16)
        if color_offsets and name in color_offsets:
            rgb += np.asarray(color_offsets[name], dtype=np.int16)
        bgr = tuple(int(value) for value in rgb[::-1])
        cv2.circle(image, (x, y), 10, bgr, thickness=-1)
    return image


@pytest.mark.parametrize(
    ("encoding", "row_one", "row_two"),
    [
        ("rgb8", [10, 20, 30, 40, 50, 60], [70, 80, 90, 100, 110, 120]),
        ("bgr8", [30, 20, 10, 60, 50, 40], [90, 80, 70, 120, 110, 100]),
    ],
)
def test_image_to_bgr_handles_row_padding_and_channel_order(
    encoding, row_one, row_two
):
    image = Image()
    image.width = 2
    image.height = 2
    image.encoding = encoding
    image.step = 8
    image.data = bytes(row_one + [0, 0] + row_two + [0, 0])

    frame = image_to_bgr(image)

    assert frame.tolist() == [
        [[30, 20, 10], [60, 50, 40]],
        [[90, 80, 70], [120, 110, 100]],
    ]


def test_detects_five_rgb_markers():
    centers = detect_color_markers(
        calibration_image(), MARKER_RGB, 20, 25
    )

    assert set(centers) == set(ROBOT_POINTS)
    for name, expected in IMAGE_POINTS.items():
        assert centers[name] == pytest.approx(expected, abs=0.1)


def test_affine_calibration_maps_five_rgb_markers_to_robot_points():
    affine_transform = calculate_affine_transform(
        AFFINE_IMAGE_POINTS,
        ROBOT_POINTS,
    )

    for name, expected in ROBOT_POINTS.items():
        actual = transform_pixel(affine_transform, *AFFINE_IMAGE_POINTS[name])
        assert actual == pytest.approx(expected, abs=1e-5)


def test_calibration_waits_when_a_color_marker_is_missing():
    centers = detect_color_markers(
        calibration_image(with_yellow=False), MARKER_RGB, 20, 25
    )

    assert set(centers) == {"red", "green", "blue", "turquoise"}
    with pytest.raises(ValueError, match="yellow"):
        calculate_affine_transform(centers, ROBOT_POINTS)


def test_calibration_rejects_collinear_robot_points():
    points = {
        "red": (0.0, 0.0),
        "green": (1.0, 0.0),
        "blue": (2.0, 0.0),
        "turquoise": (3.0, 0.0),
        "yellow": (4.0, 0.0),
    }

    with pytest.raises(ValueError, match="Geraden"):
        calculate_affine_transform(IMAGE_POINTS, points)


def test_rgb_tolerance_is_applied_per_channel():
    inside = detect_color_markers(
        calibration_image(color_offsets={"red": (10, -10, 5)}),
        {"red": MARKER_RGB["red"]},
        10,
        25,
    )
    outside = detect_color_markers(
        calibration_image(color_offsets={"red": (11, 0, 0)}),
        {"red": MARKER_RGB["red"]},
        10,
        25,
    )

    assert set(inside) == {"red"}
    assert outside == {}


def test_overlapping_rgb_ranges_assign_pixels_to_nearest_reference():
    image = np.full((64, 64, 3), 255, dtype=np.uint8)
    overlap_rgb = np.asarray((65, 102, 155), dtype=np.uint8)
    cv2.circle(image, (30, 30), 7, tuple(int(value) for value in overlap_rgb[::-1]), -1)

    centers = detect_color_markers(
        image,
        {"blue": MARKER_RGB["blue"], "turquoise": MARKER_RGB["turquoise"]},
        20,
        25,
    )

    assert set(centers) == {"blue"}
    assert centers["blue"] == pytest.approx((30.0, 30.0), abs=0.1)


def test_transform_rejects_points_on_the_projective_horizon():
    transform = np.array([
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [1.0, 0.0, 0.0],
    ])

    assert transform_pixel(transform, 0.0, 1.0) is None
