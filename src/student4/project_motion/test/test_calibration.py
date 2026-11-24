import cv2
import numpy as np
import pytest
from sensor_msgs.msg import Image

from project_motion.calibration import (
    calculate_homography,
    detect_color_markers,
    image_to_bgr,
    transform_pixel,
)


MARKER_HUES = {"green": 60, "pink": 165, "red": 0, "lila": 130}
ROBOT_POINTS = {
    "green": (-0.03969, 0.62510),
    "pink": (0.10741, 0.52075),
    "red": (-0.03770, 0.41643),
    "lila": (0.25618, 0.41778),
}
IMAGE_POINTS = {
    "green": (60, 50),
    "pink": (260, 50),
    "red": (60, 190),
    "lila": (260, 190),
}


def calibration_image(with_lila=True):
    image = np.full((240, 320, 3), 255, dtype=np.uint8)
    for name, (x, y) in IMAGE_POINTS.items():
        if name == "lila" and not with_lila:
            continue
        hsv = np.uint8([[[MARKER_HUES[name], 255, 255]]])
        bgr = tuple(int(value) for value in cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)[0, 0])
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


def test_detects_four_color_markers_and_maps_them_to_robot_points():
    centers = detect_color_markers(
        calibration_image(), MARKER_HUES, 6, 70, 40, 25
    )
    homography = calculate_homography(centers, ROBOT_POINTS)

    assert set(centers) == set(ROBOT_POINTS)
    for name, expected in ROBOT_POINTS.items():
        actual = transform_pixel(homography, *centers[name])
        assert actual == pytest.approx(expected, abs=1e-5)


def test_calibration_waits_when_a_marker_is_missing():
    centers = detect_color_markers(
        calibration_image(with_lila=False), MARKER_HUES, 6, 70, 40, 25
    )

    assert set(centers) == {"green", "pink", "red"}
    with pytest.raises(ValueError, match="vier erkannte Markierungen"):
        calculate_homography(centers, ROBOT_POINTS)


def test_calibration_rejects_collinear_robot_points():
    points = {
        "green": (0.0, 0.0),
        "pink": (1.0, 0.0),
        "red": (2.0, 0.0),
        "lila": (3.0, 0.0),
    }

    with pytest.raises(ValueError, match="Geraden"):
        calculate_homography(IMAGE_POINTS, points)


def test_transform_rejects_points_on_the_projective_horizon():
    homography = np.array([
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [1.0, 0.0, 0.0],
    ])

    assert transform_pixel(homography, 0.0, 1.0) is None
