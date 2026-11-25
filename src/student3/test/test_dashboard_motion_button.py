import pytest

from project_control.dashboard_node import cube_test_button_enabled


@pytest.mark.parametrize(
    (
        "calibration_complete",
        "vision_ready",
        "service_ready",
        "motion_server_ready",
        "request_pending",
        "motion_active",
        "expected",
    ),
    [
        (True, True, True, True, False, False, True),
        (False, True, True, True, False, False, False),
        (True, False, True, True, False, False, False),
        (True, True, False, True, False, False, False),
        (True, True, True, False, False, False, False),
        (True, True, True, True, True, False, False),
        (True, True, True, True, False, True, False),
    ],
)
def test_cube_test_button_requires_all_readiness_gates(
    calibration_complete,
    vision_ready,
    service_ready,
    motion_server_ready,
    request_pending,
    motion_active,
    expected,
):
    assert cube_test_button_enabled(
        calibration_complete,
        vision_ready,
        service_ready,
        motion_server_ready,
        request_pending,
        motion_active,
    ) is expected
