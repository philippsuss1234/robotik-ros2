from geometry_msgs.msg import Point
from project_interfaces.msg import PickTarget
from project_motion.cube_position_test import (
    calibration_is_complete,
    inside_workspace,
    make_approach_goal,
)
import pytest


def target():
    item = PickTarget()
    item.detection_id = 'cube-1'
    item.grasp_pose.header.frame_id = 'base_link'
    item.grasp_pose.pose.position.x = 0.1
    item.grasp_pose.pose.position.y = 0.3
    item.grasp_pose.pose.position.z = -0.075
    item.grasp_pose.pose.orientation.x = 1.0
    return item


def test_approach_goal_offsets_tcp_above_cube_without_gripper_goal():
    goal = make_approach_goal(target(), 0.10, 0.1)

    assert goal.target.header.frame_id == 'base_link'
    assert goal.target.pose.position.x == pytest.approx(0.1)
    assert goal.target.pose.position.y == pytest.approx(0.3)
    assert goal.target.pose.position.z == pytest.approx(0.025)
    assert goal.target.pose.orientation.x == pytest.approx(1.0)
    assert goal.detection_id == 'cube-1'
    assert not goal.mock_mode
    assert goal.velocity_scaling == pytest.approx(0.1)
    assert not goal.joint_names
    assert not goal.joint_positions


@pytest.mark.parametrize(
    ('clearance', 'scaling'),
    [(0.0, 0.1), (-0.01, 0.1), (float('nan'), 0.1), (0.1, 0.11)],
)
def test_approach_goal_rejects_unsafe_parameters(clearance, scaling):
    with pytest.raises(ValueError):
        make_approach_goal(target(), clearance, scaling)


def test_approach_point_must_be_strictly_inside_workspace():
    bounds = (-0.06, 0.265, 0.2, 0.66, -0.095, 0.2)

    assert inside_workspace(Point(x=0.1, y=0.3, z=0.025), bounds)
    assert not inside_workspace(Point(x=0.265, y=0.3, z=0.025), bounds)
    assert not inside_workspace(Point(x=0.1, y=0.3, z=0.025), (0.0,))


@pytest.mark.parametrize(
    ('status', 'expected'),
    [
        ('Abgeschlossen (affin); Fit-Abweichung: red=1.0 mm', True),
        ('Kalibrierung läuft; suche fünf RGB-Farbmarkierungen.', False),
        ('Mock-Modus: Kalibrierung nicht erforderlich.', False),
    ],
)
def test_only_successful_real_calibration_unlocks_test(status, expected):
    assert calibration_is_complete(status) is expected
