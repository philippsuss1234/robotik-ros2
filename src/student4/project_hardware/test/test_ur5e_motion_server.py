import pytest

from geometry_msgs.msg import PoseStamped
from project_interfaces.action import MoveToPose

from project_hardware.ur5e_motion_server import (
    MotionConfiguration,
    make_move_group_goal,
    validate_goal,
)


JOINT_NAMES = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)


def configuration(**overrides):
    values = {
        "hardware_enabled": True,
        "motion_enabled": True,
        "safety_setup_confirmed": True,
        "planning_scene_confirmed": True,
        "robot_frame_id": "base_link",
        "planning_group": "ur_manipulator",
        "end_effector_link": "tool0",
        "workspace_bounds": (-0.5, 0.5, -0.5, 0.5, 0.0, 0.8),
        "max_velocity_scaling": 0.1,
        "acceleration_scaling": 0.05,
        "position_tolerance_m": 0.005,
        "orientation_tolerance_rad": 0.05,
        "planning_time_sec": 5.0,
        "home_joint_names": JOINT_NAMES,
        "home_joint_tolerance_rad": 0.05,
    }
    values.update(overrides)
    return MotionConfiguration(**values)


def goal(mock_mode=False, velocity_scaling=0.1):
    action_goal = MoveToPose.Goal()
    action_goal.mock_mode = mock_mode
    action_goal.velocity_scaling = velocity_scaling
    action_goal.target = PoseStamped()
    action_goal.target.header.frame_id = "base_link"
    action_goal.target.pose.position.x = 0.1
    action_goal.target.pose.position.y = 0.2
    action_goal.target.pose.position.z = 0.3
    action_goal.target.pose.orientation.w = 1.0
    return action_goal


@pytest.mark.parametrize(
    "overrides",
    [
        {"hardware_enabled": False},
        {"motion_enabled": False},
        {"safety_setup_confirmed": False},
        {"workspace_bounds": ()},
    ],
)
def test_motion_is_rejected_until_hardware_and_safety_are_explicitly_configured(
    overrides,
):
    with pytest.raises(ValueError):
        validate_goal(goal(), configuration(**overrides))


@pytest.mark.parametrize(
    ("mutate", "message"),
    [
        (lambda request: setattr(request, "mock_mode", True), "mock goals"),
        (
            lambda request: setattr(request.target.pose.position, "x", 0.5),
            "outside the configured workspace",
        ),
        (lambda request: setattr(request, "velocity_scaling", 0.2), "velocity_scaling"),
        (
            lambda request: setattr(request.target.pose.orientation, "w", 0.5),
            "normalized quaternion",
        ),
    ],
)
def test_motion_rejects_untrusted_or_out_of_bounds_goals(mutate, message):
    request = goal()
    mutate(request)

    with pytest.raises(ValueError, match=message):
        validate_goal(request, configuration())


def test_valid_goal_becomes_moveit_execution_request():
    moveit_goal = make_move_group_goal(goal(), configuration())

    assert moveit_goal.request.group_name == "ur_manipulator"
    assert moveit_goal.request.max_velocity_scaling_factor == 0.1
    assert moveit_goal.request.max_acceleration_scaling_factor == 0.05
    assert moveit_goal.planning_options.plan_only is False
    assert moveit_goal.request.goal_constraints[0].position_constraints
    assert moveit_goal.request.goal_constraints[0].orientation_constraints


def test_home_joint_constraints_are_forwarded_with_the_pose_goal():
    request = goal()
    request.joint_names = list(JOINT_NAMES)
    request.joint_positions = [0.0, -1.0, 1.0, -1.0, 0.5, 0.5]

    moveit_goal = make_move_group_goal(request, configuration())

    constraints = moveit_goal.request.goal_constraints[0].joint_constraints
    assert [item.joint_name for item in constraints] == list(JOINT_NAMES)
    assert [item.position for item in constraints] == list(request.joint_positions)
