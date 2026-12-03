import rclpy
import pytest

from geometry_msgs.msg import PoseStamped
from project_interfaces.action import MoveToPose
from rclpy.parameter import Parameter

from project_hardware.ur5e_motion_server import (
    MotionConfiguration,
    UR5eMotionServer,
    make_environment_collision_scene,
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
        "end_effector_link": "tool_tcp",
        "workspace_bounds": (-0.5, 0.5, -0.5, 0.5, 0.0, 0.8),
        "table_plane_z": -0.095,
        "camera_stand_x": 0.3235,
        "camera_stand_y": 0.508,
        "camera_stand_diameter": 0.01,
        "camera_stand_z_min": -0.095,
        "camera_stand_z_max": 0.570,
        "camera_housing_center": (0.112, 0.555, 0.645),
        "camera_housing_size": (0.1, 0.1, 0.1),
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


def test_workspace_bounds_accepts_the_yaml_double_array():
    was_initialized = rclpy.ok()
    if not was_initialized:
        rclpy.init()

    node = UR5eMotionServer()
    try:
        result = node.set_parameters([
            Parameter(
                "workspace_bounds",
                value=[-0.060, 0.265, 0.200, 0.660, -0.095, 0.200],
            )
        ])

        assert result[0].successful
    finally:
        node.destroy_node()
        if not was_initialized:
            rclpy.shutdown()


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
        {"planning_scene_confirmed": False},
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
    assert (
        moveit_goal.request.goal_constraints[0].position_constraints[0].link_name
        == "tool_tcp"
    )
    assert (
        moveit_goal.request.goal_constraints[0].orientation_constraints[0].link_name
        == "tool_tcp"
    )
    assert moveit_goal.request.max_velocity_scaling_factor == 0.1
    assert moveit_goal.request.max_acceleration_scaling_factor == 0.05
    assert moveit_goal.planning_options.plan_only is False
    assert moveit_goal.request.goal_constraints[0].position_constraints
    assert moveit_goal.request.goal_constraints[0].orientation_constraints


def test_motion_target_must_clear_the_table_plane_by_position_tolerance():
    request = goal()
    request.target.pose.position.z = -0.091

    with pytest.raises(ValueError, match="table plane"):
        validate_goal(
            request,
            configuration(
                workspace_bounds=(-0.5, 0.5, -0.5, 0.5, -0.2, 0.8),
            ),
        )


def test_table_plane_is_added_to_moveit_scene_in_base_frame():
    scene = make_environment_collision_scene(configuration())

    assert scene.is_diff
    assert scene.robot_state.is_diff
    assert len(scene.world.collision_objects) == 3
    table, camera_stand, camera_housing = scene.world.collision_objects
    assert table.id == "infinite_table_plane"
    assert table.header.frame_id == "base_link"
    assert table.operation == table.ADD
    assert list(table.planes[0].coef) == [0.0, 0.0, 1.0, 0.0]
    assert table.plane_poses[0].position.z == pytest.approx(-0.095)
    assert camera_stand.id == "camera_stand"
    assert camera_stand.header.frame_id == "base_link"
    assert camera_stand.operation == camera_stand.ADD
    assert len(camera_stand.primitives) == 3
    assert all(
        primitive.type == primitive.CYLINDER
        for primitive in camera_stand.primitives
    )
    expected_support_dimensions = [
        [0.665, 0.005],
        [0.075, 0.005],
        [0.2115, 0.005],
    ]
    for primitive, expected_dimensions in zip(
        camera_stand.primitives,
        expected_support_dimensions,
    ):
        assert list(primitive.dimensions) == pytest.approx(expected_dimensions)
    assert camera_stand.primitive_poses[0].position.x == pytest.approx(0.3235)
    assert camera_stand.primitive_poses[0].position.y == pytest.approx(0.508)
    assert camera_stand.primitive_poses[0].position.z == pytest.approx(0.2375)
    assert camera_stand.primitive_poses[1].position.z == pytest.approx(0.6075)
    horizontal_pose = camera_stand.primitive_poses[2]
    assert horizontal_pose.position.x == pytest.approx(0.21775)
    assert horizontal_pose.position.y == pytest.approx(0.508)
    assert horizontal_pose.position.z == pytest.approx(0.645)
    assert horizontal_pose.orientation.y == pytest.approx(2.0 ** -0.5)
    assert horizontal_pose.orientation.w == pytest.approx(2.0 ** -0.5)
    assert camera_housing.id == "camera_housing"
    assert camera_housing.header.frame_id == "base_link"
    assert camera_housing.operation == camera_housing.ADD
    assert camera_housing.primitives[0].type == camera_housing.primitives[0].BOX
    assert list(camera_housing.primitives[0].dimensions) == pytest.approx(
        [0.1, 0.1, 0.1]
    )
    assert camera_housing.primitive_poses[0].position.x == pytest.approx(0.112)
    assert camera_housing.primitive_poses[0].position.y == pytest.approx(0.555)
    assert camera_housing.primitive_poses[0].position.z == pytest.approx(0.645)


def test_home_joint_constraints_are_forwarded_with_the_pose_goal():
    request = goal()
    request.joint_names = list(JOINT_NAMES)
    request.joint_positions = [0.0, -1.0, 1.0, -1.0, 0.5, 0.5]

    moveit_goal = make_move_group_goal(request, configuration())

    constraints = moveit_goal.request.goal_constraints[0].joint_constraints
    assert [item.joint_name for item in constraints] == list(JOINT_NAMES)
    assert [item.position for item in constraints] == list(request.joint_positions)
