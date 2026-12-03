import pytest

from builtin_interfaces.msg import Time
from project_interfaces.msg import PickTarget, PickTargetArray

from project_motion.vision_motion_planner import (
    make_pick_place_goal,
    select_target,
)


def target(detection_id, confidence, stamp):
    item = PickTarget()
    item.detection_id = detection_id
    item.class_id = "Cube"
    item.confidence = confidence
    item.grasp_pose.header.frame_id = "base_link"
    item.grasp_pose.header.stamp = stamp
    item.grasp_pose.pose.position.x = 0.3
    item.grasp_pose.pose.position.y = 0.2
    item.grasp_pose.pose.position.z = 0.1
    item.grasp_pose.pose.orientation.w = 1.0
    return item


def detection_array(stamp, targets, is_mock=False):
    message = PickTargetArray()
    message.header.frame_id = "base_link"
    message.header.stamp = stamp
    message.is_mock = is_mock
    message.targets = targets
    return message


def test_select_target_chooses_highest_confidence_valid_detection():
    stamp = Time(sec=10)
    message = detection_array(
        stamp,
        [target("cube-a", 0.82, stamp), target("cube-b", 0.94, stamp)],
    )

    selected, error = select_target(
        message, 10_500_000_000, "base_link", False, 0.70, 2.0, 0.1
    )

    assert error is None
    assert selected.detection_id == "cube-b"


@pytest.mark.parametrize(
    ("frame_id", "is_mock", "stamp", "allow_mock", "expected_error"),
    [
        ("camera_frame", False, Time(sec=10), False, "frame"),
        ("base_link", True, Time(sec=10), False, "mock"),
        ("base_link", False, Time(sec=1), False, "timestamp"),
    ],
)
def test_select_target_rejects_untrusted_target_arrays(
    frame_id, is_mock, stamp, allow_mock, expected_error
):
    message = detection_array(stamp, [target("cube-a", 0.9, stamp)], is_mock)
    message.header.frame_id = frame_id

    selected, error = select_target(
        message, 10_500_000_000, "base_link", allow_mock, 0.70, 2.0, 0.1
    )

    assert selected is None
    assert expected_error in error


def test_pick_place_goal_contains_all_arm_segments_and_is_plan_only():
    stamp = Time(sec=10)
    selected = target("cube-a", 0.9, stamp)

    goal = make_pick_place_goal(
        selected,
        [0.4, 0.3, 0.2],
        [0.0, 0.0, 0.0, 1.0],
        0.1,
        [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint",
        ],
        [0.0, -1.0, 1.0, -1.0, 0.5, 0.5],
        0.05,
        [-1.0, 1.0, -1.0, 1.0, -1.0, 2.0],
        "ur_manipulator",
        "tool_tcp",
        0.005,
        0.05,
        0.1,
        0.1,
        2.0,
        3,
    )

    assert len(goal.request.items) == 7
    assert all(
        item.req.group_name == "ur_manipulator"
        and item.blend_radius == 0.0
        for item in goal.request.items
    )
    assert goal.request.items[0].req.pipeline_id == "pilz_industrial_motion_planner"
    assert goal.request.items[0].req.planner_id == "PTP"
    assert all(
        item.req.pipeline_id == "pilz_industrial_motion_planner"
        and item.req.planner_id == "LIN"
        for item in goal.request.items[1:6]
    )
    assert goal.request.items[6].req.planner_id == "PTP"
    assert all(not item.req.start_state.is_diff for item in goal.request.items)
    assert goal.request.items[0].req.goal_constraints
    assert goal.planning_options.plan_only


def test_pick_place_goal_rejects_missing_placement_pose():
    stamp = Time(sec=10)
    selected = target("cube-a", 0.9, stamp)

    with pytest.raises(ValueError, match="place_position"):
        make_pick_place_goal(
            selected,
            [],
            [],
            0.1,
            [
                "shoulder_pan_joint",
                "shoulder_lift_joint",
                "elbow_joint",
                "wrist_1_joint",
                "wrist_2_joint",
                "wrist_3_joint",
            ],
            [0.0, -1.0, 1.0, -1.0, 0.5, 0.5],
            0.05,
            [-1.0, 1.0, -1.0, 1.0, -1.0, 2.0],
            "ur_manipulator",
            "tool_tcp",
            0.005,
            0.05,
            0.1,
            0.1,
            2.0,
            3,
        )
