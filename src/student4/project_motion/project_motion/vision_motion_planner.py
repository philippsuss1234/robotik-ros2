"""Plan-only MoveIt integration for vision-derived pick targets."""

import copy
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from moveit_msgs.action import MoveGroupSequence
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    MotionPlanRequest,
    MotionSequenceItem,
    OrientationConstraint,
    PositionConstraint,
)
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String

from project_interfaces.msg import PickTargetArray


def select_target(
    detections: PickTargetArray,
    now_ns: int,
    robot_frame_id: str,
    allow_mock_targets: bool,
    minimum_confidence: float,
    max_target_age_sec: float,
    future_tolerance_sec: float,
):
    if detections.is_mock and not allow_mock_targets:
        return None, "mock targets are disabled"
    if detections.header.frame_id != robot_frame_id:
        return None, f"target array frame must be {robot_frame_id}"

    stamp_ns = (
        detections.header.stamp.sec * 1_000_000_000
        + detections.header.stamp.nanosec
    )
    age_sec = (now_ns - stamp_ns) / 1_000_000_000
    if not -future_tolerance_sec <= age_sec <= max_target_age_sec:
        return None, "target array timestamp is outside the accepted age window"

    valid_targets = []
    for target in detections.targets:
        pose = target.grasp_pose
        position = pose.pose.position
        orientation = pose.pose.orientation
        pose_values = (
            position.x,
            position.y,
            position.z,
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w,
        )
        quaternion_norm = sum(value * value for value in pose_values[3:])
        if (
            not target.detection_id
            or not target.class_id
            or not math.isfinite(target.confidence)
            or not minimum_confidence <= target.confidence <= 1.0
            or pose.header.frame_id != robot_frame_id
            or pose.header.stamp != detections.header.stamp
            or not all(math.isfinite(value) for value in pose_values)
            or abs(quaternion_norm - 1.0) > 0.01
        ):
            continue
        valid_targets.append(target)

    if not valid_targets:
        return None, "no valid target in the detection array"
    return max(valid_targets, key=lambda target: target.confidence), None


def make_pose_constraints(
    pose_stamped,
    end_effector_link: str,
    position_tolerance_m: float,
    orientation_tolerance_rad: float,
):
    position_constraint = PositionConstraint()
    position_constraint.header = pose_stamped.header
    position_constraint.link_name = end_effector_link
    position_constraint.weight = 1.0
    sphere = SolidPrimitive()
    sphere.type = SolidPrimitive.SPHERE
    sphere.dimensions = [position_tolerance_m]
    position_constraint.constraint_region.primitives.append(sphere)
    position_constraint.constraint_region.primitive_poses.append(pose_stamped.pose)

    orientation_constraint = OrientationConstraint()
    orientation_constraint.header = pose_stamped.header
    orientation_constraint.link_name = end_effector_link
    orientation_constraint.orientation = pose_stamped.pose.orientation
    orientation_constraint.absolute_x_axis_tolerance = orientation_tolerance_rad
    orientation_constraint.absolute_y_axis_tolerance = orientation_tolerance_rad
    orientation_constraint.absolute_z_axis_tolerance = orientation_tolerance_rad
    orientation_constraint.parameterization = OrientationConstraint.ROTATION_VECTOR
    orientation_constraint.weight = 1.0

    constraints = Constraints()
    constraints.position_constraints.append(position_constraint)
    constraints.orientation_constraints.append(orientation_constraint)
    return constraints


def make_pick_place_goal(
    target,
    place_position,
    place_orientation,
    approach_offset_m: float,
    home_joint_names,
    home_joint_positions,
    home_joint_tolerance_rad: float,
    workspace_bounds,
    group_name: str,
    end_effector_link: str,
    position_tolerance_m: float,
    orientation_tolerance_rad: float,
    velocity_scaling: float,
    acceleration_scaling: float,
    planning_time_sec: float,
    planning_attempts: int,
):
    if len(place_position) != 3 or not all(math.isfinite(value) for value in place_position):
        raise ValueError("place_position must contain three finite coordinates.")
    if len(place_orientation) != 4 or not all(
        math.isfinite(value) for value in place_orientation
    ):
        raise ValueError("place_orientation must contain a finite quaternion.")
    orientation_norm = sum(value * value for value in place_orientation)
    if abs(orientation_norm - 1.0) > 0.01:
        raise ValueError("place_orientation must be a normalized quaternion.")
    if not math.isfinite(approach_offset_m) or approach_offset_m <= 0.0:
        raise ValueError("approach_offset_m must be positive and finite.")
    if len(home_joint_names) != 6 or len(home_joint_positions) != 6:
        raise ValueError("Home requires six named joints and six joint positions.")
    if (
        len(set(home_joint_names)) != 6
        or any(not name for name in home_joint_names)
    ):
        raise ValueError("Home joint names must be six unique non-empty names.")
    if not all(math.isfinite(value) for value in home_joint_positions):
        raise ValueError("home_joint_positions must be finite.")
    if not math.isfinite(home_joint_tolerance_rad) or home_joint_tolerance_rad <= 0.0:
        raise ValueError("home_joint_tolerance_rad must be positive and finite.")
    if len(workspace_bounds) != 6 or not all(
        math.isfinite(value) for value in workspace_bounds
    ):
        raise ValueError("workspace_bounds must contain six finite values.")
    x_min, x_max, y_min, y_max, z_min, z_max = workspace_bounds
    if not (x_min < x_max and y_min < y_max and z_min < z_max):
        raise ValueError("workspace bounds must have min < max on every axis.")

    approach = copy.deepcopy(target.grasp_pose)
    approach.pose.position.z += approach_offset_m
    lift = copy.deepcopy(approach)
    place = copy.deepcopy(target.grasp_pose)
    place.pose.position.x = place_position[0]
    place.pose.position.y = place_position[1]
    place.pose.position.z = place_position[2]
    (
        place.pose.orientation.x,
        place.pose.orientation.y,
        place.pose.orientation.z,
        place.pose.orientation.w,
    ) = place_orientation
    preplace = copy.deepcopy(place)
    preplace.pose.position.z += approach_offset_m
    retreat = copy.deepcopy(preplace)

    sequence_poses = (
        approach,
        target.grasp_pose,
        lift,
        preplace,
        place,
        retreat,
    )
    for pose in sequence_poses:
        position = pose.pose.position
        if not (
            x_min < position.x < x_max
            and y_min < position.y < y_max
            and z_min < position.z < z_max
        ):
            raise ValueError("pick/place waypoint is outside the configured workspace.")

    goal = MoveGroupSequence.Goal()
    for index, pose in enumerate(sequence_poses):
        request = MotionPlanRequest()
        request.group_name = group_name
        request.pipeline_id = "pilz_industrial_motion_planner"
        request.planner_id = "PTP" if index == 0 else "LIN"
        request.workspace_parameters.header = pose.header
        request.workspace_parameters.min_corner.x = x_min
        request.workspace_parameters.min_corner.y = y_min
        request.workspace_parameters.min_corner.z = z_min
        request.workspace_parameters.max_corner.x = x_max
        request.workspace_parameters.max_corner.y = y_max
        request.workspace_parameters.max_corner.z = z_max
        request.allowed_planning_time = planning_time_sec
        request.num_planning_attempts = planning_attempts
        request.max_velocity_scaling_factor = velocity_scaling
        request.max_acceleration_scaling_factor = acceleration_scaling
        request.goal_constraints.append(
            make_pose_constraints(
                pose,
                end_effector_link,
                position_tolerance_m,
                orientation_tolerance_rad,
            )
        )
        item = MotionSequenceItem()
        item.req = request
        item.blend_radius = 0.0
        goal.request.items.append(item)

    home_request = MotionPlanRequest()
    home_request.group_name = group_name
    home_request.pipeline_id = "pilz_industrial_motion_planner"
    home_request.planner_id = "PTP"
    home_request.workspace_parameters.header.frame_id = target.grasp_pose.header.frame_id
    home_request.workspace_parameters.min_corner.x = x_min
    home_request.workspace_parameters.min_corner.y = y_min
    home_request.workspace_parameters.min_corner.z = z_min
    home_request.workspace_parameters.max_corner.x = x_max
    home_request.workspace_parameters.max_corner.y = y_max
    home_request.workspace_parameters.max_corner.z = z_max
    home_request.allowed_planning_time = planning_time_sec
    home_request.num_planning_attempts = planning_attempts
    home_request.max_velocity_scaling_factor = velocity_scaling
    home_request.max_acceleration_scaling_factor = acceleration_scaling
    home_constraints = Constraints()
    for joint_name, joint_position in zip(home_joint_names, home_joint_positions):
        constraint = JointConstraint()
        constraint.joint_name = joint_name
        constraint.position = joint_position
        constraint.tolerance_above = home_joint_tolerance_rad
        constraint.tolerance_below = home_joint_tolerance_rad
        constraint.weight = 1.0
        home_constraints.joint_constraints.append(constraint)
    home_request.goal_constraints.append(home_constraints)
    home_item = MotionSequenceItem()
    home_item.req = home_request
    home_item.blend_radius = 0.0
    goal.request.items.append(home_item)
    goal.planning_options.plan_only = True
    goal.planning_options.replan = False
    return goal


class VisionMotionPlanner(Node):
    """Calculates MoveIt plans for selected vision targets without executing them."""

    def __init__(self):
        super().__init__("vision_motion_planner")
        self.declare_parameter("robot_frame_id", "base_link")
        self.declare_parameter("planning_group", "ur_manipulator")
        self.declare_parameter("end_effector_link", "tool_tcp")
        self.declare_parameter("allow_mock_targets", False)
        self.declare_parameter("minimum_confidence", 0.70)
        self.declare_parameter("max_target_age_sec", 2.0)
        self.declare_parameter("future_tolerance_sec", 0.1)
        self.declare_parameter("position_tolerance_m", 0.005)
        self.declare_parameter("orientation_tolerance_rad", 0.05)
        self.declare_parameter("velocity_scaling", 0.1)
        self.declare_parameter("acceleration_scaling", 0.1)
        self.declare_parameter("planning_time_sec", 2.0)
        self.declare_parameter("planning_attempts", 3)
        self.declare_parameter("target_wait_timeout_sec", 1.0)
        self.declare_parameter("place_position", [0.0])
        self.declare_parameter("place_orientation", [0.0])
        self.declare_parameter("approach_offset_m", 0.0)
        self.declare_parameter("home_joint_tolerance_rad", 0.05)
        self.declare_parameter("workspace_bounds", [
            -0.040, 0.265, 0.200, 0.660, -0.095, 0.200,
        ])
        self.declare_parameter("home_joint_names", [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint",
        ])
        self.declare_parameter("home_joint_positions", [0.0])

        self.robot_frame_id = str(self.get_parameter("robot_frame_id").value)
        self.planning_group = str(self.get_parameter("planning_group").value)
        self.end_effector_link = str(self.get_parameter("end_effector_link").value)
        self.allow_mock_targets = bool(
            self.get_parameter("allow_mock_targets").value
        )
        self.minimum_confidence = float(
            self.get_parameter("minimum_confidence").value
        )
        self.max_target_age_sec = float(
            self.get_parameter("max_target_age_sec").value
        )
        self.future_tolerance_sec = float(
            self.get_parameter("future_tolerance_sec").value
        )
        self.position_tolerance_m = float(
            self.get_parameter("position_tolerance_m").value
        )
        self.orientation_tolerance_rad = float(
            self.get_parameter("orientation_tolerance_rad").value
        )
        self.velocity_scaling = float(
            self.get_parameter("velocity_scaling").value
        )
        self.acceleration_scaling = float(
            self.get_parameter("acceleration_scaling").value
        )
        self.planning_time_sec = float(
            self.get_parameter("planning_time_sec").value
        )
        self.planning_attempts = int(
            self.get_parameter("planning_attempts").value
        )
        self.target_wait_timeout_sec = float(
            self.get_parameter("target_wait_timeout_sec").value
        )
        self.place_position = list(self.get_parameter("place_position").value)
        self.place_orientation = list(
            self.get_parameter("place_orientation").value
        )
        self.approach_offset_m = float(
            self.get_parameter("approach_offset_m").value
        )
        self.home_joint_tolerance_rad = float(
            self.get_parameter("home_joint_tolerance_rad").value
        )
        self.workspace_bounds = list(
            self.get_parameter("workspace_bounds").value
        )
        self.home_joint_names = list(
            self.get_parameter("home_joint_names").value
        )
        self.home_joint_positions = list(
            self.get_parameter("home_joint_positions").value
        )
        self.validate_parameters()

        self.latest_targets = None
        self.pending_command_at = None
        self.goal_handle = None
        self.goal_pending = False
        self.sequence = 0

        self.move_group = ActionClient(
            self, MoveGroupSequence, "/sequence_move_group"
        )
        self.status_publisher = self.create_publisher(
            String, "motion_plan_status", 10
        )
        self.create_subscription(
            PickTargetArray, "pick_targets", self.on_targets, 10
        )
        self.create_subscription(
            String, "system_state", self.on_state, 10
        )
        self.create_subscription(
            String, "motion_command", self.on_motion_command, 10
        )
        self.create_timer(0.05, self.try_pending_plan)

    def validate_parameters(self):
        if not self.robot_frame_id or not self.planning_group or not self.end_effector_link:
            raise ValueError("MoveIt frame, group and end-effector link must be set.")
        if not 0.0 <= self.minimum_confidence <= 1.0:
            raise ValueError("minimum_confidence must be in [0, 1].")
        if self.max_target_age_sec <= 0.0 or self.future_tolerance_sec < 0.0:
            raise ValueError("Target age limits must be positive.")
        if self.position_tolerance_m <= 0.0 or self.orientation_tolerance_rad <= 0.0:
            raise ValueError("Pose tolerances must be positive.")
        if not 0.0 < self.velocity_scaling <= 1.0:
            raise ValueError("velocity_scaling must be in (0, 1].")
        if not 0.0 < self.acceleration_scaling <= 1.0:
            raise ValueError("acceleration_scaling must be in (0, 1].")
        if self.planning_time_sec <= 0.0 or self.planning_attempts < 1:
            raise ValueError("MoveIt planning time and attempts must be positive.")
        if self.target_wait_timeout_sec <= 0.0:
            raise ValueError("target_wait_timeout_sec must be positive.")

    def on_targets(self, message):
        self.latest_targets = message
        self.try_pending_plan()

    def on_state(self, message):
        if message.data == "IDLE":
            self.latest_targets = None

    def on_motion_command(self, message):
        if message.data == "STOP":
            self.pending_command_at = None
            self.sequence += 1
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            return
        if message.data != "MOVE_TO_OBJECT":
            return
        if self.goal_pending or self.goal_handle is not None:
            self.publish_status("PLAN_REJECTED: a plan request is already active")
            return
        self.pending_command_at = time.monotonic()
        self.try_pending_plan()

    def try_pending_plan(self):
        if self.pending_command_at is None or self.goal_pending:
            return
        if self.latest_targets is None:
            if time.monotonic() - self.pending_command_at > self.target_wait_timeout_sec:
                self.pending_command_at = None
                self.publish_status("PLAN_REJECTED: no detection array received")
            return

        now_ns = self.get_clock().now().nanoseconds
        target, error = select_target(
            self.latest_targets,
            now_ns,
            self.robot_frame_id,
            self.allow_mock_targets,
            self.minimum_confidence,
            self.max_target_age_sec,
            self.future_tolerance_sec,
        )
        self.pending_command_at = None
        if error is not None:
            self.publish_status(f"PLAN_REJECTED: {error}")
            return
        self.send_plan(target)

    def send_plan(self, target):
        if not self.move_group.server_is_ready():
            self.publish_status(
                "PLAN_REJECTED: MoveIt /sequence_move_group is unavailable"
            )
            return

        try:
            goal = make_pick_place_goal(
                target,
                self.place_position,
                self.place_orientation,
                self.approach_offset_m,
                self.home_joint_names,
                self.home_joint_positions,
                self.home_joint_tolerance_rad,
                self.workspace_bounds,
                self.planning_group,
                self.end_effector_link,
                self.position_tolerance_m,
                self.orientation_tolerance_rad,
                self.velocity_scaling,
                self.acceleration_scaling,
                self.planning_time_sec,
                self.planning_attempts,
            )
        except ValueError as error:
            self.publish_status(f"PLAN_REJECTED: {error}")
            return
        self.sequence += 1
        sequence = self.sequence
        self.goal_pending = True
        self.pending_detection_id = target.detection_id
        future = self.move_group.send_goal_async(goal)
        future.add_done_callback(
            lambda completed: self.on_goal_response(completed, sequence)
        )

    def on_goal_response(self, future, sequence):
        self.goal_pending = False
        try:
            handle = future.result()
        except Exception as error:
            if sequence == self.sequence:
                self.publish_status(f"PLAN_REJECTED: MoveIt request failed: {error}")
            return

        if not handle.accepted:
            if sequence == self.sequence:
                self.publish_status("PLAN_REJECTED: MoveIt rejected the plan goal")
            return

        self.goal_handle = handle
        if sequence != self.sequence:
            handle.cancel_goal_async()
            return
        result_future = handle.get_result_async()
        result_future.add_done_callback(
            lambda completed: self.on_plan_result(completed, sequence)
        )

    def on_plan_result(self, future, sequence):
        self.goal_handle = None
        try:
            response = future.result()
        except Exception as error:
            if sequence == self.sequence:
                self.publish_status(f"PLAN_REJECTED: MoveIt result failed: {error}")
            return
        if sequence != self.sequence:
            return

        result = response.result.response
        trajectories = result.planned_trajectories
        if response.status != GoalStatus.STATUS_SUCCEEDED:
            self.publish_status(
                f"PLAN_REJECTED: MoveIt action ended with status {response.status}"
            )
            return
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            self.publish_status(
                f"PLAN_REJECTED: MoveIt error code {result.error_code.val}"
            )
            return
        if not trajectories:
            self.publish_status("PLAN_REJECTED: MoveIt returned no trajectories")
            return
        if any(
            not trajectory.joint_trajectory.joint_names
            or not trajectory.joint_trajectory.points
            for trajectory in trajectories
        ):
            self.publish_status("PLAN_REJECTED: MoveIt returned an empty trajectory")
            return

        self.publish_status(
            f"PLAN_ONLY_READY: target={self.pending_detection_id}; "
            f"pick-and-place sequence planned as {len(trajectories)} arm "
            "trajectory segment(s), not executed; "
            "gripper control and safety gate are not included"
        )

    def publish_status(self, text):
        message = String()
        message.data = text
        self.status_publisher.publish(message)
        self.get_logger().info(text)


def main(args=None):
    rclpy.init(args=args)
    node = VisionMotionPlanner()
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
