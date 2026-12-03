"""Gated MoveToPose adapter for a separately launched UR5e MoveIt stack."""

import math
import threading
from dataclasses import dataclass

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    CollisionObject,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    MoveItErrorCodes,
    OrientationConstraint,
    PlanningScene,
    PositionConstraint,
)
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from shape_msgs.msg import Plane, SolidPrimitive
from std_msgs.msg import Bool

from project_interfaces.action import MoveToPose

MAX_ALLOWED_VELOCITY_SCALING = 0.1
MAX_ALLOWED_ACCELERATION_SCALING = 0.05


@dataclass(frozen=True)
class MotionConfiguration:
    hardware_enabled: bool
    motion_enabled: bool
    safety_setup_confirmed: bool
    planning_scene_confirmed: bool
    robot_frame_id: str
    planning_group: str
    end_effector_link: str
    workspace_bounds: tuple[float, ...]
    table_plane_z: float
    camera_stand_x: float
    camera_stand_y: float
    camera_stand_diameter: float
    camera_stand_z_min: float
    camera_stand_z_max: float
    camera_housing_center: tuple[float, ...]
    camera_housing_size: tuple[float, ...]
    max_velocity_scaling: float
    acceleration_scaling: float
    position_tolerance_m: float
    orientation_tolerance_rad: float
    planning_time_sec: float
    home_joint_names: tuple[str, ...]
    home_joint_tolerance_rad: float


def make_environment_collision_scene(config: MotionConfiguration):
    if not config.robot_frame_id:
        raise ValueError("collision geometry requires a robot frame")
    stand_values = (
        config.camera_stand_x,
        config.camera_stand_y,
        config.camera_stand_diameter,
        config.camera_stand_z_min,
        config.camera_stand_z_max,
    )
    housing_values = config.camera_housing_center + config.camera_housing_size
    if not all(math.isfinite(value) for value in stand_values + housing_values):
        raise ValueError("camera stand dimensions and position must be finite")
    if (
        config.camera_stand_diameter <= 0.0
        or config.camera_stand_z_min >= config.camera_stand_z_max
    ):
        raise ValueError("camera stand diameter and height must be positive")
    if len(config.camera_housing_center) != 3 or len(config.camera_housing_size) != 3:
        raise ValueError("camera housing center and size must have three coordinates")
    if not all(value > 0.0 for value in config.camera_housing_size):
        raise ValueError("camera housing dimensions must be positive")
    if not math.isfinite(config.table_plane_z):
        raise ValueError("table_plane_z must be finite")
    camera_x, camera_y, camera_z = config.camera_housing_center
    if camera_z <= config.camera_stand_z_max:
        raise ValueError("camera housing center must be above the stand")
    if abs(camera_y - config.camera_stand_y) > (
        config.camera_housing_size[1] / 2.0
        + config.camera_stand_diameter / 2.0
    ):
        raise ValueError("camera support along X would miss the housing")

    plane = Plane()
    plane.coef = [0.0, 0.0, 1.0, 0.0]
    plane_pose = Pose()
    plane_pose.position.z = config.table_plane_z
    plane_pose.orientation.w = 1.0

    table = CollisionObject()
    table.header.frame_id = config.robot_frame_id
    table.id = "infinite_table_plane"
    table.planes.append(plane)
    table.plane_poses.append(plane_pose)
    table.operation = CollisionObject.ADD

    camera_stand = CollisionObject()
    camera_stand.header.frame_id = config.robot_frame_id
    camera_stand.id = "camera_stand"
    camera_stand.operation = CollisionObject.ADD

    stand_height = config.camera_stand_z_max - config.camera_stand_z_min
    stand_shape = SolidPrimitive()
    stand_shape.type = SolidPrimitive.CYLINDER
    stand_shape.dimensions = [
        stand_height,
        config.camera_stand_diameter / 2.0,
    ]
    stand_pose = Pose()
    stand_pose.position.x = config.camera_stand_x
    stand_pose.position.y = config.camera_stand_y
    stand_pose.position.z = (
        config.camera_stand_z_min + config.camera_stand_z_max
    ) / 2.0
    stand_pose.orientation.w = 1.0
    camera_stand.primitives.append(stand_shape)
    camera_stand.primitive_poses.append(stand_pose)

    support_height = camera_z - config.camera_stand_z_max
    vertical_support = SolidPrimitive()
    vertical_support.type = SolidPrimitive.CYLINDER
    vertical_support.dimensions = [
        support_height,
        config.camera_stand_diameter / 2.0,
    ]
    vertical_pose = Pose()
    vertical_pose.position.x = config.camera_stand_x
    vertical_pose.position.y = config.camera_stand_y
    vertical_pose.position.z = (
        camera_z + config.camera_stand_z_max
    ) / 2.0
    vertical_pose.orientation.w = 1.0
    camera_stand.primitives.append(vertical_support)
    camera_stand.primitive_poses.append(vertical_pose)

    horizontal_support = SolidPrimitive()
    horizontal_support.type = SolidPrimitive.CYLINDER
    horizontal_support.dimensions = [
        abs(camera_x - config.camera_stand_x),
        config.camera_stand_diameter / 2.0,
    ]
    horizontal_pose = Pose()
    horizontal_pose.position.x = (camera_x + config.camera_stand_x) / 2.0
    horizontal_pose.position.y = config.camera_stand_y
    horizontal_pose.position.z = camera_z
    horizontal_pose.orientation.y = math.sqrt(0.5)
    horizontal_pose.orientation.w = math.sqrt(0.5)
    camera_stand.primitives.append(horizontal_support)
    camera_stand.primitive_poses.append(horizontal_pose)

    housing_shape = SolidPrimitive()
    housing_shape.type = SolidPrimitive.BOX
    housing_shape.dimensions = list(config.camera_housing_size)
    housing_pose = Pose()
    (
        housing_pose.position.x,
        housing_pose.position.y,
        housing_pose.position.z,
    ) = config.camera_housing_center
    housing_pose.orientation.w = 1.0

    camera_housing = CollisionObject()
    camera_housing.header.frame_id = config.robot_frame_id
    camera_housing.id = "camera_housing"
    camera_housing.primitives.append(housing_shape)
    camera_housing.primitive_poses.append(housing_pose)
    camera_housing.operation = CollisionObject.ADD

    scene = PlanningScene()
    scene.is_diff = True
    scene.robot_state.is_diff = True
    scene.world.collision_objects.extend([table, camera_stand, camera_housing])
    return scene


def validate_goal(goal, config: MotionConfiguration):
    if not (
        config.hardware_enabled
        and config.motion_enabled
        and config.safety_setup_confirmed
        and config.planning_scene_confirmed
    ):
        raise ValueError("hardware motion is disabled by the safety gates")
    if goal.mock_mode:
        raise ValueError("mock goals are not accepted by the hardware adapter")
    if goal.target.header.frame_id != config.robot_frame_id:
        raise ValueError(f"target frame must be {config.robot_frame_id}")
    if not config.planning_group or not config.end_effector_link:
        raise ValueError("planning_group and end_effector_link must be configured")

    bounds = config.workspace_bounds
    if len(bounds) != 6 or not all(math.isfinite(value) for value in bounds):
        raise ValueError("a measured workspace_bounds parameter is required")
    make_environment_collision_scene(config)
    x_min, x_max, y_min, y_max, z_min, z_max = bounds
    if not (x_min < x_max and y_min < y_max and z_min < z_max):
        raise ValueError("workspace_bounds must have min < max on every axis")
    scaling_values = (
        config.max_velocity_scaling,
        config.acceleration_scaling,
    )
    if not all(math.isfinite(value) for value in scaling_values) or not (
        0.0 < config.max_velocity_scaling <= MAX_ALLOWED_VELOCITY_SCALING
        and 0.0 < config.acceleration_scaling <= MAX_ALLOWED_ACCELERATION_SCALING
    ):
        raise ValueError(
            "configured velocity cap must be in (0, 0.1] and "
            "acceleration cap in (0, 0.05]"
        )
    tolerance_values = (
        config.position_tolerance_m,
        config.orientation_tolerance_rad,
        config.planning_time_sec,
        config.home_joint_tolerance_rad,
    )
    if not all(math.isfinite(value) and value > 0.0 for value in tolerance_values):
        raise ValueError("planning tolerances and planning time must be positive and finite")
    if not math.isfinite(config.table_plane_z):
        raise ValueError("table_plane_z must be finite")

    position = goal.target.pose.position
    orientation = goal.target.pose.orientation
    pose_values = (
        position.x, position.y, position.z,
        orientation.x, orientation.y, orientation.z, orientation.w,
    )
    if not all(math.isfinite(value) for value in pose_values):
        raise ValueError("target pose must contain only finite values")
    if not (
        x_min < position.x < x_max
        and y_min < position.y < y_max
        and z_min < position.z < z_max
    ):
        raise ValueError("target pose is outside the configured workspace")
    if position.z - config.position_tolerance_m <= config.table_plane_z:
        raise ValueError("target pose is too close to or below the table plane")
    quaternion_norm = sum(value * value for value in pose_values[3:])
    if abs(quaternion_norm - 1.0) > 0.01:
        raise ValueError("target orientation must be a normalized quaternion")
    if (
        not math.isfinite(goal.velocity_scaling)
        or not 0.0 < goal.velocity_scaling <= config.max_velocity_scaling
    ):
        raise ValueError(
            "velocity_scaling must be positive and no greater than the configured cap"
        )

    if len(goal.joint_names) != len(goal.joint_positions):
        raise ValueError("joint_names and joint_positions must have equal lengths")
    if goal.joint_names:
        if (
            tuple(goal.joint_names) != config.home_joint_names
            or len(set(goal.joint_names)) != len(goal.joint_names)
            or not all(math.isfinite(value) for value in goal.joint_positions)
        ):
            raise ValueError("home joint target does not match the configured UR5e joints")


def make_move_group_goal(goal, config: MotionConfiguration):
    validate_goal(goal, config)

    request = MotionPlanRequest()
    request.group_name = config.planning_group
    request.pipeline_id = "ompl"
    request.workspace_parameters.header = goal.target.header
    (
        request.workspace_parameters.min_corner.x,
        request.workspace_parameters.max_corner.x,
        request.workspace_parameters.min_corner.y,
        request.workspace_parameters.max_corner.y,
        request.workspace_parameters.min_corner.z,
        request.workspace_parameters.max_corner.z,
    ) = config.workspace_bounds
    request.allowed_planning_time = config.planning_time_sec
    request.num_planning_attempts = 1
    request.max_velocity_scaling_factor = goal.velocity_scaling
    request.max_acceleration_scaling_factor = config.acceleration_scaling
    request.start_state.is_diff = True

    constraints = Constraints()
    position_constraint = PositionConstraint()
    position_constraint.header = goal.target.header
    position_constraint.link_name = config.end_effector_link
    position_constraint.weight = 1.0
    sphere = SolidPrimitive()
    sphere.type = SolidPrimitive.SPHERE
    sphere.dimensions = [config.position_tolerance_m]
    position_constraint.constraint_region.primitives.append(sphere)
    position_constraint.constraint_region.primitive_poses.append(goal.target.pose)
    constraints.position_constraints.append(position_constraint)

    orientation_constraint = OrientationConstraint()
    orientation_constraint.header = goal.target.header
    orientation_constraint.link_name = config.end_effector_link
    orientation_constraint.orientation = goal.target.pose.orientation
    orientation_constraint.absolute_x_axis_tolerance = config.orientation_tolerance_rad
    orientation_constraint.absolute_y_axis_tolerance = config.orientation_tolerance_rad
    orientation_constraint.absolute_z_axis_tolerance = config.orientation_tolerance_rad
    orientation_constraint.parameterization = OrientationConstraint.ROTATION_VECTOR
    orientation_constraint.weight = 1.0
    constraints.orientation_constraints.append(orientation_constraint)

    for joint_name, joint_position in zip(goal.joint_names, goal.joint_positions):
        joint_constraint = JointConstraint()
        joint_constraint.joint_name = joint_name
        joint_constraint.position = joint_position
        joint_constraint.tolerance_above = config.home_joint_tolerance_rad
        joint_constraint.tolerance_below = config.home_joint_tolerance_rad
        joint_constraint.weight = 1.0
        constraints.joint_constraints.append(joint_constraint)
    request.goal_constraints.append(constraints)

    move_group_goal = MoveGroup.Goal()
    move_group_goal.request = request
    move_group_goal.planning_options.plan_only = False
    move_group_goal.planning_options.replan = False
    return move_group_goal


class UR5eMotionServer(Node):
    def __init__(self):
        super().__init__("ur5e_motion_server")
        self.declare_parameter("hardware_enabled", False)
        self.declare_parameter("motion_enabled", False)
        self.declare_parameter("safety_setup_confirmed", False)
        self.declare_parameter("planning_scene_confirmed", False)
        self.declare_parameter("robot_frame_id", "base_link")
        self.declare_parameter("planning_group", "ur_manipulator")
        self.declare_parameter("end_effector_link", "tool_tcp")
        self.declare_parameter("workspace_bounds", [0.0] * 6)
        self.declare_parameter("table_plane_z", -0.095)
        self.declare_parameter("camera_stand_x", 0.3235)
        self.declare_parameter("camera_stand_y", 0.508)
        self.declare_parameter("camera_stand_diameter", 0.01)
        self.declare_parameter("camera_stand_z_min", -0.095)
        self.declare_parameter("camera_stand_z_max", 0.570)
        self.declare_parameter(
            "camera_housing_center",
            [0.112, 0.555, 0.645],
        )
        self.declare_parameter("camera_housing_size", [0.1, 0.1, 0.1])
        self.declare_parameter("max_velocity_scaling", 0.1)
        self.declare_parameter("acceleration_scaling", 0.05)
        self.declare_parameter("position_tolerance_m", 0.005)
        self.declare_parameter("orientation_tolerance_rad", 0.05)
        self.declare_parameter("planning_time_sec", 5.0)
        self.declare_parameter(
            "home_joint_names",
            [
                "shoulder_pan_joint",
                "shoulder_lift_joint",
                "elbow_joint",
                "wrist_1_joint",
                "wrist_2_joint",
                "wrist_3_joint",
            ],
        )
        self.declare_parameter("home_joint_tolerance_rad", 0.05)

        self.callback_group = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.busy = False
        self.active_move_goal_handle = None
        self.apply_planning_scene = self.create_client(
            ApplyPlanningScene,
            "/apply_planning_scene",
            callback_group=self.callback_group,
        )
        self.move_group = ActionClient(
            self,
            MoveGroup,
            "/move_action",
            callback_group=self.callback_group,
        )
        self.server = ActionServer(
            self,
            MoveToPose,
            "motion/move_to_pose",
            execute_callback=self.execute,
            goal_callback=self.accept_goal,
            cancel_callback=self.accept_cancel,
            callback_group=self.callback_group,
        )
        self.ready_publisher = self.create_publisher(
            Bool,
            "robot_ready",
            10,
        )
        self.create_timer(0.5, self.publish_readiness)
        self.get_logger().warning(
            "Hardware motion adapter is isolated. Real movement requires explicit "
            "launch gates and measured workspace configuration."
        )

    def publish_readiness(self):
        config = self.configuration()
        workspace = config.workspace_bounds
        ready = (
            config.hardware_enabled
            and config.motion_enabled
            and config.safety_setup_confirmed
            and config.planning_scene_confirmed
            and len(workspace) == 6
            and all(math.isfinite(value) for value in workspace)
            and workspace[0] < workspace[1]
            and workspace[2] < workspace[3]
            and workspace[4] < workspace[5]
            and self.move_group.server_is_ready()
            and self.apply_planning_scene.service_is_ready()
        )
        message = Bool()
        message.data = ready
        self.ready_publisher.publish(message)

    def configuration(self):
        return MotionConfiguration(
            hardware_enabled=bool(self.get_parameter("hardware_enabled").value),
            motion_enabled=bool(self.get_parameter("motion_enabled").value),
            safety_setup_confirmed=bool(
                self.get_parameter("safety_setup_confirmed").value
            ),
            planning_scene_confirmed=bool(
                self.get_parameter("planning_scene_confirmed").value
            ),
            robot_frame_id=str(self.get_parameter("robot_frame_id").value),
            planning_group=str(self.get_parameter("planning_group").value),
            end_effector_link=str(self.get_parameter("end_effector_link").value),
            workspace_bounds=tuple(
                float(value)
                for value in self.get_parameter("workspace_bounds").value
            ),
            table_plane_z=float(self.get_parameter("table_plane_z").value),
            camera_stand_x=float(self.get_parameter("camera_stand_x").value),
            camera_stand_y=float(self.get_parameter("camera_stand_y").value),
            camera_stand_diameter=float(
                self.get_parameter("camera_stand_diameter").value
            ),
            camera_stand_z_min=float(
                self.get_parameter("camera_stand_z_min").value
            ),
            camera_stand_z_max=float(
                self.get_parameter("camera_stand_z_max").value
            ),
            camera_housing_center=tuple(
                float(value)
                for value in self.get_parameter("camera_housing_center").value
            ),
            camera_housing_size=tuple(
                float(value)
                for value in self.get_parameter("camera_housing_size").value
            ),
            max_velocity_scaling=float(
                self.get_parameter("max_velocity_scaling").value
            ),
            acceleration_scaling=float(
                self.get_parameter("acceleration_scaling").value
            ),
            position_tolerance_m=float(
                self.get_parameter("position_tolerance_m").value
            ),
            orientation_tolerance_rad=float(
                self.get_parameter("orientation_tolerance_rad").value
            ),
            planning_time_sec=float(self.get_parameter("planning_time_sec").value),
            home_joint_names=tuple(
                self.get_parameter("home_joint_names").value
            ),
            home_joint_tolerance_rad=float(
                self.get_parameter("home_joint_tolerance_rad").value
            ),
        )

    def accept_goal(self, goal):
        with self.lock:
            if self.busy:
                self.get_logger().warning("Rejecting motion goal: adapter is busy.")
                return GoalResponse.REJECT
            try:
                make_move_group_goal(goal, self.configuration())
            except (TypeError, ValueError) as error:
                self.get_logger().warning(f"Rejecting motion goal: {error}")
                return GoalResponse.REJECT
            if not self.move_group.server_is_ready():
                self.get_logger().error("Rejecting motion goal: MoveIt is unavailable.")
                return GoalResponse.REJECT
            if not self.apply_planning_scene.service_is_ready():
                self.get_logger().error(
                    "Rejecting motion goal: MoveIt planning-scene service is unavailable."
                )
                return GoalResponse.REJECT
            self.busy = True
            return GoalResponse.ACCEPT

    def accept_cancel(self, goal_handle):
        if goal_handle.status in (
            GoalStatus.STATUS_ACCEPTED,
            GoalStatus.STATUS_EXECUTING,
        ):
            with self.lock:
                move_goal_handle = self.active_move_goal_handle
            if move_goal_handle is not None:
                move_goal_handle.cancel_goal_async()
            return CancelResponse.ACCEPT
        return CancelResponse.REJECT

    async def execute(self, action_goal_handle):
        result = MoveToPose.Result()
        try:
            config = self.configuration()
            goal = make_move_group_goal(
                action_goal_handle.request,
                config,
            )
            scene_request = ApplyPlanningScene.Request()
            scene_request.scene = make_environment_collision_scene(config)
            scene_response = await self.apply_planning_scene.call_async(
                scene_request
            )
            if not scene_response.success:
                raise RuntimeError("MoveIt rejected the table collision plane.")
            if action_goal_handle.is_cancel_requested:
                result.error_code = MoveToPose.Result.CANCELLED
                result.message = "Motion was cancelled before planning."
                action_goal_handle.canceled()
                return result

            move_goal_handle = await self.move_group.send_goal_async(
                goal,
                feedback_callback=lambda update: self.publish_feedback(
                    action_goal_handle,
                    update.feedback.state,
                ),
            )
            if not move_goal_handle.accepted:
                result.error_code = MoveToPose.Result.EXECUTION_FAILED
                result.message = "MoveIt rejected the execution request."
                action_goal_handle.abort()
                return result

            with self.lock:
                self.active_move_goal_handle = move_goal_handle
            if action_goal_handle.is_cancel_requested:
                await move_goal_handle.cancel_goal_async()
            move_result = await move_goal_handle.get_result_async()
            if move_result.status == GoalStatus.STATUS_CANCELED:
                result.error_code = MoveToPose.Result.CANCELLED
                result.message = "MoveIt execution was cancelled."
                action_goal_handle.canceled()
                return result
            if (
                move_result.status == GoalStatus.STATUS_SUCCEEDED
                and move_result.result.error_code.val == MoveItErrorCodes.SUCCESS
            ):
                result.success = True
                result.error_code = MoveToPose.Result.OK
                result.message = "MoveIt execution completed."
                action_goal_handle.succeed()
                return result

            result.error_code = MoveToPose.Result.EXECUTION_FAILED
            result.message = (
                "MoveIt execution failed: "
                f"{move_result.result.error_code.val} "
                f"{move_result.result.error_code.message}"
            )
            action_goal_handle.abort()
            return result
        except (RuntimeError, ValueError, TypeError) as error:
            result.error_code = MoveToPose.Result.EXECUTION_FAILED
            result.message = f"Motion adapter failed: {error}"
            self.get_logger().error(result.message)
            action_goal_handle.abort()
            return result
        finally:
            with self.lock:
                self.active_move_goal_handle = None
                self.busy = False

    @staticmethod
    def publish_feedback(action_goal_handle, phase):
        feedback = MoveToPose.Feedback()
        feedback.phase = phase or "PLANNING_OR_EXECUTING"
        feedback.progress = 0.0
        action_goal_handle.publish_feedback(feedback)


def main(args=None):
    rclpy.init(args=args)
    node = UR5eMotionServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
