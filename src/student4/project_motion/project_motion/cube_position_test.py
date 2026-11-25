"""Operator-triggered, single-pose test for calibrated cube positions."""

import copy
import math

from action_msgs.msg import GoalStatus
from project_interfaces.action import MoveToPose
from project_interfaces.msg import PickTargetArray
from project_motion.vision_motion_planner import select_target
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String
from std_srvs.srv import Trigger


CALIBRATION_STATUS_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
MAX_VELOCITY_SCALING = 0.1


def calibration_is_complete(status):
    return status.startswith('Abgeschlossen (affin)')


def make_approach_goal(target, approach_clearance_m, velocity_scaling):
    if not math.isfinite(approach_clearance_m) or approach_clearance_m <= 0.0:
        raise ValueError('approach_clearance_m must be positive and finite.')
    if (
        not math.isfinite(velocity_scaling)
        or not 0.0 < velocity_scaling <= MAX_VELOCITY_SCALING
    ):
        raise ValueError('velocity_scaling must be in (0, 0.1].')

    goal = MoveToPose.Goal()
    goal.target = copy.deepcopy(target.grasp_pose)
    goal.target.pose.position.z += approach_clearance_m
    goal.detection_id = target.detection_id
    goal.velocity_scaling = velocity_scaling
    goal.mock_mode = False
    return goal


def inside_workspace(position, bounds):
    if len(bounds) != 6 or not all(math.isfinite(value) for value in bounds):
        return False
    x_min, x_max, y_min, y_max, z_min, z_max = bounds
    if not (x_min < x_max and y_min < y_max and z_min < z_max):
        return False
    return (
        x_min < position.x < x_max
        and y_min < position.y < y_max
        and z_min < position.z < z_max
    )


class CubePositionTest(Node):
    def __init__(self):
        super().__init__('cube_position_test')
        self.declare_parameter('robot_frame_id', 'base_link')
        self.declare_parameter('motion_action_name', '/hardware/motion/move_to_pose')
        self.declare_parameter('minimum_confidence', 0.70)
        self.declare_parameter('max_target_age_sec', 2.0)
        self.declare_parameter('future_tolerance_sec', 0.1)
        self.declare_parameter('approach_clearance_m', 0.10)
        self.declare_parameter('velocity_scaling', 0.1)
        self.declare_parameter(
            'workspace_bounds',
            [-0.060, 0.265, 0.200, 0.660, -0.095, 0.200],
        )

        self.robot_frame_id = str(self.get_parameter('robot_frame_id').value)
        self.motion_action_name = str(
            self.get_parameter('motion_action_name').value
        )
        self.minimum_confidence = float(
            self.get_parameter('minimum_confidence').value
        )
        self.max_target_age_sec = float(
            self.get_parameter('max_target_age_sec').value
        )
        self.future_tolerance_sec = float(
            self.get_parameter('future_tolerance_sec').value
        )
        self.approach_clearance_m = float(
            self.get_parameter('approach_clearance_m').value
        )
        self.velocity_scaling = float(
            self.get_parameter('velocity_scaling').value
        )
        self.workspace_bounds = tuple(
            float(value)
            for value in self.get_parameter('workspace_bounds').value
        )
        self.validate_parameters()

        self.calibration_complete = False
        self.latest_targets = None
        self.goal_pending = False
        self.goal_handle = None
        self.stop_requested = False
        self.active_detection_id = ''

        self.motion = ActionClient(
            self,
            MoveToPose,
            self.motion_action_name,
        )
        self.status_publisher = self.create_publisher(
            String,
            '/cube_position_test_status',
            10,
        )
        self.create_subscription(
            String,
            '/calibration_status',
            self.on_calibration_status,
            CALIBRATION_STATUS_QOS,
        )
        self.create_subscription(
            PickTargetArray,
            '/pick_targets',
            self.on_targets,
            10,
        )
        self.create_service(
            Trigger,
            '/move_to_cube_test',
            self.on_move_request,
        )
        self.create_service(
            Trigger,
            '/stop_cube_test',
            self.on_stop_request,
        )
        self.publish_status(
            'WAITING: complete camera calibration before requesting a move'
        )

    def validate_parameters(self):
        if not self.robot_frame_id or not self.motion_action_name:
            raise ValueError('robot_frame_id and motion_action_name must be set.')
        if not 0.0 <= self.minimum_confidence <= 1.0:
            raise ValueError('minimum_confidence must be in [0, 1].')
        if (
            not math.isfinite(self.max_target_age_sec)
            or self.max_target_age_sec <= 0.0
            or not math.isfinite(self.future_tolerance_sec)
            or self.future_tolerance_sec < 0.0
        ):
            raise ValueError('Target age limits must be finite and valid.')
        if len(self.workspace_bounds) != 6 or not all(
            math.isfinite(value) for value in self.workspace_bounds
        ):
            raise ValueError('workspace_bounds must contain six finite values.')
        x_min, x_max, y_min, y_max, z_min, z_max = self.workspace_bounds
        if not (x_min < x_max and y_min < y_max and z_min < z_max):
            raise ValueError('workspace_bounds must have min < max on each axis.')
        if (
            not math.isfinite(self.approach_clearance_m)
            or self.approach_clearance_m <= 0.0
        ):
            raise ValueError('approach_clearance_m must be positive and finite.')
        if (
            not math.isfinite(self.velocity_scaling)
            or not 0.0 < self.velocity_scaling <= MAX_VELOCITY_SCALING
        ):
            raise ValueError('velocity_scaling must be in (0, 0.1].')

    def on_calibration_status(self, message):
        self.calibration_complete = calibration_is_complete(message.data)
        if self.calibration_complete:
            self.publish_status('CALIBRATED: manual movement request is available')
        else:
            self.latest_targets = None
            self.publish_status(f'WAITING_CALIBRATION: {message.data}')

    def on_targets(self, message):
        if self.calibration_complete:
            self.latest_targets = message

    def on_move_request(self, request, response):
        del request
        if not self.calibration_complete:
            response.success = False
            response.message = 'Bewegung abgelehnt: Kamera-Kalibrierung ist nicht abgeschlossen.'
            self.publish_status(f'REJECTED: {response.message}')
            return response
        if self.goal_pending or self.goal_handle is not None:
            response.success = False
            response.message = 'Bewegung abgelehnt: Ein Bewegungsauftrag ist bereits aktiv.'
            self.publish_status(f'REJECTED: {response.message}')
            return response
        if self.latest_targets is None:
            response.success = False
            response.message = 'Bewegung abgelehnt: Es liegt noch keine Würfelerkennung vor.'
            self.publish_status(f'REJECTED: {response.message}')
            return response

        target, error = select_target(
            self.latest_targets,
            self.get_clock().now().nanoseconds,
            self.robot_frame_id,
            False,
            self.minimum_confidence,
            self.max_target_age_sec,
            self.future_tolerance_sec,
        )
        if error is not None:
            response.success = False
            response.message = f'Bewegung abgelehnt: {error}.'
            self.publish_status(f'REJECTED: {response.message}')
            return response

        if not self.motion.server_is_ready():
            response.success = False
            response.message = 'Bewegung abgelehnt: Hardware-Bewegungsserver ist nicht verfügbar.'
            self.publish_status(f'REJECTED: {response.message}')
            return response

        try:
            goal = make_approach_goal(
                target,
                self.approach_clearance_m,
                self.velocity_scaling,
            )
        except ValueError as error:
            response.success = False
            response.message = f'Bewegung abgelehnt: {error}'
            self.publish_status(f'REJECTED: {response.message}')
            return response

        if not inside_workspace(goal.target.pose.position, self.workspace_bounds):
            x_min, x_max, y_min, y_max, z_min, z_max = self.workspace_bounds
            position = goal.target.pose.position
            response.success = False
            response.message = (
                'Bewegung abgelehnt: TCP-Prüfziel '
                f'(x={position.x:.3f}, y={position.y:.3f}, z={position.z:.3f}) m '
                'liegt außerhalb des Arbeitsraums '
                f'(x: {x_min:.3f} < x < {x_max:.3f}, '
                f'y: {y_min:.3f} < y < {y_max:.3f}, '
                f'z: {z_min:.3f} < z < {z_max:.3f} m).'
            )
            self.publish_status(f'REJECTED: {response.message}')
            return response

        goal.target.header.stamp = self.get_clock().now().to_msg()
        self.active_detection_id = target.detection_id
        self.goal_pending = True
        try:
            future = self.motion.send_goal_async(goal)
        except RuntimeError as error:
            self.goal_pending = False
            response.success = False
            response.message = f'Bewegungsauftrag konnte nicht gesendet werden: {error}'
            self.publish_status(f'FAILED: {response.message}')
            return response
        future.add_done_callback(self.on_goal_response)
        self.publish_status(
            f'REQUESTED: detection={target.detection_id}; '
            f'TCP=({goal.target.pose.position.x:.3f}, '
            f'{goal.target.pose.position.y:.3f}, '
            f'{goal.target.pose.position.z:.3f}) m; '
            'Greifer bleibt unberührt.'
        )
        response.success = True
        response.message = (
            'Einzelbewegung zum Prüfpunkt angefordert; '
            'der Roboter hält dort, der Greifer wird nicht angesteuert.'
        )
        return response

    def on_stop_request(self, request, response):
        del request
        if self.goal_handle is None and not self.goal_pending:
            response.success = False
            response.message = 'Es ist keine Bewegung aktiv.'
            return response

        self.stop_requested = True
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        response.success = True
        response.message = (
            'Software-Abbruch angefordert; dies ist kein Not-Halt.'
        )
        self.publish_status('STOP_REQUESTED: Software-Abbruch angefordert')
        return response

    def on_goal_response(self, future):
        self.goal_pending = False
        try:
            handle = future.result()
        except RuntimeError as error:
            self.stop_requested = False
            self.publish_status(f'FAILED: Bewegungsauftrag fehlgeschlagen: {error}')
            return

        if not handle.accepted:
            self.stop_requested = False
            self.publish_status(
                'REJECTED: Hardware-Bewegungsserver hat das Ziel abgelehnt; '
                'Freigaben oder Ziel prüfen.'
            )
            return

        self.goal_handle = handle
        if self.stop_requested:
            handle.cancel_goal_async()
        result_future = handle.get_result_async()
        result_future.add_done_callback(self.on_motion_result)

    def on_motion_result(self, future):
        self.goal_handle = None
        try:
            result = future.result()
        except RuntimeError as error:
            self.stop_requested = False
            self.publish_status(f'FAILED: Bewegungsergebnis nicht verfügbar: {error}')
            return

        if self.stop_requested:
            self.stop_requested = False
            if result.status == GoalStatus.STATUS_CANCELED:
                self.publish_status(
                    'CANCELLED: Bewegungsabbruch quittiert; Not-Halt bleibt separat.'
                )
            elif (
                result.status == GoalStatus.STATUS_SUCCEEDED
                and result.result.success
            ):
                self.publish_status(
                    'SUCCEEDED: Ziel wurde vor dem Abbruch erreicht; '
                    'Greifer blieb unberührt.'
                )
            else:
                self.publish_status(
                    f'FAILED: Bewegungsabbruch nicht bestätigt '
                    f'(Action-Status {result.status}).'
                )
            return

        succeeded = (
            result.status == GoalStatus.STATUS_SUCCEEDED
            and result.result.success
            and result.result.error_code == MoveToPose.Result.OK
        )
        if succeeded:
            self.publish_status(
                f'SUCCEEDED: TCP steht am Prüfpunkt über detection='
                f'{self.active_detection_id}; kein Greifen oder Ablegen ausgeführt.'
            )
        else:
            self.publish_status(f'FAILED: {result.result.message}')

    def publish_status(self, text):
        message = String()
        message.data = text
        self.status_publisher.publish(message)
        self.get_logger().info(text)


def main(args=None):
    rclpy.init(args=args)
    node = CubePositionTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
