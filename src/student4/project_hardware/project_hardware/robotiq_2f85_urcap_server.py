"""Opt-in SetGripper action server for a Robotiq 2F-85 via the URCap socket."""

import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

from project_interfaces.action import SetGripper
from project_hardware.robotiq_urcap_client import RobotiqUrCapClient

GRIPPER_JOINT_NAME = "robotiq_85_left_knuckle_joint"
# Matches the Robotiq 2F-85 state range and closed angle in its robot description.
GRIPPER_RAW_OPEN_POSITION = 3
GRIPPER_RAW_CLOSED_POSITION = 230
GRIPPER_CLOSED_POSITION_RAD = 0.7929


def raw_position_to_joint_position(raw_position: int) -> float:
    if not 0 <= raw_position <= 255:
        raise ValueError(
            f"Robotiq returned an invalid position POS={raw_position}."
        )
    calibrated_position = min(
        max(raw_position, GRIPPER_RAW_OPEN_POSITION),
        GRIPPER_RAW_CLOSED_POSITION,
    )
    return (
        (calibrated_position - GRIPPER_RAW_OPEN_POSITION)
        / (GRIPPER_RAW_CLOSED_POSITION - GRIPPER_RAW_OPEN_POSITION)
        * GRIPPER_CLOSED_POSITION_RAD
    )


class Robotiq2F85UrCapServer(Node):
    def __init__(self):
        super().__init__("robotiq_2f85_urcap_server")
        self.declare_parameter("hardware_enabled", False)
        self.declare_parameter("gripper_enabled", False)
        self.declare_parameter("robot_ip", "")
        self.declare_parameter("port", 63352)
        self.declare_parameter("socket_timeout_sec", 1.0)
        self.declare_parameter("operation_timeout_sec", 10.0)
        self.declare_parameter("poll_period_sec", 0.1)
        self.declare_parameter("speed", 128)

        self.callback_group = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.client_lock = threading.Lock()
        self.client = None
        self.busy = False
        self.last_feedback_error = None
        self.joint_state_publisher = self.create_publisher(
            JointState,
            "/joint_states",
            10,
        )
        self.ready_publisher = self.create_publisher(
            Bool,
            "gripper_ready",
            10,
        )
        poll_period = float(self.get_parameter("poll_period_sec").value)
        if not math.isfinite(poll_period) or poll_period <= 0.0:
            raise ValueError("poll_period_sec must be positive and finite.")
        self.feedback_timer = self.create_timer(
            poll_period,
            self.publish_joint_state,
            callback_group=self.callback_group,
        )
        self.server = ActionServer(
            self,
            SetGripper,
            "gripper/set_state",
            execute_callback=self.execute,
            goal_callback=self.accept_goal,
            cancel_callback=self.accept_cancel,
            callback_group=self.callback_group,
        )
        self.get_logger().warning(
            "Robotiq 2F-85 adapter is opt-in. It does not activate the gripper; "
            "the Robotiq URCap must already be running on the controller."
        )

    def _ensure_client_connected(self):
        if self.client is None:
            self.client = RobotiqUrCapClient(
                str(self.get_parameter("robot_ip").value).strip(),
                int(self.get_parameter("port").value),
                float(self.get_parameter("socket_timeout_sec").value),
            )
            self.client.connect()
        return self.client

    def _reset_client(self):
        if self.client is not None:
            self.client.close()
            self.client = None

    def get_var(self, name):
        with self.client_lock:
            try:
                client = self._ensure_client_connected()
                return client.get_var(name)
            except (OSError, RuntimeError, UnicodeError, ValueError):
                self._reset_client()
                raise

    def set_var(self, name, value):
        with self.client_lock:
            try:
                client = self._ensure_client_connected()
                client.set_var(name, value)
            except (OSError, RuntimeError, UnicodeError, ValueError):
                self._reset_client()
                raise

    def publish_joint_state(self):
        if not (
            bool(self.get_parameter("hardware_enabled").value)
            and bool(self.get_parameter("gripper_enabled").value)
        ):
            self.publish_readiness(False)
            return

        try:
            status = self.get_var("STA")
            if status != 3:
                raise RuntimeError(
                    f"Robotiq gripper is not active (URCap STA={status})."
                )
            fault = self.get_var("FLT")
            if fault != 0:
                raise RuntimeError(
                    f"Robotiq gripper reports fault FLT={fault}."
                )
            raw_position = self.get_var("POS")
            joint_position = raw_position_to_joint_position(raw_position)
        except (OSError, RuntimeError, UnicodeError, ValueError) as error:
            self.publish_readiness(False)
            message = f"Robotiq joint-state feedback unavailable: {error}"
            if message != self.last_feedback_error:
                self.get_logger().error(message)
                self.last_feedback_error = message
            return

        self.publish_readiness(True)
        joint_state = JointState()
        joint_state.header.stamp = self.get_clock().now().to_msg()
        joint_state.name = [GRIPPER_JOINT_NAME]
        joint_state.position = [joint_position]
        self.joint_state_publisher.publish(joint_state)
        if self.last_feedback_error is not None:
            self.get_logger().info("Robotiq joint-state feedback recovered.")
            self.last_feedback_error = None

    def publish_readiness(self, ready):
        message = Bool()
        message.data = ready
        self.ready_publisher.publish(message)

    def accept_goal(self, goal):
        with self.lock:
            if self.busy:
                self.get_logger().warning("Rejecting gripper goal: adapter is busy.")
                return GoalResponse.REJECT
            if not (
                bool(self.get_parameter("hardware_enabled").value)
                and bool(self.get_parameter("gripper_enabled").value)
            ):
                self.get_logger().warning(
                    "Rejecting gripper goal: hardware or gripper is disabled."
                )
                return GoalResponse.REJECT
            if not str(self.get_parameter("robot_ip").value).strip():
                self.get_logger().error(
                    "Rejecting gripper goal: robot_ip is not configured."
                )
                return GoalResponse.REJECT
            if goal.mock_mode:
                self.get_logger().warning(
                    "Rejecting mock goal at the physical gripper adapter."
                )
                return GoalResponse.REJECT
            if goal.command not in (SetGripper.Goal.OPEN, SetGripper.Goal.CLOSE):
                self.get_logger().warning("Rejecting unknown gripper command.")
                return GoalResponse.REJECT
            if (
                not math.isfinite(goal.force_fraction)
                or not 0.0 <= goal.force_fraction <= 1.0
            ):
                self.get_logger().warning(
                    "Rejecting gripper goal: force_fraction must be in [0, 1]."
                )
                return GoalResponse.REJECT
            if not self.valid_configuration():
                self.get_logger().error(
                    "Rejecting gripper goal: URCap connection parameters are invalid."
                )
                return GoalResponse.REJECT
            self.busy = True
            return GoalResponse.ACCEPT

    def valid_configuration(self):
        port = int(self.get_parameter("port").value)
        socket_timeout = float(self.get_parameter("socket_timeout_sec").value)
        operation_timeout = float(
            self.get_parameter("operation_timeout_sec").value
        )
        poll_period = float(self.get_parameter("poll_period_sec").value)
        speed = int(self.get_parameter("speed").value)
        return (
            1 <= port <= 65535
            and math.isfinite(socket_timeout)
            and socket_timeout > 0.0
            and math.isfinite(operation_timeout)
            and operation_timeout > 0.0
            and math.isfinite(poll_period)
            and poll_period > 0.0
            and 0 <= speed <= 255
        )

    def accept_cancel(self, goal_handle):
        return CancelResponse.ACCEPT

    def execute(self, goal_handle):
        result = SetGripper.Result()
        request = goal_handle.request
        position = 0 if request.command == SetGripper.Goal.OPEN else 255
        phase = "OPENING" if position == 0 else "CLOSING"
        expected_object_status = (1, 3) if position == 0 else (2, 3)
        operation_timeout = float(
            self.get_parameter("operation_timeout_sec").value
        )
        poll_period = float(self.get_parameter("poll_period_sec").value)
        speed = int(self.get_parameter("speed").value)

        try:
            status = self.get_var("STA")
            if status != 3:
                raise RuntimeError(
                    f"Robotiq gripper is not active (URCap STA={status}); "
                    "activate it from the teach pendant first."
                )
            fault = self.get_var("FLT")
            if fault != 0:
                raise RuntimeError(
                    f"Robotiq gripper reports fault FLT={fault}."
                )

            if goal_handle.is_cancel_requested:
                return self.cancel_goal(goal_handle, result)

            self.set_var("POS", position)
            self.set_var("SPE", speed)
            self.set_var(
                "FOR",
                round(255 * request.force_fraction),
            )
            self.set_var("GTO", 1)

            deadline = time.monotonic() + operation_timeout
            while time.monotonic() < deadline:
                feedback = SetGripper.Feedback()
                feedback.phase = phase
                feedback.progress = 0.0
                goal_handle.publish_feedback(feedback)

                if goal_handle.is_cancel_requested:
                    return self.cancel_goal(
                        goal_handle,
                        result,
                        stop_motion=True,
                    )

                object_status = self.get_var("OBJ")
                current_position = self.get_var("POS")
                if object_status in expected_object_status:
                    if not 0 <= current_position <= 255:
                        raise RuntimeError(
                            "Robotiq URCap returned an invalid position "
                            f"POS={current_position}."
                        )
                    result.success = True
                    result.error_code = SetGripper.Result.OK
                    result.message = (
                        f"Robotiq 2F-85 {phase.lower()} completed "
                        f"(POS={current_position}, OBJ={object_status})."
                    )
                    goal_handle.succeed()
                    return result
                if object_status != 0:
                    raise RuntimeError(
                        "Robotiq URCap returned unexpected "
                        f"OBJ={object_status} while {phase.lower()}."
                    )
                time.sleep(poll_period)

            raise TimeoutError(
                f"Robotiq 2F-85 {phase.lower()} timed out after "
                f"{operation_timeout:g} seconds."
            )
        except (
            OSError,
            RuntimeError,
            UnicodeError,
            ValueError,
            TimeoutError,
        ) as error:
            result.success = False
            result.error_code = SetGripper.Result.EXECUTION_FAILED
            result.message = f"Robotiq URCap adapter failed: {error}"
            self.get_logger().error(result.message)
            goal_handle.abort()
            return result
        finally:
            with self.lock:
                self.busy = False

    def cancel_goal(self, goal_handle, result, stop_motion=False):
        if stop_motion:
            try:
                self.set_var("GTO", 0)
            except (OSError, RuntimeError, UnicodeError, ValueError) as error:
                self.get_logger().error(
                    f"Failed to stop Robotiq motion after cancellation: {error}"
                )
        result.success = False
        result.error_code = SetGripper.Result.CANCELLED
        result.message = "Robotiq gripper cancellation was requested."
        goal_handle.canceled()
        return result

    def destroy_node(self):
        with self.client_lock:
            self._reset_client()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Robotiq2F85UrCapServer()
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
