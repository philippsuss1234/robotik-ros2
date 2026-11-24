"""Opt-in SetGripper action server for a Robotiq 2F-85 via the URCap socket."""

import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from project_interfaces.action import SetGripper
from project_hardware.robotiq_urcap_client import RobotiqUrCapClient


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
        self.busy = False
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
        host = str(self.get_parameter("robot_ip").value).strip()
        port = int(self.get_parameter("port").value)
        socket_timeout = float(self.get_parameter("socket_timeout_sec").value)
        operation_timeout = float(
            self.get_parameter("operation_timeout_sec").value
        )
        poll_period = float(self.get_parameter("poll_period_sec").value)
        speed = int(self.get_parameter("speed").value)
        client = RobotiqUrCapClient(host, port, socket_timeout)

        try:
            with client:
                status = client.get_var("STA")
                if status != 3:
                    raise RuntimeError(
                        f"Robotiq gripper is not active (URCap STA={status}); "
                        "activate it from the teach pendant first."
                    )
                fault = client.get_var("FLT")
                if fault != 0:
                    raise RuntimeError(
                        f"Robotiq gripper reports fault FLT={fault}."
                    )

                if goal_handle.is_cancel_requested:
                    return self.cancel_goal(goal_handle, result)

                client.set_var("POS", position)
                client.set_var("SPE", speed)
                client.set_var(
                    "FOR",
                    round(255 * request.force_fraction),
                )
                client.set_var("GTO", 1)

                deadline = time.monotonic() + operation_timeout
                while time.monotonic() < deadline:
                    feedback = SetGripper.Feedback()
                    feedback.phase = phase
                    feedback.progress = 0.0
                    goal_handle.publish_feedback(feedback)

                    if goal_handle.is_cancel_requested:
                        return self.cancel_goal(goal_handle, result, client)

                    object_status = client.get_var("OBJ")
                    current_position = client.get_var("POS")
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

    @staticmethod
    def cancel_goal(goal_handle, result, client=None):
        if client is not None:
            client.set_var("GTO", 0)
        result.success = False
        result.error_code = SetGripper.Result.CANCELLED
        result.message = "Robotiq gripper cancellation was requested."
        goal_handle.canceled()
        return result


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
