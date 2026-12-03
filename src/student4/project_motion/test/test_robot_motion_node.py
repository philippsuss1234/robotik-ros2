import time

import rclpy
from project_interfaces.action import SetGripper
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, String

from project_motion.robot_motion_node import RobotMotionNode


class GripperActionProbe(Node):
    def __init__(self):
        super().__init__("gripper_action_probe")
        self.goals = []
        self.server = ActionServer(
            self,
            SetGripper,
            "gripper/set_state",
            execute_callback=self.execute,
        )

    def execute(self, goal_handle):
        self.goals.append(goal_handle.request)
        result = SetGripper.Result()
        result.success = True
        result.error_code = SetGripper.Result.OK
        result.message = "completed"
        goal_handle.succeed()
        return result


def test_hardware_gripper_command_uses_real_action_goal_and_reports_result():
    was_initialized = rclpy.ok()
    if not was_initialized:
        rclpy.init()

    adapter = RobotMotionNode()
    adapter.set_parameters([Parameter("mock_mode", value=False)])
    gripper = GripperActionProbe()
    observer = Node("gripper_action_observer")
    statuses = []
    stopped = []
    observer.create_subscription(
        String, "/gripper_status", lambda message: statuses.append(message.data), 10
    )
    observer.create_subscription(
        Bool, "/gripper_stopped", stopped.append, 10
    )
    executor = MultiThreadedExecutor(num_threads=3)
    for node in (adapter, gripper, observer):
        executor.add_node(node)

    try:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not adapter.gripper.server_is_ready():
            executor.spin_once(timeout_sec=0.05)
        assert adapter.gripper.server_is_ready()

        adapter.on_gripper_command(String(data="OPEN"))
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not statuses:
            executor.spin_once(timeout_sec=0.05)

        assert len(gripper.goals) == 1
        assert gripper.goals[0].command == SetGripper.Goal.OPEN
        assert not gripper.goals[0].mock_mode
        assert statuses[-1] == "SUCCEEDED"
        assert stopped[-1].data
    finally:
        executor.shutdown()
        for node in (adapter, gripper, observer):
            executor.remove_node(node)
            node.destroy_node()
        if not was_initialized:
            rclpy.shutdown()


def test_hardware_readiness_callbacks_record_heartbeat_times():
    was_initialized = rclpy.ok()
    if not was_initialized:
        rclpy.init()

    adapter = RobotMotionNode()
    try:
        adapter.hardware_motion_ready_callback(Bool(data=True))
        adapter.hardware_gripper_ready_callback(Bool(data=True))

        assert adapter.hardware_motion_ready_last_seen is not None
        assert adapter.hardware_gripper_ready_last_seen is not None
    finally:
        adapter.destroy_node()
        if not was_initialized:
            rclpy.shutdown()
