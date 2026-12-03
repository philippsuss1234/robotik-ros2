import socket
import threading

import pytest

import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

from project_hardware.robotiq_2f85_urcap_server import (
    GRIPPER_JOINT_NAME,
    Robotiq2F85UrCapServer,
    raw_position_to_joint_position,
)
from project_hardware.robotiq_urcap_client import RobotiqUrCapClient


class FakeUrCap:
    def __init__(self, responses):
        self.responses = iter(responses)
        self.commands = []
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.bind(("127.0.0.1", 0))
        self.server.listen(1)
        self.port = self.server.getsockname()[1]
        self.thread = threading.Thread(target=self.serve)
        self.thread.start()

    def serve(self):
        try:
            connection, _ = self.server.accept()
            with connection:
                buffer = b""
                while True:
                    chunk = connection.recv(1024)
                    if not chunk:
                        break
                    buffer += chunk
                    while b"\n" in buffer:
                        line, buffer = buffer.split(b"\n", 1)
                        command = line.decode("ascii")
                        self.commands.append(command)
                        response = next(self.responses)
                        connection.sendall((response + "\n").encode("ascii"))
        finally:
            self.server.close()

    def finish(self):
        self.thread.join(timeout=2.0)
        assert not self.thread.is_alive()


def test_urcap_client_reads_variables_and_requires_acknowledged_writes():
    fake = FakeUrCap(["STA 3", "ack"])
    with RobotiqUrCapClient("127.0.0.1", fake.port) as client:
        assert client.get_var("STA") == 3
        client.set_var("GTO", 1)
    fake.finish()

    assert fake.commands == ["GET STA", "SET GTO 1"]


@pytest.mark.parametrize(
    "response",
    ["nack", "GTO 1", "unexpected response"],
)
def test_urcap_client_rejects_unexpected_write_responses(response):
    fake = FakeUrCap([response])
    with RobotiqUrCapClient("127.0.0.1", fake.port) as client:
        with pytest.raises(RuntimeError, match="rejected SET GTO"):
            client.set_var("GTO", 1)
    fake.finish()


def test_urcap_client_rejects_malformed_read_response():
    fake = FakeUrCap(["POS invalid"])
    with RobotiqUrCapClient("127.0.0.1", fake.port) as client:
        with pytest.raises(ValueError, match="non-integer"):
            client.get_var("POS")
    fake.finish()


@pytest.mark.parametrize(
    ("raw_position", "expected_joint_position"),
    [
        (0, 0.0),
        (3, 0.0),
        (116, 0.394704),
        (230, 0.7929),
        (255, 0.7929),
    ],
)
def test_urcap_position_is_converted_to_robotiq_joint_angle(
    raw_position,
    expected_joint_position,
):
    assert raw_position_to_joint_position(raw_position) == pytest.approx(
        expected_joint_position,
        abs=1e-6,
    )


@pytest.mark.parametrize("raw_position", [-1, 256])
def test_urcap_position_conversion_rejects_out_of_range_values(raw_position):
    with pytest.raises(ValueError, match="invalid position"):
        raw_position_to_joint_position(raw_position)


def test_active_gripper_position_is_published_for_robot_state():
    fake = FakeUrCap(["STA 3", "FLT 0", "POS 116"])
    was_initialized = rclpy.ok()
    if not was_initialized:
        rclpy.init()

    node = Robotiq2F85UrCapServer()
    received = []
    readiness = []
    node.create_subscription(JointState, "/joint_states", received.append, 10)
    node.create_subscription(Bool, "gripper_ready", readiness.append, 10)
    node.set_parameters([
        Parameter("hardware_enabled", value=True),
        Parameter("gripper_enabled", value=True),
        Parameter("robot_ip", value="127.0.0.1"),
        Parameter("port", value=fake.port),
    ])
    try:
        for _ in range(10):
            if received and readiness:
                break
            rclpy.spin_once(node, timeout_sec=0.1)

        assert received
        assert any(message.data for message in readiness)
        assert received[0].name == [GRIPPER_JOINT_NAME]
        assert received[0].position == pytest.approx([0.394704], abs=1e-6)
    finally:
        node.destroy_node()
        fake.finish()
        if not was_initialized:
            rclpy.shutdown()
