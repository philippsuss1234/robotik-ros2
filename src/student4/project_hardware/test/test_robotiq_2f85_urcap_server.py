import socket
import threading

import pytest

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
