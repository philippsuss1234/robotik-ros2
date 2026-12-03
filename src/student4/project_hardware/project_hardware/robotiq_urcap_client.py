"""TCP client for the Robotiq URCap ASCII socket protocol."""

import socket


class RobotiqUrCapClient:
    """Small synchronous client for the URCap variable API."""

    def __init__(self, host, port=63352, timeout_sec=1.0):
        self.host = host
        self.port = port
        self.timeout_sec = timeout_sec
        self.connection = None

    def connect(self):
        self.connection = socket.create_connection(
            (self.host, self.port),
            timeout=self.timeout_sec,
        )
        self.connection.settimeout(self.timeout_sec)

    def close(self):
        if self.connection is not None:
            self.connection.close()
            self.connection = None

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()

    def _request(self, command):
        if self.connection is None:
            raise RuntimeError("URCap socket is not connected")
        self.connection.sendall(f"{command}\n".encode("ascii"))
        response = self.connection.recv(1024).decode("ascii").strip()
        if not response:
            raise ConnectionError("URCap socket closed without a response")
        return response

    def get_var(self, name):
        response = self._request(f"GET {name}")
        fields = response.split()
        if len(fields) != 2 or fields[0] != name:
            raise ValueError(f"Unexpected URCap response to GET {name}: {response!r}")
        try:
            return int(fields[1])
        except ValueError as error:
            raise ValueError(
                f"URCap returned a non-integer value for {name}: {response!r}"
            ) from error

    def set_var(self, name, value):
        response = self._request(f"SET {name} {int(value)}")
        if response != "ack":
            raise RuntimeError(
                f"URCap rejected SET {name}; response was {response!r}"
            )
