"""Private local stream between the desktop and its ROS simulation container."""

import json
import socket
from pathlib import Path
from tempfile import TemporaryDirectory

SOCKET = "mujoco.sock"
INITIAL_STATE = "initial.json"
MAX_BUFFER = 1024 * 1024


class SimLink:
    def __init__(self, connection):
        self.socket = connection
        self.socket.setblocking(False)
        self.incoming = bytearray()
        self.outgoing = bytearray()
        self.eof = False

    @classmethod
    def connect(cls, directory):
        connection = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            connection.connect(str(directory / SOCKET))
        except OSError:
            connection.close()
            raise
        return cls(connection)

    def flush(self):
        while self.outgoing:
            try:
                sent = self.socket.send(self.outgoing)
            except BlockingIOError:
                return
            if not sent:
                raise ConnectionError("simulation connection closed while sending")
            del self.outgoing[:sent]

    def send(self, message):
        self.outgoing.extend(json.dumps(message, separators=(",", ":"), allow_nan=False).encode() + b"\n")
        if len(self.outgoing) > MAX_BUFFER:
            raise ConnectionError("simulation connection stalled")
        self.flush()

    def receive(self):
        while not self.eof:
            try:
                fragment = self.socket.recv(65536)
            except BlockingIOError:
                break
            if not fragment:
                self.eof = True
                break
            self.incoming.extend(fragment)
            if len(self.incoming) > MAX_BUFFER:
                raise ConnectionError("simulation message buffer exceeded its limit")
        messages = self.incoming.split(b"\n")
        self.incoming = messages.pop()
        return [json.loads(message) for message in messages]

    def close(self):
        self.socket.close()


class DesktopSession:
    def __init__(self, state):
        self.temp = TemporaryDirectory(prefix="b601-sim-", dir="/tmp")
        self.directory = Path(self.temp.name)
        self.listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.link = None
        try:
            (self.directory / INITIAL_STATE).write_text(json.dumps(state, allow_nan=False))
            self.listener.bind(str(self.directory / SOCKET))
            self.listener.listen(1)
            self.listener.setblocking(False)
        except (OSError, ValueError):
            self.close()
            raise

    def receive(self):
        if self.link is None:
            try:
                connection, _ = self.listener.accept()
            except BlockingIOError:
                return []
            self.link = SimLink(connection)
            self.listener.close()
        messages = self.link.receive()
        if not self.link.eof:
            self.link.flush()
        return messages

    def close(self):
        if self.link is not None:
            self.link.close()
        self.listener.close()
        self.temp.cleanup()
