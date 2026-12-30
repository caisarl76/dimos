# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""The console's link to the SONIC deploy: the only sender of reference, command and planner packets, and the
receiver of the deploy's `g1_debug` feedback.

The sender binds the reference port (the deploy connects to it). No method can send `stop=true`, and only
`send_engage` sends `start=true`; mode switches never start the deploy.
"""

from collections.abc import Callable, Sequence
import time
from typing import Any

import msgpack  # type: ignore[import-untyped]
import zmq

from dimos.robot.unitree.g1.sonic_reference import encode_command, encode_token_reference

REFERENCE_ENDPOINT = "tcp://127.0.0.1:5556"
FEEDBACK_ENDPOINT = "tcp://127.0.0.1:5557"
FEEDBACK_TOPIC = b"g1_debug"
PLANNER_TOPIC = b"planner"


class PortInUse(RuntimeError):  # noqa: N818
    """The reference port is already bound (another sender is running)."""


Go = Callable[[], bool]  # asked right before a socket write: False refuses the write


class DeployLink:
    def __init__(self, endpoint: str = REFERENCE_ENDPOINT) -> None:
        self.endpoint = endpoint
        self.frame_index = 0
        self._socket: Any = None

    def open(self) -> None:
        socket = zmq.Context.instance().socket(zmq.PUB)
        socket.setsockopt(zmq.LINGER, 0)
        try:
            socket.bind(self.endpoint)
        except zmq.ZMQError as exc:
            socket.close()
            if exc.errno == zmq.EADDRINUSE:
                raise PortInUse(f"{self.endpoint} is already bound") from exc
            raise
        self._socket = socket

    def _send(self, data: bytes) -> None:
        if self._socket is None:
            raise RuntimeError("DeployLink is not open")
        self._socket.send(data, zmq.NOBLOCK)

    def _write(self, data: bytes, go: Go | None) -> bool:
        """The packet is encoded. `go` is asked right before the socket write; when it says no, nothing is written
        and the answer is False (refused)."""
        if go is not None and not go():
            return False
        self._send(data)
        return True

    def send_pose(
        self, token: Sequence[float], hands: Sequence[float], go: Go | None = None
    ) -> bool:
        """One v4 reference: the 64-value token and 14 hand values (left 7, then right 7). The frame index counts up."""
        if len(hands) != 14:
            raise ValueError("hands must contain 14 values")
        data = encode_token_reference(
            token=token, left_hand=hands[:7], right_hand=hands[7:], frame_index=self.frame_index
        )
        written = self._write(data, go)
        self.frame_index += written
        return written

    def send_mode(self, planner: bool, go: Go | None = None) -> bool:
        """A mode-only command (start=false, stop=false)."""
        return self._write(encode_command(start=False, stop=False, planner=planner), go)

    def send_engage(self) -> None:
        """The only `start=true`: starts control in PLANNER mode."""
        self._send(encode_command(start=True, stop=False, planner=True))

    def send_planner(self, packet: bytes, go: Go | None = None) -> bool:
        if not packet.startswith(PLANNER_TOPIC):
            raise ValueError("not a planner packet")
        return self._write(packet, go)

    def close(self) -> None:
        if self._socket is not None:
            self._socket.close()
            self._socket = None

    def __enter__(self) -> "DeployLink":
        self.open()
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()


class FeedbackReceiver:
    """SUB on `g1_debug`. `poll` returns every new message, in order: (message, raw bytes, monotonic receive time)."""

    def __init__(self, endpoint: str = FEEDBACK_ENDPOINT) -> None:
        self._socket = zmq.Context.instance().socket(zmq.SUB)
        self._socket.setsockopt(zmq.LINGER, 0)
        self._socket.setsockopt(zmq.SUBSCRIBE, FEEDBACK_TOPIC)
        self._socket.connect(endpoint)

    def poll(self) -> list[tuple[dict[str, Any], bytes, float]]:
        out: list[tuple[dict[str, Any], bytes, float]] = []
        while True:
            try:
                raw = self._socket.recv(zmq.NOBLOCK)
            except zmq.Again:
                return out
            received = time.monotonic()
            try:
                message = msgpack.unpackb(raw[len(FEEDBACK_TOPIC) :], raw=False)
            except (msgpack.UnpackException, ValueError, TypeError):
                continue
            if isinstance(message, dict):
                out.append((message, bytes(raw), received))

    def close(self) -> None:
        self._socket.close()

    def __enter__(self) -> "FeedbackReceiver":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()
