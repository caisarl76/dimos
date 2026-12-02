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

"""Shared helpers for the G1 SONIC tests; fixtures built on them live in conftest.py.

The arm and delivery helpers stay in the fork.
"""

from collections.abc import Iterator
from contextlib import contextmanager
import threading
import time

import msgpack  # type: ignore[import-untyped]
import numpy as np
import zmq

from dimos.robot.unitree.g1.sonic_feedback import SonicFeedback, SonicReferenceGuard

# The longest a test waits for a condition. A loaded CI runner under coverage needs seconds for
# what takes milliseconds locally (a worker deploy took over 5 s); a passing test never waits it.
WAIT_S = 30.0


class ScriptedPeer:
    def __init__(self) -> None:
        self.ready = threading.Event()
        self.connected = threading.Event()
        self.stopping = threading.Event()
        self.pause_feedback = threading.Event()
        self.drop_pose_subscription = threading.Event()
        self.lock = threading.Lock()
        self.packets: list[bytes] = []
        # The Dex3 readings it reports; a test may set them before the skill measures them.
        self.left_hand_q = [0.1] * 7
        self.right_hand_q = [0.2] * 7
        self.error: Exception | None = None
        self.feedback_endpoint: str | None = None
        self.reference_endpoint: str | None = None
        self.thread = threading.Thread(target=self.run, daemon=True)

    def run(self) -> None:
        try:
            with zmq.Context() as ctx, ctx.socket(zmq.PUB) as pub, ctx.socket(zmq.SUB) as sub:
                pub.setsockopt(zmq.LINGER, 0)
                sub.setsockopt(zmq.LINGER, 0)
                sub.setsockopt(zmq.SUBSCRIBE, b"command")
                sub.setsockopt(zmq.SUBSCRIBE, b"pose")
                port = pub.bind_to_random_port("tcp://127.0.0.1")
                self.feedback_endpoint = f"tcp://127.0.0.1:{port}"
                self.ready.set()
                if not self.connected.wait(WAIT_S) or self.stopping.is_set():
                    return
                assert self.reference_endpoint is not None
                sub.connect(self.reference_endpoint)
                planner, epoch, accepted, index, next_feedback = True, 1, -1, 0, 0.0
                while not self.stopping.is_set():
                    if self.drop_pose_subscription.is_set():
                        sub.setsockopt(zmq.UNSUBSCRIBE, b"pose")
                        self.drop_pose_subscription.clear()
                    if sub.poll(3):
                        packet = sub.recv()
                        with self.lock:
                            self.packets.append(packet)
                        if packet.startswith(b"command"):
                            selected = bool(packet[-1])
                            if planner and not selected:
                                epoch += 1
                            planner = selected
                        elif not planner:
                            accepted = int(np.frombuffer(packet[1540:1548], dtype="<i8")[0])
                    now = time.monotonic()
                    if now >= next_feedback and not self.pause_feedback.is_set():
                        index += 1
                        pub.send(
                            b"g1_debug"
                            + msgpack.packb(
                                {
                                    "index": index,
                                    "ros_timestamp": 0.0,
                                    "body_q": [0.0] * 29,
                                    "body_dq": [0.0] * 29,
                                    "left_hand_q": self.left_hand_q,
                                    "left_hand_dq": [0.0] * 7,
                                    "right_hand_q": self.right_hand_q,
                                    "right_hand_dq": [0.0] * 7,
                                    "token_state": [0.125] * 64,
                                    "reference_guard": {
                                        "armed": not planner,
                                        "expired": False,
                                        "planner_selected": planner,
                                        "planner_confirmed": planner,
                                        "rearm_requires_planner": False,
                                        "accepted_index": accepted,
                                        "applied_index": accepted,
                                        "rejected": 0,
                                        "epoch": epoch,
                                        "age_ms": 0.0,
                                    },
                                }
                            )
                        )
                        next_feedback = now + 0.01
        except Exception as exc:
            self.error = exc
            self.ready.set()

    def snapshot(self) -> list[bytes]:
        with self.lock:
            return list(self.packets)


@contextmanager
def scripted_peer() -> Iterator[ScriptedPeer]:
    """A running ScriptedPeer; connect it by setting reference_endpoint, then connected."""
    peer = ScriptedPeer()
    peer.thread.start()
    try:
        assert peer.ready.wait(WAIT_S) and peer.error is None
        yield peer
    finally:
        peer.stopping.set()
        peer.connected.set()
        peer.thread.join(timeout=WAIT_S)
        assert not peer.thread.is_alive() and peer.error is None


def feedback(
    now: float,
    index: int = 100,
    *,
    planner: bool = True,
    epoch: int = 7,
    accepted: int = 41,
    applied: int | None = None,
) -> SonicFeedback:
    return SonicFeedback(
        index=index,
        source_timestamp=None,
        received_at=1000.0 + now,
        received_monotonic=now,
        body_q=(0.0,) * 29,
        body_dq=(0.0,) * 29,
        left_hand_q=(0.1,) * 7,
        left_hand_dq=(0.0,) * 7,
        right_hand_q=(0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7),
        right_hand_dq=(0.0,) * 7,
        token_state=(0.125,) * 64,
        reference_guard=SonicReferenceGuard(
            armed=not planner,
            expired=False,
            planner_selected=planner,
            planner_confirmed=planner,
            rearm_requires_planner=False,
            accepted_index=accepted,
            applied_index=accepted if applied is None else applied,
            rejected=0,
            epoch=epoch,
            age_ms=0.0,
        ),
    )


def pose_values(packet: bytes) -> np.ndarray:
    payload = packet[4 + 1280 :]
    return np.concatenate(
        [np.frombuffer(payload[:256], dtype="<f4"), np.frombuffer(payload[264:], dtype="<f4")]
    )
