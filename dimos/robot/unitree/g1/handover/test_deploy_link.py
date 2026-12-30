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

import json
from pathlib import Path
import socket
import time

import msgpack
import pytest
import zmq

from dimos.robot.unitree.g1.handover.deploy_link import DeployLink, FeedbackReceiver, PortInUse

GOLDEN = json.loads((Path(__file__).parent / "test_data" / "golden_link.json").read_text())
HEADER = 1280


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def subscriber(endpoint: str, topic: bytes = b""):
    sub = zmq.Context.instance().socket(zmq.SUB)
    sub.setsockopt(zmq.LINGER, 0)
    sub.setsockopt(zmq.SUBSCRIBE, topic)
    sub.connect(endpoint)
    return sub


def join(link: DeployLink, sub) -> None:
    """Send primer packets until the subscriber has connected (a PUB drops what it sends before)."""
    deadline = time.monotonic() + 5
    while not sub.poll(20):
        assert time.monotonic() < deadline
        link._send(b"primer")
    while sub.poll(100):
        sub.recv()


def drain(sub, n: int) -> list[bytes]:
    out = []
    while len(out) < n:
        assert sub.poll(2000), f"got {len(out)} of {n}"
        out.append(sub.recv())
    return out


def test_link_refuses_used_port():
    port = free_port()
    with DeployLink(f"tcp://127.0.0.1:{port}"):
        other = DeployLink(f"tcp://127.0.0.1:{port}")
        with pytest.raises(PortInUse):
            other.open()
        other.close()


def test_link_bytes_equal_native():
    endpoint = f"tcp://127.0.0.1:{free_port()}"
    token, left, right = GOLDEN["token"], GOLDEN["left_hand"], GOLDEN["right_hand"]
    with DeployLink(endpoint) as link:
        sub = subscriber(endpoint)
        try:
            join(link, sub)
            link.send_pose(token, left + right)
            link.send_pose(token, left + right)
            link.send_mode(planner=True)
            link.send_mode(planner=False)
            link.send_engage()
            got = drain(sub, 5)
        finally:
            sub.close()
    assert [g.hex() for g in got[:2]] == GOLDEN["poses_hex"]  # frame index 0, then 1
    assert got[2].hex() == GOLDEN["commands_hex"]["planner_mode"]
    assert got[3].hex() == GOLDEN["commands_hex"]["pose_mode"]
    assert got[4].hex() == GOLDEN["commands_hex"]["engage"]


def test_link_has_no_stop_path():
    endpoint = f"tcp://127.0.0.1:{free_port()}"
    planner = b"planner" + b"\0" * HEADER
    with DeployLink(endpoint) as link:
        sub = subscriber(endpoint)
        try:
            join(link, sub)
            link.send_pose([0.0] * 64, [0.0] * 14)
            for planner_flag in (True, False):
                link.send_mode(planner_flag)
            link.send_engage()
            link.send_planner(planner)
            with pytest.raises(ValueError):
                link.send_planner(b"command" + b"\0" * HEADER + bytes([0, 1, 0]))
            got = drain(sub, 5)
        finally:
            sub.close()
    commands = [g for g in got if g.startswith(b"command")]
    assert len(commands) == 3
    flags = [tuple(c[len(b"command") + HEADER :]) for c in commands]
    assert all(
        len(f) == 3 and f[1] == 0 for f in flags
    )  # (start, stop, planner): stop is 0 in every command
    assert [f[0] for f in flags] == [0, 0, 1]  # only the engage starts
    assert not hasattr(link, "send_stop")


def test_link_checks_input():
    with DeployLink(f"tcp://127.0.0.1:{free_port()}") as link:
        with pytest.raises(ValueError):
            link.send_pose([0.0] * 64, [0.0] * 13)
        with pytest.raises(ValueError):
            link.send_pose([float("nan")] * 64, [0.0] * 14)
        assert link.frame_index == 0  # a refused packet does not use an index
    with pytest.raises(RuntimeError):
        link.send_mode(True)  # closed


def test_feedback_receiver_returns_all_in_order():
    port = free_port()
    pub = zmq.Context.instance().socket(zmq.PUB)
    pub.setsockopt(zmq.LINGER, 0)
    pub.bind(f"tcp://127.0.0.1:{port}")
    try:
        with FeedbackReceiver(f"tcp://127.0.0.1:{port}") as receiver:
            deadline = time.monotonic() + 5
            seen = []
            while not seen:  # join: publish until the first one arrives
                assert time.monotonic() < deadline
                pub.send(b"g1_debug" + msgpack.packb({"index": 0}))
                time.sleep(0.02)
                seen = receiver.poll()
            time.sleep(0.1)
            receiver.poll()
            pub.send(b"robot_config" + msgpack.packb({"k": 1}))  # another topic: not delivered
            pub.send(b"g1_debug" + b"\xc1")  # bad msgpack: skipped
            raws = [b"g1_debug" + msgpack.packb({"index": i, "v": [i * 0.5]}) for i in range(1, 8)]
            for raw in raws:
                pub.send(raw)
            time.sleep(0.3)
            before = time.monotonic()
            got = receiver.poll()
            assert [m["index"] for m, _, _ in got] == list(range(1, 8))
            assert [r for _, r, _ in got] == raws
            assert all(t <= before + 0.01 for _, _, t in got) and got[0][2] <= got[-1][2]
            assert got[2][0]["v"] == [1.5]
            assert receiver.poll() == []
    finally:
        pub.close()
