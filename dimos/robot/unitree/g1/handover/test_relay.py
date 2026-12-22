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

import os
import stat
import time

import msgpack
import pytest
import zmq

from dimos.robot.unitree.g1.handover import relay
from dimos.robot.unitree.g1.handover.planner_hold import PlannerHold


def snapshot(**over):
    base = dict(
        phase="LOOP_HOLD",
        stage="ready",
        frozen_stage=None,
        cursor=("blend", 3, 50),
        planner=tuple(0.01 * i for i in range(64)),
        stance_hands=tuple(0.1 * i for i in range(14)),
        trial_no=2,
    )
    base.update(over)
    return relay.Snapshot(**base)


def hold():
    return PlannerHold(
        upper_body=tuple(0.01 * i for i in range(17)),
        left_hand=(0.1,) * 7,
        right_hand=(0.2,) * 7,
        yaw=0.5,
        measured=tuple(0.02 * i for i in range(17)),
        feedback_index=77,
    )


def pose():
    return relay.PosePacket(token=tuple(0.001 * i for i in range(64)), hands=(0.3,) * 14)


def frame(**over):
    base = dict(
        console_run="run1",
        session="s1",
        seq=5,
        snapshot=snapshot(),
        pose=pose(),
        planner_hold=hold(),
        mode_request="planner",
        freeze="joint speed",
    )
    base.update(over)
    return relay.Frame(**base)


def test_frame_round_trip():
    for f in (frame(), frame(pose=None, planner_hold=None, mode_request=None, freeze=None)):
        assert relay.unpack(relay.pack(f)) == f


def test_other_messages_round_trip():
    messages = [
        relay.Hello("run1", "s1", 12.5, snapshot()),
        relay.Hello("", "s1", 12.5, None),
        relay.Control("run1", "s1", keepalive=True),
        relay.Control("run1", "s1", stop_request=True, release=("f1", 7), trial_started=3),
        relay.Control("run1", "s1", release=("f1", None)),
        relay.Status("run1", 0),
        relay.Status(
            "run1",
            9,
            accepted="s1",
            executed_seq=4,
            dropped_seq=3,
            last_packet=pose(),
            engaged=True,
            mode="pending_pose",
            freeze_id="f1",
            freeze_cause="guard",
            recovery=True,
            fault="x",
            waiting=["s2", "s3"],
            session_dir="/tmp/x",
            start_latch=True,
        ),
        relay.Status("run1", 9, last_packet=hold(), freeze_cause="human", mode="planner"),
    ]
    for m in messages:
        assert relay.unpack(relay.pack(m)) == m


def test_last_packet_is_tagged():
    wire = msgpack.unpackb(relay.pack(relay.Status("r", 1, last_packet=pose())), raw=False)
    assert wire["last_packet"]["kind"] == "pose" and len(wire["last_packet"]["token"]) == 64
    wire = msgpack.unpackb(relay.pack(relay.Status("r", 1, last_packet=hold())), raw=False)
    assert wire["last_packet"]["kind"] == "hold" and wire["last_packet"]["feedback_index"] == 77


def test_unpack_refuses_nan_and_unknown_key():
    wire = relay.to_wire(frame())
    bad = [
        {**wire, "extra": 1},
        {k: v for k, v in wire.items() if k != "seq"},
        {**wire, "seq": "5"},
        {**wire, "seq": True},
        {**wire, "mode_request": "walk"},
        {**wire, "t": "other"},
        {**wire, "pose": {**wire["pose"], "token": [float("nan")] * 64}},
        {**wire, "pose": {**wire["pose"], "hands": [float("inf")] * 14}},
        {**wire, "pose": {**wire["pose"], "token": [0.0] * 63}},
        {**wire, "pose": {**wire["pose"], "extra": 1}},
        {**wire, "snapshot": {**wire["snapshot"], "extra": 1}},
        {**wire, "snapshot": {**wire["snapshot"], "cursor": ["a", 1]}},
        {**wire, "planner_hold": {**wire["planner_hold"], "yaw": float("nan")}},
    ]
    for data in bad:
        with pytest.raises(ValueError):
            relay.unpack(msgpack.packb(data, use_bin_type=True))
    status = relay.to_wire(relay.Status("r", 1))
    for data in (
        {**status, "mode": "other"},
        {**status, "freeze_cause": "robot"},
        {**status, "waiting": [1]},
        {**status, "extra": 1},
    ):
        with pytest.raises(ValueError):
            relay.unpack(msgpack.packb(data, use_bin_type=True))
    with pytest.raises(ValueError):
        relay.unpack(b"\xc1not msgpack")
    with pytest.raises(ValueError):
        relay.pack(frame(pose=relay.PosePacket((float("nan"),) * 64, (0.0,) * 14)))


def test_runtime_dir_mode_0700(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path))
    path = relay.runtime_dir()
    assert path == tmp_path / "dimos-g1-handover"
    assert stat.S_IMODE(path.stat().st_mode) == 0o700
    path.chmod(0o755)
    assert stat.S_IMODE(relay.runtime_dir().stat().st_mode) == 0o700
    monkeypatch.delenv("XDG_RUNTIME_DIR")
    assert relay.runtime_dir().name == f"dimos-g1-handover-{os.getuid()}"
    assert relay.frames_endpoint("/a") == "ipc:///a/frames"
    assert relay.status_endpoint("/a") == "ipc:///a/status"


def test_second_console_lock_refused(short_dir):
    first, second = relay.ConsoleLock(short_dir), relay.ConsoleLock(short_dir)
    first.acquire()
    try:
        with pytest.raises(relay.ConsoleRunning):
            second.acquire()
    finally:
        first.release()
    with second:  # free again after the first released
        pass


def test_push_does_not_block_without_console(short_dir):
    with relay.ModuleEnd(short_dir) as module:
        start = time.monotonic()
        sent = [module.send(relay.Control("r", "s", keepalive=True)) for _ in range(10)]
        assert time.monotonic() - start < 0.05  # each send returns at once
        assert not any(sent)
        t0 = time.monotonic()
        module.send(relay.Control("r", "s", keepalive=True))
        assert time.monotonic() - t0 < 0.005
        with relay.ConsoleEnd(short_dir) as console:
            time.sleep(
                0.3
            )  # the console binds later: the module connects, nothing was queued for it
            assert console.recv() == []


def test_module_to_console_in_order_and_status_back(short_dir):
    with relay.ConsoleEnd(short_dir) as console, relay.ModuleEnd(short_dir) as module:
        sent = [relay.Control("r", "s", keepalive=True)]
        deadline = time.monotonic() + 5
        while not module.send(sent[0]):  # the first sends fail until the connection is up
            assert time.monotonic() < deadline
            time.sleep(0.01)
        sent += [relay.Hello("r", "s", 1.0), frame()]
        for m in sent[1:]:
            assert module.send(m)
        got: list = []
        while len(got) < 3:
            assert time.monotonic() < deadline
            got += console.recv()
            time.sleep(0.01)
        assert got == sent
        # Status: conflated, only the newest one is read.
        while module.recv_status() is None:
            assert time.monotonic() < deadline
            console.publish(relay.Status("r", 1))
            time.sleep(0.02)
        for tick in range(2, 6):
            console.publish(relay.Status("r", tick))
        time.sleep(0.2)
        status = module.recv_status()
        assert status is not None and status.tick == 5
        assert module.recv_status() is None


def test_console_drops_bad_message(short_dir):
    with relay.ConsoleEnd(short_dir) as console:
        raw = zmq.Context.instance().socket(zmq.PUSH)
        raw.setsockopt(zmq.LINGER, 0)
        raw.connect(relay.frames_endpoint(short_dir))
        try:
            raw.send(b"garbage")
            raw.send(relay.pack(relay.Control("r", "s", keepalive=True)))
            time.sleep(0.3)
            assert console.recv() == [relay.Control("r", "s", keepalive=True)]
        finally:
            raw.close()
