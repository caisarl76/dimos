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

"""SonicMotionPlayer against a fake stock deploy over local ZMQ (no robot, no remote host).

The fake deploy logs every message it receives and publishes g1_debug at 50 Hz with
planner_reference_active: 0 after a pose-mode command and 1 after a planner command.
"""

from collections.abc import Callable, Iterator
from contextlib import contextmanager
import functools
import hashlib
import inspect
from itertools import pairwise
import json
import math
from pathlib import Path
import re
import shutil
import socket
import struct
import threading
import time
from types import SimpleNamespace
from typing import Any
from unittest import mock

import msgpack  # type: ignore[import-untyped]
import numpy as np
from pydantic import ValidationError
import pytest
import zmq

from dimos.robot.unitree.g1 import sonic_motion_player
from dimos.robot.unitree.g1.imported_gestures import HAND_DEFAULT
from dimos.robot.unitree.g1.sonic_arm_reference import ISAAC_FROM_MOTOR
from dimos.robot.unitree.g1.sonic_motion_core import (
    RATE,
    MotionPlayer,
    MotionSession,
    load_motion,
)
from dimos.robot.unitree.g1.sonic_motion_player import (
    R_OPEN,
    SonicMotionPlayer,
    SonicMotionPlayerConfig,
)
from dimos.robot.unitree.g1.sonic_reference import (
    encode_command,
    encode_planner_idle,
    encode_planner_motion,
)
from dimos.robot.unitree.g1.sonic_test_support import WAIT_S, wait_until

DATA = Path(__file__).parent / "test_data" / "motion_player"
FAST: dict[str, Any] = dict(
    hold_s=0.5, return_s=0.4, settle_s=0.2, confirm_s=0.6, music_iface="test0"
)
LOOK = 60
GAP_BOUND_S = 0.040


# ---------------------------------------------------------------- fake deploy and kit


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("", 0))
        return int(s.getsockname()[1])


class FakeDeploy:
    """The stock deploy's two sockets: a SUB on the module's PUB, a g1_debug PUB at 50 Hz.

    mode "follow": the flag follows the commands.
    "never": no 1 after pose mode.
    "late": the 1 comes 1 s after the first planner command that follows pose mode.
    "garbage": every message is the g1_debug prefix and bytes msgpack cannot decode.
    `body`, when set, replaces every message's body after the g1_debug prefix.
    """

    def __init__(self, mode: str = "follow") -> None:
        self.mode = mode
        self.reference_port = _free_port()
        self.log: list[tuple[float, bytes]] = []
        self.lock = threading.Lock()
        self.silent = threading.Event()
        # The real deploy publishes no g1_debug before control starts (robot, 2026-12-14).
        self.quiet_until_start = False
        self.started = False
        self.gone = threading.Event()
        self.active = 0
        self.after_pose = False
        self.body: bytes | None = None
        self.not_reading = threading.Event()  # stop reading the module's PUB (a stuck peer)
        self.burst = 0  # the next `burst` messages report [1], then `active` again
        self.ones_left: int | None = None  # go silent after this many more [1] messages
        self.yaws: tuple[float, float] | None = None  # measured and reference heading, rad
        self.joints: list[float] | None = None  # measured joints (body_q), motor order
        self._ctx = zmq.Context()
        self._sub = self._ctx.socket(zmq.SUB)
        self._sub.setsockopt(zmq.LINGER, 0)
        self._sub.setsockopt(zmq.RECONNECT_IVL, 10)
        self._sub.setsockopt(zmq.SUBSCRIBE, b"")
        self._sub.connect(f"tcp://127.0.0.1:{self.reference_port}")
        self._pub = self._ctx.socket(zmq.PUB)
        self._pub.setsockopt(zmq.LINGER, 0)
        self.endpoint = f"tcp://127.0.0.1:{self._pub.bind_to_random_port('tcp://127.0.0.1')}"
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def restart(self) -> None:
        """Act as a freshly started deploy: not in the planner until it is engaged again."""
        with self.lock:
            self.active, self.after_pose = 0, False

    def _publish(self, index: int) -> None:
        with self.lock:
            active = self.active
            if self.burst:
                active, self.burst = 1, self.burst - 1
            if active and self.ones_left is not None:
                self.ones_left -= 1
                if self.ones_left <= 0:
                    self.ones_left = None
                    self.silent.set()  # this message is the last one
        payload: dict[str, Any] = {"index": index, "planner_reference_active": [active]}
        if self.yaws is not None:
            for name, yaw in zip(
                ("base_quat_measured", "reference_heading_quat"), self.yaws, strict=True
            ):
                payload[name] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
        if self.joints is not None:
            payload["body_q"] = self.joints
        body = b"\xc1" if self.mode == "garbage" else msgpack.packb(payload)
        if self.body is not None:
            body = self.body
        self._pub.send(b"g1_debug" + body)

    def _run(self) -> None:
        confirm_at, index, nxt = math.inf, 0, 0.0
        while not self.gone.is_set():
            if self.not_reading.is_set():
                time.sleep(0.002)
            elif self._sub.poll(2):
                packet = self._sub.recv()
                now = time.monotonic()
                with self.lock:
                    self.log.append((now, packet))
                    if packet.startswith(b"command"):
                        start, _, planner = packet[-3:]
                        self.started |= bool(start)
                        if not planner:
                            self.after_pose = True
                            self.active = 0
                        elif start and not self.after_pose:
                            self.active = 1  # engage
                        elif start and self.mode == "follow":
                            self.active = 1
                        elif start and self.mode == "late" and confirm_at == math.inf:
                            confirm_at = now + 1.0
            now = time.monotonic()
            if now >= confirm_at:
                self.active = 1
            quiet = self.quiet_until_start and not self.started
            if now >= nxt and not self.silent.is_set() and not quiet:
                index += 1
                self._publish(index)
                nxt = now + 0.02
        self._sub.close()
        self._pub.close()

    def snapshot(self) -> list[tuple[float, bytes]]:
        with self.lock:
            return list(self.log)

    def close(self) -> None:
        self.gone.set()
        self._thread.join(5)
        self._ctx.term()


def _write_motion(
    path: Path, level: Callable[[np.ndarray], np.ndarray] | None = None, seconds: float = 3.0
) -> None:
    fps = 30
    t = np.arange(int(seconds * fps) + 1) / fps
    q = np.zeros((len(t), 36))
    q[:, 2] = 0.75
    q[:, 3] = 1.0
    q[:, 7:] = 0.2 * np.sin(np.pi * t)[:, None] * np.linspace(0.5, 1.0, 29)
    feet = np.ones(len(t), bool) if level is None else level(t)
    np.savez(path, q=q, fps=np.float64(fps), feet_level=feet)


def _make_kit(root: Path) -> Path:
    (root / "motion").mkdir()
    (root / "music").mkdir()
    (root / "music_helper" / "build").mkdir(parents=True)
    _write_motion(root / "motion" / "wave.npz")
    _write_motion(root / "motion" / "lean.npz", level=lambda t: t >= 1.0)  # not level for 1 s
    # Never level: a stop waits for its last frame, too long for a safe shutdown.
    _write_motion(root / "motion" / "flat.npz", level=lambda t: t < 0, seconds=6.0)
    (root / "music" / "wave_x1.wav").write_bytes(b"RIFF")
    helper = root / "music_helper" / "build" / "dance_music"
    helper.write_text(f'#!/bin/sh\necho "$$ $*" >> "{root / "music.log"}"\nexec sleep 60\n')
    helper.chmod(0o755)
    return root


@contextmanager
def _player(kit: Path, deploy: FakeDeploy, engage: bool = True, **kw: Any) -> Iterator[Any]:
    module = SonicMotionPlayer(
        kit_dir=kit,
        reference_port=deploy.reference_port,
        feedback_endpoint=deploy.endpoint,
        **(FAST | kw),
    )
    module.start()
    try:
        if engage:
            # ZMQ slow joiner: the fake's SUB connects to the module's PUB by retrying every
            # 10 ms; a command sent before it is connected and subscribed is dropped, and the
            # module sends nothing before the first engage to show the link is up.
            wait_until(module._fresh)
            time.sleep(0.2)
            wait_until(lambda: module.engage().startswith("Engaged"))
        yield module
    finally:
        module.stop()


@pytest.fixture
def kit(tmp_path: Path) -> Path:
    return _make_kit(tmp_path)


@pytest.fixture
def deploy() -> Iterator[FakeDeploy]:
    d = FakeDeploy()
    yield d
    d.close()


@pytest.fixture
def player(kit, deploy, tool_transport, mocker):
    """An engaged module with tool_update / stop_tool spied."""
    with _player(kit, deploy) as module:
        module.updates = mocker.spy(module, "tool_update")
        module.stops = mocker.spy(module, "stop_tool")
        yield module


# ---------------------------------------------------------------- wire helpers


def _kind(packet: bytes) -> str:
    for k in ("command", "planner", "pose"):
        if packet.startswith(k.encode()):
            return k
    return "?"


def _flags(packet: bytes) -> tuple[int, int, int]:
    start, stop, planner = packet[-3:]
    return start, stop, planner


_POSE_HEAD = 4 + 1280
_ROWS = LOOK + 1


def _joint_pos(packet: bytes) -> np.ndarray:
    return np.frombuffer(packet[_POSE_HEAD : _POSE_HEAD + _ROWS * 29 * 4], "<f4").reshape(_ROWS, 29)


def _first_frame_index(packet: bytes) -> int:
    off = _POSE_HEAD + _ROWS * 29 * 4 * 2 + _ROWS * 4 * 4
    return int(np.frombuffer(packet[off : off + 8], "<i8")[0])


def _result(module: Any, timeout: float = WAIT_S) -> str:
    wait_until(lambda: module.stops.call_count == 1, timeout)
    assert module.updates.call_count == 1
    return str(module.updates.call_args.args[1])


def _wait_phase(module: Any, phase: str) -> None:
    wait_until(lambda: module._run is not None and module._run.session.phase == phase)


def _assert_safe_ending(
    log: list[tuple[float, bytes]], idle_after: int = 1, retries: int = 0
) -> None:
    """After the last pose window: exactly five planner commands, five ticks apart (five planner
    idle packets between two commands; six where a failed send was retried), idle every tick."""
    kinds = [_kind(p) for _, p in log]
    last_pose = max(i for i, k in enumerate(kinds) if k == "pose")
    tail = log[last_pose + 1 :]
    assert {_kind(p) for _, p in tail} <= {"command", "planner"}
    commands = [(i, _flags(p)) for i, (_, p) in enumerate(tail) if _kind(p) == "command"]
    assert [f for _, f in commands] == [(1, 0, 1)] * 5, commands
    idles = [
        sum(_kind(p) == "planner" for _, p in tail[a + 1 : b])
        for (a, _), (b, _) in pairwise(commands)
    ]
    t0 = log[last_pose][0]
    seen = " ".join(f"{_kind(p)[0]}{t - t0:.3f}" for t, p in log[max(0, last_pose - 3) :])
    assert sorted(idles) == [5] * (4 - retries) + [6] * retries, (idles, seen)
    assert sum(_kind(p) == "planner" for _, p in tail[commands[-1][0] + 1 :]) >= idle_after
    assert _kind(log[-1][1]) == "planner"


def _ending_log(
    deploy: FakeDeploy, idle_after: int = 1, after: int = 0
) -> list[tuple[float, bytes]]:
    """The fake's log (from entry `after`) once the ending has arrived. The result is reported as
    soon as the fifth planner command is sent, so it and the idle after it can still be in flight."""

    def arrived() -> bool:
        kinds = [_kind(p) for _, p in deploy.snapshot()[after:]]
        tail = kinds[max((i for i, k in enumerate(kinds) if k == "pose"), default=-1) + 1 :]
        if tail.count("command") < 5:
            return False
        return tail[len(tail) - tail[::-1].index("command") :].count("planner") >= idle_after

    try:
        wait_until(arrived, timeout=1.0)
    except AssertionError:
        pass  # Not there after 1 s: _assert_safe_ending reports what did arrive.
    return deploy.snapshot()[after:]


def _pose_gaps(log: list[tuple[float, bytes]]) -> np.ndarray:
    t = np.array([t for t, p in log if _kind(p) == "pose"])
    return np.diff(t)


def _gap_ms(result: str) -> float:
    return float(result.rsplit("max tick gap ", 1)[1].split(" ms")[0])


# ---------------------------------------------------------------- refusals


def test_no_message_sent_before_engage(kit, deploy, tool_transport):
    with _player(kit, deploy, engage=False) as module:
        wait_until(lambda: time.monotonic() - module._rx_t < 0.1)
        time.sleep(0.3)
        assert deploy.snapshot() == []
        assert module.engage().startswith("Engaged")
        wait_until(lambda: len(deploy.snapshot()) > 10)
        kinds = [_kind(p) for _, p in deploy.snapshot()]
        assert kinds.count("command") == 5 and set(kinds) == {"command", "planner"}
        assert all(_flags(p) == (1, 0, 1) for _, p in deploy.snapshot() if _kind(p) == "command")
        assert module.disengage().startswith("Disengaged")
        time.sleep(0.1)
        log = deploy.snapshot()
        commands = [_flags(p) for _, p in log if _kind(p) == "command"]
        assert commands == [(1, 0, 1)] * 5 + [(0, 1, 1)] * 5
        time.sleep(0.2)
        assert deploy.snapshot() == log  # nothing is sent once disengaged
        assert "Not engaged" in module.disengage()


def test_undecodable_feedback_is_not_fresh_feedback(kit, tool_transport):
    deploy = FakeDeploy("garbage")
    try:
        with _player(kit, deploy, engage=False) as module:
            wait_until(lambda: time.monotonic() - module._rx_t < 0.1)  # the link is up
            assert module._flag == (-math.inf, None, 0) and not module._fresh()
            # Engage does not wait for feedback (the real deploy is silent until started); the
            # undecodable packets never confirm it, and they never admit a play.
            text = module.engage()
            assert "sent 5/5, not confirmed" in text, text
            assert "packets were still arriving, none with a valid state" in text, text
            assert not module._in_planner()
            assert "No fresh feedback" in module.play_motion("wave", music=False)
            assert not any(_kind(p) == "pose" for _, p in deploy.snapshot())
    finally:
        deploy.close()


def test_disengage_refused_while_a_motion_runs(player, deploy):
    player.play_motion("wave", music=False)
    assert "motion is running" in player.disengage()
    assert "motion is running" in player.engage()
    player.stop_motion()
    _result(player)
    assert all(_flags(p)[0] == 1 for _, p in deploy.snapshot() if _kind(p) == "command")


def test_engage_starts_a_deploy_that_is_silent_until_started(kit, deploy, tool_transport):
    """The real deploy sends no g1_debug before the first start command: engage must not wait
    for feedback (it did, and refused on the robot)."""
    deploy.quiet_until_start = True
    with _player(kit, deploy, engage=False) as module:
        time.sleep(0.4)  # ZMQ slow joiner: let the fake subscribe to the module's PUB
        assert not module._fresh()
        text = module.engage()
        assert text.startswith("Engaged: sent 5/5, confirmed"), text
        commands = [p for _, p in deploy.snapshot() if _kind(p) == "command"]
        assert len(commands) == 5 and all(p == PLANNER_COMMAND for p in commands)
        assert "started" in module.play_motion("wave", music=False)
        wait_until(lambda: module._run is None, WAIT_S)
        assert any(_kind(p) == "pose" for _, p in deploy.snapshot())


def test_engage_without_a_deploy_reply_says_not_confirmed(kit, deploy, tool_transport):
    deploy.silent.set()
    with _player(kit, deploy, engage=False) as module:
        time.sleep(0.4)
        text = module.engage()
        assert "sent 5/5, not confirmed" in text and "no packets were arriving" in text, text
        assert len([p for _, p in deploy.snapshot() if _kind(p) == "command"]) == 5
        assert "No fresh feedback" in module.play_motion("wave", music=False)


def test_play_refused_before_engage(kit, deploy, tool_transport, mocker):
    with _player(kit, deploy, engage=False) as module:
        wait_until(lambda: time.monotonic() - module._rx_t < 0.1)
        start_tool = mocker.spy(module, "start_tool")
        assert "not engaged" in module.play_motion("wave", music=False)
        assert start_tool.call_count == 0 and module._run is None


def test_play_unknown_or_unsafe_name_lists_available(player, mocker):
    start_tool = mocker.spy(player, "start_tool")
    for name in ["../x", "bad_hit.npz", "", "wave.npz", "../motion/wave", "/tmp/wave"]:
        text = player.play_motion(name, music=False)
        assert "Unknown motion" in text and "flat, lean, wave" in text, text
    assert start_tool.call_count == 0 and player._run is None


def test_list_music_is_the_motions_with_a_music_file(player, kit):
    assert player.list_music() == sorted(
        n for n in player.list_motions() if (kit / "music" / f"{n}_x1.wav").is_file()
    )
    assert "wave" in player.list_music() and "flat" not in player.list_music()


def test_music_volume_is_set_for_the_next_play(player):
    assert player.get_music_volume() == player.config.music_volume
    assert player.set_music_volume(80) == "Music volume 80: used from the next play."
    assert player.get_music_volume() == 80
    for bad in (101, -1, True, "50", 7.5):
        assert player.set_music_volume(bad).startswith("Bad volume"), bad
    assert player.get_music_volume() == 80


def test_list_motions_is_the_sorted_npz_stems(player, kit):
    (kit / "motion" / "notes.txt").write_text("not a motion")
    assert player.list_motions() == ["flat", "lean", "wave"]


def test_missing_music_refuses_when_music_true_and_plays_when_false(player, kit):
    text = player.play_motion("lean", music=True)
    assert "music" in text and "nothing started" in text.lower() and player._run is None
    (kit / "music" / "lean_x1.wav").write_bytes(b"RIFF")
    (kit / "music_helper" / "build" / "dance_music").unlink()
    text = player.play_motion("lean", music=True)
    assert "dance_music" in text and player._run is None
    assert player.play_motion("lean", music=False).startswith("play_motion started")
    assert "before the motion started" in player.stop_motion()  # still in the hold
    assert _result(player).startswith("lean stopped before the motion started;")
    assert not (kit / "music.log").exists()


# ---------------------------------------------------------------- full play (one shared run)


@pytest.fixture(scope="module")
def full_play(tmp_path_factory) -> Iterator[dict[str, Any]]:
    """One play to the end; the log is taken 1.2 s after the result to see the planner stream."""
    kit = _make_kit(tmp_path_factory.mktemp("kit"))
    deploy = FakeDeploy()
    results: list[str] = []
    done = threading.Event()
    with (
        mock.patch("dimos.agents.mcp.tool_stream.make_transport"),
        _player(kit, deploy) as module,
        mock.patch.object(module, "tool_update", side_effect=lambda _, m: results.append(m)),
        mock.patch.object(module, "stop_tool", side_effect=lambda _: done.set()),
    ):
        started = time.monotonic()
        assert module.play_motion("wave", music=False).startswith("play_motion started")
        assert done.wait(15)
        elapsed = time.monotonic() - started
        time.sleep(1.2)
        log = deploy.snapshot()
    deploy.close()
    gaps = _pose_gaps(log)
    print(
        f"\nfull 3 s play: {elapsed:.2f} s to result; module max send gap {_gap_ms(results[0])} ms;"
        f" fake receive pose gap max {gaps.max() * 1000:.1f} ms, p99 {np.percentile(gaps, 99) * 1000:.1f} ms"
    )
    yield {"log": log, "results": results, "gaps": gaps, "kit": kit}


def test_play_to_end_ends_in_planner_and_reports_finished(full_play):
    log, results = full_play["log"], full_play["results"]
    assert len(results) == 1 and results[0].startswith("wave finished;"), results
    _assert_safe_ending(log, idle_after=45)
    last_cmd = max(t for t, p in log if _kind(p) == "command")
    assert log[-1][0] - last_cmd >= 1.0  # the planner stream goes on after handback
    poses = [p for _, p in log if _kind(p) == "pose"]
    assert np.diff([_first_frame_index(p) for p in poses]).tolist() == [1] * (len(poses) - 1)
    assert all(p[-56:-28] == (-R_OPEN).tobytes() and p[-28:] == R_OPEN.tobytes() for p in poses)
    # The wire carries exactly the pure session's windows, in IsaacLab order.
    c = DEFAULTS | FAST
    player = MotionPlayer(
        load_motion(full_play["kit"] / "motion" / "wave.npz"),
        **{k: c[k] for k in ("speed", "ramp_s", "return_s")},
    )
    session = MotionSession(player, hold_s=c["hold_s"], settle_s=c["settle_s"])
    expected = []
    while session.phase != "done":
        t = session.advance(len(expected))
        if t.pose is not None:
            expected.append(t.pose[0][:, ISAAC_FROM_MOTOR].astype(np.float32))
    assert len(poses) == len(expected)
    assert all(np.array_equal(_joint_pos(p), e) for p, e in zip(poses, expected, strict=True))


def test_no_pose_gap_over_40ms_in_fake_deploy_receive_log(full_play):
    assert _gap_ms(full_play["results"][0]) < GAP_BOUND_S * 1000
    assert full_play["gaps"].max() < GAP_BOUND_S, full_play["gaps"].max()


def test_three_pose_mode_commands_arrive_before_first_play_row(full_play):
    log = full_play["log"]
    first_play = next(
        i
        for i, (_, p) in enumerate(log)
        if _kind(p) == "pose" and np.ptp(_joint_pos(p), 0).max() > 0
    )
    before = [_flags(p) for _, p in log[:first_play] if _kind(p) == "command"]
    seen = [(round(t - log[0][0], 3), _kind(p), _flags(p)) for t, p in log[:12]]
    assert before == [(1, 0, 1)] * 5 + [(1, 0, 0)] * 3, seen


def test_result_says_returned_when_planner_reference_active(full_play):
    assert "; control returned to SONIC's planner (max tick gap" in full_play["results"][0]


# ---------------------------------------------------------------- stops


def test_stop_motion_mid_play_reports_stopped_and_ends_in_planner(player, deploy):
    assert player.stop_motion() == "No motion is running."
    player.play_motion("wave", music=False)
    _wait_phase(player, "play")
    time.sleep(0.2)
    assert player.stop_motion().startswith("stopping at")
    result = _result(player)
    assert result.startswith("wave stopped at") and "control returned" in result, result
    _assert_safe_ending(_ending_log(deploy))
    # A clean, confirmed ending keeps the operator's engage: the next play needs no engage.
    assert player.play_motion("wave", music=False).startswith("play_motion started")
    player.stop_motion()
    wait_until(lambda: player.stops.call_count == 2)


def test_stop_motion_twice_second_says_already_ending(player, deploy):
    player.play_motion("wave", music=False)
    _wait_phase(player, "play")
    assert player.stop_motion().startswith("stopping at")
    assert "already ending" in player.stop_motion()
    assert "stopped at" in _result(player)
    _assert_safe_ending(_ending_log(deploy))


def test_second_play_while_running_is_refused_or_rebound(player, mocker):
    start_tool = mocker.spy(player, "start_tool")
    assert player.play_motion("wave", music=False).startswith("play_motion started")
    run = player._run
    token = {"acquire_token": "t2"}  # as the MCP server calls it: the live stream takes the hold
    assert "already running" in player.play_motion("lean", False, _mcp_context=token)
    assert player._run is run and start_tool.call_count == 2
    assert "already running" in player.play_motion("lean", music=False)  # a plain RPC has none
    assert player._run is run and start_tool.call_count == 2
    player.stop_motion()
    assert "wave stopped" in _result(player)


def test_module_stop_mid_play_runs_safe_ending(kit, deploy, tool_transport, mocker):
    with _player(kit, deploy) as module:
        updates = mocker.spy(module, "tool_update")
        module.play_motion("wave", music=False)
        _wait_phase(module, "play")
        time.sleep(0.1)
    # stop() has returned and the sockets are closed.
    assert module._run is None
    assert updates.call_count == 1 and "wave stopped at" in updates.call_args.args[1]
    _assert_safe_ending(_ending_log(deploy))
    assert "shutting down" in module.play_motion("wave", music=False)


def test_feedback_loss_mid_play_ends_safely(player, deploy):
    player.play_motion("wave", music=False)
    _wait_phase(player, "play")
    deploy.silent.set()
    result = _result(player)
    assert "deploy feedback was lost" in result and "not confirmed" in result, result
    assert result.startswith("wave stopped at")
    _assert_safe_ending(_ending_log(deploy))


def _failing_encoder(monkeypatch, fail: Callable[[int], bool]) -> None:
    """Make encode_pose_window raise ValueError("boom") on the calls where fail(call) is True."""
    real = sonic_motion_player.encode_pose_window
    calls = [0]

    def encoder(*args: Any) -> bytes:
        calls[0] += 1
        if fail(calls[0]):
            raise ValueError("boom")
        return real(*args)

    monkeypatch.setattr(sonic_motion_player, "encode_pose_window", encoder)


MID_PLAY = round(0.5 * RATE) + 20  # the 20th play tick's encode call


def test_encoder_error_once_mid_play_returns_to_start_pose_then_hands_back(
    player, deploy, kit, monkeypatch
):
    _failing_encoder(monkeypatch, lambda n: n == MID_PLAY)
    player.play_motion("wave", music=True)
    result = _result(player)
    assert result.startswith(
        "wave failed: ValueError: boom; slowdown skipped, start-pose return command sent;"
        " control returned to SONIC's planner"
    ), result
    log = _ending_log(deploy)
    _assert_safe_ending(log)
    poses = [p for _, p in log if _kind(p) == "pose"]
    assert np.diff([_first_frame_index(p) for p in poses]).tolist() == [1] * (len(poses) - 1)
    # The failed tick sent nothing; the emergency return starts from the last row 0 that was sent.
    assert np.array_equal(_joint_pos(poses[MID_PLAY - 1])[0], _joint_pos(poses[MID_PLAY - 2])[0])
    assert not np.array_equal(
        _joint_pos(poses[MID_PLAY - 1])[-1], _joint_pos(poses[MID_PLAY - 1])[0]
    )
    start = load_motion(kit / "motion" / "wave.npz").joints[0][ISAAC_FROM_MOTOR].astype(np.float32)
    at_start = [bool(np.all(_joint_pos(p) == start)) for p in poses]
    trailing = len(at_start) - next(i for i in range(len(at_start), 0, -1) if not at_start[i - 1])
    assert trailing == round(FAST["settle_s"] * RATE) + 1  # the blend's last window, then settle
    # return_s of blend windows (plus its first) between the failure and the settle.
    assert len(poses) - (MID_PLAY - 1) == round(FAST["return_s"] * RATE) + trailing
    pid = int((kit / "music.log").read_text().split()[0])
    assert not Path(f"/proc/{pid}").exists()
    time.sleep(0.2)
    assert _kind(deploy.snapshot()[-1][1]) == "planner"
    # Confirmed, but after an error: the operator must engage again.
    assert "engage again" in player.play_motion("wave", music=False)
    assert player.engage().startswith("Engaged again")
    assert player.play_motion("wave", music=False).startswith("play_motion started")
    player.stop_motion()
    wait_until(lambda: player.stops.call_count == 2)


def test_encoder_error_every_call_skips_the_posture_return(player, deploy, monkeypatch):
    _failing_encoder(monkeypatch, lambda n: n >= MID_PLAY)
    player.play_motion("wave", music=False)
    result = _result(player)
    assert result.startswith(
        "wave failed: ValueError: boom; POSTURE RETURN SKIPPED, handed to the planner from the"
        " dance pose; planner commands sent: 5/5; control returned"
    ), result
    _assert_safe_ending(_ending_log(deploy))
    assert sum(_kind(p) == "pose" for _, p in deploy.snapshot()) == MID_PLAY - 1


def test_a_failed_pose_send_returns_from_the_last_pose_that_was_sent(player, deploy):
    state = {"poses": 0, "unsent": None}

    def fail(message: bytes) -> bool:  # the pose window of tick MID_PLAY is computed, not sent
        if message.startswith(b"pose"):
            state["poses"] += 1
            if state["poses"] == MID_PLAY:
                state["unsent"] = message
                return True
        return False

    with player._lock:
        player._pub = _FlakyPub(player._pub, fail)
    player.play_motion("wave", music=False)
    result = _result(player)
    assert result.startswith(
        "wave failed: pose send failed; slowdown skipped, start-pose return command sent;"
    ), result
    assert "engage again" in player.play_motion("wave", music=False)
    poses = [p for _, p in deploy.snapshot() if _kind(p) == "pose"]
    emergency_first, last_sent = (
        _joint_pos(poses[MID_PLAY - 1])[0],
        _joint_pos(poses[MID_PLAY - 2])[0],
    )
    assert np.array_equal(emergency_first, last_sent)
    assert not np.array_equal(emergency_first, _joint_pos(state["unsent"])[0])
    assert np.diff([_first_frame_index(p) for p in poses]).tolist() == [1] * (len(poses) - 1)
    _assert_safe_ending(_ending_log(deploy))


class _FlakyPub:
    """Wraps the module's PUB; `fail(message)` decides which sends raise."""

    def __init__(self, real: Any, fail: Callable[[bytes], bool]) -> None:
        self.real, self.fail = real, fail

    def send(self, message: bytes) -> None:
        if self.fail(message):
            raise zmq.ZMQError(zmq.EAGAIN)
        self.real.send(message)

    def __getattr__(self, name: str) -> Any:
        return getattr(self.real, name)


PLANNER_COMMAND = encode_command(start=True, stop=False, planner=True)
POSE_MODE_COMMAND = encode_command(start=True, stop=False, planner=False)


def _flaky_handback(module: Any, fail_from: int, fail_until: int) -> dict[str, Any]:
    """Fail handback planner command attempts fail_from..fail_until (1-based, after pose mode);
    with fail_until = 0, fail every send from attempt fail_from on. Returns the state, with
    "first_fail" the monotonic time of the first failed send."""
    state: dict[str, Any] = {"pose_mode": False, "attempts": 0, "first_fail": None}

    def fail(message: bytes) -> bool:
        state["pose_mode"] |= message == POSE_MODE_COMMAND
        if state["pose_mode"] and message == PLANNER_COMMAND:
            state["attempts"] += 1
        n = state["attempts"]
        if fail_until == 0:
            failed = n >= fail_from
        else:
            failed = message == PLANNER_COMMAND and fail_from <= n <= fail_until
        if failed and state["first_fail"] is None:
            state["first_fail"] = time.monotonic()
        return failed

    with module._lock:
        module._pub = _FlakyPub(module._pub, fail)
    return state


def test_failed_planner_command_send_is_retried(player, deploy):
    _flaky_handback(player, 5, 5)
    player.play_motion("wave", music=False)
    _wait_phase(player, "play")
    player.stop_motion()
    result = _result(player)
    assert result.startswith("wave stopped at") and "control returned" in result, result
    _assert_safe_ending(_ending_log(deploy), retries=1)  # five arrive, the retry one tick late


def test_handback_gives_up_when_sends_keep_failing(player, deploy):
    _flaky_handback(player, 1, 0)
    player.play_motion("wave", music=False)
    _wait_phase(player, "play")
    player.stop_motion()
    _wait_phase(player, "handback")
    started = time.monotonic()
    result = _result(player)
    assert time.monotonic() - started < sonic_motion_player.SEND_FAILURE_BOUND_S + 0.5
    assert "planner commands sent: 0/5; planner command send failed;" in result, result
    assert "no planner command was sent" in result, result
    assert player._run is None
    text = player.play_motion("wave", music=False)
    assert "already running" not in text and "engage again" in text, text
    assert not [p for _, p in deploy.snapshot() if p == PLANNER_COMMAND][5:]  # engage's only


def test_operator_must_engage_again_after_the_deploy_restarts(player, deploy):
    assert player.engage() == "Already engaged."
    player.play_motion("wave", music=False)
    player.stop_motion()
    assert "stopped before the motion started" in _result(player)
    deploy.restart()
    wait_until(lambda: not player._in_planner())
    mark = len(deploy.snapshot())
    text = player.play_motion("wave", music=False)
    assert "engage again" in text and player._run is None, text
    time.sleep(0.2)
    assert {_kind(p) for _, p in deploy.snapshot()[mark:]} == {"planner"}  # idle only
    assert player.engage().startswith("Engaged again")
    after = [_flags(p) for _, p in deploy.snapshot()[mark:] if _kind(p) == "command"]
    assert after == [(1, 0, 1)] * 5
    wait_until(player._in_planner)
    assert player.play_motion("wave", music=False).startswith("play_motion started")
    _wait_pose_mode(deploy, after=mark)
    player.stop_motion()
    wait_until(lambda: player.stops.call_count == 2)
    assert "stopped before the motion started" in player.updates.call_args.args[1]
    _assert_safe_ending(_ending_log(deploy))
    # An ending without a confirmed return withdraws the operator's engage.
    deploy.mode = "never"
    mark = len(deploy.snapshot())
    assert player.play_motion("wave", music=False).startswith("play_motion started")
    _wait_pose_mode(deploy, after=mark)
    player.stop_motion()
    wait_until(lambda: player.stops.call_count == 3)
    assert "not confirmed" in player.updates.call_args.args[1]
    mark = len(deploy.snapshot())
    text = player.play_motion("wave", music=False)
    assert "not confirmed; the operator must engage again" in text and player._run is None, text
    time.sleep(0.2)
    assert {_kind(p) for _, p in deploy.snapshot()[mark:]} == {"planner"}  # idle only
    deploy.mode = "follow"
    assert player.engage().startswith("Engaged again")
    after = [_flags(p) for _, p in deploy.snapshot()[mark:] if _kind(p) == "command"]
    assert after == [(1, 0, 1)] * 5
    wait_until(player._in_planner)
    assert player.play_motion("wave", music=False).startswith("play_motion started")
    player.stop_motion()
    wait_until(lambda: player.stops.call_count == 4)
    assert "control returned" in player.updates.call_args.args[1]


def test_music_temp_file_failure_lets_the_motion_play_on(player, kit, monkeypatch):
    def broken() -> Any:
        raise OSError("disk full")

    monkeypatch.setattr(sonic_motion_player.tempfile, "TemporaryFile", broken)
    player.play_motion("wave", music=True)
    _wait_phase(player, "play")
    time.sleep(0.1)
    assert player._run is not None and player._run.session.phase == "play"
    player.stop_motion()
    result = _result(player)
    assert result.startswith("wave stopped at") and "control returned" in result, result
    assert not (kit / "music.log").exists()


def test_supervisor_failure_stops_the_motion_and_still_reports(player, deploy, monkeypatch):
    def broken(run: Any, cursor: float) -> None:
        raise RuntimeError("bad")

    monkeypatch.setattr(player, "_start_music", broken)
    player.play_motion("wave", music=True)
    result = _result(player)
    assert "the motion supervisor failed (RuntimeError: bad)" in result, result
    assert result.startswith("wave stopped at") and "control returned" in result, result
    _assert_safe_ending(_ending_log(deploy))


def test_motion_with_a_long_stop_wait_is_refused(player):
    text = player.play_motion("flat", music=False)
    assert "too long for a safe shutdown" in text and player._run is None, text
    assert "6.00 s" in text


def _wait_pose_mode(deploy: FakeDeploy, after: int = 0) -> None:
    """Wait until a pose-mode command arrives at the fake deploy (after log entry `after`)."""

    def seen() -> bool:
        log = deploy.snapshot()[after:]
        return (1, 0, 0) in [_flags(p) for _, p in log if _kind(p) == "command"]

    wait_until(seen)


def test_stop_motion_in_hold_after_pose_mode_ends_in_planner(player, deploy):
    player.play_motion("wave", music=False)
    _wait_pose_mode(deploy)
    assert player._run.session.phase == "hold"
    assert player.stop_motion().startswith("stopping before the motion started")
    assert _result(player).startswith("wave stopped before the motion started; control returned")
    _assert_safe_ending(_ending_log(deploy))


def test_module_stop_in_hold_ends_in_planner(kit, deploy, tool_transport, mocker):
    with _player(kit, deploy) as module:
        updates = mocker.spy(module, "tool_update")
        module.play_motion("wave", music=False)
        _wait_pose_mode(deploy)
        assert module._run.session.phase == "hold"
    assert updates.call_args.args[1].startswith("wave stopped before the motion started;")
    _assert_safe_ending(_ending_log(deploy))


def test_stop_called_twice_and_concurrently(player):
    errors: list[BaseException] = []

    def stop() -> None:
        try:
            player.stop()
        except BaseException as exc:
            errors.append(exc)

    threads = [threading.Thread(target=stop) for _ in range(2)]
    for t in threads:
        t.start()
    for t in threads:
        t.join(10)
    player.stop()
    assert not errors
    assert player.disengage().startswith("Shutting down")
    assert player.engage().startswith("Shutting down")


def test_stop_timeout_result_says_no_planner_command_was_sent(
    kit, deploy, tool_transport, mocker, monkeypatch
):
    with _player(kit, deploy) as module:
        updates = mocker.spy(module, "tool_update")
        module.play_motion("lean", music=False)  # a stop waits 1 s for level feet
        _wait_phase(module, "play")
        monkeypatch.setattr(sonic_motion_player, "STOP_TIMEOUT_S", 0.05)
        # Without the whole-ending cut (it would hand back at once): stop() gives up first.
        monkeypatch.setattr(sonic_motion_player, "_cut_s", lambda c: math.inf)
    wait_until(lambda: updates.call_count == 1)
    assert "no planner command was sent" in updates.call_args.args[1]


# ---------------------------------------------------------------- music


def test_the_music_helper_gets_the_volume_that_was_set(player, kit):
    player.set_music_volume(85)
    player.play_motion("wave", music=True)
    _wait_phase(player, "play")
    wait_until(lambda: (kit / "music.log").exists())
    assert (kit / "music.log").read_text().split()[4] == "85"
    assert "not the one running" in player.set_music_volume(40)
    player.stop_motion()
    _result(player)


def test_music_starts_at_play_and_stops_on_stop(player, kit):
    player.play_motion("wave", music=True)
    _wait_phase(player, "play")
    wait_until(lambda: (kit / "music.log").exists())
    lines = (kit / "music.log").read_text().splitlines()
    assert len(lines) == 1
    pid, iface, wav, offset, volume = lines[0].split()
    assert iface == "test0" and wav == str(kit / "music" / "wave_x1.wav") and volume == "30"
    assert abs(float(offset) + 0.15) < 0.02, offset
    assert Path(f"/proc/{pid}").exists()
    run = player._run
    player.stop_motion()
    wait_until(lambda: not Path(f"/proc/{pid}").exists(), timeout=3)
    assert run.player.state != "play"  # stopped when the kit's state left play (the pause)
    _result(player)
    assert len((kit / "music.log").read_text().splitlines()) == 1


# ---------------------------------------------------------------- confirmation


def test_result_says_not_confirmed_when_deploy_is_gone(player, deploy):
    player.play_motion("wave", music=False)
    _wait_phase(player, "play")
    player.stop_motion()
    _wait_phase(player, "ret")
    deploy.gone.set()
    result = _result(player)
    assert "planner return requested, not confirmed" in result, result


def test_module_stop_waits_for_late_confirmation(kit, tool_transport, mocker):
    deploy = FakeDeploy("late")
    try:
        with _player(kit, deploy, confirm_s=1.5) as module:
            updates = mocker.spy(module, "tool_update")
            module.play_motion("wave", music=False)
            _wait_phase(module, "play")
        result = updates.call_args.args[1]
        assert "control returned to SONIC's planner" in result, result
        _assert_safe_ending(_ending_log(deploy))
    finally:
        deploy.close()


def test_module_stop_reports_not_confirmed_when_none_comes(kit, tool_transport, mocker):
    deploy = FakeDeploy("never")
    try:
        with _player(kit, deploy) as module:
            updates = mocker.spy(module, "tool_update")
            module.play_motion("wave", music=False)
            _wait_phase(module, "play")
        returned = time.monotonic()
        result = updates.call_args.args[1]
        assert "planner return requested, not confirmed" in result, result
        commands = [(t, _flags(p)) for t, p in deploy.snapshot() if _kind(p) == "command"]
        first_pose_mode = next(i for i, (_, f) in enumerate(commands) if f == (1, 0, 0))
        first_planner = next(t for t, f in commands[first_pose_mode:] if f == (1, 0, 1))
        assert returned - first_planner >= FAST["confirm_s"] - 0.05
        _assert_safe_ending(_ending_log(deploy))
    finally:
        deploy.close()


# ---------------------------------------------------------------- shutdown timeout margin


def _ending_budget_s(motion: Any, c: dict[str, float]) -> float:
    """The module's admission budget from a stop request in play to the final verdict."""
    wait = motion.max_stop_wait_s(c["speed"], c["ramp_s"])
    return sonic_motion_player.safe_ending_s(wait, SimpleNamespace(**c))


TAIL_S = max(sonic_motion_player.SEND_FAILURE_BOUND_S, 2.0)  # after t_h, at most


def _ticks_to_done(motion: Any, c: dict[str, float], stop_on_play_tick: int) -> int:
    player = MotionPlayer(motion, speed=c["speed"], ramp_s=c["ramp_s"], return_s=c["return_s"])
    # The hold is over before a play-phase stop, so its length does not change the result.
    s = MotionSession(player, hold_s=0.5, settle_s=c["settle_s"])
    tick = played = 0
    while played < stop_on_play_tick:
        t = s.advance(tick)
        tick += t.pose is not None
        played += s.phase == "play"
    s.request_stop()
    n = 0
    while s.phase not in ("handback", "done"):
        t = s.advance(tick)
        tick += t.pose is not None
        n += 1
    return n  # ticks from the stop request to t_h


DEFAULTS = dict(speed=1.0, hold_s=2.0, ramp_s=0.3, return_s=2.0, settle_s=1.0, confirm_s=2.0)


@pytest.mark.parametrize(
    ("motion_name", "speed"), [("catch_long", 1.0), ("lean", 1.0), ("lean", 0.5)]
)
def test_stop_requested_on_each_tick_of_the_speed_ramp_finishes_inside_the_shutdown_timeout(
    motion_name, speed, kit, deploy, tool_transport, mocker
):
    c = DEFAULTS | {"speed": speed}
    path = DATA / "catch_long.npz" if motion_name == "catch_long" else kit / "motion" / "lean.npz"
    motion = load_motion(path)
    analysed = _ending_budget_s(motion, c)
    worst = (0, 0)
    for k in range(1, math.ceil(c["ramp_s"] * RATE) + 2):
        n = _ticks_to_done(motion, c, k)
        # The verdict comes by t_h + TAIL_S: inside the stop timeout, and past the analysed
        # ending (a stop during the ramp-up waits longer) by less than the margin.
        assert n / RATE + TAIL_S < sonic_motion_player.STOP_TIMEOUT_S, (k, n)
        assert n / RATE + TAIL_S - analysed < sonic_motion_player._ENDING_MARGIN_S, (k, n)
        worst = max(worst, (n, k))
    print(
        f"\n{motion_name} x{speed:g}: worst stop tick {worst[1]}: verdict by"
        f" {worst[0] / RATE + TAIL_S:.2f} s; analysed {analysed:.2f} s; stop timeout"
        f" {sonic_motion_player.STOP_TIMEOUT_S:.2f} s"
    )
    if motion_name != "lean" or speed != 1.0:
        return
    # One real-module run with the test timings, stopped by Module.stop() on the worst tick.
    fast = DEFAULTS | FAST
    fast_worst = max(
        range(1, math.ceil(fast["ramp_s"] * RATE) + 2),
        key=lambda k: _ticks_to_done(motion, fast, k),
    )
    with _player(kit, deploy) as module:
        updates = mocker.spy(module, "tool_update")
        module.play_motion("lean", music=False)
        run = module._run
        reached = threading.Event()
        original = run.session.advance
        play_ticks = [0]

        def advance(tick: int) -> Any:
            out = original(tick)
            if run.session.phase == "play":
                play_ticks[0] += 1
                if play_ticks[0] == fast_worst:
                    reached.set()
            return out

        mocker.patch.object(run.session, "advance", side_effect=advance)
        assert reached.wait(5)
        started = time.monotonic()
        module.stop()
        elapsed = time.monotonic() - started
    assert elapsed < sonic_motion_player.STOP_TIMEOUT_S, elapsed
    assert updates.call_count == 1 and "lean stopped at" in updates.call_args.args[1]
    _assert_safe_ending(_ending_log(deploy))
    print(f"real run: stop on play tick {fast_worst}: stop() took {elapsed:.2f} s")


def test_catch_long_worst_stop_with_failing_sends_ends_before_the_worker_kill(
    tmp_path, deploy, tool_transport, mocker
):
    """catch_long, stop at row 1054 (1.84 s wait), planner commands 1-4 sent, the 5th and every
    later send fails, the deploy never confirms: Module.stop() still logs a result under 10 s."""
    c = DEFAULTS | {"hold_s": 0.5}
    full = load_motion(DATA / "catch_long.npz")
    # Pure session: from a stop at row 1054 to the handback start, plus the verdict tail.
    player = MotionPlayer(full, speed=c["speed"], ramp_s=c["ramp_s"], return_s=c["return_s"])
    s = MotionSession(player, hold_s=0.5, settle_s=c["settle_s"])
    tick = 0
    while not (s.phase == "play" and player.cursor > 1053):
        tick += s.advance(tick).pose is not None
    row = player.cursor
    s.request_stop()
    n = 0
    while s.phase != "handback":
        tick += s.advance(tick).pose is not None
        n += 1
    pure = n / RATE + TAIL_S
    print(
        f"\npure session: stop at row {row:.1f} -> handback in {n / RATE:.2f} s; verdict by {pure:.2f} s"
    )
    assert pure < sonic_motion_player.WORKER_KILL_S - 1.0
    # Real module on a clip of catch_long from row 1000 (source frames 600..899): row 54 = 1054.
    kit = _make_kit(tmp_path)
    raw = np.load(DATA / "catch_long.npz")
    np.savez(
        kit / "motion" / "catch_cut.npz",
        q=raw["q"][600:900],
        fps=raw["fps"],
        feet_level=raw["feet_level"][600:900],
    )
    assert load_motion(kit / "motion" / "catch_cut.npz").max_stop_wait_s(1.0, 0.3) == 1.84
    deploy.mode = "never"
    with _player(
        kit, deploy, **{k: c[k] for k in ("hold_s", "return_s", "settle_s", "confirm_s")}
    ) as module:
        logged: list[tuple[float, str]] = []
        mocker.patch.object(
            module, "tool_update", side_effect=lambda _, m: logged.append((time.monotonic(), m))
        )
        assert module.play_motion("catch_cut", music=False).startswith("play_motion started")
        run = module._run
        state = _flaky_handback(module, 5, 0)
        reached = threading.Event()
        original_advance, original_stop = run.session.advance, run.session.request_stop
        stopped_at: list[float] = []

        def advance(tick: int) -> Any:
            out = original_advance(tick)
            if run.player.state == "play" and run.player.cursor > 53:
                reached.set()
            return out

        def request_stop() -> str:
            stopped_at.append(run.player.cursor)
            return original_stop()

        mocker.patch.object(run.session, "advance", side_effect=advance)
        mocker.patch.object(run.session, "request_stop", side_effect=request_stop)
        assert reached.wait(10)
        t0 = time.monotonic()
        module.stop()
        returned = time.monotonic() - t0
    assert len(logged) == 1, logged
    result = logged[0][1]
    assert "planner commands sent: 4/5" in result and "not confirmed" in result, result
    assert stopped_at and 53 < stopped_at[0] <= 56, stopped_at  # a 1.78-1.84 s wait
    log = deploy.snapshot()
    pose_mode = next(i for i, (_, p) in enumerate(log) if p == POSE_MODE_COMMAND)
    assert sum(p == PLANNER_COMMAND for _, p in log[pose_mode:]) == 4
    assert logged[0][0] - run.handback_t0 < 3.3
    first_cmd = run.first_planner_t - t0
    first_fail = state["first_fail"] - t0
    result_t = logged[0][0] - t0
    print(
        f"catch_long stop at row {1000 + stopped_at[0]:.1f}: from Module.stop(): first planner command"
        f" {first_cmd:.2f} s, 5th send first failure {first_fail:.2f} s, result logged"
        f" {result_t:.2f} s, stop() returned {returned:.2f} s"
    )
    assert returned < sonic_motion_player.WORKER_KILL_S


def test_player_runs_in_its_own_worker():
    assert SonicMotionPlayer.dedicated_worker is True


def test_emergency_return_windows_that_cannot_be_sent_are_reported(player, deploy, monkeypatch):
    _failing_encoder(monkeypatch, lambda n: n == MID_PLAY)
    poses = [0]

    def fail(message: bytes) -> bool:  # every window after the failure (the emergency return)
        if message.startswith(b"pose"):
            poses[0] += 1
            return poses[0] >= MID_PLAY
        return False

    with player._lock:
        player._pub = _FlakyPub(player._pub, fail)
    player.play_motion("wave", music=False)
    result = _result(player)
    assert result.startswith(
        "wave failed: ValueError: boom; start-pose return command could not be sent (0 of "
    ), result
    assert "return windows sent); planner commands sent: 5/5; control returned" in result, result
    _assert_safe_ending(_ending_log(deploy))


def _flag_body(value: int) -> bytes:
    return bytes(msgpack.packb({"index": 0, "planner_reference_active": [value]}))


def _on_first_pose_mode_command(module: Any, action: Callable[[], None]) -> None:
    """Run `action` (in the transmit thread) just before the run's first pose-mode command."""
    done = [False]

    def fail(message: bytes) -> bool:
        if message == POSE_MODE_COMMAND and not done[0]:
            done[0] = True
            action()
        return False

    with module._lock:
        module._pub = _FlakyPub(module._pub, fail)


@pytest.mark.parametrize(
    "feedback", ["explicit 1", "field missing", "undecodable", "stale 0", "fresh explicit 0"]
)
def test_play_needs_a_fresh_explicit_pose_mode_flag(feedback, kit, tool_transport, mocker):
    deploy = FakeDeploy()

    def act() -> None:
        if feedback == "stale 0":  # a 0 that arrives before the command, then nothing parseable
            deploy.body = _flag_body(0)
            time.sleep(0.1)
            deploy.body = b"\xc1"
            time.sleep(0.1)
        elif feedback != "fresh explicit 0":  # that one: the fake follows the commands
            deploy.body = {
                "explicit 1": _flag_body(1),
                "field missing": bytes(msgpack.packb({"index": 0})),
                "undecodable": b"\xc1",
            }[feedback]

    try:
        with _player(kit, deploy) as module:
            updates = mocker.spy(module, "tool_update")
            _on_first_pose_mode_command(module, act)
            module.play_motion("wave", music=True)
            if feedback == "fresh explicit 0":
                _wait_phase(module, "play")
                wait_until(lambda: (kit / "music.log").exists())
                module.stop_motion()
                wait_until(lambda: updates.call_count == 1)
                assert updates.call_args.args[1].startswith("wave stopped at")
                return
            wait_until(lambda: updates.call_count == 1)
            result = updates.call_args.args[1]
            assert result.startswith("wave pose mode was not confirmed; motion not played;"), result
            assert "engage again" in module.play_motion("wave", music=False)
        log = _ending_log(deploy)
        assert sum(_kind(p) == "pose" for _, p in log) == round(FAST["hold_s"] * RATE)
        assert all(np.ptp(_joint_pos(p), 0).max() == 0 for _, p in log if _kind(p) == "pose")
        _assert_safe_ending(log)
        assert not (kit / "music.log").exists()
    finally:
        deploy.close()


def test_error_before_any_pose_was_sent_hands_back(player, deploy, monkeypatch):
    _failing_encoder(monkeypatch, lambda n: True)
    mark = len(deploy.snapshot())
    player.play_motion("wave", music=False)
    result = _result(player)
    assert "failed: ValueError: boom; no pose had been sent, handed to the planner;" in result
    log = _ending_log(deploy, after=mark)
    assert not [p for _, p in log if _kind(p) == "pose"]
    assert [_flags(p) for _, p in log if _kind(p) == "command"] == [(1, 0, 1)] * 5


def test_emergency_return_with_yaw_keeps_unit_sign_continuous_quaternions(
    player, deploy, kit, monkeypatch
):
    fps = 30
    t = np.arange(91) / fps
    q = np.zeros((len(t), 36))
    q[:, 2] = 0.75
    yaw = 2.0 * t  # up to 6 rad: the source quaternion's sign flips past pi
    q[:, 3], q[:, 6] = np.cos(yaw / 2), np.sin(yaw / 2)
    q[:, 7:] = 0.2 * np.sin(np.pi * t)[:, None]
    np.savez(kit / "motion" / "yaw.npz", q=q, fps=np.float64(fps), feet_level=np.ones(len(t), bool))
    late = MID_PLAY + 40  # about 1.1 rad of yaw by then
    _failing_encoder(monkeypatch, lambda n: n == late)
    player.play_motion("yaw", music=False)
    result = _result(player)
    assert "slowdown skipped, start-pose return command sent" in result, result
    off = _POSE_HEAD + _ROWS * 29 * 4 * 2
    quats = [
        np.frombuffer(p[off : off + _ROWS * 16], "<f4").reshape(_ROWS, 4).astype(np.float64)
        for _, p in deploy.snapshot()
        if _kind(p) == "pose"
    ]
    for window in quats:
        assert np.allclose(np.linalg.norm(window, axis=1), 1.0, atol=1e-5)
        assert np.all(np.sum(window[1:] * window[:-1], axis=1) > 0)
    firsts = np.array([w[0] for w in quats])
    assert np.all(np.sum(firsts[1:] * firsts[:-1], axis=1) > 0)
    emergency = quats[late - 1 :]
    assert abs(np.dot(emergency[0][0], [1, 0, 0, 0])) < 0.9  # it starts well away from the start
    start = load_motion(kit / "motion" / "yaw.npz").quat[0].astype(np.float32)
    assert np.all(quats[-1] == start)
    _assert_safe_ending(_ending_log(deploy))


def test_tool_update_raising_does_not_hold_stop(kit, deploy, tool_transport, mocker):
    mocker.patch.object(threading, "excepthook")  # the supervisor re-raises after cleanup
    with _player(kit, deploy) as module:
        mocker.patch.object(module, "tool_update", side_effect=RuntimeError("stream gone"))
        stops = mocker.spy(module, "stop_tool")
        module.play_motion("wave", music=False)
        _wait_phase(module, "play")
        started = time.monotonic()
        module.stop()
        elapsed = time.monotonic() - started
    assert stops.call_count == 1 and module._run is None
    assert elapsed < 3.0, elapsed  # the ending itself, not the 9 s timeout
    _assert_safe_ending(_ending_log(deploy))


def test_a_fault_late_in_an_ordinary_stop_gets_its_own_error_deadline(
    kit, deploy, tool_transport, mocker, monkeypatch
):
    """An ordinary stop has no deadline; a fault late in its return starts the error ending's
    deadline (round 6, F5). The emergency return (2.5 s + 1 s) fits it, so nothing is cut."""
    real = sonic_motion_player.encode_pose_window
    ret_calls = [0]
    holder: list[Any] = []

    def encoder(*args: Any) -> bytes:
        if holder and holder[0]._run is not None and holder[0]._run.session.phase == "ret":
            ret_calls[0] += 1
            if ret_calls[0] == 120:  # 2.4 s into a 2.5 s return
                raise ValueError("late")
        return real(*args)

    monkeypatch.setattr(sonic_motion_player, "encode_pose_window", encoder)
    with _player(kit, deploy, return_s=2.5, settle_s=1.0, confirm_s=2.0) as module:
        holder.append(module)
        updates = mocker.spy(module, "tool_update")
        module.play_motion("lean", music=False)  # a stop waits up to 1 s for level feet
        _wait_phase(module, "play")
        asked = time.monotonic()
        module.stop_motion()
        wait_until(lambda: updates.call_count == 1)
    result = updates.call_args.args[1]
    assert "failed: ValueError: late" in result and "cut short" not in result, result
    log = _ending_log(deploy)
    pose_mode = next(i for i, (_, p) in enumerate(log) if _flags(p) == (1, 0, 0))
    first_planner = next(t for t, p in log[pose_mode:] if p == PLANNER_COMMAND)
    budget = sonic_motion_player.STOP_TIMEOUT_S - TAIL_S - sonic_motion_player._CUT_MARGIN_S
    print(
        f"\ndouble fault: handback {first_planner - asked:.2f} s after the stop (error deadline"
        f" {budget:.1f} s from the fault)"
    )
    assert first_planner - asked > budget  # longer than one budget from the stop: not cut
    _assert_safe_ending(log)


# ---------------------------------------------------------------- pose sends that fail


def _failing_pose_sends(
    module: Any, start: Callable[[Any], bool], ticks: int = 0
) -> dict[str, Any]:
    """Pose sends fail from the first one where start(run) holds: `ticks` of them, or every later
    one with ticks = 0. Other messages go out. state["first"]: time of the first failure."""
    state: dict[str, Any] = {"first": None, "failed": 0}

    def fail(message: bytes) -> bool:
        if not message.startswith(b"pose"):
            return False
        if state["first"] is None:
            if module._run is None or not start(module._run):
                return False
            state["first"] = time.monotonic()
        if ticks and state["failed"] >= ticks:
            return False
        state["failed"] += 1
        return True

    with module._lock:
        module._pub = _FlakyPub(module._pub, fail)
    return state


POSE_BOUND_S = 0.5  # sonic_motion_player.POSE_SEND_FAILURE_BOUND_S


def test_pose_sends_failing_in_the_return_hand_back_within_the_bound(player, deploy):
    state = _failing_pose_sends(player, lambda run: run.session.phase == "ret")
    player.play_motion("wave", music=False)
    run = player._run
    _wait_phase(player, "play")
    player.stop_motion()
    result = _result(player, timeout=8)
    assert run.handback_t0 - state["first"] < POSE_BOUND_S + 0.05
    assert result.startswith(
        "wave failed: pose send failed; start-pose return command could not be sent (0 of "
    ), result
    assert (
        " return windows sent); planner commands sent: 5/5; control returned to SONIC's planner"
        in result
    ), result
    _assert_safe_ending(_ending_log(deploy))
    assert "engage again" in player.play_motion("wave", music=False)
    assert player.engage().startswith("Engaged again")
    wait_until(player._in_planner)
    assert player.play_motion("wave", music=False).startswith("play_motion started")
    player.stop_motion()
    wait_until(lambda: player.stops.call_count == 2)


def test_every_send_failing_ends_the_run_within_both_bounds(player, deploy):
    failing = threading.Event()
    with player._lock:
        player._pub = _FlakyPub(player._pub, lambda _: failing.is_set())
    player.play_motion("wave", music=False)
    _wait_phase(player, "play")
    failing.set()
    started = time.monotonic()
    wait_until(lambda: player.stops.call_count == 1, timeout=8)
    elapsed = time.monotonic() - started
    failing.clear()
    result = _result(player)
    assert elapsed < POSE_BOUND_S + sonic_motion_player.SEND_FAILURE_BOUND_S + 0.3, elapsed
    assert result.startswith(
        "wave failed: pose send failed; start-pose return command could not be sent (0 of "
    ), result
    assert (
        "planner commands sent: 0/5; planner command send failed; no planner command was sent;"
        " return not confirmed" in result
    ), result
    assert "engage again" in player.play_motion("wave", music=False)


def test_pose_sends_failing_in_play_hand_back_within_the_bound(player, deploy):
    state = _failing_pose_sends(
        player, lambda run: run.session.phase == "play" and run.player.cursor > 10
    )
    player.play_motion("wave", music=False)
    run = player._run
    result = _result(player, timeout=8)
    assert run.handback_t0 - state["first"] < POSE_BOUND_S + 0.05
    assert result.startswith(
        "wave failed: pose send failed; start-pose return command could not be sent (0 of "
    ), result
    assert "planner commands sent: 5/5; control returned to SONIC's planner" in result, result
    _assert_safe_ending(_ending_log(deploy))
    assert "engage again" in player.play_motion("wave", music=False)


def test_short_pose_send_failure_returns_from_the_last_pose_sent(player, deploy, kit):
    _failing_pose_sends(player, lambda run: run.session.phase == "ret", ticks=10)
    player.play_motion("wave", music=False)
    _wait_phase(player, "play")
    player.stop_motion()
    result = _result(player, timeout=8)
    assert result.startswith("wave failed: pose send failed; "), result
    assert "start-pose return windows sent" in result and "control returned" in result, result
    log = _ending_log(deploy)
    _assert_safe_ending(log)
    times = np.array([t for t, p in log if _kind(p) == "pose"])
    poses = [p for _, p in log if _kind(p) == "pose"]
    gap = int(np.argmax(np.diff(times)))
    assert times[gap + 1] - times[gap] > 0.15  # the 10 failed ticks
    # The return goes on from row 0 of the last window that was sent, and reaches the start pose.
    assert np.array_equal(_joint_pos(poses[gap + 1])[0], _joint_pos(poses[gap])[0])
    start = load_motion(kit / "motion" / "wave.npz").joints[0][ISAAC_FROM_MOTOR].astype(np.float32)
    assert np.all(_joint_pos(poses[-1]) == start)
    assert "engage again" in player.play_motion("wave", music=False)


# ---------------------------------------------------------------- confirmation window


def _set_flag_at(deploy: FakeDeploy, at: float, value: int) -> None:
    time.sleep(max(0.0, at - time.monotonic()))
    with deploy.lock:
        deploy.active = value


def test_confirmation_inside_the_window_is_kept(kit, tool_transport, mocker):
    deploy = FakeDeploy("never")
    try:
        with _player(kit, deploy, confirm_s=2.0) as module:
            updates = mocker.spy(module, "tool_update")
            module.play_motion("wave", music=False)
            run = module._run
            _wait_phase(module, "play")
            module.stop_motion()
            wait_until(lambda: run.first_planner_t is not None)
            _set_flag_at(deploy, run.handback_t0 + 1.0, 1)
            _set_flag_at(deploy, time.monotonic() + 0.1, 0)
            wait_until(lambda: updates.call_count == 1)
        assert "control returned to SONIC's planner" in updates.call_args.args[1]
    finally:
        deploy.close()


def test_confirmation_after_the_window_does_not_count(kit, tool_transport, mocker):
    deploy = FakeDeploy("never")
    try:
        with _player(kit, deploy, confirm_s=2.0) as module:
            updates = mocker.spy(module, "tool_update")
            _flaky_handback(module, 5, 0)  # the verdict waits for the 3 s send-failure bound
            module.play_motion("wave", music=False)
            run = module._run
            _wait_phase(module, "play")
            module.stop_motion()
            wait_until(lambda: run.first_planner_t is not None)
            _set_flag_at(deploy, run.handback_t0 + 2.9, 1)
            wait_until(lambda: updates.call_count == 1)
            result = updates.call_args.args[1]
            assert "planner commands sent: 4/5" in result, result
            assert "planner return requested, not confirmed" in result, result
            assert not module._approved
            assert "engage again" in module.play_motion("wave", music=False)
    finally:
        deploy.close()


def test_planner_flag_before_the_first_successful_send_does_not_confirm(
    kit, tool_transport, mocker
):
    deploy = FakeDeploy("never")
    attempts = [0]
    try:
        with _player(kit, deploy, confirm_s=2.0) as module:
            updates = mocker.spy(module, "tool_update")

            def fail(message: bytes) -> bool:
                run = module._run
                if message != PLANNER_COMMAND or run is None or run.mode != "handback":
                    return False
                attempts[0] += 1
                if attempts[0] == 1:  # a 1 arrives while the first attempts fail
                    _set_flag_at(deploy, 0, 1)
                    time.sleep(0.1)
                if attempts[0] == 4:  # back to 0 before the first send that goes out
                    _set_flag_at(deploy, 0, 0)
                    time.sleep(0.1)
                return attempts[0] < 4

            with module._lock:
                module._pub = _FlakyPub(module._pub, fail)
            module.play_motion("wave", music=False)
            _wait_phase(module, "play")
            module.stop_motion()
            wait_until(lambda: updates.call_count == 1)
        assert "planner return requested, not confirmed" in updates.call_args.args[1]
    finally:
        deploy.close()


# ---------------------------------------------------------------- round 3 additions


def test_repeated_short_pose_send_outages_still_end_by_the_whole_ending_deadline(
    kit, deploy, tool_transport, mocker
):
    """0.4 s of failed pose sends, then one success, forever, from the first ret tick: the streak
    clock never fires; the error ending's deadline (from the first error) still hands back."""
    with _player(kit, deploy) as module:
        updates = mocker.spy(module, "tool_update")
        sends = [0]

        def fail(message: bytes) -> bool:
            run = module._run
            if not message.startswith(b"pose") or run is None:
                return False
            if not sends[0] and run.session.phase != "ret":
                return False
            sends[0] += 1
            return sends[0] % 21 != 0  # 20 failed (0.4 s), then one sent

        with module._lock:
            module._pub = _FlakyPub(module._pub, fail)
        module.play_motion("wave", music=False)
        run = module._run
        _wait_phase(module, "play")
        asked = time.monotonic()
        module.stop_motion()
        wait_until(lambda: updates.call_count == 1, timeout=12)
        reported = time.monotonic() - asked
    result = updates.call_args.args[1]
    deadline = sonic_motion_player.STOP_TIMEOUT_S - TAIL_S - sonic_motion_player._CUT_MARGIN_S
    print(
        f"\nstreaks: handback {run.handback_t0 - run.error_t:.2f} s after the first error,"
        f" result {reported:.2f} s after the stop"
    )
    assert run.cut_short and not run.pose_gave_up
    assert result.startswith("wave failed: pose send failed;") and "cut short" in result, result
    assert deadline - 0.1 < run.handback_t0 - run.error_t < deadline + 0.1
    assert reported < sonic_motion_player.STOP_TIMEOUT_S
    _assert_safe_ending(_ending_log(deploy))


@pytest.mark.parametrize("phase", ["play", "ret"])
def test_no_jump_after_a_short_pose_send_outage(phase, player, deploy):
    seen = [0]

    def start(run: Any) -> bool:  # ten ticks into the phase
        seen[0] += run.session.phase == phase
        return seen[0] > 10

    _failing_pose_sends(player, start, ticks=10)
    player.play_motion("wave", music=False)
    _wait_phase(player, "play")
    if phase == "ret":
        time.sleep(0.2)
        player.stop_motion()
    result = _result(player, timeout=8)
    assert result.startswith("wave failed: pose send failed; "), result
    log = _ending_log(deploy)
    times = np.array([t for t, p in log if _kind(p) == "pose"])
    poses = [p for _, p in log if _kind(p) == "pose"]
    gap = int(np.argmax(np.diff(times)))
    assert times[gap + 1] - times[gap] > 0.15  # the outage
    rows = np.array([_joint_pos(p)[0] for p in poses])
    steps = np.abs(np.diff(rows, axis=0)).max(axis=1)
    normal = steps[gap - 5 : gap].max()  # the same phase, just before the outage
    assert steps[gap] <= normal + 1e-6, (steps[gap], normal)
    assert _first_frame_index(poses[gap + 1]) == _first_frame_index(poses[gap]) + 1
    assert "engage again" in player.play_motion("wave", music=False)


def test_malformed_feedback_during_play_counts_as_feedback_loss(player, deploy, kit):
    player.play_motion("wave", music=True)
    _wait_phase(player, "play")
    wait_until(lambda: (kit / "music.log").exists())
    pid = (kit / "music.log").read_text().split()[0]
    deploy.body = b"\xc1"  # the link stays up; no message carries a valid state
    result = _result(player)
    assert "deploy feedback was lost (packets were still arriving" in result, result
    assert "not confirmed" in result, result
    assert not Path(f"/proc/{pid}").exists()
    _assert_safe_ending(_ending_log(deploy))
    assert "engage again" in player.play_motion("wave", music=False)


def test_catch_long_pose_sends_failing_from_the_return_timeline(
    tmp_path, deploy, tool_transport, mocker
):
    """catch_long stopped at row 1054, every pose send fails from the first ret tick."""
    kit = _make_kit(tmp_path)
    raw = np.load(DATA / "catch_long.npz")
    np.savez(
        kit / "motion" / "catch_cut.npz",
        q=raw["q"][600:900],
        fps=raw["fps"],
        feet_level=raw["feet_level"][600:900],
    )
    c = DEFAULTS | {"hold_s": 0.5}
    with _player(
        kit, deploy, **{k: c[k] for k in ("hold_s", "return_s", "settle_s", "confirm_s")}
    ) as module:
        logged: list[float] = []
        mocker.patch.object(
            module, "tool_update", side_effect=lambda _, m: logged.append(time.monotonic())
        )
        state = _failing_pose_sends(module, lambda run: run.session.phase == "ret")
        module.play_motion("catch_cut", music=False)
        run = module._run
        wait_until(lambda: run.player.state == "play" and run.player.cursor > 53)
        asked = time.monotonic()
        module.stop_motion()
        wait_until(lambda: bool(logged), timeout=10)
    first_fail, handback, result = (
        state["first"] - asked,
        run.handback_t0 - asked,
        logged[0] - asked,
    )
    print(
        f"\ncatch_long row 1054, pose sends fail from ret: stop 0.00 s, first pose-send failure"
        f" {first_fail:.2f} s, handback {handback:.2f} s, result {result:.2f} s"
    )
    assert run.pose_gave_up
    assert handback - first_fail < POSE_BOUND_S + 0.05
    assert result < sonic_motion_player.STOP_TIMEOUT_S


# ---------------------------------------------------------------- round 4


def _repeated_pose_outages(module: Any) -> None:
    """From the first ret tick: 20 failed pose sends (0.4 s), then one sent, forever."""
    sends = [0]

    def fail(message: bytes) -> bool:
        run = module._run
        if not message.startswith(b"pose") or run is None:
            return False
        if not sends[0] and run.session.phase != "ret":
            return False
        sends[0] += 1
        return sends[0] % 21 != 0

    with module._lock:
        module._pub = _FlakyPub(module._pub, fail)


def _failing_planner_sends(module: Any, for_s: float) -> None:
    """Handback planner commands fail for `for_s` from the first attempt (math.inf: always)."""
    first: list[float] = []
    inner = module._pub

    def fail(message: bytes) -> bool:
        run = module._run
        if message != PLANNER_COMMAND or run is None or run.mode != "handback":
            return False
        if not first:
            first.append(time.monotonic())
        return time.monotonic() - first[0] < for_s

    with module._lock:
        module._pub = _FlakyPub(inner, fail)


def _stop_from_play(
    kit, deploy, mocker, planner_fail_s: float, module_stop: bool = True
) -> tuple[Any, list, float]:
    """A stop request mid play (Module.stop(), or stop_motion), with repeated pose outages from
    ret and planner sends failing for planner_fail_s. Returns the run, the results with their
    times from the stop request, and how long Module.stop() took (or the result, for
    stop_motion)."""
    with _player(kit, deploy) as module:
        logged: list[tuple[float, str]] = []
        mocker.patch.object(
            module, "tool_update", side_effect=lambda _, m: logged.append((time.monotonic(), m))
        )
        _repeated_pose_outages(module)
        _failing_planner_sends(module, planner_fail_s)
        module.play_motion("wave", music=False)
        run = module._run
        _wait_phase(module, "play")
        entry = time.monotonic()
        if module_stop:
            module.stop()
        else:
            module.stop_motion()
            wait_until(lambda: bool(logged), timeout=12)
        total = time.monotonic() - entry
    return run, [(t - entry, m) for t, m in logged], total


def _planner_commands_on_the_wire(deploy: FakeDeploy) -> int:
    time.sleep(0.3)  # in flight
    log = deploy.snapshot()
    pose_mode = next(i for i, (_, p) in enumerate(log) if p == POSE_MODE_COMMAND)
    return sum(p == PLANNER_COMMAND for _, p in log[pose_mode:])


def test_stop_logs_the_result_before_its_timeout_when_planner_sends_fail(
    kit, deploy, tool_transport, mocker
):
    run, logged, total = _stop_from_play(kit, deploy, mocker, math.inf)
    print(
        f"\nplanner sends failing: results {[(round(t, 2), m) for t, m in logged]}, stop() {total:.2f} s"
    )
    assert logged and logged[0][0] < sonic_motion_player.STOP_TIMEOUT_S, logged
    assert "planner commands sent: 0/5" in logged[0][1], logged
    assert total < sonic_motion_player.WORKER_KILL_S


# Planner sends fail for X s from t_h; the confirmation window is t_h + 0.6 s (FAST).
_HANDBACK_CASES = {
    0.3: "control returned to SONIC's planner",  # the [1] answers the first success, in the window
    2.5: "planner return requested, not confirmed",
    2.9: "planner return requested, not confirmed",
}


@pytest.mark.parametrize("planner_fail_s", list(_HANDBACK_CASES))
def test_module_stop_does_not_cut_the_handback_short(planner_fail_s, kit, tool_transport, mocker):
    """The same faults, ended once by stop_motion and once by Module.stop(): the same kind of
    handback and the same, pinned, confirmation verdict."""
    for module_stop in (False, True):
        deploy = FakeDeploy()
        try:
            run, logged, took = _stop_from_play(kit, deploy, mocker, planner_fail_s, module_stop)
            wire = _planner_commands_on_the_wire(deploy)
        finally:
            deploy.close()
        assert len(logged) == 1, logged
        result = logged[0][1]
        print(
            f"\nplanner fails {planner_fail_s} s, module stop {module_stop}: {wire} on the wire,"
            f" result at {logged[0][0]:.2f} s, took {took:.2f} s: {result}"
        )
        assert result.rsplit("; ", 1)[1].startswith(_HANDBACK_CASES[planner_fail_s]), result
        assert run.commands_ok == wire
        if planner_fail_s == 2.9:
            # At the 3.0 s bound: one or two sends get out (jitter); the result says how many.
            assert 1 <= wire <= 4, result
            assert f"planner commands sent: {wire}/5; planner command send failed" in result
        else:
            assert wire == 5, result
        assert took < sonic_motion_player.WORKER_KILL_S


def test_stop_returns_before_the_worker_kill_in_the_worst_case(kit, deploy, tool_transport, mocker):
    """A transmit thread blocked while it holds _lock, a music helper that ignores SIGTERM and a
    deploy that stops reading: Module.stop() still returns before entry + 10 s."""
    helper = kit / "music_helper" / "build" / "dance_music"
    helper.write_text(
        f'#!/bin/sh\ntrap \'\' TERM\necho "$$ $*" >> "{kit / "music.log"}"\nexec sleep 60\n'
    )
    release = threading.Event()
    stuck = threading.Event()
    logged = [mocker.spy(sonic_motion_player.logger, m) for m in ("info", "warning")]
    errors = mocker.spy(sonic_motion_player.logger, "error")
    with _player(kit, deploy) as module:

        def fail(message: bytes) -> bool:
            if stuck.is_set():
                release.wait(30)  # the transmit thread blocks inside a send, holding _lock
            return False

        with module._lock:
            module._pub = _FlakyPub(module._pub, fail)
        module.play_motion("wave", music=True)
        _wait_phase(module, "play")
        wait_until(lambda: (kit / "music.log").exists())
        pid = (kit / "music.log").read_text().split()[0]
        deploy.not_reading.set()
        stuck.set()
        time.sleep(0.1)
        entry = time.monotonic()
        module.stop()
        total = time.monotonic() - entry
        release.set()
    calls = [c for spy in logged for c in spy.call_args_list]
    timeline = next(c.kwargs for c in calls if c.args == ("Module stopped",))
    print(f"\nworst case: stop() {total:.2f} s; {timeline}")
    assert total < sonic_motion_player.WORKER_KILL_S, total
    assert not Path(f"/proc/{pid}").exists()  # killed and reaped
    timeouts = [
        c.kwargs["result"] for c in errors.call_args_list if "stop timeout" in str(c.args[0])
    ]
    assert timeouts == [
        "wave did not report before the stop timeout (session); planner commands sent: 0/5;"
        " return not confirmed"
    ], timeouts


@pytest.mark.parametrize("phase", ["play", "stopping", "ret", "settle"])
def test_a_planner_flag_after_pose_mode_entry_ends_the_run(phase, player, deploy, kit):
    state: dict[str, Any] = {"n": 0, "at": None}

    phases: list[str] = []

    def fail(message: bytes) -> bool:
        run = player._run
        if message.startswith(b"pose") and run is not None:
            phases.append(run.session.phase if run.mode == "session" else run.mode)
        if message.startswith(b"pose") and run is not None and run.session.phase == phase:
            state["n"] += 1
            if state["n"] == 3 and state["at"] is None:
                with deploy.lock:
                    deploy.active = 1  # the deploy left pose mode by itself
                state["at"] = time.monotonic()
        return False

    with player._lock:
        player._pub = _FlakyPub(player._pub, fail)
    player.play_motion("wave", music=True)
    _wait_phase(player, "play")
    wait_until(lambda: (kit / "music.log").exists())
    pid = (kit / "music.log").read_text().split()[0]
    if phase != "play":
        time.sleep(0.2)
        player.stop_motion()
    result = _result(player)
    assert result.startswith("wave failed: the deploy left pose mode by itself;"), result
    log = _ending_log(deploy)
    n, m = _received_ret_windows(log, phases), _ret_windows(FAST["return_s"])
    blend = {
        "play": "no return blend: the deploy switched to the planner during the dance",
        "stopping": "no return blend: the deploy switched to the planner during the slowdown",
        "ret": f"return stopped ({n} of {m} return windows sent): the deploy switched to the"
        " planner during the start-pose return",
        "settle": f"return complete ({n} of {m} return windows sent): the deploy switched to the"
        " planner during the settle",
    }
    assert blend[phase] in result, result
    if phase in ("ret", "settle"):
        assert "no return blend" not in result and (phase == "ret") == (n < m), (n, m, result)
    last_pose = max(t for t, p in log if _kind(p) == "pose")
    # No pose window after the tick that saw the third [1] in a row (3 messages, 20 ms apart).
    assert last_pose - state["at"] < 0.15
    _assert_safe_ending(log)
    assert not Path(f"/proc/{pid}").exists()
    assert "engage again" in player.play_motion("wave", music=False)
    text = player.engage()
    assert text.startswith("Engaged again") and "ended with an error" in text, text


ACCEPTED_FLAGS = [([0], 0), ([1], 1), ([0.0], 0), ([-0.0], 0), ([1.0], 1)]
REJECTED_FLAGS = [[False], [True], ["1"], [None], [[1]], [0, 1], [], [2], [0.5], 1, None]


@pytest.mark.parametrize(
    ("shape", "value"), ACCEPTED_FLAGS + [(s, None) for s in REJECTED_FLAGS], ids=repr
)
def test_planner_flag_shapes(shape, value, kit, deploy, tool_transport):
    deploy.body = bytes(msgpack.packb({"index": 0, "planner_reference_active": shape}))
    with _player(kit, deploy, engage=False) as module:
        wait_until(lambda: time.monotonic() - module._rx_t < 0.1)
        time.sleep(0.1)
        assert module._flag[1] == value
        assert module._fresh() == (value is not None)
        # Engage always sends; only a valid [1] confirms it, and only a valid state admits a play.
        text = module.engage()
        assert ("sent 5/5, confirmed" in text) == (value == 1), text
        if value is None:
            assert "No fresh feedback" in module.play_motion("wave", music=False)
        elif value == 0:
            assert "does not report planner control" in module.play_motion("wave", music=False)


@pytest.mark.parametrize(("shape", "plays"), [([0.0], True), ([False], False)], ids=repr)
def test_pose_mode_entry_uses_the_flag_shapes(shape, plays, kit, tool_transport, mocker):
    deploy = FakeDeploy()

    def act() -> None:
        deploy.body = bytes(msgpack.packb({"index": 0, "planner_reference_active": shape}))

    try:
        with _player(kit, deploy) as module:
            updates = mocker.spy(module, "tool_update")
            _on_first_pose_mode_command(module, act)
            module.play_motion("wave", music=False)
            wait_until(lambda: module._run is None or module._run.played)
            time.sleep(0.1)
            module.stop_motion()
            wait_until(lambda: updates.call_count == 1)
            result = updates.call_args.args[1]
            assert result.startswith("wave pose mode was not confirmed") != plays, result
    finally:
        deploy.close()


def test_engage_after_an_error_ending_says_why(player, deploy, monkeypatch):
    _failing_encoder(monkeypatch, lambda n: n == MID_PLAY)
    player.play_motion("wave", music=False)
    assert "control returned" in _result(player)
    wait_until(player._in_planner)
    text = player.engage()
    assert text.startswith("Engaged again") and "ended with an error" in text, text
    assert "did not report planner control" not in text


def _flag_in_play(player: Any, deploy: FakeDeploy, ones: int | None = None) -> None:
    """The deploy reports [1] from the 10th play tick on (it switched to the planner); with
    `ones`, it goes silent after that many [1] messages."""
    n = [0]

    def fail(message: bytes) -> bool:
        run = player._run
        if message.startswith(b"pose") and run is not None and run.session.phase == "play":
            n[0] += 1
            if n[0] == 10:
                with deploy.lock:
                    deploy.active, deploy.ones_left = 1, ones
        return False

    with player._lock:
        player._pub = _FlakyPub(player._pub, fail)


def test_a_planner_flag_in_play_then_silence_is_not_a_confirmation(player, deploy):
    # Exactly the [1] messages that end the dance, then silence: none can confirm.
    _flag_in_play(player, deploy, ones=sonic_motion_player.PLANNER_SEEN_N)
    player.play_motion("wave", music=False)
    run = player._run
    result = _result(player)
    assert result.startswith("wave failed: the deploy left pose mode by itself;"), result
    assert (
        "the deploy switched to the planner during the dance; planner return requested, not"
        " confirmed" in result
    ), result
    assert not run.confirmed
    deploy.silent.clear()
    wait_until(player._in_planner)
    assert "engage again" in player.play_motion("wave", music=False)


def test_a_planner_flag_in_play_that_goes_on_confirms_but_is_not_clean(player, deploy):
    _flag_in_play(player, deploy)
    player.play_motion("wave", music=False)
    result = _result(player)
    assert result.startswith("wave failed: the deploy left pose mode by itself;"), result
    assert "control returned to SONIC's planner" in result, result
    assert not player._approved
    assert "engage again" in player.play_motion("wave", music=False)


def test_a_planner_flag_before_the_first_successful_send_after_the_error_does_not_confirm(
    player, deploy
):
    deploy.mode = "never"  # the fake does not answer the planner commands itself
    n = [0]
    attempts = [0]

    def fail(message: bytes) -> bool:
        run = player._run
        if run is None:
            return False
        if message.startswith(b"pose") and run.session.phase == "play":
            n[0] += 1
            if n[0] == 10:
                _set_flag_at(deploy, 0, 1)
        if message == PLANNER_COMMAND and run.mode == "handback":
            attempts[0] += 1
            if attempts[0] == 10:  # back to 0 before the first send that goes out
                _set_flag_at(deploy, 0, 0)
                time.sleep(0.1)
            return attempts[0] < 10
        return False

    with player._lock:
        player._pub = _FlakyPub(player._pub, fail)
    player.play_motion("wave", music=False)
    run = player._run
    result = _result(player)
    assert run.left_pose_mode and not run.confirmed
    assert "planner return requested, not confirmed" in result, result


# ---------------------------------------------------------------- round 5


def _record_phases(module: Any) -> list[str]:
    """Wraps the PUB: the session phase (or the run mode) of every pose window sent, in order."""
    phases: list[str] = []

    def fail(message: bytes) -> bool:
        run = module._run
        if message.startswith(b"pose") and run is not None:
            phases.append(run.session.phase if run.mode == "session" else run.mode)
        return False

    with module._lock:
        module._pub = _FlakyPub(module._pub, fail)
    return phases


def _ret_windows(return_s: float) -> int:
    """M: the session's start-pose return windows, the blend's end row included."""
    return math.ceil(return_s * RATE) + 1


def _received_ret_windows(log: list[tuple[float, bytes]], phases: list[str]) -> int:
    poses = [p for _, p in log if _kind(p) == "pose"]
    assert len(poses) == len(phases), (len(poses), len(phases))
    return phases.count("ret")


def _logged_results(module: Any, mocker: Any) -> list[tuple[float, str]]:
    logged: list[tuple[float, str]] = []
    mocker.patch.object(
        module, "tool_update", side_effect=lambda _, m: logged.append((time.monotonic(), m))
    )
    return logged


def _timeline(spies: list[Any]) -> dict[str, Any]:
    calls = [c for spy in spies for c in spy.call_args_list]
    return next(c.kwargs for c in calls if c.args == ("Module stopped",))


@pytest.mark.parametrize("stall_s", [0.3, 1.0])
def test_a_transmit_stall_as_stop_enters_does_not_lose_the_stop(
    stall_s, kit, deploy, tool_transport, mocker
):
    """The transmit thread holds _lock for stall_s once, as stop() enters, then runs normally."""
    armed, holding = threading.Event(), threading.Event()

    def fail(message: bytes) -> bool:
        if armed.is_set() and message.startswith(b"pose"):
            armed.clear()
            holding.set()
            time.sleep(stall_s)  # one slow send, inside the tick's _lock
        return False

    with _player(kit, deploy) as module:
        logged = _logged_results(module, mocker)
        with module._lock:
            module._pub = _FlakyPub(module._pub, fail)
        module.play_motion("wave", music=False)
        run = module._run
        _wait_phase(module, "play")
        armed.set()
        assert holding.wait(5)
        module.stop()
        returned = time.monotonic()
    assert len(logged) == 1 and logged[0][0] < returned, logged
    result = logged[0][1]
    assert result.startswith("wave stopped at"), result
    assert "control returned to SONIC's planner" in result, result
    assert run.error is None and not run.cut_short
    _assert_safe_ending(_ending_log(deploy))


def test_stop_returns_in_time_when_a_finished_runs_tool_update_blocks(
    kit, deploy, tool_transport, mocker
):
    release, inside = threading.Event(), threading.Event()
    spies = [mocker.spy(sonic_motion_player.logger, m) for m in ("info", "warning")]
    with _player(kit, deploy) as module:
        mocker.patch.object(
            module, "tool_update", side_effect=lambda *_: (inside.set(), release.wait(20))
        )
        module.play_motion("wave", music=False)
        assert inside.wait(15)
        entry = time.monotonic()
        module.stop()
        took = time.monotonic() - entry
    release.set()
    timeline = _timeline(spies)
    print(f"\ntool_update blocked before stop(): stop() {took:.2f} s; {timeline}")
    assert took < sonic_motion_player.WORKER_KILL_S, took
    assert timeline["skipped"] is None, timeline


def test_stop_returns_in_time_when_the_results_tool_update_blocks(
    kit, deploy, tool_transport, mocker
):
    release = threading.Event()
    spies = [mocker.spy(sonic_motion_player.logger, m) for m in ("info", "warning")]
    errors = mocker.spy(sonic_motion_player.logger, "error")
    with _player(kit, deploy) as module:
        mocker.patch.object(module, "tool_update", side_effect=lambda *_: release.wait(20))
        module.play_motion("wave", music=False)
        _wait_phase(module, "play")
        entry = time.monotonic()
        module.stop()
        took = time.monotonic() - entry
    release.set()
    timeline = _timeline(spies)
    print(f"\ntool_update blocked after stop(): stop() {took:.2f} s; {timeline}")
    assert took < sonic_motion_player.WORKER_KILL_S, took
    assert timeline["result_logged_s"] is not None, timeline
    assert _planner_commands_on_the_wire(deploy) == 5
    timeouts = [c for c in errors.call_args_list if "stop timeout" in str(c.args[0])]
    assert not timeouts, timeouts  # the result was logged: no "did not report" line


def test_stop_returns_in_time_when_engage_waits_on_a_stuck_transmit_thread(
    kit, deploy, tool_transport, mocker
):
    release, stuck, holding = threading.Event(), threading.Event(), threading.Event()

    def fail(message: bytes) -> bool:
        if stuck.is_set():
            holding.set()
            release.wait(20)  # the transmit thread blocks inside a send, holding _lock
        return False

    answers: list[str] = []
    with _player(kit, deploy) as module:
        with module._lock:
            module._pub = _FlakyPub(module._pub, fail)
        stuck.set()
        assert holding.wait(2)
        with deploy.lock:
            deploy.active = 0  # the deploy does not report the planner: engage sends again
        time.sleep(0.1)
        operator = threading.Thread(target=lambda: answers.append(module.engage()), daemon=True)
        operator.start()
        time.sleep(0.3)
        entry = time.monotonic()
        module.stop()
        took = time.monotonic() - entry
        operator.join(1.0)
        release.set()
    print(f"\nengage waiting on a stuck transmit thread: stop() {took:.2f} s; engage {answers}")
    assert took < sonic_motion_player.WORKER_KILL_S, took
    assert answers and answers[0].startswith("Not processed"), answers


def _catch_cut_kit(tmp_path: Path) -> Path:
    """A kit with catch_long's rows 1000..1299 as catch_cut: row 54 is catch_long's 1054."""
    kit = _make_kit(tmp_path)
    raw = np.load(DATA / "catch_long.npz")
    np.savez(
        kit / "motion" / "catch_cut.npz",
        q=raw["q"][600:900],
        fps=raw["fps"],
        feet_level=raw["feet_level"][600:900],
    )
    return kit


def _slow_ticks(module: Any, mocker: Any, tick_work_s: float = 0.022) -> None:
    """Each tick takes tick_work_s: with no catch-up, ticks come about 42 ms apart."""
    original = module._send_tick

    def slow() -> None:
        time.sleep(tick_work_s)
        original()

    mocker.patch.object(module, "_send_tick", side_effect=slow)


def _slow_kit(tmp_path: Path, name: str) -> tuple[Path, str, int]:
    """bad_hit (stopped mid-play, row 150) or catch_long's row 1054 (catch_cut, row 54)."""
    if name == "catch_long":
        return _catch_cut_kit(tmp_path), "catch_cut", 53
    kit = _make_kit(tmp_path)
    (kit / "motion" / "bad_hit.npz").write_bytes((DATA / "bad_hit.npz").read_bytes())
    return kit, "bad_hit", 150


def _start_pose_error(kit: Path, name: str, log: list[tuple[float, bytes]]) -> float:
    start = load_motion(kit / "motion" / f"{name}.npz").joints[0][ISAAC_FROM_MOTOR]
    last = [p for _, p in log if _kind(p) == "pose"][-1]
    return float(np.abs(_joint_pos(last)[0] - start).max())


@pytest.mark.parametrize("motion", ["bad_hit", "catch_long"])
def test_stop_motion_with_slow_ticks_completes_the_return(
    motion, tmp_path, deploy, tool_transport, mocker
):
    """No cut for an ordinary stop: slowdown, return and settle complete, however long."""
    kit, name, row = _slow_kit(tmp_path, motion)
    c = DEFAULTS | {"hold_s": 0.5}
    with _player(
        kit, deploy, **{k: c[k] for k in ("hold_s", "return_s", "settle_s", "confirm_s")}
    ) as module:
        logged = _logged_results(module, mocker)
        module.play_motion(name, music=False)
        run = module._run
        wait_until(lambda: run.player.state == "play" and run.player.cursor > row)
        _slow_ticks(module, mocker)
        asked = time.monotonic()
        module.stop_motion()
        wait_until(lambda: bool(logged), timeout=30)
        log = _ending_log(deploy)
    result = logged[0][1]
    error = _start_pose_error(kit, name, log)
    # The settle on the receive log: the trailing windows that hold the start pose exactly.
    start = load_motion(kit / "motion" / f"{name}.npz").joints[0][ISAAC_FROM_MOTOR]
    poses = [(t, p) for t, p in log if _kind(p) == "pose"]
    held = 0
    while held < len(poses) and np.array_equal(
        _joint_pos(poses[-1 - held][1]), np.tile(start.astype(np.float32), (_ROWS, 1))
    ):
        held += 1
    first_held = poses[-held][0]
    first_command = min(t for t, p in log if p == PLANNER_COMMAND and t > asked)
    print(
        f"\nsettle held on the wire: {held} windows, {poses[-1][0] - first_held:.2f} s; first"
        f" planner command {first_command - first_held:.2f} s after the first held window"
    )
    assert held >= round(c["settle_s"] * RATE), held
    assert first_command - first_held >= c["settle_s"], first_command - first_held
    assert first_command > poses[-1][0]
    print(
        f"\nstop_motion, slow ticks, {motion}: handback {run.handback_t0 - asked:.2f} s,"
        f" result {logged[0][0] - asked:.2f} s, last pose vs start pose {error:.5f} rad: {result}"
    )
    assert run.max_gap_s > 0.035, run.max_gap_s
    assert not run.cut_short and "cut short" not in result and "deadline" not in result, result
    assert run.session.outcome is not None and run.session.outcome.startswith("stopped")
    assert error < 1e-3, error
    _assert_safe_ending(log)


@pytest.mark.parametrize("motion", ["bad_hit", "catch_long"])
def test_module_stop_with_slow_ticks_cuts_on_the_shutdown_deadline(
    motion, tmp_path, deploy, tool_transport, mocker
):
    kit, name, row = _slow_kit(tmp_path, motion)
    c = DEFAULTS | {"hold_s": 0.5}
    with _player(
        kit, deploy, **{k: c[k] for k in ("hold_s", "return_s", "settle_s", "confirm_s")}
    ) as module:
        logged = _logged_results(module, mocker)
        phases = _record_phases(module)
        module.play_motion(name, music=False)
        run = module._run
        wait_until(lambda: run.player.state == "play" and run.player.cursor > row)
        _slow_ticks(module, mocker)
        entry = time.monotonic()
        module.stop()
        returned = time.monotonic() - entry
    assert len(logged) == 1, logged
    result = logged[0][1]
    log = deploy.snapshot()
    n, m = _received_ret_windows(log, phases), _ret_windows(c["return_s"])
    assert re.search(rf"[ (]{n} of {m} return windows sent\)", result), (n, m, result)
    commands = [t - entry for t, p in log if p == PLANNER_COMMAND and t > entry]
    print(
        f"\nModule.stop(), slow ticks, {motion}: handback {run.handback_t0 - entry:.2f} s,"
        f" planner commands at {[round(t, 2) for t in commands]}, result"
        f" {logged[0][0] - entry:.2f} s, stop() {returned:.2f} s: {result}"
    )
    assert run.cut_short and "shutdown deadline" in result, result
    assert len(commands) == 5 and commands[-1] < sonic_motion_player.STOP_TIMEOUT_S, commands
    assert "planner commands sent" not in result, result  # all 5, as on the wire
    assert logged[0][0] - entry < returned < sonic_motion_player.WORKER_KILL_S


@pytest.mark.parametrize("stray", [1, 2])
def test_stray_planner_flags_in_play_are_ignored(stray, player, deploy, mocker):
    warnings = mocker.spy(sonic_motion_player.logger, "warning")
    n = [0]

    def fail(message: bytes) -> bool:
        run = player._run
        if message.startswith(b"pose") and run is not None and run.session.phase == "play":
            n[0] += 1
            if n[0] in (10, 60):  # two bursts: the warning comes once per run
                with deploy.lock:
                    deploy.burst = stray
        return False

    with player._lock:
        player._pub = _FlakyPub(player._pub, fail)
    player.play_motion("wave", music=False)
    result = _result(player)
    assert result.startswith("wave finished; control returned to SONIC's planner"), result
    assert player._approved
    stray_warnings = [c for c in warnings.call_args_list if "in a row" in str(c.args[0])]
    assert len(stray_warnings) == 1, warnings.call_args_list


def test_a_planner_flag_during_the_emergency_return_says_where(player, deploy, monkeypatch):
    _failing_encoder(monkeypatch, lambda n: n == MID_PLAY)
    m = [0]

    def fail(message: bytes) -> bool:
        run = player._run
        if message.startswith(b"pose") and run is not None and run.mode == "emergency":
            m[0] += 1
            if m[0] == 10:
                with deploy.lock:
                    deploy.active = 1
        return False

    with player._lock:
        player._pub = _FlakyPub(player._pub, fail)
    player.play_motion("wave", music=False)
    result = _result(player)
    assert "switched to the planner during the start-pose return (" in result, result
    assert "windows sent)" in result and "during the dance" not in result, result


def test_a_cached_planner_flag_never_confirms():
    confirms = sonic_motion_player._confirms
    t_h, first = 100.0, 100.5
    assert not confirms(t_h, first, first - 0.001, 0.6)  # cached before the first success
    assert not confirms(t_h, first, first, 0.6)
    assert confirms(t_h, first, first + 0.001, 0.6)
    assert confirms(t_h, first, t_h + 0.6, 0.6)
    assert not confirms(t_h, first, t_h + 0.601, 0.6)  # after the window
    assert not confirms(t_h, None, first + 0.001, 0.6)  # no planner command sent yet
    assert not confirms(None, None, first + 0.001, 0.6)


def test_engage_after_a_failed_verdict_gives_a_reason(player, deploy, mocker):
    mocker.patch.object(player, "_verdict", side_effect=RuntimeError("boom"))
    player.play_motion("wave", music=False)
    assert "failed: the motion supervisor stopped" in _result(player)
    wait_until(player._in_planner)
    text = player.engage()
    assert text.startswith("Engaged again (") and "()" not in text, text
    assert "did not report a result" in text, text


def test_engage_says_when_its_commands_were_not_sent(player, deploy):
    def fail(message: bytes) -> bool:
        return message == PLANNER_COMMAND

    with player._lock:
        player._pub = _FlakyPub(player._pub, fail)
    with deploy.lock:
        deploy.active = 0  # the deploy does not report the planner: engage sends again
    wait_until(lambda: not player._in_planner())
    text = player.engage()
    assert "re-sent" not in text and "sent 0/5" in text and "failed" in text, text


def test_an_operator_call_cut_mid_sequence_says_what_was_sent(player, deploy):
    """The transmit thread stops after the second stop command, past the reply bound: the reply
    says 2/5 and that the rest were cancelled; only those 2 ever reach the wire."""
    stop_command = encode_command(start=False, stop=True, planner=True)
    count, release = [0], threading.Event()

    def fail(message: bytes) -> bool:
        if message == stop_command:
            count[0] += 1
        elif count[0] == 2 and not release.is_set():
            release.wait(sonic_motion_player.OPERATOR_REPLY_S + 0.5)  # the idle after it
        return False

    with player._lock:
        player._pub = _FlakyPub(player._pub, fail)
    before = len(deploy.snapshot())
    text = player.disengage()
    release.set()
    time.sleep(1.0)
    sent = [p for _, p in deploy.snapshot()[before:] if p == stop_command]
    print(f"\ndisengage cut mid-sequence: {len(sent)} on the wire: {text}")
    assert len(sent) == 2, len(sent)
    assert "sent 2/5" in text and "3 cancelled" in text, text
    assert player._engaged  # not all stop commands went out: the planner stream goes on


@pytest.mark.parametrize("planner", [True, False], ids=["deploy-confirms", "deploy-silent"])
def test_engage_reply_matches_the_feedback(planner, kit, tool_transport):
    deploy = FakeDeploy("follow" if planner else "never")
    try:
        with _player(kit, deploy, engage=False) as module:
            wait_until(module._fresh)
            time.sleep(0.2)
            if not planner:
                with deploy.lock:
                    deploy.after_pose = True  # the engage commands do not move its flag
            text = module.engage()
            time.sleep(0.2)
            commands = [p for _, p in deploy.snapshot() if p == PLANNER_COMMAND]
        print(f"\nengage, deploy {'confirms' if planner else 'silent'}: {text}")
        assert len(commands) == 5
        assert text.startswith("Engaged"), text
        assert ("sent 5/5, confirmed" in text) == planner, text
        assert ("sent 5/5, not confirmed" in text) == (not planner), text
    finally:
        deploy.close()


# ---------------------------------------------------------------- round 6


@pytest.mark.parametrize(
    ("phase", "stall_s"), [("ret", 3.0), ("ret", 6.0), ("stopping", 3.0), ("stopping", 6.0)]
)
def test_no_catch_up_after_a_transmit_stall(phase, stall_s, kit, deploy, tool_transport):
    """A send blocks stall_s once in `phase` (stop_motion ending). On the fake deploy's receive
    times: no burst after it, the return keeps its wall-clock length, commands 0.1 s apart."""
    phases: list[str] = []
    sent_at: list[float] = []  # the module's send times (just before the real send)
    stalled = [False]
    with _player(kit, deploy, return_s=1.0) as module:

        def fail(message: bytes) -> bool:
            run = module._run
            if message.startswith(b"pose") and run is not None:
                phases.append(run.session.phase if run.mode == "session" else run.mode)
                if phases.count(phase) == 3 and not stalled[0]:
                    stalled[0] = True
                    time.sleep(stall_s)  # inside the tick, holding _lock
                sent_at.append(time.monotonic())
            return False

        with module._lock:
            module._pub = _FlakyPub(module._pub, fail)
        module.play_motion("wave", music=False)
        _wait_phase(module, "play")
        time.sleep(0.2)
        module.stop_motion()
        wait_until(lambda: module._run is None, timeout=20)
        log = _ending_log(deploy)
    poses = [t for t, p in log if _kind(p) == "pose"]
    windows = [p for _, p in log if _kind(p) == "pose"]
    assert stalled[0] and len(poses) == len(phases), (len(poses), len(phases))
    # Nothing skipped: every window on the wire is the pure session's next one, so the windows
    # just before and after the stall are one normal tick apart (no cursor or blend jump).
    c = DEFAULTS | FAST | {"return_s": 1.0}
    session = MotionSession(
        MotionPlayer(
            load_motion(kit / "motion" / "wave.npz"),
            **{k: c[k] for k in ("speed", "ramp_s", "return_s")},
        ),
        hold_s=c["hold_s"],
        settle_s=c["settle_s"],
    )
    stop_at = phases.index("stopping")
    expected = []
    while session.phase != "done":
        if len(expected) == stop_at:
            session.request_stop()
        t = session.advance(len(expected))
        if t.pose is not None:
            expected.append(t.pose[0][:, ISAAC_FROM_MOTOR].astype(np.float32))
    assert len(windows) == len(expected), (len(windows), len(expected))
    assert all(np.array_equal(_joint_pos(w), e) for w, e in zip(windows, expected, strict=True))
    frames = np.diff([_first_frame_index(w) for w in windows])
    assert frames.tolist() == [1] * len(frames)
    gaps = np.diff(poses)
    stall = int(np.argmax(gaps))
    assert gaps[stall] >= stall_s - 0.05, gaps[stall]
    after = gaps[stall + 1 :]
    sent_after = np.diff(sent_at)[stall + 1 :]
    # Sends after the stall are never closer than 15 ms; the receive log adds the in-process
    # fake's own scheduling jitter (up to about 6 ms, seen on ordinary ticks too), so it is held
    # to 10 ms, with the burst check below.
    assert sent_after.min() >= 0.015, sent_after.min()
    assert after.min() >= 0.010, after.min()
    burst = max(sum(1 for u in poses if t <= u < t + 0.1) for t in poses)
    ret = [t for t, ph in zip(poses, phases, strict=True) if ph == "ret"]
    ret_gaps = np.diff(ret)
    span = ret[-1] - ret[0] - (ret_gaps.max() - 1 / RATE if phase == "ret" else 0.0)
    last_pose = max(i for i, (_, p) in enumerate(log) if _kind(p) == "pose")
    commands = [t for t, p in log[last_pose:] if p == PLANNER_COMMAND]
    command_gaps = np.diff(commands)
    print(
        f"\nstall {stall_s} s in {phase}: min pose gap {gaps.min() * 1000:.1f} ms (after the"
        f" stall: received {after.min() * 1000:.1f} ms, sent {sent_after.min() * 1000:.1f} ms),"
        f" max pose windows"
        f" per 100 ms {burst}, return span (stall removed) {span:.3f} s, command gaps"
        f" {[round(g, 3) for g in command_gaps]}"
    )
    assert gaps.min() >= 0.010, gaps.min()
    assert burst <= 6, burst
    assert abs(span - 1.0) <= 0.15, span
    assert len(commands) == 5 and all(abs(g - 0.1) <= 0.04 for g in command_gaps), command_gaps
    _assert_safe_ending(log)


def test_operator_calls_work_while_an_old_report_blocks(kit, deploy, tool_transport, mocker):
    release, inside = threading.Event(), threading.Event()
    results: list[str] = []

    def update(_: str, text: str) -> None:
        results.append(text)
        if len(results) == 1:
            inside.set()
            release.wait(20)  # the first run's report blocks in the tool stream

    with _player(kit, deploy) as module:
        stops = mocker.spy(module, "stop_tool")
        mocker.patch.object(module, "tool_update", side_effect=update)
        module.play_motion("wave", music=False)
        old = module._run
        assert inside.wait(15)
        before = len(deploy.snapshot())
        asked = time.monotonic()
        text = module.disengage()
        took = time.monotonic() - asked
        assert text.startswith("Disengaged"), text
        assert took < 1.5, took
        # Only the stop commands: the first run's last planner command can still be in flight.
        sent = [_flags(p) for _, p in deploy.snapshot()[before:] if _kind(p) == "command"]
        assert [f for f in sent if f != (1, 0, 1)] == [(0, 1, 1)] * 5, sent
        assert module.engage().startswith("Engaged")
        assert module.play_motion("wave", music=False).startswith("play_motion started")
        new = module._run
        assert new is not None and new is not old
        approved, why = module._approved, module._why
        release.set()
        wait_until(lambda: stops.call_count >= 1)  # the old report finished
        time.sleep(0.05)
        assert module._run is new and module._approved == approved and module._why == why
        assert "play_motion" in module._tools  # the new run's stream is still open
        wait_until(lambda: len(results) == 2, timeout=15)
        wait_until(lambda: stops.call_count == 2)
    assert results[0].startswith("wave finished") and results[1].startswith("wave finished")


def test_disengage_answers_not_processed_when_the_transmit_thread_is_stuck(
    kit, deploy, tool_transport
):
    release, stuck, holding = threading.Event(), threading.Event(), threading.Event()

    def fail(message: bytes) -> bool:
        if stuck.is_set():
            holding.set()
            release.wait(20)
        return False

    with _player(kit, deploy) as module:
        with module._lock:
            module._pub = _FlakyPub(module._pub, fail)
        stuck.set()
        assert holding.wait(2)
        asked = time.monotonic()
        text = module.disengage()
        took = time.monotonic() - asked
        before = len(deploy.snapshot())
        time.sleep(2.0)
        release.set()  # 2 s after the call returned: its commands were cancelled
        time.sleep(0.5)
        after = deploy.snapshot()[before:]
    print(f"\ndisengage with a stuck transmit thread: {took:.2f} s: {text}")
    assert took < sonic_motion_player.OPERATOR_REPLY_S + 0.2, took
    assert "not processed" in text.lower() and "nothing was sent" in text, text
    assert not [p for _, p in after if _kind(p) == "command"]  # nothing sent late either


def test_planner_flag_counter_and_threshold():
    ones = sonic_motion_player._ones
    counts, n = [], 0
    for active in (1, 1, 0, 1, 1, 1, 1):
        n = ones(n, bool(active))
        counts.append(n)
    assert counts == [1, 2, 0, 1, 2, 3, 4]
    seen = sonic_motion_player._planner_seen
    assert [seen(k) for k in range(5)] == [False, False, False, True, True]


def _fires_at(messages: list[tuple[float, int]], t_h: float, first: float, confirm_s: float) -> Any:
    count = 0
    for i, (t, active) in enumerate(messages):
        count, ok = sonic_motion_player._step_confirm(count, bool(active), t, t_h, first, confirm_s)
        if ok:
            return i
    return None


def test_the_confirmation_fires_at_the_third_planner_flag():
    t_h, first, w = 100.0, 100.1, 0.6
    tick = [first + 0.02 * k for k in range(1, 8)]
    assert _fires_at([(tick[0], 1), (tick[1], 1), (tick[2], 1)], t_h, first, w) == 2
    assert _fires_at([(tick[0], 1), (tick[1], 1)], t_h, first, w) is None
    assert (
        _fires_at([(t, v) for t, v in zip(tick, (1, 1, 0, 1), strict=False)], t_h, first, w) is None
    )
    assert (
        _fires_at([(t, v) for t, v in zip(tick, (1, 1, 0, 1, 1, 1), strict=False)], t_h, first, w)
        == 5
    )
    # A [1] cached before the first successful send does not count.
    assert _fires_at([(first - 0.01, 1), (tick[0], 1), (tick[1], 1)], t_h, first, w) is None
    assert (
        _fires_at([(first - 0.01, 1), (tick[0], 1), (tick[1], 1), (tick[2], 1)], t_h, first, w) == 3
    )
    # The third 1 ms after the window does not confirm.
    end = t_h + w
    late = [(end - 0.041, 1), (end - 0.021, 1), (end + 0.001, 1)]
    assert _fires_at(late, t_h, first, w) is None
    assert _fires_at([(end - 0.04, 1), (end - 0.02, 1), (end, 1)], t_h, first, w) == 2


@pytest.mark.parametrize(("ones", "confirmed"), [(2, False), (3, True)])
def test_the_return_needs_three_planner_flags_in_a_row(
    ones, confirmed, kit, tool_transport, mocker
):
    deploy = FakeDeploy("never")  # the fake does not answer the planner commands itself
    try:
        with _player(kit, deploy) as module:
            logged = _logged_results(module, mocker)
            module.play_motion("wave", music=False)
            run = module._run
            wait_until(lambda: run.first_planner_t is not None, timeout=10)
            with deploy.lock:
                deploy.burst = ones  # then [0] again
            wait_until(lambda: bool(logged), timeout=10)
            result = logged[0][1]
            assert run.confirmed == confirmed and module._approved == confirmed, result
            expected = "control returned to SONIC's planner" if confirmed else "not confirmed"
            assert expected in result, result
    finally:
        deploy.close()


def test_a_slow_handback_says_the_deadline_ended_it(player, deploy, mocker):
    original = player._send_tick

    def slow() -> None:
        run = player._run
        if run is not None and run.mode == "handback":
            time.sleep(0.15)  # five commands, five ticks apart, no longer fit in 3 s
        original()

    mocker.patch.object(player, "_send_tick", side_effect=slow)
    player.play_motion("wave", music=False)
    result = _result(player, timeout=20)
    time.sleep(0.2)
    log = deploy.snapshot()
    last_pose = max(i for i, (_, p) in enumerate(log) if _kind(p) == "pose")
    k = sum(p == PLANNER_COMMAND for _, p in log[last_pose:])
    print(f"\nslow handback: {k} planner commands on the wire: {result}")
    assert "send failed" not in result, result
    assert "handback deadline" in result and f"planner commands sent: {k}/5" in result, result
    assert k < 5


# ---------------------------------------------------------------- round 6b


def test_disengage_with_a_stall_after_the_fifth_command_leaves_the_module_disengaged(
    player, deploy
):
    """The transmit thread stalls 0.8 s right after the fifth stop command, past the reply
    bound: the call cancels before the thread's finish tick, yet all five were sent."""
    stop_command = encode_command(start=False, stop=True, planner=True)
    count, ended = [0], []

    def fail(message: bytes) -> bool:
        if message == stop_command:
            count[0] += 1
        elif count[0] == 5 and not ended:
            time.sleep(0.8)  # the idle after the fifth command
            ended.append(time.monotonic())
        return False

    with player._lock:
        player._pub = _FlakyPub(player._pub, fail)
    text = player.disengage()
    assert text.startswith("Disengaged: sent 5/5"), text
    assert not player._engaged and not player._approved
    wait_until(lambda: bool(ended))
    time.sleep(0.5)
    late = [t for t, p in deploy.snapshot() if _kind(p) == "planner" and t > ended[0] + 0.05]
    assert not late, len(late)  # the planner idle stream stopped
    assert "not engaged" in player.play_motion("wave", music=False)
    before = len(deploy.snapshot())
    assert player.engage().startswith("Engaged: sent 5/5")
    sent = [p for _, p in deploy.snapshot()[before:] if p == PLANNER_COMMAND]
    assert len(sent) == 5


# ---------------------------------------------------------------- pause (task 4a)


def _pause(module: Any) -> Any:
    run = module._run
    text = module.pause_motion()
    assert text.startswith("pause requested; slowing to a level-feet stop near"), text
    assert text.endswith("If the motion ends first, the robot returns to the start pose instead.")
    wait_until(lambda: run.session.phase == "paused")
    return run


def test_pause_longer_than_the_cut_then_stop_is_a_clean_full_ending(player, deploy, kit):
    phases = _record_phases(player)
    player.play_motion("wave", music=True)
    _wait_phase(player, "play")
    wait_until(lambda: (kit / "music.log").exists())
    pid = (kit / "music.log").read_text().split()[0]
    time.sleep(0.3)
    run = _pause(player)
    wait_until(lambda: not Path(f"/proc/{pid}").exists(), timeout=2)  # music stops on pause
    time.sleep(6.5)  # longer than the 5.7 s cut: no deadline runs for a pause
    assert run.session.phase == "paused"
    assert player.stop_motion().startswith("returning from the pause at")
    result = _result(player)
    print(f"\npause 6.5 s, then stop_motion: {result}")
    assert re.match(
        r"wave paused at \d+\.\d\d s, then stopped; control returned to SONIC's", result
    )
    assert "cut short" not in result and "deadline" not in result, result
    assert player._approved
    log = _ending_log(deploy)
    _assert_safe_ending(log)
    windows = [p for _, p in log if _kind(p) == "pose"]
    paused = [_joint_pos(w) for w, ph in zip(windows, phases, strict=True) if ph == "paused"]
    assert len(paused) > 6.5 * RATE * 0.9 and all(np.array_equal(w, paused[0]) for w in paused)
    assert _received_ret_windows(log, phases) == _ret_windows(FAST["return_s"])  # full return
    start = load_motion(kit / "motion" / "wave.npz").joints[0][ISAAC_FROM_MOTOR]
    held = [w for w, ph in zip(windows, phases, strict=True) if ph == "settle"]
    assert len(held) == round(FAST["settle_s"] * RATE)
    assert all(np.array_equal(_joint_pos(w)[0], start.astype(np.float32)) for w in held)


def test_pause_then_module_stop_runs_the_full_ending(kit, deploy, tool_transport, mocker):
    with _player(kit, deploy) as module:
        logged = _logged_results(module, mocker)
        module.play_motion("wave", music=False)
        _wait_phase(module, "play")
        time.sleep(0.3)
        _pause(module)
        module.stop()
        returned = time.monotonic()
    assert len(logged) == 1 and logged[0][0] < returned, logged
    result = logged[0][1]
    assert "paused at" in result and "then stopped; control returned" in result, result
    assert "cut short" not in result and "deadline" not in result, result
    assert _planner_commands_on_the_wire(deploy) == 5


def test_pause_applies_after_a_transmit_stall_at_the_call(player, deploy):
    armed = threading.Event()

    def fail(message: bytes) -> bool:
        if armed.is_set():
            armed.clear()
            time.sleep(0.3)  # one slow send, inside the tick's _lock
        return False

    with player._lock:
        player._pub = _FlakyPub(player._pub, fail)
    player.play_motion("wave", music=False)
    _wait_phase(player, "play")
    time.sleep(0.3)
    armed.set()
    _pause(player)
    player.stop_motion()
    assert "paused at" in _result(player)


def test_play_motion_while_paused_is_refused(player, deploy):
    player.play_motion("wave", music=False)
    _wait_phase(player, "play")
    time.sleep(0.3)
    run = _pause(player)
    before = [p for _, p in deploy.snapshot() if _kind(p) == "command"]
    text = player.play_motion("wave", music=False)
    assert text == "A motion is paused; use stop_motion first. Nothing started.", text
    time.sleep(0.3)
    assert [p for _, p in deploy.snapshot() if _kind(p) == "command"] == before
    assert player._run is run and run.session.phase == "paused"
    player.stop_motion()
    _result(player)


def test_feedback_lost_while_paused_takes_the_loss_path(player, deploy):
    player.play_motion("wave", music=False)
    _wait_phase(player, "play")
    time.sleep(0.3)
    run = _pause(player)
    deploy.silent.set()
    result = _result(player)
    assert run.lost and "deploy feedback was lost" in result, result
    assert "paused at" in result and not player._approved, result


def test_pause_motion_with_no_motion(player):
    assert player.pause_motion() == "No motion is running."


def test_pause_motion_replies_by_state(player, deploy):
    player.play_motion("wave", music=False)
    _wait_phase(player, "play")
    time.sleep(0.3)
    run = _pause(player)
    t = f"{run.session._paused_at / RATE:.2f}"
    assert player.pause_motion() == f"paused at {t} s; holding this pose until stop_motion"
    player.stop_motion()
    assert f"wave paused at {t} s, then stopped" in _result(player)


def test_pause_just_before_the_end_returns_and_never_says_paused(player, deploy, kit):
    # Not level in its last 0.5 s: a pause there has the last frame as its target.
    _write_motion(kit / "motion" / "tail.npz", level=lambda t: t < 2.5)
    player.play_motion("tail", music=False)
    run = player._run
    wait_until(lambda: run.player.state == "play" and run.player.cursor > 140)
    text = player.pause_motion()
    assert "If the motion ends first, the robot returns to the start pose instead." in text, text
    _wait_phase(player, "ret")
    assert player.pause_motion() == (
        "the motion reached its end; returning to the start pose (not paused)"
    )
    result = _result(player)
    assert result.startswith("tail finished;") and "paused" not in result, result


# ---------------------------------------------------------------- freeze (task 4c)

FREEZE_REPLY = (
    r"freeze: playback starts slowing down at once, without waiting for level feet; playback "
    r"speed reaches zero at (\d+\.\d\d) s, then a {:.1f} s return to the start pose; then "
    r"SONIC's planner stands it\."
)


def test_freeze_on_the_wire(player, deploy, kit):
    sends: list[tuple[float, str, float]] = []  # (send time, phase, velocity after the step)

    def fail(message: bytes) -> bool:
        run = player._run
        if message.startswith(b"pose") and run is not None:
            phase = run.session.phase if run.mode == "session" else run.mode
            sends.append((time.monotonic(), phase, run.player.velocity))
        return False

    with player._lock:
        player._pub = _FlakyPub(player._pub, fail)
    player.play_motion("wave", music=True)
    _wait_phase(player, "play")
    wait_until(lambda: (kit / "music.log").exists())
    pid = (kit / "music.log").read_text().split()[0]
    time.sleep(0.5)
    text = player.freeze_motion()
    match = re.fullmatch(FREEZE_REPLY.format(4.0), text)
    assert match, text
    wait_until(lambda: not Path(f"/proc/{pid}").exists(), timeout=2)  # music stops at once
    result = _result(player, timeout=12)
    assert result.startswith(f"wave freeze at {match.group(1)} s; control returned"), result
    assert player._approved
    log = _ending_log(deploy)
    _assert_safe_ending(log)
    received = [t for t, p in log if _kind(p) == "pose"]
    assert len(received) == len(sends)
    phases = [ph for _, ph, _ in sends]
    first = phases.index("stopping")
    slow = [v for _, ph, v in sends if ph == "stopping"]
    # The slowdown starts at once: velocity down from the first applied tick, to 0 in the ramp.
    assert sends[first - 1][2] > slow[0] and all(b < a for a, b in pairwise(slow))
    assert slow[-1] == 0.0 and len(slow) <= round(0.3 * RATE) + 2, len(slow)
    ret = [t for t, ph in zip(received, phases, strict=True) if ph == "ret"]
    span = ret[-1] - ret[0]
    print(f"\nfreeze on the wire: {len(slow)} slowdown ticks, return span {span:.2f} s: {result}")
    assert len(ret) == round(4.0 * RATE) + 1 and abs(span - 4.0) < 0.3, (len(ret), span)
    start = load_motion(kit / "motion" / "wave.npz").joints[0][ISAAC_FROM_MOTOR].astype(np.float32)
    windows = [p for _, p in log if _kind(p) == "pose"]
    held = [w for w, ph in zip(windows, phases, strict=True) if ph == "settle"]
    assert len(held) == round(FAST["settle_s"] * RATE)
    assert all(np.array_equal(_joint_pos(w)[0], start) for w in held)
    assert player.play_motion("wave", music=False).startswith("play_motion started")
    player.stop_motion()


def test_freeze_applies_after_a_transmit_stall_at_the_call(player, deploy):
    armed = threading.Event()

    def fail(message: bytes) -> bool:
        if armed.is_set():
            armed.clear()
            time.sleep(0.3)  # one slow send, inside the tick's _lock
        return False

    with player._lock:
        player._pub = _FlakyPub(player._pub, fail)
    player.play_motion("wave", music=False)
    _wait_phase(player, "play")
    time.sleep(0.3)
    armed.set()
    assert re.fullmatch(FREEZE_REPLY.format(4.0), player.freeze_motion())
    assert "freeze at" in _result(player, timeout=12)


def test_module_stop_during_the_freeze_return_cuts_on_the_shutdown_deadline(
    kit, deploy, tool_transport, mocker
):
    with _player(kit, deploy, freeze_return_s=8.0) as module:
        logged = _logged_results(module, mocker)
        phases = _record_phases(module)
        module.play_motion("wave", music=False)
        _wait_phase(module, "play")
        time.sleep(0.3)
        assert re.fullmatch(FREEZE_REPLY.format(8.0), module.freeze_motion())
        _wait_phase(module, "ret")
        time.sleep(1.0)
        entry = time.monotonic()
        module.stop()
        returned = time.monotonic() - entry
    assert len(logged) == 1, logged
    result = logged[0][1]
    log = deploy.snapshot()
    n, m = _received_ret_windows(log, phases), _ret_windows(8.0)
    print(f"\nstop() during the freeze return: stop() {returned:.2f} s: {result}")
    assert "freeze at" in result and "shutdown deadline" in result, result
    assert f"the start-pose return was shortened ({n} of {m} return windows sent)" in result
    assert logged[0][0] - entry < returned < sonic_motion_player.WORKER_KILL_S
    assert _planner_commands_on_the_wire(deploy) == 5


def test_freeze_motion_with_no_motion(player):
    assert player.freeze_motion() == "No motion is running."


# ---------------------------------------------------------------- review fix: repeated requests


@pytest.mark.parametrize(
    ("call", "applies"), [("freeze_motion", "request_freeze"), ("stop_motion", "request_stop")]
)
def test_a_repeated_request_during_a_stall_is_not_reported_as_applied(
    call, applies, player, deploy, mocker
):
    armed, holding, release = threading.Event(), threading.Event(), threading.Event()

    def fail(message: bytes) -> bool:
        if armed.is_set():
            armed.clear()
            holding.set()
            release.wait(5)  # the transmit thread blocks inside a send, holding _lock
        return False

    with player._lock:
        player._pub = _FlakyPub(player._pub, fail)
    player.play_motion("wave", music=False)
    _wait_phase(player, "play")
    time.sleep(0.3)
    run = player._run
    spy = mocker.spy(run.session, applies)
    armed.set()
    assert holding.wait(2)
    first = getattr(player, call)()
    second = getattr(player, call)()
    release.set()
    said = "freeze_said" if call == "freeze_motion" else "stop_said"
    wait_until(lambda: getattr(run, said) is not None)
    time.sleep(0.1)
    third = getattr(player, call)()
    print(f"\n{call}: {first!r} | {second!r} | {third!r}")
    assert "recorded but not processed" in first, first
    assert "recorded, waiting to be applied" in second and "already" not in second, second
    assert spy.call_count == 1  # applied exactly once
    assert "already" in third and "waiting" not in third, third
    _result(player, timeout=12)


# ---------------------------------------------------------------- re-review fix: repeats while returning


@pytest.mark.parametrize("phase", ["ret", "settle"])
def test_repeated_freeze_while_returning_stays_already_ending(phase, player, deploy):
    phases = _record_phases(player)
    player.play_motion("wave", music=False)
    run = player._run
    _wait_phase(player, "play")
    time.sleep(0.3)
    player.stop_motion()
    _wait_phase(player, phase)
    replies = [player.freeze_motion(), player.freeze_motion()]
    stops = [player.stop_motion(), player.stop_motion()]
    pauses = [player.pause_motion(), player.pause_motion()]
    print(f"\n{phase}: {replies} | {stops} | {pauses}")
    assert replies == ["already ending; the robot returns to the start pose."] * 2, replies
    assert all(s.startswith("already ending;") for s in stops), stops
    assert pauses == ["already ending; nothing paused."] * 2, pauses
    result = _result(player)
    assert "freeze" not in result and result.startswith("wave stopped at"), result
    assert run.session.return_s_used == FAST["return_s"]  # the ordinary return, not 4.0 s
    log = _ending_log(deploy)
    assert _received_ret_windows(log, phases) == _ret_windows(FAST["return_s"])


# ---------------------------------------------------------------- operator walking

WALK: dict[str, Any] = dict(walk_enabled=True, walk_burst_s=0.3, walk_settle_s=1.0)
KIT_IDLE = encode_planner_idle((-R_OPEN).tolist(), R_OPEN.tolist())


def _planner(packet: bytes) -> tuple[int, tuple[float, ...], tuple[float, ...], float]:
    """A planner message's mode, movement, facing and speed."""
    values = struct.unpack_from("<i3f3f2f", packet, len(b"planner") + 1280)
    return values[0], values[1:4], values[4:7], values[7]


def _planners(deploy: FakeDeploy, since: float) -> list[tuple[float, bytes]]:
    return [(t, m) for t, m in deploy.snapshot() if t >= since and _kind(m) == "planner"]


def _go(module: Any, direction: str, age_s: float = 0.0) -> str:
    """One walk call as the key console makes it: stamped with the key press time."""
    return str(module.walk(direction, time.monotonic() - age_s))


def _walking(deploy: FakeDeploy, since: float) -> list[float]:
    """Times, from `since`, of the slow-walk messages that arrived."""
    return [t - since for t, m in _planners(deploy, since) if _planner(m)[0] == 1]


def _facing_yaw(deploy: FakeDeploy) -> float:
    """The yaw of the last planner message's facing."""
    _, _, facing, _ = _planner(_planners(deploy, 0.0)[-1][1])
    return math.atan2(facing[1], facing[0])


def _walker(kit: Path, yaws: tuple[float, float], **kw: Any) -> Iterator[Any]:
    deploy = FakeDeploy()
    deploy.yaws = yaws
    try:
        with _player(kit, deploy, **(WALK | kw)) as module:
            module.deploy = deploy
            yield module
    finally:
        deploy.close()


@pytest.fixture
def walker(kit, tool_transport, mocker):
    """An engaged module with walking on, against a deploy that reports its heading:
    measured yaw 0.5 rad, reference yaw 0.4 rad (so the robot faces 0.1 rad in the planner frame)."""
    for module in _walker(kit, (0.5, 0.4)):
        module.updates = mocker.spy(module, "tool_update")
        module.stops = mocker.spy(module, "stop_tool")
        yield module


@pytest.fixture
def long_walker(kit, tool_transport):
    """As walker, at heading 0 and with the longest burst (1 s)."""
    yield from _walker(kit, (0.0, 0.0), walk_burst_s=1.0)


def test_walk_is_refused_when_disabled_and_every_planner_message_is_the_kits_idle(player, deploy):
    began = time.monotonic()
    assert "disabled" in _go(player, "forward")
    time.sleep(0.3)
    sent = _planners(deploy, began)
    assert sent and all(m == KIT_IDLE for _, m in sent)


def test_the_kits_idle_bytes_are_the_ones_sent_before_the_walk_input_existed():
    # Written out, not made by the encoder under test: mode 0, movement 0, facing +x, speed and
    # height unset (-1), then the two open hands.
    body = struct.pack("<i3f3f2f", 0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, -1.0, -1.0)
    hands = np.concatenate([-R_OPEN, R_OPEN]).astype("<f4").tobytes()
    assert KIT_IDLE[len(b"planner") + 1280 :] == body + hands


def test_walk_enabled_without_heading_feedback_sends_the_kits_idle_and_refuses_to_walk(
    kit, deploy, tool_transport
):
    with _player(kit, deploy, **WALK) as module:
        began = time.monotonic()
        assert "no usable heading" in _go(module, "forward")
        time.sleep(0.3)
        sent = _planners(deploy, began)
        assert sent and all(m == KIT_IDLE for _, m in sent)


def test_walk_forward_is_a_slow_walk_for_one_burst_then_idle_that_holds_the_heading(walker):
    began = time.monotonic()
    assert _go(walker, "forward").startswith("Walking forward at 0.3 m/s for up to 0.3 s")
    assert _go(walker, "left").startswith("Walking left at 0.2 rad/s for up to 0.3 s")
    _go(walker, "forward")
    time.sleep(0.8)
    sent = [(t - began, _planner(m)) for t, m in _planners(walker.deploy, began)]
    walking = [(t, p) for t, p in sent if p[0] == 1]
    assert walking, "no slow-walk message arrived"
    assert all(t < 0.3 + GAP_BOUND_S for t, _ in walking)  # never past the burst
    for _, (_, movement, facing, speed) in walking:
        assert speed == pytest.approx(0.30)  # walk_speed's default, not the tracker's 0.20
        assert movement == pytest.approx((math.cos(0.1), math.sin(0.1), 0.0), abs=1e-5)
        assert facing == pytest.approx((math.cos(0.1), math.sin(0.1), 0.0), abs=1e-5)
    mode, movement, facing, speed = sent[-1][1]  # then it stands, facing where it faces
    assert (mode, movement, speed) == (0, (0.0, 0.0, 0.0), -1.0)
    assert facing == pytest.approx((math.cos(0.1), math.sin(0.1), 0.0), abs=1e-5)


@pytest.mark.parametrize(("direction", "lead"), [("left", 0.2), ("right", -0.2)])
def test_a_turn_is_idle_with_the_facing_led_by_the_commissioned_offset(walker, direction, lead):
    began = time.monotonic()
    assert _go(walker, direction).startswith(f"Walking {direction}")
    wait_until(lambda: any(m != KIT_IDLE for _, m in _planners(walker.deploy, began)))
    time.sleep(0.1)
    assert not _walking(walker.deploy, began)  # a turn in place never walks
    facings = [_planner(m)[2] for _, m in _planners(walker.deploy, began)]
    target = (math.cos(0.1 + lead), math.sin(0.1 + lead), 0.0)
    assert any(f == pytest.approx(target, abs=1e-5) for f in facings)
    time.sleep(0.5)  # the burst is over: it holds the heading it has, not the led one
    assert _facing_yaw(walker.deploy) == pytest.approx(0.1, abs=1e-5)


def test_walk_enabled_sends_the_kits_idle_until_the_first_walk_and_again_after_a_motion(walker):
    began = time.monotonic()
    time.sleep(0.3)
    assert all(m == KIT_IDLE for _, m in _planners(walker.deploy, began))  # walk on, no walk yet
    _go(walker, "left")
    wait_until(lambda: any(m != KIT_IDLE for _, m in _planners(walker.deploy, began)))
    time.sleep(0.3 + 1.0 + 0.2)  # the burst and the settle time: it stands, holding its heading
    assert _planners(walker.deploy, began)[-1][1] != KIT_IDLE
    assert walker.play_motion("wave", music=False).startswith("play_motion started")
    assert "control returned to SONIC's planner" in _result(walker)
    wait_until(lambda: walker._run is None)
    ended = time.monotonic()
    time.sleep(0.3)
    sent = _planners(walker.deploy, ended)
    assert sent and all(m == KIT_IDLE for _, m in sent)  # a new planner frame: no old heading


def test_the_deploy_out_of_planner_control_drops_the_held_heading_and_engage_starts_afresh(
    walker,
):
    deploy = walker.deploy
    began = time.monotonic()
    _go(walker, "left")
    wait_until(lambda: any(m != KIT_IDLE for _, m in _planners(deploy, began)))
    time.sleep(0.5)
    assert _planners(deploy, began)[-1][1] != KIT_IDLE  # standing, holding its heading
    deploy.restart()  # reports [0]: a restarted deploy, a new planner frame to come
    lost = time.monotonic() + 2 * GAP_BOUND_S
    time.sleep(0.3)
    sent = _planners(deploy, lost)
    assert sent and all(m == KIT_IDLE for _, m in sent)
    assert "does not report planner control" in _go(walker, "forward")
    deploy.yaws = (2.0, 0.4)  # the robot was turned by hand meanwhile
    assert walker.engage().startswith("Engaged again")
    again = time.monotonic()
    assert "1.60 rad from the planner's reference heading" in _go(walker, "forward")
    time.sleep(0.3)
    sent = _planners(deploy, again)
    assert sent and all(m == KIT_IDLE for _, m in sent)


def test_engage_ends_a_walk_also_when_it_is_already_engaged(long_walker):
    deploy = long_walker.deploy
    began = time.monotonic()
    _go(long_walker, "forward")
    wait_until(lambda: bool(_walking(deploy, began)))
    assert long_walker.engage() == "Already engaged."
    ended = time.monotonic()
    time.sleep(0.3)
    assert all(t < GAP_BOUND_S for t in _walking(deploy, ended))


def test_the_first_walk_is_refused_when_the_heading_is_far_from_the_planners_reference(
    kit, tool_transport
):
    for module in _walker(kit, (0.5, 0.1)):  # 0.4 rad apart: over walk_heading_tol
        began = time.monotonic()
        assert "0.40 rad from the planner's reference heading" in _go(module, "forward")
        time.sleep(0.3)
        assert all(m == KIT_IDLE for _, m in _planners(module.deploy, began))


def test_walk_stop_stands_at_the_next_tick_and_a_call_from_before_the_stop_is_refused(
    long_walker,
):
    deploy = long_walker.deploy
    began = time.monotonic()
    _go(long_walker, "forward")
    wait_until(lambda: bool(_walking(deploy, began)))
    pressed_before_stop = time.monotonic()
    time.sleep(0.02)
    stopped = time.monotonic()
    assert long_walker.walk("stop", stopped) == "Walk stopped; the robot stands."
    # The key console sends each call on its own thread: an older one can arrive after the stop.
    assert "later stop or walk came first" in long_walker.walk("forward", pressed_before_stop)
    time.sleep(0.3)
    assert all(t < GAP_BOUND_S for t in _walking(deploy, stopped))
    assert _go(long_walker, "forward").startswith("Walking forward")  # a new key press walks
    long_walker.walk("stop")  # no stamp: everything so far is over


@pytest.mark.parametrize("age_s", [0.5, -0.02, None])
def test_a_walk_call_that_is_late_ahead_of_the_clock_or_not_stamped_is_refused(walker, age_s):
    began = time.monotonic()
    reply = walker.walk("forward") if age_s is None else _go(walker, "forward", age_s)
    assert "nothing sent" in reply and "sent_at" in reply
    time.sleep(0.2)
    assert all(m == KIT_IDLE for _, m in _planners(walker.deploy, began))


def test_the_burst_counts_from_the_key_press_not_from_the_calls_arrival(walker):
    began = time.monotonic()
    assert _go(walker, "forward", age_s=0.25).startswith("Walking forward")  # 0.05 s are left
    time.sleep(0.4)
    assert all(t < 0.05 + GAP_BOUND_S for t in _walking(walker.deploy, began))


def test_walk_ends_when_the_feedback_is_lost_and_the_heading_is_taken_again_when_it_returns(
    long_walker,
):
    deploy = long_walker.deploy
    began = time.monotonic()
    _go(long_walker, "left")
    wait_until(lambda: any(m != KIT_IDLE for _, m in _planners(deploy, began)))
    lost = time.monotonic()
    deploy.silent.set()
    time.sleep(0.9)
    # Feedback counts as fresh for FRESH_S; after that the turn ends before its burst does, and
    # the robot stands at the last heading known, not at the turn's led facing (0.2 rad).
    led = [t - lost for t, m in _planners(deploy, lost) if abs(_planner(m)[2][1]) > 0.1]
    assert led and max(led) < sonic_motion_player.FRESH_S + GAP_BOUND_S
    assert _facing_yaw(deploy) == pytest.approx(0.0, abs=1e-5)
    deploy.yaws = (0.15, 0.0)  # it turned on meanwhile
    deploy.silent.clear()
    wait_until(lambda: _facing_yaw(deploy) == pytest.approx(0.15, abs=1e-5))


def test_feedback_without_a_heading_ends_a_turn_and_the_robot_is_not_turned_back(walker):
    deploy = walker.deploy
    began = time.monotonic()
    _go(walker, "left")
    wait_until(lambda: any(m != KIT_IDLE for _, m in _planners(deploy, began)))
    deploy.yaws = None  # still [1], but no quaternions: the walk ends
    bad = time.monotonic() + 2 * GAP_BOUND_S
    time.sleep(0.25)
    # It stands at the last heading it knew (0.1 rad in the planner's frame): not at the turn's
    # led facing, and not at the kit's fixed facing, which would turn it back.
    for _, m in _planners(deploy, bad):
        mode, _, facing, _ = _planner(m)
        assert mode == 0 and math.atan2(facing[1], facing[0]) == pytest.approx(0.1, abs=1e-5)
    assert "no usable heading" in _go(walker, "left")


def test_a_held_heading_is_never_turned_to_from_far_away_or_across_a_reference_jump(walker):
    deploy = walker.deploy
    _go(walker, "left")
    time.sleep(0.6)
    assert _facing_yaw(deploy) == pytest.approx(0.1, abs=1e-5)  # held after the turn
    deploy.yaws = (0.8, 0.4)  # the robot drifts 0.3 rad: the planner turns it back, held stays
    time.sleep(0.2)
    assert _facing_yaw(deploy) == pytest.approx(0.1, abs=1e-5)
    deploy.yaws = (1.2, 0.4)  # 0.7 rad from the held heading: taken again, not turned to
    wait_until(lambda: _facing_yaw(deploy) == pytest.approx(0.8, abs=1e-5))
    deploy.yaws = (1.2, 0.1)  # the planner's reference heading moved: taken again
    wait_until(lambda: _facing_yaw(deploy) == pytest.approx(1.1, abs=1e-5))


def test_walk_is_refused_while_a_motion_runs_and_play_is_refused_right_after_a_walk(walker):
    assert walker.play_motion("wave", music=False).startswith("play_motion started")
    assert _go(walker, "forward") == "A motion is running; nothing sent."
    assert "control returned to SONIC's planner" in _result(walker)
    wait_until(lambda: walker._run is None)
    assert _go(walker, "forward").startswith("Walking forward")
    assert "walking or just walked" in walker.play_motion("wave", music=False)
    assert "walking or just walked" in walker.disengage()
    walker.walk("stop")  # a stop does not shorten the settle time
    assert "walking or just walked" in walker.play_motion("wave", music=False)
    time.sleep(1.0 + 0.1)  # the settle time
    assert walker.play_motion("wave", music=False).startswith("play_motion started")
    walker.stop_motion()


def test_walk_is_refused_before_engage_and_for_an_unknown_direction(kit, tool_transport):
    deploy = FakeDeploy()
    deploy.yaws = (0.0, 0.0)
    try:
        with _player(kit, deploy, engage=False, **WALK) as module:
            assert "not engaged" in _go(module, "forward")
            assert "Unknown direction" in _go(module, "sideways")
            time.sleep(0.2)
            assert not deploy.snapshot()  # nothing was sent
    finally:
        deploy.close()


@pytest.mark.parametrize(
    ("mode", "movement", "facing", "speed"),
    [
        (2, (1.0, 0.0, 0.0), (1.0, 0.0, 0.0), 0.1),  # a faster gait
        (1, (1.0, 0.0, 0.0), (1.0, 0.0, 0.0), 0.31),  # too fast
        (1, (1.0, 0.0, 0.0), (1.0, 0.0, 0.0), 0.05),  # too slow for the planner's walk
        (1, (0.5, 0.0, 0.0), (1.0, 0.0, 0.0), 0.1),  # movement is not a unit vector
        (1, (0.0, 0.0, 1.0), (1.0, 0.0, 0.0), 0.1),  # movement is not horizontal
        (1, (1.0, 0.0, 0.0), (2.0, 0.0, 0.0), 0.1),  # facing is not a unit vector
        (0, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), -1.0),  # facing is not horizontal
        (0, (1.0, 0.0, 0.0), (1.0, 0.0, 0.0), -1.0),  # idle with a movement
        (0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 0.1),  # idle with a speed
        (1, (1.0, 0.0, 0.0), (math.nan, 0.0, 0.0), 0.1),
    ],
)
def test_the_planner_encoder_admits_only_idle_and_the_commissioned_slow_walk(
    mode, movement, facing, speed
):
    hands = [0.0] * 7
    with pytest.raises(ValueError):
        encode_planner_motion(mode, movement, facing, speed, hands, hands)


def test_the_walk_speed_is_the_configured_one_and_its_bounds_are_checked(kit, tool_transport):
    for module in _walker(kit, (0.0, 0.0), walk_speed=0.15):
        began = time.monotonic()
        assert _go(module, "backward").startswith("Walking backward")
        time.sleep(0.5)
        walking = [p for _, m in _planners(module.deploy, began) if (p := _planner(m))[0] == 1]
        assert walking and all(speed == pytest.approx(0.15) for _, _, _, speed in walking)
        assert all(
            movement == pytest.approx((-1.0, 0.0, 0.0), abs=1e-5) for _, movement, _, _ in walking
        )
    for speed in (0.05, 0.31):
        with pytest.raises(ValueError):
            SonicMotionPlayerConfig(walk_speed=speed)
    hands = [0.0] * 7
    encode_planner_motion(1, (1.0, 0.0, 0.0), (1.0, 0.0, 0.0), 0.3, hands, hands)


# ---------------------------------------------------------------- the way into the start pose


def _hold_poses(deploy: FakeDeploy) -> list[np.ndarray]:
    """Row 0 (motor order) of the pose windows sent before the motion's first moving window."""
    rows = []
    for _, p in deploy.snapshot():
        if _kind(p) == "pose":
            rows.append(_joint_pos(p)[0][np.argsort(ISAAC_FROM_MOTOR)])
    return rows


def test_the_hold_blends_from_the_deploys_measured_joints_to_the_start_pose(
    kit, tool_transport, mocker
):
    start = load_motion(kit / "motion" / "wave.npz").joints[0]
    measured = start + np.linspace(-0.3, 0.3, 29)
    deploy = FakeDeploy()
    deploy.joints = measured.tolist()
    try:
        with _player(kit, deploy, hold_s=2.0) as module:
            wait_until(lambda: module._body[1] is not None)
            assert module.play_motion("wave", music=False).startswith("play_motion started")
            assert module._run.session.enter == pytest.approx((1.3, 0.3))
            _wait_phase(module, "play")
            rows = np.array(_hold_poses(deploy)[:100])
            module.stop_motion()
            wait_until(lambda: module._run is None)
        assert np.allclose(rows[0], measured, atol=1e-6)  # no step at the first pose window
        assert np.allclose(rows[20], measured, atol=1e-6)
        assert np.allclose(rows[90], start, atol=1e-6)  # at the start pose before the motion
        assert np.abs(np.diff(rows, axis=0)).max() * 50 <= 1.5 * 0.3 / 1.3 + 1e-4
    finally:
        deploy.close()


@pytest.mark.parametrize(
    ("joints", "kw"),
    [
        (None, {}),  # the deploy sends no body_q
        ([0.0] * 28, {}),  # not 29 values
        ([math.nan] * 29, {}),
        ("measured", {"enter_blend": False}),  # switched off
    ],
)
def test_without_measured_joints_or_with_the_blend_off_the_hold_is_the_start_pose(
    kit, tool_transport, joints, kw
):
    start = load_motion(kit / "motion" / "wave.npz").joints[0]
    deploy = FakeDeploy()
    deploy.joints = (start + 0.3).tolist() if joints == "measured" else joints
    try:
        with _player(kit, deploy, hold_s=2.0, **kw) as module:
            wait_until(lambda: module._fresh())
            time.sleep(0.1)
            assert module.play_motion("wave", music=False).startswith("play_motion started")
            assert module._run.session.enter is None
            _wait_phase(module, "play")
            rows = np.array(_hold_poses(deploy)[:100])
            module.stop_motion()
            wait_until(lambda: module._run is None)
        assert np.allclose(rows, start, atol=1e-6)  # as before the blend existed
    finally:
        deploy.close()


def test_a_start_far_from_the_measured_pose_is_refused_and_nothing_is_sent(kit, tool_transport):
    start = load_motion(kit / "motion" / "wave.npz").joints[0]
    deploy = FakeDeploy()
    deploy.joints = (start + 1.2).tolist()
    try:
        with _player(kit, deploy, hold_s=2.0) as module:
            wait_until(lambda: module._body[1] is not None)
            reply = module.play_motion("wave", music=False)
            assert reply.startswith("Cannot play wave: a measured joint is 1.20 rad")
            assert reply.endswith("Nothing started.") and module._run is None
            time.sleep(0.2)
            assert not [p for _, p in deploy.snapshot() if _kind(p) == "pose"]
    finally:
        deploy.close()


def test_a_repeated_walk_is_refused_once_the_player_ended_it_until_a_new_press(long_walker):
    """The show console repeats the walk call of one key press (`since`). An engage, a stop or a
    safety check ends the walk: the repeats that follow must not start it again."""
    deploy = long_walker.deploy
    pressed = time.monotonic()
    assert long_walker.walk("forward", pressed, pressed, 5.0).startswith("Walking forward")
    wait_until(lambda: bool(_walking(deploy, pressed)))
    assert long_walker.walk("forward", time.monotonic(), pressed, 5.0).startswith("Walking forward")
    assert long_walker.engage() == "Already engaged."  # ends the walk
    ended = time.monotonic()
    assert "press the walk key again" in long_walker.walk("forward", time.monotonic(), pressed, 5.0)
    time.sleep(0.3)
    assert all(t < GAP_BOUND_S for t in _walking(deploy, ended))
    again = time.monotonic()  # a new press
    assert long_walker.walk("forward", again, again, 5.0).startswith("Walking forward")
    # The deploy out of planner control for a moment: the receive thread ends the walk.
    with deploy.lock:
        deploy.active = 0
    wait_until(lambda: long_walker._walk is None)
    with deploy.lock:
        deploy.active = 1
    wait_until(long_walker._planner_reported)
    assert "press the walk key again" in long_walker.walk("forward", time.monotonic(), again, 5.0)
    # A switch pressed too long ago, or one that claims a press after the call.
    now = time.monotonic()
    assert "press the walk key again" in long_walker.walk("forward", now, now - 31.0, 5.0)
    assert "press the walk key again" in long_walker.walk("forward", now, now + 1.0, 5.0)
    long_walker.walk("stop")


def test_a_repeat_after_the_burst_ran_out_does_not_start_the_walk_again(walker):
    """A repeat can be late (a slow reply): the robot already stands, the operator presses again."""
    pressed = time.monotonic()
    assert walker.walk("forward", pressed, pressed, 5.0).startswith("Walking forward")
    wait_until(lambda: walker._walk is None)  # the 0.3 s burst ran out
    late = time.monotonic()
    assert "press the walk key again" in walker.walk("forward", late, pressed, 5.0)
    time.sleep(0.2)
    assert not _walking(walker.deploy, late)
    again = time.monotonic()
    assert walker.walk("forward", again, again, 5.0).startswith("Walking forward")  # a new press
    # A repeat of the press before it, on the wire at the same time, changes nothing.
    assert "press the walk key again" in walker.walk("backward", time.monotonic(), pressed, 5.0)
    walker.walk("stop")


@pytest.mark.parametrize("max_s", [math.nan, math.inf, 0.0, -1.0, 31.0])
def test_the_walk_limit_is_kept_by_the_player_and_a_bad_one_is_refused(long_walker, max_s):
    pressed = time.monotonic()
    long_walker.walk("forward", pressed, pressed, 0.2)
    time.sleep(0.6)  # no stop call comes; the burst alone would last 1 s
    walking = _walking(long_walker.deploy, pressed)
    assert walking and max(walking) < 0.2 + GAP_BOUND_S
    assert "0.2 s limit" in long_walker.walk("forward", time.monotonic(), pressed, 0.2)
    now = time.monotonic()
    assert "needs max_s" in long_walker.walk("forward", now, now, max_s)
    pressed = time.monotonic()  # a repeat with another limit does not move the first one
    assert long_walker.walk("forward", pressed, pressed, 0.4).startswith("Walking forward")
    assert long_walker.walk("forward", time.monotonic(), pressed, 5.0).startswith("Walking forward")
    time.sleep(0.8)
    assert max(_walking(long_walker.deploy, pressed)) < 0.4 + GAP_BOUND_S
    long_walker.walk("stop")


def test_a_walk_of_another_client_ends_the_press_before_it(long_walker):
    pressed = time.monotonic()
    assert long_walker.walk("forward", pressed, pressed, 5.0).startswith("Walking forward")
    time.sleep(0.02)
    assert _go(long_walker, "backward").startswith("Walking backward")  # it names no press
    assert "press the walk key again" in long_walker.walk("forward", time.monotonic(), pressed, 5.0)
    assert long_walker._walk[0] < 0  # still the other client's walk
    long_walker.walk("stop")


def test_a_dance_is_refused_when_the_deploy_stops_sending_its_joints(kit, tool_transport):
    start = load_motion(kit / "motion" / "wave.npz").joints[0]
    deploy = FakeDeploy()
    deploy.joints = (start + 0.3).tolist()
    try:
        with _player(kit, deploy, hold_s=2.0) as module:
            wait_until(lambda: module._body[1] is not None)
            deploy.joints = [math.nan] * 29  # one bad message is not the end of them
            time.sleep(0.1)
            assert module._body[1] is not None
            time.sleep(0.6)
            assert "stopped reporting the joint positions" in module.play_motion("wave", False)
            assert module._run is None
            deploy.joints = (start + 0.3).tolist()
            wait_until(lambda: time.monotonic() - module._body[0] < 0.1)
            assert module.play_motion("wave", False).startswith("play_motion started")
            assert module._run.session.enter is not None
            module.stop_motion()
            wait_until(lambda: module._run is None)
    finally:
        deploy.close()


def test_a_refused_play_gives_its_movement_hold_back_and_a_started_one_keeps_it(
    player, tool_transport, mocker
):
    """The MCP server frees a background skill's capability only on a stop frame with the call's
    token; a refused play once kept it, and every walk call after it was refused."""
    stop = mocker.patch.object(sonic_motion_player.ToolStream, "stop", autospec=True)

    def play(name: str, token: str) -> str:
        return str(player.play_motion(name, False, _mcp_context={"acquire_token": token}))

    assert "Unknown motion" in play("nosuch", "t1")
    assert [(c.args[0].tool_name, c.args[0]._acquire_token) for c in stop.call_args_list] == [
        ("play_motion_refused", "t1")
    ]
    assert play("wave", "t2").startswith("play_motion started")
    assert play("wave", "t3").startswith("play_motion is already running")
    assert stop.call_count == 1  # the live stream owns the hold now, with the newest token
    assert player._tools["play_motion"]._acquire_token == "t3"
    _wait_phase(player, "play")
    player.pause_motion()
    _wait_phase(player, "paused")
    assert play("wave", "t4").startswith("A motion is paused")
    assert stop.call_count == 1 and player._tools["play_motion"]._acquire_token == "t4"
    assert str(player.play_motion("wave", False)).startswith("A motion is paused")  # a plain RPC
    assert stop.call_count == 1 and player._tools["play_motion"]._acquire_token == "t4"
    player.stop_motion()
    wait_until(lambda: player._run is None)
    assert stop.call_args.args[0]._acquire_token == "t4"


def test_a_repeat_in_another_direction_is_refused(long_walker):
    pressed = time.monotonic()
    assert long_walker.walk("forward", pressed, pressed, 5.0).startswith("Walking forward")
    time.sleep(0.02)
    assert "press the walk key again" in long_walker.walk(
        "backward", time.monotonic(), pressed, 5.0
    )
    assert long_walker._walk[0] > 0
    long_walker.walk("stop")


def test_a_failed_check_also_ends_a_repeat_that_came_during_the_check(long_walker, mocker):
    """The tick sees the feedback lost; a repeat is accepted before the tick ends the request."""
    pressed = time.monotonic()
    assert long_walker.walk("forward", pressed, pressed, 5.0).startswith("Walking forward")
    wait_until(lambda: bool(_walking(long_walker.deploy, pressed)))
    real, fired = long_walker._planner_reported, threading.Event()

    def lost_once() -> bool:
        if threading.current_thread() is threading.main_thread() or fired.is_set():
            return bool(real())
        fired.set()
        with long_walker._walk_lock:  # the repeat, as walk() stores it
            long_walker._walk = (0.3, 0.0, time.monotonic() + 1.0)
        return False

    mocker.patch.object(long_walker, "_planner_reported", side_effect=lost_once)
    assert fired.wait(2)
    time.sleep(0.1)
    ended = time.monotonic()
    assert long_walker._walk is None
    time.sleep(0.2)
    assert not _walking(long_walker.deploy, ended)
    assert "press the walk key again" in long_walker.walk("forward", time.monotonic(), pressed, 5.0)


# Packets of HEAD (before the hand_pose option) for _pose_args() and tick 0: built from HEAD's
# sonic_motion_player.py with the unchanged encoders.
_HEAD_POSE = (16956, "f5fc6e62d27bbfc74692ea1e51006ea0652b0b7c5be1570dea20e970ba2fee8b")
_HEAD_IDLE = (1379, "cf619bbcf4f070a40b7ad47b54080a08773ab2db506f712ee366804f457d3e40")


def _pose_args() -> tuple[np.ndarray, np.ndarray]:
    return np.linspace(0.0, 0.5, 61 * 29).reshape(61, 29), np.tile([1.0, 0.0, 0.0, 0.0], (61, 1))


def _digest(packet: bytes) -> tuple[int, str]:
    return len(packet), hashlib.sha256(packet).hexdigest()


def _decode(packet: bytes) -> dict[str, tuple[float, ...]]:
    """Fields of a wire packet: topic, 1280-byte JSON header, then the fields' values in order."""
    start = packet.index(b"{")
    header = json.loads(packet[start : start + 1280].rstrip(b"\0"))
    off, out = start + 1280, {}
    for f in header["fields"]:
        n, fmt = math.prod(f["shape"]), {"f32": "f", "i64": "q", "i32": "i"}[f["dtype"]]
        out[f["name"]] = struct.unpack_from(f"<{n}{fmt}", packet, off)
        off += n * struct.calcsize(fmt)
    assert off == len(packet)
    return out


def _f32(values: tuple[float, ...]) -> tuple[float, ...]:
    return struct.unpack("<7f", struct.pack("<7f", *values))


@contextmanager
def _bare(kit: Path, **kw: Any) -> Iterator[SonicMotionPlayer]:
    module = SonicMotionPlayer(kit_dir=kit, **kw)
    try:
        yield module
    finally:
        module.stop()


def test_hand_pose_open_bytes_are_those_of_head(kit: Path) -> None:
    with _bare(kit) as module:
        assert module.config.hand_pose == "open"
        assert _digest(module._pose_window(*_pose_args())) == _HEAD_POSE
        assert _digest(module._idle) == _HEAD_IDLE


def test_hand_pose_fist_sends_the_fist_in_every_message(kit: Path) -> None:
    with _bare(kit) as opened_module, _bare(kit, hand_pose="fist") as module:
        for fist, opened in (
            (module._pose_window(*_pose_args()), opened_module._pose_window(*_pose_args())),
            (module._idle, opened_module._idle),
        ):
            f, o = _decode(fist), _decode(opened)
            assert f["left_hand_joints"] == _f32(HAND_DEFAULT["left"])
            assert f["right_hand_joints"] == _f32(HAND_DEFAULT["right"])
            assert o["left_hand_joints"] == _f32(tuple((-R_OPEN).tolist()))
            assert o["right_hand_joints"] == _f32(tuple(R_OPEN.tolist()))
            rest = {k for k in f if not k.endswith("_hand_joints")}
            assert rest == {k for k in o if not k.endswith("_hand_joints")} and len(rest) >= 4
            assert all(f[k] == o[k] for k in rest)
            assert (
                len(fist) == len(opened) and fist[:-56] == opened[:-56]
            )  # only the 14 hand floats
            assert fist[-56:] != opened[-56:]


def test_hand_pose_fist_walks_turns_and_stands_with_the_fist(kit: Path, tool_transport) -> None:
    fist = np.concatenate([HAND_DEFAULT["left"], HAND_DEFAULT["right"]]).astype("<f4").tobytes()
    for module in _walker(kit, (0.5, 0.4), hand_pose="fist"):
        began = time.monotonic()
        assert _go(module, "forward").startswith("Walking forward")
        time.sleep(0.6)  # it walks, the burst ends, it stands holding its heading
        assert _go(module, "left").startswith("Walking left")
        time.sleep(0.5)
        sent = [m for _, m in _planners(module.deploy, began)]
        assert {_planner(m)[0] for m in sent} == {0, 1}
        assert len({_planner(m)[2] for m in sent}) > 1  # the turn's led facing is among them
        assert all(m.endswith(fist) for m in sent)


def test_hand_pose_fist_emergency_window_sends_the_fist(
    kit: Path, deploy: FakeDeploy, tool_transport: Any, mocker: Any
) -> None:
    state = {"poses": 0}

    def fail(message: bytes) -> bool:  # the pose window of tick MID_PLAY is not sent: emergency
        if message.startswith(b"pose"):
            state["poses"] += 1
            return state["poses"] == MID_PLAY
        return False

    with _player(kit, deploy, hand_pose="fist") as module:
        module.updates = mocker.spy(module, "tool_update")
        module.stops = mocker.spy(module, "stop_tool")
        with module._lock:
            module._pub = _FlakyPub(module._pub, fail)
        module.play_motion("wave", music=False)
        assert _result(module).startswith("wave failed: pose send failed;")
        log = _ending_log(deploy)
        _assert_safe_ending(log)
        packets = [p for _, p in log if _kind(p) in ("pose", "planner")]
    poses = [p for p in packets if _kind(p) == "pose"]
    assert len(poses) > MID_PLAY + 5 and any(_kind(p) == "planner" for p in packets)
    for p in packets:  # play, emergency return, settle, idle: the same hand vectors
        d = _decode(p)
        assert d["left_hand_joints"] == _f32(HAND_DEFAULT["left"])
        assert d["right_hand_joints"] == _f32(HAND_DEFAULT["right"])
    last = _decode(log[-1][1])  # the final idle packet
    assert _kind(log[-1][1]) == "planner"
    assert last["left_hand_joints"] == _f32(HAND_DEFAULT["left"])
    assert last["right_hand_joints"] == _f32(HAND_DEFAULT["right"])


def test_hand_pose_unknown_value_is_refused(kit: Path) -> None:
    with pytest.raises(ValidationError):
        SonicMotionPlayer(kit_dir=kit, hand_pose="claw")  # type: ignore[arg-type]


def test_hands_and_idle_are_computed_from_the_config_not_set_in_init(kit: Path) -> None:
    for name in ("_hands", "_idle"):  # nothing for an early tick to miss while __init__ runs
        # The Executor holds them (the player is its subclass): look them up through the MRO.
        assert isinstance(
            inspect.getattr_static(SonicMotionPlayer, name), functools.cached_property
        )
    with _bare(kit, hand_pose="fist") as module:
        assert module._hands == (list(HAND_DEFAULT["left"]), list(HAND_DEFAULT["right"]))
    with _bare(kit) as module:
        assert module._hands == ((-R_OPEN).tolist(), R_OPEN.tolist())


def _with_dex3_copy(kit: Path) -> None:
    shutil.copy(kit / "motion" / "wave.npz", kit / "motion" / "wave_dex3.npz")


@pytest.mark.parametrize(
    ("config", "wrong"),
    [
        ({}, "hand_pose"),  # the open hand, speed 1.0
        ({"hand_pose": "fist", "speed": 0.5}, "speed"),
        ({"speed": 0.5}, "hand_pose"),
    ],
    ids=["open hand", "fist at speed 0.5", "open hand at speed 0.5"],
)
def test_a_dex3_motion_is_refused_without_the_fist_at_speed_1(
    kit: Path,
    deploy: FakeDeploy,
    tool_transport: Any,
    mocker: Any,
    config: dict[str, Any],
    wrong: str,
) -> None:
    _with_dex3_copy(kit)
    with _player(kit, deploy, **config) as module:
        start_tool = mocker.spy(module, "start_tool")
        sent = len(deploy.snapshot())
        text = module.play_motion("wave_dex3", music=True)  # the music files are not looked at
        assert text.endswith("nothing started.") and "closed fists at speed 1.0" in text, text
        assert "--sonicmotionplayer.hand-pose=fist" in text
        assert start_tool.call_count == 0 and module._run is None
        assert not (kit / "music.log").exists()  # no music helper
        time.sleep(0.2)
        assert [p for _, p in deploy.snapshot()[sent:] if _kind(p) in ("pose", "command")] == []


def test_a_dex3_motion_plays_with_the_fist_at_speed_1(
    kit: Path, deploy: FakeDeploy, tool_transport: Any
) -> None:
    _with_dex3_copy(kit)
    with _player(kit, deploy, hand_pose="fist") as module:
        text = module.play_motion("wave_dex3", music=False)
        assert "nothing started" not in text.lower(), text
        module.stop_motion()


@pytest.mark.parametrize("name", ["wave_DEX3", "Wave_Dex3", "wave_dex3_v2"])
def test_every_name_that_holds_dex3_is_refused_without_the_fist_at_speed_1(
    kit: Path, deploy: FakeDeploy, tool_transport: Any, mocker: Any, name: str
) -> None:
    shutil.copy(kit / "motion" / "wave.npz", kit / "motion" / f"{name}.npz")
    with _player(kit, deploy, speed=0.5) as module:  # the open hand
        start_tool = mocker.spy(module, "start_tool")
        assert name in module.list_motions()
        text = module.play_motion(name, music=False)
        assert text.endswith("nothing started.") and "closed fists at speed 1.0" in text, text
        assert start_tool.call_count == 0 and module._run is None


@pytest.mark.parametrize("tail", [".candidate", ".previous"])
def test_list_motions_leaves_out_the_dance_checks_non_final_files(
    kit: Path, deploy: FakeDeploy, tool_transport: Any, mocker: Any, tail: str
) -> None:
    name = f"wave_dex3{tail}"
    shutil.copy(kit / "motion" / "wave.npz", kit / "motion" / f"{name}.npz")
    with _player(kit, deploy, hand_pose="fist") as module:  # the dex3 guard would let it through
        start_tool = mocker.spy(module, "start_tool")
        assert module.list_motions() == ["flat", "lean", "wave"]
        text = module.play_motion(name, music=False)
        assert text.startswith(f"Unknown motion {name!r}") and "Nothing started." in text, text
        assert start_tool.call_count == 0 and module._run is None


def test_a_motion_without_the_suffix_plays_with_every_hand_pose_and_speed(
    kit: Path, deploy: FakeDeploy, tool_transport: Any
) -> None:
    with _player(kit, deploy, speed=0.5) as module:
        text = module.play_motion("wave", music=False)
        assert "nothing started" not in text.lower(), text
        module.stop_motion()
