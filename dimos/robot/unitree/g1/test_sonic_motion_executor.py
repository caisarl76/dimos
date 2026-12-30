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

"""SonicMotionExecutor: the motion player's execution without skills, tool stream or operator RPCs
(fleet motion design 6.1-6.2, plan Task 2). The single-robot behavior is held by the unchanged
test_sonic_motion_player.py; these tests cover what the split adds."""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from typing import Any, cast

import numpy as np
import pytest

from dimos.core.global_config import GlobalConfig
from dimos.robot.unitree.g1.sonic_motion_core import RATE
from dimos.robot.unitree.g1.sonic_motion_player import (
    SonicMotionExecutor,
    SonicMotionPlayer,
    _end_reason,
)
from dimos.robot.unitree.g1.sonic_test_support import WAIT_S, wait_until
from dimos.robot.unitree.g1.test_sonic_motion_player import (
    FAST,
    FakeDeploy,
    _assert_safe_ending,
    _joint_pos,
    _kind,
    _make_kit,
)


def _marked(cls: type, flag: str) -> set[str]:
    return {n for n in dir(cls) if getattr(getattr(cls, n, None), flag, False)}


@contextmanager
def _executor(kit: Path, deploy: FakeDeploy) -> Iterator[SonicMotionExecutor]:
    module = SonicMotionExecutor(
        kit_dir=kit,
        reference_port=deploy.reference_port,
        feedback_endpoint=deploy.endpoint,
        **FAST,
    )
    module.start()
    try:
        wait_until(module._fresh)
        time.sleep(0.2)  # ZMQ slow joiner, as in the player tests
        wait_until(lambda: module._engage().startswith("Engaged"))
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


def test_executor_has_no_skill_and_no_operator_rpc() -> None:
    assert _marked(SonicMotionExecutor, "__skill__") == set()
    rpcs = _marked(SonicMotionExecutor, "__rpc__")
    assert not {"engage", "disengage", "_engage", "_disengage"} & rpcs
    assert {"play", "stop_motion", "pause_motion", "freeze_motion", "list_motions"} <= rpcs


def test_player_keeps_its_tools_and_rpcs() -> None:
    assert _marked(SonicMotionPlayer, "__skill__") == {
        "play_motion",
        "stop_motion",
        "freeze_motion",
        "pause_motion",
        "walk",
    }
    assert {"engage", "disengage"} <= _marked(SonicMotionPlayer, "__rpc__")


def test_player_skill_docstrings_unchanged() -> None:
    """The tool descriptions the LLM sees come from these docstrings."""
    assert SonicMotionPlayer.play_motion.__doc__.startswith(  # type: ignore[union-attr]
        "Play a named recorded whole-body motion (a dance) on the robot, legs included."
    )
    assert "Returns at once; a tool update reports the result." in str(
        SonicMotionPlayer.play_motion.__doc__
    )
    assert str(SonicMotionPlayer.stop_motion.__doc__).startswith(
        "Stop the running motion: it slows to a stop where both feet are level"
    )


def test_executor_plays_to_the_end_without_a_tool_stream(
    kit: Path, deploy: FakeDeploy, tool_transport: Any
) -> None:
    with _executor(kit, deploy) as executor:
        reply = executor.play("wave", music=False)
        assert reply["ok"] is True, reply
        assert reply["play_id"] and reply["text"].startswith("play_motion started")
        run = executor._run
        assert run is not None and run.play_id == reply["play_id"]
        wait_until(lambda: run.reported.is_set(), WAIT_S)
        wait_until(lambda: executor._run is None)
        assert executor._tools == {}  # no tool stream was opened
    tool_transport.publish.assert_not_called()
    _assert_safe_ending(deploy.log)


def test_executor_refusal_has_no_play_id(kit: Path, deploy: FakeDeploy) -> None:
    with _executor(kit, deploy) as executor:
        reply = executor.play("nope", music=False)
    assert reply == {
        "ok": False,
        "text": "Unknown motion 'nope'; available: flat, lean, wave. Nothing started.",
        "play_id": None,
    }


def test_executor_stop_mid_play_ends_in_planner(kit: Path, deploy: FakeDeploy) -> None:
    with _executor(kit, deploy) as executor:
        assert executor.play("wave", music=False)["ok"]
        wait_until(lambda: executor._run is not None and executor._run.session.phase == "play")
        assert "returns to the start pose" in executor.stop_motion()
        run = executor._run
        assert run is not None
        wait_until(lambda: run.reported.is_set(), WAIT_S)
    _assert_safe_ending(deploy.log)
    assert any(_kind(p) == "pose" for _, p in deploy.log)


def test_two_runs_have_different_play_ids(kit: Path, deploy: FakeDeploy) -> None:
    with _executor(kit, deploy) as executor:
        ids = []
        for _ in range(2):
            reply = executor.play("wave", music=False)
            assert reply["ok"], reply
            ids.append(reply["play_id"])
            run = executor._run
            assert run is not None
            executor.stop_motion()
            wait_until(lambda run=run: run.reported.is_set(), WAIT_S)
            wait_until(lambda: executor._run is None)
            wait_until(executor._in_planner)
    assert ids[0] != ids[1]


# ---------------------------------------------------------------- status (plan Task 3)

STATUS_KEYS = {
    "state",
    "hold_ready",
    "released",
    "stops",
    "run_id",
    "name",
    "music",
    "motion_time_s",
    "engaged",
    "approved",
    "why",
    "feedback_fresh",
    "planner_active",
    "heartbeat_fresh",
    "heartbeat_max_gap_s",
    "heartbeat_expiries",
    "fleet_contact_fresh",
    "detached",
    "lag_s",
    "lag_max_s",
    "max_tick_gap_s",
    "sampled_wall_s",
    "leaving",
    "last",
    "sync",
    "start_error_s",
}


def _phase_is(executor: SonicMotionExecutor, phase: str) -> bool:
    run = executor._run
    return run is not None and run.session.phase == phase


def _ended(executor: SonicMotionExecutor) -> dict[str, Any]:
    run = executor._run
    if run is not None:
        wait_until(lambda: run.reported.is_set(), WAIT_S)
    wait_until(lambda: executor._run is None)
    last = executor.get_motion_status()["last"]
    assert last is not None
    return dict(last)


def test_status_walks_the_states(kit: Path, deploy: FakeDeploy) -> None:
    with _executor(kit, deploy) as executor:
        idle = executor.get_motion_status()
        assert set(idle) == STATUS_KEYS
        assert idle["state"] == "idle" and idle["engaged"] and idle["last"] is None
        play_id = executor.play("wave", music=False)["play_id"]
        seen: list[str] = []
        while executor._run is not None:
            state = executor.get_motion_status()["state"]
            if not seen or seen[-1] != state:
                seen.append(state)
            time.sleep(0.005)
        last = executor.get_motion_status()["last"]
    assert seen[:2] == ["hold", "play"], seen
    assert {"returning", "settle"} <= set(seen), seen
    assert seen.index("play") < seen.index("returning") < seen.index("settle"), seen
    assert last["run_id"] == play_id and last["end_reason"] == "completed" and last["confirmed"]
    assert last["name"] == "wave" and last["text"].startswith("wave finished;")


def test_leaving_is_set_when_the_stop_is_recorded_not_when_it_ends(
    kit: Path, deploy: FakeDeploy
) -> None:
    with _executor(kit, deploy) as executor:
        executor.play("lean", music=False)
        wait_until(lambda: _phase_is(executor, "play"))
        time.sleep(0.1)
        run = executor._run
        assert run is not None and executor.get_motion_status()["leaving"] == ""
        t0 = time.monotonic()
        executor._request_stop(run, "stopped_by_request")
        wait_until(lambda: executor.get_motion_status()["leaving"] == "stopped_by_request", 1.0)
        assert time.monotonic() - t0 < 0.1  # applied at the next tick
        status = executor.get_motion_status()
        assert status["state"] in ("play", "stopping"), status["state"]
        assert _ended(executor)["end_reason"] == "stopped_by_request"


@pytest.mark.parametrize("flag", ["handback_late", "cut_short"])
def test_unclean_handback_is_not_completed(flag: str) -> None:
    """_verdict refuses these endings; the event loop must not read them as "completed"."""
    fields = {
        "left_pose_mode": False, "lost": "", "not_followed": False, "pose_gave_up": False,
        "send_failed": False, "error": "", "supervisor_error": "", "pose_mode_missed": False,
        "stop_reason": None, "handback_late": False, "cut_short": False,
    }  # fmt: skip
    run = SimpleNamespace(**{**fields, flag: True})
    assert _end_reason(cast("Any", run)) == flag
    assert _end_reason(cast("Any", SimpleNamespace(**fields))) == "completed"


@pytest.mark.parametrize(
    "cause,reason",
    [
        ("end", "completed"),
        ("stop_motion", "stopped_by_request"),
        ("freeze_motion", "stopped_by_request"),
        ("feedback_stop", "feedback_lost"),
        ("deploy_to_planner", "left_pose_mode"),
        ("module_stop", "shutdown"),
    ],
)
def test_end_reason(kit: Path, deploy: FakeDeploy, cause: str, reason: str) -> None:
    executor = SonicMotionExecutor(
        kit_dir=kit,
        reference_port=deploy.reference_port,
        feedback_endpoint=deploy.endpoint,
        **FAST,
    )
    executor.start()
    try:
        wait_until(executor._fresh)
        time.sleep(0.2)
        wait_until(lambda: executor._engage().startswith("Engaged"))
        executor.play("wave", music=False)
        wait_until(lambda: _phase_is(executor, "play"))
        run = executor._run
        assert run is not None
        if cause == "stop_motion":
            executor.stop_motion()
        elif cause == "freeze_motion":
            executor.freeze_motion()
        elif cause == "feedback_stop":
            deploy.silent.set()
        elif cause == "deploy_to_planner":
            with deploy.lock:
                deploy.active = 1
        elif cause == "module_stop":
            executor.stop()
        wait_until(lambda: run.reported.is_set(), WAIT_S)
        wait_until(lambda: executor._last is not None)
        assert executor._last is not None
        assert executor._last["end_reason"] == reason, executor._last
        assert executor._last["run_id"] == run.play_id
        if cause != "end":
            assert run.leaving == reason
    finally:
        executor.stop()


def test_pause_sets_leaving_and_a_later_stop_is_the_end_reason(
    kit: Path, deploy: FakeDeploy
) -> None:
    with _executor(kit, deploy) as executor:
        executor.play("wave", music=False)
        wait_until(lambda: _phase_is(executor, "play"))
        executor.pause_motion()
        assert executor.get_motion_status()["leaving"] == "paused"
        wait_until(lambda: _phase_is(executor, "paused"))
        assert executor.get_motion_status()["state"] == "paused"
        executor.stop_motion()
        assert _ended(executor)["end_reason"] == "stopped_by_request"


def test_stop_run_ignores_another_id(kit: Path, deploy: FakeDeploy) -> None:
    with _executor(kit, deploy) as executor:
        first = executor.play("wave", music=False)["play_id"]
        assert first is not None
        executor.stop_motion()
        _ended(executor)
        wait_until(executor._in_planner)
        second = executor.play("wave", music=False)["play_id"]
        wait_until(lambda: _phase_is(executor, "play"))
        assert executor.stop_run(first) == {"ok": False, "text": "not current"}
        assert executor.stop_run("never-seen") == {"ok": False, "text": "not current"}
        assert executor.get_motion_status()["leaving"] == ""
        assert _phase_is(executor, "play")
        reply = executor.stop_run(second)
        assert reply["ok"] and "returns to the start pose" in reply["text"]
        assert _ended(executor)["run_id"] == second
    assert executor.stop_run(second) == {"ok": False, "text": "not current"}


def test_clock_probe_reads_both_clocks(kit: Path, deploy: FakeDeploy) -> None:
    with _executor(kit, deploy) as executor:
        before_wall, before_mono = time.time(), time.monotonic()
        probe = executor.clock_probe()
        after_wall, after_mono = time.time(), time.monotonic()
    assert set(probe) == {"wall_s", "mono_s"}
    assert before_wall <= probe["wall_s"] <= after_wall
    assert before_mono <= probe["mono_s"] <= after_mono


def _stall_once(executor: SonicMotionExecutor, seconds: float, after_ticks: int) -> list[bool]:
    """Block one pose send for `seconds`, `after_ticks` play ticks into the motion."""
    send, stalled, ticks = executor._send, [False], [0]

    def slow_send(message: bytes) -> bool:
        if _phase_is(executor, "play") and not stalled[0]:
            ticks[0] += 1
            if ticks[0] == after_ticks:
                stalled[0] = True
                time.sleep(seconds)
        return send(message)

    executor._send = slow_send  # type: ignore[method-assign]
    return stalled


def test_lag_max_survives_any_number_of_reads(kit: Path, deploy: FakeDeploy) -> None:
    with _executor(kit, deploy) as executor:
        stalled = _stall_once(executor, 0.1, after_ticks=20)
        executor.play("wave", music=False)
        wait_until(lambda: stalled[0])
        # The stalled window went out with its pre-stall time; the next one carries the lag.
        t_stall = time.monotonic()
        wait_until(lambda: executor.get_motion_status()["lag_max_s"] > 0.05, timeout=1.0)
        assert time.monotonic() - t_stall < 0.1 + 0.05  # the stall, then within about one tick
        reads = [executor.get_motion_status() for _ in range(5)]
        executor.stop_motion()
        _ended(executor)
    for status in reads:
        assert 0.08 <= status["lag_max_s"] <= 0.14, status["lag_max_s"]
        assert 0.08 <= status["lag_s"] <= 0.14, status["lag_s"]
    assert reads[0]["lag_max_s"] == reads[-1]["lag_max_s"]


def test_lag_is_near_zero_without_a_stall(kit: Path, deploy: FakeDeploy) -> None:
    with _executor(kit, deploy) as executor:
        executor.play("wave", music=False)
        wait_until(lambda: _phase_is(executor, "play"))
        time.sleep(0.5)
        status = executor.get_motion_status()
        executor.stop_motion()
        _ended(executor)
    assert status["lag_max_s"] < 0.03, status
    assert status["motion_time_s"] > 0.3, status


def test_status_read_changes_nothing(kit: Path, deploy: FakeDeploy) -> None:
    """50 reads during a play: the same message kinds reach the deploy as with no reads."""
    logs = []
    for reads in (0, 50):
        d = FakeDeploy()
        try:
            with _executor(kit, d) as executor:
                start = len(d.log)
                executor.play("wave", music=False)
                for _ in range(reads):
                    executor.get_motion_status()
                    time.sleep(0.01)
                _ended(executor)
                logs.append([_kind(p) for _, p in d.log[start:]])
        finally:
            d.close()
    # Same sequence of kinds, ignoring the planner idle stream's length after the handback.
    trimmed = [[k for k in log if k != "planner"] for log in logs]
    assert trimmed[0] == trimmed[1]


# ---------------------------------------------------------------- root heartbeat (plan Task 5)


class Beats:
    """Stands in for the root: heartbeats at 10 Hz into the executor until stopped."""

    def __init__(self, executor: SonicMotionExecutor) -> None:
        self._executor = executor
        self._seq = 0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            self._seq += 1
            self._executor._on_heartbeat(self._seq)
            self._stop.wait(0.1)

    def stop(self) -> float:
        """Stop beating; returns the time of the stop."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join()
        return time.monotonic()


@contextmanager
def _hb_executor(
    kit: Path, deploy: FakeDeploy, mocker: Any, beat: bool = True
) -> Iterator[tuple[SonicMotionExecutor, Beats]]:
    mocker.patch(
        "dimos.robot.unitree.g1.sonic_motion_player.subscribe_root_heartbeat",
        return_value=lambda: None,
    )
    executor = SonicMotionExecutor(
        kit_dir=kit,
        reference_port=deploy.reference_port,
        feedback_endpoint=deploy.endpoint,
        require_root_heartbeat=True,
        g=GlobalConfig(zenoh_domain="run-1"),
        **FAST,
    )
    beats = Beats(executor)
    executor.start()
    try:
        wait_until(executor._fresh)
        time.sleep(0.2)
        wait_until(lambda: executor._engage().startswith("Engaged"))
        if beat:
            beats.start()
            wait_until(executor._heartbeat.watch.fresh)
        yield executor, beats
    finally:
        beats.stop()
        executor.stop()


def test_no_heartbeat_seen_refuses_play(kit: Path, deploy: FakeDeploy, mocker: Any) -> None:
    with _hb_executor(kit, deploy, mocker, beat=False) as (executor, _):
        reply = executor.play("wave", music=False)
        assert reply["text"] == "No fresh root heartbeat from the workstation; nothing started."
        assert not reply["ok"] and executor._run is None
        assert executor.get_motion_status()["heartbeat_fresh"] is False
    assert not any(_kind(p) == "pose" for _, p in deploy.log)


def test_expiry_in_play_runs_the_ordinary_stop(kit: Path, deploy: FakeDeploy, mocker: Any) -> None:
    with _hb_executor(kit, deploy, mocker) as (executor, beats):
        executor.play("lean", music=False)
        wait_until(lambda: _phase_is(executor, "play"))
        run = executor._run
        assert run is not None
        t_stop = beats.stop()
        wait_until(lambda: run.leaving == "heartbeat_expired", timeout=2.0)
        entered = time.monotonic() - t_stop
        assert entered <= 1.2, entered
        last = _ended(executor)
        status = executor.get_motion_status()
    assert last["end_reason"] == "heartbeat_expired" and last["confirmed"], last
    assert run.error is None and run.posture is None  # never the emergency return
    assert "stopped at" in last["text"], last["text"]
    assert status["heartbeat_expiries"] == 1 and status["heartbeat_fresh"] is False
    _assert_safe_ending(deploy.log)


def test_expiry_in_hold_goes_to_planner(kit: Path, deploy: FakeDeploy, mocker: Any) -> None:
    with _hb_executor(kit, deploy, mocker) as (executor, beats):
        executor._heartbeat.watch._expiry_s = 0.2  # expire inside the 0.5 s hold
        executor.play("wave", music=False)
        wait_until(lambda: _phase_is(executor, "hold"))
        beats.stop()
        last = _ended(executor)
    assert last["end_reason"] == "heartbeat_expired", last
    poses = [p for _, p in deploy.log if _kind(p) == "pose"]
    assert poses and all(np.ptp(_joint_pos(p), 0).max() == 0 for p in poses)  # start pose only


def test_expiry_while_paused_returns(kit: Path, deploy: FakeDeploy, mocker: Any) -> None:
    with _hb_executor(kit, deploy, mocker) as (executor, beats):
        executor.play("wave", music=False)
        wait_until(lambda: _phase_is(executor, "play"))
        executor.pause_motion()
        wait_until(lambda: _phase_is(executor, "paused"))
        beats.stop()
        last = _ended(executor)
    assert last["end_reason"] == "heartbeat_expired", last
    _assert_safe_ending(deploy.log)


def test_returned_heartbeat_restarts_nothing(kit: Path, deploy: FakeDeploy, mocker: Any) -> None:
    with _hb_executor(kit, deploy, mocker) as (executor, beats):
        executor.play("wave", music=False)
        wait_until(lambda: _phase_is(executor, "play"))
        beats.stop()
        _ended(executor)
        beats.start()
        wait_until(executor._heartbeat.watch.fresh)
        n = len(deploy.log)
        time.sleep(0.5)
        assert executor._run is None and executor.get_motion_status()["state"] == "idle"
        assert {_kind(p) for _, p in deploy.log[n:]} <= {"planner"}


def test_gap_counters(kit: Path, deploy: FakeDeploy, mocker: Any) -> None:
    with _hb_executor(kit, deploy, mocker) as (executor, beats):
        time.sleep(0.5)
        status = executor.get_motion_status()
        assert 0.09 <= status["heartbeat_max_gap_s"] <= 0.2, status
        assert status["heartbeat_expiries"] == 0 and status["heartbeat_fresh"] is True
        beats.stop()
        wait_until(lambda: executor.get_motion_status()["heartbeat_expiries"] == 1, 2.0)
        beats.start()
        wait_until(executor._heartbeat.watch.fresh)
        assert executor.get_motion_status()["heartbeat_max_gap_s"] >= 1.0


def test_single_robot_player_ignores_heartbeat(kit: Path, deploy: FakeDeploy) -> None:
    """Default off: the executor plays with no heartbeat at all, and reports none."""
    with _executor(kit, deploy) as executor:
        status = executor.get_motion_status()
        assert status["heartbeat_fresh"] is None and status["heartbeat_max_gap_s"] is None
        assert executor.play("wave", music=False)["ok"]
        assert _ended(executor)["end_reason"] == "completed"


def _config_error(kit: Path, **config: Any) -> str:
    executor = SonicMotionExecutor(kit_dir=kit, **config)
    try:
        executor._check_heartbeat_config()
    except RuntimeError as error:
        return str(error)
    finally:
        executor.stop()
    return ""


def test_hosted_executor_needs_the_heartbeat(kit: Path) -> None:
    hosted = "runs/r1/hosts/h1/modules/g1_222/sonicmotionexecutor"
    assert "requires require_root_heartbeat" in _config_error(kit, rpc_name=hosted)
    assert "only in simulation" in _config_error(
        kit,
        rpc_name=hosted,
        require_root_heartbeat=True,
        heartbeat_drop_flag=kit / "drop",
        g=GlobalConfig(zenoh_domain="r1"),
    )
    assert "root_heartbeat_expiry_seconds" in _config_error(
        kit,
        rpc_name=hosted,
        require_root_heartbeat=True,
        root_heartbeat_expiry_seconds=30.0,
        g=GlobalConfig(zenoh_domain="r1"),
    )
    assert "needs a run id" in _config_error(kit, require_root_heartbeat=True)
    assert _config_error(kit) == ""


# ---------------------------------------------------------------- refused requests (C2 review R1)


def test_refused_pause_in_hold_leaves_no_mark(kit: Path, deploy: FakeDeploy) -> None:
    with _executor(kit, deploy) as executor:
        executor.play("wave", music=False)
        wait_until(lambda: _phase_is(executor, "hold"))
        assert executor.pause_motion().startswith("Not playing yet")
        assert executor.get_motion_status()["leaving"] == ""
        wait_until(lambda: _phase_is(executor, "play"))  # the motion goes on
        assert executor.get_motion_status()["leaving"] == ""
        last = _ended(executor)
    assert last["end_reason"] == "completed", last


@pytest.mark.parametrize("request_name", ["stop_motion", "freeze_motion", "pause_motion"])
def test_request_during_the_normal_ending_keeps_completed(
    kit: Path, deploy: FakeDeploy, request_name: str
) -> None:
    with _executor(kit, deploy) as executor:
        executor.play("wave", music=False)
        wait_until(lambda: _phase_is(executor, "ret"), 30.0)  # the motion's own end
        reply = getattr(executor, request_name)()
        assert "already ending" in reply, reply
        assert executor.get_motion_status()["leaving"] == ""
        last = _ended(executor)
    assert last["end_reason"] == "completed", last


def test_first_applied_stop_reason_wins(kit: Path, deploy: FakeDeploy) -> None:
    with _executor(kit, deploy) as executor:
        executor.play("lean", music=False)
        wait_until(lambda: _phase_is(executor, "play"))
        run = executor._run
        assert run is not None
        executor._request_stop(run, "heartbeat_expired")
        wait_until(lambda: run.leaving == "heartbeat_expired", 1.0)
        executor.stop_motion()  # a late person's stop
        executor._request_stop(run, "feedback_lost")  # and a late fault
        last = _ended(executor)
    assert last["end_reason"] == "heartbeat_expired", last
    assert run.leaving == "heartbeat_expired"


def test_accepted_pause_marks_the_run(kit: Path, deploy: FakeDeploy) -> None:
    with _executor(kit, deploy) as executor:
        executor.play("wave", music=False)
        wait_until(lambda: _phase_is(executor, "play"))
        assert executor.pause_motion().startswith("pause requested")
        assert executor.get_motion_status()["leaving"] == "paused"
        executor.stop_motion()
        assert _ended(executor)["end_reason"] == "stopped_by_request"


def test_the_last_play_window_counts_for_the_lag() -> None:
    """Review R7-7: the player stepped to "end" as the last window went out; its lag counts."""
    run = SimpleNamespace(
        mode="session",
        session=SimpleNamespace(phase="play"),
        player=SimpleNamespace(state="end"),
        play_t0=0.0,
        play_ticks=10,
        lag_s=0.0,
        lag_max_s=0.19,
        end_tracked=False,
        start_mono=None,
    )
    track = SonicMotionExecutor._track_lag
    track(cast("Any", object()), cast("Any", run), 11 / RATE + 0.21)
    assert abs(run.lag_max_s - 0.21) < 1e-9
    track(cast("Any", object()), cast("Any", run), 12 / RATE + 0.5)  # counted once
    assert run.play_ticks == 11 and abs(run.lag_max_s - 0.21) < 1e-9


def test_a_one_window_motion_reports_its_start_error() -> None:
    """Review R8-7: the first and only play window also steps the player to "end"."""
    run = SimpleNamespace(
        mode="session",
        session=SimpleNamespace(phase="play"),
        player=SimpleNamespace(state="end"),
        play_t0=None,
        play_ticks=0,
        lag_s=0.0,
        lag_max_s=0.0,
        end_tracked=False,
        start_mono=10.0,
        start_error_s=None,
    )
    SonicMotionExecutor._track_lag(cast("Any", object()), cast("Any", run), 10.24)
    assert run.start_error_s is not None and abs(run.start_error_s - 0.24) < 1e-9
