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

"""The executor's side of a synchronized run (fleet motion design 6.5-6.7, 6.10-6.11; plan Task 7)
against a fake deploy. The pure slot rules are in test_sonic_motion_sync.py."""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import shutil
import threading
import time
from typing import Any
import uuid

import msgpack  # type: ignore[import-untyped]
import numpy as np
import pytest
import requests

from dimos.core.global_config import GlobalConfig
from dimos.robot.unitree.g1 import sonic_motion_player
from dimos.robot.unitree.g1.sonic_arm_reference import ISAAC_FROM_MOTOR
from dimos.robot.unitree.g1.sonic_event_rules import Approved, check_prepared
from dimos.robot.unitree.g1.sonic_motion_core import load_motion
from dimos.robot.unitree.g1.sonic_motion_player import _ACCEPT_S, SonicMotionExecutor
from dimos.robot.unitree.g1.sonic_test_support import WAIT_S, wait_until
from dimos.robot.unitree.g1.test_sonic_motion_executor import _phase_is
from dimos.robot.unitree.g1.test_sonic_motion_player import (
    FAST,
    WALK,
    FakeDeploy,
    _assert_safe_ending,
    _free_port,
    _go,
    _hold_poses,
    _joint_pos,
    _kind,
    _make_kit,
    _player,
)


@pytest.fixture
def kit(tmp_path: Path) -> Path:
    return _make_kit(tmp_path)


@pytest.fixture
def deploy() -> Iterator[FakeDeploy]:
    d = FakeDeploy()
    yield d
    d.close()


@contextmanager
def _sync_executor(
    kit: Path, deploy: FakeDeploy, **config: Any
) -> Iterator[tuple[SonicMotionExecutor, str]]:
    port = _free_port()
    executor = SonicMotionExecutor(
        kit_dir=kit,
        reference_port=deploy.reference_port,
        feedback_endpoint=deploy.endpoint,
        local_control_port=port,
        **(FAST | config),
    )
    executor.start()
    url = f"http://127.0.0.1:{port}"
    try:
        wait_until(executor._fresh)
        time.sleep(0.2)
        wait_until(lambda: executor._engage().startswith("Engaged"))
        yield executor, url
    finally:
        executor.stop()


def _new_id() -> str:
    return uuid.uuid4().hex


def _prepare_commit(
    executor: SonicMotionExecutor, name: str = "wave", lead: float = 2.0, music: bool = False
) -> tuple[str, float]:
    run_id, start = _new_id(), time.time() + lead
    reply = executor.sync_prepare(run_id, name, music, start)
    assert reply["ok"], reply
    assert executor.sync_commit(run_id)["ok"]
    return run_id, start


def _keep_alive(executor: SonicMotionExecutor, run_id: str, until: Any) -> None:
    """As a fleet whose members all hold: every renewal carries the release."""
    while not until():
        executor.sync_release(run_id)
        time.sleep(0.1)


def _first_play_recv(deploy: FakeDeploy) -> float:
    """Receive time (monotonic) of the first pose window that differs from the hold pose."""
    first = None
    for t, p in deploy.log:
        if _kind(p) != "pose":
            continue
        if first is None:
            first = _joint_pos(p)
            continue
        if not np.array_equal(_joint_pos(p), first):
            return t  # the first play window: the cursor has moved off the start pose
    raise AssertionError("no play windows")


def _last(executor: SonicMotionExecutor) -> dict[str, Any]:
    wait_until(lambda: executor._run is None and executor._pending is None, WAIT_S)
    last = executor.get_motion_status()["last"]
    assert last is not None
    return dict(last)


@pytest.mark.parametrize("has_wav", [False, True])
def test_a_song_approved_without_music_needs_a_kit_without_its_music(
    kit: Path, deploy: FakeDeploy, has_wav: bool
) -> None:
    """The event table's rule against the real player: it reports the music file it has even when
    asked for none, so a silent song passes only when the kit has no such file."""
    if not has_wav:
        (kit / "music" / "wave_x1.wav").unlink()
    with _sync_executor(kit, deploy, hold_s=1.5) as (executor, _):
        run_id = _new_id()
        reply = executor.sync_prepare(run_id, "wave", False, time.time() + 3.0)
        executor.sync_cancel(run_id)
    motion = hashlib.sha256((kit / "motion" / "wave.npz").read_bytes()).hexdigest()
    pairs = {"wave": {r: Approved(motion, None, "wave") for r in ("224", "222")}}
    problems = check_prepared("wave", {"224": reply, "222": reply}, pairs)
    assert [p.split(":")[0] for p in problems] == (["224", "222"] if has_wav else []), problems


def test_prepare_reports_the_play_conditions(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy) as (executor, _):
        run_id = _new_id()
        reply = executor.sync_prepare(run_id, "wave", False, time.time() + 3.0)
        status = executor.get_motion_status()
        executor.sync_cancel(run_id)
    c = reply["conditions"]
    assert (
        c["motion_sha256"] == hashlib.sha256((kit / "motion" / "wave.npz").read_bytes()).hexdigest()
    )
    assert (
        c["music_sha256"]
        == hashlib.sha256((kit / "music" / "wave_x1.wav").read_bytes()).hexdigest()
    )
    assert c["speed"] == 1.0 and c["hold_s"] == FAST["hold_s"] and c["revision"]
    assert c["frames"] > 0 and c["duration_s"] > 0
    assert status["state"] == "prepared" and status["sync"] and status["run_id"] == run_id
    assert not any(_kind(p) == "pose" for _, p in deploy.log)


def test_uncommitted_run_never_reaches_the_deploy(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy) as (executor, _):
        run_id = _new_id()
        assert executor.sync_prepare(run_id, "wave", False, time.time() + 2.0)["ok"]
        last = _last(executor)
        assert executor.get_motion_status()["state"] == "idle"
        assert not executor.sync_commit(run_id)["ok"]  # after the self-cancel: a stale id
    assert last["end_reason"] == "sync_cancelled" and "no commit" in last["text"]
    assert not any(_kind(p) == "pose" for _, p in deploy.log)
    assert sum(_kind(p) == "command" and p[-1] == 0 for _, p in deploy.log) == 0  # no pose mode


def test_first_play_send_is_at_T(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy) as (executor, _):
        run_id, start = _prepare_commit(executor, lead=2.0)
        t_start = time.monotonic() + (start - time.time())
        _keep_alive(executor, run_id, lambda: executor._run is None and executor._pending is None)
        last = executor.get_motion_status()["last"]
        run_error = executor._last
    assert last["end_reason"] == "completed", last
    first = _first_play_recv(deploy)
    assert abs(first - t_start) < 0.010, first - t_start
    poses = [t for t, p in deploy.log if _kind(p) == "pose"]
    gaps = np.diff(poses)
    assert gaps.min() >= 0.012 and gaps.max() <= 0.045, (gaps.min(), gaps.max())
    assert run_error is not None


def test_start_error_is_reported(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy) as (executor, _):
        run_id, _ = _prepare_commit(executor, lead=2.0)
        reading = {}

        def playing() -> bool:
            s = executor.get_motion_status()
            if s["state"] == "play" and s["start_error_s"] is not None:
                reading.update(s)
                return True
            return False

        _keep_alive(executor, run_id, playing)
        executor.stop_run(run_id)
        _keep_alive(executor, run_id, lambda: executor._run is None)
    assert abs(reading["start_error_s"]) < 0.002, reading["start_error_s"]
    assert abs(reading["lag_s"]) < 0.01


def test_wall_clock_step_after_prepare_does_not_move_the_start(
    kit: Path, deploy: FakeDeploy, monkeypatch: pytest.MonkeyPatch
) -> None:
    with _sync_executor(kit, deploy) as (executor, _):
        run_id, start = _prepare_commit(executor, lead=2.0)
        t_start = time.monotonic() + (start - time.time())
        real = time.time
        monkeypatch.setattr(time, "time", lambda: real() + 5.0)  # chrony steps the clock
        _keep_alive(executor, run_id, lambda: executor._run is None and executor._pending is None)
        monkeypatch.setattr(time, "time", real)
    assert abs(_first_play_recv(deploy) - t_start) < 0.010


def test_gate_hashes_the_bytes_it_plays(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy) as (executor, _):
        run_id = _new_id()
        reply = executor.sync_prepare(run_id, "wave", False, time.time() + 3.0)
        motion = kit / "motion" / "wave.npz"
        stat = motion.stat()
        motion.write_bytes(b"replaced after the prepare")
        os.utime(motion, ns=(stat.st_atime_ns, stat.st_mtime_ns))
        played = (executor._pending.private_dir / "motion.npz").read_bytes()  # type: ignore[union-attr]
        executor.sync_cancel(run_id)
    assert hashlib.sha256(played).hexdigest() == reply["conditions"]["motion_sha256"]


def test_music_played_is_the_music_hashed(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy) as (executor, _):
        run_id, _ = _prepare_commit(executor, lead=2.0, music=True)
        conditions = executor._prepared_reply["conditions"]  # type: ignore[index]
        wav = kit / "music" / "wave_x1.wav"
        stat = wav.stat()
        wav.write_bytes(b"RIFX")  # same size, other bytes
        os.utime(wav, ns=(stat.st_atime_ns, stat.st_mtime_ns))
        log = kit / "music.log"
        _keep_alive(executor, run_id, log.exists)
        args = log.read_text().split()
        played = Path(args[2])  # pid, iface, wav, offset, volume
        played_hash = hashlib.sha256(played.read_bytes()).hexdigest()
        executor.stop_run(run_id)
        _keep_alive(executor, run_id, lambda: executor._run is None)
    assert played != wav and played_hash == conditions["music_sha256"]
    assert not played.exists()  # the private copy is gone with the run


def test_cancel_in_hold_goes_to_planner(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy) as (executor, _):
        run_id, _ = _prepare_commit(executor, lead=1.6)
        _keep_alive(executor, run_id, lambda: _phase_is(executor, "hold"))
        executor.sync_cancel(run_id)
        last = _last(executor)
    assert last["end_reason"] == "sync_cancelled", last
    poses = [p for _, p in deploy.log if _kind(p) == "pose"]
    assert poses and all(np.ptp(_joint_pos(p), 0).max() == 0 for p in poses)


def test_cancel_in_play_is_the_ordinary_stop(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy) as (executor, _):
        run_id, _ = _prepare_commit(executor, name="lean", lead=1.6)
        _keep_alive(executor, run_id, lambda: _phase_is(executor, "play"))
        executor.sync_cancel(run_id)
        last = _last(executor)
    assert last["end_reason"] == "sync_cancelled" and "stopped at" in last["text"], last
    _assert_safe_ending(deploy.log)


def test_contact_lost_before_the_start_drops_the_run(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy) as (executor, _):
        _prepare_commit(executor, lead=3.0)  # no keepalives at all
        last = _last(executor)
    assert last["end_reason"] == "fleet_lost", last
    assert not any(_kind(p) == "pose" for _, p in deploy.log)


def test_contact_lost_in_play_ends_with_fleet_lost(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy) as (executor, _):
        run_id, _ = _prepare_commit(executor, name="lean", lead=1.6)
        _keep_alive(executor, run_id, lambda: _phase_is(executor, "play"))
        t_last = time.monotonic()  # the keepalives stop here
        wait_until(lambda: executor.get_motion_status()["leaving"] == "fleet_lost", 2.0)
        entered = time.monotonic() - t_last
        last = _last(executor)
    assert 0.9 <= entered <= 1.2, entered
    assert last["end_reason"] == "fleet_lost", last
    _assert_safe_ending(deploy.log)


def test_pause_at_the_robot_stops_a_sync_run(kit: Path, deploy: FakeDeploy) -> None:
    """p at one robot is its stop: it leaves the dance, and the fleet then stops the others."""
    with _sync_executor(kit, deploy) as (executor, _):
        run_id, _ = _prepare_commit(executor, name="wave", lead=1.6)
        _keep_alive(executor, run_id, lambda: _phase_is(executor, "play"))
        assert "returns to the start pose" in executor.pause_motion()
        last = _last(executor)
    assert last["end_reason"] == "stopped_by_request" and last["confirmed"], last
    _assert_safe_ending(deploy.log)


def test_local_pause_detaches(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy) as (executor, url):
        run_id, _ = _prepare_commit(executor, name="wave", lead=1.6)
        _keep_alive(executor, run_id, lambda: _phase_is(executor, "play"))
        assert requests.post(url + "/pause", timeout=5).json()["text"].startswith("pause requested")
        status = executor.get_motion_status()
        assert status["detached"] and status["leaving"] == "paused"
        assert status["fleet_contact_fresh"] is None
        assert executor.sync_keepalive(run_id)["renewed"] is False
        wait_until(lambda: _phase_is(executor, "paused"))
        time.sleep(1.3)  # past the lease: nothing happens to a detached member
        assert _phase_is(executor, "paused") and executor.get_motion_status()["leaving"] == "paused"
        # A second local pause holds; a fleet's run-scoped stop or cancel does not move it
        # (review R5-2); a person's stop ends it.
        assert requests.post(url + "/pause", timeout=5).json()["text"].startswith("paused at")
        assert "paused at the robot" in executor.stop_run(run_id)["text"]
        assert "paused at the robot" in executor.sync_cancel(run_id)["text"]
        time.sleep(0.3)
        assert _phase_is(executor, "paused") and executor.get_motion_status()["leaving"] == "paused"
        executor.stop_motion()
        last = _last(executor)
    assert last["end_reason"] == "stopped_by_request", last


def test_a_fleet_stop_in_the_same_tick_as_a_local_pause_leaves_it_paused(
    kit: Path, deploy: FakeDeploy
) -> None:
    """Review R6-3: the fleet's stop is recorded before the pause detaches the slot; both are
    applied in one tick. The pause wins: the robot holds its pose."""
    with _sync_executor(kit, deploy) as (executor, url):
        run_id, _ = _prepare_commit(executor, name="wave", lead=1.6)
        _keep_alive(executor, run_id, lambda: _phase_is(executor, "play"))
        with executor._lock:  # the transmit thread waits: both requests meet in its next tick
            run = executor._run
            assert run is not None
            # stop_run's and sync_cancel's lock-free part (their lookup needs _lock)
            fleet = threading.Thread(
                target=executor._fleet_stop, args=(run, "stopped_by_request"), daemon=True
            )
            fleet.start()
            wait_until(lambda: run.fleet_stop is not None)
            pause = threading.Thread(
                target=lambda: requests.post(url + "/pause", timeout=5), daemon=True
            )
            pause.start()
            time.sleep(0.2)
        fleet.join(5)
        pause.join(5)
        wait_until(lambda: _phase_is(executor, "paused"))
        status = executor.get_motion_status()
        assert status["detached"] and status["leaving"] == "paused", status
        executor.stop_motion()
        last = _last(executor)
    assert last["end_reason"] == "stopped_by_request", last


def test_a_lease_expiry_in_the_same_tick_as_a_local_pause_leaves_it_paused(
    kit: Path, deploy: FakeDeploy
) -> None:
    """Review R7-5: the fleet's contact runs out in the tick that takes a local pause."""
    with _sync_executor(kit, deploy) as (executor, url):
        run_id, _ = _prepare_commit(executor, name="wave", lead=1.6)
        _keep_alive(executor, run_id, lambda: _phase_is(executor, "play"))
        slot, real = executor._slot, executor._slot.tick
        armed = threading.Event()

        def expiring(now: float, dt: float) -> Any:
            if armed.is_set():
                armed.clear()
                return "contact_lost"
            return real(now, dt)

        slot.tick = expiring  # type: ignore[method-assign]
        with executor._lock:  # the next tick sees both
            pause = threading.Thread(
                target=lambda: requests.post(url + "/pause", timeout=5), daemon=True
            )
            pause.start()
            time.sleep(0.2)
            armed.set()
        pause.join(5)
        wait_until(lambda: _phase_is(executor, "paused"))
        status = executor.get_motion_status()
        assert status["detached"] and status["leaving"] == "paused", status
        executor.stop_motion()
        last = _last(executor)
    assert last["end_reason"] == "stopped_by_request", last


def test_refused_local_pause_does_not_detach(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy) as (executor, url):
        run_id, _ = _prepare_commit(executor, lead=1.6)
        _keep_alive(executor, run_id, lambda: _phase_is(executor, "hold"))
        assert requests.post(url + "/pause", timeout=5).json()["text"].startswith("Not playing yet")
        status = executor.get_motion_status()
        assert not status["detached"] and status["leaving"] == ""
        _keep_alive(executor, run_id, lambda: executor._run is None)
        assert executor.get_motion_status()["last"]["end_reason"] == "completed"


def test_stale_ids(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy) as (executor, _):
        old, _ = _prepare_commit(executor, lead=1.6)
        executor.sync_cancel(old)
        _last(executor)
        new, _ = _prepare_commit(executor, name="lean", lead=1.6)
        _keep_alive(executor, new, lambda: _phase_is(executor, "play"))
        assert not executor.sync_commit(old)["ok"]
        assert executor.stop_run(old) == {"ok": False, "text": "not current"}
        assert executor.sync_cancel(old)["text"] == "nothing to cancel"
        assert not executor.sync_prepare(old, "wave", False, time.time() + 3)["ok"]
        assert executor.get_motion_status()["leaving"] == "" and _phase_is(executor, "play")
        executor.stop_run(new)
        _keep_alive(executor, new, lambda: executor._run is None)


def test_duplicate_prepare_and_commit_change_nothing(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy) as (executor, _):
        run_id, start = _new_id(), time.time() + 3.0
        first = executor.sync_prepare(run_id, "wave", False, start)
        assert executor.sync_prepare(run_id, "wave", False, start + 5) == first
        c1, c2 = executor.sync_commit(run_id), executor.sync_commit(run_id)
        assert c1 == c2 and c1["ok"]
        other = executor.sync_prepare(_new_id(), "wave", False, start)
        assert not other["ok"] and "busy" in other["text"]
        executor.sync_cancel(run_id)


def test_a_short_heartbeat_lapse_while_committed_drops_the_run(
    kit: Path, deploy: FakeDeploy, mocker: Any
) -> None:
    """Review R5-3: the beats come back before the next check; the lapse still ends the run."""
    mocker.patch(
        "dimos.robot.unitree.g1.sonic_motion_player.subscribe_root_heartbeat",
        return_value=lambda: None,
    )
    stop = threading.Event()
    with _sync_executor(
        kit, deploy, require_root_heartbeat=True, g=GlobalConfig(zenoh_domain="run-1")
    ) as (executor, _):
        seq = [0]

        def beat() -> None:
            seq[0] += 1
            executor._on_heartbeat(seq[0])

        def beats() -> None:
            while not stop.wait(0.05):
                beat()

        beat()
        beater = threading.Thread(target=beats, daemon=True)
        beater.start()
        try:
            run_id, _ = _prepare_commit(executor, lead=3.0)
            watch = executor._heartbeat.watch
            # Under the executor's lock: no tick samples the stale moment (review R6-13).
            with executor._lock:
                with watch._lock:  # the last beat was long ago: the next one is late
                    watch._refreshed_at -= 5.0
                beat()
                assert watch.fresh()
            executor.sync_keepalive(run_id)
            last = _last(executor)
        finally:
            stop.set()
            beater.join(2)
    assert last["end_reason"] == "heartbeat_expired", last
    assert not any(_kind(p) == "pose" for _, p in deploy.log)


def test_module_stop_during_the_install_drops_the_run(kit: Path, deploy: FakeDeploy) -> None:
    """Review R5-10: stop() comes while the transmit thread installs the prepared run (after
    its shutdown check). The run is dropped, not left playing past the shutdown."""
    with _sync_executor(kit, deploy) as (executor, _):
        real = executor._new_session
        stopper: list[threading.Thread] = []

        def stop_now(player: Any) -> Any:
            if not stopper:  # the install's new session (armed after the prepare's)
                stopper.append(threading.Thread(target=executor.stop, daemon=True))
                stopper[0].start()
                wait_until(executor._shutdown.is_set)
            return real(player)

        run_id, _ = _prepare_commit(executor, lead=3.0)
        executor._new_session = stop_now  # type: ignore[method-assign]
        _keep_alive(executor, run_id, lambda: bool(stopper))
        stopper[0].join(WAIT_S)
        assert not stopper[0].is_alive()
        last = executor.get_motion_status()["last"]
    assert last is not None and last["end_reason"] == "shutdown", last
    assert executor._run is None and executor._pending is None
    assert not any(_kind(p) == "pose" for _, p in deploy.log)


@pytest.mark.parametrize("call", ["play", "sync_prepare"])
def test_a_heartbeat_lapse_while_the_motion_loads_refuses_it(
    kit: Path, deploy: FakeDeploy, mocker: Any, call: str
) -> None:
    """Review R6-5: the heartbeat lapses and comes back while the motion loads."""
    mocker.patch(
        "dimos.robot.unitree.g1.sonic_motion_player.subscribe_root_heartbeat",
        return_value=lambda: None,
    )
    stop = threading.Event()
    with _sync_executor(
        kit, deploy, require_root_heartbeat=True, g=GlobalConfig(zenoh_domain="run-1")
    ) as (executor, _):
        seq = [0]

        def beat() -> None:
            seq[0] += 1
            executor._on_heartbeat(seq[0])

        def beats() -> None:
            while not stop.wait(0.05):
                beat()

        beat()
        beater = threading.Thread(target=beats, daemon=True)
        beater.start()
        real = executor._new_run

        def lapse_while_loading(*args: Any) -> Any:
            made = real(*args)
            watch = executor._heartbeat.watch
            with watch._lock:
                watch._refreshed_at -= 5.0
            beat()
            return made

        executor._new_run = lapse_while_loading  # type: ignore[method-assign]
        try:
            if call == "play":
                reply = executor.play("wave", music=False)
            else:
                reply = executor.sync_prepare(_new_id(), "wave", False, time.time() + 3.0)
        finally:
            stop.set()
            beater.join(2)
        assert executor._run is None and executor._pending is None
    assert not reply["ok"] and "root heartbeat lapsed" in reply["text"], reply


def test_module_stop_whose_lock_wait_ran_out_during_the_install_drops_the_run(
    kit: Path, deploy: FakeDeploy
) -> None:
    """Review R6-6, R7-12: stop() comes after the install's first shutdown check, and its
    bounded wait for _lock runs out while the install waits in _walk_end. The install takes
    the run back after it published it: no supervisor starts."""
    with _sync_executor(kit, deploy) as (executor, _):
        real = executor._walk_end
        stopper: list[threading.Thread] = []
        supervised: list[Any] = []
        executor._supervise = lambda run: supervised.append(run)  # type: ignore[method-assign]

        def slow_walk_end() -> None:
            if not stopper:
                stopper.append(threading.Thread(target=executor.stop, daemon=True))
                stopper[0].start()
                wait_until(executor._shutdown.is_set)
                time.sleep(_ACCEPT_S + 0.3)  # stop() gives up on _lock, reads _run as None
            real()

        run_id, _ = _prepare_commit(executor, lead=3.0)
        executor._walk_end = slow_walk_end  # type: ignore[method-assign]
        _keep_alive(executor, run_id, lambda: bool(stopper))
        stopper[0].join(WAIT_S)
        wait_until(lambda: executor._pending is None and executor._run is None, WAIT_S)
        last = executor.get_motion_status()["last"]
    assert not supervised
    assert last is not None and last["end_reason"] == "shutdown", last
    assert not any(_kind(p) == "pose" for _, p in deploy.log)


def test_play_refused_while_a_sync_run_is_prepared(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy) as (executor, _):
        run_id = _new_id()
        executor.sync_prepare(run_id, "wave", False, time.time() + 3.0)
        reply = executor.play("wave", music=False)
        executor.sync_cancel(run_id)
    assert not reply["ok"] and "synchronized run is prepared" in reply["text"]


def test_heartbeat_expiry_while_committed_drops_the_run(
    kit: Path, deploy: FakeDeploy, mocker: Any
) -> None:
    mocker.patch(
        "dimos.robot.unitree.g1.sonic_motion_player.subscribe_root_heartbeat",
        return_value=lambda: None,
    )
    with _sync_executor(
        kit, deploy, require_root_heartbeat=True, g=GlobalConfig(zenoh_domain="run-1")
    ) as (executor, _):
        for seq in range(1, 4):
            executor._on_heartbeat(seq)
        run_id, _ = _prepare_commit(executor, lead=3.0)
        executor.sync_keepalive(run_id)  # the fleet is alive; only the root heartbeat stops
        last = _last(executor)
    assert last["end_reason"] == "heartbeat_expired", last
    assert not any(_kind(p) == "pose" for _, p in deploy.log)


def test_test_switches(kit: Path, deploy: FakeDeploy, tmp_path: Path) -> None:
    switches = tmp_path / "switches.json"
    with _sync_executor(kit, deploy, sync_test_switches=switches) as (executor, _):
        run_id = _new_id()
        executor.sync_prepare(run_id, "wave", False, time.time() + 3.0)
        switches.write_text(json.dumps({"drop_commit": True}))
        with pytest.raises(RuntimeError, match="commit was dropped"):
            executor.sync_commit(run_id)
        switches.write_text(json.dumps({"drop_cancel": True, "clock_offset_s": 0.015}))
        with pytest.raises(RuntimeError, match="cancel was dropped"):
            executor.sync_cancel(run_id)
        assert abs(executor.clock_probe()["wall_s"] - time.time() - 0.015) < 0.005
        switches.write_text("{}")
        executor.sync_cancel(run_id)


def test_end_reason_priority(kit: Path, deploy: FakeDeploy) -> None:
    """The first applied stop names the end; later stops and retries do not; a fault seen later
    (the deploy feedback lost) does, because a fault is named first."""
    with _sync_executor(kit, deploy) as (executor, url):
        run_id, _ = _prepare_commit(executor, name="lean", lead=1.6)
        _keep_alive(executor, run_id, lambda: _phase_is(executor, "play"))
        run = executor._run
        assert run is not None
        executor._request_stop(run, "fleet_lost")
        wait_until(lambda: run.leaving == "fleet_lost", 1.0)
        requests.post(url + "/stop", timeout=5)
        executor.sync_cancel(run_id)
        executor.stop_run(run_id)
        assert _last(executor)["end_reason"] == "fleet_lost"
        run_id, _ = _prepare_commit(executor, name="lean", lead=1.6)
        _keep_alive(executor, run_id, lambda: _phase_is(executor, "play"))
        executor.sync_cancel(run_id)
        deploy.silent.set()  # the feedback is lost during the ending
        assert _last(executor)["end_reason"] == "feedback_lost"


@pytest.mark.parametrize("stage", ["prepared", "committed"])
@pytest.mark.parametrize("how", ["local /stop", "local /freeze", "stop_motion RPC"])
def test_person_stop_drops_a_scheduled_run(
    kit: Path, deploy: FakeDeploy, stage: str, how: str
) -> None:
    """C3 review R1: a stop before the hold time cancels the scheduled start."""
    with _sync_executor(kit, deploy) as (executor, url):
        run_id, start = _new_id(), time.time() + 2.0
        assert executor.sync_prepare(run_id, "wave", False, start)["ok"]
        if stage == "committed":
            assert executor.sync_commit(run_id)["ok"]
            executor.sync_keepalive(run_id)
        assert executor.get_motion_status()["state"] == stage
        if how == "stop_motion RPC":
            reply = executor.stop_motion()
        else:
            reply = requests.post(url + how.split()[1], timeout=5).json()["text"]
        assert "dropped before the start" in reply, reply
        last = executor.get_motion_status()["last"]
        reason = "stopped_by_request" if how == "stop_motion RPC" else "stopped_local"
        assert last["run_id"] == run_id and last["end_reason"] == reason, last
        while time.time() < start + 0.5:  # past T: the fleet keeps renewing; nothing starts
            executor.sync_keepalive(run_id)
            time.sleep(0.1)
        assert executor.get_motion_status()["state"] == "idle"
        assert not executor.sync_commit(run_id)["ok"]
    assert not any(_kind(p) == "pose" for _, p in deploy.log)


def test_unconfirmed_commit_drops_at_the_hold_time(kit: Path, deploy: FakeDeploy) -> None:
    """C3 review R3: committed, then nothing from the fleet (its commit elsewhere failed)."""
    with _sync_executor(kit, deploy) as (executor, _):
        run_id = _new_id()
        assert executor.sync_prepare(run_id, "wave", False, time.time() + 1.6)["ok"]
        assert executor.sync_commit(run_id)["ok"]
        last = _last(executor)
    assert last["end_reason"] in ("sync_cancelled", "fleet_lost"), last
    assert not any(_kind(p) == "pose" for _, p in deploy.log)


def test_scheduled_run_stop_during_a_transmit_stall(kit: Path, deploy: FakeDeploy) -> None:
    """The stop never waits on the executor lock (a stalled transmit thread holds it); the
    drop is applied at the next tick, before any start."""
    with _sync_executor(kit, deploy) as (executor, url):
        run_id, start = _new_id(), time.time() + 3.0
        assert executor.sync_prepare(run_id, "wave", False, start)["ok"]
        assert executor.sync_commit(run_id)["ok"]
        executor.sync_keepalive(run_id)
        with executor._lock:  # what a send stuck inside the transmit tick looks like
            t0 = time.monotonic()
            reply = requests.post(url + "/stop", timeout=10).json()["text"]
            assert time.monotonic() - t0 < 2.0
        assert "recorded but not processed" in reply, reply
        last = _last(executor)
    assert last["run_id"] == run_id and last["end_reason"] == "stopped_local", last
    assert not any(_kind(p) == "pose" for _, p in deploy.log)


def test_stop_at_the_scheduled_to_running_handover(
    kit: Path, deploy: FakeDeploy, mocker: Any
) -> None:
    """C3.1 review R10: a lock-free stop arriving while the hold begins is never lost. A hook
    in the supervisor thread's start (inside the handover, under the executor lock) records
    what a stop would see and fires one from another thread."""
    seen: list[tuple[bool, bool]] = []
    replies: list[str] = []
    real_thread = threading.Thread

    with _sync_executor(kit, deploy) as (executor, url):

        class Hooked(real_thread):  # type: ignore[valid-type, misc]
            def start(self) -> None:
                if self.name.startswith("motion-"):
                    seen.append((executor._pending is not None, executor._run is not None))
                    stopper = real_thread(
                        target=lambda: replies.append(executor._local_stop()), daemon=True
                    )
                    stopper.start()
                    stopper.join(0.05)  # it runs inside the handover (the lock is held here)
                super().start()

        mocker.patch.object(sonic_motion_player.threading, "Thread", Hooked)
        run_id, _ = _prepare_commit(executor, lead=1.6)
        _keep_alive(executor, run_id, lambda: bool(seen))
        last = _last(executor)
    assert seen and any(seen[0]), seen  # never both empty at the handover
    assert last["run_id"] == run_id and last["end_reason"] == "stopped_local", (last, replies)
    assert replies and "No motion is running" not in replies[0], replies


# ---------------------------------------------------------------- start blend and walk (Part B)


def _start_pose(kit: Path) -> np.ndarray:
    return np.asarray(load_motion(kit / "motion" / "wave.npz").joints[0])


def test_the_sync_hold_blends_from_the_joints_at_the_hold_not_at_the_prepare(
    kit: Path, deploy: FakeDeploy
) -> None:
    start = _start_pose(kit)
    deploy.joints = (start + 0.1).tolist()
    with _sync_executor(kit, deploy, hold_s=2.0) as (executor, _):
        wait_until(lambda: executor._body[1] is not None)
        run_id, _t = _prepare_commit(executor, lead=3.2)
        assert executor._pending is not None
        assert executor._pending.session.enter == pytest.approx((1.3, 0.1))
        moved = start - 0.3  # the robot stands otherwise when the hold starts
        deploy.joints = moved.tolist()
        _keep_alive(executor, run_id, lambda: _phase_is(executor, "play"))
        rows = np.array(_hold_poses(deploy)[:95])
        executor.stop_run(run_id)
        last = _last(executor)
    assert np.allclose(rows[0], moved, atol=1e-6)
    assert np.allclose(rows[90], start, atol=1e-6)
    assert abs(last["start_error_s"]) <= 0.020  # the blend does not move T


@pytest.mark.parametrize("fault", ["far", "silent"])
def test_a_robot_that_cannot_blend_at_the_hold_drops_the_run_and_sends_no_pose(
    kit: Path, deploy: FakeDeploy, fault: str
) -> None:
    start = _start_pose(kit)
    deploy.joints = start.tolist()
    with _sync_executor(kit, deploy, hold_s=2.0) as (executor, _):
        wait_until(lambda: executor._body[1] is not None)
        run_id, _t = _prepare_commit(executor, lead=3.2)
        # 1.2 rad away, or no joints any more (the other feedback goes on).
        deploy.joints = (start + 1.2).tolist() if fault == "far" else None
        _keep_alive(executor, run_id, lambda: executor._pending is None)
        last = _last(executor)
        assert executor._run is None and executor._slot.run_id is None  # free for the next run
        time.sleep(0.2)
        assert not [p for _, p in deploy.snapshot() if _kind(p) == "pose"]
        deploy.joints = start.tolist()
        time.sleep(0.2)
        again = executor.sync_prepare(_new_id(), "wave", False, time.time() + 4.0)
    assert last["run_id"] == run_id and last["end_reason"] == "sync_cancelled"
    assert "not ready at the hold time" in last["text"]
    assert again["ok"], again


def test_a_prepare_far_from_the_start_pose_is_refused(kit: Path, deploy: FakeDeploy) -> None:
    deploy.joints = (_start_pose(kit) + 1.2).tolist()
    with _sync_executor(kit, deploy, hold_s=2.0) as (executor, _):
        wait_until(lambda: executor._body[1] is not None)
        reply = executor.sync_prepare(_new_id(), "wave", False, time.time() + 4.0)
        assert not reply["ok"] and "1.20 rad from the start pose" in reply["text"]
        assert executor._pending is None and executor._slot.run_id is None


def test_the_play_conditions_say_whether_the_start_blends(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy, enter_blend=False) as (executor, _):
        reply = executor.sync_prepare(_new_id(), "wave", False, time.time() + 3.0)
    assert reply["conditions"]["enter_blend"] is False


def test_engage_and_disengage_are_refused_while_a_sync_run_is_prepared(
    kit: Path, deploy: FakeDeploy
) -> None:
    """Review PR60-1: the transmit thread may start the run in the tick a disengage is sent."""
    with _sync_executor(kit, deploy) as (executor, _):
        run_id = _new_id()
        assert executor.sync_prepare(run_id, "wave", False, time.time() + 3.0)["ok"]
        commands = len([p for _, p in deploy.snapshot() if _kind(p) == "command"])
        assert "synchronized run is prepared" in executor._disengage()
        assert "synchronized run is prepared" in executor._engage()
        assert len([p for _, p in deploy.snapshot() if _kind(p) == "command"]) == commands
        executor.sync_cancel(run_id)
        assert executor._disengage().startswith("Disengaged")


def test_a_local_stop_while_a_play_loads_starts_nothing(
    kit: Path, deploy: FakeDeploy, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Review PR60-2: the stop found nothing to stop yet; the play must not start after it."""
    with _sync_executor(kit, deploy) as (executor, _):
        loading, go = threading.Event(), threading.Event()
        load = executor._new_run

        def slow_load(*args: Any) -> Any:
            loading.set()
            go.wait(WAIT_S)
            return load(*args)

        monkeypatch.setattr(executor, "_new_run", slow_load)
        reply: list[dict[str, Any]] = []
        thread = threading.Thread(target=lambda: reply.append(executor.play("wave", music=False)))
        thread.start()
        assert loading.wait(WAIT_S)
        assert executor._local_stop() == "No motion is running."
        go.set()
        thread.join(WAIT_S)
        assert not reply[0]["ok"] and "stop came" in reply[0]["text"]
        assert executor._run is None


def test_a_stop_just_before_the_play_is_published_ends_it_at_once(
    kit: Path, deploy: FakeDeploy, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Review PR60-2: a lock-free stop that read _run just before it was set; the recheck after
    publishing ends the run before it moves."""
    with _sync_executor(kit, deploy) as (executor, _):
        started = executor._on_started

        def stop_meanwhile() -> None:
            started()
            assert executor._local_stop() == "No motion is running."  # _run is not set yet

        monkeypatch.setattr(executor, "_on_started", stop_meanwhile)
        assert executor.play("wave", music=False)["ok"]
        wait_until(lambda: executor._run is None, WAIT_S)
        last = executor.get_motion_status()["last"]
        assert last["end_reason"] == "stopped_by_request", last


def test_a_prepare_that_loads_through_the_module_stop_is_refused(
    kit: Path, deploy: FakeDeploy, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Review PR60-10 residual: stop() gave up waiting for the prepare and cleaned up first."""
    monkeypatch.setattr(sonic_motion_player, "_LIFECYCLE_WAIT_S", 0.2)
    with _sync_executor(kit, deploy) as (executor, _):
        loading, go = threading.Event(), threading.Event()
        load = executor._new_run

        def slow_load(*args: Any) -> Any:
            loading.set()
            go.wait(WAIT_S)
            return load(*args)

        monkeypatch.setattr(executor, "_new_run", slow_load)
        reply: list[dict[str, Any]] = []
        thread = threading.Thread(
            target=lambda: reply.append(
                executor.sync_prepare(_new_id(), "wave", False, time.time() + 10.0)
            )
        )
        thread.start()
        assert loading.wait(WAIT_S)
        executor.stop()
        go.set()
        thread.join(WAIT_S)
    assert not reply[0]["ok"] and "shutting down" in reply[0]["text"], reply
    assert executor._pending is None and executor._slot.state == "empty"


def test_a_nonfinite_start_time_is_refused(kit: Path, deploy: FakeDeploy) -> None:
    """Review PR60-11: a NaN start would make a reservation that never expires."""
    with _sync_executor(kit, deploy) as (executor, _):
        for start in (float("nan"), float("inf")):
            reply = executor.sync_prepare(_new_id(), "wave", False, start)
            assert not reply["ok"] and executor._pending is None, reply
        assert executor.sync_prepare(_new_id(), "wave", False, time.time() + 3.0)["ok"]
        executor.sync_cancel(executor._slot.run_id)


def test_module_stop_with_a_prepared_run_removes_its_files(kit: Path, deploy: FakeDeploy) -> None:
    """Review PR60-10: stop() may halt the transmit thread before a tick drops the run."""
    with _sync_executor(kit, deploy) as (executor, _):
        assert executor.sync_prepare(_new_id(), "wave", False, time.time() + 5.0)["ok"]
        private = executor._pending.private_dir
        assert private is not None and private.is_dir()
    assert executor._pending is None and not private.exists()


def test_the_fleet_executor_has_no_walk() -> None:
    assert not hasattr(SonicMotionExecutor, "walk")


@pytest.mark.usefixtures("tool_transport")
def test_walking_and_a_prepared_sync_run_exclude_each_other(kit: Path, deploy: FakeDeploy) -> None:
    deploy.yaws = (0.0, 0.0)
    with _player(kit, deploy, **WALK) as module:
        wait_until(lambda: module._heading_now() is not None)
        assert _go(module, "forward").startswith("Walking forward")
        reply = module.sync_prepare(_new_id(), "wave", False, time.time() + 3.0)
        assert not reply["ok"] and "walking or just walked" in reply["text"]
        time.sleep(0.3 + 1.0 + 0.2)  # the burst and the settle time
        run_id = _new_id()
        assert module.sync_prepare(run_id, "wave", False, time.time() + 3.0)["ok"]
        assert _go(module, "forward").startswith("A synchronized run is prepared")
        module.sync_cancel(run_id)


# ---------------------------------------------------------------- the release (plan Task 6a)


@pytest.mark.parametrize("late", [False, True])
def test_without_the_release_in_time_the_robot_holds_and_goes_back_to_the_planner(
    kit: Path, deploy: FakeDeploy, late: bool
) -> None:
    """The lease is renewed all along, so only the missing release keeps it from playing."""
    with _sync_executor(kit, deploy) as (executor, _):
        run_id, start = _prepare_commit(executor, lead=1.6)
        while executor._run is not None or executor._pending is not None:
            if late and time.time() > start - 0.08:
                executor.sync_release(run_id)
            else:
                executor.sync_keepalive(run_id)
            time.sleep(0.02)
        last = _last(executor)
        status = executor.get_motion_status()
        poses = [_joint_pos(p) for _, p in deploy.snapshot() if _kind(p) == "pose"]
        assert poses and all(np.array_equal(p, poses[0]) for p in poses)  # only the start pose
        assert last["end_reason"] == "not_released" and last["confirmed"], last
        assert last["start_error_s"] is None
        # Ready for the next run, which plays.
        assert status["state"] == "idle" and status["approved"] and not status["released"]
        again, _t = _prepare_commit(executor, lead=1.6)
        _keep_alive(executor, again, lambda: _phase_is(executor, "play"))
        executor.stop_run(again)
        _last(executor)


def test_the_hold_is_ready_once_the_deploy_reports_pose_mode(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy, hold_s=1.0) as (executor, _):
        run_id, _t = _prepare_commit(executor, lead=2.1)
        assert executor.sync_release(run_id)["released"] is False  # before the hold: too early
        seen: list[tuple[str, bool]] = []
        while not seen or seen[-1] != ("hold", True):
            s = executor.sync_keepalive(run_id)
            seen.append((s["state"], s["hold_ready"]))
            time.sleep(0.01)
            assert len(seen) < 400, seen[-1]
        assert ("hold", False) in seen  # holding, but pose mode not confirmed yet
        assert ("committed", True) not in seen
        assert executor.sync_release(run_id)["released"] is True
        _keep_alive(executor, run_id, lambda: _phase_is(executor, "play"))
        assert executor.get_motion_status()["hold_ready"] is False
        executor.stop_run(run_id)
        _last(executor)


def test_pose_mode_lost_after_the_release_leaves_before_the_start(
    kit: Path, deploy: FakeDeploy
) -> None:
    with _sync_executor(kit, deploy, hold_s=1.5) as (executor, _):
        run_id, start = _prepare_commit(executor, lead=2.7)
        _keep_alive(executor, run_id, lambda: executor.get_motion_status()["released"])
        with deploy.lock:
            deploy.active = 1  # the deploy went back to its planner by itself
        _keep_alive(executor, run_id, lambda: executor._run is None)
        left = time.time()
        last = _last(executor)
    assert left < start, left - start
    assert last["end_reason"] == "pose_mode_lost" and last["start_error_s"] is None, last


@pytest.mark.parametrize("flags", [1, 2])
def test_a_stray_planner_flag_does_not_end_a_released_hold(
    kit: Path, deploy: FakeDeploy, flags: int
) -> None:
    with _sync_executor(kit, deploy, hold_s=1.5) as (executor, _):
        run_id, _t = _prepare_commit(executor, lead=2.7)
        _keep_alive(executor, run_id, lambda: executor.get_motion_status()["released"])
        with deploy.lock:
            deploy.burst = flags
        _keep_alive(executor, run_id, lambda: _phase_is(executor, "play"))
        executor.stop_run(run_id)
        assert _last(executor)["end_reason"] == "stopped_by_request"


def test_feedback_lost_after_the_release_leaves_before_the_start(
    kit: Path, deploy: FakeDeploy
) -> None:
    with _sync_executor(kit, deploy, hold_s=2.0) as (executor, _):
        run_id, start = _prepare_commit(executor, lead=3.2)
        _keep_alive(executor, run_id, lambda: executor.get_motion_status()["released"])
        deploy.silent.set()
        _keep_alive(executor, run_id, lambda: executor.get_motion_status()["leaving"] != "")
        left = time.time()
        last = _last(executor)
    assert left < start and last["start_error_s"] is None, last


@pytest.mark.parametrize("hand_pose", ["open", "fist"])
def test_a_dex3_motion_prepares_only_with_fists(
    kit: Path, deploy: FakeDeploy, hand_pose: str
) -> None:
    """The Dex3 rule of play_motion holds for a sync prepare too; hand_pose is reported."""
    shutil.copy(kit / "motion" / "wave.npz", kit / "motion" / "wave_dex3.npz")
    with _sync_executor(kit, deploy, hand_pose=hand_pose) as (executor, _):
        reply = executor.sync_prepare(_new_id(), "wave_dex3", False, time.time() + 3.0)
        if hand_pose == "open":
            assert not reply["ok"] and "closed fists at speed 1.0 only" in reply["text"], reply
            assert executor.get_motion_status()["state"] == "idle"
        else:
            assert reply["ok"] and reply["conditions"]["hand_pose"] == "fist", reply
            executor.sync_cancel(executor._slot.run_id)


# ---------------------------------------------------------------- the play check (Codex 12/18)


class TargetDeploy(FakeDeploy):
    """Also reports body_q_target: row 0 of the last pose window it received (motor order), as
    the real deploy reports the frame it follows. With `frozen` set it keeps the last one: its
    pose input failed while commands and feedback still work. `stray`: the next messages carry
    an unrelated frame. `no_target`: messages without body_q_target."""

    def __init__(self) -> None:
        self.frozen = threading.Event()
        self.no_target = threading.Event()
        self.stray = 0
        self.targets_left: int | None = None  # then only this many more messages carry a target
        self._target: list[float] | None = None
        super().__init__()

    def _publish(self, index: int) -> None:
        with self.lock:
            active = self.active
            poses = [p for _, p in self.log[-5:] if _kind(p) == "pose"]
        if poses and not self.frozen.is_set():
            motor = np.empty(29)
            motor[ISAAC_FROM_MOTOR] = _joint_pos(poses[-1])[0]
            self._target = motor.tolist()
        payload: dict[str, Any] = {"index": index, "planner_reference_active": [active]}
        if self.targets_left is not None and self._target is not None:
            if self.targets_left <= 0:
                self.no_target.set()
            self.targets_left -= 1
        if self._target is not None and not self.no_target.is_set():
            payload["body_q_target"] = self._target
            if self.stray:
                self.stray -= 1
                payload["body_q_target"] = [1.0] * 29
        self._pub.send(b"g1_debug" + msgpack.packb(payload))


@pytest.mark.parametrize("sync", [False, True])
def test_a_deploy_that_follows_the_windows_plays_to_the_end(kit: Path, sync: bool) -> None:
    deploy = TargetDeploy()
    try:
        with _sync_executor(kit, deploy) as (executor, _):
            if sync:
                run_id, _t = _prepare_commit(executor, name="lean", lead=1.6)
                _keep_alive(
                    executor, run_id, lambda: executor._run is None and executor._pending is None
                )
            else:
                assert executor.play("lean", music=False)["ok"]
            last = _last(executor)
        assert last["end_reason"] == "completed", last
    finally:
        deploy.close()


@pytest.mark.parametrize("sync", [False, True])
def test_a_deploy_that_stops_taking_windows_ends_the_play(kit: Path, sync: bool) -> None:
    deploy = TargetDeploy()
    try:
        with _sync_executor(kit, deploy) as (executor, _):
            if sync:
                run_id, _t = _prepare_commit(executor, name="lean", lead=1.6)
                _keep_alive(executor, run_id, lambda: _phase_is(executor, "play"))
            else:
                assert executor.play("lean", music=False)["ok"]
                wait_until(lambda: _phase_is(executor, "play"))
            leaving = lambda: executor.get_motion_status()["leaving"] != ""  # noqa: E731
            t_play = time.monotonic()
            if sync:  # the fleet keeps renewing: only the play check may end this run
                _keep_alive(executor, run_id, lambda: time.monotonic() - t_play > 0.3)
            else:
                time.sleep(0.3)
            deploy.frozen.set()
            t0 = time.monotonic()
            if sync:
                _keep_alive(executor, run_id, lambda: leaving() or time.monotonic() - t0 > 3.0)
            else:
                wait_until(leaving, 3.0)
            left = time.monotonic() - t0
            assert executor.get_motion_status()["leaving"] == "reference_not_followed"
            if sync:
                _keep_alive(executor, run_id, lambda: executor._run is None)
            last = _last(executor)
            status = executor.get_motion_status()
            again = executor.play("lean", music=False)
        # A fault: the deploy's pose input may still be down; the operator engages again first.
        assert not status["approved"] and "the operator must engage again" in again["text"], again
        # The test motion is a sine of 2 s: the frozen frame (0.3 s) comes back at 0.7 s, so it
        # is out of the checked frames (0.5 s back) after about 1.2 s, then 0.2 s of misses.
        assert left < 2.0, left
        assert last["end_reason"] == "reference_not_followed", last
    finally:
        deploy.close()


def test_a_stray_frame_and_a_gap_do_not_end_the_play(kit: Path) -> None:
    """Codex 12/18: misses count by the receive time of new messages, not by transmit ticks."""
    deploy = TargetDeploy()
    try:
        with _sync_executor(kit, deploy) as (executor, _):
            assert executor.play("lean", music=False)["ok"]
            wait_until(lambda: _phase_is(executor, "play"))
            time.sleep(0.3)
            deploy.stray = 1
            wait_until(lambda: deploy.stray == 0)
            deploy.silent.set()  # 0.25 s without feedback: less than the 0.5 s freshness
            time.sleep(0.25)
            deploy.silent.clear()
            last = _last(executor)
        assert last["end_reason"] == "completed", last
    finally:
        deploy.close()


def test_a_deploy_that_stops_reporting_its_frame_ends_the_play(kit: Path) -> None:
    deploy = TargetDeploy()
    try:
        with _sync_executor(kit, deploy) as (executor, _):
            assert executor.play("lean", music=False)["ok"]
            wait_until(lambda: _phase_is(executor, "play"))
            time.sleep(0.3)
            deploy.no_target.set()
            wait_until(lambda: executor.get_motion_status()["leaving"] != "", 2.0)
            last = _last(executor)
        assert last["end_reason"] == "reference_not_followed", last
    finally:
        deploy.close()


def test_one_target_then_none_still_turns_the_check_on(kit: Path) -> None:
    """Codex 12/18: one message with body_q_target, overwritten by targetless ones before a
    transmit tick sees it, still counts as a deploy that reports its frame."""
    deploy = TargetDeploy()
    deploy.targets_left = 1  # one message with the frame, then none
    try:
        with _sync_executor(kit, deploy) as (executor, _):
            assert executor.play("lean", music=False)["ok"]
            last = _last(executor)
        assert last["end_reason"] == "reference_not_followed", last
    finally:
        deploy.close()


def test_a_failed_start_frees_its_ports(kit: Path, deploy: FakeDeploy) -> None:
    """Review R5-11: a bad feedback endpoint fails start after the ports opened; a retry in the
    same worker finds them free."""
    port = _free_port()
    config = dict(kit_dir=kit, reference_port=deploy.reference_port, local_control_port=port)
    bad = SonicMotionExecutor(feedback_endpoint="not-an-endpoint", **(FAST | config))
    with pytest.raises(Exception):
        bad.start()
    # A retry of this instance would start live threads (review R6-10).
    assert not bad._rx_halt.is_set() and not bad._tx_halt.is_set()
    assert bad._ctx is None and bad._pub is None and bad._sub is None
    # Only the base module's loop: the executor's own stop() would close its endpoints too.
    super(SonicMotionExecutor, bad).stop()
    good = SonicMotionExecutor(feedback_endpoint=deploy.endpoint, **(FAST | config))
    good.start()
    try:
        wait_until(good._fresh)
    finally:
        good.stop()
