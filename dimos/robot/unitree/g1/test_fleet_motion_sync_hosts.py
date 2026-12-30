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

"""Two robots on stand-in Hosts with SonicMotionFleet (fleet motion design step P4, plan Task 9):
independent plays, synchronized runs, partial failure, stop propagation and lease faults.
Every fault test records its times; limits are set on fault -> detection -> stop entered only."""

from __future__ import annotations

from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import tempfile
import time
from typing import Any

import numpy as np
import pytest

from dimos.robot.unitree.g1.fleet_test_support import (  # noqa: F401  (fixtures)
    DanceFleet,
    dance_extra,
    dance_fleet,
    dance_overrides,
    dance_robot_ids,
    three_hosts,
)
from dimos.robot.unitree.g1.test_fleet_motion_hosts import _call, _tools
from dimos.robot.unitree.g1.test_sonic_motion_player import _joint_pos, _kind

ROBOTS = ("222", "224")
DROP_FLAG = Path(tempfile.gettempdir()) / f"g1-dance-heartbeat-drop-{os.getpid()}"


def _until(condition: Callable[[], bool], timeout: float, step: float = 0.005) -> float:
    """Wait for `condition`; returns the monotonic time it first held."""
    deadline = time.monotonic() + timeout
    while True:
        if condition():
            return time.monotonic()
        assert time.monotonic() < deadline, "condition not met in time"
        time.sleep(step)


def _state(fleet: DanceFleet, robot: str) -> str:
    return str(fleet.status(robot)["state"])


def _leaving(fleet: DanceFleet, robot: str) -> str:
    return str(fleet.status(robot)["leaving"])


def _last(fleet: DanceFleet, robot: str) -> dict[str, Any]:
    last = fleet.status(robot)["last"]
    assert isinstance(last, dict)
    return last


def _play_all(fleet: DanceFleet, name: str = "wave", music_robot: str = "") -> str:
    _tools(fleet.mcp_url)
    music = name == "wave"  # the test kits have music for wave only
    reply = _call(fleet.mcp_url, "play_motion_all", name=name, music_robot=music_robot, music=music)
    print(f"\nplay_motion_all: {reply}")
    return reply


def _ended(fleet: DanceFleet, robot: str, timeout: float = 60.0) -> dict[str, Any]:
    _until(lambda: _state(fleet, robot) == "idle" and fleet.status(robot)["last"], timeout, 0.05)
    return _last(fleet, robot)


def _run_done(fleet: DanceFleet, timeout: float = 10.0) -> dict[str, Any]:
    """Wait until the fleet module has seen every member's result."""
    _until(lambda: fleet.fleet("fleet_state")["run"]["phase"] == "done", timeout, 0.05)
    run: dict[str, Any] = fleet.fleet("fleet_state")["run"]
    return run


def _pose_moved(fleet: DanceFleet, robot: str) -> bool:
    poses = [p for _, p in fleet.deploys[robot].log if _kind(p) == "pose"]
    return any(not np.array_equal(_joint_pos(p), _joint_pos(poses[0])) for p in poses[1:])


def _no_pose_mode(fleet: DanceFleet, robot: str) -> bool:
    """No pose-mode command (start, planner off) reached the deploy."""
    return not any(_kind(p) == "command" and p[-1] == 0 for _, p in fleet.deploys[robot].log)


def _first_play_recv(fleet: DanceFleet, robot: str) -> float:
    poses = [(t, p) for t, p in fleet.deploys[robot].log if _kind(p) == "pose"]
    hold = _joint_pos(poses[0][1])
    return next(t for t, p in poses if not np.array_equal(_joint_pos(p), hold))


# ---------------------------------------------------------------- independent plays


def test_play_one_leaves_the_other_idle(dance_fleet: DanceFleet) -> None:
    """(a1)"""
    assert "started" in dance_fleet.fleet("play_one", "222", "wave", False)
    assert _ended(dance_fleet, "222")["end_reason"] == "completed"
    assert not any(_kind(p) == "pose" for _, p in dance_fleet.deploys["224"].log)


def test_independent_plays_stop_one_keeps_the_other(dance_fleet: DanceFleet) -> None:
    """(a2)"""
    dance_fleet.fleet("play_one", "222", "lean", False)
    dance_fleet.fleet("play_one", "224", "wave", False)
    _until(lambda: _state(dance_fleet, "222") == "play", 10.0)
    dance_fleet.fleet("stop_one", "222")
    assert _ended(dance_fleet, "222")["end_reason"] == "stopped_by_request"
    assert _ended(dance_fleet, "224")["end_reason"] == "completed"


# ---------------------------------------------------------------- synchronized runs


def test_play_all_both_play_to_the_end(dance_fleet: DanceFleet) -> None:
    """(b) and the start alignment: first play messages at most 10 ms apart."""
    reply = _play_all(dance_fleet, music_robot="224")
    assert "Synchronized run" in reply, reply
    for robot in ROBOTS:
        last = _ended(dance_fleet, robot)
        assert last["end_reason"] == "completed", last
    starts = [_first_play_recv(dance_fleet, r) for r in ROBOTS]
    assert abs(starts[0] - starts[1]) <= 0.010, starts
    music = [
        json.loads(json.dumps(dance_fleet.kits[r].joinpath("music.log").exists())) for r in ROBOTS
    ]
    assert music == [False, True]  # only the music robot started its helper
    assert not _run_done(dance_fleet)["why"]


def test_prepare_failure_moves_no_robot(dance_fleet: DanceFleet) -> None:
    """(c)"""
    dance_fleet.local("224", "/disengage")
    reply = _play_all(dance_fleet)
    assert "Robot 224 is not ready: not engaged" in reply, reply
    time.sleep(1.0)
    assert all(_no_pose_mode(dance_fleet, r) for r in ROBOTS)
    assert all(_state(dance_fleet, r) == "idle" for r in ROBOTS)


def test_dropped_commit_moves_no_robot(dance_fleet: DanceFleet) -> None:
    """(d)"""
    dance_fleet.switch("224", drop_commit=True)
    reply = _play_all(dance_fleet)
    assert "Commit failed on robot 224" in reply, reply
    for robot in ROBOTS:
        assert _ended(dance_fleet, robot, 15.0)["end_reason"] in ("sync_cancelled", "fleet_lost")
    assert all(_no_pose_mode(dance_fleet, r) for r in ROBOTS)


def test_conditions_gate(dance_fleet: DanceFleet) -> None:
    """(g) motion hash, music hash and a missing music file: refused, robot and item named."""
    motion = dance_fleet.kits["224"] / "motion" / "wave.npz"
    original = motion.read_bytes()
    lean = (dance_fleet.kits["224"] / "motion" / "lean.npz").read_bytes()
    motion.write_bytes(lean)
    assert "robot 224: motion_sha256" in _play_all(dance_fleet)
    motion.write_bytes(original)
    wav = dance_fleet.kits["224"] / "music" / "wave_x1.wav"
    wav.write_bytes(b"RIFX")
    assert "robot 224: music_sha256" in _play_all(dance_fleet)
    wav.unlink()
    assert "robot 224: music_sha256" in _play_all(dance_fleet)
    time.sleep(0.5)
    assert all(_no_pose_mode(dance_fleet, r) for r in ROBOTS)


@pytest.mark.parametrize("dance_overrides", [{"224": {"speed": 0.5}}])
def test_speed_differs_is_refused(dance_fleet: DanceFleet) -> None:
    """(g) the same files at another speed are not the same show (no music at 0.5 here)."""
    (dance_fleet.kits["224"] / "music" / "wave_x0.5.wav").write_bytes(b"RIFF")
    reply = _play_all(dance_fleet)
    assert "robot 224: speed" in reply, reply


def test_duplicate_and_stale_commands(dance_fleet: DanceFleet) -> None:
    """(e), (f10): a second run's stop_run with the first run's id changes nothing."""
    _play_all(dance_fleet)
    first = dance_fleet.fleet("fleet_state")["run"]["run_id"]
    for robot in ROBOTS:
        _ended(dance_fleet, robot)
    _run_done(dance_fleet)
    _play_all(dance_fleet, name="lean")
    _until(lambda: all(_state(dance_fleet, r) == "play" for r in ROBOTS), 15.0)
    assert dance_fleet.fleet("fleet_state")["run"]["run_id"] != first
    time.sleep(0.3)
    assert all(_leaving(dance_fleet, r) == "" for r in ROBOTS)
    _call(dance_fleet.mcp_url, "stop_motion_all")
    for robot in ROBOTS:
        assert _ended(dance_fleet, robot)["end_reason"] == "stopped_by_request"


def test_two_play_all_at_once(dance_fleet: DanceFleet) -> None:
    """Review Focus 5: exactly one run starts."""
    _tools(dance_fleet.mcp_url)
    with ThreadPoolExecutor(max_workers=2) as pool:
        replies = list(pool.map(lambda _: _play_all(dance_fleet), range(2)))
    started = [r for r in replies if "Synchronized run" in r]
    refused = [r for r in replies if "already" in r or "being set up" in r]
    assert len(started) == 1 and len(refused) == 1, replies
    for robot in ROBOTS:
        _ended(dance_fleet, robot)


@pytest.mark.parametrize("dance_robot_ids", [("222",)])
def test_one_robot_fleet(dance_fleet: DanceFleet) -> None:
    """Review Focus 3: a sync run of one; the empty slots are never called."""
    assert "Synchronized run" in _play_all(dance_fleet)
    assert _ended(dance_fleet, "222")["end_reason"] == "completed"


# ---------------------------------------------------------------- propagation and faults


def test_local_stop_propagates_within_half_a_second(dance_fleet: DanceFleet) -> None:
    """(f): propagation delay measured apart from the ending time."""
    _play_all(dance_fleet, name="lean")
    _until(lambda: all(_state(dance_fleet, r) == "play" for r in ROBOTS), 15.0)
    t_req = time.monotonic()
    dance_fleet.local("222", "/stop")
    t_applied = _until(lambda: _leaving(dance_fleet, "224") != "", 2.0)
    delay = t_applied - t_req
    ends = {r: _ended(dance_fleet, r) for r in ROBOTS}
    print(f"\nMEASURED propagation_s={delay:.3f}")
    assert delay <= 0.5, delay
    assert ends["222"]["end_reason"] == "stopped_local"
    # sync_cancelled: the fleet's last read of 224 was still its hold (see the next test).
    assert ends["224"]["end_reason"] in ("stopped_by_request", "sync_cancelled")
    assert all(e["confirmed"] for e in ends.values())


def test_local_pause_stops_the_other_and_stays_paused(dance_fleet: DanceFleet) -> None:
    """(f2), (f9): the paused robot is detached; its lease does nothing; Stop all returns it;
    a new run is refused while it is detached."""
    _play_all(dance_fleet, name="wave")
    _until(lambda: all(_state(dance_fleet, r) == "play" for r in ROBOTS), 15.0)
    dance_fleet.local("222", "/pause")
    # The fleet acts on its last read of 224: "play" -> stop_run, "hold" (a read from just
    # before the first play window) -> sync_cancel. Either one stops 224 at once.
    assert _ended(dance_fleet, "224")["end_reason"] in ("stopped_by_request", "sync_cancelled")
    _until(lambda: _state(dance_fleet, "222") == "paused", 5.0)
    time.sleep(1.3)  # past the lease
    status = dance_fleet.status("222")
    assert status["state"] == "paused" and status["detached"], status
    refused = _play_all(dance_fleet)
    assert "Robot 222 is not ready: not idle (paused)" in refused, refused
    _call(dance_fleet.mcp_url, "stop_motion_all")
    assert _ended(dance_fleet, "222")["end_reason"] == "stopped_by_request"


def test_blocked_polls_one_member(dance_fleet: DanceFleet) -> None:
    """(f3): requests to 222 stop arriving. Detection, the others' stop and 222's own stop."""
    _play_all(dance_fleet, name="lean")
    _until(lambda: all(_state(dance_fleet, r) == "play" for r in ROBOTS), 15.0)
    t_fault = time.monotonic()
    dance_fleet.switch("222", drop_requests=True)
    t_224 = _until(lambda: _leaving(dance_fleet, "224") != "", 3.0)
    t_222 = _until(lambda: _leaving(dance_fleet, "222") == "fleet_lost", 3.0)
    ends = {r: _ended(dance_fleet, r) for r in ROBOTS}
    print(f"\nMEASURED other_stop_s={t_224 - t_fault:.3f} own_stop_s={t_222 - t_fault:.3f}")
    assert t_224 - t_fault <= 1.2 and t_222 - t_fault <= 1.2
    assert ends["222"]["end_reason"] == "fleet_lost"


def test_one_way_fault(dance_fleet: DanceFleet) -> None:
    """(f6): requests arrive (the lease is renewed) but answers are lost."""
    _play_all(dance_fleet, name="lean")
    _until(lambda: all(_state(dance_fleet, r) == "play" for r in ROBOTS), 15.0)
    t_fault = time.monotonic()
    dance_fleet.switch("222", drop_answers=True)
    t_224 = _until(lambda: _leaving(dance_fleet, "224") != "", 3.0)
    t_222 = _until(lambda: _leaving(dance_fleet, "222") != "", 4.0)
    ends = {r: _ended(dance_fleet, r) for r in ROBOTS}
    print(f"\nMEASURED other_stop_s={t_224 - t_fault:.3f} own_stop_s={t_222 - t_fault:.3f}")
    assert t_224 - t_fault <= 1.2 and t_222 - t_fault <= 2.0
    # The stop_run request arrives (only its answer is lost), or the withheld lease runs out.
    assert ends["222"]["end_reason"] in ("stopped_by_request", "fleet_lost")


def test_stop_run_fails_but_polls_work(dance_fleet: DanceFleet) -> None:
    """(f7): the withheld lease is the second stop channel."""
    dance_fleet.switch("222", fail_stop_run=True)
    _play_all(dance_fleet, name="lean")
    _until(lambda: all(_state(dance_fleet, r) == "play" for r in ROBOTS), 15.0)
    dance_fleet.local("224", "/stop")
    assert _ended(dance_fleet, "222")["end_reason"] == "fleet_lost"


def test_two_lost_polls_do_not_end_a_run(dance_fleet: DanceFleet) -> None:
    """(f8): 0.3 s of dropped requests: neither the link nor the lease runs out."""
    _play_all(dance_fleet, name="lean")
    _until(lambda: all(_state(dance_fleet, r) == "play" for r in ROBOTS), 15.0)
    dance_fleet.switch("222", drop_requests=True)
    time.sleep(0.3)
    dance_fleet.switch("222")
    time.sleep(1.2)
    assert all(_leaving(dance_fleet, r) == "" for r in ROBOTS)
    assert dance_fleet.fleet("fleet_state")["run"]["phase"] == "active"
    _call(dance_fleet.mcp_url, "stop_motion_all")
    for robot in ROBOTS:
        _ended(dance_fleet, robot)


def test_fleet_stop_reaches_both_at_once(dance_fleet: DanceFleet) -> None:
    """A person's stop for one sync member stops the run (design 6.10)."""
    _play_all(dance_fleet, name="lean")
    _until(lambda: all(_state(dance_fleet, r) == "play" for r in ROBOTS), 15.0)
    t0 = time.monotonic()
    assert "synchronized run" in dance_fleet.fleet("stop_one", "224")
    t_222 = _until(lambda: _leaving(dance_fleet, "222") != "", 2.0)
    assert t_222 - t0 <= 0.5
    for robot in ROBOTS:
        assert _ended(dance_fleet, robot)["end_reason"] == "stopped_by_request"


def test_lost_cancel_is_covered_by_the_lease(dance_fleet: DanceFleet) -> None:
    """(h): 224's commit fails and 222's cancel never arrives. The fleet withholds 222's lease,
    so 222 drops the run before its hold: no robot reaches pose mode."""
    dance_fleet.switch("224", drop_commit=True)
    dance_fleet.switch("222", drop_cancel=True)
    reply = _play_all(dance_fleet)
    assert "Commit failed on robot 224" in reply
    assert _ended(dance_fleet, "222", 15.0)["end_reason"] == "fleet_lost"
    assert _ended(dance_fleet, "224", 15.0)["end_reason"] in ("sync_cancelled", "fleet_lost")
    assert all(_no_pose_mode(dance_fleet, r) for r in ROBOTS)


def test_workstation_fragment_loss_while_committed(dance_fleet: DanceFleet) -> None:
    """The workstation's fragment (fleet module, skills, MCP) stops after the commit; the root
    heartbeat goes on. No keepalive comes, so both robots drop the run before the hold."""
    _play_all(dance_fleet)
    dance_fleet.hosts.daemons["workstation"].stop("fleet-dance-1")
    for robot in ROBOTS:
        last = _ended(dance_fleet, robot, 15.0)
        assert last["end_reason"] == "fleet_lost", last
    assert all(_no_pose_mode(dance_fleet, r) for r in ROBOTS)


@pytest.mark.parametrize("dance_overrides", [{"222": {"heartbeat_drop_flag": str(DROP_FLAG)}}])
def test_root_heartbeat_expiry_while_committed(dance_fleet: DanceFleet) -> None:
    """222 stops hearing the root after the commit (sim drop flag); the fleet goes on. 222
    drops the run with heartbeat_expired; the fleet cancels 224; nobody reaches pose mode."""
    try:
        assert "Synchronized run" in _play_all(dance_fleet)
        DROP_FLAG.touch()
        last = _ended(dance_fleet, "222", 15.0)
        assert last["end_reason"] == "heartbeat_expired", last
        other = _ended(dance_fleet, "224", 15.0)
        assert other["end_reason"] in ("sync_cancelled", "fleet_lost"), other
        assert all(_no_pose_mode(dance_fleet, r) for r in ROBOTS)
    finally:
        DROP_FLAG.unlink(missing_ok=True)


def test_local_stop_while_committed_cancels_both(dance_fleet: DanceFleet) -> None:
    """C3 review R1: the person at 222 stops before the start time; 224 is cancelled too."""
    _play_all(dance_fleet)
    _until(lambda: _state(dance_fleet, "222") == "committed", 5.0)
    assert "dropped before the start" in dance_fleet.local("222", "/stop")
    assert _ended(dance_fleet, "222", 10.0)["end_reason"] == "stopped_local"
    assert _ended(dance_fleet, "224", 10.0)["end_reason"] == "sync_cancelled"
    time.sleep(6.0)  # past the start time
    assert all(_state(dance_fleet, r) == "idle" for r in ROBOTS)
    assert all(_no_pose_mode(dance_fleet, r) for r in ROBOTS)
    assert "robot 222: stopped_local" in _run_done(dance_fleet)["why"]


def test_mcp_stop_of_one_member_stops_both_at_once(dance_fleet: DanceFleet) -> None:
    """C3 review R6: the per-robot MCP stop goes through the fleet, no poll in between."""
    _play_all(dance_fleet, name="lean")
    _until(lambda: all(_state(dance_fleet, r) == "play" for r in ROBOTS), 15.0)
    t0 = time.monotonic()
    reply = _call(dance_fleet.mcp_url, "g1_222__stop_motion")
    assert "all its robots stop" in reply, reply
    assert time.monotonic() - t0 <= 1.0
    for robot in ROBOTS:  # both stops were applied before the reply (each answer says so)
        assert f"robot {robot}: stopping at" in reply
        assert _ended(dance_fleet, robot)["end_reason"] == "stopped_by_request"
