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

"""SonicMotionFleet against fake executors behind fake RPC proxies (C3.1 review R2, R4, R8):
a stop inside each setup step, a coordinator that fails or hangs, results that never come.
The hosted runs are in test_fleet_motion_sync_hosts.py."""

from __future__ import annotations

from collections.abc import Callable, Iterator
from concurrent.futures import Future, ThreadPoolExecutor
import threading
import time
from types import SimpleNamespace
from typing import Any, cast

import pytest

from dimos.robot.unitree.g1.sonic_motion_fleet import SonicMotionFleet
from dimos.robot.unitree.g1.sonic_motion_fleet_core import DriftWatch
from dimos.robot.unitree.g1.sonic_test_support import wait_until

ROBOTS = ("222", "224")
SETUP_THREAD = "play-all"


class FakeExecutor:
    """The executor RPCs the fleet calls, with a status it changes like the real one."""

    def __init__(self, robot: str) -> None:
        self.robot = robot
        self.lock = threading.Lock()
        self.calls: list[tuple[float, str, tuple[Any, ...]]] = []
        self.gates: dict[str, threading.Event] = {}  # method -> held until set
        self.down = False
        self.holds = True  # reaches its start pose; False: stays committed
        self.takes_release = True
        self.hold_s = 2.0
        self.hand_pose: str | None = "open"
        self.play_check = True  # False: the player of eed33a108d (release, no play check)
        self.new = True  # False: an older player that needs no release
        self.stops = 0  # the operator stops at this robot (its status and prepare say it)
        self.status: dict[str, Any] = {
            "state": "idle",
            "run_id": None,
            "leaving": "",
            "detached": False,
            "last": None,
            "lag_s": 0.0,
            "lag_max_s": 0.0,
            "start_error_s": None,
            "engaged": True,
            "approved": True,
            "feedback_fresh": True,
            "planner_active": True,
            "heartbeat_fresh": True,
        }

    def handle(self, method: str, args: tuple[Any, ...]) -> Any:
        if self.down:
            raise TimeoutError("down")
        with self.lock:
            self.calls.append((time.monotonic(), method, args))
        gate = self.gates.get(method)
        held = (
            method in ("sync_prepare", "sync_commit")
            or threading.current_thread().name == SETUP_THREAD
        )
        if gate is not None and held:
            gate.wait(10.0)
        with self.lock:
            s = self.status
            if method in ("sync_keepalive", "sync_release") and s["run_id"] == args[0]:
                if s["state"] == "committed" and self.holds:
                    s.update(state="hold", hold_ready=True)
                elif method == "sync_release" and s["state"] == "hold" and self.takes_release:
                    s.update(released=True)
            if method in ("get_motion_status", "sync_keepalive", "sync_release"):
                return dict(s, stops=self.stops)
            if method == "clock_probe":
                return {"wall_s": time.time(), "mono_s": time.monotonic()}
            if method == "sync_prepare":
                s.update(state="prepared", run_id=args[0], hold_ready=False, released=False)
                return {
                    "ok": True,
                    "text": "prepared",
                    "needs_release": self.new,
                    "play_check": self.new and self.play_check,
                    "stops": self.stops,
                    "conditions": {
                        "speed": 1.0,
                        "hold_s": self.hold_s,
                        "hand_pose": self.hand_pose,
                    },
                }
            if method == "sync_commit":
                ok = s["run_id"] == args[0]
                if ok:
                    s["state"] = "committed"
                return {"ok": ok, "text": "committed" if ok else "not prepared"}
            if method in ("sync_cancel", "stop_run", "stop_motion"):
                if s["run_id"] is not None:
                    s["last"] = {"run_id": s["run_id"], "end_reason": "stopped_by_request"}
                s.update(state="idle", run_id=None, hold_ready=False, released=False)
                return "stopped" if method == "stop_motion" else {"ok": True, "text": "stopped"}
            raise AssertionError(method)

    def methods(self) -> list[str]:
        with self.lock:
            return [m for _, m, _ in self.calls]


class FakeProxy:
    def __init__(self, executor: FakeExecutor) -> None:
        self.remote_name = f"g1_{executor.robot}/sonicmotionexecutor"
        self.rpc = self
        self._executor = executor

    def call_sync(
        self, name: str, arguments: Any, rpc_timeout: float
    ) -> tuple[Any, Callable[[], None]]:
        return self._executor.handle(name.rsplit("/", 1)[1], tuple(arguments[0])), lambda: None


@pytest.fixture
def fakes() -> dict[str, FakeExecutor]:
    return {robot: FakeExecutor(robot) for robot in ROBOTS}


@pytest.fixture
def fleet(fakes: dict[str, FakeExecutor]) -> Iterator[SonicMotionFleet]:
    module = SonicMotionFleet(
        robot_ids=list(ROBOTS), lead_s=3.0, result_wait_s=0.3, lost_give_up_s=0.6
    )
    for slot, robot in enumerate(ROBOTS):
        setattr(module, f"_executor_{slot}", FakeProxy(fakes[robot]))
    module.start()
    # A run needs every robot's polled stop count (review PR60-3).
    wait_until(lambda: all(r.status is not None for r in module._robots.values()), 5.0)
    yield module
    module.stop()


def _play_all_in_thread(fleet: SonicMotionFleet) -> Future[str]:
    pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix=SETUP_THREAD)
    future = pool.submit(lambda: _named(fleet.play_motion_all, "wave", "", False))
    pool.shutdown(wait=False)
    return future


def _named(call: Callable[..., str], *args: Any) -> str:
    threading.current_thread().name = SETUP_THREAD
    return call(*args)


def _phase(fleet: SonicMotionFleet) -> str:
    return str(fleet.fleet_state()["run"]["phase"])


@pytest.mark.parametrize("step", ["get_motion_status", "clock_probe", "sync_prepare"])
def test_stop_all_during_setup_starts_nothing(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor], step: str
) -> None:
    gate = threading.Event()
    fakes["224"].gates[step] = gate
    reply = _play_all_in_thread(fleet)
    wait_until(lambda: step in fakes["224"].methods(), 5.0)
    stop_reply = fleet.stop_motion_all()
    gate.set()
    assert reply.result(10.0) == "Stopped during the setup; nothing started."
    assert "robot 222" in stop_reply and "robot 224" in stop_reply
    for fake in fakes.values():
        assert "sync_commit" not in fake.methods()
        assert "sync_keepalive" not in fake.methods()
    if step == "sync_prepare":
        wait_until(lambda: all(f.status["state"] == "idle" for f in fakes.values()), 5.0)
    wait_until(lambda: _phase(fleet) == "done", 5.0)
    assert not fleet.fleet_state()["run"]["alarm"]


def test_stop_all_during_commit_sends_no_keepalive(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor]
) -> None:
    gate = threading.Event()
    fakes["224"].gates["sync_commit"] = gate
    reply = _play_all_in_thread(fleet)
    wait_until(lambda: "sync_commit" in fakes["224"].methods(), 5.0)
    fleet.stop_motion_all()
    gate.set()
    assert reply.result(10.0) == "Stopped during the setup; nothing started."
    time.sleep(0.5)
    for fake in fakes.values():
        assert "sync_keepalive" not in fake.methods()
        assert fake.status["state"] == "idle"


def test_no_keepalive_until_every_commit_answered(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor]
) -> None:
    """R3: 222 committed at once, 224's commit answer is late; 222 gets no keepalive meanwhile."""
    gate = threading.Event()
    fakes["224"].gates["sync_commit"] = gate
    reply = _play_all_in_thread(fleet)
    wait_until(lambda: fakes["222"].status["state"] == "committed", 5.0)
    time.sleep(0.5)
    assert "sync_keepalive" not in fakes["222"].methods()
    gate.set()
    assert "starts in" in reply.result(10.0)
    wait_until(lambda: "sync_keepalive" in fakes["222"].methods(), 2.0)
    fleet.stop_motion_all()


def test_stop_all_reaches_a_robot_whose_cached_status_is_idle(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor]
) -> None:
    """A play that started after the last poll: Stop All asks every robot, not the cache."""
    with fleet._lock:
        for robot in fleet._robots.values():
            robot.status = dict(fakes[robot.id].status)  # idle
    fakes["224"].status.update(state="play", run_id="solo")
    reply = fleet.stop_motion_all()
    assert "robot 224: stopped" in reply
    assert fakes["224"].status["last"]["run_id"] == "solo"


@pytest.mark.parametrize("failure", ["raises", "hangs"])
def test_coordinator_failure_stops_the_keepalives(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor], failure: str
) -> None:
    """R4: the coordinator fails or hangs; the poll threads stop renewing within 0.3 s."""
    assert "starts in" in fleet.play_motion_all("wave", "", False)
    wait_until(lambda: "sync_keepalive" in fakes["222"].methods(), 2.0)
    hang = threading.Event()

    def broken(now: float) -> None:
        if failure == "hangs":
            hang.wait(10.0)
        raise RuntimeError("coordinator broken")

    fleet._coordinate_once = broken  # type: ignore[method-assign]
    t_fail = time.monotonic()
    time.sleep(1.0)
    hang.set()
    for fake in fakes.values():
        renewals = [t for t, m, _ in fake.calls if m in ("sync_keepalive", "sync_release")]
        assert renewals and renewals[-1] - t_fail <= 0.45, renewals[-1] - t_fail


def test_member_restarted_without_its_result_ends_the_run(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor]
) -> None:
    """R8: 224's executor restarts (idle, no last); the run still ends, result unknown."""
    assert "starts in" in fleet.play_motion_all("wave", "", False)
    with fakes["224"].lock:
        fakes["224"].status.update(state="idle", run_id=None, last=None)
    wait_until(lambda: _phase(fleet) == "done", 5.0)
    run = fleet.fleet_state()["run"]
    assert "224" in run["why"] and "result unknown" in run["alarm"]


def test_unreachable_member_is_given_up(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor]
) -> None:
    """R8: 224 stops answering for good; the run ends after link_lost_s + lost_give_up_s."""
    assert "starts in" in fleet.play_motion_all("wave", "", False)
    fakes["224"].down = True
    t0 = time.monotonic()
    wait_until(lambda: _phase(fleet) == "done", 5.0)
    assert time.monotonic() - t0 >= 0.6
    run = fleet.fleet_state()["run"]
    assert "link lost" in run["alarm"]
    assert fakes["222"].status["state"] == "idle"  # the other member was stopped


def test_new_run_after_the_old_one_was_given_up(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor]
) -> None:
    assert "starts in" in fleet.play_motion_all("wave", "", False)
    with fakes["224"].lock:
        fakes["224"].status.update(state="idle", run_id=None, last=None)
    wait_until(lambda: _phase(fleet) == "done", 5.0)
    wait_until(lambda: all(f.status["state"] == "idle" for f in fakes.values()), 5.0)
    assert "starts in" in fleet.play_motion_all("wave", "", False)
    fleet.stop_motion_all()


def test_setup_exception_after_a_partial_prepare_leaves_no_busy_run(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor]
) -> None:
    """C3.1 review R11: 222 prepared, 224's reply breaks the setup (no conditions)."""
    real = fakes["224"].handle

    def broken(method: str, args: tuple[Any, ...]) -> Any:
        reply = real(method, args)
        if method == "sync_prepare":
            reply = {**reply, "conditions": None}  # conditions_differ raises on this
        return reply

    fakes["224"].handle = broken  # type: ignore[method-assign]
    reply = fleet.play_motion_all("wave", "", False)
    assert reply.startswith("Setup failed ("), reply
    assert _phase(fleet) == "done"
    for fake in fakes.values():
        assert "sync_cancel" in fake.methods() and "sync_commit" not in fake.methods()
        assert fake.status["state"] == "idle"
    fakes["224"].handle = real  # type: ignore[method-assign]
    assert "starts in" in fleet.play_motion_all("wave", "", False)
    fleet.stop_motion_all()


def test_setup_exception_while_committing_is_cancelled(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor], mocker: Any
) -> None:
    """An exception after the commits went out: the run is cancelled, not left busy."""
    calls = {"n": 0}
    real_all = SonicMotionFleet._all

    def all_then_fail(self: SonicMotionFleet, robots: list[str], call: Any) -> dict[str, Any]:
        calls["n"] += 1
        out = real_all(self, robots, call)
        if calls["n"] == 2:  # the commits were sent; then the setup breaks
            raise RuntimeError("boom")
        return out

    mocker.patch.object(SonicMotionFleet, "_all", all_then_fail)
    reply = fleet.play_motion_all("wave", "", False)
    assert reply.startswith("Setup failed (RuntimeError: boom)"), reply
    for fake in fakes.values():
        assert "sync_keepalive" not in fake.methods()
    wait_until(lambda: _phase(fleet) == "done", 5.0)
    wait_until(lambda: all(f.status["state"] == "idle" for f in fakes.values()), 5.0)


def test_the_release_goes_out_only_when_every_member_holds(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor]
) -> None:
    fakes["224"].holds = False
    assert "starts in" in fleet.play_motion_all("wave", "", False)
    wait_until(lambda: fakes["222"].status["state"] == "hold", 2.0)
    time.sleep(0.5)
    assert all("sync_release" not in f.methods() for f in fakes.values())
    fakes["224"].holds = True
    wait_until(lambda: all(f.status["released"] for f in fakes.values()), 2.0)
    time.sleep(2.5)  # past T
    assert _phase(fleet) == "active"
    fleet.stop_motion_all()


@pytest.mark.parametrize("fault", ["never holds", "release not taken"])
def test_all_stop_before_the_start_when_one_member_is_not_released(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor], fault: str
) -> None:
    if fault == "never holds":
        fakes["224"].holds = False
    else:
        fakes["224"].takes_release = False
    t0 = time.monotonic()
    assert "starts in" in fleet.play_motion_all("wave", "", False)
    wait_until(lambda: all(f.status["state"] == "idle" for f in fakes.values()), 4.0)
    assert time.monotonic() - t0 < 3.0  # lead_s: before T
    wait_until(lambda: _phase(fleet) == "done", 2.0)
    assert "not released in time: robot" in fleet.fleet_state()["run"]["why"]
    assert "224" in fleet.fleet_state()["run"]["why"]


def test_a_local_stop_before_the_prepare_starts_nothing(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor]
) -> None:
    """Review PR60-3: the robot had nothing to stop yet; its count says the operator stopped."""
    gate = threading.Event()
    fakes["224"].gates["clock_probe"] = gate
    reply = _play_all_in_thread(fleet)
    wait_until(lambda: "clock_probe" in fakes["224"].methods(), 5.0)
    fakes["224"].stops += 1  # the local stop key at 224
    gate.set()
    assert "Robot 224 was stopped locally" in reply.result(10.0)
    for fake in fakes.values():
        assert not {"sync_commit", "sync_keepalive"} & set(fake.methods())


def test_a_local_stop_while_another_robot_is_read_starts_nothing(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor]
) -> None:
    """Review PR60-3 residual: 224 is stopped before its own readiness read; the count polled at
    the request is the reference, not that read."""
    gate = threading.Event()
    fakes["222"].gates["get_motion_status"] = gate
    reply = _play_all_in_thread(fleet)
    wait_until(lambda: fleet._run is not None, 5.0)  # registered: the reference is taken
    fakes["224"].stops += 1  # the local stop key at 224, before 224 is read
    gate.set()
    assert "Robot 224 was stopped locally" in reply.result(10.0)
    for fake in fakes.values():
        assert not {"sync_prepare", "sync_commit"} & set(fake.methods())


@pytest.mark.parametrize("cached", ["missing", "stale"])
def test_no_run_starts_without_a_fresh_polled_stop_count(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor], cached: str
) -> None:
    """Review PR60-3 residual: with no reference, a stop while another robot is read would be
    taken as the reference itself."""
    fakes["224"].down = True  # its polls fail from now: the cached status stays as set here
    time.sleep(0.3)  # a poll in flight has ended
    with fleet._lock:
        robot = fleet._robots["224"]
        robot.status_t = -1e9  # stale
        if cached == "missing":
            robot.status = None
    reply = fleet.play_motion_all("wave", "", False)
    assert "Robot 224 has no fresh status" in reply, reply
    assert fleet._run is None
    for fake in fakes.values():
        assert not {"sync_prepare", "sync_commit"} & set(fake.methods())


def test_a_player_without_the_release_is_refused_before_the_commit(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor]
) -> None:
    fakes["222"].new = False
    reply = fleet.play_motion_all("wave", "", False)
    assert "Robot 222 runs an older player without the release or the play check" in reply, reply
    for fake in fakes.values():
        assert not {"sync_commit", "sync_keepalive"} & set(fake.methods())


def test_a_released_member_that_lost_its_pose_mode_stops_all_before_the_start(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor]
) -> None:
    t0 = time.monotonic()
    assert "starts in" in fleet.play_motion_all("wave", "", False)
    wait_until(lambda: all(f.status["released"] for f in fakes.values()), 2.0)
    with fakes["224"].lock:
        fakes["224"].status["leaving"] = "pose_mode_lost"  # still says released=True
    wait_until(lambda: all(f.status["state"] == "idle" for f in fakes.values()), 4.0)
    assert time.monotonic() - t0 < 3.0  # before T
    assert fleet.fleet_state()["run"]["why"] == "robot 224: pose_mode_lost"


def test_a_member_that_dies_after_its_release_stops_the_other_before_the_start(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor]
) -> None:
    """224 goes silent at T-0.7 s: its link counts as lost only after T (0.8 s)."""
    assert "starts in" in fleet.play_motion_all("wave", "", False)
    run = fleet._run
    assert run is not None and run.start_mono is not None
    wait_until(lambda: len(run.released_t) == 2, 2.5)
    time.sleep(max(0.0, run.start_mono - 0.7 - time.monotonic()))
    fakes["224"].down = True
    wait_until(lambda: fakes["222"].status["state"] == "idle", 2.0)
    assert time.monotonic() < run.start_mono
    assert run.why == "not released in time: robot 224"


@pytest.mark.parametrize("step", [-0.5, 0.5])
def test_a_clock_step_during_the_prepare_does_not_move_the_release_limit(
    fleet: SonicMotionFleet,
    fakes: dict[str, FakeExecutor],
    monkeypatch: pytest.MonkeyPatch,
    step: float,
) -> None:
    gate = threading.Event()
    fakes["224"].gates["sync_prepare"] = gate
    t0 = time.monotonic()
    reply = _play_all_in_thread(fleet)
    wait_until(lambda: "sync_prepare" in fakes["224"].methods(), 5.0)
    t1 = time.monotonic()
    real = time.time
    monkeypatch.setattr(time, "time", lambda: real() + step)
    gate.set()
    assert "starts in" in reply.result(10.0)
    run = fleet._run
    assert run is not None and run.start_mono is not None
    assert t0 + 3.0 - 0.05 <= run.start_mono <= t1 + 3.0  # lead_s from before the step
    fleet.stop_motion_all()


@pytest.mark.parametrize("resumes_s", [-0.1, 0.05])
def test_a_release_answer_after_the_limit_does_not_count_when_the_coordinator_is_late(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor], resumes_s: float
) -> None:
    """The coordinator pauses from T-0.4 s until resumes_s after T (also over the whole check);
    224's answer arrives at about T-0.2 s."""
    fakes["224"].takes_release = False
    judge = fleet._coordinate_once
    paused: list[float] = []

    def late(now: float) -> None:
        run = fleet._run
        if run is not None and run.start_mono is not None and not paused:
            if run.start_mono - 0.4 < now:
                paused.append(now)
                time.sleep(max(0.0, run.start_mono - 0.28 - time.monotonic()))
                fakes["224"].takes_release = True
                time.sleep(max(0.0, run.start_mono + resumes_s - time.monotonic()))
                now = time.monotonic()
        judge(now)

    fleet._coordinate_once = late  # type: ignore[method-assign]
    assert "starts in" in fleet.play_motion_all("wave", "", False)
    run = fleet._run
    assert run is not None and run.start_mono is not None
    wait_until(lambda: run.phase != "active", 4.0)
    assert run.released_t["224"] > run.start_mono - 0.3  # it did arrive, but too late
    assert run.why == "not released in time: robot 224"


def test_a_hold_too_short_for_the_release_is_refused(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor]
) -> None:
    for fake in fakes.values():
        fake.hold_s = 1.0
    assert "too short for the release" in fleet.play_motion_all("wave", "", False)
    assert all("sync_commit" not in f.methods() for f in fakes.values())


@pytest.mark.parametrize("hand_pose", [None, "open"])
def test_a_dex3_motion_is_refused_before_the_commit_without_fists(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor], hand_pose: str | None
) -> None:
    """A member that does not report fists (an older player has no hand_pose) is refused."""
    fakes["222"].hand_pose = hand_pose
    reply = fleet.play_motion_all("wave_dex3", "", False)
    assert "wave_dex3 plays only with closed fists" in reply, reply
    assert all("sync_commit" not in f.methods() for f in fakes.values())
    fakes["222"].hand_pose = "fist"
    fakes["224"].hand_pose = "fist"
    assert "starts in" in fleet.play_motion_all("wave_dex3", "", False)
    fleet.stop_motion_all()


def test_a_player_without_the_play_check_is_refused_before_the_commit(
    fleet: SonicMotionFleet, fakes: dict[str, FakeExecutor]
) -> None:
    fakes["222"].play_check = False
    reply = fleet.play_motion_all("wave", "", False)
    assert "Robot 222 runs an older player without the release or the play check" in reply, reply
    for fake in fakes.values():
        assert not {"sync_commit", "sync_keepalive"} & set(fake.methods())


def test_a_late_start_trips_the_lag_stop() -> None:
    """Review R5-5: 250 ms late at its first window, then perfect cadence (lag_max_s 0)."""
    fleet = SonicMotionFleet.__new__(SonicMotionFleet)
    fleet._watch = DriftWatch(drift_action="warn")
    play = {"state": "play", "lag_s": 0.0, "lag_max_s": 0.0, "run_id": "r1"}
    statuses: dict[str, dict[str, Any] | None] = {
        "222": {**play, "start_error_s": 0.25},
        "224": {**play, "start_error_s": 0.0},
    }
    run = cast("Any", SimpleNamespace(run_id="r1"))
    verdict = fleet._drift(run, statuses, 0.0)
    assert verdict is not None and verdict.stop
    on_time = {"222": {**play, "start_error_s": 0.01}, "224": {**play, "start_error_s": 0.0}}
    verdict = fleet._drift(run, dict(on_time), 0.0)
    assert verdict is not None and not verdict.stop


@pytest.mark.parametrize("where", ["returning", "ended"])
def test_a_peak_lag_is_seen_after_the_robot_left_its_play(where: str) -> None:
    """Review R6-8: 240 ms late just before its play ended; 224 still plays."""
    fleet = SonicMotionFleet.__new__(SonicMotionFleet)
    fleet._watch = DriftWatch(drift_action="warn")
    late = {"start_error_s": 0.0, "lag_max_s": 0.24, "run_id": "r1"}
    if where == "returning":
        s222: dict[str, Any] = {**late, "state": "returning", "lag_s": 0.0}
    else:
        s222 = {"state": "idle", "run_id": None, "last": late}
    s224 = {"state": "play", "lag_s": 0.0, "lag_max_s": 0.0, "start_error_s": 0.0, "run_id": "r1"}
    verdict = fleet._drift(
        cast("Any", SimpleNamespace(run_id="r1")), {"222": s222, "224": s224}, 0.0
    )
    assert verdict is not None and verdict.stop


@pytest.mark.parametrize(
    ("names", "message"),
    [
        (["runs/r/hosts/g1-224/modules/g1_224/sonicmotionexecutor", None], "robot 222's"),
        ([None, None, "g1_9/sonicmotionexecutor"], "slot 2 has an executor"),
        (["g1_222/sonicmotionexecutor"], "robot 224 has no executor"),
    ],
)
def test_the_fleet_refuses_robot_ids_that_miss_their_executors(
    names: list[str | None], message: str
) -> None:
    """Review R6-1: a Host's environment may reorder robot_ids after the root validated them."""
    fleet = SonicMotionFleet(robot_ids=["222", "224"])
    for i, name in enumerate(names):
        if name is not None:
            setattr(fleet, f"_executor_{i}", SimpleNamespace(instance_name=name))
    try:
        with pytest.raises(ValueError, match=message):
            fleet.start()
    finally:
        fleet.stop()


def test_the_fleet_refuses_a_robot_listed_twice() -> None:
    """Review R7-1: a duplicate id would leave one robot's stop on an empty slot."""
    fleet = SonicMotionFleet(robot_ids=["222", "224", "222"])
    try:
        with pytest.raises(ValueError, match="robot 222 is listed twice"):
            fleet.start()
    finally:
        fleet.stop()


@pytest.mark.parametrize("bad", ["0.24", float("nan"), True, 10**400])
def test_a_bad_timing_field_in_the_last_result_stops(bad: Any) -> None:
    """Review R7-10: a result is checked only for its run id; its timing fields are not."""
    fleet = SonicMotionFleet.__new__(SonicMotionFleet)
    fleet._watch = DriftWatch(drift_action="warn")
    s222 = {"state": "idle", "run_id": None, "last": {"run_id": "r1", "lag_max_s": bad}}
    s224 = {"state": "play", "lag_s": 0.0, "lag_max_s": 0.0, "start_error_s": 0.0, "run_id": "r1"}
    verdict = fleet._drift(
        cast("Any", SimpleNamespace(run_id="r1")), {"222": s222, "224": s224}, 0.0
    )
    assert verdict is not None and verdict.stop
