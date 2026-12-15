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
from typing import Any

import pytest

from dimos.robot.unitree.g1.sonic_motion_fleet import SonicMotionFleet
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
            if method in ("get_motion_status", "sync_keepalive"):
                return dict(s)
            if method == "clock_probe":
                return {"wall_s": time.time(), "mono_s": time.monotonic()}
            if method == "sync_prepare":
                s.update(state="prepared", run_id=args[0])
                return {"ok": True, "text": "prepared", "conditions": {"speed": 1.0}}
            if method == "sync_commit":
                ok = s["run_id"] == args[0]
                if ok:
                    s["state"] = "committed"
                return {"ok": ok, "text": "committed" if ok else "not prepared"}
            if method in ("sync_cancel", "stop_run", "stop_motion"):
                if s["run_id"] is not None:
                    s["last"] = {"run_id": s["run_id"], "end_reason": "stopped_by_request"}
                s.update(state="idle", run_id=None)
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
        renewals = [t for t, m, _ in fake.calls if m == "sync_keepalive"]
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
    assert reply.startswith("Setup failed (TypeError"), reply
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
