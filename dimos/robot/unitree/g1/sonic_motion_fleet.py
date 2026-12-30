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

"""The workstation's fleet dance module (fleet motion design 6.1, 6.5-6.7, 6.10-6.11).

Two responsibilities, kept apart in the code:
- per robot: call one executor, read its status (a poll thread per robot);
- the fleet: synchronized runs (checks, prepare, commit, cancel), stop propagation, the lag
  watch (one coordinator thread). Its decisions are the pure rules of sonic_motion_fleet_core.

The MCP tools and the fleet page both call this module's methods; the page holds no logic.
It reaches each robot's executor through one optional Spec slot per robot, which the blueprint
remaps to that robot's instance (spec 6.1, checked in step P0.5).
"""

from __future__ import annotations

from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
import math
import os
import threading
import time
from typing import Any, Literal, Protocol
import uuid

from dimos.agents.annotation import skill
from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.robot.unitree.g1.sonic_motion_fleet_core import (
    MIN_SYNC_HOLD_S,
    DriftVerdict,
    DriftWatch,
    PollHealth,
    action_for,
    clock_pairs,
    conditions_differ,
    dex3_problem,
    left_plan,
    ready,
    valid_status,
    wiring_problem,
)
from dimos.spec.utils import Spec
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

MAX_FLEET_ROBOTS = 8  # the executor slots below; one line each to raise
_CLOCK_PROBES = 5
_RESEND_S = 0.5  # a stop or cancel to a robot that did not answer is sent again this often
# A sync member that follows the plan is in one of these states. The motion's own ending
# (returning, settle, handback) is the plan too; an ending after a stop carries `leaving`.
_RELEASED_BY_S = 0.3  # every member must have confirmed its release this long before T
_RELEASE_FRESH_S = 0.45  # a read this old still counts then: one lost call (0.3 s) and a period
_CLOCK_STEP_S = 0.005  # this host's wall clock moved by more against its monotonic one: set
_STOPS_FRESH_S = 1.0  # an older polled stop count is not the reference (the polls run at 5 Hz)
_COORD_STALE_S = 0.3  # no finished coordinator tick for this long: no keepalive goes out
_EXPECTED = {"prepared", "committed", "hold", "play", "returning", "settle", "handback", "ended"}


class MotionExecutorRpcSpec(Spec, Protocol):
    def play(self, name: str, music: bool = True) -> dict[str, Any]: ...
    def stop_motion(self) -> str: ...
    def stop_run(self, run_id: str) -> dict[str, Any]: ...
    def get_motion_status(self) -> dict[str, Any]: ...
    def list_motion_files(self) -> dict[str, dict[str, Any]]: ...
    def sync_prepare(
        self, run_id: str, name: str, music: bool, start_wall_s: float
    ) -> dict[str, Any]: ...
    def sync_commit(self, run_id: str) -> dict[str, Any]: ...
    def sync_cancel(self, run_id: str) -> dict[str, Any]: ...
    def sync_keepalive(self, run_id: str) -> dict[str, Any]: ...
    def sync_release(self, run_id: str) -> dict[str, Any]: ...
    def clock_probe(self) -> dict[str, float]: ...


class SonicMotionFleetConfig(ModuleConfig):
    robot_ids: list[str] = []  # slot i is robot_ids[i]
    lead_s: float = 6.0
    prepare_timeout_s: float = 1.5
    call_timeout_s: float = 0.3
    max_pair_clock_error_s: float = 0.010
    drift_action: Literal["warn", "stop"] = "warn"
    poll_s: float = 0.2  # 5 Hz
    sync_poll_s: float = 0.1  # 10 Hz for the members of a sync run
    link_lost_s: float = 0.8
    # A member's result that never comes (executor restarted, result replaced): after this long
    # idle without this run's result, or this long unreachable, it counts as unknown.
    result_wait_s: float = 2.0
    lost_give_up_s: float = 15.0


@dataclass
class _Robot:
    id: str
    slot: int
    health: PollHealth
    status: dict[str, Any] | None = None
    status_t: float = -1e9  # when the call that read it was sent (monotonic)
    files: dict[str, dict[str, Any]] = field(default_factory=dict)
    lost: bool = False


@dataclass
class _SyncRun:
    run_id: str
    name: str
    music_robot: str
    members: list[str]
    music: bool = True
    since: float = 0.0  # when the commits went out: a status read before it is not judged
    # setup: checks and prepares (no commit yet); committing: commits in flight; active: every
    # commit succeeded, the leases run. A stop in setup -> cancelled; later -> stopping.
    phase: Literal["setup", "committing", "active", "stopping", "cancelled", "done"] = "setup"
    missing_since: dict[str, float] = field(default_factory=dict)  # robot -> since when
    keep: set[str] = field(default_factory=set)  # members the fleet wants to keep playing
    release_judged: bool = False
    start_mono: float | None = None  # the earliest robot's T on this host's monotonic clock
    release: bool = False  # every member holds its start pose: renewals carry the go to play
    released_t: dict[str, float] = field(default_factory=dict)  # robot -> when its first
    # answer with released=True arrived
    why: str = ""  # the first member's reason for leaving the plan
    alarm: str = ""
    drift: DriftVerdict | None = None
    stop_sent: dict[str, float] = field(default_factory=dict)  # robot -> last send time
    results: dict[str, Any] = field(default_factory=dict)  # robot -> its last result
    # robot -> its operator stop count, as last polled when the run was registered (fresh only)
    stops: dict[str, int] = field(default_factory=dict)


def _timing(value: Any) -> float:
    """A status timing field: None is 0 (not played yet); anything not finite is inf."""
    if value is None:
        return 0.0
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return math.inf
    try:
        number = float(value)  # an int too large for a float raises (review R8-8)
    except OverflowError:
        return math.inf
    return number if math.isfinite(number) else math.inf


class SonicMotionFleet(Module):
    """Dance commands for several robots: one robot, or all in a synchronized run."""

    # _set_up compares each robot's stop count with the one polled at the request. False: the
    # subclass's own _set_up checks the stop counts (EventFleet: stop_counts).
    _own_stop_reference = True
    _rpc_slots = True  # robot_ids[i] is reached through _executor_i

    config: SonicMotionFleetConfig
    _executor_0: MotionExecutorRpcSpec | None = None
    _executor_1: MotionExecutorRpcSpec | None = None
    _executor_2: MotionExecutorRpcSpec | None = None
    _executor_3: MotionExecutorRpcSpec | None = None
    _executor_4: MotionExecutorRpcSpec | None = None
    _executor_5: MotionExecutorRpcSpec | None = None
    _executor_6: MotionExecutorRpcSpec | None = None
    _executor_7: MotionExecutorRpcSpec | None = None

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._lock = threading.Lock()  # _robots' statuses, _run
        self._setup = threading.Lock()  # one play_motion_all at a time
        self._halt = threading.Event()
        self._threads: list[threading.Thread] = []
        self._pool: ThreadPoolExecutor | None = None
        self._robots: dict[str, _Robot] = {}
        self._run: _SyncRun | None = None
        self._coord_ok_t = -1e9  # the last coordinator tick that finished (monotonic)
        self._watch = DriftWatch(drift_action=self.config.drift_action)

    # ------------------------------------------------------------------ lifecycle

    @rpc
    def start(self) -> None:
        super().start()
        ids = self.config.robot_ids
        if len(ids) > MAX_FLEET_ROBOTS:
            raise ValueError(f"{len(ids)} robots; the fleet module has {MAX_FLEET_ROBOTS} slots")
        problems = [
            f"robot {rid} is listed twice" for rid in sorted(set(ids)) if ids.count(rid) > 1
        ]
        if self._rpc_slots:  # EventFleet reaches its robots over HTTP: no slots
            for i in range(MAX_FLEET_ROBOTS):
                proxy = getattr(self, f"_executor_{i}")
                if i >= len(ids):
                    if proxy is not None:
                        problems.append(f"slot {i} has an executor but no robot id")
                elif proxy is None:
                    problems.append(f"robot {ids[i]} has no executor (slot {i})")
                elif (why := wiring_problem(proxy, ids[i])) is not None:
                    problems.append(why)
        if problems:
            raise ValueError("Fleet robot_ids do not match its executors: " + "; ".join(problems))
        now = time.monotonic()
        self._robots = {
            rid: _Robot(rid, i, PollHealth(self.config.link_lost_s, now))
            for i, rid in enumerate(ids)
        }
        self._pool = ThreadPoolExecutor(max_workers=max(4, 4 * len(ids)))
        for rid in ids:
            self._spawn(f"fleet-poll-{rid}", self._poll, rid)
        self._spawn("fleet-coordinator", self._coordinate)
        logger.info("Fleet module started", pid=os.getpid(), robots=ids)

    @rpc
    def stop(self) -> None:
        self._halt.set()
        for thread in self._threads:
            thread.join(timeout=2.0)
        if self._pool is not None:
            self._pool.shutdown(wait=False, cancel_futures=True)
        super().stop()

    def _spawn(self, name: str, target: Callable[..., None], *args: Any) -> None:
        thread = threading.Thread(target=target, args=args, name=name, daemon=True)
        self._threads.append(thread)
        thread.start()

    # ------------------------------------------------------------------ per robot

    def _call(self, robot: str, method: str, *args: Any, timeout: float | None = None) -> Any:
        """One RPC to `robot`'s executor with a per-call timeout (raises on any failure)."""
        proxy = getattr(self, f"_executor_{self._robots[robot].slot}")
        if proxy is None:
            raise LookupError(f"robot {robot} has no executor")
        rpc_timeout = self.config.call_timeout_s if timeout is None else timeout
        result, unsubscribe = proxy.rpc.call_sync(
            f"{proxy.remote_name}/{method}", (args, {}), rpc_timeout=rpc_timeout
        )
        unsubscribe()
        return result

    def _poll(self, robot: str) -> None:
        """Read one robot's status; for a sync member the fleet keeps, renew its lease too."""
        r = self._robots[robot]
        while not self._halt.is_set():
            t0 = time.monotonic()
            with self._lock:
                run = self._run
                # Only while the coordinator works: a stuck or failing one stops the leases.
                coordinating = t0 - self._coord_ok_t <= _COORD_STALE_S
                keep = run is not None and robot in run.keep and coordinating
                run_id = run.run_id if run is not None else ""
                renew = "sync_release" if run is not None and run.release else "sync_keepalive"
                member = run is not None and robot in run.members and run.phase != "done"
            try:
                if keep:
                    status = self._call(robot, renew, run_id)
                else:
                    status = self._call(robot, "get_motion_status")
                good = valid_status(status)
            except Exception:
                good = False
            now = time.monotonic()
            with self._lock:
                if good:
                    r.status, r.status_t = status, t0
                    r.health.ok(now)
                    if (
                        run is not None
                        and robot in run.members
                        and status.get("run_id") == run.run_id
                        and status.get("released") is True
                    ):
                        run.released_t.setdefault(robot, now)
            period = self.config.sync_poll_s if member else self.config.poll_s
            self._halt.wait(max(0.0, period - (now - t0)))

    def _send(self, robot: str, method: str, *args: Any) -> None:
        """Fire one call to `robot` from the pool; failures are logged, not raised."""

        def call() -> None:
            try:
                self._call(robot, method, *args)
            except Exception as error:
                logger.warning("Fleet call failed", robot=robot, method=method, error=str(error))

        if self._pool is not None:
            self._pool.submit(call)

    # ------------------------------------------------------------------ the fleet

    def _coordinate(self) -> None:
        """20 Hz: link health, and the sync run's propagation, drift watch and end."""
        while not self._halt.wait(0.05):
            try:
                self._coordinate_once(time.monotonic())
            except Exception:
                logger.exception("Fleet coordinator tick failed")
                continue
            self._coord_ok_t = time.monotonic()

    def _coordinate_once(self, now: float) -> None:
        sends: list[tuple[str, str, tuple[Any, ...]]] = []
        with self._lock:
            for r in self._robots.values():
                r.lost = r.health.lost(now)
            run = self._run
            if run is None or run.phase in ("done", "setup", "committing"):
                return
            statuses = {m: self._robots[m].status for m in run.members}
            if run.phase == "active":
                for member in run.members:
                    robot = self._robots[member]
                    if robot.status_t < run.since and not robot.lost:
                        continue  # no read sent since the commit yet: nothing to judge
                    why = left_plan(statuses[member], _EXPECTED, robot.lost, run.run_id)
                    if why is not None and member in run.keep:
                        run.keep.clear()  # no more leases: the members stop by the lease too
                        run.phase = "stopping"
                        run.why = f"robot {member}: {why}"
                        logger.warning("Sync member left the plan", run_id=run.run_id, why=run.why)
                        break
                if run.phase == "active":
                    self._release(run, now)
                if run.phase == "active":
                    run.drift = self._drift(run, statuses, now)
                    if run.drift is not None and run.drift.stop:
                        run.keep.clear()
                        run.phase = "stopping"
                        run.why = f"drift {run.drift.drift_s * 1000:.0f} ms or a robot ran late"
            if run.phase in ("stopping", "cancelled"):
                for member in run.members:
                    status = statuses[member]
                    state = status.get("state", "") if isinstance(status, dict) else ""
                    detached = bool(status.get("detached")) if isinstance(status, dict) else False
                    on_run = isinstance(status, dict) and status.get("run_id") == run.run_id
                    action = action_for(state, detached) if on_run else "none"
                    if self._robots[member].lost and member not in run.results:
                        action = "stop_run"  # unreachable: keep trying until it answers
                    if action != "none" and now - run.stop_sent.get(member, -1e9) >= _RESEND_S:
                        run.stop_sent[member] = now
                        method = "sync_cancel" if action == "cancel" else "stop_run"
                        sends.append((member, method, (run.run_id,)))
                    if run.phase == "cancelled" and on_run and state in ("hold", "play"):
                        run.alarm = f"robot {member} started a cancelled run; stopping it"
            for member in run.members:
                status = statuses[member]
                if member in run.results:
                    continue
                if isinstance(status, dict):
                    last = status.get("last")
                    finished = isinstance(last, dict) and last.get("run_id") == run.run_id
                    if finished or (status.get("detached") and status.get("run_id") == run.run_id):
                        run.results[member] = last if finished else {"detached": True}
                        continue
                self._give_up(run, member, status, now)
            if len(run.results) == len(run.members):
                run.phase = "done"
                run.keep.clear()
                logger.info("Sync run over", run_id=run.run_id, why=run.why or "completed")
        for target, method, args in sends:
            self._send(target, method, *args)

    def _release(self, run: _SyncRun, now: float) -> None:
        """Hold _lock. Let the members play once all hold their start pose; stop them all when one
        has not confirmed its release _RELEASED_BY_S before T (each also refuses by itself)."""
        statuses = [
            r.status
            for r in (self._robots[m] for m in run.members)
            if r.status_t >= run.since and not r.lost and isinstance(r.status, dict)
        ]
        mine = [s for s in statuses if s.get("run_id") == run.run_id]
        if not run.release:
            run.release = len(mine) == len(run.members) and all(
                s.get("hold_ready") is True for s in mine
            )
            if run.release:
                logger.info("Every sync member holds; releasing the play", run_id=run.run_id)
        if run.start_mono is None or now < run.start_mono - _RELEASED_BY_S:
            return
        if now >= run.start_mono and run.release_judged:
            return
        run.release_judged = True
        # Every tick from the limit to T; once after T when a stall skipped all of them. Released in time (by when the answer came, also if this
        # tick is late), and a recent read still shows it in its hold (or playing): one that died
        # after its release is noticed before the link counts as lost.
        there = {
            m
            for m, r in ((m, self._robots[m]) for m in run.members)
            if now - r.status_t <= _RELEASE_FRESH_S
            and isinstance(r.status, dict)
            and r.status.get("run_id") == run.run_id
            and r.status.get("state") in ("hold", "play")
            and not r.status.get("leaving")
        }
        by = run.start_mono - _RELEASED_BY_S
        missing = [m for m in run.members if run.released_t.get(m, now + 1) > by or m not in there]
        if missing:
            run.keep.clear()
            run.phase = "stopping"
            run.why = f"not released in time: robot {', '.join(missing)}"
            logger.warning("Sync run stopped before its play", run_id=run.run_id, why=run.why)

    def _give_up(self, run: _SyncRun, member: str, status: Any, now: float) -> None:
        """Hold _lock. A result that cannot come any more counts as unknown after a wait:
        unreachable for lost_give_up_s, or reachable but idle without this run's result (or on
        another run) for result_wait_s."""
        robot = self._robots[member]
        if robot.lost:
            why, wait = "link lost", self.config.lost_give_up_s
        elif (
            robot.status_t >= run.since
            and isinstance(status, dict)
            and status.get("run_id") != run.run_id
            and status.get("state") in ("idle", "ended", "play", "hold", "prepared", "committed")
        ):
            why, wait = "no result for this run", self.config.result_wait_s
            if run.since == 0.0:  # stopped before the commit: it may never have prepared
                run.results[member] = {"not_started": True}
                return
        else:
            run.missing_since.pop(member, None)
            return
        since = run.missing_since.setdefault(member, now)
        if now - since >= wait:
            run.results[member] = {"unknown": why}
            run.alarm = run.alarm or f"robot {member}: result unknown ({why})"
            logger.warning("Sync member result unknown", run_id=run.run_id, robot=member, why=why)

    def _drift(
        self, run: _SyncRun, statuses: dict[str, dict[str, Any] | None], now: float
    ) -> DriftVerdict | None:
        """Hold _lock. The lag watch over the members that play now; the lag stop also over
        those of the run past their play (returning, or ended: its last result), so a peak
        reached just before the play ended still stops the others (review R6-8)."""
        samples, late = {}, []
        for member, status in statuses.items():
            if not isinstance(status, dict):
                continue
            last = status.get("last")
            if status.get("run_id") == run.run_id:
                source: dict[str, Any] = status
            elif isinstance(last, dict) and last.get("run_id") == run.run_id:
                source = last
            else:
                continue
            start_error = _timing(source.get("start_error_s"))  # None: never played
            lag_max = _timing(source.get("lag_max_s"))
            # The 200 ms stop counts a late start too: start_error_s is fixed for the run, so
            # this is the peak lateness against the scheduled start (review R5-5). A field that
            # is no finite number (a result is checked only for its run id) stops: unknown
            # lateness is not on time (review R7-10).
            peak = max(lag_max, start_error + lag_max)
            if source is status and status.get("state") == "play":
                samples[member] = (start_error + (status.get("lag_s") or 0.0), peak)
            else:
                late.append(peak)
        return self._watch.update(samples, now, late) if samples or late else None

    def _halt_run(self, why: str) -> list[str]:
        """Mark the current run stopped, whatever its phase; its members (none without one).
        A run in setup is cancelled before any commit; play_motion_all sees it between steps."""
        with self._lock:
            run = self._run
            if run is None or run.phase == "done":
                return []
            run.keep.clear()
            if run.phase == "setup":
                run.phase = "cancelled"
            elif run.phase in ("committing", "active"):
                run.phase = "stopping"
            run.why = run.why or why
            return list(run.members)

    def _stop_robots(self, robots: list[str]) -> dict[str, str]:
        """stop_motion on every robot at once, waiting for the answers (no poll in between).
        The executor's stop also drops a sync run that is prepared or committed there."""
        replies = self._all(robots, lambda robot: self._call(robot, "stop_motion", timeout=3.0))
        return {
            robot: reply if isinstance(reply, str) else f"no answer ({type(reply).__name__})"
            for robot, reply in replies.items()
        }

    # ------------------------------------------------------------------ fleet skills

    @skill(uses=[CAP_MOVEMENT])
    def play_motion_all(self, name: str, music_robot: str = "", music: bool = True) -> str:
        """Play one motion on every robot at the same time, the music from one robot.

        Every robot must be engaged at the robot, idle, and hold the same motion and music
        files with the same settings; otherwise nothing starts and the reply says why. If any
        robot stops early, the others stop too. Returns once the start time is set.

        Args:
            name: The motion's name, as in the robots' dance kits.
            music_robot: The robot id whose speaker plays the music; empty: the first robot.
            music: Play the music (False for a motion without music).
        """
        if not self._setup.acquire(blocking=False):
            return "A synchronized run is being set up; nothing started."
        try:
            return self._play_all(name, music_robot, music)
        finally:
            self._setup.release()

    def _members(self, name: str) -> list[str]:
        """The robots that take part in a synchronized run of `name`."""
        return list(self._robots)

    def _play_all(self, name: str, music_robot: str, music: bool) -> str:
        members = self._members(name)
        if not members:
            return "No robots in this fleet; nothing started."
        music_robot = music_robot or members[0]
        if music_robot not in members:
            return f"Unknown music robot {music_robot!r}; robots: {', '.join(members)}. Nothing started."
        with self._lock:
            if self._run is not None and self._run.phase != "done":
                return f"A synchronized run is already active ({self._run.name}); nothing started."
            # Each robot's operator stop count as polled now: the reference for the setup (a
            # local stop before a prepare finds nothing to stop on the robot).
            now, stops = time.monotonic(), {}
            for robot in members if self._own_stop_reference else ():
                r = self._robots[robot]
                count = (r.status or {}).get("stops")
                if not isinstance(count, int) or now - r.status_t > _STOPS_FRESH_S:
                    return (
                        f"Robot {robot} has no fresh status with its stop count yet; nothing "
                        "started. Try again in a moment."
                    )
                stops[robot] = count
            # Registered before the first step, so a stop during the setup reaches it.
            run = self._run = _SyncRun(uuid.uuid4().hex, name, music_robot, members, music)
            run.stops = stops
            self._watch = DriftWatch(drift_action=self.config.drift_action)
        try:
            reply = self._set_up(run, name, music_robot, music)
        except Exception as error:
            # Never leave the run in setup (that would refuse every later run): cancel it
            # everywhere; a member that prepared or committed drops it (no keepalive came).
            logger.exception("Sync run setup failed", run_id=run.run_id)
            reply = f"Setup failed ({type(error).__name__}: {error}); nothing started."
            with self._lock:
                run.keep.clear()
                run.why = run.why or reply
                if run.phase == "committing":
                    run.phase = "cancelled"  # the coordinator finishes it (resends, results)
            self._cancel_all(members, run.run_id)
        with self._lock:
            if run.phase == "setup":  # refused before any commit; cancels already sent
                run.why = run.why or reply
                run.phase = "done"
        return reply

    def _stopped(self, run: _SyncRun, phase: str) -> bool:
        with self._lock:
            return run.phase != phase

    def _set_up(self, run: _SyncRun, name: str, music_robot: str, music: bool) -> str:
        members, run_id = run.members, run.run_id
        stopped = "Stopped during the setup; nothing started."
        # 1. Every robot ready, from a fresh read. Its stop count must still be the one polled
        # at the request (run.stops), here and in its prepare reply.
        stops = run.stops
        local = (
            "was stopped locally since its last status (just before or during the setup); "
            "nothing started."
        )
        for robot in members:
            try:
                status = self._call(robot, "get_motion_status", timeout=1.0)
            except Exception as error:
                return f"Robot {robot} does not answer ({type(error).__name__}); nothing started."
            why = ready(status)
            if why is not None:
                return f"Robot {robot} is not ready: {why}. Nothing started."
            seen = status.get("stops") if isinstance(status, dict) else None
            if not isinstance(seen, int):
                return f"Robot {robot}: no stop count (stops); nothing started."
            if seen != stops[robot]:
                return f"Robot {robot} {local}"
        if self._stopped(run, "setup"):
            return stopped
        # 2. Clocks.
        probes: dict[str, list[tuple[float, float, float]]] = {}
        wall_base = time.time() - time.monotonic()
        for robot in members:
            probes[robot] = []
            for _ in range(_CLOCK_PROBES):
                t0 = time.time()
                try:
                    wall = float(self._call(robot, "clock_probe", timeout=1.0)["wall_s"])
                except Exception:
                    continue
                probes[robot].append((t0, time.time(), wall))
        clock = clock_pairs(probes, self.config.max_pair_clock_error_s)
        if not clock.ok:
            return f"Clock check failed: {clock.text}. Nothing started."
        if self._stopped(run, "setup"):
            return stopped
        # 3. Prepare.
        # One wall/monotonic pair for the whole run: a later step of this host's clock moves
        # neither T (the robots keep it on their monotonic clocks) nor the release limit.
        t_now, t_mono = time.time(), time.monotonic()
        if abs((t_now - t_mono) - wall_base) > _CLOCK_STEP_S:
            return (
                "The workstation clock was set during the clock check; nothing started. Try again."
            )
        start_wall = t_now + self.config.lead_s
        replies = self._all(
            members,
            lambda robot: self._call(
                robot,
                "sync_prepare",
                run_id,
                name,
                music and robot == music_robot,
                start_wall,
                timeout=self.config.prepare_timeout_s,
            ),
        )
        if self._stopped(run, "setup"):
            self._cancel_all(members, run_id)
            return stopped
        failed = {r: v for r, v in replies.items() if not (isinstance(v, dict) and v.get("ok"))}
        if failed:
            self._cancel_all(members, run_id)
            robot, reply = next(iter(failed.items()))
            text = reply.get("text") if isinstance(reply, dict) else f"no answer ({reply})"
            return f"Robot {robot} could not prepare: {text} Nothing started."
        old = [
            r
            for r in members
            if replies[r].get("needs_release") is not True
            or replies[r].get("play_check") is not True
        ]
        if old:  # it would play on the keepalives alone, or on with a dead pose input
            self._cancel_all(members, run_id)
            return (
                f"Robot {', '.join(old)} runs an older player without the release or the play "
                "check; nothing started."
            )
        changed = [r for r in members if replies[r].get("stops") != stops[r]]
        if changed:
            self._cancel_all(members, run_id)
            return f"Robot {', '.join(changed)} {local}"
        dex3 = [p for r in members if (p := dex3_problem(name, replies[r]["conditions"]))]
        if dex3:
            self._cancel_all(members, run_id)
            return f"{'; '.join(dex3)}; nothing started."
        holds = {r: replies[r]["conditions"].get("hold_s", MIN_SYNC_HOLD_S) for r in members}
        short = [r for r, hold in holds.items() if hold < MIN_SYNC_HOLD_S]
        if short:
            self._cancel_all(members, run_id)
            return (
                f"Robot {', '.join(short)}: hold_s is under {MIN_SYNC_HOLD_S:g} s, too short for "
                "the release; nothing started."
            )
        # 4. Same files, same settings.
        differ = conditions_differ({r: replies[r]["conditions"] for r in members})
        if differ:
            self._cancel_all(members, run_id)
            listed = ", ".join(f"robot {r}: {item}" for r, item in differ)
            return f"The robots differ ({listed}); nothing started."
        # 5. Commit. The leases start only once every commit succeeded (the robots begin their
        # hold only after a keepalive that follows their commit).
        with self._lock:
            if run.phase != "setup":
                stop_before_commit = True
            else:
                stop_before_commit = False
                run.phase, run.since = "committing", time.monotonic()
                # The earliest T of any robot's own clock: the release is judged before that.
                early = max(offset + unsure for offset, unsure in clock.offsets.values())
                run.start_mono = t_mono + (start_wall - t_now) - early
        if stop_before_commit:
            self._cancel_all(members, run_id)
            return stopped
        commits = self._all(
            members,
            lambda robot: self._call(
                robot, "sync_commit", run_id, timeout=self.config.prepare_timeout_s
            ),
        )
        bad = [r for r, v in commits.items() if not (isinstance(v, dict) and v.get("ok"))]
        with self._lock:
            halted = run.phase != "committing"
            if not halted and bad:
                run.phase = "cancelled"
                run.why = f"commit failed on robot {', '.join(bad)}"
            elif not halted:
                run.phase = "active"
                run.keep = set(members)
        if halted:
            self._cancel_all(members, run_id)
            return stopped
        if bad:
            self._cancel_all(members, run_id)
            return (
                f"Commit failed on robot {', '.join(bad)}; the run was cancelled. Nothing started."
            )
        lead = self.config.lead_s - (time.monotonic() - t_mono)
        logger.info("Sync run committed", run_id=run_id, motion=name, members=members)
        return (
            f"Synchronized run {run_id[:8]} of {name} starts in {lead:.1f} s on robots "
            f"{', '.join(members)} ({f'music from {music_robot}' if music else 'no music'}); "
            f"{clock.text}."
        )

    def _all(self, robots: list[str], call: Callable[[str], Any]) -> dict[str, Any]:
        """`call(robot)` for every robot at once; an exception becomes its value."""
        assert self._pool is not None
        futures = {robot: self._pool.submit(call, robot) for robot in robots}
        out: dict[str, Any] = {}
        for robot, future in futures.items():
            try:
                out[robot] = future.result()
            except Exception as error:
                out[robot] = error
        return out

    def _cancel_all(self, robots: list[str], run_id: str) -> None:
        """Cancel `run_id` everywhere at once; the coordinator repeats it for a cancelled run."""
        for robot in robots:
            self._send(robot, "sync_cancel", run_id)

    @skill
    def stop_motion_all(self) -> str:
        """Stop every robot's dance now: each slows to level feet, returns to its start pose, and SONIC's planner stands it."""
        self._halt_run("stop all")
        replies = self._stop_robots(list(self._robots))
        return "; ".join(f"robot {robot}: {text}" for robot, text in replies.items())

    @skill
    def fleet_motion_status(self) -> str:
        """Every robot's dance state, and the synchronized run if one is active."""
        state = self.fleet_state()
        lines = []
        for robot, entry in state["robots"].items():
            status = entry["status"] or {}
            lines.append(
                f"robot {robot}: {entry['link']}, {status.get('state', 'unknown')}"
                + (f" ({status.get('name')})" if status.get("name") else "")
            )
        run = state["run"]
        if run is not None:
            lines.append(
                f"sync run {run['run_id'][:8]} {run['name']}: {run['phase']}"
                + (
                    f", drift {run['drift_s'] * 1000:.0f} ms ({run['mark']})"
                    if run["drift_s"] is not None
                    else ""
                )
                + (f", {run['why']}" if run["why"] else "")
                + (f", ALARM: {run['alarm']}" if run["alarm"] else "")
            )
        return "; ".join(lines)

    # ------------------------------------------------------------------ the page's calls

    @rpc
    def fleet_state(self) -> dict[str, Any]:
        """Everything the fleet page shows, from this module's last reads."""
        now = time.monotonic()
        with self._lock:
            robots = {
                rid: {
                    "status": r.status,
                    "link": "lost" if r.lost else "ok",
                    # how old the shown status is: when lost, the last one the robot gave
                    "status_age_s": None if r.status is None else round(now - r.status_t, 2),
                    "motions": r.files,
                }
                for rid, r in self._robots.items()
            }
            run = self._run
            run_view = None
            if run is not None:
                run_view = {
                    "run_id": run.run_id,
                    "name": run.name,
                    "music_robot": run.music_robot,
                    "music": run.music,
                    "members": list(run.members),
                    # members already ended in this run -> how (end reason, or why unknown)
                    "ended": {
                        m: res.get("end_reason") or ", ".join(res) for m, res in run.results.items()
                    },
                    "phase": run.phase,
                    "why": run.why,
                    "alarm": run.alarm,
                    "drift_s": run.drift.drift_s if run.drift else None,
                    "mark": run.drift.mark if run.drift else None,
                }
        return {"robots": robots, "run": run_view, "same": _same(robots)}

    @rpc
    def refresh_files(self) -> dict[str, Any]:
        """Read each robot's motion list (the page's "same on all robots" marks)."""
        for robot in list(self._robots):
            try:
                files = self._call(robot, "list_motion_files", timeout=5.0)
            except Exception:
                continue
            with self._lock:
                self._robots[robot].files = files
        return self.fleet_state()

    @rpc
    def play_one(self, robot: str, name: str, music: bool = True) -> str:
        """One robot alone (not synchronized)."""
        if robot not in self._robots:
            return f"Unknown robot {robot!r}."
        try:
            reply = self._call(robot, "play", name, music, timeout=5.0)
        except Exception as error:
            return f"Robot {robot} does not answer ({type(error).__name__})."
        return str(reply.get("text", ""))

    @rpc
    def stop_one(self, robot: str) -> str:
        """A person's stop for one robot. A sync member's stop stops the whole run."""
        if robot not in self._robots:
            return f"Unknown robot {robot!r}."
        with self._lock:
            run = self._run if self._run is not None and self._run.phase != "done" else None
            status = self._robots[robot].status or {}
        if run is not None and robot in run.members and not status.get("detached"):
            members = self._halt_run(f"stop for robot {robot}")
            replies = self._stop_robots(members or [robot])
            texts = "; ".join(f"robot {r}: {text}" for r, text in replies.items())
            return f"Robot {robot} is in a synchronized run, so all its robots stop: {texts}"
        return self._stop_robots([robot])[robot]


def _same(robots: dict[str, dict[str, Any]]) -> dict[str, str]:
    """Per motion: "yes" when every robot has it with the same motion and music hashes."""
    lists = [r["motions"] for r in robots.values()]
    if not lists or not all(lists):
        return {}
    names = set().union(*lists)
    out = {}
    for name in sorted(names):
        entries = [m.get(name) for m in lists]
        same = all(e is not None for e in entries) and all(
            (e["motion_sha256"], e["music_sha256"])
            == (entries[0]["motion_sha256"], entries[0]["music_sha256"])
            for e in entries
            if e is not None
        )
        out[name] = "yes" if same else "no"
    return out
