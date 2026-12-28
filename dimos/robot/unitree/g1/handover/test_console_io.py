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

"""The console process: ports, keys through a pty, scoring, quit rule, listen-only, the stop latency and the restart
loop. Real processes, a threaded `FakeDeploy` on free ports, and the module played by this test through the relay."""

from collections.abc import Callable
from dataclasses import replace
from itertools import pairwise
import json
import math
import os
from pathlib import Path
import pty
import queue
import signal
import socket
import subprocess
import sys
import time
from typing import Any

import numpy as np
import pytest
import zmq

from dimos.robot.unitree.g1.handover import console as console_module, deploy_link
from dimos.robot.unitree.g1.handover._console_test_support import (
    READY,
    Rig,
    SimDeploy,
    pose as make_pose,
    snap,
)
from dimos.robot.unitree.g1.handover.console import (
    FAILURE_REASONS,
    KIND_ENGAGE,
    NO_RECORD,
    RESULTS,
    SEND_LOG,
    Console,
    DiskWriter,
    Scorer,
    read_send_log,
)
from dimos.robot.unitree.g1.handover.deploy_link import DeployLink, FeedbackReceiver
from dimos.robot.unitree.g1.handover.evidence import EvidenceLog
from dimos.robot.unitree.g1.handover.loop_records import _write_trial
from dimos.robot.unitree.g1.handover.planner_hold import measured_hold
from dimos.robot.unitree.g1.handover.relay import (
    Control,
    Frame,
    Hello,
    ModuleEnd,
    PosePacket,
    Snapshot,
    Status,
)
from dimos.robot.unitree.g1.handover.testing import PLANNER_TOKEN, FakeDeploy, prime

HERE = Path(__file__).parent
REPO = HERE.parents[4]
LOOP = HERE / "console_loop.sh"
PLANNER32 = tuple(np.asarray(PLANNER_TOKEN, np.float32).tolist())
ZERO14 = (0.0,) * 14
STANCE = Snapshot("LOOP_HOLD", "stance", None, None, PLANNER32, ZERO14, None)


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def wait(cond: Callable[[], Any], timeout: float, step: Callable[[], None] | None = None) -> Any:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if step is not None:
            step()
        value = cond()
        if value:
            return value
        time.sleep(0.003)
    raise AssertionError("timed out")


def write_trial_files(session: Path, trial: int, episode_end: str = "handover") -> None:
    log: dict[str, Any] = {
        "wall": [1.0, 2.0],
        "t_ep": [0.0, 0.02],
        "phase": ["episode", "episode"],
        "frame": [0, 1],
        "token": [np.zeros(64)] * 2,
        "hands": [np.zeros(14)] * 2,
        "chunk_t0": [0.0, 0.0],
        "state": [np.zeros(28)] * 2,
    }
    frames = [(1.0, "ego_view", b"jpeg-1"), (1.5, "ego_view", b"jpeg-2")]
    _write_trial(
        session, trial, log, frames, {"episode_end": episode_end, "args": "{}", "model": "m"}
    )


def results(session: Path) -> list[dict[str, Any]]:
    path = session / RESULTS
    return [json.loads(s) for s in path.read_text().splitlines()] if path.exists() else []


# ---- a console process with a pty as its terminal ---------------------------------------------------------------


class Proc:
    def __init__(
        self, base: Path, ports: tuple[int, int], *, loop: bool = False, args: tuple[str, ...] = ()
    ):
        self.base, self.session, self.runtime = base, base / "session", base / "rt"
        base.mkdir(parents=True, exist_ok=True)
        self.master, slave = pty.openpty()
        self.out_path = base / f"out_{time.monotonic_ns()}.txt"
        prefix = (
            [str(LOOP)]
            if loop
            else [sys.executable, "-m", "dimos.robot.unitree.g1.handover.console"]
        )
        cmd = [
            *prefix,
            "--session-dir",
            str(self.session),
            "--runtime-dir",
            str(self.runtime),
            "--deploy",
            f"tcp://127.0.0.1:{ports[0]}",
            "--feedback",
            f"tcp://127.0.0.1:{ports[1]}",
            *args,
        ]
        env = {**os.environ, "PYTHON": sys.executable}
        with open(self.out_path, "wb") as out:
            self.proc = subprocess.Popen(
                cmd,
                stdin=slave,
                stdout=out,
                stderr=subprocess.STDOUT,
                cwd=REPO,
                env=env,
                start_new_session=True,
            )
        os.close(slave)

    def key(self, text: str) -> float:
        t = time.monotonic()
        os.write(self.master, text.encode())
        return t

    def output(self) -> str:
        return self.out_path.read_text(errors="replace")

    def wait_output(
        self, text: str, timeout: float = 5.0, step: Callable[[], None] | None = None
    ) -> None:
        try:
            wait(lambda: text in self.output(), timeout, step)
        except AssertionError:
            raise AssertionError(f"{text!r} not in output:\n{self.output()}") from None

    def child(self) -> int:
        """The console process under the loop script."""
        path = Path(f"/proc/{self.proc.pid}/task/{self.proc.pid}/children")
        pids = path.read_text().split()
        assert pids, "no console under the loop"
        return int(pids[0])

    def close(self) -> None:
        try:
            os.killpg(self.proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        self.proc.wait(5)
        os.close(self.master)


class Module:
    """The DimOS module's side of the relay, played by the test: Hello until accepted, keepalives, frames in lockstep."""

    def __init__(self, runtime: Path, session: str = "m1"):
        self.end = ModuleEnd(runtime)
        self.session = session
        self.status: Status | None = None
        self.seq = 0
        self.outbox: list[Any] = []
        self.drive: Callable[[int], PosePacket] | None = None
        self.next_keep = 0.0
        self.released: set[str] = set()
        self.auto_release_after: float | None = None
        self._frozen_at: float | None = None

    def send(self, msg: Any) -> None:
        self.outbox.append(msg)

    def step(self) -> None:
        while (s := self.end.recv_status()) is not None:
            self.status = s
        st, now = self.status, time.monotonic()
        if st is None:
            return
        run = st.console_run
        if st.accepted != self.session:
            if now >= self.next_keep:
                self.next_keep = now + 0.2
                self.send(Hello(run, self.session, 1.0, None))
        else:
            if now >= self.next_keep:
                self.next_keep = now + 0.2
                self.send(Control(run, self.session, keepalive=True))
            if (
                st.freeze_id
                and self.auto_release_after is not None
                and st.freeze_id not in self.released
            ):
                self._frozen_at = self._frozen_at or now
                if now - self._frozen_at >= self.auto_release_after:
                    self.released.add(st.freeze_id)
                    self._frozen_at = None
                    self.send(Control(run, self.session, release=(st.freeze_id, None)))
            if (
                self.drive is not None
                and not self.outbox
                and (self.seq == 0 or self.seq in (st.executed_seq, st.dropped_seq))
            ):
                self.seq += 1
                self.send(Frame(run, self.session, self.seq, STANCE, self.drive(self.seq)))
        while self.outbox and self.end.send(self.outbox[0]):
            self.outbox.pop(0)

    def frame(self, **kw: Any) -> None:
        assert self.status is not None
        self.seq += 1
        self.send(Frame(self.status.console_run, self.session, self.seq, STANCE, **kw))

    def close(self) -> None:
        self.end.close()


class Setup:
    """FakeDeploy + console process + module + a feedback reader for the test."""

    def __init__(
        self, base: Path, *, loop: bool = False, args: tuple[str, ...] = (), **deploy_kw: Any
    ):
        self.ports = (free_port(), free_port())
        self.deploy = FakeDeploy(*self.ports, **deploy_kw).start()
        self.proc = Proc(base, self.ports, loop=loop, args=args)
        self.module: Module | None = None
        self.fb = FeedbackReceiver(f"tcp://127.0.0.1:{self.ports[1]}")
        self.latest: dict[str, Any] | None = None

    def pump(self) -> None:
        if self.module is not None:
            self.module.step()
        for msg, _, _ in self.fb.poll():
            self.latest = msg

    def engage(self) -> None:
        wait(lambda: (self.proc.runtime / "status").exists(), 5.0)
        self.proc.wait_output("console ", 5.0)
        time.sleep(0.5)  # the deploy's subscribers connect to the console's bound port
        self.proc.key("e")
        wait(lambda: self.deploy.planner_active, 5.0, self.pump)

    def accept(self) -> Module:
        self.module = Module(self.proc.runtime)
        wait(lambda: self.module.status is not None and self.module.status.waiting, 5.0, self.pump)
        self.proc.key("a")
        wait(lambda: self.module.status.accepted == "m1", 5.0, self.pump)
        return self.module

    def to_pose(self) -> Module:
        m = self.accept()
        m.frame(pose=PosePacket(PLANNER32, ZERO14), mode_request="pose")
        wait(lambda: m.status.mode == "pose", 5.0, self.pump)
        m.drive = lambda seq: PosePacket(PLANNER32, ZERO14)
        return m

    def run(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.pump()
            time.sleep(0.003)

    def received(self, kind: str, since: float = 0.0) -> list[tuple[float, dict[str, Any]]]:
        with self.deploy._lock:
            return [(t, f) for t, k, f in self.deploy.received if k == kind and t >= since]

    def close(self) -> None:
        try:
            self.proc.close()
        finally:
            if self.module is not None:
                self.module.close()
            self.fb.close()
            self.deploy.stop()


@pytest.fixture
def setups(short_dir):
    made: list[Setup] = []

    def make(**kw: Any) -> Setup:
        s = Setup(short_dir / f"s{len(made)}", **kw)
        made.append(s)
        return s

    yield make
    for s in made:
        s.close()


# ---- ports, engage, listen-only -----------------------------------------------------------------------------------


def test_used_5556_exits_2(short_dir):
    port = free_port()
    holder = zmq.Context.instance().socket(zmq.PUB)
    holder.setsockopt(zmq.LINGER, 0)
    holder.bind(f"tcp://127.0.0.1:{port}")
    try:
        proc = Proc(short_dir, (port, free_port()))
        t0 = time.monotonic()
        code = proc.proc.wait(10)
        elapsed = time.monotonic() - t0
        assert code == 2 and "is in use" in proc.output()
        assert elapsed < 4.0  # the bind retry is bounded (1 s)
        os.close(proc.master)
    finally:
        holder.close()


def test_engage_then_nothing_without_module(setups):
    s = setups()
    s.engage()
    s.run(1.5)
    commands = s.received("command")
    assert [f for _, f in commands] == [{"start": True, "stop": False, "planner": True}]
    assert s.received("pose") == [] and s.received("planner") == []
    s.proc.key("q")
    assert s.proc.proc.wait(5) == 0
    log = read_send_log(s.proc.session / SEND_LOG)
    assert [r["kind"] for r in log] == [KIND_ENGAGE]


def test_listen_only_sends_nothing(short_dir):
    ref, fb = free_port(), free_port()
    deploy = FakeDeploy(ref, fb).start()
    link = DeployLink(f"tcp://127.0.0.1:{ref}")
    link.open()  # the console must not bind the deploy port: this test holds it
    proc = Proc(short_dir, (ref, fb), args=("--listen-only",))
    module = Module(proc.runtime)
    try:
        prime(link._send, deploy)
        link.send_engage()
        proc.wait_output("LISTEN ONLY")
        hello = Hello("anything", "m1", 1.0, None)
        wait(lambda: module.end.send(hello), 5.0)
        proc.wait_output("feedback:", 5.0)
        proc.wait_output("relay: Hello session m1", 5.0)
        proc.key("e a ")
        time.sleep(0.5)
        assert [k for _, k, _ in deploy.received] == ["command"]  # only this test's engage
        assert module.end.recv_status() is None  # no status published
        assert (
            not (proc.session / SEND_LOG).exists() or read_send_log(proc.session / SEND_LOG) == []
        )
        proc.key("q")
        assert proc.proc.wait(5) == 0
    finally:
        proc.close()
        module.close()
        link.close()
        deploy.stop()


# ---- scoring ------------------------------------------------------------------------------------------------------


def _scorer(session: Path, wait_s: float) -> tuple[Scorer, list[str]]:
    lines: list[str] = []
    return Scorer(session, lines.append, wait_s=wait_s, poll_s=0.01), lines


def test_score_oldest_reserved_trial(tmp_path):
    evidence = EvidenceLog(tmp_path)
    for trial in (0, 1, 2):
        evidence.mark(trial, 1.0)
        write_trial_files(tmp_path, trial, episode_end=f"end {trial}")
    evidence.event(5, "rearm")  # events of a trial that was never reserved
    evidence.flush_unmarked()
    (tmp_path / RESULTS).write_text(json.dumps({"trial": 0, "verdict": "success"}) + "\n")
    scorer, lines = _scorer(tmp_path, 1.0)
    try:
        scorer.score("s")
        wait(lambda: len(results(tmp_path)) == 2, 3.0)
        scorer.score("3")
        wait(lambda: len(results(tmp_path)) == 3, 3.0)
        scorer.score("s")  # trial 5 has no marker: nothing left to score
        wait(lambda: any("no reserved trial" in s for s in lines), 3.0)
    finally:
        scorer.close()
    one, two = results(tmp_path)[1:]
    assert one == {
        "trial": 1,
        "verdict": "success",
        "reason": "",
        "note": "",
        "episode_end": "end 1",
        "wall_start": 1.0,
        "wall_stop": 2.0,
        "frames": 2,
        "model": "m",
    }
    assert two["trial"] == 2 and two["verdict"] == "fail" and two["reason"] == FAILURE_REASONS[2]


class _Relay:
    def __init__(self) -> None:
        self.inbox: list[Any] = []
        self.published: list[Status] = []

    def recv(self) -> list[Any]:
        out, self.inbox = self.inbox, []
        return out

    def publish(self, status: Status) -> None:
        self.published.append(status)


class _Receiver:
    """`late`: the console reads each feedback message one poll later (received then)."""

    def __init__(self, sim: SimDeploy) -> None:
        self.sim, self.now = sim, 0.0
        self.late = False
        self._kept: list[Any] = []

    def poll(self) -> list[Any]:
        new = self.sim.step(self.now)
        if not self.late:
            return new
        out, self._kept = [(msg, raw, self.now) for msg, raw, _at in self._kept], new
        return out


def test_score_waits_then_no_record(tmp_path):
    rig = Rig()
    receiver = _Receiver(rig.sim)
    writer = DiskWriter(tmp_path, tmp_path)
    lines: list[str] = []
    scorer = Scorer(tmp_path, lines.append, wait_s=1.0, poll_s=0.01)
    console = Console(
        core=rig.core,
        link=rig.sim.link,
        receiver=receiver,
        relay=_Relay(),
        writer=writer,
        scorer=scorer,
        out=lines.append,
        run_id="c1",
    )
    EvidenceLog(tmp_path).mark(0, 1.0)  # reserved; its files never come
    try:
        t = 100.0
        console.keys.put("2")
        console.step(t)
        tick_times = []
        for i in range(10):  # the scorer waits; the loop does not
            t += 0.02
            receiver.now = t
            if i == 3:
                console.keys.put(" ")
            start = time.monotonic()
            console.step(t)
            tick_times.append(time.monotonic() - start)
        assert console.relay.published[-1].freeze_cause == "human"  # SPACE worked during the wait
        assert max(tick_times) < 0.05 and results(tmp_path) == []
        wait(lambda: results(tmp_path), 3.0)
        (line,) = results(tmp_path)
        assert (
            line["trial"] == 0
            and line["verdict"] == "fail"
            and line["reason"] == FAILURE_REASONS[1]
        )
        assert line["episode_end"] == NO_RECORD and line["frames"] == 0
    finally:
        scorer.close()
        writer.close()


def test_quit_approved_executes_nothing_more(tmp_path):
    """Codex branch review 1, finding 3: `q` in confirmed PLANNER and a POSE-switch frame in the same tick: the quit is
    approved before the relay is read, so that tick must not issue the switch (the console would exit with it
    pending)."""
    rig = Rig()
    rig.engage()
    m = rig.mod()
    m.accept()
    relay, receiver = _Relay(), _Receiver(rig.sim)
    writer = DiskWriter(tmp_path, tmp_path)
    console = Console(
        core=rig.core,
        link=rig.sim.link,
        receiver=receiver,
        relay=relay,
        writer=writer,
        scorer=None,
        out=lambda line: None,
        run_id="c1",
    )
    try:
        commands = len(rig.sim.commands())
        receiver.now = rig.t + 0.02
        relay.inbox = [m.frame(PosePacket(PLANNER32, ZERO14), mode="pose")]
        console.keys.put("q")
        assert console.step(receiver.now) is False  # quit approved ("ok")
        assert rig.core.status().mode == "planner"  # no switch issued
        assert len(rig.sim.commands()) == commands and not relay.published
    finally:
        writer.close()


def test_no_record_only_failure(tmp_path):
    EvidenceLog(tmp_path).mark(0, 1.0)
    scorer, lines = _scorer(tmp_path, 0.3)
    try:
        scorer.score("s")
        wait(lambda: any("only a failure" in s for s in lines), 3.0)
        assert results(tmp_path) == []
        scorer.score("8")
        wait(lambda: results(tmp_path), 3.0)
    finally:
        scorer.close()
    (line,) = results(tmp_path)
    assert (
        line["verdict"] == "fail" and line["reason"] == "other" and line["episode_end"] == NO_RECORD
    )


# ---- quit rule ----------------------------------------------------------------------------------------------------


def test_quit_refused_in_pose(setups):
    s = setups()
    s.engage()
    s.to_pose()
    s.proc.key("q")
    s.proc.wait_output("type yes", step=s.pump)
    s.run(0.5)
    assert s.proc.proc.poll() is None
    s.proc.key("yes\r")
    wait(lambda: s.proc.proc.poll() is not None, 5.0, s.pump)
    assert s.proc.proc.returncode == 0
    assert not s.deploy.stopped


def _drop_pose_packets(deploy: FakeDeploy) -> Callable[[], None]:
    """Pose packets are lost on the way, so a POSE switch stays pending. Returns the undo."""
    original = deploy._on_pose
    deploy._on_pose = lambda raw, now: None  # type: ignore[method-assign]
    return lambda: setattr(deploy, "_on_pose", original)


@pytest.mark.parametrize("direction", ["pose", "planner"])
def test_quit_refused_with_yes_during_pending_switch(setups, direction):
    s = setups(planner_init_s=3.0) if direction == "planner" else setups()
    s.engage()
    if direction == "planner":
        m = s.to_pose()
        s.run(0.3)
        m.drive = None
        s.run(0.1)
        m.frame(
            pose=PosePacket(PLANNER32, ZERO14),
            planner_hold=measured_hold(s.latest),
            mode_request="planner",
        )
        wait(lambda: m.status.mode == "pending_planner", 5.0, s.pump)
    else:
        m = s.accept()
        undo = _drop_pose_packets(s.deploy)
        m.frame(pose=PosePacket(PLANNER32, ZERO14), mode_request="pose")
        wait(lambda: m.status.mode == "pending_pose", 5.0, s.pump)
    s.proc.key("q")
    s.proc.wait_output("quit refused", step=s.pump)
    s.proc.key("yes\r")
    s.run(0.6)
    assert s.proc.proc.poll() is None
    assert s.proc.output().count("quit refused") == 2
    if direction == "pose":
        undo()


def test_quit_in_confirmed_planner(setups):
    s = setups()
    s.engage()
    s.run(0.3)
    s.proc.key("q")
    assert s.proc.proc.wait(5) == 0


# ---- the stop latency -----------------------------------------------------------------------------------------------


def test_space_pty_to_wire_latency(setups):
    s = setups()
    s.engage()
    m = s.to_pose()
    m.drive = lambda seq: PosePacket(tuple([0.4 * math.sin(seq * 0.05)] * 64), ZERO14)
    m.auto_release_after = 0.12
    evidence = EvidenceLog(s.proc.session)
    s.run(0.5)
    samples: list[float] = []
    trial, files_at = 0, None
    end = time.monotonic() + 10.0
    while time.monotonic() < end:
        if (
            files_at is None
        ):  # the verdict worker waits 1 s for this trial's files (a blocked writer)
            evidence.mark(trial, time.time())
            s.proc.key("s")
            files_at = time.monotonic() + 1.0
        s.run(0.25)
        t_key = s.proc.key(" ")
        s.run(0.15)
        poses = [(t, tuple(f["token_state"])) for t, f in s.received("pose", t_key - 0.1)]
        after = [i for i, (t, _) in enumerate(poses) if t >= t_key]
        held = next(
            i
            for i in after
            if i > 0
            and all(poses[j][1] == poses[i - 1][1] for j in range(i, min(i + 5, len(poses))))
        )
        samples.append(poses[held][0] - t_key)
        if time.monotonic() >= files_at:
            write_trial_files(s.proc.session, trial)
            trial, files_at = trial + 1, None
    ms = np.sort(np.asarray(samples) * 1000)
    p50, p99 = np.percentile(ms, 50), np.percentile(ms, 99)
    print(
        f"SPACE pty->wire latency over {len(ms)} samples (ms): p50 {p50:.1f} p99 {p99:.1f} max {ms[-1]:.1f}"
    )
    print("samples:", " ".join(f"{v:.1f}" for v in ms))
    assert len(ms) >= 20 and p99 < 40.0
    assert len(results(s.proc.session)) >= 5  # verdicts were written while the stop key worked


# ---- the restart loop -----------------------------------------------------------------------------------------------


def _upper(deploy: FakeDeploy) -> np.ndarray:
    with deploy._lock:
        return deploy._q[12:29].copy()


@pytest.mark.parametrize("case", ["pose_now", "pose_3s", "planner_now", "planner_3s"])
def test_restart_loop_finishes_pending_switch(setups, case):
    direction, delay = case.split("_")
    kill_after = 3.0 if delay == "3s" else 0.0
    s = (
        setups(loop=True, planner_init_s=3.5 if kill_after else 1.0)
        if direction == "planner"
        else setups(loop=True)
    )
    (s.proc.runtime).mkdir(parents=True, exist_ok=True)
    (s.proc.runtime / "console.lock").touch()  # a lock file left by an earlier console
    s.engage()
    undo = None
    if direction == "pose":
        m = s.accept()
        undo = _drop_pose_packets(s.deploy)
        m.frame(pose=PosePacket(PLANNER32, ZERO14), mode_request="pose")
        wait(lambda: any(not f["planner"] for _, f in s.received("command")), 5.0, s.pump)
    else:
        m = s.to_pose()
        s.run(0.3)
        m.drive = None
        s.run(0.1)
        n = len(s.received("command"))
        m.frame(
            pose=PosePacket(PLANNER32, ZERO14),
            planner_hold=measured_hold(s.latest),
            mode_request="planner",
        )
        wait(
            lambda: len(s.received("command")) > n and s.received("command")[-1][1]["planner"],
            5.0,
            s.pump,
        )
    command_at = time.monotonic()
    s.run(kill_after)
    before = _upper(s.deploy)
    console = s.proc.child()
    m.drive = None
    s.module.close()
    s.module = None  # the module is not part of this test after the kill
    os.kill(console, signal.SIGKILL)
    killed = time.monotonic()
    if undo is not None:
        undo()
    first_pose = wait(lambda: s.received("pose", killed), 3.0, s.pump)[0][0]
    first_hold = wait(lambda: s.received("planner", killed), 3.0, s.pump)[0][0]
    print(
        f"restart {case}: kill to first pose {1000 * (first_pose - killed):.0f} ms, first hold {1000 * (first_hold - killed):.0f} ms"
    )
    assert first_pose - killed < 1.5 and first_hold - killed < 1.5, (
        first_pose - killed,
        first_hold - killed,
    )
    s.proc.wait_output("(restarted)", 2.0)
    s.proc.key("a")
    s.proc.key("q")
    s.proc.wait_output("a refused", 2.0, s.pump)
    s.proc.wait_output("quit refused", 2.0, s.pump)
    s.run(max(0.0, first_pose + 5.7 - time.monotonic()))
    holds = [t for t, _ in s.received("planner", killed)]
    poses = [t for t, _ in s.received("pose", killed)]
    for times in (holds, poses):  # both packets for the whole window
        assert max(np.diff([killed, *times])[1:]) < 0.1 and times[-1] - times[0] > 5.0
    assert not s.deploy.stopped, s.deploy.stop_reason
    if direction == "pose":
        assert s.deploy.ref_source == "pose"
        np.testing.assert_allclose(
            s.deploy._pose_token, PLANNER32, atol=1e-6
        )  # the external token held
    else:  # (in POSE the fake's arm follows the token: the switch itself moves it, crash or not)
        assert s.deploy.ref_source == "planner"
        assert np.abs(_upper(s.deploy) - before).max() < 0.02
    assert s.proc.proc.poll() is None and time.monotonic() - command_at < 15


@pytest.mark.parametrize("mode", ["planner", "pose"])
def test_restart_without_pending_switch_moves_nothing(setups, mode):
    s = setups(loop=True)
    s.engage()
    if mode == "pose":
        s.to_pose()
    s.run(0.5)
    before, token = _upper(s.deploy), s.deploy._pose_token.copy()
    os.kill(s.proc.child(), signal.SIGKILL)
    killed = time.monotonic()
    wait(lambda: s.received("pose", killed), 3.0, s.pump)
    s.run(2.0)
    assert not s.deploy.stopped and s.deploy.ref_source == mode
    assert np.abs(_upper(s.deploy) - before).max() < 0.02
    if mode == "pose":
        np.testing.assert_allclose(s.deploy._pose_token, token, atol=1e-6)
    assert s.received("command", killed) == []


def test_restart_loop_stops_after_three(tmp_path):
    fake = tmp_path / "fake_python"
    calls = tmp_path / "calls"
    fake.write_text(f'#!/usr/bin/env bash\necho "$@" >> {calls}\nexit 1\n')
    fake.chmod(0o755)
    env = {**os.environ, "PYTHON": str(fake)}
    done = subprocess.run(
        [str(LOOP), "--session-dir", "x"], env=env, capture_output=True, text=True, timeout=10
    )
    lines = calls.read_text().splitlines()
    assert done.returncode == 1 and len(lines) == 4  # the first run and 3 restarts
    assert "--restart" not in lines[0] and all(line.endswith("--restart") for line in lines[1:])
    assert "giving up" in done.stderr
    # a run longer than the reset time resets the count
    slow = tmp_path / "slow_python"
    count = tmp_path / "count"
    slow.write_text(
        f"#!/usr/bin/env bash\nn=$(cat {count} 2>/dev/null || echo 0); echo $((n+1)) > {count}\n"
        f'if [ "$n" -eq 1 ]; then sleep 2.1; fi\nif [ "$n" -ge 4 ]; then exit 0; fi\nexit 1\n'
    )
    slow.chmod(0o755)
    env = {**os.environ, "PYTHON": str(slow), "CONSOLE_LOOP_RESET_S": "1"}
    done = subprocess.run([str(LOOP)], env=env, capture_output=True, text=True, timeout=10)
    assert (
        done.returncode == 0 and count.read_text().strip() == "5"
    )  # without the reset: gives up after 4


@pytest.mark.parametrize("code", [2, 3])
def test_restart_loop_ends_on_port_in_use_or_lock(tmp_path, code):
    """Exit 2 (port in use) and 3 (console lock held): a restart cannot fix them, so the loop ends at once."""
    fake = tmp_path / "fake_python"
    calls = tmp_path / "calls"
    fake.write_text(f'#!/usr/bin/env bash\necho "$@" >> {calls}\nexit {code}\n')
    fake.chmod(0o755)
    env = {**os.environ, "PYTHON": str(fake)}
    done = subprocess.run(
        [str(LOOP), "--session-dir", "x"], env=env, capture_output=True, text=True, timeout=10
    )
    assert done.returncode == code
    assert len(calls.read_text().splitlines()) == 1  # no restart
    assert "not restarting" in done.stderr


def test_restart_loop_ends_when_a_restart_exits_2(tmp_path):
    """A crash, then a restart that finds the port in use: the loop ends there with code 2."""
    fake = tmp_path / "fake_python"
    count = tmp_path / "count"
    fake.write_text(
        f"#!/usr/bin/env bash\nn=$(cat {count} 2>/dev/null || echo 0); echo $((n+1)) > {count}\n"
        f'if [ "$n" -eq 0 ]; then exit 1; fi\nexit 2\n'
    )
    fake.chmod(0o755)
    env = {**os.environ, "PYTHON": str(fake)}
    done = subprocess.run([str(LOOP)], env=env, capture_output=True, text=True, timeout=10)
    assert done.returncode == 2 and count.read_text().strip() == "2"


def test_normal_quit_not_restarted(setups):
    s = setups(loop=True)
    s.proc.wait_output("console ", 5.0)
    s.proc.key("q")
    assert s.proc.proc.wait(5) == 0
    assert "restart" not in s.proc.output()


# ---- Codex branch review 7 ----------------------------------------------------------------------------------------


def test_space_during_a_slow_relay_read_stops_before_the_pose_switch(tmp_path, monkeypatch):
    """Review 7, finding 1: the relay read of the switch tick takes 1.2 s, and SPACE is pressed during it. The core
    decides once, after the reads, on a time taken after them and with that SPACE: no POSE command leaves the
    console, and the tick counts as a console stall."""
    rig = Rig()
    rig.engage()
    m = rig.mod()
    m.accept()
    clock = [rig.t + 0.02]
    receiver = _Receiver(rig.sim)
    writer = DiskWriter(tmp_path, tmp_path)

    class SlowRelay(_Relay):
        def recv(self) -> list[Any]:
            if self.published:  # the second tick: end the loop
                console.quit = True
                return []
            clock[0] += 1.2
            console.keys.put(" ")
            return [m.frame(PosePacket(PLANNER32, ZERO14), mode="pose")]

    class Time:
        monotonic = staticmethod(lambda: clock[0])
        sleep = staticmethod(lambda seconds: None)

        def __getattr__(self, name: str) -> Any:
            return getattr(time, name)

    lines: list[str] = []
    console = Console(
        core=rig.core,
        link=rig.sim.link,
        receiver=receiver,
        relay=SlowRelay(),
        writer=writer,
        scorer=None,
        out=lines.append,
        run_id="c1",
    )
    try:
        commands = len(rig.sim.commands())
        receiver.now = clock[0]
        monkeypatch.setattr(console_module, "time", Time())
        console.run()
        monkeypatch.undo()
        status = console.relay.published[0]
        assert len(rig.sim.commands()) == commands and status.mode == "planner"
        assert status.freeze_cause == "human"
        assert any("CONSOLE STALLED" in e for e in rig.core.events() + lines)
    finally:
        writer.close()


# ---- Codex branch review 8: no write later than the bound after the tick's decision ---------------------------------


class _Stepper:
    """A `Console` on a rig (its core, its simulated deploy) with a clock the test moves. `step` is one console tick
    20 ms later. `inject(k, what)`: on the first tick whose packets hold a mode command (or, with `frame_seq`, that
    frame's packet), `what()` runs between the decision and write `k` (0: before the first write)."""

    def __init__(self, rig: Rig, m: Any, tmp_path: Path, monkeypatch: Any) -> None:
        self.rig, self.m = rig, m
        self.events: list[str] = []
        self.clock = [rig.t]
        self.receiver = _Receiver(rig.sim)
        self.relay = _Relay()
        self.writer = DiskWriter(tmp_path, tmp_path)
        self.console = Console(
            core=rig.core,
            link=rig.sim.link,
            receiver=self.receiver,
            relay=self.relay,
            writer=self.writer,
            scorer=None,
            out=lambda line: self.events.append(line),
            run_id="c1",
        )
        self.writes: list[bytes] = []  # of the tick with the injection
        self.armed: tuple[int, Callable[[], None]] | None = None
        self.hit = False
        self.frame_seq: int | None = None
        self.when: Callable[[list[Any]], bool] | None = (
            None  # which tick (default: one with a mode command)
        )
        self.alive = True  # the module's keepalives
        self.hits = 0
        clock = self.clock

        class Time:
            monotonic = staticmethod(lambda: clock[0])
            sleep = staticmethod(lambda seconds: None)

            def __getattr__(self, name: str) -> Any:
                return getattr(time, name)

        monkeypatch.setattr(console_module, "time", Time())
        tick, send = rig.core.tick, rig.sim.link._send
        self._in_tick = False

        def spy_tick(*args: Any, **kw: Any) -> Any:
            actions = tick(*args, **kw)
            wanted = (
                self.when(actions)
                if self.when is not None
                else any(a[0] == "mode" for a in actions)
                if self.frame_seq is None
                else rig.core.status().executed_seq == self.frame_seq
            )
            self._in_tick = self.armed is not None and not self.hit and wanted
            if self._in_tick:
                self.hit = True
                self.hits += 1
                self.writes.clear()
                if self.armed[0] == 0:
                    self.armed[1]()
            return actions

        def spy_send(data: bytes) -> None:
            if self._in_tick:
                self.writes.append(data)
            send(data)
            if self._in_tick and self.armed is not None and len(self.writes) == self.armed[0]:
                self.armed[1]()

        rig.core.tick = spy_tick  # type: ignore[method-assign]
        rig.sim.link._send = spy_send  # type: ignore[method-assign]

    def inject(self, k: int, what: Callable[[], None]) -> None:
        self.armed = (k, what)

    def late(self) -> None:
        self.clock[0] += 0.1

    def step(self, *msgs: Any) -> Status:
        self._in_tick = False
        self.clock[0] = round(self.clock[0] + 0.02, 6)
        self.receiver.now = self.clock[0]
        self.relay.inbox += [*([self.m.ctl(keepalive=True)] if self.alive else []), *msgs]
        assert self.console.step()
        return self.relay.published[-1]

    def until(self, cond: Callable[[Status], Any], ticks: int = 100) -> Status:
        for _ in range(ticks):
            status = self.step()
            if cond(status):
                return status
        raise AssertionError(f"condition not met in {ticks} ticks; events: {self.events[-8:]}")


def _switch_case(rig: Rig) -> tuple[Any, Frame, str, str]:
    rig.engage()
    m = rig.mod()
    m.accept()
    return m, m.frame(PosePacket(PLANNER32, ZERO14), mode="pose"), "planner", "pose"


def _handback_case(rig: Rig) -> tuple[Any, Frame, str, str]:
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.run(0.1)
    last = rig.core.status().last_packet
    assert isinstance(last, PosePacket)
    return m, m.frame(last, hold=rig.hold(), mode="planner"), "pose", "planner"


@pytest.mark.parametrize(
    "case,k",
    [
        (_switch_case, 0),
        (_switch_case, 1),
        (_handback_case, 0),
        (_handback_case, 1),
        (_handback_case, 2),
    ],
    ids=["switch-0", "switch-1", "handback-0", "handback-1", "handback-2"],
)
def test_no_write_later_than_the_bound_after_the_decision_switches(tmp_path, monkeypatch, case, k):
    """Review 8, class A: the console stalls 0.1 s at one point between its decision and a write of the tick that
    issues a switch. Nothing is written after the stall in that tick; the switch is not issued (the mode stays, the
    frame is not acknowledged); the tick is a console stall. On the next ticks the switch runs as usual."""
    rig = Rig()
    m, frame, before, after = case(rig)
    s = _Stepper(rig, m, tmp_path, monkeypatch)
    try:
        s.inject(k, s.late)
        status = s.step(frame)
        for _ in range(100):
            if s.hit:
                break
            status = s.step()
        assert s.hit and len(s.writes) == k, (s.writes, s.events)
        assert not any(w.startswith(b"command") for w in s.writes)
        assert status.mode == before and status.executed_seq != frame.seq
        assert any("CONSOLE STALLED" in e for e in s.events)
        commands = len(rig.sim.commands())
        s.until(lambda st: st.mode == after and st.executed_seq == frame.seq)
        assert len(rig.sim.commands()) > commands
    finally:
        s.writer.close()


def test_no_write_later_than_the_bound_after_the_decision_pose_frame(tmp_path, monkeypatch):
    """Review 8, class A: the same stall before the pose packet of a frame in POSE. The packet is not written late
    and not reported as sent; the frame is not acknowledged in that tick and is executed on the next tick."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.run(0.1)
    last = rig.core.status().last_packet
    assert isinstance(last, PosePacket)
    packet = PosePacket(tuple(v + 0.03 for v in last.token), last.hands)
    frame = m.frame(packet)
    s = _Stepper(rig, m, tmp_path, monkeypatch)
    try:
        s.frame_seq = frame.seq
        s.inject(0, s.late)
        status = s.step(frame)
        assert s.hit and s.writes == []
        assert status.last_packet == last and status.executed_seq != frame.seq
        stalled = status.tick
        status = s.step()
        assert status.executed_seq == frame.seq
        np.testing.assert_allclose(status.last_packet.token, packet.token, atol=1e-6)
    finally:
        s.writer.close()
    ticks = [r["tick"] for r in read_send_log(tmp_path / SEND_LOG)]
    assert stalled not in ticks and stalled + 1 in ticks  # the send log holds what was written


@pytest.mark.parametrize("case", [_switch_case, _handback_case], ids=["switch", "handback"])
def test_space_right_before_the_first_mode_command_stops_the_switch(tmp_path, monkeypatch, case):
    """Review 8, finding 2: SPACE is typed after this tick's key read and before the first mode command of a switch.
    The command is not written and the switch is not issued; the next tick is a human stop."""
    rig = Rig()
    m, frame, before, _after = case(rig)
    s = _Stepper(rig, m, tmp_path, monkeypatch)
    try:
        s.inject(1, lambda: s.console.keys.put(" "))
        commands = len(rig.sim.commands())
        status = s.step(frame)
        for _ in range(100):
            if s.hit:
                break
            status = s.step()
        assert s.hit and status.mode == before and status.executed_seq != frame.seq
        status = s.step()
        assert status.freeze_cause == "human" and status.mode == before
        for _ in range(20):
            s.step()
        assert len(rig.sim.commands()) == commands
    finally:
        s.writer.close()


# ---- Codex branch review 9: a refused write is atomic -----------------------------------------------------------------


def _deploy_pose(rig: Rig) -> np.ndarray | None:
    """The token of the last pose packet that was really written (the simulated deploy got it)."""
    got = [f for _t, kind, f in rig.sim.deploy.received if kind == "pose"]
    return np.asarray(got[-1]["token_state"], np.float32) if got else None


def _in_ready_pose(rig: Rig) -> Any:
    m = rig.ready_in_pose()
    m.drive = (make_pose(READY.token, READY.hands), snap("ready"))
    rig.until(lambda: rig.core.status().last_packet == m.drive[0], limit=200)
    m.drive = None
    rig.run(0.1)
    return m


def _step_frame(rig: Rig, m: Any) -> Frame:
    last = rig.core.status().last_packet
    assert isinstance(last, PosePacket)
    return m.frame(
        PosePacket(tuple(v + 0.03 for v in last.token), last.hands), snapshot=snap("ready")
    )


def _kind_stance(rig: Rig, s_: dict[str, Any]) -> None:
    """A frame before the switch (PLANNER): the pose packet carries the deploy's echo."""
    rig.engage()
    m = s_["m"] = rig.mod()
    m.accept()
    s_["frame"] = m.frame(PosePacket(PLANNER32, ZERO14))
    s_["when"] = lambda actions: rig.core.status().executed_seq == s_["frame"].seq
    s_["goal"] = lambda st: st.executed_seq == s_["frame"].seq


def _kind_switch_issue(rig: Rig, s_: dict[str, Any]) -> None:
    s_["m"], s_["frame"], _b, _a = _switch_case(rig)
    s_["goal"] = lambda st: st.mode == "pose" and st.executed_seq == s_["frame"].seq


def _kind_switch_retry(rig: Rig, s_: dict[str, Any]) -> None:
    """Finding 1. The console reads the feedback one tick late. It issues POSE on the echo 0. The deploy enters POSE
    on that packet. The next feedback the console reads is still PLANNER, with another planner token: the retry's
    packet (that token) is the one refused."""
    rig.engage()
    rig.sim.deploy.planner_token = np.zeros(64)
    rig.run(0.1)
    m = s_["m"] = rig.mod()
    m.accept()
    s_["frame"] = m.frame(PosePacket((0.0,) * 64, ZERO14), mode="pose")
    s_["late_feedback"] = True
    rig.sim.deploy.planner_token = np.full(64, 0.03125)  # in the feedback that the retry tick reads
    ticks = [0]

    def retry(actions: list[Any]) -> bool:
        ticks[0] += any(a[0] == "mode" for a in actions)
        return ticks[0] == 2  # the second tick with a mode command

    s_["when"] = retry
    s_["goal"] = lambda st: st.mode == "pose"


def _kind_pose_frame(rig: Rig, s_: dict[str, Any]) -> None:
    """A frame in POSE (the raise, the episode, the lowering)."""
    m = s_["m"] = _in_ready_pose(rig)
    s_["frame"] = _step_frame(rig, m)
    s_["when"] = lambda actions: rig.core.status().executed_seq == s_["frame"].seq
    s_["goal"] = lambda st: st.executed_seq == s_["frame"].seq


def _kind_handback_hold(rig: Rig, s_: dict[str, Any]) -> None:
    """The first hand-back tick: the frame's last pose packet and the hold."""
    m = s_["m"] = _in_ready_pose(rig)
    frame = _step_frame(rig, m)
    s_["frame"] = replace(frame, planner_hold=rig.hold(), mode_request="planner")
    s_["when"] = lambda actions: [a[0] for a in actions] == ["pose", "planner"]
    s_["goal"] = lambda st: st.mode == "planner" and st.executed_seq == s_["frame"].seq


def _kind_handback_final(rig: Rig, s_: dict[str, Any]) -> None:
    _kind_handback_hold(rig, s_)
    del s_["when"]  # the default: the tick with the PLANNER command


def _kind_freeze_report(rig: Rig, s_: dict[str, Any]) -> None:
    m = s_["m"] = _in_ready_pose(rig)
    frame = _step_frame(rig, m)
    s_["frame"] = replace(frame, freeze="a guard of the module")
    s_["when"] = lambda actions: rig.core.status().freeze_cause == "guard"
    s_["goal"] = lambda st: st.freeze_cause == "guard" and st.executed_seq != s_["frame"].seq


def _kind_release(rig: Rig, s_: dict[str, Any]) -> None:
    """The tick in which a release lets the waiting frame run."""
    m = s_["m"] = _in_ready_pose(rig)
    rig.tick(" ")
    s_["frame"] = _step_frame(rig, m)
    rig.tick(msgs=[s_["frame"]])
    s_["first"] = [m.release()]
    s_["when"] = lambda actions: rig.core.status().executed_seq == s_["frame"].seq
    s_["goal"] = lambda st: st.executed_seq == s_["frame"].seq and st.freeze_id is None


def _lost(rig: Rig, s_: dict[str, Any]) -> None:
    m = s_["m"] = _in_ready_pose(rig)
    m.alive = False
    rig.run(1.1)
    assert rig.core.status().recovery
    s_["alive"] = False
    s_["goal"] = lambda st: st.mode == "planner"


def _kind_recovery_hold(rig: Rig, s_: dict[str, Any]) -> None:
    """The recovery holds and counts down: after the refusal the countdown still lowers the arm by itself."""
    _lost(rig, s_)
    s_["when"] = lambda actions: [a[0] for a in actions] == ["pose"]


def _kind_recovery_lowering(rig: Rig, s_: dict[str, Any]) -> None:
    """Finding 5: four lowering steps of the fast part (0.0156 per tick) are refused, each followed by `l`. A step
    that was not written is not consumed: every step written later is one step of the lowering, not a sum."""
    _lost(rig, s_)
    s_["keys"] = "l"
    last = [rig.core.status().last_packet]

    def moving(actions: list[Any]) -> bool:
        now, before = rig.core.status().last_packet, last[0]
        last[0] = now
        if not isinstance(now, PosePacket) or not isinstance(before, PosePacket):
            return False
        return float(np.abs(np.asarray(now.token) - np.asarray(before.token)).max()) > 0.01

    s_["when"] = moving
    s_["times"] = 4
    s_["step_limit"] = 0.0157
    s_["after"] = lambda s: s.console.keys.put("l")


CONSOLE_KINDS = {
    "stance-0": (_kind_stance, 0),
    "switch_issue-0": (_kind_switch_issue, 0),
    "switch_issue-1": (_kind_switch_issue, 1),
    "switch_retry-0": (_kind_switch_retry, 0),
    "switch_retry-1": (_kind_switch_retry, 1),
    "pose_frame-0": (_kind_pose_frame, 0),
    "handback_hold-0": (_kind_handback_hold, 0),
    "handback_hold-1": (_kind_handback_hold, 1),
    "handback_final-0": (_kind_handback_final, 0),
    "handback_final-1": (_kind_handback_final, 1),
    "handback_final-2": (_kind_handback_final, 2),
    "freeze_report-0": (_kind_freeze_report, 0),
    "release-0": (_kind_release, 0),
    "recovery_hold-0": (_kind_recovery_hold, 0),
    "recovery_lowering-0": (_kind_recovery_lowering, 0),
}


@pytest.mark.parametrize("kind,k", CONSOLE_KINDS.values(), ids=CONSOLE_KINDS.keys())
def test_refused_write_leaves_the_console_at_what_was_really_written(
    tmp_path, monkeypatch, kind, k
):
    """Review 9, rule A on the console side (findings 1 and 5 are cases). For each kind of decision the console
    stalls 0.1 s before write `k` of that tick, so the write is refused. Then:

    0. nothing more is written in that tick, and the status of the tick is the status of before, with one
       exception: the last packet is the pose packet that was really written;
    1. in POSE every pose packet written later is within the slew limit of the one written before it;
    2. a pending switch is still confirmed;
    3. no mode command is written in the refused tick;
    4. with healthy feedback the decision is made again and reaches its end (the frame is executed, the switch is
       confirmed, the recovery lowers after `l` or after its countdown and ends in PLANNER)."""
    rig = Rig(core={"countdown_s": 3.0})
    s_: dict[str, Any] = {}
    kind(rig, s_)
    s = _Stepper(rig, s_["m"], tmp_path, monkeypatch)
    try:
        s.alive, s.when = s_.get("alive", True), s_.get("when")
        s.receiver.late = s_.get("late_feedback", False)
        for key in s_.get("keys", ""):
            s.console.keys.put(key)
        msgs = s_.get("first", [s_["frame"]] if "frame" in s_ else [])
        for _ in range(s_.get("times", 1)):
            s.hit = False
            s.inject(k, s.late)
            for _ in range(400):
                before = rig.core.status()
                commands = len(rig.sim.commands())
                status = s.step(*msgs)
                msgs = []
                if s.hit:
                    break
            assert s.hit, s.events[-8:]
            assert len(s.writes) == k and len(rig.sim.commands()) == commands  # 0, 3
            if any(w.startswith(b"pose") for w in s.writes):
                written = _deploy_pose(rig)
                assert isinstance(status.last_packet, PosePacket) and written is not None
                np.testing.assert_allclose(status.last_packet.token, written, atol=1e-6)
                before = replace(before, last_packet=status.last_packet)
            sent = ("mode", "executed_seq", "dropped_seq", "last_packet")
            assert [getattr(status, f) for f in sent] == [getattr(before, f) for f in sent]  # 0
            if "after" in s_:
                s_["after"](s)
        start = len(rig.sim.deploy.received) if rig.sim.deploy.mode == "pose" else None
        goal = s_["goal"]
        for _ in range(5000):  # 4, 2
            status = s.step()
            if start is None and rig.sim.deploy.mode == "pose":
                start = len(rig.sim.deploy.received)
            if goal(status):
                break
        else:
            raise AssertionError(f"not reached: {status}; {s.events[-8:]}")
        if start is not None:  # 1
            got = rig.sim.deploy.received[max(start - 1, 0) :]
            tokens = [np.asarray(f["token_state"]) for _t, name, f in got if name == "pose"]
            steps = [float(np.abs(b - a).max()) for a, b in pairwise(tokens)]
            assert max(steps, default=0.0) <= s_.get("step_limit", 0.05) + 1e-6
    finally:
        s.writer.close()


@pytest.mark.parametrize("what", ["stall", "space"])
@pytest.mark.parametrize("case", [_switch_case, _handback_case], ids=["switch", "handback"])
def test_check_is_after_the_encoding_right_before_the_socket_write(
    tmp_path, monkeypatch, case, what
):
    """Review 9, finding 2: the console stalls 0.21 s (or SPACE is typed) while the first mode command of a switch
    is encoded. The check comes after the encoding: the command is not written and the switch is not issued."""
    rig = Rig()
    m, frame, before, _after = case(rig)
    s = _Stepper(rig, m, tmp_path, monkeypatch)
    encode, done = deploy_link.encode_command, []

    def slow(**kw: Any) -> bytes:
        data = encode(**kw)
        if rig.core.issuing and not done:
            done.append(1)
            if what == "stall":
                s.clock[0] += 0.21
            else:
                s.console.keys.put(" ")
        return data

    monkeypatch.setattr(deploy_link, "encode_command", slow)
    try:
        commands = len(rig.sim.commands())
        status = s.step(frame)
        for _ in range(100):
            if done:
                break
            status = s.step()
        assert done and len(rig.sim.commands()) == commands
        assert status.mode == before and status.executed_seq != frame.seq
        if what == "space":
            assert s.step().freeze_cause == "human"
    finally:
        s.writer.close()


class _SlowKeys(queue.SimpleQueue):  # type: ignore[type-arg]
    """A key queue whose read stalls the reading thread once (0.14 s on the fake clock), after it gave a key."""

    clock: list[float]
    armed = False

    def get_nowait(self) -> Any:
        key = super().get_nowait()
        if self.armed:
            self.armed = False
            self.clock[0] += 0.14
        return key


@pytest.mark.parametrize("case", [_switch_case, _handback_case], ids=["switch", "handback"])
def test_clock_is_read_after_the_key_drain_of_the_first_mode_command(tmp_path, monkeypatch, case):
    """Review 10, finding 2: the console stalls 0.14 s inside the key drain before the first mode command of a
    switch (an ordinary key was waiting). The clock is read after the drain: the command is not written. The key
    is kept for the next tick."""
    rig = Rig()
    m, frame, before, _after = case(rig)
    s = _Stepper(rig, m, tmp_path, monkeypatch)
    keys = s.console.keys = _SlowKeys()
    keys.clock = s.clock
    encode = deploy_link.encode_command

    def arm(**kw: Any) -> bytes:  # the mode command is encoded: the drain is next
        if rig.core.issuing and not s.armed_once:
            s.armed_once = True
            keys.put("x")
            keys.armed = True
        return encode(**kw)

    s.armed_once = False
    monkeypatch.setattr(deploy_link, "encode_command", arm)
    try:
        commands = len(rig.sim.commands())
        status = s.step(frame)
        for _ in range(100):
            if s.armed_once:
                break
            status = s.step()
        assert s.armed_once and not keys.armed and len(rig.sim.commands()) == commands
        assert status.mode == before and status.executed_seq != frame.seq
        assert list(s.console._early) == ["x"]
    finally:
        s.writer.close()


def test_tick_reads_the_terminal_itself(monkeypatch: pytest.MonkeyPatch) -> None:
    """No reader thread: a key in the terminal is in the queue as soon as the tick (`_read_keys`) or `go`
    (`_space_typed`) looks; one look reads a bounded amount, so a flood cannot hold the tick; a closed or an invalid
    terminal ends the reads without an exception."""
    none: Any = None
    lines: list[str] = []

    def make() -> tuple[Console, int]:
        console = Console(
            core=none,
            link=none,
            receiver=none,
            relay=none,
            writer=DiskWriterStub(),
            scorer=none,
            out=lines.append,
            run_id="c",
        )
        console.key_fd, w = os.pipe()
        return console, w

    console, w = make()
    r = console.key_fd
    assert r is not None
    try:
        os.write(w, b"x ")
        assert console._space_typed() and list(console._early) == ["x", " "]
        os.write(w, b" ")
        assert console._read_keys(0.0)[0] == "  "  # the tick's own read pulls too
        os.write(w, b"a" * 4000 + b" ")  # held or pasted keys, then SPACE: one look sees it
        assert console._space_typed()
        console._early.clear()
        os.write(w, b"a" * 5000)
        assert console._pull() == 4096  # bounded
        assert not console._space_typed() and len(console._early) == 5000
        console._early.clear()
        os.write(
            w, b"a" * 4095
        )  # a full terminal read: a SPACE may be behind it, the guard refuses
        assert console._space_typed()
        console._early.clear()
        os.write(w, b"z")  # something to read, so the read below is called
        with monkeypatch.context() as patch:  # an error that passes: the terminal is kept

            def blocked(*_: Any) -> bytes:
                raise BlockingIOError

            patch.setattr(os, "read", blocked)
            assert console._pull() == 0
        assert console._pull() == 1  # and the key is read at the next look
        assert console.key_fd == r and not lines
    finally:
        os.close(w)
    last = ""
    for _ in range(20):
        console._pull()
    while not console.keys.empty():
        last = console.keys.get()
    assert (
        console.key_fd is None and last == " " and "KEYBOARD LOST" in lines[0]
    )  # end of input: the stop key
    os.close(r)
    console.key_fd = r  # an invalid descriptor
    console._pull()
    assert console.key_fd is None and console.keys.get_nowait() == " " and len(lines) == 2


class DiskWriterStub:
    def event(self, *_: Any, **__: Any) -> None:
        pass
