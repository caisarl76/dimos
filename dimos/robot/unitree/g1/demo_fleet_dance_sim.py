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

"""Fleet dance, process-level simulation (fleet motion design P3/P5, plan Task 10; C4).

Real processes on loopback, run inside a network namespace by run-fleet-dance.sh: three
`dimos host` daemons (workstation, g1-222, g1-224, each with its own XDG dirs and TMPDIR), two
fake stock deploys (demo_sonic_fake_deploy), and the root `dimos run unitree-g1-sonic-dance-fleet`.
The harness talks to the robots only as a person and the workstation would: MCP on the
workstation, the executors' local endpoints. Faults are real: SIGKILL/SIGSTOP/SIGTERM of the
root, SIGKILL of the fleet module's worker, SIGSTOP of a robot's executor worker, and a cut or
a delay of robot 222's network link (iptables/tc on the one port that link uses). Every time
is measured from the fault, on this machine's clocks.

Safety: no process is signalled unless it is in a process tree this harness started; the fleet
worker is picked only from this run's log, this run's workstation Host tree, started after
this stack (select_fleet_pid).

    python -m dimos.robot.unitree.g1.demo_fleet_dance_sim --out DIR [--cases a,b]
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass, field
from functools import partial
import json
import os
from pathlib import Path
import random
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import traceback
from typing import Any

import numpy as np
import psutil
import requests

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
DIMOS = Path(sys.executable).with_name("dimos")
FIXTURES = HERE / "test_data" / "motion_player"
ROBOTS = ("222", "224")
BLUEPRINT = "unitree-g1-sonic-dance-fleet"
HOLD_TICKS = 100  # the executor's default hold_s (2.0 s) at 50 Hz
MUSIC_BYTES = 32 * 1024 * 1024  # about 3 min of 16-bit stereo 44.1 kHz: a real dance's music


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def wait_for(condition: Callable[[], Any], timeout: float, step: float = 0.005) -> float:
    """Wait for `condition`; returns the monotonic time it first held, or raises."""
    deadline = time.monotonic() + timeout
    while True:
        try:
            if condition():
                return time.monotonic()
        except (requests.RequestException, KeyError, TypeError):
            pass
        if time.monotonic() > deadline:
            raise TimeoutError(f"condition not met in {timeout} s")
        time.sleep(step)


# ---------------------------------------------------------------- kits and the fake deploy log


def make_kit(folder: Path) -> Path:
    """The robots' identical kit: the recorded fixtures, a music file and a stand-in helper."""
    (folder / "motion").mkdir(parents=True)
    (folder / "music").mkdir()
    (folder / "music_helper" / "build").mkdir(parents=True)
    for name in ("bad_hit", "catch_long", "wave_x3"):
        shutil.copy(FIXTURES / f"{name}.npz", folder / "motion" / f"{name}.npz")
    (folder / "music" / "wave_x3_x1.wav").write_bytes(b"RIFF" + os.urandom(MUSIC_BYTES - 4))
    helper = folder / "music_helper" / "build" / "dance_music"
    helper.write_text(f'#!/bin/sh\necho "$$ $*" >> "{folder}/music.log"\nexec sleep 600\n')
    helper.chmod(0o755)
    return folder


@dataclass
class DeployLog:
    """One fake deploy's receive log: <wall s> <kind> <fields>."""

    path: Path

    def lines(self, after_wall: float = 0.0) -> list[tuple[float, str, str]]:
        out = []
        for line in self.path.read_text().splitlines():
            parts = line.split(" ", 2)
            if len(parts) < 2:
                continue
            try:
                t = float(parts[0])
            except ValueError:
                continue
            if t >= after_wall:
                out.append((t, parts[1], parts[2] if len(parts) > 2 else ""))
        return out

    def poses(self, after_wall: float) -> list[tuple[float, int, str]]:
        """(wall time, frame, j0_sum) of each pose window after `after_wall`."""
        out = []
        for t, k, f in self.lines(after_wall):
            if k == "pose":
                fields = dict(part.split("=") for part in f.split())
                out.append((t, int(fields["frame"]), fields["j0_sum"]))
        return out

    def first_play_window(self, after_wall: float) -> float | None:
        """Receive time of the run's first play window: its first pose frame + the hold's ticks
        (the frame counter runs on across runs, one per window sent)."""
        poses = self.poses(after_wall)
        if not poses:
            return None
        target = poses[0][1] + HOLD_TICKS
        return next((t for t, frame, _ in poses if frame == target), None)

    def first_pose_change(self, after_wall: float) -> float | None:
        """Receive time of the first pose window whose pose differs from the hold's (the play
        window itself can still hold the start pose)."""
        poses = self.poses(after_wall)
        if not poses:
            return None
        return next((t for t, _, j0 in poses if j0 != poses[0][2]), None)

    def pose_mode_commands(self, after_wall: float) -> int:
        return sum(
            1 for _, k, f in self.lines(after_wall) if k == "command" and f.endswith("planner=0")
        )

    def planner_commands_after_last_pose(self, after_wall: float) -> list[float]:
        lines = self.lines(after_wall)
        poses = [i for i, (_, k, _) in enumerate(lines) if k == "pose"]
        tail = lines[poses[-1] + 1 :] if poses else lines
        return [t for t, k, f in tail if k == "command" and f.endswith("planner=1")]

    def max_gap(self, after_wall: float, until_wall: float) -> float:
        times = [t for t, _, _ in self.lines(after_wall) if t <= until_wall]
        return float(np.diff(times).max()) if len(times) > 1 else 0.0


# ---------------------------------------------------------------- the stack


@dataclass
class Stack:
    """Hosts, deploys and the root of one run; started fresh for every destructive case."""

    folder: Path
    executor: dict[str, Any] = field(default_factory=dict)  # extra executor config, all robots
    procs: dict[str, subprocess.Popen[Any]] = field(default_factory=dict)
    deploys: dict[str, DeployLog] = field(default_factory=dict)
    local: dict[str, str] = field(default_factory=dict)
    switches: dict[str, Path] = field(default_factory=dict)
    mcp_url: str = ""
    page_url: str = ""
    tmp: dict[str, Path] = field(default_factory=dict)  # short TMPDIRs (unix socket paths)
    isolate_222: bool = False  # robot 222 links only through its own workstation port
    link_222_port: int = 0
    started_at: float = 0.0  # time.time() when start() began

    def start(self) -> None:
        self.started_at = time.time()
        self.folder.mkdir(parents=True)
        env = {**os.environ, "PYTHONPATH": str(ROOT)}
        kit = make_kit(self.folder / "kit")
        profiles: dict[str, Any] = {}
        for robot in ROBOTS:
            ref, fb, local = free_port(), free_port(), free_port()
            self.deploys[robot] = DeployLog(self.folder / f"deploy-{robot}.log")
            self.procs[f"deploy-{robot}"] = subprocess.Popen(
                [sys.executable, "-m", "dimos.robot.unitree.g1.demo_sonic_fake_deploy",
                 "--reference-port", str(ref), "--feedback-port", str(fb),
                 "--log", str(self.deploys[robot].path)],
                env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT,
            )  # fmt: skip
            self.local[robot] = f"http://127.0.0.1:{local}"
            self.switches[robot] = self.folder / f"switches-{robot}.json"
            self.switches[robot].write_text("{}")
            profiles[robot] = {
                "ip": f"192.168.0.{robot}",
                "kit_dir": str(kit),
                "reference_port": ref,
                "feedback_endpoint": f"tcp://127.0.0.1:{fb}",
                "local_control_port": local,
                "music_iface": "lo",
            }
        (self.folder / "hosts.json").write_text(json.dumps(profiles, indent=2) + "\n")
        env["G1_SONIC_HOSTS_FILE"] = str(self.folder / "hosts.json")
        ports = {"workstation": free_port(), **{f"g1-{r}": free_port() for r in ROBOTS}}
        self.link_222_port = free_port()
        ws_listen = f"tcp/127.0.0.1:{ports['workstation']}"
        if self.isolate_222:
            ws_listen += f",tcp/127.0.0.1:{self.link_222_port}"
        for name, port in ports.items():
            root = self.folder / name
            (root / "state").mkdir(parents=True)
            self.tmp[name] = Path(tempfile.mkdtemp(prefix=f"fd-{name}-", dir="/tmp"))
            (root / "run").mkdir(mode=0o700)
            ws = name == "workstation"
            host_env = {
                **env,
                "XDG_STATE_HOME": str(root / "state"),
                "XDG_RUNTIME_DIR": str(root / "run"),
                "TMPDIR": str(self.tmp[name]),
                "HOST__NAME": name,
                "HOST__LISTEN": ws_listen if ws else f"tcp/127.0.0.1:{port}",
                "HOST__CONNECT": "" if ws else f"tcp/127.0.0.1:{self.connect_port(name, ports)}",
                # Isolated: no robot dials a Host it only heard of (one link per robot).
                "HOST__GOSSIP": "true" if ws or not self.isolate_222 else "false",
                "HOST__SINGLE_RUN": "false" if ws else "true",
                "HOST__AUTODISCOVERY": "false",
                "N_WORKERS": "6" if ws else "2",
            }
            with (root / "host.log").open("wb") as log:
                self.procs[name] = subprocess.Popen(
                    [str(DIMOS), "host", "start", "-f"], env=host_env, stdout=log, stderr=log
                )
        for name in ports:
            path = self.folder / name / "run/dimos/host.json"
            wait_for(path.exists, 60.0, 0.1)
        mcp_port, page_port = free_port(), free_port()
        self.mcp_url = f"http://127.0.0.1:{mcp_port}/mcp"
        self.page_url = f"http://127.0.0.1:{page_port}/"
        command = [str(DIMOS), "--simulation", "mujoco", "run", BLUEPRINT,
                   "--mcpserver.port", str(mcp_port),
                   "--sonicfleetdancepage.port", str(page_port)]  # fmt: skip
        for robot in ROBOTS:
            ns = f"g1_{robot}/sonicmotionexecutor"
            command += [f"--{ns}.sync_test_switches", str(self.switches[robot])]
            for key, value in self.executor.items():
                command += [f"--{ns}.{key}", str(value)]
        ws_root = self.folder / "workstation"
        root_env = {
            **env,
            "XDG_STATE_HOME": str(ws_root / "state"),
            "XDG_RUNTIME_DIR": str(ws_root / "run"),
            "ROBOT_IPS": ",".join(f"192.168.0.{r}" for r in ROBOTS),
        }
        with (self.folder / "root.log").open("wb") as log:
            self.procs["root"] = subprocess.Popen(command, env=root_env, stdout=log, stderr=log)
        wanted = {f"g1_{r}__play_motion" for r in ROBOTS}
        wait_for(lambda: self.root_alive() and self.tools() >= wanted, 300.0, 0.5)
        for robot in ROBOTS:
            wait_for(partial(self.engage, robot), 30.0, 0.3)

    def stop(self) -> None:
        tree: list[psutil.Process] = []  # everything this stack started, before it shuts down
        for started in self.procs.values():
            try:
                top = psutil.Process(started.pid)
                tree += [top, *top.children(recursive=True)]
            except psutil.NoSuchProcess:
                pass
        for name in ("root", "workstation", *[f"g1-{r}" for r in ROBOTS]):
            proc = self.procs.get(name)
            if proc is not None and proc.poll() is None:
                proc.send_signal(signal.SIGCONT)
                proc.terminate()
        deadline = time.monotonic() + 25.0  # then the leftovers are killed (bounded stop)
        for name, proc in self.procs.items():
            if name.startswith("deploy"):
                continue
            try:
                proc.wait(max(0.1, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                self.kill_tree(proc.pid)
        for name, proc in self.procs.items():
            if name.startswith("deploy"):
                proc.terminate()
                proc.wait(5)
        _, alive = psutil.wait_procs(tree, timeout=10.0)
        for proc in alive:  # a child that outlived its Host
            try:
                proc.kill()
            except psutil.NoSuchProcess:
                pass
        psutil.wait_procs(alive, timeout=5.0)
        for path in self.tmp.values():
            shutil.rmtree(path, ignore_errors=True)

    @staticmethod
    def kill_tree(pid: int) -> None:
        try:
            procs = [psutil.Process(pid), *psutil.Process(pid).children(recursive=True)]
        except psutil.NoSuchProcess:
            return
        for proc in procs:
            try:
                proc.kill()
            except psutil.NoSuchProcess:
                pass

    # -- the person's and the workstation's views

    def mcp(self, method: str, params: dict[str, Any] | None = None) -> Any:
        reply = requests.post(
            self.mcp_url,
            json={"jsonrpc": "2.0", "id": 1, "method": method, "params": params or {}},
            timeout=60,
        )
        reply.raise_for_status()
        return reply.json()["result"]

    def tools(self) -> set[str]:
        try:
            return {t["name"] for t in self.mcp("tools/list")["tools"]}
        except requests.RequestException:
            return set()

    def call(self, tool: str, **arguments: Any) -> str:
        result = self.mcp("tools/call", {"name": tool, "arguments": arguments})
        return "".join(part.get("text", "") for part in result["content"])

    def post(self, robot: str, action: str) -> str:
        reply = requests.post(self.local[robot] + action, timeout=10)
        return str(reply.json()["text"])

    def connect_port(self, host: str, ports: dict[str, int]) -> int:
        return self.link_222_port if self.isolate_222 and host == "g1-222" else ports["workstation"]

    def root_alive(self) -> bool:
        if self.procs["root"].poll() is not None:
            raise RuntimeError(f"the root exited; see {self.folder / 'root.log'}")
        return True

    def engage(self, robot: str) -> bool:
        return self.post(robot, "/engage").startswith(("Engaged", "Already"))

    def leaving(self, robot: str) -> bool:
        return bool(self.status(robot)["leaving"] != "")

    def idle(self, robot: str) -> bool:
        return bool(self.status(robot)["state"] == "idle")

    def status(self, robot: str) -> dict[str, Any]:
        body: dict[str, Any] = requests.get(self.local[robot] + "/status", timeout=10).json()
        return body

    def ended(self, robot: str, timeout: float = 90.0) -> dict[str, Any]:
        wait_for(
            lambda: self.status(robot)["state"] == "idle" and self.status(robot)["last"],
            timeout,
            0.05,
        )
        last: dict[str, Any] = self.status(robot)["last"]
        return last

    def fragment_tree(self, host: str) -> list[psutil.Process]:
        tree = []
        for child in psutil.Process(self.procs[host].pid).children():
            try:
                if any("spawn_main" in part or "forkserver" in part for part in child.cmdline()):
                    tree += [child, *child.children(recursive=True)]
            except psutil.NoSuchProcess:
                pass
        return tree

    def executor_process(self, robot: str) -> psutil.Process:
        """The one process of robot's Host tree that listens on the robot's reference port."""
        ref = json.loads((self.folder / "hosts.json").read_text())[robot]["reference_port"]
        found = [
            proc
            for proc in self.fragment_tree(f"g1-{robot}")
            if any(
                c.status == psutil.CONN_LISTEN and c.laddr and c.laddr.port == ref
                for c in proc.net_connections(kind="tcp")
            )
        ]
        if len(found) != 1:
            raise LookupError(f"robot {robot}: {len(found)} processes listen on port {ref}")
        return found[0]

    def link_222_processes(self) -> list[tuple[int, int, int]]:
        """Robot 222 Host router's TCP links as (pid, local port, remote port)."""
        host = psutil.Process(self.procs["g1-222"].pid)
        return [
            (host.pid, c.laddr.port, c.raddr.port)
            for c in host.net_connections(kind="tcp")
            if c.raddr
        ]

    def executor_workers(self, robot: str) -> list[psutil.Process]:
        """The processes of robot's Host fragment (its executor lives there alone)."""
        return self.fragment_tree(f"g1-{robot}")

    def run_id(self) -> str:
        """This stack's run id, from the root's run registry (this stack's own XDG state)."""
        entries = list((self.folder / "workstation" / "state" / "dimos" / "runs").glob("*.json"))
        if len(entries) != 1:
            raise LookupError(f"expected one run in this stack's registry, found {len(entries)}")
        return str(json.loads(entries[0].read_text())["run_id"])

    def fleet_worker_pid(self) -> int:
        """The fleet module's worker: logged in this run's log, inside this stack's workstation
        Host tree, started after this stack. Anything else, or two candidates, raises."""
        log = ROOT / "logs" / self.run_id() / "main.jsonl"
        pids = [
            int(json.loads(line)["pid"])
            for line in log.read_text(errors="replace").splitlines()
            if "Fleet module started" in line
        ]
        tree = {
            p.pid: p.create_time()
            for p in psutil.Process(self.procs["workstation"].pid).children(recursive=True)
        }
        return select_fleet_pid(pids, tree, self.started_at)

    def switch(self, robot: str, **values: Any) -> None:
        self.switches[robot].write_text(json.dumps(values))

    def sync_dirs(self) -> int:
        return sum(len(list(self.tmp[f"g1-{r}"].glob("motion-sync-*"))) for r in ROBOTS)


def select_fleet_pid(log_pids: list[int], tree: dict[int, float], since: float) -> int:
    """The one pid that this run's log names, that is in this stack's workstation tree, and
    that started after `since`; LookupError for none or several."""
    found = {pid for pid in log_pids if pid in tree and tree[pid] >= since}
    if len(found) != 1:
        raise LookupError(f"fleet worker not identified: candidates {sorted(found)}")
    return found.pop()


@contextmanager
def stack(out: Path, name: str, isolate_222: bool = False, **executor: Any) -> Iterator[Stack]:
    s = Stack(out / "stacks" / name, executor, isolate_222=isolate_222)
    try:
        s.start()
        yield s
    finally:
        s.stop()


def first_leaving(s: Stack, t0: float, timeout: float = 5.0) -> dict[str, float]:
    """Seconds from t0 to the first status of each robot that shows `leaving`; all robots are
    read in each pass, so one robot's time does not wait on the other's."""
    seen: dict[str, float] = {}
    deadline = time.monotonic() + timeout
    while len(seen) < len(ROBOTS) and time.monotonic() < deadline:
        for robot in ROBOTS:
            if robot not in seen:
                try:
                    if s.leaving(robot):
                        seen[robot] = round(time.monotonic() - t0, 3)
                except requests.RequestException:
                    pass
        time.sleep(0.002)
    if len(seen) < len(ROBOTS):
        raise TimeoutError(f"leaving not seen on {sorted(set(ROBOTS) - set(seen))}")
    return seen


def both_play(s: Stack, timeout: float = 20.0) -> float:
    return wait_for(lambda: all(s.status(r)["state"] == "play" for r in ROBOTS), timeout, 0.01)


def run_done(s: Stack, timeout: float = 60.0) -> None:
    wait_for(lambda: "sync run" not in s.call("fleet_motion_status") or ": done" in
             s.call("fleet_motion_status"), timeout, 0.2)  # fmt: skip


# ---------------------------------------------------------------- cases


def _ending(s: Stack, robot: str, t_fault_wall: float, stop_entered_s: float) -> dict[str, Any]:
    """The ending's three times from the fault, and its verdict."""
    last = s.ended(robot)
    planner = s.deploys[robot].planner_commands_after_last_pose(t_fault_wall)
    return {
        "stop_entered_s": round(stop_entered_s, 3),
        "first_planner_command_s": round(planner[0] - t_fault_wall, 3) if planner else None,
        "planner_commands": len(planner),
        "end_reason": last["end_reason"],
        "confirmed": last["confirmed"],
        "verdict": last["text"],
    }


def case_root_kill_play(out: Path) -> dict[str, Any]:
    """P3 a: SIGKILL of the root in play; the heartbeat expires; the ordinary stop."""
    results: dict[str, Any] = {}
    for motion in ("bad_hit", "catch_long"):
        with stack(out, f"root_kill_{motion}") as s:
            s.call("g1_222__play_motion", name=motion, music=False)
            wait_for(lambda: s.status("222")["state"] == "play", 20.0)
            time.sleep(2.0)
            t_wall, t0 = time.time(), time.monotonic()
            s.procs["root"].kill()
            t_stop = wait_for(lambda: s.status("222")["leaving"] != "", 5.0, 0.002)
            results[motion] = _ending(s, "222", t_wall, t_stop - t0)
            results[motion]["leaving"] = s.status("222")["last"]["end_reason"]
    passed = all(
        r["stop_entered_s"] <= 1.2
        and r["end_reason"] == "heartbeat_expired"
        and r["confirmed"]
        and r["planner_commands"] == 5
        for r in results.values()
    )
    return {"passed": passed, **results}


def case_root_pause(out: Path) -> dict[str, Any]:
    """P3 b: SIGSTOP of the root 1.5 s in play, then SIGCONT."""
    with stack(out, "root_pause") as s:
        s.call("g1_222__play_motion", name="bad_hit", music=False)
        wait_for(lambda: s.status("222")["state"] == "play", 20.0)
        time.sleep(1.0)
        t_wall, t0 = time.time(), time.monotonic()
        s.procs["root"].send_signal(signal.SIGSTOP)
        t_stop = wait_for(lambda: s.status("222")["leaving"] != "", 5.0, 0.002)
        time.sleep(max(0.0, 1.5 - (time.monotonic() - t0)))
        s.procs["root"].send_signal(signal.SIGCONT)
        ending = _ending(s, "222", t_wall, t_stop - t0)
        t_end = time.time()
        time.sleep(10.0)
        later = s.deploys["222"].pose_mode_commands(t_end)
    passed = (
        ending["stop_entered_s"] <= 1.2
        and ending["end_reason"] == "heartbeat_expired"
        and ending["planner_commands"] == 5
        and later == 0
    )
    return {"passed": passed, **ending, "pose_mode_commands_in_10_s_after": later}


def case_root_stop_midplay(out: Path) -> dict[str, Any]:
    """P3 f: the root's orderly stop (SIGTERM, what `dimos stop` sends) in play."""
    with stack(out, "root_stop") as s:
        s.call("g1_222__play_motion", name="bad_hit", music=False)
        wait_for(lambda: s.status("222")["state"] == "play", 20.0)
        time.sleep(1.0)
        executor = s.executor_process("222")
        workers = s.executor_workers("222")
        t_wall = time.time()
        s.procs["root"].terminate()
        executor_exit = tree_exit = None
        deadline = time.time() + 60.0
        while time.time() < deadline and tree_exit is None:
            if executor_exit is None and not _alive(executor):
                executor_exit = time.time()
            if not any(_alive(w) for w in workers):
                tree_exit = time.time()
            time.sleep(0.005)
        planner = s.deploys["222"].planner_commands_after_last_pose(t_wall)
    passed = executor_exit is not None and len(planner) == 5 and planner[-1] <= executor_exit
    return {
        "passed": passed,
        "executor_pid": executor.pid,
        "planner_commands": len(planner),
        "last_planner_command_s": round(planner[-1] - t_wall, 3) if planner else None,
        "executor_exited_s": round(executor_exit - t_wall, 3) if executor_exit else None,
        "fragment_tree_exited_s": round(tree_exit - t_wall, 3) if tree_exit else None,
    }


def case_fleet_worker_kill(out: Path) -> dict[str, Any]:
    """P4 f4: the fleet module's worker is killed in a sync run; the root lives."""
    with stack(out, "fleet_worker_kill") as s:
        reply = s.call("play_motion_all", name="catch_long", music=False)
        both_play(s)
        time.sleep(1.0)
        pid = s.fleet_worker_pid()
        t0 = time.monotonic()
        os.kill(pid, signal.SIGKILL)
        stops = first_leaving(s, t0)
        ends = {r: s.ended(r)["end_reason"] for r in ROBOTS}
    passed = all(e == "fleet_lost" for e in ends.values()) and max(stops.values()) <= 1.5
    return {"passed": passed, "reply": reply, "stop_entered_s": stops, "end_reasons": ends}


def case_sync_start_x10(out: Path) -> dict[str, Any]:
    """P5: ten synchronized starts; first play messages and the start error per robot."""
    rows: list[dict[str, Any]] = []
    with stack(out, "sync_start") as s:
        for i in range(10):
            t_wall = time.time()
            reply = s.call("play_motion_all", name="wave_x3", music_robot="222")
            errors: dict[str, float] = {}

            def playing(errors: dict[str, float] = errors) -> bool:
                for r in ROBOTS:
                    st = s.status(r)
                    if st["state"] == "play" and st["start_error_s"] is not None:
                        errors[r] = float(st["start_error_s"])
                return len(errors) == len(ROBOTS)

            wait_for(playing, 20.0, 0.02)
            time.sleep(0.5)
            windows = {r: s.deploys[r].first_play_window(t_wall) for r in ROBOTS}
            changes = {r: s.deploys[r].first_pose_change(t_wall) for r in ROBOTS}
            s.call("stop_motion_all")
            for r in ROBOTS:
                s.ended(r)
            run_done(s)
            rows.append({
                "run": i,
                "reply": reply[:60],
                "first_play_window_skew_ms": _skew_ms(windows),
                "first_pose_change_skew_ms": _skew_ms(changes),
                "start_error_ms": {r: round(1000 * e, 3) for r, e in errors.items()},
            })  # fmt: skip
    passed = all(
        row["first_play_window_skew_ms"] is not None
        and row["first_play_window_skew_ms"] <= 10.0
        and all(abs(e) <= 2.0 for e in row["start_error_ms"].values())
        for row in rows
    )
    return {"passed": passed, "runs": rows}


def _skew_ms(times: dict[str, float | None]) -> float | None:
    a, b = times["222"], times["224"]
    return None if a is None or b is None else round(1000 * abs(a - b), 3)


def _alive(proc: psutil.Process) -> bool:
    try:
        return bool(proc.is_running() and proc.status() != psutil.STATUS_ZOMBIE)
    except psutil.NoSuchProcess:
        return False


def _stall(s: Stack, robot: str, seconds: float) -> None:
    workers = s.executor_workers(robot)
    for w in workers:
        w.suspend()
    time.sleep(seconds)
    for w in workers:
        w.resume()


def case_stall_100ms(out: Path) -> dict[str, Any]:
    """P5: 100 ms SIGSTOP of 222's executor worker: lag shows it, out_of_sync after 1 s, the
    show goes on (drift_action warn)."""
    with stack(out, "stall_100") as s:
        s.call("play_motion_all", name="catch_long", music=False)
        both_play(s)
        time.sleep(1.0)
        _stall(s, "222", 0.1)
        t_end = time.monotonic()
        marks: dict[str, float] = {}  # first time each mark was seen, polling every 50 ms
        while time.monotonic() - t_end < 3.0 and "out_of_sync" not in marks:
            text = s.call("fleet_motion_status")
            for mark in ("(drift)", "(out_of_sync)"):
                if mark in text:
                    marks.setdefault(mark.strip("()"), time.monotonic() - t_end)
            time.sleep(0.05)
        st = s.status("222")
        t_marked = marks.get("out_of_sync")
        still = all(s.status(r)["state"] == "play" and s.status(r)["leaving"] == "" for r in ROBOTS)
        s.call("stop_motion_all")
        for r in ROBOTS:
            s.ended(r)
    lag, lag_max = float(st["lag_s"]), float(st["lag_max_s"])
    passed = (
        abs(lag - 0.1) <= 0.02
        and abs(lag_max - 0.1) <= 0.02
        and t_marked is not None
        and 0.9 <= t_marked <= 1.6  # the 1.0 s rule, seen through 10 Hz reads and 50 ms polls
        and still
    )
    return {
        "passed": passed,
        "lag_s": round(lag, 4),
        "lag_max_s": round(lag_max, 4),
        "observed_after_stall_end_s": {k: round(v, 2) for k, v in marks.items()},
        "how": "first sight in fleet_motion_status, polled every 50 ms from the stall's end",
        "show_went_on": still,
    }


def case_stall_300ms_x10(out: Path) -> dict[str, Any]:
    """P5: 300 ms stall, ten times at random poll phases: the fleet stops the run each time."""
    rows: list[dict[str, Any]] = []
    with stack(out, "stall_300") as s:
        for i in range(10):
            s.call("play_motion_all", name="catch_long", music=False)
            both_play(s)
            time.sleep(0.5 + random.uniform(0.0, 0.1))
            t0 = time.monotonic()
            _stall(s, "222", 0.3)
            try:
                stopped = wait_for(lambda: s.status("224")["leaving"] != "", 3.0, 0.01) - t0
            except TimeoutError:
                stopped = None
            ends = {r: s.ended(r)["end_reason"] for r in ROBOTS}
            run_done(s)
            why = s.call("fleet_motion_status")
            rows.append({
                "run": i,
                "other_stopped_s": stopped and round(stopped, 3),
                "ends": ends,
                "fleet_status": why[why.find("sync run"):][:160],
            })  # fmt: skip
    passed = all(
        row["other_stopped_s"] is not None
        and all(e == "stopped_by_request" for e in row["ends"].values())
        and "ran late" in row["fleet_status"]
        for row in rows
    )
    return {"passed": passed, "runs": rows}


def case_clock_offset(out: Path) -> dict[str, Any]:
    """P5: a 15 ms pair offset (sim switch on 224's clock probe): the run is refused."""
    with stack(out, "clock_offset") as s:
        s.switch("224", clock_offset_s=0.015)
        reply = s.call("play_motion_all", name="wave_x3", music=False)
        moved = any(s.deploys[r].pose_mode_commands(0.0) for r in ROBOTS)
    passed = reply.startswith("Clock check failed") and "222-224" in reply and not moved
    return {"passed": passed, "reply": reply}


def case_prepare_cancel_x50(out: Path) -> dict[str, Any]:
    """C3.1 review: 50 prepare+cancel cycles leave no private copy behind and never delay
    the 50 Hz idle stream."""
    with stack(out, "prepare_cancel") as s:
        before = s.sync_dirs()
        t_wall = time.time()
        replies = []
        setup_s = []
        for _ in range(50):
            t0 = time.monotonic()
            replies.append(s.call("play_motion_all", name="wave_x3", music_robot="222")[:40])
            setup_s.append(time.monotonic() - t0)
            s.call("stop_motion_all")
            for r in ROBOTS:
                wait_for(partial(s.idle, r), 10.0, 0.02)
            run_done(s)
        t_end = time.time()
        time.sleep(1.0)
        after = s.sync_dirs()
        gaps = {r: round(1000 * s.deploys[r].max_gap(t_wall, t_end), 1) for r in ROBOTS}
        moved = any(s.deploys[r].pose_mode_commands(t_wall) for r in ROBOTS)
    started = sum(1 for r in replies if r.startswith("Synchronized run"))
    passed = after == before == 0 and max(gaps.values()) <= 40.0 and not moved and started == 50
    return {
        "passed": passed,
        "private_dirs_before_after": [before, after],
        "idle_stream_max_gap_ms": gaps,
        "runs_set_up": started,
        "pose_mode_commands": moved,
        "music_bytes": MUSIC_BYTES,
        "play_motion_all_s": {
            "median": round(float(np.median(setup_s)), 3),
            "max": round(max(setup_s), 3),
        },
    }


def _isolated(s: Stack) -> dict[str, Any]:
    """Robot 222's Host router reaches the rest only through link_222_port: every one of its TCP
    links either dials that port or comes from a process of 222's own tree (its fragments)."""
    own = {p.pid for p in [psutil.Process(s.procs["g1-222"].pid), *s.fragment_tree("g1-222")]}
    owner = {c.laddr.port: c.pid for c in psutil.net_connections(kind="tcp") if c.laddr}
    outside = []
    for _, local, remote in s.link_222_processes():
        if remote == s.link_222_port:
            continue
        if owner.get(remote) not in own:
            outside.append((local, remote, owner.get(remote)))
    return {"isolated": not outside, "links_outside": outside}


def _sh(*command: str) -> None:
    subprocess.run(command, check=True, capture_output=True)


def _net_fault(s: Stack, kind: str) -> Callable[[], None]:
    """Cut (iptables DROP) or delay (tc netem 500 ms each way) robot 222's link; the undo."""
    port = str(s.link_222_port)
    if kind == "cut":
        rules = [["INPUT", "-p", "tcp", "--dport", port], ["INPUT", "-p", "tcp", "--sport", port]]
        for rule in rules:
            _sh("iptables", "-I", *rule, "-j", "DROP")

        def undo() -> None:
            for rule in rules:
                _sh("iptables", "-D", *rule, "-j", "DROP")

        return undo
    _sh("tc", "qdisc", "add", "dev", "lo", "root", "handle", "1:", "prio", "bands", "4")
    _sh(
        "tc",
        "qdisc",
        "add",
        "dev",
        "lo",
        "parent",
        "1:4",
        "handle",
        "40:",
        "netem",
        "delay",
        "500ms",
    )
    for side in ("dport", "sport"):
        _sh("tc", "filter", "add", "dev", "lo", "parent", "1:", "protocol", "ip", "prio", "1",
            "u32", "match", "ip", side, port, "0xffff", "flowid", "1:4")  # fmt: skip
    return lambda: _sh("tc", "qdisc", "del", "dev", "lo", "root")


def _net_case(out: Path, kind: str) -> dict[str, Any]:
    with stack(out, f"net_{kind}", isolate_222=True) as s:
        link = _isolated(s)
        if not link["isolated"]:
            return {"passed": False, **link}
        s.call("play_motion_all", name="catch_long", music=False)
        both_play(s)
        time.sleep(1.0)
        t_wall, t0 = time.time(), time.monotonic()
        undo = _net_fault(s, kind)
        try:
            stops = first_leaving(s, t0)
            ending = _ending(s, "222", t_wall, stops["222"])
            other = s.ended("224")["end_reason"]
            beats = s.status("222")["heartbeat_expiries"]
        finally:
            undo()
        time.sleep(2.0)  # late answers and redials settle
        run_done(s)
        again = s.call("play_motion_all", name="catch_long", music=False)
        both_play(s)
        s.call("stop_motion_all")
        for r in ROBOTS:
            s.ended(r)
    limit_222 = 1.2 if kind == "cut" else 2.0
    passed = (
        stops["222"] <= limit_222
        and stops["224"] <= 1.5
        and ending["end_reason"] != "completed"
        and ending["planner_commands"] == 5
        and ending["confirmed"]
        and other == "stopped_by_request"
        and (kind == "cut" or beats == 0)  # a delay keeps the heartbeat fresh
        and again.startswith("Synchronized run")
    )
    return {
        "passed": passed,
        **link,
        "stop_entered_s": stops,
        "robot_222": ending,
        "robot_224_end_reason": other,
        "robot_222_heartbeat_expiries": beats,
        "next_run_after_repair": again[:60],
    }


def case_net_cut_222(out: Path) -> dict[str, Any]:
    """Robot 222's link to the workstation is cut (iptables DROP on its one port) in a sync
    run: 222 stops by itself (heartbeat or lease), the fleet stops 224, repair works."""
    return _net_case(out, "cut")


def case_net_delay_222(out: Path) -> dict[str, Any]:
    """500 ms each way on robot 222's link: the fleet's calls time out (0.3 s) and their answers
    arrive late; the fleet stops 224 by its link-lost rule; 222 stops by itself (its lease runs
    out, the heartbeat stays fresh); repair works. Records which of the two ended 222."""
    return _net_case(out, "delay")


def _shot(s: Stack, path: Path) -> bool:
    """Headless Chrome in this namespace, with a throwaway profile, saves the page."""
    profile = Path(tempfile.mkdtemp(prefix="fd-chrome-", dir="/tmp"))
    try:
        subprocess.run(
            ["google-chrome", "--headless=new", "--no-sandbox", "--disable-gpu",
             f"--user-data-dir={profile}", "--window-size=1100,700",
             "--virtual-time-budget=1500", f"--screenshot={path}", s.page_url],
            check=True, capture_output=True, timeout=60,
        )  # fmt: skip
    finally:
        shutil.rmtree(profile, ignore_errors=True)
    return path.is_file() and path.stat().st_size > 0


def case_page_shots(out: Path) -> dict[str, Any]:
    """Plan Task 11: the fleet page idle, in a sync run, and with robot 222's link cut."""
    folder = out / "page"
    folder.mkdir(exist_ok=True)
    shots = {}
    with stack(out, "page_shots", isolate_222=True) as s:
        requests.get(s.page_url + "api/fleet?refresh=1", timeout=30)
        shots["idle"] = _shot(s, folder / "idle.png")
        s.call("play_motion_all", name="wave_x3", music_robot="224")
        both_play(s)
        time.sleep(1.0)
        shots["sync_run"] = _shot(s, folder / "sync_run.png")
        undo = _net_fault(s, "cut")
        try:
            first_leaving(s, time.monotonic())
            time.sleep(0.5)
            shots["link_cut"] = _shot(s, folder / "link_cut.png")
        finally:
            undo()
        state = requests.get(s.page_url + "api/fleet", timeout=30).json()
        (folder / "fleet_state_after_cut.json").write_text(json.dumps(state, indent=2) + "\n")
        for r in ROBOTS:
            s.ended(r)
    return {"passed": all(shots.values()), "shots": shots, "folder": str(folder)}


CASES: dict[str, Callable[[Path], dict[str, Any]]] = {
    "page_shots": case_page_shots,
    "net_cut_222": case_net_cut_222,
    "net_delay_222": case_net_delay_222,
    "clock_offset": case_clock_offset,
    "sync_start_x10": case_sync_start_x10,
    "prepare_cancel_x50": case_prepare_cancel_x50,
    "stall_100ms": case_stall_100ms,
    "stall_300ms_x10": case_stall_300ms_x10,
    "fleet_worker_kill": case_fleet_worker_kill,
    "root_kill_play": case_root_kill_play,
    "root_pause": case_root_pause,
    "root_stop_midplay": case_root_stop_midplay,
}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--cases", default=",".join(CASES))
    args = parser.parse_args()

    # The launcher's timeout sends SIGTERM to this process and then to its whole group: leave
    # once, through the stacks' cleanup, and let no second SIGTERM cut that cleanup short.
    def leave(*_: Any) -> None:
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        sys.exit(143)

    signal.signal(signal.SIGTERM, leave)
    args.out.mkdir(parents=True, exist_ok=True)
    results: dict[str, Any] = {}
    for name in args.cases.split(","):
        started = time.monotonic()
        try:
            results[name] = CASES[name](args.out)
        except Exception as error:
            results[name] = {"passed": False, "error": repr(error), "trace": traceback.format_exc()}
        except SystemExit:
            results[name] = {"passed": False, "error": "stopped by SIGTERM (timeout)"}
            (args.out / "results.json").write_text(json.dumps(results, indent=2) + "\n")
            raise
        results[name]["duration_s"] = round(time.monotonic() - started, 1)
        print(f"{name}: {'PASS' if results[name]['passed'] else 'FAIL'}", flush=True)
        (args.out / "results.json").write_text(json.dumps(results, indent=2) + "\n")
    return 0 if all(r["passed"] for r in results.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
