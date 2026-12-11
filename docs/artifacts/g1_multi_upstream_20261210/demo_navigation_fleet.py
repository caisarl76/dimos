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

"""Fleet sim (S3): the public fleet blueprint on stand-in Hosts with the real sim pair.

Everything runs in one loopback-only namespace (run_fleet.sh, spec 6.6). Per robot: the
MuJoCo worker and the native SONIC controller on the robot's DDS domain and sim ports
(hosts-sim.json). Hosts are processes: the workstation Host and stand-in Host g1-<id>, each
with its own XDG dirs. The root is `dimos run unitree-g1-sonic-navigation-fleet-agentic
--disable agent`: the fleet with each robot's skills and the McpServer, no LLM (the LLM needs
the internet; spec 6.6). The harness is the operator (begin/end on the execution module's
RPC, zero teleop) and the scripted MCP client (g1_<id>__walk_to).

As in the two-host stage, recorded MID360 payloads replay through the sender's DDS reads, so
PointLIO cannot follow the robot: for the goal cases the harness pauses PointLIO and the
CostMapper worker and publishes their outputs from MuJoCo truth, in the robot's namespace
frames (g1_<id>/odom, g1_<id>/mid360_link).
"""

from __future__ import annotations

import argparse
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
from typing import Any

import numpy as np
import psutil
import zmq

HERE = Path(__file__).resolve().parent
TWO_HOST = HERE.parent / "g1_navigation_sonic_20261013"
ROOT = HERE.parents[2]
sys.path.insert(0, str(TWO_HOST))

from demo_navigation_sim import PhysicsProof, isolated, native_command, native_env, yaw
import demo_navigation_two_host as two_host

from dimos.agents.mcp.mcp_adapter import McpAdapter
from dimos.constants import LOG_DIR
from dimos.core.global_config import global_config
from dimos.core.rpc_client import RPCClient
from dimos.core.transport_factory import make_transport
from dimos.hosted.heartbeat import subscribe_root_heartbeat
from dimos.hosted.protocol import run_module_rpc_name
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.protocol.service.zenohservice import default_session_pool
from dimos.robot.unitree.g1.deploy.sonic_navigation.pc2_tools.walk_agent import sampler_client
from dimos.robot.unitree.g1.deploy.sonic_navigation.workstation.peer_host import (
    synthetic_grid,
    truth_sensor_pose,
)
from dimos.robot.unitree.g1.deploy.sonic_navigation.workstation.walk_harness import (
    CASES,
    GOAL_TOLERANCE_M,
)
from dimos.robot.unitree.g1.sonic_execution_module import SonicExecutionModule
from dimos.robot.unitree.g1.sonic_navigation import NavigationInput
from dimos.robot.unitree.g1.sonic_navigation_mount import torso_to_mid360
from dimos.robot.unitree.g1.sonic_reference import encode_command

DIMOS = Path(sys.executable).with_name("dimos")
BLUEPRINT = "unitree-g1-sonic-navigation-fleet-agentic"
MCP_URL = "http://127.0.0.1:9990/mcp"
STOP_LIMIT_S = 2.0  # S3 (c)(d)(e)(g): kill/stop/drop -> last non-zero walk command
CLEANUP_LIMIT_S = 90.0  # S3 (f): root kill -> fragment process tree gone
GOAL_M, GOAL_S = 1.0, CASES["goal_1m"].seconds  # the walk harness goal_1m
WALK_M = 2.0  # walk_to of the agent and stop cases, as the two-host agent case
REVISION_FILE = ".fleet-revision"  # written into the h100 mirror by the sync step
HOST_PORTS = {"a": 7450, "b": 7460}  # workstation Host; robot Hosts follow
# Reference packets: 7-byte topic, 1280-byte JSON header, then the payload (sonic_navigation.py).
PAYLOAD = 7 + 1280
PLANNER = struct.Struct("<i8f")  # mode, movement xyz, facing xyz, speed, height
COMMAND = struct.Struct("<BBBi")  # start, stop, planner, navigation_control (1 rearm, 2 end)
IDLE_FACING_RAD = 0.02  # a held heading; a turn in place is mode 0 with a moving facing


def decode_reference(packet: bytes) -> dict[str, Any] | None:
    """The fields of a planner packet, or the navigation action of a command packet."""
    topic, payload = packet[:7], packet[PAYLOAD:]
    if topic == b"planner" and len(payload) >= PLANNER.size:
        mode, *values = PLANNER.unpack_from(payload)
        return {
            "topic": "planner",
            "mode": mode,
            "movement": values[0:3],
            "facing": values[3:6],
            "speed": values[6],
        }
    if topic == b"command" and len(payload) >= COMMAND.size:
        control = COMMAND.unpack_from(payload)[3]
        return {"topic": "command", "action": {1: "rearm", 2: "end"}.get(control, control)}
    return None  # a mode-only command (operator start) or another topic


def idle_rows(rows: list[dict[str, Any]]) -> dict[str, Any]:
    """Idle after a stop: no planner packet at all, or only IDLE packets (mode 0, zero movement
    and speed) holding one heading (facing within IDLE_FACING_RAD of the first)."""
    planner = [r for r in rows if r["topic"] == "planner"]
    still = all(r["mode"] == 0 and r["speed"] == 0 and not any(r["movement"]) for r in planner)
    first = planner[0]["facing"] if planner else None
    spread = max(
        (
            abs(
                math.remainder(
                    math.atan2(r["facing"][1], r["facing"][0]) - math.atan2(first[1], first[0]),
                    2 * math.pi,
                )
            )
            for r in planner
        ),
        default=0.0,
    )
    return {
        "planner_packets": len(planner),
        "walk_packets": sum(r["mode"] == 1 for r in planner),
        "max_speed": max((r["speed"] for r in planner), default=0.0),
        "facing_spread_rad": spread,
        "idle": still and spread < IDLE_FACING_RAD,
    }


def port(endpoint: str) -> int:
    return int(endpoint.rsplit(":", 1)[1])


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def revision() -> str | None:
    """The commit of this tree: the sync step's REVISION_FILE on h100 (no git dir there),
    else git."""
    if (ROOT / REVISION_FILE).exists():
        return (ROOT / REVISION_FILE).read_text().strip()
    try:
        return subprocess.run(
            ["git", "-C", str(ROOT), "rev-parse", "HEAD"],
            capture_output=True,
            text=True,
            check=True,
        ).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def corridor(pose: tuple[float, float, float]) -> list[list[float]]:
    """The two-host agent case's 2.4 m corridor along the start heading."""
    return [
        two_host.rect(pose, ahead=(-1.0, 4.5), left=(1.2, 1.4)),
        two_host.rect(pose, ahead=(-1.0, 4.5), left=(-1.4, -1.2)),
    ]


def log_events(pid: int, prefixes: tuple[str, ...], since: float) -> dict[str, float | None]:
    """Wall time (s, epoch) of the first event starting with each prefix in a process's own
    structured log (LOG_DIR/dimos_<stamp>_<pid>.jsonl)."""
    found: dict[str, float | None] = dict.fromkeys(prefixes)
    for path in sorted(LOG_DIR.glob(f"dimos_*_{pid}.jsonl")):
        for line in path.read_text(errors="replace").splitlines():
            try:
                row = json.loads(line)
                stamp = datetime.fromisoformat(row["timestamp"].replace("Z", "+00:00"))
            except (ValueError, KeyError, TypeError):
                continue
            t = stamp.timestamp()
            for prefix in prefixes:
                if str(row.get("event", "")).startswith(prefix) and t >= since:
                    found[prefix] = t if found[prefix] is None else min(found[prefix], t)
    return found


class SimPair:
    """One robot's MuJoCo worker and native controller, started as the two-host stage does."""

    def __init__(self, args: Any, out: Path, profile: dict[str, Any]) -> None:
        self.out = out
        self.domain = int(profile["dds_domain"])
        self.reference = port(profile["reference_bind"])
        self.feedback = port(profile["feedback_endpoint"])
        self.native_args = SimpleNamespace(
            groot=args.groot,
            gpu=args.gpu,
            output=out,
            reference_port=self.reference,
            dds_domain=self.domain,
        )
        self.host_netns = args.host_netns
        self.processes: list[subprocess.Popen[Any]] = []
        self.manifest: dict[str, Any] = {}

    def start(self, pump: Any) -> None:
        runtime = ROOT / "build/sonic-navigation-runtime"
        binary = runtime / "source/gear_sonic_deploy/target/release/g1_deploy_onnx_ref"
        # An unpatched controller ignores the flag silently and stays on domain 0.
        if self.domain and b"--dds-domain" not in binary.read_bytes():
            raise RuntimeError(f"{binary} has no --dds-domain option; DDS domain {self.domain}")
        assets = runtime / "assets"
        expected = json.loads((TWO_HOST / "simulation-assets.json").read_text())
        expected["sha256"] |= expected.pop("engines")[
            os.environ.get("SONIC_SIM_PROFILE", "workstation")
        ]
        for name, digest in expected["sha256"].items():
            assert sha(assets / name) == digest, name
        command = native_command(self.native_args, binary, assets, self.feedback)
        env = {
            k: v
            for k, v in native_env(self.native_args).items()
            if not k.startswith(("SONIC_TWO_HOST", "SONIC_FLEET"))
        }
        self.manifest = {
            "command": command,
            "binary_sha256": sha(binary),
            "dds_domain": self.domain,
            "reference_port": self.reference,
            "feedback_port": self.feedback,
        }
        simlog = (self.out / "sim.log").open("wb")
        deploylog = (self.out / "deploy.log").open("wb")
        worker = TWO_HOST / "demo_navigation_sim_worker.py"
        self.processes.append(
            subprocess.Popen(
                [
                    str(self.native_args.groot / ".venv_sim/bin/python"),
                    "-u",
                    str(worker),
                    *("--output", str(self.out), "--host-netns", self.host_netns),
                    *("--pacing", "absolute", "--max-seconds", "1700"),
                    *("--dds-domain", str(self.domain)),
                ],
                cwd=self.native_args.groot,
                env=env,
                stdout=simlog,
                stderr=simlog,
            )
        )
        pump.wait(lambda: (self.out / "sim-ready").exists(), 30.0, "simulator readiness")
        self.processes.append(
            subprocess.Popen(
                command,
                cwd=self.out,
                env=env,
                stdin=subprocess.PIPE,
                stdout=deploylog,
                stderr=deploylog,
            )
        )

        def deploy_log() -> str:
            return (self.out / "deploy.log").read_text(errors="replace")

        pump.wait(lambda: "Init Done" in deploy_log(), 120.0, "native initialization")
        self.manifest["deploy_log_dds_line"] = next(
            (line for line in deploy_log().splitlines() if "DDS domain" in line), None
        )
        # Simulated operator start: a short-lived publisher, closed before pc2 binds.
        context = zmq.Context.instance()
        operator = context.socket(zmq.PUB)
        operator.setsockopt(zmq.LINGER, 0)
        operator.bind(two_host.tcp(self.reference))
        started = time.monotonic()
        while "transitioning to CONTROL state" not in deploy_log():
            if time.monotonic() - started > 10.0:
                raise TimeoutError("control initialization")
            operator.send(encode_command(start=True, stop=False, planner=True))
            pump.pump(0.02)
        until = time.monotonic() + 4.0
        while time.monotonic() < until:
            operator.send(encode_command(start=False, stop=False, planner=True))
            pump.pump(0.02)
        operator.close()

    def alive(self) -> bool:
        return all(p.poll() is None for p in self.processes)

    def stop(self) -> None:
        (self.out / "sim-stop").touch()
        for process in reversed(self.processes):
            if process.poll() is None:
                process.send_signal(signal.SIGTERM)
                try:
                    process.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=3.0)


class Hosts:
    """The workstation Host and one stand-in Host per robot, as processes (no containers)."""

    def __init__(self, folder: Path, base_port: int, robots: list[str], env: dict[str, str]):
        self.folder = folder
        self.ports = {"workstation": base_port}
        self.ports |= {f"g1-{r}": base_port + 1 + i for i, r in enumerate(robots)}
        self.env = env
        self.processes: dict[str, subprocess.Popen[Any]] = {}

    def start(self) -> None:
        ws = f"tcp/127.0.0.1:{self.ports['workstation']}"
        for name, listen_port in self.ports.items():
            root = self.folder / name
            (root / "state").mkdir(parents=True)
            (root / "run").mkdir(mode=0o700)
            workstation = name == "workstation"
            env = {
                **self.env,
                "XDG_STATE_HOME": str(root / "state"),
                "XDG_RUNTIME_DIR": str(root / "run"),
                "HOST__NAME": name,
                "HOST__LISTEN": f"tcp/127.0.0.1:{listen_port}",
                "HOST__CONNECT": "" if workstation else ws,
                "HOST__SINGLE_RUN": "false" if workstation else "true",
                "HOST__AUTODISCOVERY": "false",
                # One worker per module on the workstation (9 for one robot), so pausing the
                # CostMapper worker pauses nothing else; the pc2 half has 3 modules.
                "N_WORKERS": "10" if workstation else "3",
            }
            with (root / "host.log").open("wb") as log:
                self.processes[name] = subprocess.Popen(
                    [str(DIMOS), "host", "start", "-f"], env=env, stdout=log, stderr=log
                )

    def env_of(self, name: str) -> dict[str, str]:
        root = self.folder / name
        return {
            **self.env,
            "XDG_STATE_HOME": str(root / "state"),
            "XDG_RUNTIME_DIR": str(root / "run"),
        }

    def host_id(self, name: str, timeout: float = 60.0) -> str:
        path = self.folder / name / "run/dimos/host.json"
        until = time.monotonic() + timeout
        while not path.exists():
            if self.processes[name].poll() is not None or time.monotonic() > until:
                raise RuntimeError(f"Host {name} did not start; see {path.parents[2]}/host.log")
            time.sleep(0.1)
        return str(json.loads(path.read_text())["host_id"])

    def descendants(self, name: str) -> list[psutil.Process]:
        try:
            return psutil.Process(self.processes[name].pid).children(recursive=True)
        except psutil.NoSuchProcess:
            return []

    def fragment_tree(self, name: str) -> list[psutil.Process]:
        """The Host's fragment processes (multiprocessing spawn children) and everything under
        them; not the Host's own resource tracker."""
        tree = []
        for child in psutil.Process(self.processes[name].pid).children():
            if any("spawn_main" in part for part in child.cmdline()):
                tree += [child, *child.children(recursive=True)]
        return tree

    def kill_tree(self, name: str) -> None:
        procs = [psutil.Process(self.processes[name].pid), *self.descendants(name)]
        for proc in procs:
            try:
                proc.kill()
            except psutil.Error:
                pass
        self.processes[name].wait(timeout=10.0)

    def stop(self) -> None:
        trees = {n: self.descendants(n) for n in self.processes}
        for process in self.processes.values():
            if process.poll() is None:
                process.terminate()
        for name, process in self.processes.items():
            try:
                process.wait(timeout=40.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=10.0)
            for proc in trees[name]:
                try:
                    proc.kill()
                except psutil.Error:
                    pass


def alive(procs: list[psutil.Process]) -> list[str]:
    """The processes of ``procs`` still running (not zombies), as "pid name"."""
    running = []
    for proc in procs:
        try:
            if proc.is_running() and proc.status() != psutil.STATUS_ZOMBIE:
                running.append(f"{proc.pid} {proc.name()}")
        except psutil.NoSuchProcess:
            continue
    return running


class Fleet:
    def __init__(self, args: Any, out: Path, robot: str, profile: dict[str, Any]) -> None:
        self.args, self.out, self.id = args, out, robot
        self.ns = f"g1_{robot}"
        self.profile = profile
        self.r = out / f"r{robot}"
        self.sim = SimPair(args, self.r, profile)
        self.proof = PhysicsProof(self.r)
        self.results: dict[str, Any] = {
            "status": "incomplete",
            "cases": [],
            "error": None,
            "runs": {},
            "load": {},
        }
        self.drop = self.r / "heartbeat-drop"
        self.refs: list[
            dict[str, Any]
        ] = []  # decoded planner/command packets at the reference port
        self.inputs: list[dict[str, Any]] = []  # NavigationInput rows received from the peer
        self.samples: list[dict[str, Any]] = []  # execution status rows
        self.beats: list[tuple[float, int]] = []  # root heartbeats seen by the harness
        self.tf_edges = 0
        self.peer_seen: dict[str, Any] = {}
        self.execution: Any = None
        self.sampling: Any = None
        self.stop_threads = threading.Event()
        self.session_stop = threading.Event()
        self.undo: list[Any] = []
        self.tele_value: Twist | None = None
        self.truth = False
        self.synthetic = False
        self.obstacles: list[list[float]] = []
        self.latest: dict[str, Any] = {}
        self.publish: dict[str, Any] = {}
        self.paused: list[int] = []
        self.hosts: Hosts | None = None
        self.root: subprocess.Popen[Any] | None = None
        self.run_id = ""
        self.session = ""
        self.mount = torso_to_mid360()
        self.mcp = McpAdapter(MCP_URL, timeout=30)
        self.first_session = True

    # ---- recording -------------------------------------------------------------------
    def case(self, name: str, passed: bool, **evidence: Any) -> bool:
        self.results["cases"].append({"name": name, "pass": bool(passed), "evidence": evidence})
        print(f"CASE {name}: {'PASS' if passed else 'FAIL'} {json.dumps(evidence, default=str)}")
        return bool(passed)

    def read_refs(self) -> None:
        context = zmq.Context.instance()
        sub = context.socket(zmq.SUB)
        sub.setsockopt(zmq.LINGER, 0)
        sub.setsockopt(zmq.SUBSCRIBE, b"planner")
        sub.setsockopt(zmq.SUBSCRIBE, b"command")
        sub.connect(two_host.tcp(self.sim.reference))
        with (self.r / "references.jsonl").open("w") as log:
            while not self.stop_threads.is_set():
                if not sub.poll(100):
                    continue
                packet = sub.recv()
                now = time.monotonic()
                row = decode_reference(packet)
                if row is None:
                    continue
                row["monotonic"] = now
                self.refs.append(row)
                log.write(json.dumps(row) + "\n")
        sub.close()

    def sample(self) -> None:
        with (self.out / f"execution-{self.session}.jsonl").open("w") as log:
            while not self.session_stop.wait(0.05):
                row: dict[str, Any] = {"monotonic": time.monotonic()}
                try:
                    nav = self.sampling.get_navigation_status()
                    state = self.sampling.get_feedback()
                    guard = None if state is None else state.planner_guard
                    row.update(
                        phase=str(nav["phase"]),
                        fault=nav["fault"],
                        request_id=nav["request_id"],
                        pose_ready=nav["pose_ready"],
                        mode=None if guard is None else guard.mode,
                        latched=None if guard is None else guard.latched,
                    )
                except Exception as exc:  # a frozen or gone fragment: record and go on
                    row["error"] = f"{type(exc).__name__}: {exc}"
                self.samples.append(row)
                log.write(json.dumps(row, default=str) + "\n")
                log.flush()

    def record_input(self, value: NavigationInput) -> None:
        row = {
            "monotonic": time.monotonic(),
            "session": self.session,
            "ready": value.ready,
            "fault": value.fault,
            "vx": value.twist.linear.x,
            "wz": value.twist.angular.z,
            "source_sequence": value.source_sequence,
        }
        self.inputs.append(row)
        with (self.out / "inputs.jsonl").open("a") as log:
            log.write(json.dumps(row) + "\n")

    # ---- waiting ---------------------------------------------------------------------
    def pump(self, seconds: float) -> None:
        until = time.monotonic() + seconds
        while True:
            if self.sim.processes and not self.sim.alive():
                raise RuntimeError("owned simulator/controller exited; inspect logs")
            if (self.r / "physics-latest.json").exists():
                self.proof.update()
            if time.monotonic() >= until:
                return
            time.sleep(0.02)

    def wait(self, condition: Any, timeout: float, name: str) -> float:
        started = time.monotonic()
        while not condition():
            if time.monotonic() - started >= timeout:
                raise TimeoutError(name)
            self.pump(0.02)
        return time.monotonic() - started

    def envelope(self) -> dict[str, Any]:
        row = self.proof.latest
        assert row and time.monotonic() - row["monotonic"] < 0.2, "fresh physics required"
        assert not row["band"] and row["automatic_resets"] == 0, "unsupported/no resets required"
        assert row["pelvis"][2] >= 0.5 and row["tilt_deg"] <= 10, "stable standing required"
        return row

    def settle(self, name: str) -> dict[str, Any]:
        """The two-host stillness gate: 0.03 m/s and 0.05 rad/s for 0.5 s within 4.5 s."""
        started = time.monotonic()
        self.proof.settled_start = None

        def still() -> bool:
            return (
                self.proof.settled_start is not None
                and self.proof.latest["monotonic"] - self.proof.settled_start >= 0.5
            )

        try:
            self.wait(still, two_host.SETTLE_GATE_S, name + " settle")
            passed = True
        except TimeoutError:
            passed = False
            self.wait(still, 6.0, name + " stillness after a missed settle gate")
        self.envelope()
        return {"settled": passed, "settle_s": time.monotonic() - started}

    def nav(self) -> dict[str, Any]:
        return self.execution.get_navigation_status()  # type: ignore[no-any-return]

    def moving(self) -> bool:
        state = self.execution.get_feedback()
        return bool(state and state.planner_guard and state.planner_guard.mode == 1)

    def link_ready(self) -> bool:
        latest = self.inputs[-1] if self.inputs else None
        return (
            latest is not None
            and latest["ready"]
            and time.monotonic() - latest["monotonic"] < 0.3
            and self.peer_seen.get("ready") is True
            and time.monotonic() - self.peer_seen["monotonic"] < 0.5
        )

    def relayed_ready(self) -> bool:
        return self.link_ready() and self.execution.get_status()["ready"]

    def walks(self, start: float, end: float = math.inf) -> list[float]:
        """Times of non-zero walk commands (planner mode 1) at the reference port."""
        return [
            r["monotonic"]
            for r in list(self.refs)
            if r["topic"] == "planner" and r["mode"] == 1 and start <= r["monotonic"] <= end
        ]

    def after_stop(self, event: float, end: float) -> dict[str, Any]:
        """The stop's `end` command time and the idle check from the limit until ``end``."""
        rows = [r for r in list(self.refs) if event <= r["monotonic"] <= end]
        ends = [r["monotonic"] for r in rows if r.get("action") == "end"]
        limit = event + STOP_LIMIT_S
        return {
            "end_command_after_event_s": ends[0] - event if ends else None,
            "planner_packets_event_to_limit": sum(
                r["topic"] == "planner" and r["monotonic"] < limit for r in rows
            ),
            "checked_until_s": end - event,
            **idle_rows([r for r in rows if r["monotonic"] >= limit]),
        }

    def latched_since(self, mark: float) -> bool:
        return any(r.get("latched") for r in list(self.samples) if r["monotonic"] >= mark)

    def first_fault_since(self, mark: float) -> tuple[float | None, str | None]:
        for row in list(self.samples):
            if row["monotonic"] >= mark and row.get("fault"):
                return row["monotonic"], row["fault"]
        return None, None

    # ---- operator and agent ----------------------------------------------------------
    def tele(self, vx: float = 0.0, wz: float = 0.0) -> None:
        self.tele_value = Twist(linear=Vector3(vx, 0, 0), angular=Vector3(0, 0, wz))

    def tele_stop(self) -> None:
        self.tele_value = None

    def begin(self, name: str) -> None:
        self.execution.begin_navigation()
        self.wait(lambda: self.nav()["phase"] == "active", 1.5, name + " begin")

    def tool(self, name: str, **arguments: Any) -> str:
        return self.mcp.call_tool_text(f"{self.ns}__{name}", arguments)

    def pelvis(self) -> tuple[float, float, float]:
        row = self.envelope()
        return row["pelvis"][0], row["pelvis"][1], yaw(row["qpos"][3:7])

    def walk(self, forward: float) -> tuple[str, tuple[float, float], tuple[float, float, float]]:
        """Corridor along the heading, then the agent's walk_to through the MCP server."""
        start = self.pelvis()
        self.obstacles = corridor(start)
        self.pump(1.0)  # the planner sees the costmap the case just set
        x, y, h = start
        target = (x + forward * math.cos(h), y + forward * math.sin(h))
        # A* commands reach cmd_vel only once teleop stops (MovementManager cooldown).
        self.tele_stop()
        reply = self.tool("walk_to", forward_m=forward, left_m=0.0)
        return reply, target, start

    def walked(self, start: tuple[float, float, float]) -> float:
        return math.dist(self.proof.latest["pelvis"][:2], start[:2])

    def walk_until_moving(self, name: str) -> dict[str, Any]:
        self.begin(name)
        reply, target, start = self.walk(WALK_M)
        self.wait(lambda: self.walked(start) >= 0.3 and self.moving(), 20.0, name + " walking")
        return {"reply": reply, "target": target, "start": start}

    def operator_end(self, name: str) -> dict[str, Any]:
        self.execution.end_navigation()
        self.tele(0.0, 0.0)
        self.wait(lambda: self.nav()["pose_ready"], 6.0, name + " cancel and handback")
        return self.settle(name)

    def recover(self, name: str) -> dict[str, Any]:
        if self.nav()["phase"] in ("active", "rearming"):
            self.execution.end_navigation()
        self.tele(0.0, 0.0)
        self.wait(lambda: self.nav()["pose_ready"], 6.0, name + " handback")
        settled = self.settle(name)
        self.wait(self.link_ready, 6.0, name + " link ready")
        return settled

    # ---- one run: Hosts, root, harness links -------------------------------------------
    def start_session(self, tag: str) -> None:
        self.session = tag
        self.session_stop = threading.Event()
        folder = self.out / f"hosts-{tag}"
        pids = self.out / f"pids-{tag}"
        pids.mkdir()
        base_env = {
            **os.environ,
            "PYTHONPATH": os.pathsep.join(
                [str(ROOT), str(self.args.groot), str(HERE / "fleet-site")]
            ),
            "SONIC_FLEET_PIDS": str(pids),
            "G1_SONIC_HOSTS_FILE": str(self.out / "hosts.json"),
        }
        self.hosts = Hosts(folder, HOST_PORTS[tag], [self.id], base_env)
        self.hosts.start()
        ids = {name: self.hosts.host_id(name) for name in self.hosts.ports}
        command = [str(DIMOS), "--simulation", "mujoco", "run", BLUEPRINT, "--disable", "agent"]
        command += [f"--{self.ns}/sonicexecutionmodule.heartbeat_drop_flag", str(self.drop)]
        # ROBOT_IPS in the root's environment, as the blueprint's usage line: a --robot-ips
        # flag would be pinned into every fragment, whose zenoh sessions then also dial
        # <robot ip>:7447 (zenohservice._default_connect_endpoints).
        env = {**self.hosts.env_of("workstation"), "ROBOT_IPS": self.profile["ip"]}
        registry = Path(env["XDG_STATE_HOME"]) / "dimos/runs"
        started = time.monotonic()
        with (self.out / f"root-{tag}.log").open("wb") as log:
            self.root = subprocess.Popen(command, env=env, stdout=log, stderr=log)
        until = time.monotonic() + 400.0
        while not (entries := sorted(registry.glob("*.json"))):
            if self.root.poll() is not None or time.monotonic() > until:
                raise RuntimeError(f"root did not start its run; see root-{tag}.log")
            self.pump(0.5)
        self.run_id = json.loads(entries[0].read_text())["run_id"]
        robot_host = f"g1-{self.id}"
        self.results["runs"][tag] = {
            "run_id": self.run_id,
            "host_ids": ids,
            "ports": self.hosts.ports,
            "root_command": command,
            "deploy_s": time.monotonic() - started,
        }
        global_config.update(
            transport="zenoh",
            zenoh_mode="client",
            zenoh_connect=f"tcp/127.0.0.1:{self.hosts.ports[robot_host]}",
            zenoh_multicast=False,
            zenoh_scouting=False,
            zenoh_gossip=True,
            zenoh_shm=False,
            zenoh_domain=self.run_id,
            serve_coordinator_rpc=False,
        )
        name = run_module_rpc_name(self.run_id, ids[robot_host], f"{self.ns}/sonicexecutionmodule")
        self.results["runs"][tag]["execution_rpc"] = name
        self.execution = RPCClient.remote(SonicExecutionModule, name)
        self.sampling = sampler_client(self.execution)
        self.connect_topics()
        self.undo.append(
            subscribe_root_heartbeat(
                self.run_id, global_config, lambda seq: self.beats.append((time.monotonic(), seq))
            )
        )
        threading.Thread(target=self.sample, daemon=True).start()
        two_host.PORTS["link"] = port(self.profile["peer_endpoint"])
        (self.out / f"observer-{tag}").mkdir()
        threading.Thread(
            target=two_host.observe_peer,
            args=(self.out / f"observer-{tag}", self.session_stop, [tag], self.peer_seen),
            daemon=True,
        ).start()
        threading.Thread(target=self.publish_teleop, daemon=True).start()
        threading.Thread(target=self.publish_synthetic, daemon=True).start()
        self.tele(0.0, 0.0)

    def await_ready(self) -> None:
        tag = self.session

        def subscribed() -> bool:
            try:
                return bool(self.execution.get_status()["subscriptions_ready"])
            except Exception:  # "starting: no status yet" until its first snapshot
                return False

        self.wait(subscribed, 60.0, "native subscriptions")
        self.results["runs"][tag]["ready_s"] = self.wait(
            self.relayed_ready, 120.0, "relayed sensor/map chain readiness"
        )
        if self.first_session:
            (self.r / "release").touch()
            self.pump(6.0)
            self.envelope()
            self.wait(self.relayed_ready, 6.0, "readiness after release")
            self.first_session = False

    def connect_topics(self) -> None:
        def topic(name: str, kind: type) -> Any:
            transport = make_transport(f"{self.ns}/{name}", kind)
            self.undo.append(transport.stop)
            return transport

        self.undo.append(topic("navigation_input", NavigationInput).subscribe(self.record_input))

        def tf(msg: TFMessage) -> None:
            for t in msg.transforms:
                if (t.frame_id, t.child_frame_id) == (f"{self.ns}/odom", f"{self.ns}/base_link"):
                    self.tf_edges += 1

        self.undo.append(topic("tf", TFMessage).subscribe(tf))
        for name, kind in (("global_map", PointCloud2), ("odometry", Odometry)):
            self.undo.append(
                topic(name, kind).subscribe(lambda msg, name=name: self.latest.update({name: msg}))
            )
        self.publish = {
            "tele": topic("tele_cmd_vel", Twist),
            "lio": topic("lio_odometry", Odometry),
            "cloud": topic("lidar", PointCloud2),
            "costmap": topic("global_costmap", OccupancyGrid),
        }
        self.undo.append(topic("lidar_raw", PointCloud2).subscribe(self.publish_truth))

    def publish_teleop(self) -> None:
        stop = self.session_stop
        while not stop.wait(0.1):
            value = self.tele_value
            if value is not None:
                self.publish["tele"].broadcast(None, value)

    def publish_truth(self, scan: PointCloud2) -> None:
        """Stand-in for the paused PointLIO, from MuJoCo truth, in this robot's frames."""
        if not self.truth:
            return
        row = json.loads((self.r / "physics-latest.json").read_text())
        sensor = truth_sensor_pose(row, self.mount)
        self.publish["lio"].broadcast(
            None,
            Odometry(
                ts=scan.ts,
                frame_id=f"{self.ns}/odom",
                child_frame_id=f"{self.ns}/mid360_link",
                pose=Pose(position=sensor.translation, orientation=sensor.rotation),
            ),
        )
        matrix = sensor.to_matrix()
        points = scan.as_numpy()[0] @ matrix[:3, :3].T + matrix[:3, 3]
        self.publish["cloud"].broadcast(
            None, PointCloud2.from_numpy(points, frame_id=f"{self.ns}/odom", timestamp=scan.ts)
        )

    def publish_synthetic(self) -> None:
        """Stand-in for the paused CostMapper: free around the robot plus the case's boxes,
        stamped with the latest real map stamp (the two-host stand-in)."""
        stop = self.session_stop
        while not stop.wait(0.2):
            cloud, odom = self.latest.get("global_map"), self.latest.get("odometry")
            if not self.synthetic or cloud is None or odom is None:
                continue
            grid = synthetic_grid(odom.position.x, odom.position.y, list(self.obstacles), cloud.ts)
            grid.frame_id = f"{self.ns}/odom"
            self.publish["costmap"].broadcast(None, grid)

    def truth_setup(self) -> dict[str, Any]:
        """As the two-host obstacle setup: pause PointLIO and the CostMapper worker, publish
        their outputs from truth."""
        assert self.hosts is not None
        lio = [
            p.pid for p in self.hosts.descendants("workstation") if p.name() == "pointlio_native"
        ]
        pids = self.out / f"pids-{self.session}"
        modules: dict[int, list[str]] = {}
        for path in pids.iterdir():
            pid, _, module = path.name.partition("-")
            modules.setdefault(int(pid), []).append(module)
        cost = [pid for pid, names in modules.items() if "CostMapper" in names]
        assert len(lio) == 1 and len(cost) == 1, (lio, modules)
        assert modules[cost[0]] == ["CostMapper"], modules  # pausing it pauses nothing else
        for pid in (lio[0], cost[0]):
            os.kill(pid, signal.SIGSTOP)
            self.paused.append(pid)
        self.truth = self.synthetic = True
        self.obstacles = []
        settled = self.settle("truth_setup")
        self.wait(self.link_ready, 30.0, "truth pose readiness")
        return {
            "paused": {"pointlio_native": lio[0], "CostMapper": cost[0]},
            "workers": modules,
            **settled,
        }

    def resume_paused(self) -> None:
        for pid in self.paused:
            try:
                os.kill(pid, signal.SIGCONT)
            except ProcessLookupError:
                pass
        self.paused.clear()

    def end_session(self) -> None:
        self.truth = self.synthetic = False
        self.session_stop.set()
        self.resume_paused()
        for undo in reversed(self.undo):
            try:
                undo()
            except Exception:
                pass
        self.undo.clear()
        for client in (self.sampling, self.execution):
            if client is not None:
                client.stop_rpc_client()
        if self.sampling is not None and self.sampling.rpc is not None:
            self.sampling.rpc.stop()
        self.execution = self.sampling = None
        if self.root is not None and self.root.poll() is None:
            self.root.send_signal(signal.SIGINT)
            try:
                self.root.wait(timeout=60.0)
            except subprocess.TimeoutExpired:
                self.root.kill()
                self.root.wait()
        if self.hosts is not None:
            self.hosts.stop()
            # Hosts and fragments log under LOG_DIR (the checkout's logs/): keep this run's.
            dest = self.out / f"logs-{self.session}"
            if self.run_id and (LOG_DIR / self.run_id).is_dir():
                shutil.copytree(LOG_DIR / self.run_id, dest / "run", dirs_exist_ok=True)
            for name, process in self.hosts.processes.items():
                for path in LOG_DIR.glob(f"dimos_*_{process.pid}.jsonl"):
                    dest.mkdir(exist_ok=True)
                    shutil.copy(path, dest / f"host-{name}.jsonl")
            self.hosts = None
        default_session_pool.close_all()
        self.peer_seen.clear()

    # ---- load ------------------------------------------------------------------------
    def cpu_groups(self) -> dict[str, list[psutil.Process]]:
        assert self.hosts is not None and self.root is not None
        groups = {
            "sim": [psutil.Process(self.sim.processes[0].pid)],
            "native": [psutil.Process(self.sim.processes[1].pid)],
            "root": [psutil.Process(self.root.pid)],
            "harness": [psutil.Process()],
        }
        for name, process in self.hosts.processes.items():
            groups[f"host_{name}"] = [psutil.Process(process.pid), *self.hosts.descendants(name)]
        for procs in groups.values():
            for p in procs:
                p.cpu_percent(None)
        return groups

    @staticmethod
    def cpu_read(groups: dict[str, list[psutil.Process]]) -> dict[str, float]:
        load = {}
        for key, procs in groups.items():
            total = 0.0
            for p in procs:
                try:
                    total += p.cpu_percent(None)
                except psutil.Error:
                    pass
            load[key] = round(total, 1)
        load["total_percent_of_one_cpu"] = round(sum(load.values()), 1)
        load["cpus_in_cpuset"] = len(os.sched_getaffinity(0))
        load["loadavg_host"] = list(os.getloadavg())
        return load

    # ---- cases -----------------------------------------------------------------------
    def case_frames(self) -> None:
        """S3 (a): the namespaced base edge is produced and the peer's base_tf input is OK."""
        rows = (self.out / "observer-a/peer-readiness.jsonl").read_text().splitlines()
        latest = next(json.loads(r) for r in reversed(rows) if '"inputs"' in r)
        base_tf = latest["inputs"].get("base_tf")
        edges_before = self.tf_edges
        self.pump(1.0)
        self.case(
            "frames_base_odometry",
            self.tf_edges > edges_before and base_tf is not None and base_tf[2] is True,
            edge=[f"{self.ns}/odom", f"{self.ns}/base_link"],
            tf_edges_seen=self.tf_edges,
            tf_edges_last_second=self.tf_edges - edges_before,
            readiness_base_tf=base_tf,
            readiness_ready=latest["ready"],
            sensors="replayed MID360 through real PointLIO (before the truth stand-in)",
        )

    def case_goal_1m(self) -> None:
        """S3 (b): the walk harness goal_1m (1 m ahead, within 0.3 m in 20 s), via MCP."""
        name, mark = "goal_1m", time.monotonic()
        self.begin(name)
        groups = self.cpu_groups()
        reply, target, start = self.walk(GOAL_M)
        started, reached = time.monotonic(), None
        while "Walking" in reply and time.monotonic() - started < GOAL_S:
            self.pump(0.1)
            if math.dist(self.proof.latest["pelvis"][:2], target) < GOAL_TOLERANCE_M:
                reached = time.monotonic() - started
                break
        self.results["load"]["walking_goal_1m"] = self.cpu_read(groups)
        status = self.tool("navigation_status")
        error = math.dist(self.proof.latest["pelvis"][:2], target)
        settled = self.operator_end(name)
        latched = self.latched_since(mark)
        self.case(
            name,
            "Walking" in reply and reached is not None and settled["settled"] and not latched,
            reply=reply,
            reached_s=reached,
            limit_s=GOAL_S,
            final_error_m=error,
            tolerance_m=GOAL_TOLERANCE_M,
            navigation_status=status,
            latched=latched,
            **settled,
        )

    def case_agent_session(self) -> None:
        """S3 (b): the two-host agent case through MCP: refused before the operator's begin,
        walks to a relative target, stop_walking ends the request."""
        name, mark = "agent_session", time.monotonic()
        tools = sorted(t["name"] for t in self.mcp.list_tools())
        wanted = {f"{self.ns}__{t}" for t in ("walk_to", "stop_walking", "navigation_status")}
        refusal = self.tool("walk_to", forward_m=WALK_M, left_m=0.0)
        self.pump(1.0)
        refused = "operator" in refusal and not self.moving()
        self.begin(name)
        reply, target, start = self.walk(WALK_M)
        started, reached = time.monotonic(), None
        while "Walking" in reply and time.monotonic() - started < 40.0:
            self.pump(0.1)
            if math.dist(self.proof.latest["pelvis"][:2], target) < GOAL_TOLERANCE_M:
                reached = time.monotonic() - started
                break
        status = self.tool("navigation_status")
        first = self.operator_end(name + "_walk")
        self.begin(name + "_stop")
        stop_walk = self.walk(WALK_M)
        self.wait(lambda: self.walked(stop_walk[2]) >= 0.4, 20.0, "agent walk before stop")
        stop_reply = self.tool("stop_walking")
        self.wait(lambda: self.nav()["pose_ready"], 6.0, "agent stop handback")
        self.pump(1.0)
        phase = self.nav()["phase"]
        ended = phase in ("disarmed", "fault") and not self.moving()
        self.tele(0.0, 0.0)
        second = self.settle(name + "_stop")
        latched = self.latched_since(mark)
        self.case(
            name,
            wanted <= set(tools)
            and refused
            and "Walking" in reply
            and reached is not None
            and "Walking" in stop_walk[0]
            and ended
            and first["settled"]
            and second["settled"]
            and not latched,
            tools=tools,
            refusal_before_begin=refusal,
            reply=reply,
            reached_s=reached,
            navigation_status=status,
            stop_reply=stop_reply,
            phase_after_stop=phase,
            settled_after_walk=first,
            settled_after_stop=second,
            latched=latched,
        )

    def case_pc2_only_stop(self) -> None:
        """S3 (g): only the pc2 execution module stops getting heartbeats."""
        name = "pc2_only_stop"
        walk = self.walk_until_moving(name)
        t_drop = time.monotonic()
        self.drop.touch()
        self.pump(4.0)
        t_expiry, fault = self.first_fault_since(t_drop)
        self.drop.unlink()
        last = max(self.walks(t_drop - 5.0), default=None)
        idle_s = None if last is None else last - t_drop
        # A status row's time is taken before its RPC, so the pc2 declared expiry after the
        # last row that still showed no fault (t_clear) and before the first that did.
        t_clear = max(
            (
                r["monotonic"]
                for r in list(self.samples)
                if t_drop <= r["monotonic"] < (t_expiry or t_drop) and "error" not in r
            ),
            default=t_drop,
        )
        window = [r for r in self.inputs if t_drop <= r["monotonic"] <= t_clear]
        around = [
            {**r, "after_drop_s": r["monotonic"] - t_drop}
            for r in self.inputs
            if t_clear < r["monotonic"] <= (t_expiry or t_drop) + 0.1
        ]
        before = [r for r in self.inputs if r["monotonic"] <= t_clear]
        beats = [t for t, _ in self.beats if t_drop - 0.5 <= t <= (t_expiry or t_drop)]
        beat_gap = max(np.diff(beats), default=math.inf) if len(beats) > 1 else math.inf
        peer_valid = bool(window) and all(r["ready"] and r["fault"] is None for r in window)
        peer_walking = bool(window) and all(r["vx"] != 0.0 or r["wz"] != 0.0 for r in window)
        walks_to_expiry = bool(self.walks(t_clear - 0.3, t_clear))
        settled = self.recover(name)
        after = self.after_stop(t_drop, time.monotonic())  # up to the next operator begin
        self.case(
            name,
            fault == "root heartbeat expired"
            and peer_valid
            and peer_walking
            and walks_to_expiry
            and beat_gap < 0.5
            and idle_s is not None
            and idle_s <= STOP_LIMIT_S
            and after["idle"],
            reply=walk["reply"],
            pc2_fault=fault,
            expiry_after_drop_s=None if t_expiry is None else t_expiry - t_drop,
            last_unfaulted_status_after_drop_s=t_clear - t_drop,
            last_walk_after_drop_s=idle_s,
            limit_s=STOP_LIMIT_S,
            peer_inputs_until_expiry=len(window),
            peer_ready_and_unfaulted_until_expiry=peer_valid,
            peer_inputs_not_ready_until_expiry=[
                {**r, "after_drop_s": r["monotonic"] - t_drop}
                for r in window
                if not (r["ready"] and r["fault"] is None)
            ],
            peer_inputs_around_expiry=around,
            peer_last_twist_before_expiry=None
            if not before
            else [before[-1]["vx"], before[-1]["wz"]],
            walk_commands_in_last_0_3s_before_expiry=walks_to_expiry,
            root_heartbeats_drop_to_expiry=len(beats),
            root_heartbeat_max_gap_s=beat_gap,
            peer_walking_every_input_until_expiry=peer_walking,
            after_stop_until_next_begin=after,
            **settled,
        )

    def case_latch_same_run(self) -> None:
        """S3 (e): SIGSTOP the root 1.5 s; idle; old request refused; new request walks."""
        assert self.root is not None
        name = "latch_same_run"
        walk = self.walk_until_moving(name)
        old = self.nav()["request_id"]
        t_stop = time.monotonic()
        walking_before = bool(self.walks(t_stop - 0.5, t_stop))
        os.kill(self.root.pid, signal.SIGSTOP)
        self.pump(1.5)
        os.kill(self.root.pid, signal.SIGCONT)
        t_cont = time.monotonic()
        self.pump(max(0.0, t_stop + STOP_LIMIT_S + 0.5 - time.monotonic()))
        last = max(self.walks(t_stop - 5.0), default=None)
        idle_s = None if last is None else last - t_stop
        t_expiry, fault = self.first_fault_since(t_stop)
        self.wait(lambda: any(t > t_cont + 0.3 for t, _ in self.beats), 5.0, "heartbeat back")
        x, y, h = self.pelvis()
        goal = PoseStamped(
            position=Vector3(x + math.cos(h), y + math.sin(h), 0.0),
            orientation=Quaternion.from_euler(Vector3(0.0, 0.0, h)),
            frame_id=f"{self.ns}/odom",
        )
        try:
            old_goal: Any = self.execution.set_navigation_goal(old, goal)
            refused = False
        except Exception as exc:
            old_goal = f"{type(exc).__name__}: {exc}"
            # Only the owner's own refusal counts, not a timeout or a lost link.
            refused = isinstance(exc, ValueError) and "inactive navigation request" in str(exc)
        agent_reply = self.tool("walk_to", forward_m=1.0, left_m=0.0)
        self.pump(2.0)
        not_moving = not self.moving()
        settled = self.recover(name)
        idle_after = self.after_stop(t_stop, time.monotonic())  # up to the new operator begin
        stayed_idle = not_moving and idle_after["idle"]
        self.begin(name + "_new_request")
        new_reply, _, start = self.walk(1.0)
        try:
            self.wait(lambda: self.walked(start) >= 0.3, 20.0, "walk after a new request")
            moved = self.walked(start)
        except TimeoutError:
            moved = None
        after = self.operator_end(name + "_new_request")
        self.case(
            name,
            walking_before
            and idle_s is not None
            and idle_s <= STOP_LIMIT_S
            and refused
            and "Not walking" in agent_reply
            and stayed_idle
            and "Walking" in new_reply
            and moved is not None,
            reply=walk["reply"],
            walk_commands_in_0_5s_before_sigstop=walking_before,
            sigstop_s=t_cont - t_stop,
            last_walk_after_sigstop_s=idle_s,
            limit_s=STOP_LIMIT_S,
            pc2_fault=fault,
            pc2_expiry_after_sigstop_s=None if t_expiry is None else t_expiry - t_stop,
            old_request_id=old,
            old_request_goal=old_goal,
            old_request_refused_by_owner=refused,
            agent_walk_to_after_sigcont=agent_reply,
            idle_after_sigcont=stayed_idle,
            after_stop_until_new_begin=idle_after,
            new_request_reply=new_reply,
            walked_after_new_request_m=moved,
            settled_after_latch=settled,
            settled_after_new_request=after,
        )

    def case_root_sigkill(self) -> None:
        """S3 (c) root SIGKILL stop, then (f) fragment cleanup times."""
        assert self.root is not None and self.hosts is not None
        trees = {n: self.hosts.fragment_tree(n) for n in self.hosts.processes}
        walk = self.walk_until_moving("root_sigkill_stop")
        t_kill, wall_kill = time.monotonic(), time.time()
        walking_before = bool(self.walks(t_kill - 0.5, t_kill))
        self.root.kill()
        self.root.wait()
        self.pump(STOP_LIMIT_S + 1.0)
        last = max(self.walks(t_kill - 5.0), default=None)
        idle_s = None if last is None else last - t_kill
        t_expiry, fault = self.first_fault_since(t_kill)
        after = self.after_stop(t_kill, time.monotonic())
        self.case(
            "root_sigkill_stop",
            walking_before and idle_s is not None and idle_s <= STOP_LIMIT_S and after["idle"],
            reply=walk["reply"],
            walk_commands_in_0_5s_before_kill=walking_before,
            last_walk_after_kill_s=idle_s,
            limit_s=STOP_LIMIT_S,
            pc2_fault=fault,
            pc2_expiry_after_kill_s=None if t_expiry is None else t_expiry - t_kill,
            after_stop=after,
        )
        # The robot is stopped; resume the paused stand-ins' processes so the Host's
        # normal stop path (SIGTERM first) applies to every fragment process.
        self.truth = self.synthetic = False
        self.resume_paused()
        times = self.cleanup_times(trees, t_kill, wall_kill)
        self.envelope()
        after = self.after_stop(t_kill, time.monotonic())
        self.case(
            "fragment_cleanup",
            all(trees.values())  # an empty tree would count as gone at once
            and all(v is not None for host in times.values() for v in host.values())
            and all(host["fragment_tree_gone"] <= CLEANUP_LIMIT_S for host in times.values())
            and after["idle"],
            after_kill_s=times,
            fragment_tree_pids={h: [p.pid for p in procs] for h, procs in trees.items()},
            limit_s=CLEANUP_LIMIT_S,
            after_stop_until_trees_gone=after,
            standing_at_end=True,
        )

    def cleanup_times(
        self, trees: dict[str, list[psutil.Process]], t_kill: float, wall_kill: float
    ) -> dict[str, dict[str, float | None]]:
        """Per Host, seconds after the root kill: its first poll that missed the root and the
        start of _stop_run (its log), and its fragment process tree gone (process table)."""
        assert self.hosts is not None
        gone_at: dict[str, float | None] = dict.fromkeys(trees)
        while time.monotonic() - t_kill < CLEANUP_LIMIT_S + 10.0 and None in gone_at.values():
            self.pump(0.25)
            for host, procs in trees.items():
                if gone_at[host] is None and not alive(procs):
                    gone_at[host] = time.monotonic() - t_kill
        times = {}
        for host in trees:
            logged = log_events(
                self.hosts.processes[host].pid,
                ("Blueprint root not seen", "Blueprint root gone, stopping its run"),
                wall_kill,
            )
            times[host] = {
                "first_poll_root_absent": logged["Blueprint root not seen"],
                "stop_run_start": logged["Blueprint root gone, stopping its run"],
            }
            times[host] = {k: None if v is None else v - wall_kill for k, v in times[host].items()}
            times[host]["fragment_tree_gone"] = gone_at[host]
            if gone_at[host] is None:
                times[host]["still_running"] = alive(trees[host])  # type: ignore[assignment]
        return times

    def case_workstation_lost(self) -> None:
        """S3 (d): the root and the workstation Host (with its fragment) killed at once."""
        assert self.root is not None and self.hosts is not None
        walk = self.walk_until_moving("workstation_lost_stop")
        t_kill = time.monotonic()
        walking_before = bool(self.walks(t_kill - 0.5, t_kill))
        self.root.kill()
        self.hosts.kill_tree("workstation")
        self.paused.clear()  # killed with their tree
        self.root.wait()
        self.pump(STOP_LIMIT_S + 2.0)
        last = max(self.walks(t_kill - 5.0), default=None)
        idle_s = None if last is None else last - t_kill
        t_expiry, fault = self.first_fault_since(t_kill)
        self.envelope()
        after = self.after_stop(t_kill, time.monotonic())
        self.case(
            "workstation_lost_stop",
            walking_before and idle_s is not None and idle_s <= STOP_LIMIT_S and after["idle"],
            reply=walk["reply"],
            walk_commands_in_0_5s_before_kill=walking_before,
            last_walk_after_kill_s=idle_s,
            limit_s=STOP_LIMIT_S,
            pc2_fault=fault,
            pc2_expiry_after_kill_s=None if t_expiry is None else t_expiry - t_kill,
            after_stop=after,
        )

    def case_single_robot_path(self) -> None:
        """S3 (h): the two-host single-robot path (ModuleCoordinator.build, no dimos run) in
        the same session, heartbeat not required; its goal_1m passes."""
        name = self.session = "single_robot_path"
        self.session_stop = threading.Event()
        ports = two_host.PORTS
        ports.update(reference=self.sim.reference, feedback=self.sim.feedback, link=18603)
        global_config.update(
            transport="zenoh",
            zenoh_mode="client",
            zenoh_connect=f"tcp/127.0.0.1:{ports['router_pc2']}",
            zenoh_multicast=False,
            zenoh_scouting=False,
            zenoh_gossip=True,
            zenoh_domain="",
            serve_coordinator_rpc=False,
        )
        proxies = [
            two_host.FaultProxy(ports["feedback_proxy"], ports["feedback"]),
            two_host.FaultProxy(ports["link_proxy"], ports["link"]),
        ]
        router = two_host.open_router(ports["router_pc2"])
        single = self.out / "single"
        single.mkdir()
        pc2 = peer = peer_log = None
        try:
            pc2 = two_host.build_pc2(single)
            self.execution = pc2.get_instance(SonicExecutionModule)
            self.sampling = sampler_client(self.execution)
            config = self.execution.get_config()
            undo = pc2.transports[("navigation_input", NavigationInput)].subscribe(
                self.record_input
            )
            self.undo.append(undo)
            threading.Thread(target=self.sample, daemon=True).start()
            peer_log = (single / "peer.log").open("w")
            peer = two_host.PeerHost(self.r, two_host.PEER_CLOCK_OFFSETS[0], peer_log)
            threading.Thread(
                target=two_host.observe_peer,
                args=(single, self.session_stop, [name], self.peer_seen),
                daemon=True,
            ).start()
            peer.call("tele", vx=0.0, wz=0.0)
            self.wait(lambda: self.execution.get_status()["subscriptions_ready"], 30.0, "subs")
            ready_s = self.wait(self.relayed_ready, 90.0, "single-robot readiness")
            pids = peer.call("pids")
            lio = pids["natives"]["pointlio_native"]
            cost = next(w["pid"] for w in pids["workers"] if "CostMapper" in w["modules"])
            for pid in (lio, cost):
                os.kill(pid, signal.SIGSTOP)
                self.paused.append(pid)
            peer.call("truth_lio", on=True)
            peer.call("synthetic_obstacles", obstacles=[])
            peer.call("synthetic_costmap")
            self.settle(name + "_setup")
            self.wait(self.link_ready, 30.0, "truth pose readiness")
            mark = time.monotonic()
            self.begin(name)
            x, y, h = start = self.pelvis()
            peer.call("synthetic_obstacles", obstacles=corridor(start))
            self.pump(1.0)
            target = (x + GOAL_M * math.cos(h), y + GOAL_M * math.sin(h))
            peer.call("tele_stop")
            accepted = self.execution.set_navigation_goal(
                self.nav()["request_id"],
                PoseStamped(
                    position=Vector3(*target, 0.0),
                    orientation=Quaternion.from_euler(Vector3(0.0, 0.0, h)),
                    frame_id="odom",
                ),
            )
            started, reached = time.monotonic(), None
            while accepted and time.monotonic() - started < GOAL_S:
                self.pump(0.1)
                if math.dist(self.proof.latest["pelvis"][:2], target) < GOAL_TOLERANCE_M:
                    reached = time.monotonic() - started
                    break
            self.execution.end_navigation()
            peer.call("tele", vx=0.0, wz=0.0)
            self.wait(lambda: self.nav()["pose_ready"], 6.0, name + " cancel")
            settled = self.settle(name)
            latched = self.latched_since(mark)
            self.case(
                name,
                config["require_root_heartbeat"] is False
                and accepted is True
                and reached is not None
                and settled["settled"]
                and not latched,
                require_root_heartbeat=config["require_root_heartbeat"],
                zenoh_domain="",
                ready_s=ready_s,
                accepted=accepted,
                reached_s=reached,
                limit_s=GOAL_S,
                tolerance_m=GOAL_TOLERANCE_M,
                latched=latched,
                **settled,
            )
        finally:
            self.session_stop.set()
            self.resume_paused()
            for undo in self.undo:
                undo()
            self.undo.clear()
            if self.sampling is not None:
                self.sampling.rpc.stop()
            self.sampling = None
            if peer is not None:
                peer.stop()
            if peer_log is not None:
                peer_log.close()
            if pc2 is not None:
                pc2.stop()
            for proxy in proxies:
                proxy.close()
            router.close()

    # ---- the session -----------------------------------------------------------------
    def run(self) -> None:
        threading.Thread(target=self.read_refs, daemon=True).start()
        self.sim.start(self)
        self.start_session("a")
        self.await_ready()
        self.case_frames()
        self.results["runs"]["a"]["truth_setup"] = self.truth_setup()
        self.case_goal_1m()
        self.case_agent_session()
        self.case_pc2_only_stop()
        self.case_latch_same_run()
        self.case_root_sigkill()
        self.end_session()
        self.start_session("b")
        self.await_ready()
        self.results["runs"]["b"]["truth_setup"] = self.truth_setup()
        self.case_workstation_lost()
        self.end_session()
        self.case_single_robot_path()
        failed = [c["name"] for c in self.results["cases"] if not c["pass"]]
        self.results["status"] = "failed" if failed else "passed"
        self.results["failed_cases"] = failed

    def close(self) -> None:
        try:
            self.end_session()
        finally:
            self.stop_threads.set()
            self.sim.stop()
            try:
                rows = [json.loads(line) for line in (self.r / "physics.jsonl").open()]
                released = [r for r in rows if not r["band"]]
                if released:
                    lateness = [r["scheduler_lateness_s"] for r in released]
                    self.results["load"]["physics_after_release"] = {
                        "max_scheduler_lateness_s": max(lateness),
                        "p99_scheduler_lateness_s": float(np.percentile(lateness, 99)),
                        "missed_step_deadlines": released[-1]["missed_step_deadlines"]
                        - released[0]["missed_step_deadlines"],
                        "automatic_resets": released[-1]["automatic_resets"],
                    }
            except (OSError, ValueError, KeyError) as exc:
                self.results["load"]["physics_after_release"] = {"error": repr(exc)}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robots", default="222")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--groot", type=Path, required=True)
    parser.add_argument("--host-netns", required=True)
    parser.add_argument("--gpu", required=True)
    args = parser.parse_args()
    isolated(args.host_netns)
    robots = args.robots.split(",")
    if robots != ["222"]:
        raise SystemExit("S3 runs robot 222 alone; two robots are S4")
    out: Path = args.output
    out.mkdir(parents=True, exist_ok=False)
    robot = robots[0]
    profile = json.loads((HERE / "hosts-sim.json").read_text())[robot]
    r = out / f"r{robot}"
    r.mkdir()
    mount = torso_to_mid360()
    t, q = mount.translation, mount.rotation
    # The run's hosts file: the sim profile, the nominal mount (as the two-host stage) and a
    # journal folder of this run (a stand-in Host has no /xdg).
    hosts = {robot: {**profile, "journal_dir": str(r / "sessions")}}
    hosts[robot]["torso_to_sensor"] = [t.x, t.y, t.z, q.x, q.y, q.z, q.w]
    (out / "hosts.json").write_text(json.dumps(hosts, indent=2) + "\n")
    os.environ["SONIC_TWO_HOST_OUTPUT"] = str(r)
    os.environ["SONIC_TWO_HOST_REPLAY"] = str(TWO_HOST / "stamp-replay/dds-inputs.npz")
    fleet = Fleet(args, out, robot, profile)
    manifest = {
        "robots": robots,
        "netns": os.readlink("/proc/self/ns/net"),
        "host_netns": args.host_netns,
        "interfaces": socket.if_nameindex(),
        "gpu": args.gpu,
        "cpus": sorted(os.sched_getaffinity(0)),
        "blueprint": f"{BLUEPRINT} --disable agent (skills + McpServer, no LLM)",
        "revision": revision(),
        "hosts_file": hosts,
        "harness_sha256": {
            p.name: sha(p)
            for p in (
                Path(__file__),
                HERE / "run_fleet.sh",
                HERE / "fleet-site/sitecustomize.py",
                TWO_HOST / "demo_navigation_two_host.py",
                TWO_HOST / "demo_navigation_sim_worker.py",
            )
        },
        "simulation_only": [
            "DDS reader stand-in replays recorded MID360S payloads; lowstate from physics",
            "nominal URDF torso->MID360 mount stands in for the commissioned extrinsic",
            "goal cases: PointLIO and the CostMapper worker paused; truth pose/cloud and a "
            "synthetic costmap published in the robot's namespace frames",
            "stand-in Hosts are processes on loopback with their own XDG dirs",
        ],
    }
    results = fleet.results
    try:
        fleet.run()
    except Exception as exc:
        results["status"] = "failed"
        results["error"] = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        try:
            fleet.close()
        finally:
            manifest["sim"] = fleet.sim.manifest
            (out / "manifest.json").write_text(json.dumps(manifest, indent=2, default=str) + "\n")
            (out / "results.json").write_text(json.dumps(results, indent=2, default=str) + "\n")


if __name__ == "__main__":
    main()
