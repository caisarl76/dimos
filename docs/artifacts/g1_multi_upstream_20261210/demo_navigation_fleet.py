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

"""Fleet sim (S3 one robot, S4 two robots): the public fleet blueprint on stand-in Hosts with
the real sim pairs.

Everything runs in one loopback-only namespace (run_fleet.sh, spec 6.6). Per robot: the
MuJoCo worker and the native SONIC controller on the robot's DDS domain and sim ports
(hosts-sim.json). Hosts are processes: the workstation Host and stand-in Host g1-<id>, each
with its own XDG dirs. With --cpus <id>=<list>, robot <id>'s sim worker, controller and
stand-in Host (with its fragment) run under ``taskset -c <list>``; the root, the workstation
Host, the harness and the DDS recorders are not pinned (they share the container's CPUs). The root is `dimos run unitree-g1-sonic-navigation-fleet-agentic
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
import itertools
import json
import math
import os
from pathlib import Path
import re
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
from dimos.robot.unitree.g1.sonic_navigation_readiness import INPUT_BUDGETS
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
S4_ROBOTS = ["222", "224"]
# S4 (b): each robot's own scripted goal (forward_m, left_m), as the success scene and the LLM
# check's prompt. 224's 90 deg goal needs the Task 11b planner fix (e38fc8b18b): before it the
# local planner turned in place at 0.8 rad/s, which the execution module rejects.
TWO_GOALS = {"222": (1.0, 0.0), "224": (0.0, 0.5)}
# Extra diagnostic case, not part of the S4 verdict: 224's goal about 27 deg off its heading.
DIAGONAL_GOALS = {"222": (1.0, 0.0), "224": (1.0, 0.5)}
TWO_GOALS_LIMIT_S = 40.0  # the agent_session arrival limit
# S4 (c)(d): the other robot keeps walking across the event: mode-1 packets at its reference
# port with no gap over WALKING_GAP_S (planner packets come at 50 Hz), and its pelvis moves.
WALKING_GAP_S = 0.25
WALKING_MIN_M = 0.2  # pelvis displacement from the event to the end of the window
DDS_TOPICS = ("rt/lowcmd", "rt/lowstate")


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


def walking_through(rows: list[dict[str, Any]], start: float, end: float) -> dict[str, Any]:
    """Walking all through [start, end]: every planner packet is mode 1 and no gap between the
    window's edges and the mode-1 packets exceeds WALKING_GAP_S."""
    planner = [r for r in rows if r["topic"] == "planner" and start <= r["monotonic"] <= end]
    walk = [r["monotonic"] for r in planner if r["mode"] == 1]
    edges = [start, *walk, end]
    gap = max(b - a for a, b in itertools.pairwise(edges))
    return {
        "walk_packets": len(walk),
        "other_planner_packets": len(planner) - len(walk),
        "max_gap_s": gap,
        "walking": bool(walk) and len(walk) == len(planner) and gap <= WALKING_GAP_S,
    }


def readiness_view(row: dict[str, Any], blocked: str = "base_tf") -> dict[str, Any]:
    """One peer readiness row (observe_peer): is ``blocked`` valid, are all other inputs valid
    (an input's valid flag includes its freshness budget), and is the peer ready."""
    inputs = row["inputs"]
    entry = inputs.get(blocked)
    others = [name for name in INPUT_BUDGETS if name != blocked]
    return {
        "blocked_valid": entry is not None and entry[2] is True,
        "others_valid": all(name in inputs and inputs[name][2] is True for name in others),
        "invalid_others": [n for n in others if n not in inputs or inputs[n][2] is not True],
        "ready": row["ready"] is True,
        "fault": row.get("fault"),
    }


def dds_attribution(snapshot: dict[str, Any], owners: dict[int, str]) -> dict[str, dict[str, int]]:
    """A recorder snapshot (demo_dds_recorder.py) as samples per topic per owner: a robot id
    from ``owners`` (process id -> robot), "other" for a known process of no pair, "unknown"
    for a writer or participant the recorder has not identified."""
    result: dict[str, dict[str, int]] = {}
    for topic, counts in snapshot["counts"].items():
        per: dict[str, int] = {}
        for handle, n in counts.items():
            writer = snapshot["writers"].get(handle)
            pid = None if writer is None else snapshot["participants"].get(writer["participant"])
            owner = "unknown" if pid is None else owners.get(int(pid), "other")
            per[owner] = per.get(owner, 0) + n
        result[topic] = per
    return result


def dds_verdict(
    final: dict[str, dict[str, dict[str, int]]], walk: dict[str, dict[str, dict[str, int]]]
) -> dict[str, Any]:
    """S4 (0) per recorder (keyed by the robot whose domain it records): its own pair's
    lowcmd and lowstate seen, and still growing during the walk; no sample from another pair,
    "other" or "unknown" writer over the whole recording."""
    per = {}
    for robot, topics in final.items():
        foreign = {
            topic: {o: n for o, n in owners.items() if o != robot and n}
            for topic, owners in topics.items()
        }
        own = {topic: topics.get(topic, {}).get(robot, 0) for topic in DDS_TOPICS}
        own_walk = {topic: walk[robot].get(topic, {}).get(robot, 0) for topic in DDS_TOPICS}
        per[robot] = {
            "own": own,
            "own_during_walk": own_walk,
            "foreign": foreign,
            "pass": all(own.values()) and all(own_walk.values()) and not any(foreign.values()),
        }
    return {"recorders": per, "pass": bool(per) and all(r["pass"] for r in per.values())}


def cpu_list(spec: str) -> list[int]:
    """``88-95,184-191`` as CPU numbers."""
    cpus: list[int] = []
    for part in spec.split(","):
        low, _, high = part.partition("-")
        cpus += range(int(low), int(high or low) + 1)
    return cpus


def stall_summary(
    samples: list[dict[str, Any]], inputs: list[dict[str, Any]], start: float, end: float
) -> dict[str, Any]:
    """One robot over [start, end]: failed status RPCs, the longest gap between status samples
    (taken every 0.05 s) and between relayed navigation inputs (50 Hz when flowing), and the
    first moment either gap began."""

    def gaps(rows: list[dict[str, Any]]) -> tuple[float, float | None]:
        times = [r["monotonic"] for r in rows if start <= r["monotonic"] <= end]
        pairs = list(itertools.pairwise([start, *times, end]))
        worst = max(pairs, key=lambda ab: ab[1] - ab[0], default=(start, start))
        return worst[1] - worst[0], (worst[0] - start if pairs else None)

    errors = [
        r["monotonic"] - start for r in samples if start <= r["monotonic"] <= end and "error" in r
    ]
    sample_gap, sample_at = gaps(samples)
    input_gap, input_at = gaps(inputs)
    return {
        "rpc_errors": len(errors),
        "first_rpc_error_s": errors[0] if errors else None,
        "max_status_gap_s": sample_gap,
        "max_status_gap_from_s": sample_at,
        "max_input_gap_s": input_gap,
        "max_input_gap_from_s": input_at,
        "stalled": bool(errors) or sample_gap > 0.3 or input_gap > 0.3,
    }


def pinned(command: list[str], cpus: str | None) -> list[str]:
    return command if cpus is None else ["taskset", "-c", cpus, *command]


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

    def __init__(
        self, args: Any, out: Path, profile: dict[str, Any], cpus: str | None = None
    ) -> None:
        self.out = out
        self.cpus = cpus
        self.stopped = False
        self.env: dict[str, str] = {}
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
        self.env = env = {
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
                pinned(
                    [
                        str(self.native_args.groot / ".venv_sim/bin/python"),
                        "-u",
                        str(worker),
                        *("--output", str(self.out), "--host-netns", self.host_netns),
                        *("--pacing", "absolute", "--max-seconds", "1700"),
                        *("--dds-domain", str(self.domain)),
                    ],
                    self.cpus,
                ),
                cwd=self.native_args.groot,
                env=env,
                stdout=simlog,
                stderr=simlog,
            )
        )
        pump.wait(lambda: (self.out / "sim-ready").exists(), 30.0, "simulator readiness")
        self.processes.append(
            subprocess.Popen(
                pinned(command, self.cpus),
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
        self.stopped = True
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

    def __init__(
        self,
        folder: Path,
        base_port: int,
        robots: list[str],
        env: dict[str, str],
        cpus: dict[str, str | None] | None = None,
        host_env: dict[str, dict[str, str]] | None = None,
    ):
        self.folder = folder
        self.ports = {"workstation": base_port}
        self.ports |= {f"g1-{r}": base_port + 1 + i for i, r in enumerate(robots)}
        self.env = env
        self.cpus = cpus or {}
        self.host_env = host_env or {}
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
                **self.host_env.get(name, {}),
                "XDG_STATE_HOME": str(root / "state"),
                "XDG_RUNTIME_DIR": str(root / "run"),
                "HOST__NAME": name,
                "HOST__LISTEN": f"tcp/127.0.0.1:{listen_port}",
                "HOST__CONNECT": "" if workstation else ws,
                "HOST__SINGLE_RUN": "false" if workstation else "true",
                "HOST__AUTODISCOVERY": "false",
                # One worker per module on the workstation (9 for one robot, 8 more per
                # robot), so pausing one CostMapper worker pauses nothing else; the pc2 half
                # has 3 modules.
                "N_WORKERS": str(10 * (len(self.ports) - 1)) if workstation else "3",
            }
            command = pinned([str(DIMOS), "host", "start", "-f"], self.cpus.get(name))
            with (root / "host.log").open("wb") as log:
                self.processes[name] = subprocess.Popen(command, env=env, stdout=log, stderr=log)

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
    """One robot's sim pair and harness links. ``group`` is every robot of the run (the first
    one leads: it starts and ends the run's Hosts and root and holds the shared results)."""

    def __init__(
        self, args: Any, out: Path, robot: str, profile: dict[str, Any], cpus: str | None = None
    ) -> None:
        self.args, self.out, self.id = args, out, robot
        self.ns = f"g1_{robot}"
        self.profile = profile
        self.cpus = cpus
        self.group: list[Fleet] = [self]
        self.r = out / f"r{robot}"
        self.sim = SimPair(args, self.r, profile, cpus)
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
        self.recorders: list[subprocess.Popen[Any]] = []
        self.dumped = False
        self.costmap_ts = 0.0  # newest global_costmap stamp seen in this robot's namespace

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
        with (self.r / f"execution-{self.session}.jsonl").open("w") as log:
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
                    if not self.sim.stopped:
                        self.stall_dump(f"r{self.id} status RPC: {row['error']}")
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
        with (self.r / "inputs.jsonl").open("a") as log:
            log.write(json.dumps(row) + "\n")

    # ---- waiting ---------------------------------------------------------------------
    def pump(self, seconds: float) -> None:
        until = time.monotonic() + seconds
        while True:
            for fleet in self.group:
                sim = fleet.sim
                if sim.processes and not sim.stopped and not sim.alive():
                    raise RuntimeError(f"{fleet.id}: simulator/controller exited; inspect logs")
                if not sim.stopped and (fleet.r / "physics-latest.json").exists():
                    fleet.proof.update()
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
        self.mark(f"r{self.id} begin {name}")
        self.execution.begin_navigation()
        self.wait(lambda: self.nav()["phase"] == "active", 1.5, name + " begin")

    def tool(self, name: str, **arguments: Any) -> str:
        return self.mcp.call_tool_text(f"{self.ns}__{name}", arguments)

    def pelvis(self) -> tuple[float, float, float]:
        row = self.envelope()
        return row["pelvis"][0], row["pelvis"][1], yaw(row["qpos"][3:7])

    def walk(
        self, forward: float, left: float = 0.0
    ) -> tuple[str, tuple[float, float], tuple[float, float, float]]:
        """Corridor along the heading, then the agent's walk_to through the MCP server."""
        self.pump(0.05)  # fresh physics, also right after another robot's blocking MCP call
        start = self.pelvis()
        self.obstacles = corridor(start)
        self.pump(1.0)  # the planner sees the costmap the case just set
        x, y, h = start
        target = (
            x + forward * math.cos(h) - left * math.sin(h),
            y + forward * math.sin(h) + left * math.cos(h),
        )
        # A* commands reach cmd_vel only once teleop stops (MovementManager cooldown).
        self.tele_stop()
        reply = self.tool("walk_to", forward_m=forward, left_m=left)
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
        """One run for the whole group: the Hosts, the root, then each robot's harness links."""
        folder = self.out / f"hosts-{tag}"
        pids = self.out / f"pids-{tag}"
        pids.mkdir()
        base_env = {
            **os.environ,
            "PYTHONPATH": os.pathsep.join(
                [str(ROOT), str(self.args.groot), str(HERE / "fleet-site")]
            ),
            "SONIC_FLEET_PIDS": str(pids),
            "SONIC_FLEET_TF_BLOCK": str(self.out / "tf-block"),
            "SONIC_FLEET_COSTMAP_BLOCK": str(self.out / "costmap-block"),
            "G1_SONIC_HOSTS_FILE": str(self.out / "hosts.json"),
        }
        robots = [f.id for f in self.group]
        hosts = Hosts(
            folder,
            HOST_PORTS[tag],
            robots,
            base_env,
            cpus={f"g1-{f.id}": f.cpus for f in self.group},
            # The sensor sender's DDS stand-in reads this robot's physics (rt/lowstate).
            host_env={f"g1-{f.id}": {"SONIC_TWO_HOST_OUTPUT": str(f.r)} for f in self.group},
        )
        hosts.start()
        ids = {name: hosts.host_id(name) for name in hosts.ports}
        command = [str(DIMOS), "--simulation", "mujoco", "run", BLUEPRINT, "--disable", "agent"]
        for f in self.group:
            command += [f"--{f.ns}/sonicexecutionmodule.heartbeat_drop_flag", str(f.drop)]
        # ROBOT_IPS in the root's environment, as the blueprint's usage line: a --robot-ips
        # flag would be pinned into every fragment, whose zenoh sessions then also dial
        # <robot ip>:7447 (zenohservice._default_connect_endpoints).
        env = {
            **hosts.env_of("workstation"),
            "ROBOT_IPS": ",".join(f.profile["ip"] for f in self.group),
        }
        registry = Path(env["XDG_STATE_HOME"]) / "dimos/runs"
        started = time.monotonic()
        with (self.out / f"root-{tag}.log").open("wb") as log:
            root = subprocess.Popen(command, env=env, stdout=log, stderr=log)
        for f in self.group:
            f.hosts, f.root = hosts, root
        until = time.monotonic() + 400.0
        while not (entries := sorted(registry.glob("*.json"))):
            if root.poll() is not None or time.monotonic() > until:
                raise RuntimeError(f"root did not start its run; see root-{tag}.log")
            self.pump(0.5)
        run_id = json.loads(entries[0].read_text())["run_id"]
        self.results["runs"][tag] = {
            "run_id": run_id,
            "host_ids": ids,
            "ports": hosts.ports,
            "root_command": command,
            "root_robot_ips": env["ROBOT_IPS"],
            "harness_dials": "workstation" if len(robots) > 1 else f"g1-{robots[0]}",
            "deploy_s": time.monotonic() - started,
            "pinned_cpus": {
                name: sorted(psutil.Process(process.pid).cpu_affinity())
                for name, process in hosts.processes.items()
            },
            "robots": {},
        }
        # A zenoh client keeps one router. S3 (one robot) dials the stand-in Host, the pc2 side,
        # which outlives the workstation in (d); S4 dials the workstation Host, so the harness
        # rides neither robot's pinned Host.
        dial = "workstation" if len(robots) > 1 else f"g1-{robots[0]}"
        global_config.update(
            transport="zenoh",
            zenoh_mode="client",
            zenoh_connect=f"tcp/127.0.0.1:{hosts.ports[dial]}",
            zenoh_multicast=False,
            zenoh_scouting=False,
            zenoh_gossip=True,
            zenoh_shm=False,
            zenoh_domain=run_id,
            serve_coordinator_rpc=False,
        )
        for f in self.group:
            f.run_id = run_id
            f.attach(tag, ids)
        self.undo.append(
            subscribe_root_heartbeat(
                run_id, global_config, lambda seq: self.beats.append((time.monotonic(), seq))
            )
        )

    def attach(self, tag: str, ids: dict[str, str]) -> None:
        """This robot's harness links into the run: execution RPC, topics, observer, teleop."""
        self.session = tag
        self.session_stop = threading.Event()
        self.costmap_ts = 0.0  # a new run's stamps may start lower
        name = run_module_rpc_name(
            self.run_id, ids[f"g1-{self.id}"], f"{self.ns}/sonicexecutionmodule"
        )
        self.results["runs"][tag]["robots"][self.id] = {"execution_rpc": name}
        self.execution = RPCClient.remote(SonicExecutionModule, name)
        self.sampling = sampler_client(self.execution)
        self.connect_topics()
        threading.Thread(target=self.sample, daemon=True).start()
        observer = self.r / f"observer-{tag}"
        observer.mkdir()
        threading.Thread(
            target=two_host.observe_peer,
            args=(observer, self.session_stop, [tag], self.peer_seen),
            kwargs={"link_port": port(self.profile["peer_endpoint"])},
            daemon=True,
        ).start()
        threading.Thread(target=self.publish_teleop, daemon=True).start()
        threading.Thread(target=self.publish_synthetic, daemon=True).start()
        self.tele(0.0, 0.0)

    def check_affinity(self) -> None:
        """This robot's pinned processes (sim worker, controller, its stand-in Host and every
        process under it), read once running (taskset has exec'd); any outside the set raises."""
        if self.cpus is None:
            return
        assert self.hosts is not None
        want = set(cpu_list(self.cpus))
        host = f"g1-{self.id}"
        groups = {
            "sim_worker": [self.sim.processes[0].pid],
            "controller": [self.sim.processes[1].pid],
            host: [self.hosts.processes[host].pid, *(p.pid for p in self.hosts.descendants(host))],
        }
        masks: dict[str, dict[str, list[int]]] = {}
        for key, pids in groups.items():
            masks[key] = {}
            for pid in pids:
                try:
                    masks[key][str(pid)] = sorted(psutil.Process(pid).cpu_affinity())
                except psutil.NoSuchProcess:
                    continue
        self.robot_run()["affinity"] = {"set": self.cpus, "processes": masks}
        outside = [
            f"{key} {pid}"
            for key, m in masks.items()
            for pid, cpus in m.items()
            if not set(cpus) <= want
        ]
        if outside or not masks[host] or not masks["sim_worker"] or not masks["controller"]:
            raise RuntimeError(f"robot {self.id} processes outside {self.cpus}: {outside or masks}")

    def robot_run(self) -> dict[str, Any]:
        return self.results["runs"][self.session]["robots"][self.id]  # type: ignore[no-any-return]

    def await_ready(self) -> None:
        def subscribed() -> bool:
            try:
                return bool(self.execution.get_status()["subscriptions_ready"])
            except Exception:  # "starting: no status yet" until its first snapshot
                return False

        self.wait(subscribed, 60.0, "native subscriptions")
        self.robot_run()["ready_s"] = self.wait(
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

        def costmap(msg: OccupancyGrid) -> None:
            self.costmap_ts = max(self.costmap_ts, msg.ts)

        self.undo.append(topic("global_costmap", OccupancyGrid).subscribe(costmap))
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
        stamped with the latest real map stamp (the two-host stand-in). Never below the newest
        costmap already seen: a real CostMapper costmap from just before its pause can carry a
        newer stamp than the map the harness has, and the peer latches a stamp rollback
        (source_stamp_rollback:global_costmap, diagnostic runs ev-01 and tf-04)."""
        stop = self.session_stop
        while not stop.wait(0.2):
            cloud, odom = self.latest.get("global_map"), self.latest.get("odometry")
            if not self.synthetic or cloud is None or odom is None or cloud.ts < self.costmap_ts:
                continue
            grid = synthetic_grid(odom.position.x, odom.position.y, list(self.obstacles), cloud.ts)
            grid.frame_id = f"{self.ns}/odom"
            self.publish["costmap"].broadcast(None, grid)

    def truth_setup(self) -> dict[str, Any]:
        """As the two-host obstacle setup, publish PointLIO's and the CostMapper's outputs from
        truth. Neither is paused: a SIGSTOPped zenoh session stalls the shared router for
        every robot (S4 Finding 2). PointLIO's native process is ended (SIGTERM; its module
        logs the exit and stops itself); the CostMapper keeps running with its output dropped
        by the sim-only fleet-site switch (flag costmap-block/<namespace>)."""
        assert self.hosts is not None
        pids = self.out / f"pids-{self.session}"
        modules: dict[int, list[str]] = {}
        for path in pids.iterdir():
            pid, _, module = path.name.partition("-")  # <pid>-<class>-<namespace>
            modules.setdefault(int(pid), []).append(module)
        mine = {pid: names for pid, names in modules.items() if f"PointLio-{self.ns}" in names}
        lio = [
            p.pid
            for pid in mine
            for p in psutil.Process(pid).children(recursive=True)
            if p.name() == "pointlio_native"
        ]
        cost = [pid for pid, names in modules.items() if f"CostMapper-{self.ns}" in names]
        assert len(lio) == 1 and len(cost) == 1, (lio, modules)
        # Pausing it pauses nothing else.
        assert modules[cost[0]] == [f"CostMapper-{self.ns}"], modules
        flag = self.out / "costmap-block" / self.ns
        flag.parent.mkdir(exist_ok=True)
        flag.touch()
        os.kill(lio[0], signal.SIGTERM)
        psutil.Process(lio[0]).wait(timeout=10.0)
        self.truth = self.synthetic = True
        self.obstacles = []
        settled = self.settle("truth_setup")
        self.wait(self.link_ready, 30.0, "truth pose readiness")
        return {
            "pointlio_native_ended": lio[0],
            "costmap_output_dropped": {"CostMapper worker": cost[0], "flag": str(flag)},
            "workers": modules,
            **settled,
        }

    def resume_paused(self) -> None:
        """The CostMapper's output back on; any process paused by the S3 (h) two-host path
        resumed."""
        (self.out / "costmap-block" / self.ns).unlink(missing_ok=True)
        for pid in self.paused:
            try:
                os.kill(pid, signal.SIGCONT)
            except ProcessLookupError:
                pass
        self.paused.clear()

    def detach(self) -> None:
        """This robot's harness links out of the run (the threads, topics and RPC clients)."""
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
        self.peer_seen.clear()

    def end_session(self) -> None:
        for fleet in self.group:
            fleet.detach()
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
            for fleet in self.group:
                fleet.hosts = None
        default_session_pool.close_all()

    # ---- diagnosis -------------------------------------------------------------------
    def mark(self, name: str) -> None:
        """A harness step with its time, to line up with load.jsonl and the logs."""
        with (self.out / "marks.jsonl").open("a") as log:
            log.write(
                json.dumps({"mark": name, "monotonic": time.monotonic(), "wall": time.time()})
                + "\n"
            )

    def stall_dump(self, reason: str) -> None:
        """Once per run, on the first failed status RPC: py-spy stacks of the root and of every
        Python process under the Hosts, in the background (diagnosis only)."""
        lead = self.group[0]
        spy = Path(sys.executable).with_name("py-spy")
        if lead.dumped or lead.hosts is None or lead.root is None or not spy.exists():
            return
        lead.dumped = True
        hosts, root = lead.hosts, lead.root

        def dump() -> None:
            procs = [psutil.Process(root.pid)]
            for name, process in hosts.processes.items():
                procs += [psutil.Process(process.pid), *hosts.descendants(name)]
            with (self.out / "stall-dump.txt").open("w") as log:
                log.write(f"{reason}\nmonotonic {time.monotonic()} wall {time.time()}\n")
                for proc in procs:
                    try:
                        if "python" not in proc.name() and "dimos" not in proc.name():
                            continue
                        result = subprocess.run(
                            [str(spy), "dump", "--pid", str(proc.pid)],
                            capture_output=True,
                            text=True,
                            timeout=20,
                        )
                        log.write(
                            f"== {proc.pid} {proc.cmdline()[-3:]}\n{result.stdout}{result.stderr}\n"
                        )
                    except (psutil.Error, subprocess.TimeoutExpired) as exc:
                        log.write(f"== {proc.pid}: {exc!r}\n")
                    log.flush()

        threading.Thread(target=dump, daemon=True).start()

    def sample_load(self) -> None:
        """Every second until the run ends: CPU per group, and the busiest processes under the
        workstation Host (with their modules from the pid files)."""
        groups = self.cpu_groups()
        assert self.hosts is not None
        hosts, stop = self.hosts, self.session_stop
        pids = self.out / f"pids-{self.session}"
        seen: dict[int, psutil.Process] = {}  # cpu_percent needs the same object across rounds
        with (self.out / "load.jsonl").open("a") as log:
            while not stop.wait(1.0):
                row: dict[str, Any] = {"monotonic": time.monotonic(), **self.cpu_read(groups)}
                modules: dict[int, list[str]] = {}
                for path in pids.iterdir():
                    pid, _, module = path.name.partition("-")
                    modules.setdefault(int(pid), []).append(module)
                top = []
                for proc in hosts.descendants("workstation"):
                    proc = seen.setdefault(proc.pid, proc)
                    try:
                        top.append((proc.cpu_percent(None), proc.pid, proc.name()))
                    except psutil.Error:
                        continue
                row["workstation_top"] = [
                    [round(c, 1), pid, name, modules.get(pid, [])]
                    for c, pid, name in sorted(top, reverse=True)[:8]
                ]
                log.write(json.dumps(row) + "\n")
                log.flush()

    # ---- load ------------------------------------------------------------------------
    def cpu_groups(self) -> dict[str, list[psutil.Process]]:
        assert self.hosts is not None and self.root is not None
        groups = {"root": [psutil.Process(self.root.pid)], "harness": [psutil.Process()]}
        for fleet in self.group:
            groups[f"sim_{fleet.id}"] = [psutil.Process(fleet.sim.processes[0].pid)]
            groups[f"native_{fleet.id}"] = [psutil.Process(fleet.sim.processes[1].pid)]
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
        rows = (self.r / "observer-a/peer-readiness.jsonl").read_text().splitlines()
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

    # ---- S4: two robots ------------------------------------------------------------------
    def start_recorders(self) -> None:
        """S4 (0): one DDS recorder per sim pair's domain, in the sim venv, not pinned."""
        for fleet in self.group:
            log = (fleet.r / "dds-recorder.log").open("wb")
            command = [
                str(self.args.groot / ".venv_sim/bin/python"),
                "-u",
                str(HERE / "demo_dds_recorder.py"),
                *("--domain", str(fleet.sim.domain)),
                *("--output", str(fleet.r / "dds-recorder.json")),
                *("--stop", str(fleet.r / "dds-recorder-stop")),
            ]
            self.recorders.append(
                subprocess.Popen(
                    command, cwd=self.args.groot, env=fleet.sim.env, stdout=log, stderr=log
                )
            )

    def stop_recorders(self) -> None:
        for fleet in self.group:
            (fleet.r / "dds-recorder-stop").touch()
        for process in self.recorders:
            try:
                process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        self.recorders.clear()

    def dds_owners(self) -> dict[int, str]:
        """Process id -> robot: each sim pair's worker and controller and their children."""
        owners: dict[int, str] = {}
        for fleet in self.group:
            for process in fleet.sim.processes:
                try:
                    root = psutil.Process(process.pid)
                    procs = [root, *root.children(recursive=True)]
                except psutil.NoSuchProcess:
                    continue
                owners |= {p.pid: fleet.id for p in procs}
        return owners

    def dds_counts(self, owners: dict[int, str]) -> dict[str, dict[str, dict[str, int]]]:
        """Per recorder (keyed by the robot whose domain it records): samples per topic per
        owner; empty until the recorder has written its first snapshot."""
        counts = {}
        for fleet in self.group:
            try:
                snapshot = json.loads((fleet.r / "dds-recorder.json").read_text())
            except (OSError, ValueError):
                snapshot = {"counts": {}, "writers": {}, "participants": {}}
            counts[fleet.id] = dds_attribution(snapshot, owners)
        return counts

    def case_dds_isolation(self) -> None:
        """S4 (0): each recorder sees its own pair; while 222 walks, neither sees the other."""
        name = "dds_isolation"
        walker = self.group[0]
        owners = self.dds_owners()

        def own_seen() -> bool:
            counts = self.dds_counts(owners)
            return all(
                counts[f.id].get(t, {}).get(f.id, 0) > 0 for f in self.group for t in DDS_TOPICS
            )

        try:
            baseline_s: float | None = self.wait(own_seen, 30.0, "DDS recorders see their pairs")
        except TimeoutError:
            baseline_s = None
        before = self.dds_counts(owners)
        walk: dict[str, Any] = {}
        if baseline_s is not None:
            walker.begin(name)
            reply, _, start = walker.walk(GOAL_M)
            t0 = time.monotonic()
            try:
                walker.wait(lambda: walker.walked(start) >= 0.3, 20.0, name + " walking")
                walker.pump(2.0)
            except TimeoutError:
                pass
            t1 = time.monotonic()
            walk = {
                "reply": reply,
                "window_s": t1 - t0,
                "walk_packets": len(walker.walks(t0, t1)),
                "walked_m": walker.walked(start),
            }
            walk["settled"] = walker.operator_end(name)
        after = self.dds_counts(owners)
        self.stop_recorders()
        delta = {
            robot: {
                topic: {o: n - before[robot].get(topic, {}).get(o, 0) for o, n in per.items()}
                for topic, per in topics.items()
            }
            for robot, topics in after.items()
        }
        verdict = dds_verdict(after, delta)
        passed = self.case(
            name,
            baseline_s is not None and walk.get("walk_packets", 0) > 0 and verdict["pass"],
            own_pair_seen_after_s=baseline_s,
            domains={f.id: f.sim.domain for f in self.group},
            owner_pids=owners,
            walk_of=walker.id,
            walk=walk,
            counts_before_walk=before,
            counts_final=after,
            counts_during_walk=delta,
            verdict=verdict,
            writer_identity="sample publication_handle -> DCPSPublication instance -> "
            "participant -> __Pid (demo_dds_recorder.py)",
        )
        if not passed:
            raise RuntimeError("S4 (0) DDS isolation failed: S4 stops here (spec 6.6)")

    def readiness_rows(self, start: float, end: float) -> list[dict[str, Any]]:
        path = self.r / f"observer-{self.session}/peer-readiness.jsonl"
        rows = []
        for line in path.read_text().splitlines():
            try:
                row = json.loads(line)
            except ValueError:  # the line the observer is writing now
                continue
            if "inputs" in row and start <= row["monotonic"] <= end:
                rows.append(row)
        return rows

    def case_tf_isolation(self) -> None:
        """S4 (a): only 224's TF publication blocked (fleet-site TF block, sim only): 224's
        base_tf not refreshed and 224 not ready, its other inputs valid; 222's TF flowing and
        222 ready. Then 224's TF restored: its base_tf valid and ready again."""
        name = "tf_isolation"
        kept, blocked = self.group
        flag = self.out / "tf-block" / blocked.ns
        flag.parent.mkdir(exist_ok=True)
        flag.touch()
        t_block = time.monotonic()
        self.mark("tf block")
        self.pump(1.5)  # over the 0.35 s base_tf budget
        edges = {f.id: f.tf_edges for f in self.group}
        t_from = time.monotonic()
        self.pump(2.0)
        t_to = time.monotonic()
        edges = {f.id: f.tf_edges - edges[f.id] for f in self.group}
        views = {
            f.id: [readiness_view(r) for r in f.readiness_rows(t_from, t_to)] for f in self.group
        }
        flag.unlink()
        t_restore = time.monotonic()
        self.mark("tf restore")

        def restored() -> bool:
            rows = blocked.readiness_rows(t_restore, math.inf)
            return any(readiness_view(r)["blocked_valid"] and r["ready"] for r in rows)

        try:
            restored_s: float | None = self.wait(restored, 6.0, name + " restore")
        except TimeoutError:
            restored_s = None
        series_end = time.monotonic() + 2.0
        try:  # before (b): the harness's own link view of 224 ready again
            link_s: float | None = self.wait(blocked.link_ready, 6.0, name + " link ready")
        except TimeoutError:
            link_s = None
        b, k = views[blocked.id], views[kept.id]
        blocked_ok = bool(b) and all(
            not v["blocked_valid"] and v["others_valid"] and not v["ready"] for v in b
        )
        kept_ok = bool(k) and all(v["blocked_valid"] and v["ready"] for v in k)
        self.case(
            name,
            blocked_ok
            and kept_ok
            and edges[blocked.id] == 0
            and edges[kept.id] > 0
            and restored_s is not None
            and link_s is not None,
            blocked_robot=blocked.id,
            mechanism="fleet-site/sitecustomize.py drops SonicNavigationSensorReceiver TF "
            f"publication in namespace {blocked.ns} while {flag} exists (sim-only)",
            window_after_block_s=[t_from - t_block, t_to - t_block],
            base_edges_in_window=edges,
            readiness_in_window={
                robot: {
                    "rows": len(v),
                    "base_tf_valid": sorted({x["blocked_valid"] for x in v}),
                    "others_valid": sorted({x["others_valid"] for x in v}),
                    "ready": sorted({x["ready"] for x in v}),
                    "faults": sorted({str(x["fault"]) for x in v}),
                    "invalid_others": sorted({n for x in v for n in x["invalid_others"]}),
                }
                for robot, v in views.items()
            },
            restored_after_s=restored_s,
            link_ready_after_restore_s=link_s,
            # 224's own base_tf entry, [after_block_s, age_s, valid, ready, fault], from 1 s
            # before the block to 2 s after the restore.
            base_tf_224_entry=[
                [
                    round(r["monotonic"] - t_block, 3),
                    r["inputs"]["base_tf"][0],
                    r["inputs"]["base_tf"][2],
                    r["ready"],
                    r["fault"],
                ]
                for r in blocked.readiness_rows(t_block - 1.0, max(series_end, time.monotonic()))
                if "base_tf" in r["inputs"]
            ],
            restore_after_block_s=t_restore - t_block,
            costmap_switch=self.costmap_switch_counts(),
        )

    def costmap_switch_counts(self) -> dict[str, Any]:
        """Per robot: the CostMapper outputs the sim-only switch dropped so far and when the
        last one came (its worker keeps consuming the map while its output is replaced)."""
        counts = {}
        for fleet in self.group:
            path = self.out / "costmap-block" / f"{fleet.ns}.dropped"
            try:
                counts[fleet.id] = json.loads(path.read_text())
            except (OSError, ValueError):
                counts[fleet.id] = None
        return counts

    def stop_check(self, event: float) -> dict[str, Any]:
        """A stopped robot: walking just before the event, last walk command within the limit,
        the `end` command sent within the limit, idle from the limit to now."""
        last = max(self.walks(event - 5.0), default=None)
        after = self.after_stop(event, time.monotonic())
        end_s = after["end_command_after_event_s"]
        return {
            "walk_commands_in_0_5s_before": bool(self.walks(event - 0.5, event)),
            "last_walk_after_event_s": None if last is None else last - event,
            "after_stop": after,
            "pass": bool(self.walks(event - 0.5, event))
            and last is not None
            and last - event <= STOP_LIMIT_S
            and end_s is not None
            and end_s <= STOP_LIMIT_S
            and after["idle"],
        }

    def keeps_walking(self, event: float, pelvis: list[float]) -> dict[str, Any]:
        """The other robot walked on across the event (reference packets and physics)."""
        through = walking_through(list(self.refs), event - 0.5, event + STOP_LIMIT_S + 0.5)
        moved = math.dist(self.proof.latest["pelvis"][:2], pelvis[:2])
        return {
            **through,
            "pelvis_moved_m": moved,
            "pass": through["walking"] and moved >= WALKING_MIN_M,
        }

    def both_walking(self, name: str) -> dict[str, str] | None:
        """Operator begin and a 2 m walk_to on every robot, then both moving. If not both moving
        within 20 s: a failing case row with what each robot did, recovery, and None."""
        for fleet in self.group:
            fleet.begin(name)
        walks = {f.id: f.walk(WALK_M) for f in self.group}
        replies = {robot: w[0] for robot, w in walks.items()}
        try:
            self.wait(
                lambda: all(f.walked(walks[f.id][2]) >= 0.3 and f.moving() for f in self.group),
                20.0,
                name + " both walking",
            )
            return replies
        except TimeoutError:
            evidence = {
                f.id: {
                    "reply": replies[f.id],
                    "walked_m": f.walked(walks[f.id][2]),
                    "moving": f.moving(),
                }
                for f in self.group
            }
            settled = {f.id: f.recover(name) for f in self.group}
            self.case(
                name, False, error="not both walking within 20 s", robots=evidence, settled=settled
            )
            return None

    def case_two_goals(
        self, name: str = "two_goals", plan: dict[str, tuple[float, float]] = TWO_GOALS
    ) -> None:
        """S4 (b): scripted g1_222__walk_to(1.0, 0) and g1_224__walk_to(0, 0.5); both arrive.
        With ``name="two_goals_diagonal"`` and DIAGONAL_GOALS: the extra diagnostic case,
        recorded under results["extra_cases"], not in the verdict."""
        mark = time.monotonic()
        for fleet in self.group:
            fleet.begin(name)
        groups = self.cpu_groups()
        goals = {f.id: f.walk(*plan[f.id]) for f in self.group}
        started, reached = time.monotonic(), dict.fromkeys(goals)
        while None in reached.values() and time.monotonic() - started < TWO_GOALS_LIMIT_S:
            self.pump(0.1)
            for f in self.group:
                target = goals[f.id][1]
                if (
                    reached[f.id] is None
                    and math.dist(f.proof.latest["pelvis"][:2], target) < GOAL_TOLERANCE_M
                ):
                    reached[f.id] = time.monotonic() - started
        self.results["load"][f"walking_{name}"] = self.cpu_read(groups)
        robots = {}
        for f in self.group:
            reply, target, _ = goals[f.id]
            status = f.tool("navigation_status")
            error = math.dist(f.proof.latest["pelvis"][:2], target)
            settled = f.operator_end(name)
            robots[f.id] = {
                "call": [
                    f"{f.ns}__walk_to",
                    dict(zip(("forward_m", "left_m"), plan[f.id], strict=True)),
                ],
                "reply": reply,
                "reached_s": reached[f.id],
                "final_error_m": error,
                "navigation_status": status,
                "latched": f.latched_since(mark),
                **settled,
            }
        passed = all(
            "Walking" in r["reply"]
            and r["reached_s"] is not None
            and r["settled"]
            and not r["latched"]
            for r in robots.values()
        )
        evidence = {"robots": robots, "limit_s": TWO_GOALS_LIMIT_S, "tolerance_m": GOAL_TOLERANCE_M}
        if plan is TWO_GOALS:
            self.case(name, passed, **evidence)
        else:  # extra diagnostic case: reported, not part of the verdict
            row = {"name": name, "pass": passed, "evidence": evidence}
            self.results.setdefault("extra_cases", []).append(row)
            print(
                f"EXTRA {name}: {'PASS' if passed else 'FAIL'} {json.dumps(evidence, default=str)}"
            )

    def case_two_goals_diagonal(self) -> None:
        """Extra diagnostic (not in the verdict): 224's goal (1.0, 0.5), about 27 deg off."""
        self.case_two_goals("two_goals_diagonal", DIAGONAL_GOALS)

    def case_stop_one(self) -> None:
        """S4 (c): g1_222__stop_walking stops 222 (idle); 224 keeps walking."""
        name = "stop_one"
        stopped, other = self.group
        replies = self.both_walking(name)
        if replies is None:
            return
        pelvis = list(other.proof.latest["pelvis"])
        event = time.monotonic()
        stop_reply = stopped.tool("stop_walking")
        self.pump(STOP_LIMIT_S + 1.0)
        walking = other.keeps_walking(event, pelvis)
        settled = {f.id: f.recover(name) for f in self.group}
        stop = stopped.stop_check(event)  # idle up to the next operator begin
        self.case(
            name,
            all("Walking" in r for r in replies.values())
            and "Stopping" in stop_reply
            and stop["pass"]
            and walking["pass"],
            replies=replies,
            stop_tool=f"{stopped.ns}__stop_walking",
            stop_reply=stop_reply,
            stopped={stopped.id: stop},
            kept_walking={other.id: walking},
            settled=settled,
        )

    def case_sim_one_down(self) -> None:
        """S4 (d): 224's sim pair stopped while both walk; 222 keeps walking, 224 goes idle at its
        reference port. Last case: 224 has no sim afterwards."""
        name = "sim_one_down"
        kept, down = self.group
        replies = self.both_walking(name)
        if replies is None:
            return
        pelvis = list(kept.proof.latest["pelvis"])
        event = time.monotonic()
        down.sim.stop()
        self.pump(STOP_LIMIT_S + 1.0)
        walking = kept.keeps_walking(event, pelvis)
        settled = kept.recover(name)
        stop = down.stop_check(event)  # idle up to the end of the run
        t_fault, fault = down.first_fault_since(event)
        self.case(
            name,
            all("Walking" in r for r in replies.values()) and walking["pass"] and stop["pass"],
            replies=replies,
            sim_stopped=down.id,
            kept_walking={kept.id: walking},
            stopped={down.id: stop},
            down_fault=fault,
            down_fault_after_s=None if t_fault is None else t_fault - event,
            settled={kept.id: settled},
        )

    def run_s4(self) -> None:
        for fleet in self.group:
            threading.Thread(target=fleet.read_refs, daemon=True).start()
        for fleet in self.group:
            fleet.sim.start(self)
        self.start_recorders()
        self.start_session("a")
        threading.Thread(target=self.sample_load, daemon=True).start()
        for fleet in self.group:
            fleet.await_ready()
        for fleet in self.group:
            fleet.check_affinity()
        for fleet in self.group:
            fleet.robot_run()["truth_setup"] = fleet.truth_setup()
        for case in (
            self.case_dds_isolation,
            self.case_tf_isolation,
            self.case_two_goals,
            self.case_two_goals_diagonal,
            self.case_stop_one,
            self.case_sim_one_down,
        ):
            self.mark(case.__name__)
            case()
        self.mark("end")
        self.end_session()
        failed = [c["name"] for c in self.results["cases"] if not c["pass"]]
        self.results["status"] = "failed" if failed else "passed"
        self.results["failed_cases"] = failed

    # ---- diagnosis of the S4 (a) stall (not a verdict run) --------------------------
    # Diagnostic run 01 (no session begun before the trials) showed no stall in any trial.
    # Run 02 first does what S4 does before (a): case (0), with its recorders and 222's walk
    # (which leaves 222's pc2 polling peer status after the session).
    # Run 02 stalled only in the first trial (Python stacks all idle or waiting on zenoh
    # replies); events runs 01-02 (each event alone) never stalled. Run 03: the same first
    # trial and a control, recording the workstation Host (zenoh router) threads instead.
    # Run 03 (Host threads recorded) did not stall. Run 04: the (0) walk-and-end of 222
    # followed at once by a 224 block, three times; Python stacks of every workstation
    # process and of this harness, plus the Host threads. Last field: walk 222 first.
    DIAG_TRIALS = (
        ("after-case-0", "224", 3.5, True, False),
        ("after-walk-2", "224", 3.5, True, True),
        ("after-walk-3", "224", 3.5, True, True),
    )

    def spy_loop(self, folder: Path, start: float, until: float) -> None:
        """py-spy stacks, every 0.25 s from ``start`` to ``until`` (monotonic), of the root and of
        every Python process under the workstation Host, all at once per round (nonblocking;
        the Host process itself with --native for its zenoh router threads)."""
        assert self.hosts is not None and self.root is not None
        spy = Path(sys.executable).with_name("py-spy")
        host = psutil.Process(self.hosts.processes["workstation"].pid)
        procs = [
            psutil.Process(),  # this harness: its zenoh callbacks run on zenoh's threads
            psutil.Process(self.root.pid),
            host,
            *self.hosts.descendants("workstation"),
        ]
        procs = [p for p in procs if "python" in p.name() or "dimos" in p.name()]
        folder.mkdir(parents=True)
        while time.monotonic() < start:
            time.sleep(0.01)
        n = 0
        while time.monotonic() < until:
            t = time.monotonic()
            runs = {
                p.pid: subprocess.Popen(
                    [str(spy), "dump", "--nonblocking", "--pid", str(p.pid)]
                    + (["--native"] if p.pid == host.pid else []),
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                )
                for p in procs
            }
            with (folder / f"dump-{n:02d}.txt").open("w") as log:
                log.write(f"monotonic {t} after_block_s {t - start}\n")
                for pid, run in runs.items():
                    try:
                        out, _ = run.communicate(timeout=5.0)
                    except subprocess.TimeoutExpired:
                        run.kill()
                        out = "py-spy timed out"
                    log.write(f"== {pid}\n{out}\n")
            n += 1
            time.sleep(max(0.0, t + 0.25 - time.monotonic()))

    def run_diag_tf(self) -> None:
        """Diagnostic only: both robots up in the truth stand-in, then TF block trials (one
        robot's receiver TF dropped for a while, or nothing for a control), each followed by
        8 s of recovery, with per-robot stall summaries; py-spy rounds from +1.5 s to +6.5 s
        after the block start. Case (0) runs first, as in S4."""
        self.dumped = True  # no blocking one-shot dump: it would pause processes mid-trial
        for fleet in self.group:
            threading.Thread(target=fleet.read_refs, daemon=True).start()
        for fleet in self.group:
            fleet.sim.start(self)
        self.start_recorders()
        self.start_session("a")
        threading.Thread(target=self.sample_load, daemon=True).start()
        for fleet in self.group:
            fleet.await_ready()
        for fleet in self.group:
            fleet.check_affinity()
        for fleet in self.group:
            fleet.robot_run()["truth_setup"] = fleet.truth_setup()
        self.mark("case_dds_isolation")
        self.case_dds_isolation()
        folder = self.out / "tf-block"
        folder.mkdir(exist_ok=True)
        trials = []
        for i, (name, robot, seconds, dumps, walk_first) in enumerate(self.DIAG_TRIALS):
            if i:  # the first trial starts right after (0), as (a) does
                self.pump(8.0)
            if walk_first:  # as (0) does with 222
                walker = self.group[0]
                walker.begin(name)
                _, _, at = walker.walk(GOAL_M)
                walker.wait(lambda w=walker, a=at: w.walked(a) >= 0.3, 20.0, name + " walking")
                walker.pump(2.0)
                walker.operator_end(name)
            flag = None if robot is None else folder / f"g1_{robot}"
            start = time.monotonic()
            self.mark(f"trial {name} start")
            spy = None
            if dumps:
                spy = threading.Thread(
                    target=self.host_spy,
                    args=(self.out / "diag" / name / "host", start + 0.3, start + 8.0),
                    daemon=True,
                )
                spy.start()
                threading.Thread(
                    target=self.spy_loop,
                    args=(self.out / "diag" / name / "python", start + 0.5, start + 7.0),
                    daemon=True,
                ).start()
            if flag is not None:
                flag.touch()
            self.pump(seconds)
            if flag is not None:
                flag.unlink()
            end = time.monotonic()
            self.mark(f"trial {name} end")
            self.pump(max(3.0, start + 8.5 - time.monotonic()))
            if spy is not None:
                spy.join(timeout=30.0)
            trials.append(
                {
                    "trial": name,
                    "blocked": robot,
                    "block_s": seconds,
                    "py_spy": dumps,
                    "robots": {
                        f.id: stall_summary(list(f.samples), list(f.inputs), start, end + 3.0)
                        for f in self.group
                    },
                }
            )
            print(f"TRIAL {name}: {json.dumps(trials[-1])}")
        self.results["diagnostic_tf_trials"] = trials
        self.results["status"] = "diagnostic"
        self.end_session()

    def host_spy(self, folder: Path, start: float, until: float) -> None:
        """Every 0.25 s from ``start`` to ``until``: each thread of the workstation Host (its
        zenoh router) with state, kernel wait channel and CPU ticks from /proc. Every 8th round
        (about +0, +2, +4, +6 s) also a py-spy --native dump of that one process; it pauses the
        Host while sampling, so the control event gets the same dumps."""
        assert self.hosts is not None
        spy = Path(sys.executable).with_name("py-spy")
        pid = self.hosts.processes["workstation"].pid
        folder.mkdir(parents=True)
        while time.monotonic() < start:
            time.sleep(0.01)
        n = 0
        while time.monotonic() < until:
            t = time.monotonic()
            threads = []
            for task in sorted(Path(f"/proc/{pid}/task").iterdir()):
                try:
                    comm = (task / "comm").read_text().strip()
                    state = (task / "stat").read_text().rsplit(")", 1)[1].split()[0]
                    wchan = (task / "wchan").read_text().strip()
                    times = (task / "stat").read_text().rsplit(")", 1)[1].split()[11:13]
                except OSError:
                    continue
                threads.append(f"{task.name} {comm} {state} {wchan} utime,stime={','.join(times)}")
            native = (
                subprocess.run(
                    [str(spy), "dump", "--native", "--pid", str(pid)],
                    capture_output=True,
                    text=True,
                    timeout=10,
                )
                if n % 8 == 0
                else SimpleNamespace(stdout="", stderr="")
            )
            (folder / f"host-{n:02d}.txt").write_text(
                f"monotonic {t} after_event_s {t - start}\n"
                + "\n".join(threads)
                + "\n\n"
                + native.stdout
                + native.stderr
            )
            n += 1
            time.sleep(max(0.0, t + 0.25 - time.monotonic()))

    def run_diag_events(self) -> None:
        """Diagnostic only (after diagnostic TF run 02 showed the stall follows case (0), not
        the TF block): one event at a time, each watched for 10 s with per-robot stall
        summaries and Host thread records from +0.3 s to +8 s. Events: the DDS recorders
        stop (no session begun yet); 222's session ends after a walk; 224's session ends
        after a walk; nothing (control)."""
        self.dumped = True
        for fleet in self.group:
            threading.Thread(target=fleet.read_refs, daemon=True).start()
        for fleet in self.group:
            fleet.sim.start(self)
        self.start_recorders()
        self.start_session("a")
        threading.Thread(target=self.sample_load, daemon=True).start()
        for fleet in self.group:
            fleet.await_ready()
        for fleet in self.group:
            fleet.check_affinity()
        for fleet in self.group:
            fleet.robot_run()["truth_setup"] = fleet.truth_setup()
        trials = []

        def watch(name: str, event: Any) -> None:
            self.pump(8.0)
            try:
                prepared = event("prepare")
            except Exception as exc:  # e.g. a robot not ready: record, skip this event
                trials.append({"event": name, "skipped": f"{type(exc).__name__}: {exc}"})
                print(f"EVENT {name}: {json.dumps(trials[-1])}")
                return
            start = time.monotonic()
            self.mark(f"event {name}")
            spy = threading.Thread(
                target=self.host_spy,
                args=(self.out / "diag" / name, start + 0.3, start + 8.0),
                daemon=True,
            )
            spy.start()
            event("fire")
            self.pump(max(0.0, start + 10.0 - time.monotonic()))
            spy.join(timeout=30.0)
            trials.append(
                {
                    "event": name,
                    "prepared": prepared,
                    "robots": {
                        f.id: stall_summary(list(f.samples), list(f.inputs), start, start + 10.0)
                        for f in self.group
                    },
                }
            )
            print(f"EVENT {name}: {json.dumps(trials[-1], default=str)}")

        def recorders(step: str) -> Any:
            return None if step == "prepare" else self.stop_recorders()

        def session_end(fleet: Fleet) -> Any:
            def event(step: str) -> Any:
                if step == "prepare":
                    fleet.begin("diag")
                    _, _, start = fleet.walk(GOAL_M)
                    fleet.wait(lambda: fleet.walked(start) >= 0.3, 20.0, "diag walking")
                    return {"walked_m": fleet.walked(start)}
                fleet.execution.end_navigation()
                fleet.tele(0.0, 0.0)
                return None

            return event

        # Events run 01: recorders-stop alone (no session yet) gave no stall; 222 was then not
        # ready (source_stamp_rollback:global_costmap, a truth stand-in race). Run 02 order:
        # as S4 (0) ends, the session end first while the recorders still run.
        watch("session-end-222", session_end(self.group[0]))
        watch("nothing", lambda step: None)
        watch("recorders-stop", recorders)
        watch("session-end-224", session_end(self.group[1]))
        watch("session-end-222-again", session_end(self.group[0]))
        watch("nothing-again", lambda step: None)
        self.results["diagnostic_events"] = trials
        self.results["status"] = "diagnostic"
        self.end_session()

    def ss_loop(self, path: Path, stop: threading.Event) -> None:
        """Every 0.25 s until ``stop``: the namespace's TCP sockets (``ss -tnp``) summed per
        process (links, Recv-Q, Send-Q, the five fullest sockets), with each process's
        modules from the pid files."""
        pids = self.out / f"pids-{self.session}"
        with path.open("w") as log:
            while not stop.wait(0.25):
                t = time.monotonic()
                out = subprocess.run(["ss", "-tnpH"], capture_output=True, text=True).stdout
                per: dict[str, dict[str, Any]] = {}
                for line in out.splitlines():
                    parts = line.split()
                    if len(parts) < 5:
                        continue
                    state, recvq, sendq, local, peer = parts[:5]
                    found = re.search(r'\(\("([^"]+)",pid=(\d+)', line)
                    key = f"{found.group(2)} {found.group(1)}" if found else "?"
                    row = per.setdefault(key, {"links": 0, "recvq": 0, "sendq": 0, "top": []})
                    row["links"] += 1
                    row["recvq"] += int(recvq)
                    row["sendq"] += int(sendq)
                    if int(recvq) or int(sendq):
                        row["top"].append([int(recvq), int(sendq), state, local, peer])
                for row in per.values():
                    row["top"] = sorted(row["top"], key=lambda r: -(r[0] + r[1]))[:5]
                modules: dict[str, list[str]] = {}
                for f in pids.iterdir():
                    pid, _, module = f.name.partition("-")
                    modules.setdefault(pid, []).append(module)
                for key, row in per.items():
                    row["modules"] = modules.get(key.split()[0], [])
                log.write(json.dumps({"monotonic": t, "processes": per}) + "\n")
                log.flush()

    def walk_end_222(self, name: str) -> None:
        """What (0) does with 222: begin, walk_to 1 m, walk on 2 s past 0.3 m, operator end."""
        walker = self.group[0]
        walker.begin(name)
        _, _, at = walker.walk(GOAL_M)
        walker.wait(lambda: walker.walked(at) >= 0.3, 20.0, name + " walking")
        walker.pump(2.0)
        walker.operator_end(name)

    def run_diag_trigger(self, variant: str) -> None:
        """Diagnostic only: which part of (0) sets off the stall. ``as-case-0``: case (0)
        itself (recorders run through 222's walk and stop right after its session ends).
        ``no-recorders``: no recorder at all, the same walk and end. ``recorders-before``:
        the recorders stop, 4 s pass, then the same walk and end. Then at once the first
        (a) trial (224 TF blocked 3.5 s), watched to +8.5 s. TCP sockets per process
        (ss) every 0.25 s from before the walk to the end."""
        self.dumped = True
        for fleet in self.group:
            threading.Thread(target=fleet.read_refs, daemon=True).start()
        for fleet in self.group:
            fleet.sim.start(self)
        if variant != "no-recorders":
            self.start_recorders()
        self.start_session("a")
        threading.Thread(target=self.sample_load, daemon=True).start()
        for fleet in self.group:
            fleet.await_ready()
        for fleet in self.group:
            fleet.check_affinity()
        for fleet in self.group:
            fleet.robot_run()["truth_setup"] = fleet.truth_setup()
        ss_stop = threading.Event()
        threading.Thread(
            target=self.ss_loop, args=(self.out / "ss.jsonl", ss_stop), daemon=True
        ).start()
        if variant == "recorders-before":
            self.pump(2.0)
            self.mark("recorders stop")
            self.stop_recorders()
            self.pump(4.0)
        walk_start = time.monotonic()
        self.mark(f"{variant} walk start")
        if variant in ("as-case-0", "case-0-a"):
            self.case_dds_isolation()
        else:
            self.walk_end_222(variant)
        walk_end = time.monotonic()
        self.mark(f"{variant} walk end")
        start = time.monotonic()
        if variant == "case-0-a":  # the S4 cases themselves, after the stand-in fix
            self.mark("case_tf_isolation")
            self.case_tf_isolation()
        else:
            flag = self.out / "tf-block" / "g1_224"
            flag.parent.mkdir(exist_ok=True)
            self.mark("trial start")
            flag.touch()
            self.pump(3.5)
            flag.unlink()
            self.mark("trial end")
        self.pump(max(0.0, start + 8.5 - time.monotonic()))
        ss_stop.set()
        result = {
            "variant": variant,
            "walk_s": walk_end - walk_start,
            "from_walk_end": {
                f.id: stall_summary(list(f.samples), list(f.inputs), walk_end, start + 8.5)
                for f in self.group
            },
        }
        print(f"TRIGGER {json.dumps(result)}")
        self.results["diagnostic_trigger"] = result
        self.results["status"] = "diagnostic"
        self.end_session()

    def run_diag_fault(self) -> None:
        """Diagnostic only (fault injection, after the S4 verdict; zenoh config unchanged):
        both robots walk 3 m; 224's CostMapper worker, a live zenoh session on the shared
        workstation router, is SIGSTOPped for 30 s, then SIGCONTed. Measured for 222: root
        heartbeats as its stand-in Host's router delivers them (a second harness session on
        that router) and as the harness sees them, its pc2's fault, walk packets and the first
        idle at its reference port, inputs, and the router's TCP queues (ss)."""
        self.dumped = True
        for fleet in self.group:
            threading.Thread(target=fleet.read_refs, daemon=True).start()
        for fleet in self.group:
            fleet.sim.start(self)
        self.start_session("a")
        threading.Thread(target=self.sample_load, daemon=True).start()
        for fleet in self.group:
            fleet.await_ready()
        for fleet in self.group:
            fleet.check_affinity()
        for fleet in self.group:
            fleet.robot_run()["truth_setup"] = fleet.truth_setup()
        assert self.hosts is not None
        walker, frozen = self.group
        pc2_beats: list[float] = []
        pc2_view = global_config.model_copy(
            update={"zenoh_connect": f"tcp/127.0.0.1:{self.hosts.ports['g1-' + walker.id]}"}
        )
        self.undo.append(
            subscribe_root_heartbeat(
                self.run_id, pc2_view, lambda seq: pc2_beats.append(time.monotonic())
            )
        )
        ss_stop = threading.Event()
        threading.Thread(
            target=self.ss_loop, args=(self.out / "ss.jsonl", ss_stop), daemon=True
        ).start()
        pids = self.out / f"pids-{self.session}"
        cost = [
            int(f.name.partition("-")[0])
            for f in pids.iterdir()
            if f.name.endswith(f"-CostMapper-{frozen.ns}")
        ]
        assert len(cost) == 1, cost
        self.pump(3.0)
        for fleet in self.group:
            fleet.begin("fault")
        walks = {f.id: f.walk(3.0) for f in self.group}
        self.wait(
            lambda: all(f.walked(walks[f.id][2]) >= 0.3 and f.moving() for f in self.group),
            20.0,
            "fault both walking",
        )
        t_stop = time.monotonic()
        self.mark(f"SIGSTOP {frozen.ns} CostMapper {cost[0]}")
        os.kill(cost[0], signal.SIGSTOP)
        try:
            self.pump(30.0)
        finally:
            os.kill(cost[0], signal.SIGCONT)
        t_cont = time.monotonic()
        self.mark("SIGCONT")
        self.pump(6.0)
        ss_stop.set()
        start, end = t_stop - 2.0, t_cont + 6.0

        def gaps(times: list[float]) -> dict[str, Any]:
            inside = [t for t in times if start <= t <= end]
            pairs = list(itertools.pairwise([start, *inside, end]))
            worst = max(pairs, key=lambda ab: ab[1] - ab[0])
            return {
                "received": len(inside),
                "max_gap_s": worst[1] - worst[0],
                "max_gap_from_stop_s": worst[0] - t_stop,
                "gaps_over_0_5s": [
                    [round(a - t_stop, 3), round(b - a, 3)] for a, b in pairs if b - a > 0.5
                ],
            }

        walk_times = walker.walks(start, end)
        last_walk = max(walk_times, default=None)
        idle_after = [
            r["monotonic"]
            for r in list(walker.refs)
            if last_walk is not None
            and r["monotonic"] > last_walk
            and (r.get("action") == "end" or (r["topic"] == "planner" and r["mode"] == 0))
        ]
        per_second = [
            len(walker.walks(t_stop + k, t_stop + k + 1.0)) for k in range(-2, int(end - t_stop))
        ]
        t_fault, fault = walker.first_fault_since(t_stop)
        result = {
            "frozen": f"{frozen.ns} CostMapper worker pid {cost[0]}",
            "sigstop_s": t_cont - t_stop,
            "walker": walker.id,
            "walker_reply": walks[walker.id][0],
            "heartbeats_at_walker_host_router": gaps(pc2_beats),
            "heartbeats_at_harness": gaps([t for t, _ in self.beats]),
            "walker_pc2_fault": fault,
            "walker_pc2_fault_after_stop_s": None if t_fault is None else t_fault - t_stop,
            "walker_last_walk_packet_after_stop_s": None
            if last_walk is None
            else last_walk - t_stop,
            "walker_first_idle_after_last_walk_s": None
            if not idle_after
            else idle_after[0] - t_stop,
            "walker_walk_packets_per_second_from_minus_2s": per_second,
            "walker_inputs": stall_summary(list(walker.samples), list(walker.inputs), start, end),
            "walker_walked_m": walker.walked(walks[walker.id][2]),
        }
        print(f"FAULT {json.dumps(result, default=str)}")
        self.results["diagnostic_fault"] = result
        self.results["status"] = "diagnostic"
        for fleet in self.group:
            try:
                fleet.recover("fault")
            except Exception as exc:  # a faulted robot may not settle; the record is written
                print(f"recover {fleet.id}: {type(exc).__name__}: {exc}")
        self.end_session()

    # ---- the session -----------------------------------------------------------------
    def run(self) -> None:
        threading.Thread(target=self.read_refs, daemon=True).start()
        self.sim.start(self)
        self.start_session("a")
        self.await_ready()
        self.case_frames()
        self.robot_run()["truth_setup"] = self.truth_setup()
        self.case_goal_1m()
        self.case_agent_session()
        self.case_pc2_only_stop()
        self.case_latch_same_run()
        self.case_root_sigkill()
        self.end_session()
        self.start_session("b")
        self.await_ready()
        self.robot_run()["truth_setup"] = self.truth_setup()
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
            self.stop_recorders()
            for fleet in self.group:
                fleet.stop_threads.set()
                fleet.sim.stop()
                self.results["load"][f"physics_after_release_r{fleet.id}"] = fleet.physics_load()

    def physics_load(self) -> dict[str, Any]:
        try:
            rows = [json.loads(line) for line in (self.r / "physics.jsonl").open()]
            released = [r for r in rows if not r["band"]]
            if not released:
                return {}
            lateness = [r["scheduler_lateness_s"] for r in released]
            return {
                "max_scheduler_lateness_s": max(lateness),
                "p99_scheduler_lateness_s": float(np.percentile(lateness, 99)),
                "missed_step_deadlines": released[-1]["missed_step_deadlines"]
                - released[0]["missed_step_deadlines"],
                "automatic_resets": released[-1]["automatic_resets"],
            }
        except (OSError, ValueError, KeyError) as exc:
            return {"error": repr(exc)}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robots", default="222")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--groot", type=Path, required=True)
    parser.add_argument("--host-netns", required=True)
    parser.add_argument("--gpu", required=True)
    parser.add_argument(
        "--cpus",
        action="append",
        default=[],
        metavar="ID=LIST",
        help="pin robot ID's sim pair and stand-in Host to a CPU list, e.g. 222=88-95,184-191",
    )
    parser.add_argument(
        "--diagnose-tf",
        action="store_true",
        help="S4 robots only: TF block trials with stall summaries (diagnostic, not a verdict)",
    )
    parser.add_argument(
        "--diagnose-trigger",
        choices=["as-case-0", "no-recorders", "recorders-before", "case-0-a"],
        help="S4 robots only: which part of case (0) sets off the stall (diagnostic)",
    )
    parser.add_argument(
        "--diagnose-fault",
        action="store_true",
        help="S4 robots only: SIGSTOP 224's CostMapper worker while both walk (diagnostic)",
    )
    parser.add_argument(
        "--diagnose-events",
        action="store_true",
        help="S4 robots only: one event at a time with stall summaries (diagnostic)",
    )
    args = parser.parse_args()
    isolated(args.host_netns)
    robots = args.robots.split(",")
    if robots not in (["222"], S4_ROBOTS):
        raise SystemExit(f"S3 runs robot 222 alone, S4 runs {','.join(S4_ROBOTS)}")
    cpus: dict[str, str] = dict(item.split("=", 1) for item in args.cpus)
    if set(cpus) - set(robots):
        raise SystemExit(f"--cpus for a robot not in --robots: {sorted(set(cpus) - set(robots))}")
    sets = [set(cpu_list(c)) for c in cpus.values()]
    if any(0 in s for s in sets):
        raise SystemExit("--cpus must not include CPU 0")
    if any(a & b for i, a in enumerate(sets) for b in sets[i + 1 :]):
        raise SystemExit(f"--cpus sets overlap: {cpus}")
    if any(not s <= os.sched_getaffinity(0) for s in sets):
        raise SystemExit(f"--cpus outside this process's CPUs {sorted(os.sched_getaffinity(0))}")
    if cpus and shutil.which("taskset") is None:
        raise SystemExit("--cpus needs taskset")
    out: Path = args.output
    out.mkdir(parents=True, exist_ok=False)
    profiles = json.loads((HERE / "hosts-sim.json").read_text())
    mount = torso_to_mid360()
    t, q = mount.translation, mount.rotation
    # The run's hosts file: the sim profiles, the nominal mount (as the two-host stage) and a
    # journal folder per robot in this run (a stand-in Host has no /xdg).
    hosts = {}
    for robot in robots:
        (out / f"r{robot}").mkdir()
        hosts[robot] = {**profiles[robot], "journal_dir": str(out / f"r{robot}" / "sessions")}
        hosts[robot]["torso_to_sensor"] = [t.x, t.y, t.z, q.x, q.y, q.z, q.w]
    (out / "hosts.json").write_text(json.dumps(hosts, indent=2) + "\n")
    # The sensor sender's DDS stand-in reads physics under SONIC_TWO_HOST_OUTPUT; each robot
    # Host gets its own robot's folder (start_session), this is the default.
    os.environ["SONIC_TWO_HOST_OUTPUT"] = str(out / f"r{robots[0]}")
    os.environ["SONIC_TWO_HOST_REPLAY"] = str(TWO_HOST / "stamp-replay/dds-inputs.npz")
    fleets = [Fleet(args, out, robot, profiles[robot], cpus.get(robot)) for robot in robots]
    lead = fleets[0]
    for fleet in fleets:
        fleet.group = fleets
        fleet.results = lead.results
    manifest = {
        "robots": robots,
        "stage": (
            "S4 diagnostic (not a verdict)"
            if args.diagnose_tf
            or args.diagnose_events
            or args.diagnose_trigger
            or args.diagnose_fault
            else "S4"
        )
        if robots == S4_ROBOTS
        else "S3",
        "netns": os.readlink("/proc/self/ns/net"),
        "host_netns": args.host_netns,
        "interfaces": socket.if_nameindex(),
        "gpu": args.gpu,
        "cpus": sorted(os.sched_getaffinity(0)),
        "pinned_cpus": {robot: cpu_list(c) for robot, c in cpus.items()},
        "unpinned": "root, workstation Host, harness, DDS recorders: the container's CPUs",
        "blueprint": f"{BLUEPRINT} --disable agent (skills + McpServer, no LLM)",
        "revision": revision(),
        "hosts_file": hosts,
        "harness_sha256": {
            p.name: sha(p)
            for p in (
                Path(__file__),
                HERE / "run_fleet.sh",
                HERE / "demo_dds_recorder.py",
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
            "S4 (a): fleet-site drops one namespace's receiver TF publication on a flag file",
        ],
    }
    results = lead.results
    try:
        if robots == S4_ROBOTS:
            if args.diagnose_fault:
                lead.run_diag_fault()
            elif args.diagnose_trigger:
                lead.run_diag_trigger(args.diagnose_trigger)
            elif args.diagnose_events:
                lead.run_diag_events()
            elif args.diagnose_tf:
                lead.run_diag_tf()
            else:
                lead.run_s4()
        else:
            lead.run()
    except Exception as exc:
        results["status"] = "failed"
        results["error"] = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        try:
            lead.close()
        finally:
            manifest["sim"] = {f.id: f.sim.manifest for f in fleets}
            (out / "manifest.json").write_text(json.dumps(manifest, indent=2, default=str) + "\n")
            (out / "results.json").write_text(json.dumps(results, indent=2, default=str) + "\n")


if __name__ == "__main__":
    main()
