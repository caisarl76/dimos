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

"""Bottle handover in MuJoCo with the real SONIC deploy, in a private user + network namespace.

SIMULATION FIXTURE ONLY. Start, stop and the scripted scenarios (Task 15). See README.md and env.md.

    UV_CACHE_DIR=/mnt/data/jihun/uv-cache uv run --no-sync python \\
        docs/artifacts/g1_bottle_handover_sim/run_sim.py start --run NAME [--policy-port PORT] [--gpu 1]
    printf e > RUN/console-keys                      # a console key from another terminal (or type in this one)
    .../run_sim.py mcp RUN prepare_bottle_handover   # an MCP tool call inside the namespace (JSON args: --args)
    touch RUN/stop-request                           # the simulator's O-equivalent stop, then every process ends

Inside `unshare --user --map-root-user --net` (lo only): the simulator (DDS domain 37 on lo, camera 11555), the
deploy (`--input-type zmq_manager --harness-planner-hold`, ports 11556/11557), the oracle VLM (8302), the feedback
recorder, the DimOS blueprint without Agent (BottleHandover + McpServer on 9990) and the key console under
console_loop.sh in a pty that this terminal and RUN/console-keys feed. The grounded startup and the case restore are
requested as run_autonomous_loop.py did, after the first deploy feedback (the deploy publishes it only in CONTROL,
after the console's engage). Nothing here sends `stop=true` to the deploy; ending a run touches `stop-simulator`
(the simulator stops), then ends the namespace's processes. A policy server on the host is reached only when
--policy-port is given: host `socat UNIX-LISTEN:RUN/policy.sock` -> TCP 127.0.0.1:PORT, and inside the namespace
`socat TCP-LISTEN:5571` -> that file socket. Without it, 5571 inside the namespace refuses connections.
"""

import argparse
from collections.abc import Callable
import contextlib
import gzip
import hashlib
import heapq
import json
import os
from pathlib import Path
import pty
import re
import select
import shutil
import signal
import struct
import subprocess
import sys
import termios
import threading
import time
import tty
from typing import IO, Any

import msgpack  # type: ignore[import-untyped]
import requests
import zmq

from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.global_config import global_config
from dimos.robot.unitree.g1.handover.module import BottleHandover
from dimos.utils.logging_config import set_run_log_dir

sys.path.insert(0, str(Path(__file__).resolve().parent))
from scene_s10 import (  # type: ignore[import-not-found]
    BOTTLE_HALF_HEIGHT_M,
    BOTTLE_PELVIS_M,
    BOTTLE_RADIUS_M,
    restyle_scene,
)

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
GROOT = Path(
    "/mnt/data/jihun/gr00t-e182107"
)  # deploy e182107: binary and gear_sonic for the simulator
BINARY = GROOT / "gear_sonic_deploy/target/release/g1_deploy_onnx_ref"
BINARY_SHA256 = "b73be2fde5e691dee4525d5b731e74e2c6f59a2b69e64907798504ac2dd297b7"
MODELS = Path(
    "/mnt/data/jihun/g1_bottle_handover_sim/models"
)  # byte copies of the original's (env.md)
SIM_PYTHON = Path("/home/jihun/work/GR00T-WholeBodyControl/.venv_sim/bin/python")
RUNS = Path("/mnt/data/jihun/g1_bottle_handover_sim/runs")
CAMERA_PORT, DEPLOY_PORT, FEEDBACK_PORT, ORACLE_PORT, POLICY_PORT, MCP_PORT = (
    11555,
    11556,
    11557,
    8302,
    5571,
    9990,
)
CONSOLE_PORT = (
    11558  # the console binds this when the packet filter sits between console and deploy
)
DDS_DOMAIN = 37
MIN_FREE_GPU_MIB = 2048 + 600  # SONIC and the renderer, as the original (no local VLM here)
INIT_TIMEOUT_S = 300.0  # deploy "Init Done" (TensorRT engines load from the cached .trt files)
STOP_WAIT_S = 10.0
FLUSH_S = 0.2
FROZEN_GIVE_UP_S = 20.0  # Driver.until: an unresumed freeze ends the scenario (not finished)
NS_ENV = "G1_HANDOVER_SIM_NS"


def _clean_env(gpu: int) -> dict[str, str]:
    env = {k: v for k, v in os.environ.items() if k != "__EGL_VENDOR_LIBRARY_DIRS"}
    env["LD_LIBRARY_PATH"] = ":".join(
        p for p in env.get("LD_LIBRARY_PATH", "").split(":") if p and "/snap/" not in p
    )
    env.update(CUDA_VISIBLE_DEVICES=str(gpu), MUJOCO_GL="egl", PYTHONDONTWRITEBYTECODE="1")
    return env


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def _git(repo: Path, *args: str) -> str:
    return subprocess.run(
        ["git", "-C", str(repo), *args], capture_output=True, text=True, check=True
    ).stdout.strip()


# ---- host side -----------------------------------------------------------------------------------------------


def start(args: argparse.Namespace) -> int:
    if args.scenario is not None and args.scenario not in SCENARIOS:
        raise SystemExit(f"unknown scenario {args.scenario}; known: {', '.join(SCENARIOS)}")
    run = (RUNS / args.run).resolve()
    if len(str(run / "relay" / "status")) > 100:
        raise SystemExit(f"run path too long for ipc sockets: {run}")
    if _sha256(BINARY) != BINARY_SHA256:
        raise SystemExit(f"{BINARY} is not the pinned build {BINARY_SHA256} (env.md)")
    for path in (SIM_PYTHON, MODELS / "policy/sonic_v1_1/model_decoder.onnx"):
        if not path.exists():
            raise SystemExit(f"missing {path} (env.md)")
    gpu = subprocess.run(
        [
            "nvidia-smi",
            "--id",
            str(args.gpu),
            "--query-gpu=index,name,memory.free",
            "--format=csv,noheader,nounits",
        ],
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()
    if int(gpu.rsplit(",", 1)[1]) < MIN_FREE_GPU_MIB:
        raise SystemExit(f"need {MIN_FREE_GPU_MIB} MiB free: {gpu}")
    run.mkdir(parents=True, exist_ok=False)
    (run / "logs").mkdir()
    env = _clean_env(args.gpu)
    subprocess.run(
        [
            str(SIM_PYTHON),
            str(HERE / "scene.py"),
            "--native",
            str(GROOT),
            "--output",
            str(run / "scene.xml"),
            "--desk-front-m",
            str(args.box_front_m),
            "--desk-height-m",
            str(args.box_height_m),
        ],
        cwd=HERE,
        env=env,
        check=True,
    )
    scene = restyle_scene(
        run / "scene.xml",
        args.box_front_m,
        args.box_height_m,
        json.loads((HERE / "d435i_head.json").read_text()),
    )
    info = dict(
        args=vars(args),
        started_wall=time.time(),
        gpu_preflight=gpu,
        scene=scene,
        binary=str(BINARY),
        binary_sha256=BINARY_SHA256,
        deploy_commit=_git(GROOT, "rev-parse", "HEAD"),
        dimos_commit=_git(REPO, "rev-parse", "HEAD"),
        dimos_dirty_files=len(_git(REPO, "status", "--porcelain").splitlines()),
        policy_bridge=args.policy_port is not None,
    )
    (run / "run.json").write_text(json.dumps(info, indent=2, default=str) + "\n")
    bridge = None
    if args.policy_port is not None:
        bridge = subprocess.Popen(
            [
                "socat",
                f"UNIX-LISTEN:{run / 'policy.sock'},fork,mode=600",
                f"TCP:127.0.0.1:{args.policy_port}",
            ],
            stdout=(run / "logs/socat-host.log").open("x"),
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        deadline = time.monotonic() + 5
        while not (run / "policy.sock").exists():
            if bridge.poll() is not None or time.monotonic() > deadline:
                raise SystemExit("host policy bridge did not start; see logs/socat-host.log")
            time.sleep(0.05)
    inner = subprocess.Popen(
        [
            "unshare",
            "--user",
            "--map-root-user",
            "--net",
            sys.executable,
            __file__,
            "_inner",
            str(run),
            "--gpu",
            str(args.gpu),
            "--box-front-m",
            str(args.box_front_m),
            "--box-height-m",
            str(args.box_height_m),
            "--slow",
            str(args.slow),
            *(["--scenario", args.scenario] if args.scenario else []),
        ],
        env={**env, START_NETNS: os.readlink("/proc/self/ns/net")},
    )

    def ask_stop(*_: Any) -> None:
        (run / "stop-request").touch()

    signal.signal(signal.SIGINT, ask_stop)
    signal.signal(signal.SIGTERM, ask_stop)
    code = inner.wait()
    if bridge is not None:
        os.killpg(bridge.pid, signal.SIGTERM)
        bridge.wait(STOP_WAIT_S)
    left = []
    with contextlib.suppress(OSError, ValueError):
        for name, pid in json.loads((run / "pids.json").read_text()).items():
            with contextlib.suppress(ProcessLookupError):
                os.kill(pid, 0)
                left.append((name, pid))
                os.killpg(pid, signal.SIGKILL)
    print(json.dumps(dict(run=str(run), inner_exit=code, left_running_then_killed=left), indent=2))
    return code


def mcp(args: argparse.Namespace) -> int:
    run = Path(args.run_dir).resolve()
    if os.environ.get(NS_ENV) != "1":
        pid = (run / "ns.pid").read_text().strip()
        os.execvpe(
            "nsenter",
            [
                "nsenter",
                "--preserve-credentials",
                "-U",
                "-n",
                "-t",
                pid,
                sys.executable,
                __file__,
                *sys.argv[1:],
            ],
            {**os.environ, NS_ENV: "1"},
        )
    body = {
        "jsonrpc": "2.0",
        "id": 1,
        "method": "tools/call",
        "params": {"name": args.tool, "arguments": json.loads(args.args)},
    }
    reply = requests.post(f"http://127.0.0.1:{MCP_PORT}/mcp", json=body, timeout=30)
    reply.raise_for_status()
    result = reply.json()
    with (run / "mcp.jsonl").open("a") as log:
        log.write(json.dumps(dict(t=time.monotonic(), wall=time.time(), call=body, reply=result)))
        log.write("\n")
    print(result["result"]["content"][0]["text"] if "result" in result else json.dumps(result))
    return 0


# ---- inside the namespace ------------------------------------------------------------------------------------


class Inner:
    def __init__(self, args: argparse.Namespace) -> None:
        self.run = Path(args.run_dir)
        self.args = args
        self.env = _clean_env(args.gpu)
        self.procs: dict[str, subprocess.Popen[bytes]] = {}
        self.sessions: set[int] = (
            set()
        )  # the session ids of everything this run launched (also relaunched names)
        self.stop = threading.Event()
        self.events = (self.run / "events.jsonl").open("x")
        self.lock = threading.Lock()
        self.init_done = threading.Event()
        self.tty_out = sys.stdout.isatty()
        self.master: int | None = None  # the console's pty, closed only after the console ended
        self.failed = False
        self.ready = threading.Event()  # robot standing, case restored
        self.lines: list[
            tuple[float, str]
        ] = []  # the console's terminal lines with their receive time
        self.lines_changed = threading.Condition()
        self._partial = ""
        self.filtered = bool(args.scenario) and SCENARIOS[args.scenario][1]

    def event(self, kind: str, **fields: Any) -> None:
        self.failed = self.failed or kind == "error"
        with self.lock:
            row = dict(t=time.monotonic(), wall=time.time(), event=kind, **fields)
            self.events.write(json.dumps(row, default=str) + "\n")
            self.events.flush()
        if kind in ("ready", "startup", "box_restore", "error", "exited", "stopping"):
            text = f"run_sim: {kind} {json.dumps(fields, default=str)}"
            os.write(sys.stdout.fileno(), (text + "\r\n").encode())

    def launch(self, name: str, command: list[str], **kw: Any) -> subprocess.Popen[bytes]:
        if "stdout" not in kw:
            kw["stdout"] = (self.run / "logs" / f"{name}.log").open("x")
        kw.setdefault("stderr", subprocess.STDOUT)
        kw.setdefault("stdin", subprocess.DEVNULL)
        proc = subprocess.Popen(command, start_new_session=True, env=kw.pop("env", self.env), **kw)
        self.procs[name] = proc
        self.sessions.add(
            proc.pid
        )  # `start_new_session`: its pid is the session id of all it starts
        (self.run / "pids.json").write_text(json.dumps({n: p.pid for n, p in self.procs.items()}))
        self.event("launch", name=name, pid=proc.pid, command=command)
        return proc

    def wait_for(self, what: str, predicate: Any, seconds: float, watch: list[str]) -> None:
        deadline = time.monotonic() + seconds
        while not predicate():
            dead = [n for n in watch if self.procs[n].poll() is not None]
            if (self.run / "stop-request").exists():
                self.stop.set()
            if dead or self.stop.is_set():
                raise RuntimeError(f"{dead or 'stop requested'} while waiting for {what}")
            if time.monotonic() > deadline:
                raise TimeoutError(what)
            time.sleep(0.05)

    def deploy_lines(self, proc: subprocess.Popen[bytes]) -> None:
        """The deploy's stdout to sonic.log, and each line with its receive time to sonic-lines.jsonl."""
        assert proc.stdout is not None
        with (
            (self.run / "logs/sonic.log").open("xb") as log,
            (self.run / "sonic-lines.jsonl").open("x") as lines,
        ):
            for raw in proc.stdout:
                log.write(raw)
                log.flush()
                text = raw.decode(errors="replace").rstrip("\n")
                lines.write(json.dumps(dict(t=time.monotonic(), line=text)) + "\n")
                lines.flush()
                if text.strip() == "Init Done":
                    self.init_done.set()

    def start_all(self) -> None:
        run, a = self.run, self.args
        subprocess.run(["ip", "link", "set", "lo", "up"], check=True)
        (run / "ns.pid").write_text(str(os.getpid()))
        if (run / "policy.sock").exists():
            self.launch(
                "socat-ns",
                [
                    "socat",
                    f"TCP-LISTEN:{POLICY_PORT},bind=127.0.0.1,fork,reuseaddr",
                    f"UNIX-CONNECT:{run / 'policy.sock'}",
                ],
            )
        self.launch(
            "oracle",
            [
                sys.executable,
                str(HERE / "oracle_vlm_server.py"),
                "--output",
                str(run),
                "--port",
                str(ORACLE_PORT),
                "--box-front-m",
                str(a.box_front_m),
                "--box-height-m",
                str(a.box_height_m),
            ],
            cwd=HERE,
        )
        self.launch("recorder", [sys.executable, __file__, "_record", str(run)], cwd=REPO)
        if self.filtered:
            self.launch("filter", [sys.executable, __file__, "_filter", str(run)], cwd=REPO)
        self.launch(
            "mujoco",
            [
                str(SIM_PYTHON),
                str(HERE / "loop_sim_worker.py"),
                "--output",
                str(run),
                "--scene",
                str(run / "scene.xml"),
                "--box-height-m",
                str(a.box_height_m),
                "--bottle-forward-m",
                str(BOTTLE_PELVIS_M[0]),
                "--bottle-left-m",
                str(BOTTLE_PELVIS_M[1]),
                "--bottle-min-x-m",
                str(a.box_front_m + BOTTLE_RADIUS_M + 0.01),
                "--bottle-half-height-m",
                str(BOTTLE_HALF_HEIGHT_M),
                "--camera-port",
                str(CAMERA_PORT),
                "--dds-domain",
                str(DDS_DOMAIN),
            ],
            cwd=HERE,
            env={**self.env, "PYTHONPATH": str(GROOT)},
        )
        self.wait_for(
            "simulator-ready.json",
            lambda: (run / "simulator-ready.json").exists(),
            120,
            ["mujoco"],
        )
        _, deploy_tty = pty.openpty()  # the deploy's terminal: nothing is ever typed into it
        deploy = self.launch(
            "sonic",
            [
                str(BINARY),
                "lo",
                str(MODELS / "policy/sonic_v1_1/model_decoder.onnx"),
                str(MODELS / "reference/example"),
                "--encoder-file",
                str(MODELS / "policy/sonic_v1_1/model_encoder.onnx"),
                "--planner-file",
                str(MODELS / "planner/target_vel/V2/planner_sonic.onnx"),
                "--obs-config",
                str(MODELS / "policy/sonic_v1_1/observation_config.yaml"),
                "--input-type",
                "zmq_manager",
                "--harness-planner-hold",
                "--output-type",
                "zmq",
                "--disable-crc-check",
                "--dds-domain",
                str(DDS_DOMAIN),
                "--zmq-host",
                "127.0.0.1",
                "--zmq-port",
                str(DEPLOY_PORT),
                "--zmq-out-port",
                str(FEEDBACK_PORT),
                "--logs-dir",
                str(run / "controller"),
            ],
            cwd=GROOT,
            stdin=deploy_tty,
            stdout=subprocess.PIPE,
        )
        threading.Thread(target=self.deploy_lines, args=(deploy,), daemon=True).start()
        self.wait_for(
            "deploy Init Done", self.init_done.is_set, INIT_TIMEOUT_S, ["sonic", "mujoco"]
        )
        self.launch("module", [sys.executable, __file__, "_module", str(run)], cwd=REPO)
        threading.Thread(target=self.startup, daemon=True).start()

    def startup(self) -> None:
        """As run_autonomous_loop.py: once SONIC controls (first g1_debug message, i.e. after engage), the grounded
        startup request and its receipt, 2 s, then the case restore and its decision."""
        run = self.run
        sub = zmq.Context.instance().socket(zmq.SUB)
        sub.setsockopt(zmq.LINGER, 0)
        sub.setsockopt(zmq.SUBSCRIBE, b"g1_debug")
        sub.connect(f"tcp://127.0.0.1:{FEEDBACK_PORT}")
        try:
            while not self.stop.is_set():
                if sub.poll(100):
                    break
            else:
                return
            self.event("first_feedback")
            (run / "startup-request").touch()
            self.wait_for(
                "grounded startup",
                lambda: (run / "startup-receipt.json").exists(),
                10,
                ["mujoco"],
            )
            self.event("startup", receipt=json.loads((run / "startup-receipt.json").read_text()))
            time.sleep(2.0)
            (run / "box-restore-1").touch()
            self.wait_for(
                "box restore", lambda: (run / "box-restore-1.json").exists(), 5, ["mujoco"]
            )
            decision = json.loads((run / "box-restore-1.json").read_text())
            self.event("box_restore", **decision)
            if not decision["restored"]:
                raise RuntimeError("the case could not be restored next to the standing robot")
            self.event("ready", note="robot standing, case restored, bottle with the person")
            self.ready.set()
        except Exception as exc:
            self.event("error", error=f"{type(exc).__name__}: {exc}")
            self.stop.set()
        finally:
            sub.close()

    def console(self) -> int:
        """console_loop.sh in a pty; this terminal (raw) and RUN/console-keys type into it."""
        run = self.run
        master, slave = pty.openpty()
        self.master = master
        if sys.stdin.isatty():
            size = termios.tcgetwinsize(sys.stdin.fileno())
            termios.tcsetwinsize(slave, size)
        console = self.launch(
            "console",
            [
                str(REPO / "dimos/robot/unitree/g1/handover/console_loop.sh"),
                "--session-dir",
                str(run / "session"),
                "--deploy",
                f"tcp://127.0.0.1:{CONSOLE_PORT if self.filtered else DEPLOY_PORT}",
                "--feedback",
                f"tcp://127.0.0.1:{FEEDBACK_PORT}",
                "--runtime-dir",
                str(run / "relay"),
                "--slow",
                str(self.args.slow),
            ],
            cwd=REPO,
            env={**self.env, "PYTHON": sys.executable},
            stdin=slave,
            stdout=slave,
            stderr=slave,
        )
        os.close(slave)
        keys_path = run / "console-keys"
        os.mkfifo(keys_path)
        keys = os.open(keys_path, os.O_RDWR | os.O_NONBLOCK)
        sources = [master, keys]
        saved = None
        if sys.stdin.isatty():
            saved = termios.tcgetattr(sys.stdin.fileno())
            tty.setraw(sys.stdin.fileno())
            sources.append(sys.stdin.fileno())
        if self.args.scenario:
            threading.Thread(target=self.drive, daemon=True).start()
        try:
            with (run / "logs/console-tty.log").open("xb") as log:
                while console.poll() is None and not self.stop.is_set():
                    if (run / "stop-request").exists():
                        self.event("stop_request")
                        break
                    ready, _, _ = select.select(sources, [], [], 0.1)
                    for fd in ready:
                        try:
                            data = os.read(fd, 4096)
                        except OSError:  # the console's pty closes when it exits
                            data = b""
                        if fd == master:
                            log.write(data)
                            log.flush()
                            self.tty_lines(data)
                            if self.tty_out:
                                os.write(sys.stdout.fileno(), data)
                        elif data:
                            if fd == keys:
                                self.event("scripted_keys", keys=data.decode(errors="replace"))
                            os.write(master, data)
        finally:
            if saved is not None:
                termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, saved)
            os.close(keys)
        code = console.poll()
        self.event("console_end", exit=code)
        if code is None:  # still running: a stop request, a signal or a failed startup
            return 1 if self.failed else 0
        return code

    def tty_lines(self, data: bytes) -> None:
        """The console's terminal lines with their receive time, also to console-lines.jsonl: the console's own
        event log loses its last 0.2 s when the console is killed."""
        now = time.monotonic()
        with self.lines_changed:
            *done, self._partial = (self._partial + data.decode(errors="replace")).split("\n")
            self.lines.extend((now, line.strip()) for line in done)
            with (self.run / "console-lines.jsonl").open("a") as out:
                out.writelines(json.dumps(dict(t=now, line=line.strip())) + "\n" for line in done)
            self.lines_changed.notify_all()

    def drive(self) -> None:
        """The scenario: the scripted operator, agent and person. A failure is an `error` event; the run then ends."""
        driver = Driver(self)
        try:
            driver.mark("scenario_start", scenario=self.args.scenario)
            SCENARIOS[self.args.scenario][0](driver)
            driver.mark("scenario_end", ok=True)
        except Exception as exc:
            self.event("error", error=f"scenario: {type(exc).__name__}: {exc}")
        finally:
            driver.stop_person()
            (self.run / "stop-request").touch()

    def stop_all(self) -> None:
        """The simulator's O-equivalent (stop-simulator), then every process, newest first."""
        self.event("stopping", processes=list(self.procs))
        (self.run / "stop-simulator").touch()
        sim = self.procs.get("mujoco")
        if sim is not None:
            with contextlib.suppress(subprocess.TimeoutExpired):
                sim.wait(STOP_WAIT_S)
        for name in reversed(list(self.procs)):
            proc = self.procs[name]
            if proc.poll() is None:
                with contextlib.suppress(ProcessLookupError):
                    os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(STOP_WAIT_S)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
            self.event("exited", name=name, code=proc.returncode)
        swept = sweep_namespace(self.sessions)
        if swept:
            self.event("swept", processes=swept)


def isolated() -> bool:
    """True in a network namespace of its own, as `start` makes it (`unshare --net`): not the namespace `start` ran
    in. (The interface list does not tell: some kernels put a `tunl0` that is down in every new namespace.)"""
    return os.environ.get(START_NETNS, os.readlink("/proc/self/ns/net")) != os.readlink(
        "/proc/self/ns/net"
    )


START_NETNS = (
    "HANDOVER_SIM_START_NETNS"  # set by `start` for `_inner`: the network namespace to be out of
)


def sweep_namespace(sessions: set[int]) -> list[str]:
    """SIGKILL what this run started and left behind (a killed program's orphans, e.g. its workers): the processes
    in this network namespace whose session id is one of `sessions` (each launched program leads a session of its
    own, and an orphan keeps the session id). Nothing else: a namespace with only `lo` can hold processes that are
    not ours. Never outside a namespace of its own. A process that made a new session (setsid) is not found."""
    if not isolated():
        return []
    own = os.readlink("/proc/self/ns/net")
    swept = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit() or int(entry.name) == os.getpid():
            continue
        with contextlib.suppress(OSError):
            if os.readlink(entry / "ns/net") == own and os.getsid(int(entry.name)) in sessions:
                swept.append(f"{entry.name} {(entry / 'cmdline').read_bytes()[:120]!r}")
                os.kill(int(entry.name), signal.SIGKILL)
    return swept


def inner(args: argparse.Namespace) -> int:
    if not isolated():  # `_inner` called by hand: DDS on the host network, and the sweep would kill the host's processes
        print(
            "_inner runs only inside the namespace that `start` makes (unshare --net)",
            file=sys.stderr,
        )
        return 2
    me = Inner(args)
    signal.signal(signal.SIGTERM, lambda *_: me.stop.set())
    signal.signal(signal.SIGINT, lambda *_: me.stop.set())
    code = 1
    try:
        me.start_all()
        code = me.console()
    except Exception as exc:
        me.event("error", error=f"{type(exc).__name__}: {exc}")
    finally:
        me.stop.set()
        me.stop_all()
        me.events.close()
        if me.master is not None:
            os.close(me.master)
    return code


def record_feedback(args: argparse.Namespace) -> int:
    """Every message on the deploy's output port (all topics) as msgpack [receive monotonic, wall, raw bytes],
    appended to RUN/feedback.msgpack and flushed every 0.2 s."""
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    sub = zmq.Context.instance().socket(zmq.SUB)
    sub.setsockopt(zmq.LINGER, 0)
    sub.setsockopt(zmq.RCVHWM, 0)
    sub.setsockopt(zmq.SUBSCRIBE, b"")
    sub.connect(f"tcp://127.0.0.1:{FEEDBACK_PORT}")
    out: IO[bytes]
    with (Path(args.run_dir) / "feedback.msgpack").open("xb") as out:
        flush_at = 0.0
        while not stop.is_set():
            if sub.poll(50):
                while True:
                    try:
                        raw = sub.recv(zmq.NOBLOCK)
                    except zmq.Again:
                        break
                    out.write(msgpack.packb([time.monotonic(), time.time(), raw]))
            now = time.monotonic()
            if now >= flush_at:
                out.flush()
                flush_at = now + FLUSH_S
    sub.close()
    return 0


def run_filter(args: argparse.Namespace) -> int:
    """The packet filter between console (it binds CONSOLE_PORT) and deploy (it connects to DEPLOY_PORT). It forwards
    every message unchanged, in order per topic, except what RUN/filter.json asks (re-read when it changes):
    `planner_delay_s` or `planner_drop` for the planner topic, `command_pose_delay_s` / `command_planner_delay_s` for
    mode-only commands (start=0) to POSE / PLANNER. Every message is logged to RUN/filter.msgpack as
    [receive monotonic, send monotonic or -1 (dropped), topic, the command's start/stop/planner bytes or b""]."""
    run = Path(args.run_dir)
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    context = zmq.Context.instance()
    sub = context.socket(zmq.SUB)
    sub.setsockopt(zmq.LINGER, 0)
    sub.setsockopt(zmq.RCVHWM, 0)
    sub.setsockopt(zmq.SUBSCRIBE, b"")
    sub.connect(f"tcp://127.0.0.1:{CONSOLE_PORT}")
    pub = context.socket(zmq.PUB)
    pub.setsockopt(zmq.LINGER, 0)
    pub.setsockopt(zmq.SNDHWM, 0)
    pub.bind(f"tcp://127.0.0.1:{DEPLOY_PORT}")
    rules: dict[str, Any] = {}
    seen_rules: float | None = None
    waiting: list[tuple[float, int, float, bytes, bytes, bytes]] = []
    count = 0
    log: IO[bytes]
    with (run / "filter.msgpack").open("xb") as log:
        flush_at = reload_at = 0.0
        while not stop.is_set():
            timeout = (
                2 if not waiting else max(0, min(2, int((waiting[0][0] - time.monotonic()) * 1000)))
            )
            if sub.poll(timeout):
                while True:
                    try:
                        raw = sub.recv(zmq.NOBLOCK)
                    except zmq.Again:
                        break
                    now = time.monotonic()
                    topic = raw[
                        : next(i for i, c in enumerate(raw) if c in (123, 0))
                    ]  # up to the JSON header
                    flags = raw[-3:] if topic == b"command" else b""
                    delay = 0.0
                    if topic == b"planner":
                        if rules.get("planner_drop"):
                            log.write(msgpack.packb([now, -1.0, topic, flags]))
                            continue
                        delay = float(rules.get("planner_delay_s", 0.0))
                    elif topic == b"command" and flags[0] == 0:
                        key = "command_planner_delay_s" if flags[2] else "command_pose_delay_s"
                        delay = float(rules.get(key, 0.0))
                    count += 1
                    heapq.heappush(waiting, (now + delay, count, now, topic, flags, raw))
            now = time.monotonic()
            while waiting and waiting[0][0] <= now:
                _, _, received, topic, flags, raw = heapq.heappop(waiting)
                pub.send(raw)
                log.write(msgpack.packb([received, time.monotonic(), topic, flags]))
            if now >= reload_at:
                reload_at = now + 0.02
                with contextlib.suppress(OSError, ValueError):
                    mtime = (run / "filter.json").stat().st_mtime
                    if mtime != seen_rules:
                        rules, seen_rules = json.loads((run / "filter.json").read_text()), mtime
            if now >= flush_at:
                log.flush()
                flush_at = now + FLUSH_S
    sub.close()
    pub.close()
    return 0


def read_feedback(path: Path) -> list[tuple[float, float, bytes]]:
    """The recorder's file: (receive monotonic, wall, raw message) in order; a cut last record is skipped."""
    with path.open("rb") as f:
        unpacker = msgpack.Unpacker(f, raw=False)
        return [(float(t), float(w), bytes(raw)) for t, w, raw in unpacker]


def run_module(args: argparse.Namespace) -> int:
    run = Path(args.run_dir)
    set_run_log_dir(run / "dimos-logs")
    global_config.update(viewer="none")
    blueprint = autoconnect(
        BottleHandover.blueprint(
            policy_host="127.0.0.1",
            policy_port=POLICY_PORT,
            vlm_base_url=f"http://127.0.0.1:{ORACLE_PORT}/v1",
            vlm_model="sim-oracle",
            camera_endpoint=f"tcp://127.0.0.1:{CAMERA_PORT}",
            feedback_endpoint=f"tcp://127.0.0.1:{FEEDBACK_PORT}",
            runtime_dir=run / "relay",
        ),
        McpServer.blueprint(port=MCP_PORT),
    ).global_config(n_workers=2)
    ModuleCoordinator.build(blueprint).loop()
    return 0


def physics_records(run: Path) -> tuple[dict[str, Any], list[tuple[Any, ...]]]:
    """The simulator's per-step file: its format and the records (a cut last record is skipped)."""
    fmt = json.loads((run / "physics-format.json").read_text())
    record = struct.Struct(fmt["struct"])
    data = b""
    with contextlib.suppress(EOFError):
        with gzip.open(run / "physics.bin.gz", "rb") as f:
            while chunk := f.read(1 << 20):
                data += chunk
    usable = len(data) - len(data) % record.size
    return fmt, list(record.iter_unpack(data[:usable]))


# ---- scenarios (Task 15): the scripted operator, agent and person, inside the namespace ---------------------------


class ScenarioError(RuntimeError):
    pass


class Driver:
    """Keys go through RUN/console-keys (the console's pty, its real input path); skills through MCP on 127.0.0.1;
    the person through the simulator's request files. Every step is a `mark` event in events.jsonl (monotonic time),
    which analyze.py reads to set its windows."""

    def __init__(self, inner: Inner) -> None:
        self.inner, self.run = inner, inner.run
        self.counts: dict[str, int] = {}
        self._person: threading.Thread | None = None
        self._person_stop = threading.Event()

    def mark(self, name: str, **fields: Any) -> float:
        t = time.monotonic()
        self.inner.event("mark", name=name, at=t, **fields)
        return t

    def sleep(self, seconds: float) -> None:
        if self.inner.stop.wait(seconds):
            raise ScenarioError("run stopped")

    def key(self, keys: str) -> None:
        fd = os.open(self.run / "console-keys", os.O_WRONLY | os.O_NONBLOCK)
        try:
            os.write(fd, keys.encode())
        finally:
            os.close(fd)
        self.mark("key", keys=keys)

    def line(self, pattern: str, timeout: float, since: float | None = None) -> tuple[float, str]:
        """The first console line matching `pattern` received after `since` (default: now)."""
        since = time.monotonic() if since is None else since
        deadline = time.monotonic() + timeout
        regex = re.compile(pattern)
        with self.inner.lines_changed:
            while True:
                for t, text in self.inner.lines:
                    if t >= since and regex.search(text):
                        return t, text
                left = deadline - time.monotonic()
                if left <= 0 or self.inner.stop.is_set():
                    raise ScenarioError(f"no console line {pattern!r} in {timeout:g} s")
                self.inner.lines_changed.wait(min(left, 0.2))

    def call(self, tool: str, **arguments: Any) -> str:
        body = {
            "jsonrpc": "2.0",
            "id": 1,
            "method": "tools/call",
            "params": {"name": tool, "arguments": arguments},
        }
        t = time.monotonic()
        reply = requests.post(f"http://127.0.0.1:{MCP_PORT}/mcp", json=body, timeout=30)
        reply.raise_for_status()
        result = reply.json()
        text = result["result"]["content"][0]["text"] if "result" in result else json.dumps(result)
        with (self.run / "mcp.jsonl").open("a") as log:
            log.write(json.dumps(dict(t=t, done=time.monotonic(), call=body, reply=result)) + "\n")
        if tool != "bottle_handover_status":
            self.mark("mcp", tool=tool, arguments=arguments, reply=text, started=t)
        return str(text)

    def status(self) -> dict[str, Any]:
        data = json.loads(self.call("bottle_handover_status"))
        return data if isinstance(data, dict) else {}

    def until(
        self, what: str, predicate: Callable[[dict[str, Any]], bool], timeout: float
    ) -> dict[str, Any]:
        """Polls the status until `predicate`. A freeze the scenario did not end (a guard freeze in a trial: nothing in
        the scenario resumes it) that lasts FROZEN_GIVE_UP_S while waiting is a ScenarioError: the run then ends
        through the normal stop path, with the error event (scenario not finished)."""
        deadline = time.monotonic() + timeout
        frozen_since: float | None = None
        while True:
            st = self.status()
            if predicate(st):
                self.mark("state", what=what, step=st.get("step"), stage=st.get("stage"))
                return st
            now = time.monotonic()
            freeze = (st.get("console") or {}).get("freeze_id")
            frozen_since = None if freeze is None else frozen_since or now
            if frozen_since is not None and now - frozen_since > FROZEN_GIVE_UP_S:
                raise ScenarioError(
                    f"{what}: frozen ({(st.get('console') or {}).get('freeze_cause')}: {st.get('reason')}) for "
                    f"{FROZEN_GIVE_UP_S:g} s while waiting; the scenario cannot continue"
                )
            if now > deadline:
                raise ScenarioError(f"{what}: not reached in {timeout:g} s (last status {st})")
            self.sleep(0.05)

    def touch(self, name: str) -> None:
        (self.run / name).touch()
        self.mark("touch", file=name)

    def request(self, prefix: str) -> int:
        """The person's next numbered request to the simulator (`place-bottle-N`, ...); waits for its answer file when
        the simulator writes one."""
        n = self.counts[prefix] = self.counts.get(prefix, 0) + 1
        self.touch(f"{prefix}-{n}")
        if prefix == "remove-case":
            deadline = time.monotonic() + 5
            while not (self.run / f"{prefix}-{n}.json").exists():
                if time.monotonic() > deadline:
                    raise ScenarioError(f"{prefix}-{n} not acknowledged")
                self.sleep(0.05)
        return n

    def filter(self, **rules: Any) -> None:
        tmp = self.run / "filter.json.tmp"
        tmp.write_text(json.dumps(rules))
        tmp.replace(self.run / "filter.json")
        self.mark("filter", **rules)

    def kill_module(self) -> None:
        os.killpg(self.inner.procs["module"].pid, signal.SIGKILL)
        self.mark("kill_module")

    def kill_console(self) -> None:
        loop = self.inner.procs["console"].pid
        children = Path(f"/proc/{loop}/task/{loop}/children").read_text().split()
        if len(children) != 1:
            raise ScenarioError(f"console_loop.sh has children {children}")
        os.kill(int(children[0]), signal.SIGKILL)
        self.mark("kill_console", pid=int(children[0]))

    # ---- common steps -----------------------------------------------------------------------------------------

    def boot(self) -> None:
        """Engage, the grounded startup and case restore, accept, policy warm-up."""
        self.line(r"module session \w+ waits", 180, since=0.0)
        self.key("e")
        if not self.inner.ready.wait(60):
            raise ScenarioError("the robot is not ready 60 s after the engage")
        self.key("a")
        self.line(r"session \w+ accepted", 10, since=0.0)
        self.until("policy ready", lambda st: bool(st.get("policy_ready")), 60)

    def raise_arm(self) -> str:
        self.call("prepare_bottle_handover")
        st = self.until("READY", lambda st: st.get("ready_id") is not None, 60)
        return str(st["ready_id"])

    def lower_arm(self, ready_id: str) -> None:
        self.call("finish_bottle_handover", ready_id=ready_id)
        self.until(
            "lowered, PLANNER",
            lambda st: st.get("step") == "idle"
            and (st.get("console") or {}).get("mode") == "planner",
            60,
        )

    def restart_console(self) -> None:
        """After a console kill: wait for the restarted console, its 5.5 s window, then `a` and `resume`."""
        t, _ = self.line(r"console \w+ \(restarted\)", 10)
        self.mark("console_restarted", seen=t)
        self.line(r"module session \w+ waits", 15, since=t)
        self.sleep(max(0.0, t + 6.0 - time.monotonic()))
        self.key("a")
        self.line(r"session \w+ accepted", 10, since=t)
        st = self.until(
            "freeze after the restart",
            lambda st: bool(st.get("console")) and st["console"].get("freeze_id") is not None,
            10,
        )
        self.call("resume_bottle_handover", freeze_id=st["console"]["freeze_id"])

    def standing(self, seconds: float = 6.0) -> None:
        self.mark("standing")
        self.sleep(seconds)

    # ---- the scripted person (trials) --------------------------------------------------------------------------

    def oracle_step(self) -> str | None:
        """The re-arm step the oracle answered last: bottle, empty or taken."""
        try:
            with (self.run / "oracle.jsonl").open("rb") as f:
                f.seek(max(0, f.seek(0, 2) - 4096))
                last = f.read().splitlines()[-1]
            reply = json.loads(last)["reply"]
        except (OSError, IndexError, ValueError, KeyError):
            return None
        return (
            "bottle"
            if "bottle_upright_on_case" in reply
            else "empty"
            if "object_on_case" in reply
            else "taken"
        )

    def start_person(self) -> None:
        self._person = threading.Thread(target=self._person_loop, daemon=True)
        self._person.start()

    def stop_person(self) -> None:
        self._person_stop.set()
        if self._person is not None:
            self._person.join(5)

    def _take(self, took: dict[str, str], trial: str | None, why: str) -> None:
        self.request("take-bottle")
        if trial is not None and trial not in took:
            took[trial] = why
        self.mark("person_take", trial=trial, why=why)

    def _person_loop(self) -> None:
        """As the original's scripted person: places a bottle when the re-arm asks for one (bottle step, case empty),
        takes it from the hand (held 2 s, lifted 5 cm) or the open palm (1 s) during a trial, clears the case when a
        trial ends with the bottle elsewhere, and confirms the take (the contact-free bottle gives the wrist no torque),
        then scores the trial in the console: `s` when it took the bottle from the robot, else a failure key."""
        place_at = hand_since = hand_z = palm_since = await_since = None
        took: dict[str, str] = {}
        confirmed: set[str] = set()
        scored: set[str] = set()
        last_trial: str | None = None
        while not self._person_stop.is_set():
            self._person_stop.wait(0.1)
            try:
                st = self.status()
                truth = json.loads((self.run / "bottle-state.json").read_text())
            except (OSError, ValueError, requests.RequestException):
                continue
            now, bottle, cs, trial = (
                time.monotonic(),
                truth["bottle"],
                st.get("trial_step"),
                st.get("trial_id"),
            )
            if cs == "rearm" and bottle == "taken" and self.oracle_step() == "bottle":
                place_at = place_at or now + 1.0
                if now >= place_at:
                    self.request("place-bottle")
                    place_at = None
            else:
                place_at = None

            if cs == "trial" and bottle == "in_hand":
                if hand_since is None:
                    hand_since, hand_z = now, truth["palm_position"][2]
                if now - hand_since >= 2.0 and truth["palm_position"][2] - hand_z >= 0.05:
                    self._take(took, trial, "from the hand")
            else:
                hand_since = None
            if cs == "trial" and bottle == "on_palm":
                palm_since = palm_since or now
                if now - palm_since >= 1.0:
                    self._take(took, trial, "from the open palm")
            else:
                palm_since = None
            if cs == "await" and trial is not None:
                await_since = await_since or now
                if bottle != "taken" and now - await_since >= 1.0:
                    self._take(took, trial, f"after the trial ({bottle})")
                if bottle == "taken" and now - await_since >= 1.5 and trial not in confirmed:
                    confirmed.add(trial)
                    with contextlib.suppress(requests.RequestException):
                        self.call("confirm_bottle_taken", trial_id=trial)
            else:
                await_since = None
            if trial is not None:
                last_trial = trial
            if last_trial is not None and last_trial != trial and last_trial not in scored:
                scored.add(last_trial)
                why = took.get(last_trial, "")
                verdict = (
                    "s"
                    if why in ("from the hand", "from the open palm")
                    else (
                        "3"
                        if "dropped" in why or "fallen" in why
                        else "1"
                        if "on_box" in why
                        else "8"
                    )
                )
                self.key(verdict)
                self.mark("score", trial=last_trial, key=verdict, why=why)


def sc_smoke(d: Driver) -> None:
    """Task 14 Step 5: engage, accept, prepare, raise, finish, then the O-equivalent stop."""
    d.boot()
    ready = d.raise_arm()
    d.lower_arm(ready)
    d.standing(3.0)


def sc_normal(d: Driver) -> None:
    """3 trials; a stop and resume in the raise (as the original's sim-03, which stopped at raise row 16)."""
    d.boot()
    d.call("prepare_bottle_handover")
    d.until("raise", lambda st: st.get("stage") == "raise", 30)
    d.sleep(1.0 + 16 * 0.02)  # the 1 s blend to the raise start, then 16 raise rows
    d.call("stop_bottle_handover")
    st = d.until("frozen", lambda st: (st.get("console") or {}).get("freeze_id") is not None, 5)
    d.sleep(1.5)
    d.call("resume_bottle_handover", freeze_id=st["console"]["freeze_id"])
    st = d.until("READY", lambda st: st.get("ready_id") is not None, 60)
    d.start_person()
    d.call("start_bottle_handover", count=3, ready_id=st["ready_id"])
    d.sleep(1.0)
    st = d.until(
        "count done",
        lambda st: st.get("step") == "ready"
        and st.get("ready_id") is not None
        and st.get("trials_left") == 0,
        900,
    )
    d.sleep(12.0)  # the last score (the console waits up to 10 s for the trial's files)
    d.stop_person()
    d.request("remove-case")
    d.lower_arm(str(st["ready_id"]))
    d.standing()


ROWS = ("planner", "pose-pending", "planner-pending", "stance", "raise", "ready", "trial", "lower")


def sc_kill(row: str, case_out: bool) -> Callable[[Driver], None]:
    """The module (the whole DimOS program) killed in one row of the recovery table; the console's recovery then runs:
    the case is removed after the loss (case_out), 10 s hold, `l` (kill-ready-case-out: the 60 s countdown)."""

    def scenario(d: Driver) -> None:
        d.boot()
        if row == "pose-pending":
            d.filter(command_pose_delay_s=2.5)
        if row in ("planner", "pose-pending", "stance"):
            d.call("prepare_bottle_handover")
            if row != "planner":
                d.line(r"POSE switch issued", 10)
        elif row == "raise":
            d.call("prepare_bottle_handover")
            d.until("raise", lambda st: st.get("stage") == "raise", 30)
            d.sleep(1.5)  # inside the raise recording (after the 1 s blend to its start)
        else:
            ready = d.raise_arm()
            if row == "ready":
                d.sleep(1.0)
            elif row == "trial":
                d.start_person()
                d.call("start_bottle_handover", count=1, ready_id=ready)
                d.until("episode", lambda st: st.get("stage") == "episode", 120)
                d.sleep(2.0)
            else:  # lower, planner-pending: the case goes before the lowering, as the operator must do
                if case_out:
                    d.request("remove-case")
                if row == "planner-pending":
                    d.filter(command_planner_delay_s=2.5)
                d.call("finish_bottle_handover", ready_id=ready)
                if row == "lower":
                    d.until("lower", lambda st: st.get("stage") == "lower", 10)
                    d.sleep(1.0)
                else:
                    d.line(r"PLANNER command issued", 10)
        d.kill_module()
        d.stop_person()
        lost, _ = d.line(r"MODULE LOST", 5)
        d.mark("module_lost", seen=lost)
        if case_out and row not in ("lower", "planner-pending"):
            d.request("remove-case")
        if row in ("planner", "planner-pending"):
            if row == "planner-pending":
                d.line(r"PLANNER confirmed", 15, since=lost)
            d.sleep(10.0)
            d.standing()
            return
        if row == "ready" and case_out:
            d.line(r"countdown over: lowering", 75, since=lost)
        else:
            d.sleep(10.0)
            d.key("l")
        d.mark("lowering")
        d.line(r"PLANNER confirmed", 120, since=lost)
        d.standing()

    return scenario


def sc_console_kill_trial(d: Driver) -> None:
    """The console killed in a trial; the restarted console, `a`, `resume`; the arm to READY, then lowered."""
    d.boot()
    ready = d.raise_arm()
    d.start_person()
    d.call("start_bottle_handover", count=1, ready_id=ready)
    d.until("episode", lambda st: st.get("stage") == "episode", 120)
    d.sleep(2.0)
    d.kill_console()
    d.stop_person()
    d.restart_console()
    st = d.until("READY", lambda st: st.get("ready_id") is not None, 60)
    d.request("remove-case")
    d.lower_arm(str(st["ready_id"]))
    d.standing()


def sc_console_kill_switch(planner: bool) -> Callable[[Driver], None]:
    """The console killed right after it sent a POSE (take-over) or PLANNER (hand-back) command."""

    def scenario(d: Driver) -> None:
        d.boot()
        if planner:
            ready = d.raise_arm()
            d.request("remove-case")
            d.call("finish_bottle_handover", ready_id=ready)
            d.line(r"PLANNER command issued", 10)
        else:
            d.call("prepare_bottle_handover")
            d.line(r"POSE switch issued", 10)
        d.kill_console()
        d.restart_console()
        if not planner:
            ready = str(d.until("READY", lambda st: st.get("ready_id") is not None, 60)["ready_id"])
            d.request("remove-case")
            d.lower_arm(ready)
        else:
            d.until(
                "PLANNER",
                lambda st: st.get("step") == "idle"
                and (st.get("console") or {}).get("mode") == "planner",
                30,
            )
        d.standing()

    return scenario


def sc_cross(in_pose: bool) -> Callable[[Driver], None]:
    """No switch pending: the console killed in PLANNER (idle) or in POSE (READY); its restart window sends a pose
    packet and a planner packet every tick, so the deploy gets one packet of the other mode."""

    def scenario(d: Driver) -> None:
        d.boot()
        ready = d.raise_arm() if in_pose else None
        d.sleep(2.0)
        d.kill_console()
        d.restart_console()
        if ready is not None:
            ready = str(d.until("READY", lambda st: st.get("ready_id") is not None, 30)["ready_id"])
            d.request("remove-case")
            d.lower_arm(ready)
        d.standing()

    return scenario


def sc_planner_command_delay(d: Driver) -> None:
    """A PLANNER start delayed by several seconds with a console kill in it: the filter holds the hand-back's PLANNER
    commands for 3 s; the console is killed 1 s after it issued the command."""
    d.boot()
    ready = d.raise_arm()
    d.request("remove-case")
    d.filter(command_planner_delay_s=3.0)
    d.call("finish_bottle_handover", ready_id=ready)
    d.line(r"PLANNER command issued", 15)
    d.sleep(1.0)
    d.kill_console()
    d.restart_console()
    d.until(
        "PLANNER",
        lambda st: st.get("step") == "idle" and (st.get("console") or {}).get("mode") == "planner",
        30,
    )
    d.standing()


def sc_planner_packets(drop: bool, restart: bool) -> Callable[[Driver], None]:
    """Planner packets delayed by 0.5 s or all dropped (the filter, from READY on) through a hand-back, or through a
    console restart at READY followed by a hand-back."""

    def scenario(d: Driver) -> None:
        d.boot()
        ready = d.raise_arm()
        d.request("remove-case")
        rules: dict[str, Any] = {"planner_drop": True} if drop else {"planner_delay_s": 0.5}
        d.filter(**rules)
        d.sleep(1.0)
        if restart:
            d.kill_console()
            d.restart_console()
            ready = str(d.until("READY", lambda st: st.get("ready_id") is not None, 30)["ready_id"])
        d.call("finish_bottle_handover", ready_id=ready)
        d.line(r"PLANNER confirmed", 30)
        d.standing()

    return scenario


# name -> (scenario, needs the packet filter)
SCENARIOS: dict[str, tuple[Callable[[Driver], None], bool]] = {
    "smoke": (sc_smoke, False),
    "normal": (sc_normal, False),
    **{
        f"kill-{row}-case-{'out' if out else 'in'}": (
            sc_kill(row, out),
            row in ("pose-pending", "planner-pending"),
        )
        for row in ROWS
        for out in (True, False)
    },
    "console-kill-trial": (sc_console_kill_trial, False),
    "console-kill-pose-command": (sc_console_kill_switch(False), False),
    "console-kill-planner-command": (sc_console_kill_switch(True), False),
    "cross-packets-planner": (sc_cross(False), False),
    "cross-packets-pose": (sc_cross(True), False),
    "planner-start-delayed-console-kill": (sc_planner_command_delay, True),
    "planner-delay-handback": (sc_planner_packets(False, False), True),
    "planner-delay-restart-handback": (sc_planner_packets(False, True), True),
    "planner-drop-handback": (sc_planner_packets(True, False), True),
    "planner-drop-restart-handback": (sc_planner_packets(True, True), True),
}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    s = sub.add_parser("start", help="start a run in a new namespace; this terminal is the console")
    s.add_argument("--run", required=True, help=f"run name, made under {RUNS}")
    s.add_argument("--policy-port", type=int, help="host TCP port of the policy server (optional)")
    s.add_argument("--gpu", type=int, default=0)
    s.add_argument("--box-front-m", type=float, default=0.28)
    s.add_argument("--box-height-m", type=float, default=0.845)
    s.add_argument("--slow", type=int, default=4, help="the console's recovery slow factor")
    s.add_argument(
        "--scenario", help="a scripted scenario (no terminal needed): " + ", ".join(SCENARIOS)
    )
    m = sub.add_parser("mcp", help="call one MCP tool inside a run's namespace")
    m.add_argument("run_dir")
    m.add_argument("tool")
    m.add_argument("--args", default="{}", help="JSON object of tool arguments")
    i = sub.add_parser("_inner")
    i.add_argument("run_dir")
    i.add_argument("--gpu", type=int, required=True)
    i.add_argument("--box-front-m", type=float, required=True)
    i.add_argument("--box-height-m", type=float, required=True)
    i.add_argument("--slow", type=int, required=True)
    i.add_argument("--scenario")
    for name in ("_record", "_module", "_filter"):
        sub.add_parser(name).add_argument("run_dir")
    args = parser.parse_args()
    return {
        "start": start,
        "mcp": mcp,
        "_inner": inner,
        "_record": record_feedback,
        "_module": run_module,
        "_filter": run_filter,
    }[args.command](args)


if __name__ == "__main__":
    if shutil.which("socat") is None:
        raise SystemExit("socat is needed (env.md)")
    raise SystemExit(main())
