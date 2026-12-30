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

"""The full loop without a robot (design "Checks" 6): FakeDeploy, FakePolicyServer, FakeCamera, FakeVlm, the key
console process (its restart loop, keys through a pty), and the BottleHandover module built from a blueprint with an
McpServer, driven by a scripted MCP client (`test_full_loop_through_mcp`) or by the Agent with a MockModel playback
fixture (`test_agent_relays_requests`). Tool updates are read on the tool-stream topic, the path the Agent uses.
Everything binds 127.0.0.1 on free ports; the relay folder is a short tmp folder."""

from collections.abc import Callable, Iterator
import itertools
import json
import os
from pathlib import Path
import signal
import threading
import time
from typing import Any

import numpy as np
import pytest
import requests

from dimos.agents.agent import Agent
from dimos.agents.mcp import tool_stream
from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.global_config import global_config
from dimos.robot.unitree.g1.handover._module_test_support import (
    free_port,
    per_trial_rows,
    vlm_answer,
    wait,
)
from dimos.robot.unitree.g1.handover._session_test_support import CHECKPOINT
from dimos.robot.unitree.g1.handover.console import (
    FLAG_DRIVING,
    FLAG_NEW_FRAME,
    KIND_POSE,
    SEND_LOG,
    read_send_log,
)
from dimos.robot.unitree.g1.handover.deploy_link import FeedbackReceiver
from dimos.robot.unitree.g1.handover.module import BottleHandover
from dimos.robot.unitree.g1.handover.prompts import BOTTLE_HANDOVER_SYSTEM_PROMPT
from dimos.robot.unitree.g1.handover.test_console_io import Proc
from dimos.robot.unitree.g1.handover.testing import (
    FakeCamera,
    FakeDeploy,
    FakePolicyServer,
    FakeVlm,
)

FIXTURE = Path(__file__).parent / "test_data" / "agent_full_loop.json"
LOADED, TAKEN = (-8.1, -5.2), (-5.45, -3.4)
SLEW = 0.05 + 1e-5


class FullLoop:
    def __init__(self, base: Path, *, agent_fixture: Path | None = None) -> None:
        self.base = base
        self.world: dict[str, Any] = {}
        self.ports = (free_port(), free_port())
        self.deploy = FakeDeploy(*self.ports).start()
        self.torque(*LOADED)
        self.camera = FakeCamera(free_port()).start()
        self.policy = FakePolicyServer(free_port(), per_trial_rows(), CHECKPOINT).start()
        self.vlm = FakeVlm(free_port(), vlm_answer(self.world)).start()
        self.console = Proc(base, self.ports, loop=True)
        self.updates: list[tuple[float, dict[str, Any]]] = []
        self._unsubscribe = tool_stream.subscribe(
            lambda msg: self.updates.append((time.monotonic(), msg))
        )
        self.feedback: list[tuple[float, int, np.ndarray, bool]] = []
        self._stop = threading.Event()
        self._recorder = threading.Thread(target=self._record, name="test-feedback", daemon=True)
        self._recorder.start()
        self.mcp_port = free_port()
        parts: list[Any] = [
            BottleHandover.blueprint(
                policy_host="127.0.0.1",
                policy_port=self.policy.port,
                vlm_base_url=f"http://127.0.0.1:{self.vlm.port}/v1",
                vlm_model="fake-vlm",
                camera_endpoint=f"tcp://127.0.0.1:{self.camera.port}",
                feedback_endpoint=f"tcp://127.0.0.1:{self.ports[1]}",
                runtime_dir=self.console.runtime,
                run_id="m1",
            ),
            McpServer.blueprint(port=self.mcp_port),
        ]
        if agent_fixture is not None:
            parts.append(
                Agent.blueprint(
                    model_fixture=str(agent_fixture), system_prompt=BOTTLE_HANDOVER_SYSTEM_PROMPT
                )
            )
        self.coordinator = ModuleCoordinator.build(autoconnect(*parts).global_config(n_workers=3))
        self._ids = itertools.count(1)

    def _record(self) -> None:
        receiver = FeedbackReceiver(f"tcp://127.0.0.1:{self.ports[1]}")
        try:
            while not self._stop.wait(0.003):
                for msg, _, at in receiver.poll():
                    token = np.asarray(msg.get("token_state", []), np.float64)
                    active = bool(np.asarray(msg.get("planner_reference_active", [0])).ravel()[0])
                    self.feedback.append((at, int(msg["index"]), token, active))
        finally:
            receiver.close()

    def torque(self, shoulder: float, elbow: float) -> None:
        tau = [0.0] * 29
        tau[22], tau[25] = shoulder, elbow
        self.deploy.motor_torque = tau

    # ---- MCP ----------------------------------------------------------------------------------------------

    def call(self, name: str, **arguments: Any) -> str:
        n = next(self._ids)
        body = {
            "jsonrpc": "2.0",
            "id": n,
            "method": "tools/call",
            "params": {"name": name, "arguments": arguments, "_meta": {"progressToken": f"p{n}"}},
        }
        reply = requests.post(f"http://127.0.0.1:{self.mcp_port}/mcp", json=body, timeout=30)
        reply.raise_for_status()
        return str(reply.json()["result"]["content"][0]["text"])

    def status(self) -> dict[str, Any]:
        return dict(json.loads(self.call("bottle_handover_status")))

    def texts(self, since: float = 0.0) -> list[str]:
        out = []
        for at, msg in self.updates:
            params = msg.get("params") or {}
            if at >= since and msg.get("method") == tool_stream.NOTIFICATIONS_PROGRESS_METHOD:
                out.append(str(params.get("message", "")))
        return out

    def stopped(self, tool: str) -> bool:
        return any(
            msg.get("method") == tool_stream.TOOL_STREAM_STOPPED_METHOD
            and (msg.get("params") or {}).get("tool_name") == tool
            for _, msg in self.updates
        )

    def wait_status(self, cond: Callable[[dict[str, Any]], Any], timeout: float, what: str) -> Any:
        return wait(lambda: cond(self.status()), timeout, what)

    # ---- console -----------------------------------------------------------------------------------------

    def engage_accept(self, run: str = "m1", first: bool = True) -> None:
        self.console.wait_output("console ", 10)
        self.console.wait_output(f"module session {run} waits", 20)
        if first:
            time.sleep(0.5)  # the deploy's subscribers connect to the console's port
            self.console.key("e")
            wait(lambda: self.deploy.planner_active, 5, "engage")
        self.console.key("a")
        self.console.wait_output(f"session {run} accepted", 5)
        self.wait_status(lambda s: s.get("policy_ready"), 15, "policy warm-up")

    def ready(self) -> str:
        reply = self.call("prepare_bottle_handover")
        assert reply.startswith("prepare_bottle_handover started"), reply
        return str(self.wait_status(lambda s: s.get("ready_id"), 20, "READY"))

    def take(self) -> None:
        """Wait for the trial's await_take; the bottle is lifted after 0.5 s (torque)."""
        self.wait_status(lambda s: s.get("trial_step") == "await", 40, "await_take")
        time.sleep(0.5)
        self.torque(*TAKEN)
        self.wait_status(lambda s: s.get("trial_step") != "await", 5, "taken")
        self.torque(*LOADED)

    def finish(self, ready_id: str) -> None:
        assert self.call("finish_bottle_handover", ready_id=ready_id).startswith("Lowering")
        self.wait_status(lambda s: s["step"] == "idle", 20, "hand-back")
        wait(lambda: self.stopped("prepare_bottle_handover"), 3, "movement stream closed")

    def close(self) -> None:
        try:
            self.coordinator.stop()
        finally:
            self._unsubscribe()
            self._stop.set()
            self._recorder.join(5)
            self.console.close()
            for fake in (self.vlm, self.policy, self.camera):
                fake.stop()
            self.deploy.stop()


@pytest.fixture
def full(short_dir) -> Iterator[Callable[..., FullLoop]]:
    assert not os.environ.get("RECORD"), "the agent playback must never record"
    global_config.update(viewer="none", transport="lcm")
    made: list[FullLoop] = []

    def make(**kw: Any) -> FullLoop:
        loop = FullLoop(short_dir / f"f{len(made)}", **kw)
        made.append(loop)
        return loop

    yield make
    for loop in made:
        loop.close()


def _commands(loop: FullLoop) -> list[dict[str, Any]]:
    with loop.deploy._lock:
        return [f for _, kind, f in loop.deploy.received if kind == "command"]


def _check_pace_and_slew(loop: FullLoop) -> dict[str, float]:
    records = read_send_log(loop.console.session / SEND_LOG)
    poses = [r for r in records if r["kind"] == KIND_POSE]
    per_tick: dict[tuple[str, int], int] = {}
    for r in poses:
        per_tick[(r["run"], r["tick"])] = per_tick.get((r["run"], r["tick"]), 0) + 1
    assert max(per_tick.values()) == 1  # one pose packet per console tick
    driven = [r for r in poses if r["mode"] == "pose" and r["flags"] & FLAG_DRIVING]
    new = [bool(r["flags"] & FLAG_NEW_FRAME) for r in driven]
    misses = [i for i, ok in enumerate(new) if not ok]
    assert len(driven) > 500
    assert len(misses) <= len(driven) // 100, (
        f"{len(misses)} of {len(driven)} ticks without a new frame"
    )
    consecutive = [
        (a, b)
        for a, b in itertools.pairwise(misses)
        if b == a + 1 and driven[b]["tick"] == driven[a]["tick"] + 1
    ]
    context = [
        [
            (r["tick"], round(r["t"] - driven[0]["t"], 3), r["seq"], r["flags"])
            for r in driven[a - 3 : b + 3]
        ]
        for a, b in consecutive[:3]
    ]
    assert not consecutive, context
    sent = {tuple(r["token"].tolist()) for r in poses}
    engaged = next(i for i, f in enumerate(loop.feedback) if f[3])  # from the engaged planner on
    steps, held, doubles = [], 0, 0
    for a, b in itertools.pairwise(loop.feedback[engaged:]):
        if b[1] != a[1] + 1 or a[2].shape != (64,) or b[2].shape != (64,):
            held = 0
            continue
        step = float(np.abs(b[2] - a[2]).max())
        # one slew step per deploy tick: after a tick that echoed no new packet (the two 50 Hz clocks drift, so a
        # deploy tick can see no packet and the next one two), the deploy may catch up by one more step
        assert step <= SLEW * (held + 1), (step, held)
        doubles += step > SLEW
        held = held + 1 if step == 0.0 else 0
        steps.append(step)
        if not b[3]:  # in POSE the echo is a packet the console sent, unchanged
            assert tuple(b[2].astype(np.float32).tolist()) in sent
    return {
        "driven_ticks": len(driven),
        "missed": len(misses),
        "max_echo_step": max(steps),
        "catch_up_steps": doubles,
    }


def _trial_ends(session: Path) -> list[str]:
    return [
        str(np.load(p)["episode_end"]) for p in sorted(session.glob("trial_[0-9][0-9][0-9].npz"))
    ]


def test_full_loop_through_mcp(full):
    loop = full()
    loop.engage_accept()
    loop.camera.pause()  # the camera is not running at prepare: refused, nothing moves
    time.sleep(0.8)
    reply = loop.call("prepare_bottle_handover")
    assert reply == f"No camera frame from 127.0.0.1:{loop.camera.port}. Nothing started."
    wait(
        lambda: loop.stopped("prepare_bottle_handover_refused"),
        2,
        "the refused call's hold given back",
    )
    loop.camera.resume()
    loop.wait_status(lambda s: s.get("camera_age_s") is not None, 3, "camera back")
    loop.world["delay_s"] = 3.0  # the first re-arm runs under a 3 s VLM delay
    ready_id = loop.ready()
    assert sum(1 for c in _commands(loop) if not c["planner"]) >= 1
    loop.console.wait_output("POSE confirmed", 1)
    assert loop.call("start_bottle_handover", count=2, ready_id=ready_id).startswith("Handing over")
    loop.take()
    loop.world["delay_s"] = 0.0
    loop.take()
    ready_id = loop.wait_status(
        lambda s: s.get("ready_id") if s["step"] == "ready" else None, 10, "count done"
    )
    assert any("count done" in t for t in loop.texts())
    loop.finish(ready_id)
    assert loop.status()["console"]["mode"] == "planner"
    commands = _commands(loop)
    assert [c for c in commands if c["start"]] == commands[:1]  # one engage
    assert not any(c["stop"] for c in commands)  # no stop=1 byte
    assert _trial_ends(loop.console.session) == ["handover complete", "handover complete"]
    print("\npace:", _check_pace_and_slew(loop))


def test_full_loop_policy_server_restarted_in_trial(full):
    loop = full()
    loop.engage_accept()
    ready_id = loop.ready()
    loop.call("start_bottle_handover", count=1, ready_id=ready_id)
    loop.wait_status(lambda s: s["stage"] == "episode", 30, "episode")
    port = loop.policy.port
    loop.policy.stop()
    time.sleep(1.5)  # gone for longer than the chunk age limit
    loop.policy = FakePolicyServer(port, per_trial_rows(), CHECKPOINT).start()
    status = loop.wait_status(lambda s: s if s.get("trial_step") == "await" else None, 20, "end")
    time.sleep(1.1)
    assert loop.call("confirm_bottle_taken", trial_id=status["trial_id"]).startswith("Taken")
    ready_id = loop.wait_status(lambda s: s.get("ready_id"), 10, "READY")
    loop.call("start_bottle_handover", count=1, ready_id=ready_id)
    loop.take()  # the worker reconnected to the new server: a normal handover
    ready_id = loop.wait_status(lambda s: s.get("ready_id"), 10, "READY again")
    loop.finish(ready_id)
    assert _trial_ends(loop.console.session) == ["no valid chunk for 1 s", "handover complete"]


@pytest.mark.parametrize("when", ["ready", "pending_pose"])
def test_full_loop_deploy_restart(full, when):
    loop = full()
    loop.engage_accept()
    if when == "ready":
        loop.ready()
    else:
        on_pose = loop.deploy._on_pose
        loop.deploy._on_pose = (
            lambda raw, now: None
        )  # pose packets lost: the POSE switch stays pending
        loop.call("prepare_bottle_handover")
        wait(lambda: any(not c["planner"] for c in _commands(loop)), 5, "POSE command")
    loop.deploy.restart()
    if when == "pending_pose":
        loop.deploy._on_pose = on_pose
    time.sleep(3.3)  # silent deploy: the operator engages again (e, e, restarted)
    loop.console.key("e")
    loop.console.wait_output("press e again within 3 s", 3)
    loop.console.key("e")
    loop.console.wait_output("(Esc cancels)", 3)  # word mode: letters are not keys now
    loop.console.key("restarted\r")
    wait(lambda: loop.deploy.planner_active, 8, "engaged again")
    new_run = loop.wait_status(lambda s: s["run_id"] if s["run_id"] != "m1" else None, 5, "new run")
    loop.engage_accept(run=new_run, first=False)
    status = loop.status()
    if (
        status["console"]["freeze_id"] is not None
    ):  # a guard freeze from before the restart: acceptance keeps it
        assert status["console"]["freeze_cause"] == "guard"
        assert loop.call("prepare_bottle_handover").startswith("A freeze is latched")
        fid = status["console"]["freeze_id"]
        assert loop.call("resume_bottle_handover", freeze_id=fid) == "Resumed."
    ready_id = loop.ready()
    loop.finish(ready_id)
    assert not any(c["stop"] for c in _commands(loop))


def test_full_loop_console_killed_in_trial(full):
    loop = full()
    loop.engage_accept()
    ready_id = loop.ready()
    loop.call("start_bottle_handover", count=1, ready_id=ready_id)
    loop.wait_status(lambda s: s["stage"] == "episode", 30, "episode")
    killed = time.monotonic()
    os.kill(loop.console.child(), signal.SIGKILL)
    loop.console.wait_output("console_loop: the console exited", 3)
    loop.console.wait_output("module session m1 waits", 15)
    time.sleep(6.0)  # the restart window (5.5 s) refuses a
    loop.console.key("a")
    loop.console.wait_output("session m1 accepted", 5)
    status = loop.wait_status(lambda s: s if s["console"]["freeze_id"] else None, 3, "latched")
    assert status["frozen_stage"] in ("episode", "await_take", "blend_in")
    reply = loop.call("resume_bottle_handover", freeze_id=status["console"]["freeze_id"])
    assert reply.startswith("Resumed: the arm goes to READY"), reply
    ready_id = loop.wait_status(lambda s: s.get("ready_id"), 10, "READY")
    loop.finish(ready_id)
    after = [f for f in loop.feedback if f[0] >= killed - 0.5]
    steps = [
        float(np.abs(b[2] - a[2]).max())
        for a, b in itertools.pairwise(after)
        if b[1] == a[1] + 1 and a[2].shape == b[2].shape == (64,) and not a[3] and not b[3]
    ]
    assert max(steps) <= SLEW  # no jump above the slew limit across the console restart


def test_agent_relays_requests(full):
    """Three scripted human messages; the MockModel playback answers every tool update with text only. Between the
    messages the test waits on the module's state and the tool updates, not on agent idleness."""
    loop = full(agent_fixture=FIXTURE)
    loop.engage_accept()
    send = lambda text: loop.call("agent_send", message=text)  # noqa: E731
    send("Please raise the arm.")
    loop.wait_status(lambda s: s.get("ready_id") == "m1-r1", 20, "READY")
    wait(lambda: any("arm ready" in t for t in loop.texts()), 3, "arm ready update")
    time.sleep(2.0)  # the agent answered "arm ready" alone: no start
    assert loop.status()["step"] == "ready"
    send("Hand over 2 bottles.")
    loop.wait_status(lambda s: s["step"] == "count", 5, "start called by the agent")
    loop.take()
    loop.take()
    loop.wait_status(lambda s: s.get("ready_id") == "m1-r2", 10, "count done")
    wait(lambda: any("count done" in t for t in loop.texts()), 3, "count done update")
    time.sleep(2.0)  # "count done" alone: no finish
    assert loop.status()["step"] == "ready"
    send("The case is gone, please finish.")
    loop.wait_status(lambda s: s["step"] in ("lower", "handback", "idle"), 5, "finish called")
    loop.wait_status(lambda s: s["step"] == "idle", 20, "hand-back")
    assert loop.status()["console"]["mode"] == "planner"
