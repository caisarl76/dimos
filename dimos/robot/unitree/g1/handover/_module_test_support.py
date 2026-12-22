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

"""Test support for the BottleHandover module: the fakes on free 127.0.0.1 ports, the key console's `Console` run in
a thread of the test process (real relay sockets, real deploy link), and the module itself."""

from collections.abc import Callable
import json
from pathlib import Path
import socket
import threading
import time
from typing import Any

import numpy as np

from dimos.robot.unitree.g1.handover._session_test_support import CHECKPOINT, READY, handover_rows
from dimos.robot.unitree.g1.handover.console import Console, DiskWriter
from dimos.robot.unitree.g1.handover.console_core import ConsoleCore
from dimos.robot.unitree.g1.handover.deploy_link import DeployLink, FeedbackReceiver
from dimos.robot.unitree.g1.handover.module import BottleHandover
from dimos.robot.unitree.g1.handover.relay import ConsoleEnd, Control, Frame, Hello
from dimos.robot.unitree.g1.handover.testing import (
    FakeCamera,
    FakeDeploy,
    FakePolicyServer,
    FakeVlm,
    prime,
)


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def wait(cond: Callable[[], Any], timeout: float, what: str = "") -> Any:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = cond()
        if value:
            return value
        time.sleep(0.005)
    raise AssertionError(f"timed out: {what}")


def vlm_answer(world: dict[str, Any]) -> Callable[[list[Any]], str]:
    """A VLM that passes the re-arm checks; `world["on_hand"]` is its "taken" answer, `world["delay_s"]` a delay."""

    def answer(messages: list[Any]) -> str:
        time.sleep(world.get("delay_s", 0.0))
        prompt = messages[1]["content"][1]["text"]
        if "bottle_on_robot_hand" in prompt:
            return json.dumps({"bottle_on_robot_hand": world.get("on_hand", False)})
        if "object_on_case" in prompt:
            return json.dumps({"object_on_case": False})
        upright = world.get("bottle", True)
        return json.dumps({"bottle_upright_on_case": upright, "hand_at_bottle": False})

    return answer


def per_trial_rows() -> Callable[[int], Any]:
    """`handover_rows` counted per trial for FakePolicyServer: a gap of more than 1 s between chunk requests starts a
    new trial (its hand closes in chunks 2-5 again)."""
    state = {"n": 0, "last": -1e9}

    def rows(_: int) -> Any:
        now = time.monotonic()
        if now - state["last"] > 1.0:
            state["n"] = 0
        n, state["n"], state["last"] = int(state["n"]), state["n"] + 1, now
        return handover_rows(n)

    return rows


class ConsoleThread:
    """`console.Console` with its real core, relay, deploy link and feedback receiver, stepped every 20 ms by a thread.
    `received` logs every relay message the console read, with its time; `paused` stops the steps."""

    def __init__(self, base: Path, deploy: FakeDeploy, console_id: str = "c1") -> None:
        self.runtime, self.session = base / "rt", base / "session"
        self.runtime.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.link = DeployLink(f"tcp://127.0.0.1:{deploy.reference_port}")
        self.link.open()
        prime(self.link._send, deploy)
        self.receiver = FeedbackReceiver(f"tcp://127.0.0.1:{deploy.feedback_port}")
        self.relay = ConsoleEnd(self.runtime)
        self.writer = DiskWriter(self.session, self.runtime)
        self.lines: list[str] = []
        self.core = ConsoleCore(console_id=console_id, ready=READY, session_dir=str(self.session))
        self.console = Console(
            core=self.core,
            link=self.link,
            receiver=self.receiver,
            relay=self.relay,
            writer=self.writer,
            scorer=None,
            out=self.lines.append,
            run_id=console_id,
        )
        self.received: list[tuple[float, Hello | Control | Frame]] = []
        recv = self.relay.recv

        def logged() -> list[Hello | Control | Frame]:
            messages = recv()
            now = time.monotonic()
            self.received += [(now, m) for m in messages]
            return messages

        self.relay.recv = logged  # type: ignore[method-assign]
        self.paused = threading.Event()
        self._stop = threading.Event()
        self.lock = threading.Lock()
        self._thread = threading.Thread(target=self._run, name="test-console", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        next_tick = time.monotonic()
        while not self._stop.is_set():
            next_tick += 0.02
            if not self.paused.is_set():
                with self.lock:
                    self.console.step(time.monotonic())
            time.sleep(max(0.0, next_tick - time.monotonic()))

    def key(self, keys: str) -> None:
        for ch in keys:
            self.console.keys.put(ch)

    def status(self) -> Any:
        with self.lock:
            return self.core.status()

    def close(self) -> None:
        self._stop.set()
        self._thread.join(5)
        self.relay.close()
        self.link.close()
        self.receiver.close()
        self.writer.close()


class Stack:
    """FakeDeploy, FakeCamera, FakePolicyServer, FakeVlm, the console thread and the module (not started)."""

    def __init__(self, base: Path, **module_kw: Any) -> None:
        self.base = base
        self.world: dict[str, Any] = {}
        self.deploy = FakeDeploy(free_port(), free_port()).start()
        self.camera = FakeCamera(free_port()).start()
        self.policy = FakePolicyServer(free_port(), per_trial_rows(), CHECKPOINT).start()
        self.vlm = FakeVlm(free_port(), vlm_answer(self.world)).start()
        self.console = ConsoleThread(base, self.deploy)
        self.module = BottleHandover(
            policy_host="127.0.0.1",
            policy_port=self.policy.port,
            vlm_base_url=f"http://127.0.0.1:{self.vlm.port}/v1",
            vlm_model="fake-vlm",
            camera_endpoint=f"tcp://127.0.0.1:{self.camera.port}",
            feedback_endpoint=f"tcp://127.0.0.1:{self.deploy.feedback_port}",
            runtime_dir=self.console.runtime,
            run_id="m1",
            **module_kw,
        )
        self.started = False

    def start(self) -> "Stack":
        self.module.start()
        self.started = True
        return self

    def status(self) -> dict[str, Any]:
        return dict(json.loads(self.module.bottle_handover_status()))

    def engage_accept(self) -> None:
        wait(lambda: self.console.status().waiting, 5, "the module's Hello")
        self.console.key("e")
        wait(lambda: self.console.status().mode == "planner", 5, "engage")
        self.console.key("a")
        wait(lambda: self.console.status().accepted == "m1", 5, "accept")
        wait(lambda: self.status().get("policy_ready"), 10, "policy warm-up")
        wait(lambda: self.status().get("camera_age_s") is not None, 5, "camera")

    def ready(self, token: str = "t1") -> str:
        reply = self.module.prepare_bottle_handover(_mcp_context={"acquire_token": token})  # type: ignore[call-arg]
        assert str(reply).startswith("prepare_bottle_handover started"), reply
        return str(wait(lambda: self.status().get("ready_id"), 15, "READY"))

    def torque(self, shoulder: float, elbow: float) -> None:
        tau = [0.0] * 29
        tau[22], tau[25] = shoulder, elbow
        self.deploy.motor_torque = tau

    def close(self) -> None:
        try:
            if self.started:
                self.module.stop()
        finally:
            self.console.close()
            for fake in (self.vlm, self.policy, self.camera):
                fake.stop()
            self.deploy.stop()


def token_steps(tokens: list[Any]) -> float:
    arr = np.asarray(tokens, np.float64)
    return 0.0 if len(arr) < 2 else float(np.abs(np.diff(arr, axis=0)).max())
