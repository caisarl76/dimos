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

"""Test support for `HandoverSession`: the real `ConsoleCore` and `FakeDeploy` (driven tick by tick, as in
`_console_test_support`), a fake clock, a camera fed every tick, a scripted VLM and a policy that answers at once.

One `SessionRig.step()` is one 20 ms console tick: the deploy ticks, the console gets its feedback and the module's
messages of the last step, sends its actions to the deploy and publishes its status; then the module (the session)
reads the same feedback and that status and computes its messages, which reach the console in the next step.
"""

from collections.abc import Callable
from concurrent.futures import Executor, Future
import json
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.robot.unitree.g1.handover._console_test_support import SimDeploy
from dimos.robot.unitree.g1.handover.camera import CameraSnapshots
from dimos.robot.unitree.g1.handover.console_core import Action, ConsoleCore
from dimos.robot.unitree.g1.handover.evidence import EvidenceLog
from dimos.robot.unitree.g1.handover.lerobot_sonic_policy import TokenStream
from dimos.robot.unitree.g1.handover.loop_control import LoopController
from dimos.robot.unitree.g1.handover.loop_motion import PoseCommander, load_ready_pose
from dimos.robot.unitree.g1.handover.rearm import RearmMonitor
from dimos.robot.unitree.g1.handover.relay import Control, Frame, Hello, Status
from dimos.robot.unitree.g1.handover.session import HandoverSession, Outbox
from dimos.robot.unitree.g1.handover.telemetry import TelemetryGate

READY = load_ready_pose()
TICK = 0.02
CHECKPOINT = "/mnt/data/jihun/g1_models/wbt_groot_handover261015_he_full/pretrained_model"
CLOSED, OPEN = 0.4, 0.0


class InlineExecutor(Executor):
    """Runs each job at once on the caller's thread (deterministic tests)."""

    def submit(self, fn: Callable[..., Any], /, *args: Any, **kwargs: Any) -> Future[Any]:
        future: Future[Any] = Future()
        try:
            future.set_result(fn(*args, **kwargs))
        except BaseException as exc:
            future.set_exception(exc)
        return future


def handover_rows(n: int) -> NDArray[np.float32]:
    """The n-th chunk: the ready pose's token, the right hand closed in chunks 2-5 (a grasp), open otherwise."""
    rows = np.zeros((40, 78), np.float32)
    rows[:, :64] = READY.token + 0.01 * np.sin(np.arange(40) / 10)[:, None]
    rows[:, 64:71] = READY.hands[:7]
    rows[:, 71:78] = CLOSED if 2 <= n < 6 else OPEN
    return rows


class FakePolicy:
    """The `PolicyWorker` interface; a request is answered on the next frame with `rows(n)`: n counts the requests of
    this trial (a gap of more than 1 s between requests starts a new trial)."""

    def __init__(
        self, rows: Callable[[int], NDArray[np.float32] | None], model: str = CHECKPOINT
    ) -> None:
        self.rows, self.served_model = rows, model
        self.last_error: str | None = None
        self.requests: list[int] = []
        self.prewarms = 0
        self.prewarm_ok = True
        self.prewarm_gate: Any = None  # a threading.Event: the prewarm blocks until it is set
        self.pinned: str | None = None
        self.now = 0.0
        self.observation_age = 0.0  # the age of the camera frame when a request starts
        self._results: list[tuple[int, float, Any]] = []
        self._n, self._last = 0, -1e9

    def request(self, epoch: int) -> None:
        if self.now - self._last > 1.0:
            self._n = 0
        n, self._n, self._last = self._n, self._n + 1, self.now
        self.requests.append(epoch)
        self._results.append((epoch, self.now - self.observation_age, self.rows(n)))

    def results(self) -> list[tuple[int, float, Any]]:
        out, self._results = self._results, []
        return out

    def prewarm(self, observation: Any, deadline_s: float = 10.0) -> bool:
        self.prewarms += 1
        if self.prewarm_gate is not None:
            self.prewarm_gate.wait(30)
        return observation is not None and self.prewarm_ok

    def probe(self) -> str | None:
        return self.served_model

    def pin(self, model: str | None) -> None:
        self.pinned = model


class SessionRig:
    def __init__(
        self,
        tmp: Path,
        *,
        policy_rows: Callable[[int], NDArray[np.float32] | None] = handover_rows,
        model: str = CHECKPOINT,
        run_id: str = "run1",
        executor: Callable[[str], Executor] | None = None,
        vlm: Callable[[str, list[Any]], str] | None = None,
        deploy: dict[str, Any] | None = None,
        console_id: str = "c1",
    ) -> None:
        self.tmp = Path(tmp)
        self.session_dir = self.tmp / "session"
        self.sim = SimDeploy(**(deploy or {}))
        self.t = 100.0
        self.console_id = console_id
        self.core = ConsoleCore(
            console_id=console_id, ready=READY, session_dir=str(self.session_dir)
        )
        self.camera = CameraSnapshots()
        self.camera_on = True
        self.feedback_on = True
        self._stamp = 1000.0
        self.policy = FakePolicy(policy_rows, model)
        self.on_hand = False  # the VLM "taken" answer: the bottle on the robot hand
        self.scene_ok = True  # the VLM re-arm answers pass
        self.vlm_calls: list[str] = []
        self.monitor = RearmMonitor(vlm or self._vlm, lambda: self.t)
        self.run_id = run_id
        self.executor = executor or (lambda name: InlineExecutor())
        self.session: HandoverSession | None = None
        self.outbox = Outbox()
        self.send_ok: Callable[[Hello | Control | Frame], bool] = lambda msg: True
        self.late: Callable[[Frame], bool] = (
            lambda frame: False
        )  # True: the module is too late to send it
        self._wire: list[Hello | Control | Frame] = []
        self.sent: list[Hello | Control | Frame] = []
        self.actions: list[tuple[float, list[Action]]] = []
        self.statuses: list[Status] = []
        self.events: list[str] = []
        self.console_events: list[str] = []
        self.status_on = True
        self.last_fb: dict[str, Any] | None = None
        self.console_on = (
            True  # False: the console process is dead (no tick, no status, sends fail)
        )
        self.n = 0

    # ---- the scripted VLM -------------------------------------------------------------------------------------

    def _vlm(self, system: str, content: list[Any]) -> str:
        prompt = content[1]["text"]
        step = self.monitor.step
        self.vlm_calls.append(str(step))
        if "bottle_on_robot_hand" in prompt:
            return json.dumps({"bottle_on_robot_hand": self.on_hand})
        if "object_on_case" in prompt:
            return json.dumps({"object_on_case": not self.scene_ok})
        upright = step == "bottle"
        if not self.scene_ok:
            upright = not upright
        return json.dumps({"bottle_upright_on_case": upright, "hand_at_bottle": False})

    # ---- building ---------------------------------------------------------------------------------------------

    def controller(self) -> LoopController:
        return LoopController(
            PoseCommander(0.05),
            READY,
            None,
            make_stream=lambda: TokenStream(50, 0.3, 0.05, 1.0),
            right_order=np.arange(7),
            trial_args={"test": True},
            model=CHECKPOINT,
        )

    def build(self, run_id: str | None = None) -> HandoverSession:
        self.session = HandoverSession(
            self.controller(),
            self.monitor,
            self.policy,  # type: ignore[arg-type]
            self.camera,
            TelemetryGate(),
            self.session_dir,
            CHECKPOINT,
            run_id or self.run_id,
            EvidenceLog(self.session_dir),
            executor=self.executor,
            wall=lambda: self.t,
            clock=lambda: self.t,
        )
        return self.session

    # ---- one tick ---------------------------------------------------------------------------------------------

    def step(self, keys: str = "", words: tuple[str, ...] = ()) -> list[Action]:
        self.n += 1
        self.t = round(self.t + TICK, 6)
        self.policy.now = self.t
        feedback = self.sim.step(self.t) if self.feedback_on else []
        if feedback:
            self.last_fb = feedback[-1][0]
        if self.camera_on:
            self._stamp += TICK
            image = np.full((48, 64, 3), self.n % 200, np.uint8)
            self.camera.ingest(self._stamp, image, self.t)
        status: Status | None = None
        actions: list[Action] = []
        if self.console_on:
            wire, self._wire = self._wire, []
            actions = self.core.tick(self.t, keys, feedback, wire, words=list(words))
            self.sim.apply(actions, self.t)
            self.console_events += self.core.events()
            status = self.core.status()
            self.statuses.append(status)
        else:
            self._wire = []  # what the dead console had not read is lost
        self.actions.append((self.t, actions))
        s = self.session
        if s is None:  # before acceptance the module sends Hello
            if self.n % 10 == 0 and status is not None:
                self.outbox.put(Hello(status.console_run, self.run_id, 1.0, None))
        else:
            for msg, raw, at in feedback:
                s.feedback(msg, raw, at)
            try:
                out = s.tick(self.t, status if self.status_on else None)
                for control in s.control(self.t):
                    self.outbox.put(control)
                if isinstance(out, Frame) and self.late(out):
                    s.unsent(out, self.t)  # as the module: the frame was not sent in time
                elif out is not None:
                    self.outbox.put(out)
            except Exception as exc:  # as the module's control loop
                s.fault(self.t, f"module fault: {type(exc).__name__}: {exc}")
            self.events += s.events()
        self.outbox.flush(self._send)
        return actions

    def _send(self, msg: Hello | Control | Frame, go: Any = None) -> bool:
        if not self.console_on or not self.send_ok(msg):
            return False
        self._wire.append(msg)
        self.sent.append(msg)
        return True

    def run(self, seconds: float, **kw: Any) -> None:
        for _ in range(round(seconds / TICK)):
            self.step(**kw)

    def until(self, cond: Callable[[], bool], limit_s: float = 30.0, **kw: Any) -> None:
        for _ in range(round(limit_s / TICK)):
            self.step(**kw)
            if cond():
                return
        raise AssertionError(
            f"condition not met in {limit_s} s; session events: {self.events[-8:]}; "
            f"console: {self.console_events[-8:]}"
        )

    # ---- scripted phases --------------------------------------------------------------------------------------

    def engage_and_accept(self, wait_policy: bool = True) -> HandoverSession:
        self.step("e")
        self.until(lambda: self.core.status().mode == "planner", 5)
        self.until(lambda: bool(self.core.status().waiting), 2)
        self.step("a")
        assert self.core.status().accepted == self.run_id, self.console_events
        session = self.build()
        if wait_policy:
            self.until(lambda: session.policy_ready, 2)
        return session

    def status(self) -> Status:
        return self.core.status()

    def frames(self) -> list[Frame]:
        return [m for m in self.sent if isinstance(m, Frame)]

    def poses(self, since: float = 0.0) -> list[tuple[float, tuple[float, ...]]]:
        """(time, token) of every pose packet the console sent to the deploy."""
        return [
            (t, a[1])
            for t, actions in self.actions
            if t >= since
            for a in actions
            if a[0] == "pose"
        ]

    def commands(self) -> list[dict[str, Any]]:
        return self.sim.commands()

    def ready(self) -> str:
        """prepare and wait for the READY event; returns the ready_id."""
        s = self.session
        assert s is not None
        reply = s.prepare(self.t)
        assert reply.startswith("prepare_bottle_handover started"), reply
        self.until(lambda: s.ready_id is not None, 15)
        assert s.ready_id is not None
        return s.ready_id

    def restart_console(self, console_id: str = "c2", dead_s: float = 0.6) -> None:
        """The console dies for `dead_s`, then a restarted console (restart loop) takes over; it needs `a` after its
        5.5 s window."""
        saved = self.core.saved_state()
        self.console_on = False
        self.run(dead_s)
        self.core = ConsoleCore(
            console_id=console_id,
            ready=READY,
            restart=True,
            saved_state=saved,
            session_dir=str(self.session_dir),
        )
        self.console_on = True

    def accept_again(self) -> str:
        """After the restart window: `a` on the waiting same run; returns the restart latch's freeze id."""
        self.until(
            lambda: self.run_id in self.core.status().waiting
            and self.core.flags(self.t)[3] is False,
            8,
        )
        self.step("a")
        status = self.core.status()
        assert status.accepted == self.run_id and status.freeze_id is not None, self.console_events
        self.step()
        return status.freeze_id

    def torque(self, shoulder: float, elbow: float) -> None:
        tau = [0.0] * 29
        tau[22], tau[25] = shoulder, elbow
        self.sim.deploy.motor_torque = tau
