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

"""BottleHandover: the DimOS module of the G1 bottle handover loop, and its agent skills.

The module computes one frame for every key-console tick and sends it to the console over the relay; it never opens
the deploy's command port (only the console does). See the design: "Parts", "Relay messages", "Operator and agent
interface".

Threads:
- control (`handover-control`): owns the `HandoverSession` and its `LoopController`. It wakes on a 20 ms timer and on
  every console status, reads the deploy feedback, runs the skill commands, ticks the session and puts the session's
  messages on the outbox. It never blocks on the network or the disk.
- sender (`handover-sender`): owns the relay PUSH socket; sends the outbox in order and keeps a message whose send
  failed for the next try.
- camera (`handover-camera`): the camera SUB socket; decodes and caches the newest frame.
- publisher (`handover-updates`): publishes the tool updates and closes the movement stream (never the control tick).
- the policy worker's thread, and the session's io, VLM and prewarm executors.

A skill call puts a command on the control thread's queue and waits at most 1 s for the reply. The stop skill also
puts `Control.stop_request` on the outbox at once, so a busy control thread cannot delay it.
"""

from collections.abc import Callable
import gc
import json
from pathlib import Path
import queue
import threading
import time
from typing import Any, ClassVar
import uuid

import numpy as np
import zmq

from dimos.agents.annotation import current_skill_context, skill
from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.agents.mcp.tool_stream import ToolStream
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.robot.unitree.g1.handover.camera import CameraSnapshots, decode_camera_message
from dimos.robot.unitree.g1.handover.deploy_link import FeedbackReceiver
from dimos.robot.unitree.g1.handover.evidence import EvidenceLog
from dimos.robot.unitree.g1.handover.lerobot_sonic_policy import (
    LeRobotSonicPolicyClient,
    TokenStream,
)
from dimos.robot.unitree.g1.handover.loop_control import HOLD_REST_TICKS, REPLAN_S, LoopController
from dimos.robot.unitree.g1.handover.loop_episode import (
    TAKE_REFERENCE_MIN_SAMPLES,
    EpisodeGuards,
    HandoverDetector,
    take_reference,
)
from dimos.robot.unitree.g1.handover.loop_motion import (
    READY_POSE_PATH,
    PoseCommander,
    load_ready_pose,
)
from dimos.robot.unitree.g1.handover.policy_worker import PolicyWorker
from dimos.robot.unitree.g1.handover.rearm import RearmMonitor, make_vlm_call
from dimos.robot.unitree.g1.handover.relay import (
    Control,
    Frame,
    Hello,
    ModuleEnd,
    Status,
    runtime_dir,
)
from dimos.robot.unitree.g1.handover.session import STOP_NOT_APPLIED, HandoverSession, Outbox
from dimos.robot.unitree.g1.handover.telemetry import TelemetryGate
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

TOOL = "prepare_bottle_handover"
CHECKPOINT = "/mnt/data/jihun/g1_models/wbt_groot_handover261015_he_full/pretrained_model"
PROMPT = "pick drink bottle from the table and handover"
TICK_S = 0.02
HELLO_PERIOD_S = 0.2
SKILL_WAIT_S = 1.0  # a skill waits at most this long for the control thread
POLICY_TIMEOUT_MS = 10_000
_STARTED = f"{TOOL} started"
_RUNNING = f"{TOOL} is already running"
_NOT_PROCESSED = "The control thread did not answer within 1 s; nothing was done. Try again."


def trial_args(prompt: str, policy_server: str, checkpoint: str) -> dict[str, Any]:
    """Recorded in each trial npz under lerobot sonic_policy_streamer's argument names (native run_vla_inference)."""
    return dict(
        task=prompt,
        action_space="sonic78",
        policy_server=policy_server,
        policy_path=checkpoint,
        chunk_blend_s=0.3,
        chunk_anchor_s=1.0,
        max_token_step=0.05,
        replan_s=REPLAN_S,
        hold_rest_s=HOLD_REST_TICKS / 50,
        end_on_handover=HandoverDetector().open_s,
        duration_s=EpisodeGuards().cap_s,
        start="planner",
        end="planner",
        ready_pose=str(READY_POSE_PATH),
    )


class BottleHandoverConfig(ModuleConfig):
    policy_host: str = "192.168.0.62"
    policy_port: int = 5571
    checkpoint: str = CHECKPOINT
    prompt: str = PROMPT
    vlm_base_url: str = "http://192.168.0.62:8301/v1"
    vlm_model: str = "qwen3-vl-4b"
    vlm_api_key: str = "local"
    camera_endpoint: str = "tcp://127.0.0.1:5555"
    feedback_endpoint: str = "tcp://127.0.0.1:5557"
    # The relay folder the console made ($XDG_RUNTIME_DIR/dimos-g1-handover when None). The trial folder comes
    # from the console's status.
    runtime_dir: Path | None = None
    # Tests only: a fixed module run id (the ids then start with it). None: a new random id per run.
    run_id: str | None = None


class _Command:
    def __init__(self, fn: Callable[[HandoverSession | None, float], Any]) -> None:
        self.fn = fn
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.abandoned = False
        self.reply: Any = None


class BottleHandover(Module):
    """Raises the G1's right arm to a ready pose, hands over bottles with the learned policy, and lowers the arm,
    in lockstep with the key console that owns the SONIC link."""

    config: BottleHandoverConfig

    dedicated_worker: ClassVar[bool] = True

    def __init__(self, **kwargs: Any) -> None:
        self._stopping = threading.Event()
        self._commands: queue.Queue[_Command] = queue.Queue()
        self._updates: queue.Queue[str | None] = queue.Queue()
        self._outbox = Outbox()
        self._next_tick = self._hello_at = self._status_at = 0.0
        self._fault: str | None = (
            None  # the newest exception of the control tick (shown by the status skill)
        )
        self._send_wake = threading.Event()
        self._status: Status | None = None
        self._session: HandoverSession | None = None
        self._retired: list[HandoverSession] = []
        self._run_id = ""
        self._threads: list[threading.Thread] = []
        self._end: ModuleEnd | None = None
        self._feedback: FeedbackReceiver | None = None
        self._camera_sock: Any = None
        self._camera = CameraSnapshots()
        self._policy: PolicyWorker | None = None
        self._monitor: RearmMonitor | None = None
        self._ready = load_ready_pose()
        self._stream_open = False
        super().__init__(**kwargs)

    # ---- lifecycle ----------------------------------------------------------------------------------------------

    @rpc
    def start(self) -> None:
        super().start()
        c = self.config
        self._run_id = c.run_id or uuid.uuid4().hex[:8]
        folder = c.runtime_dir if c.runtime_dir is not None else runtime_dir()
        self._end = ModuleEnd(folder)
        self._feedback = FeedbackReceiver(c.feedback_endpoint)
        self._camera_sock = zmq.Context.instance().socket(zmq.SUB)
        self._camera_sock.setsockopt(zmq.LINGER, 0)
        self._camera_sock.setsockopt(zmq.CONFLATE, 1)
        self._camera_sock.setsockopt(zmq.SUBSCRIBE, b"")
        self._camera_sock.connect(c.camera_endpoint)
        self._policy = PolicyWorker(
            lambda: LeRobotSonicPolicyClient(c.policy_host, c.policy_port, POLICY_TIMEOUT_MS),
            c.prompt,
            np.arange(7),
            self._observe,
        ).start()
        self._monitor = RearmMonitor(
            make_vlm_call(c.vlm_base_url, c.vlm_model, c.vlm_api_key), time.monotonic
        )
        # The first np.median / np.percentile call in a process imports numpy.ma and friends: 9 ms on the workstation,
        # 56 ms on a slow host without .pyc files (measured on h100_174: three missed 50 Hz frames at the first
        # episode end). Pay that here, before the control thread exists.
        take_reference([(0.0, np.zeros(3))] * TAKE_REFERENCE_MIN_SAMPLES, 0.0)
        for target, name in (
            (self._control_loop, "handover-control"),
            (self._send_loop, "handover-sender"),
            (self._camera_loop, "handover-camera"),
            (self._publish_loop, "handover-updates"),
        ):
            thread = threading.Thread(target=target, name=name, daemon=True)
            thread.start()
            self._threads.append(thread)
        # A full garbage collection over the worker's import-time objects stops every thread for 40-70 ms (measured
        # in test_full_loop): two missed 50 Hz frames. Frozen objects are never scanned again.
        gc.freeze()
        logger.info("Bottle handover module started", run_id=self._run_id, relay=str(folder))

    @rpc
    def stop(self) -> None:
        """Closes the open trial (its files if time allows), stops sending frames and closes the movement stream.

        The console then announces the module as lost and runs its recovery.
        """
        self._stopping.set()
        self._send_wake.set()
        for thread in self._threads[
            :1
        ]:  # control first: it closes the trial and queues its last updates
            thread.join(20)
        self._updates.put(None)
        for thread in self._threads[1:]:
            thread.join(5)
        self._threads.clear()
        for session in self._retired:
            try:
                session.close(time.monotonic(), "retired", flush_s=1)
            except (
                Exception
            ):  # the cleanup below (policy thread, sockets, the tool stream) must still run
                logger.exception("Closing a retired handover session failed")
        self._retired.clear()
        if self._policy is not None:
            self._policy.stop()
        for closer in (self._end, self._feedback):
            if closer is not None:
                closer.close()
        if self._camera_sock is not None:
            self._camera_sock.close()
        self.stop_tool(TOOL)
        super().stop()

    # ---- threads ------------------------------------------------------------------------------------------------

    def _observe(self) -> dict[str, Any] | None:
        session = self._session
        return None if session is None else session.observe()

    def _new_session(self, status: Status) -> HandoverSession:
        c = self.config
        folder = Path(status.session_dir) if status.session_dir else Path(".") / "handover_session"
        assert self._policy is not None and self._monitor is not None
        controller = LoopController(
            PoseCommander(0.05),
            self._ready,
            None,
            make_stream=lambda: TokenStream(50, 0.3, 0.05, 1.0),
            right_order=np.arange(7),
            trial_args=trial_args(c.prompt, f"tcp://{c.policy_host}:{c.policy_port}", c.checkpoint),
            model=c.checkpoint,
        )
        settings = {
            k: str(v)
            for k, v in c.model_dump().items()
            if k not in ("g", "rpc_transport", "rpc_timeouts")
        }
        return HandoverSession(
            controller,
            self._monitor,
            self._policy,
            self._camera,
            TelemetryGate(),
            folder,
            c.checkpoint,
            self._run_id,
            EvidenceLog(folder),
            camera_endpoint=c.camera_endpoint.removeprefix("tcp://"),
            settings=settings,
        )

    def _control_loop(self) -> None:
        """One tick per 20 ms. Fail-closed: an exception in a tick is logged with its traceback, latches a guard freeze
        (`_tick_failed`) and the thread goes on. Only `Exception` is caught, and only inside the loop: the stop
        (`_stopping`) and the closing of the session after the loop are not under it."""
        self._next_tick = time.monotonic()
        while not self._stopping.is_set():
            try:
                self._control_tick()
            except Exception as exc:
                self._tick_failed(exc)
        if self._session is not None:
            self._session.close(time.monotonic(), "dimos stop")
            for text in self._session.events():
                logger.info("Handover event", text=text)

    def _tick_failed(self, exc: Exception) -> None:
        fault = f"{type(exc).__name__}: {exc}"
        if fault != self._fault:  # a fault that repeats on every tick is logged once
            logger.exception("Handover control tick failed; the loop is frozen")
        self._fault = fault
        self._stopping.wait(TICK_S)  # never a busy loop
        session = self._session
        if session is not None:
            try:
                session.fault(time.monotonic(), f"module fault: {self._fault}")
            except Exception:
                logger.exception("Handover freeze after a failed control tick failed")

    def _read_status(self) -> None:
        assert self._end is not None
        while (status := self._end.recv_status()) is not None:
            self._status, self._status_at = status, time.monotonic()

    def _control_tick(self) -> None:
        """The order: the status (it waits for the tick time), the skill commands, the status and the feedback that
        came meanwhile, and only then the clock of this tick's decision. So nothing slow (a command, a read) is between the clock and the decision;
        the inputs keep the times they were received at, and the guards judge their age by the clock read last."""
        assert self._end is not None and self._feedback is not None
        wait_ms = max(0, int((self._next_tick - time.monotonic()) * 1000))
        self._end.status.poll(wait_ms)
        self._read_status()
        woke = time.monotonic()
        if woke >= self._next_tick:
            self._next_tick = max(self._next_tick + TICK_S, woke)
        session = self._session
        if session is not None and session.dead is not None:
            self._retire(session)
            session = None
        status = self._status
        if session is None and status is not None and status.accepted == self._run_id:
            session = self._session = self._new_session(status)
        if session is None and status is not None and self._run_id in status.retired:
            # Accepted and retired before this module saw the acceptance: the console drops this run's Hello
            # for good. A new run id; the operator accepts it with `a`.
            self._renew("retired by the console before its acceptance was seen")
        if session is None:
            if status is not None and woke >= self._hello_at:
                self._hello_at = woke + HELLO_PERIOD_S
                self._outbox.put(Hello(status.console_run, self._run_id, time.time()))
                self._send_wake.set()
        self._run_commands(session)
        self._read_status()  # after the commands: the newest status and the newest state there are
        status = self._status
        feedback = self._feedback.poll()
        stale = self._outbox.stale()
        if session is None:
            return
        for msg, raw, at in feedback:
            session.feedback(msg, raw, at)
        now = time.monotonic()  # the clock of this decision
        for unsent in stale:
            session.unsent(unsent, now)
        out = session.tick(now, status, self._status_at)
        for control in session.control(now):
            self._outbox.put(control)
        if out is not None:
            self._outbox.put(out, decided_at=now if isinstance(out, Frame) else None)
        self._send_wake.set()
        on_stream = self._stream_open or session.stream_open
        for text in session.events():
            if on_stream:  # an update of the movement stream (open, or closed by this tick)
                self._updates.put(text)
            else:
                logger.info("Handover event", text=text)
        if self._stream_open and not session.stream_open:
            self._updates.put("")  # close the movement stream (publisher thread)
        self._stream_open = session.stream_open

    def _retire(self, session: HandoverSession) -> None:
        """The console retired this run (or the deploy restarted): a new run id; the operator accepts it with `a`."""
        for text in session.events():
            (self._updates.put if self._stream_open else logger.info)(text)
        if self._stream_open:
            self._updates.put("")
            self._stream_open = False
        session.close(time.monotonic(), session.dead or "retired", flush_s=0, wait=False)
        self._retired.append(session)
        self._session = None
        self._renew(session.dead)

    def _renew(self, why: str | None) -> None:
        old, self._run_id = self._run_id, uuid.uuid4().hex[:8]
        logger.warning(
            "Handover session ended; a new module run waits", old=old, new=self._run_id, why=why
        )

    def _run_commands(self, session: HandoverSession | None) -> None:
        started = time.monotonic()
        # Each command decides on its own clock, with the inputs of the tick before. After a slow command those
        # inputs are old: the commands that still wait run after the next tick.
        while time.monotonic() - started < TICK_S:
            try:
                command = self._commands.get_nowait()
            except queue.Empty:
                return
            with command.lock:
                if command.abandoned:
                    continue
                try:
                    command.reply = command.fn(session, time.monotonic())
                except Exception as exc:
                    logger.exception("Handover skill command failed")
                    command.reply = f"Internal error: {type(exc).__name__}: {exc}. Nothing done."
                command.done.set()

    def _send_loop(self) -> None:
        assert self._end is not None
        end = self._end
        while not self._stopping.is_set():
            self._send_wake.wait(0.005)
            self._send_wake.clear()
            if self._stopping.is_set():
                return
            self._outbox.flush(end.send)

    def _camera_loop(self) -> None:
        sock = self._camera_sock
        while not self._stopping.is_set():
            if not sock.poll(100):
                continue
            try:
                raw = sock.recv(zmq.NOBLOCK)
            except zmq.Again:
                continue
            received = (
                time.monotonic()
            )  # the age of the image counts from here, not from the end of the decoding
            decoded = decode_camera_message(raw)
            if decoded is None:
                self._camera.drop()
            else:
                self._camera.ingest(decoded[0], decoded[1], received)

    def _publish_loop(self) -> None:
        while True:
            text = self._updates.get()
            if text is None:
                return
            if text == "":
                self.stop_tool(TOOL)
                continue
            deadline = time.monotonic() + 1.0  # the skill thread may still be opening the stream
            while TOOL not in self._tools and time.monotonic() < deadline:
                time.sleep(0.01)
            if TOOL in self._tools:
                self.tool_update(TOOL, text)
            else:
                logger.info("Handover update (no movement stream open)", update=text)

    # ---- skill plumbing -----------------------------------------------------------------------------------------

    def _call(self, fn: Callable[[HandoverSession | None, float], Any]) -> Any:
        if self._stopping.is_set() or not self._threads:
            return "The bottle handover module is not running. Nothing done."
        command = _Command(fn)
        self._commands.put(command)
        if command.done.wait(SKILL_WAIT_S):
            return command.reply
        with command.lock:
            if command.done.is_set():
                return command.reply
            command.abandoned = True
        return _NOT_PROCESSED

    @staticmethod
    def _has_hold() -> bool:
        return bool((current_skill_context() or {}).get("acquire_token"))

    @staticmethod
    def _no_session() -> str:
        return "The key console has not accepted this module run yet (key a in the console). Nothing moves."

    # ---- skills -------------------------------------------------------------------------------------------------

    @skill(uses=[CAP_MOVEMENT], lifecycle="background")
    def prepare_bottle_handover(self) -> str:
        """Raise the robot's right arm to the ready pose for bottle handovers (no bottle is handed over yet).

        Call only when the user asks to raise the arm or to get ready. The human engages SONIC and accepts this
        module run in the key console first. Returns at once; tool updates report progress. The update "arm ready"
        gives the ready_id that start_bottle_handover and finish_bottle_handover need.
        """

        def run(session: HandoverSession | None, now: float) -> str:
            if session is None:
                return self._no_session()
            reply = session.prepare(now)
            if reply.startswith("prepare_bottle_handover started"):
                return reply
            if (
                reply.startswith("prepare_bottle_handover is already running")
                and session.stream_open
            ):
                return _RUNNING + reply.removeprefix("prepare_bottle_handover is already running")
            return reply

        reply = str(self._call(run))
        if reply.startswith(_STARTED):
            self.start_tool(TOOL)  # the movement stream, open until the hand-back is confirmed
        elif reply.startswith(_RUNNING):
            if self._has_hold():
                self.start_tool(
                    TOOL
                )  # a same-tool retry: the live stream takes over this call's hold
        elif self._has_hold():
            # A refused call has no stream: it gives its own hold back under its own name.
            ToolStream(f"{TOOL}_refused").stop()
        return reply

    @skill
    def start_bottle_handover(self, count: int, ready_id: str) -> str:
        """Hand over `count` bottles, one trial each, from the ready pose.

        Call only when the user asks for handovers, after the arm is ready and the case and bottle are in place.
        Each trial: the camera checks the case, the robot grasps and offers the bottle, the person takes it, the
        arm returns to ready. A stop ends the count. Returns at once; tool updates report each trial.

        Args:
            count: Number of trials to run (each trial counts, also one that a stop or guard ends).
            ready_id: The ready_id from the newest "arm ready" tool update.
        """
        return str(
            self._call(lambda s, now: s.start(count, ready_id, now) if s else self._no_session())
        )

    @skill
    def confirm_bottle_taken(self, trial_id: str) -> str:
        """Tell the robot the person took the bottle when the arm did not feel it (the arm then goes to ready).

        Call only when the user says the bottle was taken.

        Args:
            trial_id: The trial_id from the newest tool update of that trial.
        """
        return str(self._call(lambda s, now: s.confirm(trial_id, now) if s else self._no_session()))

    @skill
    def stop_bottle_handover(self) -> str:
        """Stop the robot at once: it holds where it is. Always allowed.

        The stop is confirmed only by the tool update that gives the freeze_id; until then tell the user that the
        console SPACE key stops at once. resume_bottle_handover(freeze_id) goes on when the user asks. The key console
        applies the stop only while it holds this module run: before its key a, and after it retired the run (its own
        recovery lowers the arm then), the reply says "Stop NOT applied" and only the console SPACE key stops.
        """
        status = self._status
        if status is not None:
            stop = Control(status.console_run, self._run_id, stop_request=True)
            self._outbox.put(stop, front=True)
            self._send_wake.set()
        held = status is not None and status.accepted == self._run_id

        def run(session: HandoverSession | None, now: float) -> str:
            if session is None:
                return STOP_NOT_APPLIED
            return session.request_stop(now, send=False)

        reply = self._call(run)
        if reply == _NOT_PROCESSED:
            if not held:
                return STOP_NOT_APPLIED
            return "Stop sent to the key console; the module's control thread is busy (no confirmation)."
        return str(reply)

    @skill
    def resume_bottle_handover(self, freeze_id: str) -> str:
        """Clear a stop or a guard freeze, only when the user asks to go on.

        After a stop in a trial the arm goes to the ready pose and stays; more trials need a new start.

        Args:
            freeze_id: The freeze_id from the newest "frozen" tool update.
        """
        return str(self._call(lambda s, now: s.resume(freeze_id, now) if s else self._no_session()))

    @skill
    def finish_bottle_handover(self, ready_id: str) -> str:
        """Lower the arm and give the robot back to SONIC's planner.

        Call only after the user says the case is gone. Returns at once; a tool update says when it is done.

        Args:
            ready_id: The ready_id from the newest "arm ready" tool update.
        """
        return str(self._call(lambda s, now: s.finish(ready_id, now) if s else self._no_session()))

    @skill
    def bottle_handover_status(self, probe: bool = False) -> str:
        """The handover state as JSON: step, ready_id, trial_id, freeze_id, console mode and faults.

        Call it first after an agent restart. No motion.

        Args:
            probe: Also ask the policy server for its model and the VLM one question on the newest camera frame.
        """

        def run(session: HandoverSession | None, now: float) -> dict[str, Any]:
            if session is None:
                status = self._status
                return {
                    "run_id": self._run_id,
                    "accepted": False,
                    "console": None if status is None else {"console_run": status.console_run},
                }
            return session.status(now)

        data = self._call(run)
        if not isinstance(data, dict):
            data = {"error": str(data)}
        data["module_fault"] = self._fault
        if probe:
            data["probe"] = self._probe()
        return json.dumps(data, default=str)

    def _probe(self) -> dict[str, Any]:
        assert self._policy is not None
        c = self.config
        out: dict[str, Any] = {"served_model": self._policy.probe()}
        now = time.monotonic()
        snapshot = self._camera.latest(now)
        if snapshot is None:
            out["vlm"] = f"no camera frame from {c.camera_endpoint.removeprefix('tcp://')}"
            return out
        out["camera_age_s"] = round(max(0.0, now - snapshot.received_at), 3)
        monitor = RearmMonitor(
            make_vlm_call(c.vlm_base_url, c.vlm_model, c.vlm_api_key), time.monotonic
        )
        monitor.begin("bottle")
        decision = monitor.check(snapshot)
        out["vlm"] = {
            "outcome": decision.outcome,
            "reason": decision.reason,
            "answers": decision.answers,
        }
        return out
