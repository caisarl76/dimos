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

# The order of steps is ported from VoLoAgent vlm_orchestrator/harness/g1/loop.py at d3abce5 (Apache-2.0):
# LoopRunner._trials, _taken_gate, _rearm, _end and _recover (re-arm skip rules, evidence event names).

"""The handover session: the module's side of one accepted module run.

It owns the `LoopController` and drives it in lockstep with the key console: `tick(now, status)` returns a `Hello`
(while not accepted), a `Frame` (one per acknowledged console tick) or None, and `control()` the controls to send
(stop, release, trial_started, keepalive). Nothing here blocks: VLM checks, the policy prewarm, the trial
reservation and every evidence write run on executors; their results are read on later ticks.

Steps (design "States"): take_over -> stance (held until the console reports POSE) -> raise -> READY (a new
`ready_id`) -> [start] re-arm -> trial -> await_take -> to_ready -> re-arm | READY (count done) -> [finish] lower ->
hand-back -> PLANNER (the movement stream closes once the console confirms it).
"""

from collections import deque
from collections.abc import Callable
from concurrent.futures import Executor, Future, ThreadPoolExecutor
from dataclasses import asdict
import os
from pathlib import Path
import threading
import time
from typing import Any, cast

import numpy as np

from dimos.robot.unitree.g1.handover.camera import CameraSnapshots
from dimos.robot.unitree.g1.handover.evidence import EvidenceLog
from dimos.robot.unitree.g1.handover.loop_control import (
    TRIAL_STAGES,
    ControlError,
    LoopController,
    usable_chunk,
)
from dimos.robot.unitree.g1.handover.loop_records import (
    RawRecorder,
    TrialWriter,
    _highest_trial,
    reserve_trial,
)
from dimos.robot.unitree.g1.handover.manifest import write_manifest
from dimos.robot.unitree.g1.handover.planner_hold import PlannerHold, measured_hold
from dimos.robot.unitree.g1.handover.policy_worker import RESULT_DEADLINE_S, PolicyWorker
from dimos.robot.unitree.g1.handover.rearm import RearmDecision, RearmMonitor
from dimos.robot.unitree.g1.handover.relay import (
    SEND_LATE_S,
    Control,
    Frame,
    Hello,
    ModeRequest,
    PosePacket,
    Snapshot,
    Status,
)
from dimos.robot.unitree.g1.handover.telemetry import TelemetryGate

HELLO_PERIOD_S = 0.2
KEEPALIVE_PERIOD_S = 0.2
STATUS_MAX_AGE_S = 0.5  # no status for this long: the console is gone (freeze, Hello)
CONFIRM_AFTER_S = (
    1.0  # confirm_bottle_taken: at least this long after await_take began (runner CLEAR_DEBOUNCE_S)
)
VLM_PERIOD_S = 0.05  # a new VLM check at most this often (the runner's 20 Hz poll)
PREWARM_RETRY_S = 2.0
# The controller freezes that the policy causes (`LoopController.accept_chunk`).
POLICY_FREEZES = ("first chunk inference failed", "invalid policy result")
CAMERA_KEY = "ego_view"
MAX_TOKEN_STEP = 0.05
STOP_NOT_APPLIED = (
    "Stop NOT applied: the key console does not hold this module run (not accepted, or retired), so it drops "
    "the stop. Only the SPACE key in the console stops the robot now."
)


def _close_future(future: Future[Any] | None) -> Any:
    """The result of a finished future, or None (also for an error, which is returned as the exception)."""
    if future is None or not future.done():
        return None
    error = future.exception()
    return error if error is not None else future.result()


class Outbox:
    """Messages to the console, in order. `flush(send)` sends from the front and stops at the first failed send;
    the failed message and the rest are kept and tried again on the next flush (design: unsent messages are kept).

    A frame is put with the clock of the tick that decided it. It is never sent later than `SEND_LATE_S` after that
    clock (also not on a retry): it is taken out and handed back by `stale()`, and the session takes it as not sent."""

    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        self._items: deque[tuple[Hello | Control | Frame, float | None]] = deque()
        self._stale: list[Hello | Control | Frame] = []
        self._lock = threading.Lock()
        self._clock = clock

    def put(
        self, msg: Hello | Control | Frame, *, front: bool = False, decided_at: float | None = None
    ) -> None:
        with self._lock:
            if front:
                self._items.appendleft((msg, decided_at))
            else:
                self._items.append((msg, decided_at))

    def flush(self, send: Callable[..., bool | None]) -> int:
        """`send(msg, go)`: True sent, False not sent (kept), None refused by `go`. `go` is this box's time check;
        the sender asks it after it has packed the message, right before its socket write."""
        sent = 0
        while True:
            with self._lock:
                if not self._items:
                    return sent
                item = self._items[0]
            msg, decided_at = item
            result = send(
                msg, lambda at=decided_at: at is None or self._clock() - at <= SEND_LATE_S
            )
            if result is False:
                return sent
            with self._lock:
                if self._items and self._items[0] is item:
                    self._items.popleft()
                if result is None:
                    self._stale.append(msg)
            sent += result is True

    def stale(self) -> list[Hello | Control | Frame]:
        """The messages that were not sent in time since the last call."""
        with self._lock:
            out, self._stale = self._stale, []
        return out

    def __len__(self) -> int:
        with self._lock:
            return len(self._items)


def abort_take_over(controller: LoopController) -> None:
    """Design "Changed on purpose": the module aborts a take-over whose POSE switch the console has not issued, also
    when the native `_then` was already cleared by the switch frame (commander hold, phase IDLE, stage none)."""
    controller.commander.hold()
    controller.phase, controller.stage, controller._then = "IDLE", None, None
    controller.frozen_stage = controller.reason = None


def to_snapshot(state: dict[str, Any]) -> Snapshot:
    cursor = state["cursor"]
    return Snapshot(
        phase=str(state["phase"]),
        stage=state["stage"],
        frozen_stage=state["frozen_stage"],
        cursor=None if cursor is None else (str(cursor[0]), int(cursor[1]), int(cursor[2])),
        planner=None if state["planner"] is None else tuple(float(v) for v in state["planner"]),
        stance_hands=None
        if state["stance_hands"] is None
        else tuple(float(v) for v in state["stance_hands"]),
        trial_no=state["trial_no"],
    )


def _pose(token: Any, hands: Any) -> PosePacket:
    return PosePacket(
        tuple(float(v) for v in np.asarray(token, np.float32).reshape(64)),
        tuple(float(v) for v in np.asarray(hands, np.float32).reshape(14)),
    )


def _executor(name: str) -> Executor:
    return ThreadPoolExecutor(1, thread_name_prefix=name)


class HandoverSession:
    """See the module docstring. Built after the console accepted this module run; `session_dir` comes from the
    accepting status. All methods run on the module's control thread except `observe` (the policy worker's)."""

    def __init__(
        self,
        controller: LoopController,
        monitor: RearmMonitor,
        policy: PolicyWorker,
        camera: CameraSnapshots,
        gate: TelemetryGate,
        session_dir: Path,
        checkpoint: str,
        run_id: str,
        evidence: EvidenceLog,
        *,
        executor: Callable[[str], Executor] = _executor,
        camera_endpoint: str = "127.0.0.1:5555",
        settings: dict[str, Any] | None = None,
        wall: Callable[[], float] = time.time,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.controller, self.monitor, self.policy = controller, monitor, policy
        self.camera, self.gate = camera, gate
        self.session_dir, self.checkpoint, self.run_id = Path(session_dir), checkpoint, run_id
        self.evidence = evidence
        self.camera_endpoint, self.settings, self._wall = camera_endpoint, settings or {}, wall
        self._clock = clock
        controller.hooks = self
        self._io, self._vlm_pool = executor("handover-io"), executor("handover-vlm")
        self._aux = executor("handover-aux")
        self._now = 0.0
        self._run_started = wall()
        # console link
        self._status: Status | None = None
        self._status_at = -1e18
        self._console_run: str | None = None  # the console run that accepted us last
        self._accepted = False
        self._hello_at = -1e18
        self._keepalive_at = -1e18
        self._controls: list[Control] = []
        self.dead: str | None = None  # why this session is over (retired, deploy restarted)
        self._closed = False
        # lockstep
        self._seq = 0
        self._outstanding: int | None = None
        self._outstanding_handback = False
        self._rebase = False
        self._cancel: int | None = (
            None  # frames up to this seq are cancelled; kept until the console reports it
        )
        self._released: str | None = None
        self._known_freeze: str | None = None
        self._unreported_freeze: str | None = None
        self._faulted: str | None = None  # a fault of this module (`fault`), until resume
        self._pending_mode: ModeRequest | None = None
        self._pending_hold: PlannerHold | None = None
        self._handback_refused = False
        # feedback and camera
        self._fb: tuple[dict[str, Any], float] | None = (
            None  # newest new compatible message, for observe()
        )
        self._frame_id: str | None = None
        self._camera_at = -1e18
        # order of steps
        self.step = "idle"
        self.ready_id: str | None = None
        self._ready_n = 0
        self.stream_open = False
        self._events: list[str] = []
        self._cs: str | None = None  # count sub-step: rearm, reserve, trial, await, to_ready
        self._left = 0
        self._skip_empty = True
        self._why: str | None = None
        self._rearm_steps: list[str] = []
        self._reserve: Future[Any] | None = None
        self._trial: int | None = None
        self._raw: RawRecorder | None = None
        self._await_at: float | None = None
        self._seen_on_hand = False
        self._torque_warned = False
        # VLM
        self._vlm_step: str | None = None
        self._vlm_gen = 0
        self._vlm_future: Future[Any] | None = None
        self._vlm_at = -1e18
        self._vlm_warned: tuple[str, str] | None = None
        # policy
        self._epoch = 0
        self._requested: dict[int, float] = {}
        self.policy_ready = False
        self.policy.pin(
            checkpoint
        )  # the worker uses no action of a server that serves anything else
        self._prewarm: Future[Any] | None = None
        self._prewarm_at = -1e18
        self._prewarm_said = False
        self._manifest_written = False

    # ---- events and evidence ------------------------------------------------------------------------------------

    def _event(self, text: str) -> None:
        self._events.append(text)

    def events(self) -> list[str]:
        out, self._events = self._events, []
        return out

    def _io_job(self, fn: Callable[..., Any], *args: Any) -> Future[Any]:
        return self._io.submit(fn, *args)

    def _ev(self, trial: int | None, kind: str, **fields: Any) -> None:
        """An evidence event on the io thread; trial None: the next trial (a reservation takes that number)."""
        evidence, folder = self.evidence, self.session_dir

        def write() -> None:
            n = trial if trial is not None else _highest_trial(folder.resolve()) + 1
            evidence.event(n, kind, **fields)

        self._io_job(write)

    # ---- hooks of the LoopController (called inside controller.tick) ---------------------------------------------

    def switch_to_pose(self) -> None:
        self._pending_mode = "pose"

    def switch_to_planner(self) -> None:
        self._pending_mode = "planner"
        self._pending_hold = self._measure_hold()

    def request_policy_chunk(self) -> int:
        self._epoch += 1
        self._requested[self._epoch] = self._now
        self.policy.request(self._epoch)
        return self._epoch

    def _measure_hold(self) -> PlannerHold | None:
        if self._fb is None:
            return None
        try:
            return measured_hold(self._fb[0])
        except ValueError as exc:
            self._event(f"hand-back: no measured hold ({exc}); the console refuses the hand-back")
            return None

    # ---- inputs ---------------------------------------------------------------------------------------------------

    def feedback(self, msg: dict[str, Any], raw: bytes, at: float) -> None:
        """One deploy feedback message (control thread)."""
        if self._raw is not None:
            self._raw.feedback(at, raw)
        seen = self.gate.observe(msg, at)
        if seen == "new":
            self._fb = (msg, at)
        elif seen == "incompatible":
            self._fb = None
            self._freeze_loop(at, "interrupted: incompatible_controller_telemetry")
        elif seen == "restart":
            self._die(at, "the deploy restarted (feedback index went back): engage again")

    def observe(self) -> dict[str, Any] | None:
        """The policy observation inputs (the policy worker's thread): newest fresh feedback and camera frame."""
        now = self._clock()
        fb = self._fb
        snapshot = self.camera.latest(now)
        if fb is None or snapshot is None or now - fb[1] > 0.5:
            return None
        return {"feedback": fb[0], "snapshot": snapshot}

    # ---- the control thread's tick ----------------------------------------------------------------------------

    def _fresh_status(self, now: float) -> Status | None:
        st = self._status
        return st if st is not None and now - self._status_at <= STATUS_MAX_AGE_S else None

    def tick(
        self, now: float, status: Status | None, status_at: float | None = None
    ) -> Hello | Frame | None:
        """`now`: the clock of this decision, read after everything slow (commands, feedback). `status_at`: when
        `status` was received (default: now)."""
        self._now = now
        if status is not None and status is not self._status:
            self._status, self._status_at = status, now if status_at is None else status_at
        self._poll_jobs(now)
        if self.dead is not None:
            return None
        self._policy_not_ready()
        st = self._fresh_status(now)
        c = self.controller
        # By the console run that accepted this session last, not by `_accepted`: that flag is already cleared when
        # the status was lost for 0.5 s (a console that stalled, came back and retired this run).
        if (
            st is not None
            and (
                self.run_id
                in st.retired  # named as retired, by whichever console run (one this session never saw too)
                or (
                    self._console_run is not None
                    and st.console_run == self._console_run
                    and st.accepted != self.run_id
                )
            )
        ):
            self._die(
                now, f"the console retired this module session ({st.fault or 'lost or engage'})"
            )
            return None
        if st is None or st.accepted != self.run_id:
            if self._accepted:
                self._accepted = False
                self._event(
                    "console lost or restarted: the robot holds; accept this module run again (key a)"
                )
            self._freeze_loop(
                now, "console status lost" if st is None else "console restarted (not accepted)"
            )
            known = st or self._status
            if known is not None and now >= self._hello_at:
                self._hello_at = now + HELLO_PERIOD_S
                state = c.snapshot()
                return Hello(known.console_run, self.run_id, self._run_started, to_snapshot(state))
            return None
        if not self._accepted or st.console_run != self._console_run:
            self._on_accept(st, now)
        self._read_status(st, now)
        if c.phase.startswith("LOOP_") and not self.gate.fresh(now):
            self._freeze_loop(now, "interrupted: stale_feedback")
        self._drive(st, now)
        self._start_prewarm(now)
        self._dispatch_vlm(now)
        if self._can_send(st):
            return self._frame(st, now)
        return None

    def control(self, now: float | None = None) -> list[Control]:
        """Controls to send now (stop, release, trial_started), and a keepalive every 0.2 s while accepted."""
        now = self._clock() if now is None else now
        out, self._controls = self._controls, []
        if self._accepted and self._console_run is not None and now >= self._keepalive_at:
            self._keepalive_at = now + KEEPALIVE_PERIOD_S
            out.append(Control(self._console_run, self.run_id, keepalive=True))
        return out

    # ---- acceptance, status, freezes -------------------------------------------------------------------------

    def _on_accept(self, st: Status, now: float) -> None:
        first = self._console_run is None
        again = not first and st.console_run != self._console_run
        self._accepted, self._console_run = True, st.console_run
        self._keepalive_at = now
        if (
            again
        ):  # a new console run: outstanding frames are void; rebase before the first new frame
            self._outstanding, self._outstanding_handback = None, False
            self._rebase = True
            self._cancel = None  # the new console never had those frames
            self._unreported_freeze = None
            self._released = None
        if st.session_dir and Path(st.session_dir) != self.session_dir and self._trial is None:
            self.session_dir = Path(st.session_dir)
            self.evidence = EvidenceLog(self.session_dir)
            self._manifest_written = False
        if not self._manifest_written:
            self._manifest_written = True
            self._io_job(
                write_manifest,
                self.session_dir,
                "module",
                {**self.settings, "run_id": self.run_id, "checkpoint": self.checkpoint},
            )
        self._event(
            f"accepted by console {st.console_run}" if first or again else "console status back"
        )

    def _read_status(self, st: Status, now: float) -> None:
        out = self._outstanding
        if out is not None and out in (st.executed_seq, st.dropped_seq):
            dropped = st.dropped_seq == out and st.executed_seq != out
            if (
                dropped
            ):  # refused, so never sent: resume starts again from the console's last packet
                self._rebase = True
            if self._outstanding_handback and dropped:
                self._handback_refused = True
                self._event(
                    f"hand-back refused by the console ({st.fault or 'refused'}): resume_bottle_handover "
                    "measures a fresh hold and tries again"
                )
            self._outstanding, self._outstanding_handback = None, False
        if self._cancel is not None and self._cancel <= max(
            -1 if st.dropped_seq is None else st.dropped_seq,
            -1 if st.executed_seq is None else st.executed_seq,
        ):
            self._cancel = None  # the console reports it: the cancellation arrived (or the frame was executed before)
        fid = st.freeze_id
        if fid is not None and fid != self._known_freeze:
            self._known_freeze = fid
            self._unreported_freeze = None
            reason = (
                "operator stop" if st.freeze_cause == "human" else f"guard: {st.fault or 'module'}"
            )
            self._freeze_loop(now, reason, report=False)
            why = st.fault or self.controller.reason or reason
            self._end_count(now, frozen=True)
            self._event(
                f"frozen: freeze_id {fid} (cause {st.freeze_cause}: {why}). The robot holds; "
                "resume_bottle_handover(freeze_id) goes on"
            )
            self._ev(self._trial, "loop_freeze", freeze_id=fid, cause=st.freeze_cause)
            self.ready_id = None

    def unsent(self, msg: Hello | Control | Frame, now: float) -> None:
        """The module did not send this frame in time (`Outbox.stale`): a fault."""
        if isinstance(msg, Frame) and msg.seq == self._outstanding:
            if msg.freeze is not None:
                self._unreported_freeze = msg.freeze  # the freeze it reported is still to report
            self.fault(
                now, f"frame {msg.seq} not sent within {SEND_LATE_S * 1000:.0f} ms of its decision"
            )

    def fault(self, now: float, reason: str) -> None:
        """This module decided something that the console did not get: a frame that was not sent in time, or an
        exception in the control tick. Nothing of that decision is taken back here. One path, in every controller
        phase (also COMPLETED): the fault is latched until `resume`. Until then the only frame is the report (a
        guard freeze at the console) with the console's last packet, no mode request and no hold. `resume` cancels
        every frame sent before it and starts again from the console's last packet."""
        self._faulted = reason
        self._outstanding, self._outstanding_handback = (
            None,
            False,
        )  # sent or not: resume cancels it
        self._pending_mode = self._pending_hold = None
        if not self._freeze_loop(now, reason) and self._unreported_freeze is None:
            self._unreported_freeze = reason
        self._event(f"fault: {reason}. The robot holds; resume_bottle_handover goes on")

    def _freeze_loop(self, now: float, reason: str, *, report: bool = True) -> bool:
        """Freezes the controller (if in a loop phase and not frozen); a module freeze is reported in the next frame."""
        c = self.controller
        if not c.phase.startswith("LOOP_") or c.phase == "LOOP_FROZEN":
            return False
        c.freeze(reason, now)
        if report:
            self._unreported_freeze = reason
        self._end_count(now, frozen=True)
        self.ready_id = None
        return True

    def _die(self, now: float, reason: str) -> None:
        if self.dead is not None:
            return
        self._freeze_loop(now, reason)
        self._end_count(now, frozen=True)
        self.dead = reason
        self._accepted = False
        self.stream_open = False
        self._event(f"session ended: {reason}")

    # ---- order of steps ---------------------------------------------------------------------------------------

    def _arrive_ready(self, text: str) -> None:
        self._ready_n += 1
        self.ready_id = f"{self.run_id}-r{self._ready_n}"
        self.step = "ready"
        self._event(
            f"{text}arm ready: ready_id {self.ready_id}. Put the case and the bottle in place, then "
            "start_bottle_handover(count, ready_id); finish_bottle_handover(ready_id) lowers the arm"
        )

    def _drive(self, st: Status, now: float) -> None:
        c = self.controller
        if self.step == "take_over":
            # The token POSE started on is the deploy's own (the console's last packet), not the captured one. Also
            # when a guard froze the controller while the switch was pending: its guard frame must carry that token.
            if (
                st.mode == "pose"
                and isinstance(st.last_packet, PosePacket)
                and "stance" in (c.stage, c.frozen_stage)
            ):
                c.commander.rebase(st.last_packet.token, st.last_packet.hands)
            if c.phase == "LOOP_HOLD" and c.stage == "stance" and st.mode == "pose":
                c.raise_(now)
                self.step = "raise"
                self._event("POSE confirmed: raising the arm")
        elif self.step in ("raise", "to_ready"):
            if c.phase == "LOOP_HOLD" and c.stage == "ready":
                self._arrive_ready("")
        elif self.step == "count":
            self._count(st, now)
        elif self.step == "lower":
            if c.phase == "COMPLETED":
                self.step = "handback"
        if self.step == "handback" and c.phase == "COMPLETED":
            if st.mode == "planner" and self._outstanding is None:
                self.step = "idle"
                self.stream_open = False
                self._handback_refused = False
                self._event("arm lowered: PLANNER confirmed; the movement lock is free")

    def _begin_vlm(self, step: str | None, trial: int | None) -> None:
        self._vlm_gen += 1
        self._vlm_step = step
        self._vlm_warned = None
        if step is not None:
            self._vlm_pool.submit(self.monitor.begin, cast("Any", step))
            kind = "taken" if step == "taken" else "rearm"
            self._ev(trial, f"{kind}_begin", step=step)

    def _start_rearm(self) -> None:
        self._cs = "rearm"
        self._rearm_steps = ["bottle"] if self._skip_empty else ["empty", "bottle"]
        if self._why:
            self._ev(None, "rearm_skip_empty", reason=self._why)
        self._begin_vlm(self._rearm_steps[0], None)

    def _count(self, st: Status, now: float) -> None:
        c = self.controller
        if self._cs == "reserve" and self._reserve is not None and self._reserve.done():
            result, self._reserve = _close_future(self._reserve), None
            if isinstance(result, BaseException):
                self._event(f"trial reservation failed ({result}); the count ends at READY")
                self._end_count(now, frozen=False)
                self._arrive_ready("")
                return
            trial = int(result)
            try:
                c.trial(trial, str(self.session_dir), now)
            except (ControlError, OSError) as exc:
                self._event(f"trial {trial} refused ({exc}); the count ends at READY")
                self._end_count(now, frozen=False)
                self._arrive_ready("")
                return
            self._trial, self._cs = trial, "trial"
            self._raw = RawRecorder(self.session_dir, trial)
            if self._console_run is not None:
                self._controls.append(Control(self._console_run, self.run_id, trial_started=trial))
            self._event(f"trial {self.run_id}-t{trial} started")
        elif self._cs == "trial" and c.phase == "LOOP_HOLD" and c.stage == "await_take":
            self._cs, self._await_at, self._seen_on_hand = "await", now, False
            reason = c.trial_end_reason
            self._ev(self._trial, "trial_end", reason=reason)
            self._event(
                f"trial {self.run_id}-t{self._trial} ended: {reason}. Take the bottle; the arm moves to "
                f"ready when the arm feels it lifted (or confirm_bottle_taken('{self.run_id}-t{self._trial}'))"
            )
            fb = self._fb[0] if self._fb is not None else None
            if not self._torque_warned and (fb is None or "motor_torque" not in fb):
                self._torque_warned = True
                self._event(
                    "no wrist torque in the deploy feedback: the take is not detected; use "
                    "confirm_bottle_taken(trial_id)"
                )
            self._begin_vlm("taken", self._trial)
        elif self._cs == "await" and c.take_detected:
            self._taken(now, "torque")
        elif self._cs == "to_ready" and c.phase == "LOOP_HOLD" and c.stage == "ready":
            ended = self._trial
            self._ev(ended, "to_ready")
            self._close_raw()
            self._trial = None
            handed = c.trial_end_reason == "handover complete"
            self._skip_empty = handed or self._seen_on_hand
            self._why = (
                f"trial {ended} ended with a handover"
                if handed
                else f"the VLM saw the bottle on the robot hand after trial {ended}"
                if self._seen_on_hand
                else None
            )
            if self._left > 0:
                self._start_rearm()
            else:
                self._cs = None
                self._ev(None, "session_end", cause="trials done")
                self._arrive_ready("count done; ")

    def _taken(self, now: float, by: str) -> None:
        self._ev(self._trial, "taken_confirmed", by=by, vlm_saw_on_hand=self._seen_on_hand)
        self._begin_vlm(None, None)
        self.controller.to_ready(now)
        self._cs = "to_ready"
        how = "the arm felt it lifted" if by == "torque" else "confirmed by the user"
        self._event(f"trial {self.run_id}-t{self._trial}: bottle taken ({how}); arm to ready")

    def _close_raw(self) -> None:
        raw, self._raw = self._raw, None
        if raw is not None:
            self._io_job(raw.close)

    def _end_count(self, now: float, *, frozen: bool) -> None:
        """A stop ends the count; an open trial is closed (its raw file written)."""
        if self.step == "count":
            if self._trial is not None and self._cs in ("trial", "reserve"):
                self._ev(self._trial, "trial_end", reason=self.controller.trial_end_reason)
            self._close_raw()
            self._trial, self._cs, self._left = None, None, 0
            self._begin_vlm(None, None)
            if self._reserve is not None:
                self._reserve.cancel()
                self._reserve = None
            if frozen:
                self.step = "to_ready"
        elif frozen and self.step == "ready":
            self.step = "to_ready"

    # ---- VLM, prewarm, jobs -------------------------------------------------------------------------------------

    def _dispatch_vlm(self, now: float) -> None:
        if (
            self._vlm_step is None
            or self._vlm_future is not None
            or now - self._vlm_at < VLM_PERIOD_S
        ):
            return
        snapshot = self.camera.latest(now)
        if snapshot is None:
            return
        self._vlm_at = now
        gen, step, monitor = self._vlm_gen, self._vlm_step, self.monitor
        self._vlm_future = self._vlm_pool.submit(
            lambda: (gen, step, monitor.check(snapshot), snapshot)
        )

    def _poll_jobs(self, now: float) -> None:
        if self._vlm_future is not None and self._vlm_future.done():
            result, self._vlm_future = _close_future(self._vlm_future), None
            if isinstance(result, BaseException):
                self._event(f"VLM monitor error: {result}")
            elif result is not None and result[0] == self._vlm_gen:
                self._on_decision(result[1], result[2], result[3])
        if self._prewarm is not None and self._prewarm.done():
            ok, self._prewarm = _close_future(self._prewarm), None
            self.policy_ready = ok is True and self._wrong_model() is None
            if self.policy_ready:
                self._event(f"policy warm-up answered (served model {self.policy.served_model})")
            elif not self._prewarm_said:
                self._prewarm_said = True
                self._event(
                    f"policy warm-up failed ({self._wrong_model() or self.policy.last_error}); retrying"
                )

    def _policy_not_ready(self) -> str | None:
        """Why the policy may not be used now, or None. `prepare`, `start` and a guard `resume` ask this at the
        command: the worker's identity is read now, not at the last tick. Another checkpoint answered: not ready;
        the warm-up then runs again by itself (it asks the identity anew), and only a matching one is good."""
        wrong = self._wrong_model()
        if self.policy_ready and wrong is not None:
            self.policy_ready = False
            self._event(f"{wrong} Policy not ready; checking again")
        if self.policy_ready:
            return None
        return wrong if wrong and self.policy.served_model else self.policy.last_error or "warm-up"

    def _wrong_model(self) -> str | None:
        """Says so when the server's identity (asked at the last warm-up or inference) is not the checkpoint."""
        served = self.policy.served_model
        if (
            isinstance(served, str)
            and served
            and os.path.normpath(served) == os.path.normpath(self.checkpoint)
        ):
            return None
        return f"The policy server serves {served!r}, not the checkpoint {self.checkpoint!r}."

    def _on_decision(self, step: str, decision: RearmDecision, snapshot: Any) -> None:
        kind = "taken" if step == "taken" else "rearm"
        trial = self._trial if step == "taken" else None
        evidence, folder, jpeg = self.evidence, self.session_dir, snapshot.jpeg
        fields = asdict(decision)

        def write() -> None:
            n = trial if trial is not None else _highest_trial(folder.resolve()) + 1
            path = evidence.frame(n, decision.frame_id, jpeg)
            evidence.event(n, f"{kind}_decision", **fields, frame_path=path)

        self._io_job(write)
        if decision.outcome in ("failure", "unknown") and decision.reason not in (
            "repeated_frame",
            "stale_frame",
        ):
            key = (step, decision.outcome)
            if self._vlm_warned != key and decision.outcome == "failure":
                self._vlm_warned = key
                self._event(f"VLM check '{step}' failed ({decision.reason[:80]}); the arm holds")
        if step == "taken":
            parsed = ((decision.answers or {}).get("taken") or {}).get("parsed") or {}
            if parsed.get("bottle_on_robot_hand") is True:
                self._seen_on_hand = True
            return
        if self._cs != "rearm" or not decision.complete:
            return
        self._ev(None, "rearm_end", step=step, frame_id=decision.frame_id)
        self._rearm_steps.pop(0)
        if self._rearm_steps:
            self._begin_vlm(self._rearm_steps[0], None)
            return
        self._begin_vlm(None, None)
        self._cs = "reserve"
        self._left -= 1
        folder, evidence, wall = self.session_dir, self.evidence, self._wall()
        self._reserve = self._io_job(reserve_trial, folder, evidence, wall)

    def _start_prewarm(self, now: float) -> None:
        if (
            self.policy_ready
            or self._prewarm is not None
            or now - self._prewarm_at < PREWARM_RETRY_S
        ):
            return
        observation = self.observe()
        if observation is None:
            return
        self._prewarm_at = now
        assert self._aux is not None
        self._prewarm = self._aux.submit(self.policy.prewarm, observation)

    # ---- frames -----------------------------------------------------------------------------------------------

    def _can_send(self, st: Status) -> bool:
        if self._outstanding is not None or st.start_latch or st.recovery:
            return False
        if st.mode == "pending_pose":
            return False  # the console's packet follows the deploy's token until POSE: no frame may go stale in it
        if st.freeze_id is not None and st.freeze_id != self._released:
            return False
        if self._faulted is not None:
            return self._unreported_freeze is not None  # only the report, in every phase
        c = self.controller
        if c.phase.startswith("LOOP_"):
            return True
        return c.phase == "COMPLETED" and st.mode == "pose" and not self._handback_refused

    def _send(self, st: Status, frame_args: dict[str, Any]) -> Frame:
        self._seq += 1
        frame = Frame(st.console_run, self.run_id, self._seq, **frame_args)
        self._outstanding = self._seq
        self._outstanding_handback = frame.mode_request == "planner"
        return frame

    def _frame(self, st: Status, now: float) -> Frame:
        c = self.controller
        if (
            self._faulted is not None
        ):  # the report of a module fault: what the console sent last, nothing new
            freeze, self._unreported_freeze = self._unreported_freeze, None
            last = st.last_packet if st.mode == "pose" else None
            return self._send(
                st,
                dict(
                    snapshot=to_snapshot(c.snapshot()),
                    pose=last if isinstance(last, PosePacket) else None,
                    freeze=freeze,
                ),
            )
        if (
            c.phase == "COMPLETED"
        ):  # the hand-back frame again: a fresh hold (refused, or a restarted console)
            return self._send(
                st,
                dict(
                    snapshot=to_snapshot(c.snapshot()),
                    pose=_pose(c.commander.last_token, c.commander.last_hands),
                    planner_hold=self._measure_hold(),
                    mode_request="planner",
                ),
            )
        before = c.phase
        snapshot = self.camera.latest(now)
        if snapshot is not None and snapshot.frame_id != self._frame_id:
            self._frame_id, self._camera_at = snapshot.frame_id, snapshot.received_at
            c.frame(self._wall() - (now - snapshot.received_at), CAMERA_KEY, snapshot.jpeg)
        for epoch, captured, rows in self.policy.results():
            age = self._clock() - captured  # by the clock now, not by the start of this tick
            if rows is not None and usable_chunk(rows, captured) and age > RESULT_DEADLINE_S:
                # Judged when the result is taken: its camera frame is too old, whatever the inference took. A
                # failed inference (the first chunk: freeze; later: the last chunk plays on). Only for a chunk
                # that would be played: an invalid result (e.g. another checkpoint answered) goes on unchanged,
                # so the controller freezes on it.
                self._event(
                    f"policy result not used: its camera frame is {age:.2f} s old "
                    f"(limit {RESULT_DEADLINE_S:g} s)"
                )
                rows = None
            accepted = c.accept_chunk(epoch, captured, rows)
            if self._raw is not None:
                self._raw.policy(
                    epoch, self._requested.get(epoch, float("nan")), captured, now, rows, accepted
                )
            self._requested.pop(epoch, None)
        fb, at = self.gate.latest, self.gate.latest_at
        token, hands, _label = c.tick(
            now, fb, float("inf") if at is None else now - at, now - self._camera_at
        )
        freeze = None
        if c.phase == "LOOP_FROZEN" and before != "LOOP_FROZEN":
            freeze = c.reason
            if freeze in POLICY_FREEZES:
                # The policy caused this freeze (no answer, an error, a bad or late result, another checkpoint):
                # not ready until a new warm-up answers with the right checkpoint. It starts by itself.
                self.policy_ready = False
            if freeze == "invalid policy result" and self.policy.last_error:
                freeze = f"{freeze}: {self.policy.last_error}"  # e.g. the server serves another checkpoint
            self._end_count(now, frozen=True)
            self.ready_id = None
        if self._unreported_freeze is not None:
            freeze, self._unreported_freeze = freeze or self._unreported_freeze, None
        mode, hold = self._pending_mode, self._pending_hold
        self._pending_mode = self._pending_hold = None
        return self._send(
            st,
            dict(
                snapshot=to_snapshot(c.snapshot()),
                pose=_pose(token, hands),
                planner_hold=hold,
                mode_request=mode,
                freeze=freeze,
            ),
        )

    # ---- skills (control thread) ------------------------------------------------------------------------------

    def _no_console(self, now: float) -> str | None:
        if self.dead is not None:
            return f"This module session ended: {self.dead}. Nothing done."
        st = self._fresh_status(now)
        if st is None:
            return "No status from the key console for 0.5 s (is it running?). Nothing moves."
        if st.accepted != self.run_id:
            return "The key console has not accepted this module run (key a). Nothing moves."
        return None

    def _frozen_text(self, st: Status) -> str | None:
        if st.freeze_id is not None and st.freeze_id != self._released:
            return (
                f"A freeze is latched (freeze_id {st.freeze_id}, {st.freeze_cause}"
                f"{': ' + st.fault if st.fault else ''}); resume_bottle_handover(freeze_id) first."
            )
        if st.start_latch:
            return "The console's start latch is set (key a). Nothing moves."
        return None

    def prepare(self, now: float) -> str:
        refused = self._no_console(now)
        if refused:
            return refused
        st = self._fresh_status(now)
        assert st is not None
        c = self.controller
        if self.step != "idle" or c.phase not in ("IDLE", "COMPLETED"):
            return (
                f"prepare_bottle_handover is already running (step {self.step}); its updates follow. "
                "Nothing new started."
            )
        frozen = self._frozen_text(st)
        if frozen:
            return frozen + " Nothing started."
        if not st.engaged:
            return "SONIC control is not engaged (the operator presses e in the console). Nothing started."
        if st.mode != "planner":
            return (
                f"The deploy is not in confirmed PLANNER (console mode {st.mode}). Nothing started."
            )
        if not self.gate.fresh(now) or self._fb is None:
            return "No fresh, compatible deploy telemetry. Nothing started."
        if self.camera.latest(now) is None:
            return f"No camera frame from {self.camera_endpoint}. Nothing started."
        served = self.policy.served_model
        why = self._policy_not_ready()
        if why and why == self._wrong_model():
            return f"{why} Nothing started."
        if why:
            return (
                "The policy warm-up has not answered yet "
                f"({self.policy.last_error or 'in progress'}). Nothing started."
            )
        if not np.array_equal(c.right_order, np.arange(7)):
            return "The loop supports only the dataset right-hand order (dex3_right_order dataset). Nothing started."
        assert served is not None
        try:
            c.take_over(self._fb[0], now, model=served)
        except ControlError as exc:
            return f"Take-over refused: {exc}. Nothing started."
        self.step, self.stream_open = "take_over", True
        self._handback_refused = False
        self._ev(None, "session_start", phase="IDLE")
        self._ev(None, "take_over")
        self._event("take-over: holding the stance; the arm rises once the console confirms POSE")
        return (
            "prepare_bottle_handover started: take-over, then the arm rises to the ready pose. "
            "A tool update gives the ready_id."
        )

    def start(self, count: int, ready_id: str, now: float) -> str:
        refused = self._no_console(now)
        if refused:
            return refused
        st = self._fresh_status(now)
        assert st is not None
        if isinstance(count, bool) or not isinstance(count, int) or count < 1:
            return f"count must be a whole number of trials, at least 1 (got {count!r}). Nothing started."
        if self.step != "ready" or self.ready_id is None:
            return (
                f"The arm is not at READY waiting for a start (step {self.step}). Nothing started."
            )
        if ready_id != self.ready_id:
            return f"ready_id {ready_id!r} is old; the newest is {self.ready_id}. Nothing started."
        frozen = self._frozen_text(st)
        if frozen:
            return frozen + " Nothing started."
        why = self._policy_not_ready()
        if why:
            return f"The policy is not ready ({why}). Nothing started."
        self.ready_id = None
        self.step, self._left = "count", count
        self._skip_empty, self._why = True, None
        self._start_rearm()
        return (
            f"Handing over {count} bottle(s): re-arm checks first; tool updates follow each trial."
        )

    def confirm(self, trial_id: str, now: float) -> str:
        if self.step != "count" or self._cs != "await" or self._trial is None:
            return "No trial waits for the take now. Nothing done."
        current = f"{self.run_id}-t{self._trial}"
        if trial_id != current:
            return f"trial_id {trial_id!r} is not the trial waiting for the take ({current}). Nothing done."
        assert self._await_at is not None
        if now - self._await_at < CONFIRM_AFTER_S:
            return f"Too early: the take can be confirmed {CONFIRM_AFTER_S:g} s after the trial ended. Nothing done."
        self._taken(now, "operator")
        return f"Taken confirmed for {current}: the arm moves to ready."

    def request_stop(self, now: float, *, send: bool = True) -> str:
        """`send=False`: the caller already put `Control.stop_request` on the outbox (the module's stop skill)."""
        st = self._fresh_status(now)
        if self.dead is not None or (st is not None and st.accepted != self.run_id):
            return STOP_NOT_APPLIED  # the console drops the controls of a session it does not hold
        if send and self._console_run is not None:
            self._controls.append(Control(self._console_run, self.run_id, stop_request=True))
        if st is None:
            return (
                "Stop queued, but no console status for 0.5 s: it is not confirmed. "
                "Use the console SPACE key."
            )
        return (
            "Stop sent to the key console; not confirmed yet. A tool update gives the freeze_id when the console "
            "holds the robot. The console SPACE key stops at once."
        )

    def resume(self, freeze_id: str, now: float) -> str:
        refused = self._no_console(now)
        if refused:
            return refused
        st = self._fresh_status(now)
        assert st is not None
        if st.freeze_id is None:
            return "Nothing is frozen. Nothing done."
        if freeze_id != st.freeze_id:
            return (
                f"freeze_id {freeze_id!r} is not the newest freeze ({st.freeze_id}). Nothing done."
            )
        if freeze_id == self._released:
            return "This freeze is already being released."
        if st.mode == "none":
            # After a console restart, before feedback gives the mode: to go on or to abort a take-over cannot be
            # decided yet, and nothing can move. Refused; the same resume works when the mode is known.
            return (
                "The key console does not know the deploy's mode yet (mode none: no usable deploy feedback, or "
                "not engaged). Nothing done."
            )
        if st.freeze_cause == "guard":
            causes = []
            if not self.gate.fresh(now):
                causes.append("deploy telemetry not fresh")
            if self.camera.latest(now) is None:
                causes.append(f"no camera frame from {self.camera_endpoint}")
            why = self._policy_not_ready()
            if why:
                causes.append(f"policy not ready ({why})")
            if causes:
                return (
                    f"The guard freeze's cause is not gone: {', '.join(causes)}. Nothing done. If the cause "
                    "stays and the arm is up: stop the DimOS program; the key console then lowers the arm "
                    "after its countdown (key l: at once)."
                )
        c = self.controller
        cancel: int | None = None
        if self._faulted is not None:
            # After a module fault no frame of before is executed (the report too: its freeze is latched already),
            # and the commander starts again from the console's last packet.
            cancel, self._outstanding, self._outstanding_handback = self._seq or None, None, False
            self._faulted = self._unreported_freeze = None
            self._rebase = True
        if self.step == "take_over" and st.mode not in ("pending_pose", "pose"):
            cancel = self._outstanding if self._outstanding is not None else (self._seq or None)
            self._outstanding = None
            abort_take_over(c)
            self.step, self.stream_open = "idle", False
            text = "Take-over aborted before its POSE switch: back to PLANNER. Call prepare again."
        elif self._outstanding is not None and self._outstanding_handback:
            cancel, self._outstanding, self._outstanding_handback = self._outstanding, None, False
            text = "The hand-back goes on with a freshly measured hold."
        elif c.phase == "COMPLETED" and self.step == "handback":
            text = "The hand-back goes on with a freshly measured hold."
        else:
            text = "Resumed."
        # A cancellation is kept until the console reports it (`dropped_seq`) and goes with every release: a stop
        # between this resume and its release voids the release, and the next resume must still cancel the frame.
        if cancel is not None:
            self._cancel = max(cancel, self._cancel or 0)
        cancel = self._cancel
        if self._rebase and self._outstanding is None and isinstance(st.last_packet, PosePacket):
            c.commander.rebase(st.last_packet.token, st.last_packet.hands)
        self._rebase = False
        self._handback_refused = False
        if c.phase == "LOOP_FROZEN":
            stage = c.frozen_stage
            c.resume(now)
            if stage in TRIAL_STAGES or stage == "ready":
                self.step = "to_ready"
                text = "Resumed: the arm goes to READY and stays; a new start is needed for more trials."
            else:
                text = f"Resumed: the {stage} goes on from where it stopped."
        assert self._console_run is not None
        self._controls.append(Control(self._console_run, self.run_id, release=(freeze_id, cancel)))
        self._released = freeze_id
        self._ev(self._trial, "resume", phase=c.phase, stage=c.stage, freeze_id=freeze_id)
        return text

    def finish(self, ready_id: str, now: float) -> str:
        refused = self._no_console(now)
        if refused:
            return refused
        st = self._fresh_status(now)
        assert st is not None
        if self.step != "ready" or self.ready_id is None:
            return f"The arm is not at READY waiting (step {self.step}). Nothing done."
        if ready_id != self.ready_id:
            return f"ready_id {ready_id!r} is old; the newest is {self.ready_id}. Nothing done."
        frozen = self._frozen_text(st)
        if frozen:
            return frozen + " Nothing done."
        self.controller.end(now)
        self.ready_id, self.step = None, "lower"
        self._ev(None, "session_end", cause="finish")
        return "Lowering the arm, then back to the planner. A tool update says when it is done."

    def status(self, now: float) -> dict[str, Any]:
        st = self._fresh_status(now)
        c = self.controller
        snapshot = self.camera.latest(now)  # no lock: the newest snapshot, as it is
        return {
            "run_id": self.run_id,
            "session_ended": self.dead,
            "console": None
            if st is None
            else {
                "console_run": st.console_run,
                "accepted": st.accepted == self.run_id,
                "engaged": st.engaged,
                "mode": st.mode,
                "freeze_id": st.freeze_id,
                "freeze_cause": st.freeze_cause,
                "fault": st.fault,
                "recovery": st.recovery,
                "start_latch": st.start_latch,
            },
            "step": self.step,
            "phase": c.phase,
            "stage": c.stage,
            "frozen_stage": c.frozen_stage,
            "reason": c.reason or self._faulted,
            "ready_id": self.ready_id,
            "trial_id": None if self._trial is None else f"{self.run_id}-t{self._trial}",
            "trial_step": self._cs,
            "trials_left": self._left,
            "policy_ready": self.policy_ready,
            "served_model": self.policy.served_model,
            "checkpoint": self.checkpoint,
            "feedback_fresh": self.gate.fresh(now),
            "camera_age_s": None if snapshot is None else round(now - snapshot.received_at, 3),
            "session_dir": str(self.session_dir),
            "movement_stream_open": self.stream_open,
        }

    # ---- end ----------------------------------------------------------------------------------------------------

    def close(
        self, now: float, reason: str = "dimos stop", flush_s: float = 5.0, *, wait: bool = True
    ) -> None:
        """Closes the open trial (its files if time allows); no frame is sent after this. `wait=False` does not join
        the executors; a later `close` does, and submits nothing (the executors are shut down already)."""
        if not self._closed:
            self._closed = True
            self.controller.close_trial(reason)
            self._end_count(now, frozen=False)
            self._begin_vlm(None, None)
            self.dead = self.dead or reason
            self.stream_open = False
            self._io_job(self.evidence.flush_unmarked)
        deadline = time.monotonic() + flush_s
        for pool in (self._io, self._vlm_pool, self._aux):
            pool.shutdown(wait=wait)
        TrialWriter.flush(max(0.0, deadline - time.monotonic()))
