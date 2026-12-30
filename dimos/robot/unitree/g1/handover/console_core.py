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

"""The key console's core: every packet that reaches the deploy is decided here.

Pure logic: no sockets, threads, disk or clock. `tick` gets the time, the keys typed, the deploy feedback received
and the relay messages received since the last tick, and returns the actions to send in this tick, in order:

- `("pose", token, hands)`: one v4 reference (64 + 14 values);
- `("planner", packet, hold)`: a planner hold message, already encoded in the planner's reference frame;
- `("mode", planner)`: a mode-only command (`start=false, stop=false`);
- `("engage",)`: the only `start=true` command (`planner=true`).

No action asks for `stop=true`. The caller publishes `status()` right after it sent the actions.
See the design: "Relay messages", "Engage", "States", "Stop", "Recovery when the module dies", "Failures".
"""

from collections.abc import Mapping, Sequence
import copy
import math
from typing import Any, Literal

import numpy as np

from dimos.robot.unitree.g1.handover.console_parts import (
    Action,
    Feedback,
    HandBack,
    HoldHistory,
    PoseSwitch,
    RecoveryState,
    deploy_pose,
    echo_token,
    load_console_state,
    pose_action,
    save_console_state,
)
from dimos.robot.unitree.g1.handover.loop_motion import TOKEN_ABS_MAX, PoseCommander, ReadyPose
from dimos.robot.unitree.g1.handover.planner_hold import (
    PlannerHold,
    encode_planner_hold,
    measured_hold,
    planner_active,
)
from dimos.robot.unitree.g1.handover.recovery import HOLD, plan
from dimos.robot.unitree.g1.handover.relay import (
    Control,
    Frame,
    FreezeCause,
    Hello,
    Mode,
    PosePacket,
    Snapshot,
    Status,
)
from dimos.robot.unitree.g1.handover.telemetry import FEEDBACK_MAX_AGE_S, TelemetryGate

MAX_TOKEN_STEP = 0.05  # token slew per tick (global constraint)
ENGAGE_SILENCE_S = 3.0  # engage table: feedback gone for 3 s; the second `e` within 3 s
ENGAGE_CONFIRM_S = 5.0  # engaged when PLANNER shows within 5 s
EXECUTED_KEPT = 50
RETIRED_SHOWN = 8  # retired sessions named in the status (the newest)
RESTART_WORD = "restarted"
_SLEW_EPS = 1e-5
_NO_FEEDBACK = "no fresh deploy feedback"
_ECHO_BEHIND = "the deploy's echoed token is behind the last pose packet"
QuitCheck = Literal["ok", "confirm", "refused"]
__all__ = ["Action", "ConsoleCore", "Feedback", "load_console_state", "save_console_state"]


class ConsoleCore:
    """See the module docstring. Settings marked (call) in the design are constructor arguments.

    `restart=True` says that this run follows an abnormal exit of the console (the restart loop): for
    `restart_window_s` from its first tick it sends, from fresh feedback alone, the deploy's current pose packet and
    the measured hold, and refuses `a`, `e` and quit. `saved_state` is what `load_console_state` read.
    """

    def __init__(
        self,
        *,
        console_id: str,
        ready: ReadyPose,
        switch_confirm_s: float = 2.0,
        lost_after_s: float = 1.0,
        countdown_s: float = 60.0,
        slow: int = 4,  # recovery slow factor; the user, 2026-12-21 (was 3)
        restart: bool = False,
        restart_window_s: float = 5.5,
        agreement_rad: float = 0.05,
        agreement_limit_s: float = 10.0,
        hold_history_s: float = 5.0,
        saved_state: Mapping[str, Any] | None = None,
        session_dir: str | None = None,
    ) -> None:
        self._id = console_id
        self._ready = ready
        self._switch_confirm_s = switch_confirm_s
        self._lost_after_s = lost_after_s
        self._countdown_s = countdown_s
        self._slow = slow
        self._restart = restart
        self._restart_window_s = restart_window_s
        self._agreement_rad = agreement_rad
        self._agreement_limit_s = agreement_limit_s
        self._hold_history_s = hold_history_s
        saved = dict(saved_state or {})
        self._saved_session: str | None = (
            saved.get("accepted") if isinstance(saved.get("accepted"), str) else None
        )
        self._saved_run = saved.get("run_started") if self._saved_session is not None else None
        self._session_dir = session_dir if session_dir is not None else saved.get("session_dir")
        self.executed: list[Frame] = []
        self._events: list[str] = []
        self._tick = 0
        self._started_at: float | None = None
        self._ticked_at: float | None = None  # the last tick
        self._returned_at = -math.inf  # the first tick after a stall of this console
        # Everything of this object as it was before this tick decided its packets (`refused` puts it back).
        self._undo: dict[str, Any] = {}
        # deploy feedback
        self._gate = TelemetryGate()
        self._fb: dict[str, Any] | None = None  # newest new, compatible message
        self._last_raw: dict[str, Any] | None = None
        self._last_fb_at: float | None = None
        self._seen_control = False
        self._deploy_restarted = False
        # mode
        self._mode: Mode = "none"
        self._engaged = False
        self._engage_at: float | None = None
        self._engage_faulted = False
        self._ask_at: float | None = None
        self._ask_second = False
        self._ask_word = False
        self._switch: PoseSwitch | None = None
        self._handback: HandBack | None = None
        # the feedback index before a PLANNER command that is not confirmed yet (-1: no index then)
        self._planner_issued: int | None = None
        # sessions
        self._accepted: str | None = None
        self._accepted_run: float | None = None
        self._retired: list[str] = []  # in the order of retirement
        self._retired_at = -math.inf
        self._now = -math.inf  # this tick
        self._waiting: dict[str, tuple[Hello, float]] = {}
        self._hello_snapshot: Snapshot | None = None
        self._last_msg_at = 0.0
        self._last_frame_at = 0.0
        # lockstep
        self._frame: Frame | None = None
        self._executed_seq: int | None = None
        self._dropped_seq: int | None = None
        self._high: int | None = None
        self._cancelled: set[int] = set()
        self._snapshot: Snapshot | None = None  # of the last executed frame
        # freezes
        self._freeze_n = 0
        self._freeze_id: str | None = None
        self._freeze_cause: FreezeCause | None = None
        self._start_latch = True
        self._rebase_wait = restart  # no frame executed yet; the console sends the deploy's packet
        self._pending_release = False
        self._fault: str | None = None
        self._frame_at = 0.0  # since when the waiting frame waits (its arrival; under a stop the time does not run)
        # what the console holds back and why (said once)
        self._held: tuple[str, str] | None = None
        # packets
        self._last_pose: PosePacket | None = None
        self._last_hold: PlannerHold | None = None
        self._last_kind: Literal["pose", "hold"] | None = None
        self._history = HoldHistory(hold_history_s, agreement_rad)
        self._episode = 0
        self._restart_episode = self._new_episode()
        # measured once per restart window, then repeated
        self._restart_hold: PlannerHold | None = None
        self._rec: RecoveryState | None = None
        if self._saved_session is not None:
            self._event(f"previous session {self._saved_session}: press a when it waits")

    # ---- public -----------------------------------------------------------------------------------------------

    def tick(
        self,
        now: float,
        keys: str,
        feedback: Sequence[Feedback],
        messages: Sequence[Hello | Control | Frame],
        *,
        words: Sequence[str] = (),
    ) -> list[Action]:
        """One 20 ms tick. `keys`: single keys typed (SPACE, e, a, l, +, h); `words`: lines typed + Enter."""
        self._tick += 1
        self._now = now
        if self._started_at is None:
            self._started_at = now
        self._timers(
            now
        )  # every deadline first: feedback of this tick confirms nothing that is already late
        for msg, _raw, at in feedback:
            self._observe(msg, at)
        self._history.expire(now)
        if self._ticked_at is not None and now - self._ticked_at > self._lost_after_s:
            self._stalled(now, now - self._ticked_at)
        self._ticked_at = now
        if " " in keys:  # the stop first: before any frame, release or key of this tick
            self._space()
        # And the agent's stop: before the session can be retired, and before any release. Also the stop of the
        # session this console retired last, for the module-loss deadline after the retirement (the module did not
        # know yet): holding is the safe side. Later, or from a session retired before it, a stop is dropped: a human
        # stop ends the automatic lowering, and a module of long ago must not do that.
        late = self._retired[-1:] if now - self._retired_at <= self._lost_after_s else []
        for message in messages:
            if (
                isinstance(message, Control)
                and message.stop_request
                and message.console_run == self._id
                and (message.session == self._accepted or message.session in late)
            ):
                self._latch("human", "stop request from the agent")
                if self._rec is not None:
                    self._rec.paused = True
        self._check_loss(
            now
        )  # by the receive times before this tick: a message after the deadline revives nothing
        for message in messages:
            self._receive(message, now)
        engage = False
        for key in keys:
            if key == "e":
                engage = self._key_e(now) or engage
            elif key == "a":
                self._key_a(now)
            elif key == "l" and " " in keys:
                self._event("l ignored: SPACE in the same tick")
            elif key in "l+h":
                self._recovery_key(key, now)
        for word in words:
            engage = self._word(word, now) or engage
        if engage:
            self._engage(now)
            return [("engage",)]
        self._undo = self._checkpoint()
        actions = self._emit(now)
        if not self._driving():
            self._last_frame_at = now  # the console holds frames back: no stall
        return actions

    def status(self) -> Status:
        """The status for this tick (publish it right after the actions are sent)."""
        packet: PosePacket | PlannerHold | None = (
            self._last_hold if self._last_kind == "hold" else self._last_pose
        )
        return Status(
            console_run=self._id,
            tick=self._tick,
            accepted=self._accepted,
            executed_seq=self._executed_seq,
            dropped_seq=self._dropped_seq,
            last_packet=packet,
            engaged=self._engaged,
            mode=self._mode,
            freeze_id=self._freeze_id,
            freeze_cause=self._freeze_cause,
            recovery=self._rec is not None,
            retired=self._retired[-RETIRED_SHOWN:],
            fault=self._fault,
            waiting=self._waiting_list(),
            session_dir=self._session_dir,
            start_latch=self._start_latch,
        )

    def events(self) -> list[str]:
        """Terminal lines since the last call."""
        out, self._events = self._events, []
        return out

    def saved_state(self) -> dict[str, Any]:
        """What the console writes to `console_state.json` (no switch state). A restarted console that has not
        accepted a session yet keeps the session it read from the file: the next restart can accept it too. It leaves
        the file only when this console accepts a session (then that one is written)."""
        saved = self._accepted is None and self._saved_session is not None
        return {
            "console_run": self._id,
            "accepted": self._saved_session if saved else self._accepted,
            "run_started": self._saved_run if saved else self._accepted_run,
            "freeze_id": self._freeze_id,
            "session_dir": self._session_dir,
        }

    def quit_check(self, now: float) -> QuitCheck:
        """The quit rule: refused during the restart window or a pending switch; `ok` in confirmed PLANNER with no
        frame that asks for POSE (or before any control was seen); else the operator types "yes"."""
        if self._in_window(now) or self._mode in ("pending_pose", "pending_planner"):
            return "refused"
        if self._handback is not None and self._handback.started_at is not None:
            return "refused"
        asks_pose = self._frame is not None and self._frame.mode_request == "pose"
        if (self._mode == "planner" and not asks_pose) or (
            self._mode == "none" and not self._seen_control
        ):
            return "ok"
        return "confirm"

    def flags(self, now: float) -> tuple[bool, bool, bool, bool]:
        """(module driving in POSE, frozen, recovery, restart window) for the send log."""
        return (self._driving(), self._frozen, self._rec is not None, self._in_window(now))

    @property
    def wanted_word(self) -> str | None:
        """The word the console waits for (typed + Enter), or None."""
        if self._ask_at is not None and self._ask_second and not self._ask_word:
            return RESTART_WORD
        return None

    # ---- helpers ----------------------------------------------------------------------------------------------

    def _event(self, line: str) -> None:
        self._events.append(line)

    def _new_episode(self) -> int:
        self._episode += 1
        return self._episode

    def _in_window(self, now: float) -> bool:
        return (
            self._restart
            and self._started_at is not None
            and now - self._started_at < self._restart_window_s
        )

    @property
    def _frozen(self) -> bool:
        return self._freeze_id is not None

    def _fresh(self, now: float) -> bool:
        return self._gate.fresh(now)

    def _waiting_list(self) -> list[str]:
        order = sorted(self._waiting.values(), key=lambda item: -item[0].run_started)
        sessions = [hello.session for hello, _ in order]
        if self._saved_session in sessions:
            sessions.remove(self._saved_session)
            sessions.insert(0, self._saved_session)
        return sessions

    def _driving(self) -> bool:
        """POSE where the module drives: the only time a missing frame counts as a stall."""
        return (
            self._accepted is not None
            and self._mode == "pose"
            and not self._frozen
            and not self._start_latch
            and self._rec is None
            and self._frame is None
            and self._handback is None
            and self._switch is None
        )

    # ---- freezes ----------------------------------------------------------------------------------------------

    def _latch(self, cause: FreezeCause, reason: str) -> None:
        """A new freeze id. Every human stop gets one, also over a latched freeze: a release issued before the stop
        (on its way, or waiting for the first rebased frame) then names an old id and does nothing. A guard freeze
        never replaces a latched freeze."""
        if self._freeze_id is not None and cause == "guard":
            return
        self._pending_release = False
        self._held = None
        self._freeze_n += 1
        self._freeze_id = f"{self._id}-f{self._freeze_n}"
        self._freeze_cause = cause
        self._event(f"FROZEN ({cause}): {reason}; freeze id {self._freeze_id}")

    def _clear_freeze(self) -> None:
        self._event(f"freeze {self._freeze_id} released")
        self._freeze_id = self._freeze_cause = None
        self._fault = None

    def _fault_now(self, reason: str) -> None:
        """A console fault is a guard freeze; it never stops the packets that keep an issued switch alive."""
        self._fault = reason
        self._event(f"FAULT: {reason}")
        self._latch("guard", reason)

    def _space(self) -> None:
        self._latch("human", "SPACE")
        if self._rec is not None:
            self._rec.paused = True

    # ---- deploy feedback --------------------------------------------------------------------------------------

    def _observe(self, msg: dict[str, Any], at: float) -> None:
        self._last_fb_at = at if self._last_fb_at is None else max(self._last_fb_at, at)
        self._last_raw = msg
        self._seen_control = True  # the deploy publishes `g1_debug` only after control started
        if self._ask_at is not None:
            self._ask_at = None
            self._event("engage request cancelled: the deploy publishes state")
        observation = self._gate.observe(msg, at)
        if observation == "restart":
            self._on_deploy_restart()
            return
        if observation != "new" or self._deploy_restarted:
            return
        self._fb = msg
        index = int(msg["index"])
        active = planner_active(msg)
        if self._now - at > FEEDBACK_MAX_AGE_S:
            return  # read late (a slow read): old feedback confirms no engage and no switch; fresh feedback will
        if self._engage_at is not None:
            if active:
                self._engage_at = None
                self._engaged, self._mode = True, "planner"
                self._event("engaged: PLANNER")
            return
        switch = self._switch
        if (
            switch is not None
            and (switch.index_before is None or index > switch.index_before)
            and not active
        ):
            echo = echo_token(
                msg
            )  # not 64 clean numbers: nothing confirmed, the switch packet goes on
            # The packet a pending switch waits for is the last pose packet sent (one state, not two).
            if (
                echo is not None
                and self._last_pose is not None
                and np.allclose(
                    echo.astype(np.float32),
                    np.asarray(self._last_pose.token, np.float32),
                    atol=1e-6,
                )
            ):
                self._switch = None
                self._mode = "pose"
                self._event("POSE confirmed")
        if self._planner_issued is not None and index > self._planner_issued and active:
            # The confirmation of the PLANNER command issued last. It is tracked apart from the hand-back attempt:
            # an attempt that was given up (the hold disagreed, a retry) can still be confirmed late, and then no
            # new hand-back runs. A new hand-back frame that waited is acknowledged as done (`_execute` skips it).
            hb, self._handback, self._planner_issued = self._handback, None, None
            if hb is not None and hb.frame is not None and hb.command_at is None:
                self._frame, self._frame_at = hb.frame, self._now
            self._mode = "planner"
            self._last_hold = self._history.newest() or (hb.hold if hb is not None else None)
            self._last_kind = "hold"
            self._event("PLANNER confirmed: hand-back done")
        if self._mode == "none" and not self._in_window(at):
            self._mode = "planner" if active else "pose"
            self._engaged = True
            self._last_kind = "hold" if active else "pose"
            self._event(f"deploy in control, mode {self._mode} (from feedback)")
            if (
                not active
            ):  # POSE, and this console knows nothing of the arm's path: it cannot lower
                self._event(
                    "the console only holds this pose: it lowers nothing by itself. A module session of before "
                    "(a) goes on from here; without one, way back: case out, O"
                )

    def _on_deploy_restart(self) -> None:
        """The index went back: freeze, fault; ids, session and switch state are void; only a new engage goes on."""
        self._fault_now("deploy restarted (feedback index went back): engage again")
        self._retire("deploy restarted")
        self._void_before_engage()
        self._deploy_restarted = True
        self._gate = TelemetryGate()
        self._fb = None
        self._mode, self._engaged = "none", False
        self._rec = None
        self._rebase_wait = False
        self._last_pose = self._last_hold = None
        self._last_kind = None
        self._history.clear()

    def _void_before_engage(self) -> None:
        """A deploy restart or an engage: no switch of before can be confirmed, and the module run a restarted
        console saved is not taken over: the saved session is retired and its waiting Hello is void (a live module
        then takes a new run id, and that one waits)."""
        self._switch = self._handback = self._planner_issued = None
        if self._saved_session is not None:
            self._waiting.pop(self._saved_session, None)
            self._retired.append(
                self._saved_session
            )  # named in the status: the module ends that run
            self._saved_session = None

    def _timers(self, now: float) -> None:
        for session, (_, seen) in list(self._waiting.items()):
            if now - seen > self._lost_after_s:
                del self._waiting[session]
        if (
            self._engage_at is not None
            and not self._engage_faulted
            and now - self._engage_at > ENGAGE_CONFIRM_S
        ):
            self._engage_faulted = True
            self._fault_now("engage not confirmed in 5 s")
        if (
            self._switch is not None
            and not self._switch.faulted
            and now - self._switch.issued_at > self._switch_confirm_s
        ):
            self._switch.faulted = True
            self._fault_now(
                f"POSE switch not confirmed in {self._switch_confirm_s:g} s (still sending)"
            )
        hb = self._handback
        if (
            hb is not None
            and hb.command_at is not None
            and not hb.faulted
            and now - hb.command_at > self._switch_confirm_s
        ):
            hb.faulted = True
            self._fault_now(
                f"PLANNER switch not confirmed in {self._switch_confirm_s:g} s (still sending)"
            )

    def _stalled(self, now: float, gap: float) -> None:
        """This console did not tick for longer than the module-loss deadline. Nothing moves on its return: a recovery
        (one that runs, or the one the loss check starts now) holds for the whole countdown from this tick, also one
        that was already lowering. A hold with no limit (`h`) stays."""
        self._returned_at = now
        self._event(
            f"CONSOLE STALLED for {gap:.2f} s: holding"
            + ("; the countdown starts again" if self._rec or self._accepted else "")
        )
        rec = self._rec
        if rec is not None:
            rec.go, rec.announced = False, None
            rec.deadline = max(rec.deadline, now + self._countdown_s)
        if self._handback is not None and self._handback.command_at is None:
            # A hand-back that has not commanded PLANNER yet does not go on over a stall, also not the module's own
            # (the stall retires the module in this tick). The recovery starts it again after the countdown or `l`.
            self._abort_handback()

    @property
    def issuing(self) -> bool:
        """This tick's packets hold the first mode command of a switch (POSE, or PLANNER of a hand-back)."""
        hb = self._handback
        return (self._switch is not None and self._switch.issued_at == self._now) or (
            hb is not None and hb.command_at == self._now
        )

    def _checkpoint(self) -> dict[str, Any]:
        """A copy of the whole state. Not copied (never changed in place by the packets' decision): the feedback
        messages, the telemetry gate and the executed frames."""
        same = (self._fb, self._last_raw, self._gate, *self.executed)
        state = {k: v for k, v in self.__dict__.items() if k != "_undo"}
        return copy.deepcopy(state, {id(v): v for v in same})

    def refused(self, written: Sequence[Action], late_s: float | None) -> None:
        """The console wrote only `written` of this tick's packets, in order, and refused the next one. The decision
        of this tick is taken back as a whole: the state is the one before the packets were decided (the switch, the
        hand-back, the recovery and its commander, the hold history, the acknowledgements, the events: everything).
        What the inputs of this tick did (feedback, messages, keys, a stop) stays. Then only what was really written
        is noted: a pose packet is the last packet sent, a hold is in the hold history. A mode command is the last
        packet of a tick, so a refused tick never wrote one.

        `late_s`: the write would have come so long after this tick's clock (over `SEND_LATE_S`): the console-stall
        rule applies. None: SPACE came right before the first mode command of a switch (the next tick stops)."""
        now, kind = self._now, self._last_kind
        self.__dict__.update(self._undo)
        for action in written:
            if action[0] == "pose":
                self._last_pose, self._last_kind = (
                    PosePacket(tuple(action[1]), tuple(action[2])),
                    kind,
                )
            elif action[0] == "planner":
                self._history.remember(action[2], now)
        if late_s is not None:
            self._stalled(now + late_s, late_s)
        else:
            self._event("SPACE before the mode command: the command was not written")

    # ---- relay messages ---------------------------------------------------------------------------------------

    def _receive(self, msg: Hello | Control | Frame, now: float) -> None:
        if msg.console_run != self._id or msg.session in self._retired:
            return
        if isinstance(msg, Hello):
            if msg.session == self._accepted:
                self._last_msg_at = now
            else:
                if msg.session not in self._waiting:
                    self._event(f"module session {msg.session} waits: press a to accept")
                self._waiting[msg.session] = (msg, now)
            return
        if msg.session != self._accepted:
            return
        self._last_msg_at = now
        if isinstance(msg, Control):  # its stop request was applied at the start of the tick
            if msg.release is not None:
                self._release(msg.release[0], msg.release[1])
            if msg.trial_started is not None:
                self._event(f"trial {msg.trial_started} started")
        else:
            self._on_frame(msg, now)

    def _release(self, freeze_id: str, cancel_seq: int | None) -> None:
        if self._freeze_id is None or freeze_id != self._freeze_id:
            return  # stale, or already applied
        if cancel_seq is not None:
            self._cancel(cancel_seq)
        if self._rebase_wait and self._frame is None:
            if not self._idle_release_ok(cancel_seq):
                self._pending_release = True  # applied together with the first rebased frame
                self._event("release waits for the first rebased frame")
                return
            self._rebase_wait = False  # confirmed PLANNER, idle controller: nothing to wait for
        self._clear_freeze()

    def _idle_release_ok(self, cancel_seq: int | None) -> bool:
        if self._mode != "planner":
            return False
        snap = self._hello_snapshot
        return cancel_seq is not None or snap is None or snap.phase in ("IDLE", "COMPLETED")

    def _cancel(self, seq: int) -> None:
        """Every frame up to `seq` is retired for good; reported as dropped at once, whether it arrived or not. Up
        to: a release carries the module's highest open cancellation, and an older frame may still wait here."""
        self._cancelled.add(seq)
        self._dropped_seq = seq
        self._bump(seq)
        if self._frame is not None and self._frame.seq <= seq:
            self._frame = None
        hb = self._handback
        if (
            hb is not None
            and hb.frame is not None
            and hb.frame.seq <= seq
            and hb.command_at is None
        ):
            self._handback = None
        self._event(f"frame {seq} cancelled")

    def _bump(self, seq: int) -> None:
        self._high = seq if self._high is None else max(self._high, seq)

    def _on_frame(self, frame: Frame, now: float) -> None:
        seq = frame.seq
        if seq in self._cancelled or (self._high is not None and seq <= self._high):
            return  # a retry of a frame already executed or dropped
        pending = self._frame or (self._handback.frame if self._handback is not None else None)
        if pending is not None:
            if seq != pending.seq:
                self._event(f"frame {seq} ignored: frame {pending.seq} is not executed yet")
                if frame.freeze is not None:
                    # The module's freeze report cannot take the slot, but its freeze counts. The waiting frame
                    # keeps its rules; the resume cancels through the report's sequence.
                    self._latch("guard", f"module: {frame.freeze}")
            return
        self._frame = frame
        self._frame_at = self._last_frame_at = now
        if self._pending_release:
            self._pending_release = False
            self._clear_freeze()
        if frame.freeze is not None:
            self._latch("guard", f"module: {frame.freeze}")

    def _check_loss(self, now: float) -> None:
        if self._accepted is None or self._rec is not None:
            return
        if now - self._last_msg_at > self._lost_after_s:
            self._lose(now, f"no message for {self._lost_after_s:g} s")
        elif self._driving() and now - self._last_frame_at > self._lost_after_s:
            self._lose(now, f"no new frame for {self._lost_after_s:g} s in POSE (stalled)")

    def _retire(self, why: str) -> None:
        if self._accepted is not None:
            self._retired.append(self._accepted)
            self._retired_at = self._now
            self._event(f"session {self._accepted} retired: {why}")
        self._accepted = None
        self._frame = None
        self._pending_release = False
        if self._handback is not None and self._handback.command_at is None:
            self._handback = None

    # ---- keys -------------------------------------------------------------------------------------------------

    def _key_e(self, now: float) -> bool:
        if self._in_window(now):
            self._event("e refused: the console restarted less than 5.5 s ago")
            return False
        if self._engage_at is not None and not self._engage_faulted:
            self._event("e refused: an engage is outstanding (PLANNER not confirmed yet)")
            return False
        if self._last_fb_at is None and not self._restart and self._engage_at is None:
            return True  # never saw feedback since this console started, and sent no engage
        silence = math.inf if self._last_fb_at is None else now - self._last_fb_at
        if silence <= FEEDBACK_MAX_AGE_S:
            if self._last_raw is not None and planner_active(self._last_raw):
                self._event("e: already engaged (PLANNER)")
            else:
                self._event("e refused: the deploy is in control and not in PLANNER")
            return False
        if silence < ENGAGE_SILENCE_S:
            self._event(
                f"e refused: deploy feedback stopped {silence:.1f} s ago; wait for 3 s of silence"
            )
            return False
        if self._ask_at is not None and now - self._ask_at <= ENGAGE_SILENCE_S:
            self._ask_second = True
        else:
            self._ask_at, self._ask_second, self._ask_word = now, False, False
            self._event(
                "no deploy feedback for 3 s: deploy restarted? press e again within 3 s and type "
                f"'{RESTART_WORD}' + Enter"
            )
            return False
        return self._maybe_engage()

    def _word(self, word: str, now: float) -> bool:
        if word.strip() != RESTART_WORD:
            return False
        if self._ask_at is None:
            self._event(f"'{RESTART_WORD}': no engage request open")
            return False
        self._ask_word = True
        return self._maybe_engage()

    def _maybe_engage(self) -> bool:
        if self._ask_second and self._ask_word:
            return True
        if self._ask_second:
            self._event(f"type '{RESTART_WORD}' + Enter to engage")
        return False

    def _engage(self, now: float) -> None:
        """Retire the session and any pending switch first, so no retry of an old switch meets the engage."""
        self._retire("engage")
        self._void_before_engage()
        self._rec = None
        self._rebase_wait = False
        self._mode, self._engaged = "none", False
        self._engage_at, self._engage_faulted = now, False
        self._ask_at, self._ask_second, self._ask_word = None, False, False
        self._gate = TelemetryGate()
        self._fb = None
        self._deploy_restarted = False
        self._last_pose = self._last_hold = None
        self._last_kind = None
        self._history.clear()
        self._event("engage sent (start, PLANNER)")

    def _key_a(self, now: float) -> None:
        if self._in_window(now):
            self._event("a refused: the console restarted less than 5.5 s ago")
            return
        if self._deploy_restarted:
            self._event("a refused: the deploy restarted; engage first")
            return
        if not self._waiting:
            self._event("a: no module session waits")
            return
        hello = max((h for h, _ in self._waiting.values()), key=lambda h: h.run_started)
        same = hello.session == self._saved_session
        if not same and not (
            self._mode == "planner" or (not self._seen_control and not self._restart)
        ):
            self._event(
                "a refused: a new module run is accepted only in confirmed PLANNER or before engage"
            )
            return
        self._retire("another session accepted")
        del self._waiting[hello.session]
        self._accepted, self._accepted_run = hello.session, hello.run_started
        self._last_msg_at = self._last_frame_at = now
        self._executed_seq = self._dropped_seq = self._high = None
        self._cancelled.clear()
        self._snapshot = None
        self._hello_snapshot = hello.snapshot
        self._start_latch = False
        self._saved_session = None
        if same:
            # The module rebases on the deploy's packet; its first frame is applied together with the release.
            self._rebase_wait = True
            self._latch("human", "same module run after a console restart")
        else:
            self._rebase_wait = False
            if self._rec is not None:
                self._event("recovery ended: new module run accepted")
                self._rec = None
        self._event(f"session {hello.session} accepted")

    def _recovery_key(self, key: str, now: float) -> None:
        """Every key gets a line that is true about motion; `l` is never silent."""
        rec, hb = self._rec, self._handback
        if (
            key == "l"
            and rec is not None
            and hb is not None
            and hb.faulted  # commanded, and its deadline is over
            and (hb.gave_up or not self._hold_agrees(now))
        ):
            # In a recovery, PLANNER commanded, not confirmed after its deadline, and the hold disagrees or is gone (no
            # command goes out): `l` is the retry, from the start. The hold of this attempt gets no more sends and leaves the
            # history; then a new measured hold, then the command, under the same rules. Only on fresh feedback
            # that still reports POSE. A late confirmation of the first command is still taken (`_observe`).
            if not self._fresh(now) or self._fb is None or planner_active(self._fb):
                self._event("l refused: no fresh deploy feedback that reports POSE")
                return
            self._mode = "pose"
            rec.go, rec.paused = True, False
            self._handback = HandBack(self._new_episode(), None, None)
            self._event(
                f"l: the old hold expires ({self._hold_history_s:g} s), then a new measured hold and the "
                "PLANNER command"
            )
        elif rec is None:
            self._event(f"{key} ignored: no recovery runs (the module drives, or nothing was lost)")
        elif rec.no_snapshot:
            self._event(f"{key} refused: {self._hold_only()}; follow the way back")
        elif (waits := self._rec_waits(rec)) is None:
            self._event(
                f"{key} ignored: "
                + (
                    "nothing to lower; the console holds"
                    if rec.steps[rec.i][0] == "hold"
                    else "the hand-back to PLANNER runs (l retries it after its deadline if the hold disagrees)"
                )
            )
        elif key == "l":
            rec.go, rec.paused = True, False
            if rec.steps[rec.i][0] == "confirm_pose":
                self._event(
                    "l: the arm lowers when the deploy confirms POSE (the switch is still sent)"
                )
            else:
                self._event(f"{waits} now")
        elif rec.go and not rec.paused:
            self._event(f"{key} refused: the {waits} runs; SPACE stops")
        else:
            rec.deadline = math.inf if key == "h" else rec.deadline + self._countdown_s
            if self._freeze_cause == "human" or rec.paused:
                self._event(f"stopped: no automatic {waits}; l goes on")
            elif not math.isfinite(rec.deadline):
                self._event("holding with no limit: l goes on")
            else:
                self._event(
                    f"{self._countdown_s:g} s more: the {waits} starts in "
                    f"{max(0.0, rec.deadline - now):.0f} s"
                )

    def _rec_waits(self, rec: RecoveryState) -> str | None:
        """What the recovery still has to do at `l` or at the end of the countdown: "lowering" (the arm will move),
        "hand-back to PLANNER" (no motion left), or None: the console only holds, the end is reached, or an issued
        hand-back goes on by itself."""
        kind = rec.steps[rec.i][0]
        if rec.no_snapshot or kind == "hold" or (kind == "handback" and self._handback is not None):
            return None
        if any(s[0] in ("blend", "play") for s in rec.steps[rec.i :]):
            return "lowering"
        return "hand-back to PLANNER"

    def _hold_only(self) -> str:
        return (
            "no snapshot of the module"
            if self._snapshot is None
            else "the arm's place on the path is not known"
        ) + ": the console only holds"

    # ---- holds ------------------------------------------------------------------------------------------------

    def _encode(self, hold: PlannerHold) -> bytes | None:
        if self._fb is None:
            return None
        try:
            return encode_planner_hold(hold, self._fb)
        except ValueError:
            return None

    def _hold_packets(self, now: float) -> list[Action]:
        """The planner idle packet: the last hold again while it is in the history (sent in the last
        `hold_history_s`), else a freshly measured one. An old hold is never sent again."""
        hold, episode = self._last_hold, None
        if hold is None or hold not in self._history:
            if not self._fresh(now) or self._fb is None:
                return []
            try:
                hold = measured_hold(self._fb)
            except ValueError as exc:
                self._event(f"no measured hold: {exc}")
                return []
            self._last_hold, episode = hold, self._new_episode()
        packet = self._encode(hold)
        if packet is None:
            return []
        self._history.remember(hold, now, episode)
        return [("planner", packet, hold)]

    def _repeat(self, now: float) -> list[Action]:
        """No frame executed: the last executed packet again."""
        if self._last_kind == "hold":
            return self._hold_packets(now)
        if self._last_pose is not None:
            return [pose_action(self._last_pose)]
        return []

    def _repeat_pose(self) -> list[Action]:
        return [] if self._last_pose is None else [pose_action(self._last_pose)]

    # ---- sending ----------------------------------------------------------------------------------------------

    def _planner_time(self, now: float) -> bool:
        """PLANNER-time (the one definition): the newest fresh feedback reports PLANNER. The deploy ignores pose
        packets then, but it can use a buffered one as its first POSE token."""
        return self._fresh(now) and self._fb is not None and planner_active(self._fb)

    def _emit(self, now: float) -> list[Action]:
        """The packets of this tick. In PLANNER-time every pose packet carries the deploy's echoed token (the hands
        stay the frame's): the stance frames before a POSE switch, the switch tick and the pending ticks. So a packet
        the deploy has buffered when it enters POSE is its own token, even if the planner token moved after the
        module captured it. With no usable echo no token goes out that the deploy did not echo: an issued switch
        repeats its last packet (an echo), anything else sends no pose packet and keeps the packet of before (and
        its kind: the status reports what was sent last)."""
        before = self._last_pose, self._last_kind
        actions = self._packets(now)
        if self._last_pose is None or not self._planner_time(now):
            return actions
        if not any(a[0] == "pose" for a in actions):
            return actions
        echo = self._echo()
        if echo is None:
            if self._switch is not None:
                return actions
            self._last_pose, self._last_kind = (
                before  # nothing went out: the status reports the packet of before
            )
            return [a for a in actions if a[0] != "pose"]
        # A pending switch is confirmed by the echo, in POSE, of this last packet sent.
        self._last_pose = PosePacket(echo, self._last_pose.hands)
        return [pose_action(self._last_pose) if a[0] == "pose" else a for a in actions]

    def _packets(self, now: float) -> list[Action]:
        if self._deploy_restarted:
            return []
        self._frame_age(now)
        if self._in_window(now):
            return self._restart_stream(now)
        if self._rec is not None:
            return self._recovery_emit(now)
        if self._handback is not None:
            return self._handback_tick(now, halted=self._frozen or self._start_latch)
        if self._switch is not None:
            return self._switch_packets(now)
        if self._frame is not None and not self._frozen and not self._start_latch:
            if self._fresh(now):  # the telemetry gate applies to every frame
                return self._execute(self._frame, now)
            self._hold_back(f"frame {self._frame.seq}", _NO_FEEDBACK)  # `_frame_age` ends the wait
        if self._rebase_wait:
            self._echo_deploy(now)
        return self._repeat(now)

    def _frame_age(self, now: float) -> None:
        """The waiting frame's age, judged on every tick before anything can execute the frame: a frame that waited
        longer than a module may stall (for fresh feedback, for the deploy's echo, behind a pending switch, or over
        a short stall of this console) is refused, also on the tick its wait ends. Its motion is stale: fault, guard
        freeze; the module starts again from the last packet at `resume`. Under a stop (a freeze, the start latch)
        the time does not run: a release puts the frame to work, and the module cancels what it does not want."""
        frame = self._frame
        if frame is None:
            return
        if self._frozen or self._start_latch:
            self._frame_at = now
        elif now - self._frame_at > self._lost_after_s:
            why = self._held[1] if self._held and self._held[0] == f"frame {frame.seq}" else None
            self._refuse(
                frame,
                f"no fresh deploy telemetry for {self._lost_after_s:g} s"
                if why == _NO_FEEDBACK
                else "the deploy's echoed token stayed behind the last pose packet for "
                f"{self._lost_after_s:g} s (does the deploy take the pose packets?)"
                if why == _ECHO_BEHIND
                else f"it waited {now - self._frame_at:.1f} s (limit {self._lost_after_s:g} s)"
                + (" for the POSE confirmation" if self._switch is not None else ""),
            )

    def _restart_stream(self, now: float) -> list[Action]:
        """Two packets that cannot move the robot, from fresh feedback alone: the deploy's pose packet (this tick's
        echo) and the measured hold. The hold is measured once per restart window, from the first fresh feedback that
        gives a valid, encodable hold, and the same hold is sent on every later tick: re-measured every tick, a deploy
        in PLANNER would take each new hold and the arm would sink with its own sag. A failure to build the hold
        never stops the pose packet; the measurement is tried again on the next tick."""
        if not self._fresh(now) or self._fb is None:
            return []
        actions: list[Action] = []
        pose = deploy_pose(self._fb)
        if pose is not None:
            self._last_pose, self._last_kind = pose, "pose"
            actions.append(pose_action(pose))
        hold = self._restart_hold
        if hold is None:
            try:
                hold = measured_hold(self._fb)
            except ValueError:
                return actions
        packet = self._encode(hold)
        if packet is not None:
            self._restart_hold = self._last_hold = hold
            self._history.remember(hold, now, self._restart_episode)
            actions.append(("planner", packet, hold))
        return actions

    def _switch_packets(self, now: float) -> list[Action]:
        """The packets of an issued POSE switch, on its first tick and on every tick until it is confirmed: the last
        pose packet and the command. In PLANNER-time the packet's token is the deploy's echo (`_emit`); once the
        feedback reports POSE the last packet is repeated unchanged."""
        return [*self._repeat_pose(), ("mode", False)]

    def _echo(self) -> tuple[float, ...] | None:
        """The deploy's echoed token in the newest compatible feedback, when a pose packet may carry it (64 finite
        values within the token bound); it does not need the hand targets."""
        token = None if self._fb is None else echo_token(self._fb)
        if token is None or float(np.abs(token).max()) > TOKEN_ABS_MAX:
            return None
        return tuple(token.tolist())

    def _behind(self, token: Any, steps: int) -> bool:
        """Confirmed POSE only: `token` is more than `steps` slew steps from the deploy's newest echoed token, or
        there is no echo: the deploy did not take the last packets. The console then repeats its last packet, so a
        packet that does arrive moves the deploy's token by at most two slew steps (design "Pace", rule ii)."""
        if self._mode != "pose":
            return False
        echo = None if self._fb is None else echo_token(self._fb)
        return echo is None or (
            float(np.abs(np.asarray(token, np.float64) - echo).max())
            > steps * MAX_TOKEN_STEP + _SLEW_EPS
        )

    def _hold_back(self, what: str, why: str = _ECHO_BEHIND) -> None:
        """Says once that `what` waits (for the deploy's echo, or for fresh feedback)."""
        if self._held != (what, why):
            self._held = (what, why)
            self._event(f"{what} held: {why}")

    def _echo_deploy(self, now: float) -> None:
        """Before the first rebased frame: the packet of the mode the feedback reports."""
        if not self._fresh(now) or self._fb is None:
            return
        if self._mode == "pose":
            pose = deploy_pose(self._fb)
            if pose is not None:
                self._last_pose, self._last_kind = pose, "pose"
        elif self._mode == "planner":
            self._last_kind = "hold"

    def _ack(self, frame: Frame) -> None:
        self._executed_seq = frame.seq
        self._bump(frame.seq)
        self._snapshot = frame.snapshot
        self._rebase_wait = False
        self.executed.append(frame)
        del self.executed[:-EXECUTED_KEPT]

    def _refuse(self, frame: Frame, reason: str) -> None:
        self._frame = None
        self._dropped_seq = frame.seq
        self._bump(frame.seq)
        self._fault_now(f"frame {frame.seq} refused: {reason}")

    def _pose_ok(self, frame: Frame, pose: PosePacket) -> bool:
        """False: the frame's pose packet is not sent in this tick. It is refused (bound, slew), or it waits because
        the deploy's echo is behind."""
        token = np.asarray(pose.token, np.float64)
        if float(np.abs(token).max()) > TOKEN_ABS_MAX:
            self._refuse(frame, f"|token| above {TOKEN_ABS_MAX}")
            return False
        # Every pose packet is at most one slew step from the last one sent (after a restart: from the deploy's
        # echoed packet). In PLANNER-time the deploy ignores pose packets and `_emit` sends its echo: no check.
        if self._last_pose is not None and not self._planner_time(self._now):
            step = float(np.abs(token - np.asarray(self._last_pose.token, np.float64)).max())
            if step > MAX_TOKEN_STEP + _SLEW_EPS:
                self._refuse(
                    frame,
                    f"token slew: {step:.3f} from "
                    + ("the deploy's packet" if self._rebase_wait else "the last pose packet sent")
                    + f" (limit {MAX_TOKEN_STEP})",
                )
                return False
        if self._behind(token, 2):
            self._hold_back(f"frame {frame.seq}")  # it waits (no stall); `_frame_age` ends the wait
            return False
        self._held = None
        return True

    def _execute(self, frame: Frame, now: float) -> list[Action]:
        """The waiting frame's packets (with fresh telemetry, not frozen)."""
        request = frame.mode_request
        if request == "pose" and self._mode == "pose":
            request = None  # the deploy already reports POSE: skip the request
        if request == "pose":
            if self._mode != "planner" or frame.pose is None:
                self._refuse(
                    frame,
                    f"POSE switch requested in mode {self._mode}"
                    if frame.pose
                    else "POSE switch without a pose packet",
                )
                return self._repeat(now)
            if not self._pose_ok(frame, frame.pose):
                return self._repeat(now)
            if self._fb is None or (planner_active(self._fb) and self._echo() is None):
                self._refuse(frame, "POSE switch without a usable token echo from the deploy")
                return self._repeat(now)
            self._frame = None
            self._switch = PoseSwitch(now, self._gate.index)
            self._mode = "pending_pose"
            self._last_pose, self._last_kind = frame.pose, "pose"
            self._ack(frame)  # acknowledged only with its mode command
            self._event(f"POSE switch issued (frame {frame.seq})")
            return self._switch_packets(now)
        if request == "planner":
            if (
                self._mode == "planner"
            ):  # the deploy already reports PLANNER: skip the request and its hold
                self._frame = None
                self._ack(frame)
                return self._repeat(now)
            if self._mode != "pose" or frame.planner_hold is None:
                self._refuse(
                    frame,
                    "hand-back refused: "
                    + ("no hold" if frame.planner_hold is None else f"mode {self._mode}"),
                )
                return self._repeat(now)
            if self._encode(frame.planner_hold) is None:
                self._refuse(frame, "hand-back refused: the hold cannot be encoded")
                return self._repeat(now)
            if frame.pose is not None:  # the hand-back blend's last tick goes out with the hold
                if not self._pose_ok(frame, frame.pose):
                    return self._repeat(now)
                self._last_pose, self._last_kind = frame.pose, "pose"
            self._frame = None
            self._handback = HandBack(self._new_episode(), frame.planner_hold, frame)
            return self._handback_tick(now, halted=False)
        if frame.pose is not None:
            if not self._pose_ok(frame, frame.pose):
                return self._repeat(now)
            self._frame = None
            self._last_pose, self._last_kind = frame.pose, "pose"
            self._ack(frame)
            return [pose_action(frame.pose)]
        self._frame = None
        self._ack(frame)
        return self._repeat(now)

    # ---- hand-back: hold first, PLANNER command under agreement -------------------------------------------------

    def _abort_handback(self) -> None:
        """Before its PLANNER command: the module frame waits again (a resume cancels it and measures anew)."""
        hb, self._handback = self._handback, None
        if hb is not None and hb.frame is not None:
            self._frame = hb.frame

    def _handback_tick(self, now: float, *, halted: bool) -> list[Action]:
        hb = self._handback
        assert hb is not None
        if hb.command_at is None:
            if halted:
                self._abort_handback()
                return self._repeat_pose()
            if hb.started_at is not None and now - hb.started_at > self._agreement_limit_s:
                # Judged before the feedback's freshness: the wait also ends when the feedback stopped.
                self._abort_handback()
                if self._rec is not None:
                    self._rec.paused = True
                self._fault_now(
                    f"no hold agreement in {self._agreement_limit_s:g} s: POSE is held"
                    + ("; l tries again" if self._rec is not None else "")
                )
                return self._repeat_pose()
            if not self._fresh(now) or self._fb is None:
                return self._repeat_pose()
            if hb.started_at is None:
                if self._history.other_disagrees(hb.episode, self._fb):
                    return (
                        self._repeat_pose()
                    )  # an older hold disagrees: wait until it left the history
                hold = hb.hold
                if hold is None:
                    try:
                        hold = measured_hold(self._fb)
                    except ValueError as exc:
                        self._handback_failed(f"no measured hold: {exc}")
                        return self._repeat_pose()
                if not self._history.agrees(
                    hold, self._fb
                ):  # e.g. measured before the frame waited
                    self._handback_failed("the hold disagrees with the joints measured now")
                    return self._repeat_pose()
                packet = self._encode(hold)
                if packet is None:
                    self._handback_failed("the hold cannot be encoded")
                    return self._repeat_pose()
                hb.hold, hb.started_at = hold, now
                self._history.remember(hold, now, hb.episode)
                self._event("hand-back: hold sent; PLANNER command next, under the hold agreement")
                return [*self._repeat_pose(), ("planner", packet, hold)]
        newest = self._history.newest()
        packet = None if newest is None else self._encode(newest)
        actions: list[Action] = [] if hb.command_at is not None else self._repeat_pose()
        if newest is not None and packet is not None:
            self._history.remember(newest, now)
            actions.append(("planner", packet, newest))
        agree = self._hold_agrees(now)
        if hb.gave_up or (hb.faulted and not agree):
            # After the switch deadline, and no command goes out: the hold disagrees with the joints, or no hold is
            # left in the history (this console stalled). One way on for both; nothing is retried by itself, also
            # not when the agreement comes back: the command of this attempt is given up for good.
            agree, hb.gave_up = False, True
            if (
                self._rec is None
                and self._fresh(now)
                and self._fb is not None
                and not planner_active(self._fb)
            ):
                # The module is there: this attempt ends as a hand-back refused before its command does. POSE is
                # held under a guard freeze; the module's resume sends a new hand-back with a fresh hold. A late
                # confirmation of the command is still taken (`_observe`).
                self._handback, self._mode = None, "pose"
                self._fault_now(
                    "PLANNER is not confirmed and the hold disagrees with the joints: POSE is held; resume "
                    "sends a new hand-back"
                )
                return self._repeat_pose()
            if self._rec is not None and not hb.said:
                hb.said = True
                self._event(
                    "PLANNER is not confirmed and the hold disagrees with the joints (or no hold is left): no "
                    "PLANNER command is sent; l measures the hold again"
                )
        if agree:
            actions.append(("mode", True))
            if hb.command_at is None:
                hb.command_at, hb.index_before = now, self._gate.index
                self._planner_issued = -1 if self._gate.index is None else self._gate.index
                self._mode = "pending_planner"
                if hb.frame is not None:
                    self._ack(hb.frame)
                self._event("PLANNER command issued")
        return actions

    def _hold_agrees(self, now: float) -> bool:
        """The PLANNER command may go out: a hold is in the history and can be encoded, the feedback is fresh, and
        every hold in the history agrees with the measured joints."""
        newest = self._history.newest()
        return (
            newest is not None
            and self._encode(newest) is not None
            and self._fresh(now)
            and self._history.all_agree(self._fb)
        )

    def _handback_failed(self, reason: str) -> None:
        hb, self._handback = self._handback, None
        if hb is not None and hb.frame is not None:
            self._refuse(hb.frame, f"hand-back refused: {reason}")
        else:
            if self._rec is not None:
                self._rec.paused = True
            self._fault_now(
                f"hand-back failed: {reason}" + ("; l tries again" if self._rec is not None else "")
            )

    # ---- recovery ---------------------------------------------------------------------------------------------

    def _lose(self, now: float, why: str) -> None:
        self._event(f"MODULE LOST: {why}")
        self._retire("module lost")
        mode, confirmed = {
            "planner": ("planner", True),
            "pending_planner": ("planner", False),
            "pose": ("pose", True),
            "pending_pose": ("pose", False),
        }.get(self._mode, ("none", True))
        token = np.asarray(self._last_pose.token if self._last_pose else np.zeros(64), np.float32)
        hands = np.asarray(self._last_pose.hands if self._last_pose else np.zeros(14), np.float32)
        steps = plan(self._snapshot, token, hands, mode, confirmed, self._ready, self._slow)
        if steps[-1][0] != "hold":  # the end: keep sending the measured hold (or the last packet)
            steps.append(HOLD)
        commander = PoseCommander(MAX_TOKEN_STEP)
        commander.start(token, hands)
        # POSE and no step that moves or switches: the console cannot lower from here (no snapshot of the module, or
        # the arm's place on the path is not known). It only holds, and says so; `l` is refused.
        no_snapshot = mode == "pose" and all(s[0] in ("hold", "confirm_pose") for s in steps)
        self._rebase_wait = False
        since = max(
            self._last_msg_at, self._returned_at
        )  # after a stall of the console: from its return
        self._rec = RecoveryState(steps, since + self._countdown_s, commander, no_snapshot)
        if no_snapshot:
            self._event(f"{self._hold_only()} (l refused); way back: case out, O")
        elif steps[0][0] == "hold":
            self._event("the deploy holds in PLANNER: nothing to lower")

    def _recovery_emit(self, now: float) -> list[Action]:
        rec = self._rec
        assert rec is not None
        # The lines: one steady line under a human stop (no countdown then); no line when nothing waits for the
        # countdown (the console only holds, the end is reached, or an issued hand-back goes on by itself).
        waits = self._rec_waits(rec)
        if waits and not rec.go and now >= rec.deadline and self._freeze_cause != "human":
            rec.go = True
            self._event(f"countdown over: {waits}")
        if waits is None:
            pass
        elif self._freeze_cause == "human" or rec.paused:
            if (not rec.go or rec.paused) and rec.announced != -1:
                rec.announced = -1
                self._event(f"stopped: no automatic {waits}; l goes on")
        elif not rec.go and math.isfinite(rec.deadline):
            left = max(0, math.ceil(rec.deadline - now))
            if left != rec.announced and (left % 10 == 0 or left <= 10):
                rec.announced = left
                self._event(
                    (
                        "remove the case; the arm goes down"
                        if waits == "lowering"
                        else f"the {waits} starts"
                    )
                    + f" in {left} s (l now, + 60 s more, h hold)"
                )
        if self._switch is not None:
            return self._switch_packets(now)
        while True:
            step = rec.steps[rec.i]
            if step[0] == "confirm_pose":
                if self._mode != "pose":
                    return self._repeat(now)
                rec.i += 1
            elif step[0] == "hold":
                return self._hold_packets(now) if self._mode == "planner" else self._repeat_pose()
            elif step[0] in ("blend", "play"):
                return self._recovery_motion(now)
            elif self._handback is not None:  # "handback": an issued switch goes on; else a new one
                return self._handback_tick(now, halted=rec.paused)
            elif self._mode == "planner":
                rec.i += 1
            elif not rec.go or rec.paused:
                return self._repeat_pose()
            else:
                self._handback = HandBack(self._new_episode(), None, None)

    def _recovery_motion(self, now: float) -> list[Action]:
        rec = self._rec
        assert rec is not None
        if not rec.go or rec.paused:
            return self._repeat_pose()
        if not self._fresh(now):  # the telemetry gate applies: hold, do not move
            self._hold_back("lowering", _NO_FEEDBACK)
            return self._repeat_pose()
        if rec.loaded_end is None:
            if (
                self._last_pose is not None
            ):  # start from the last packet sent (a pending switch may have moved it)
                rec.commander.rebase(self._last_pose.token, self._last_pose.hands)
            j = rec.i
            while j < len(rec.steps) and rec.steps[j][0] in ("blend", "play"):
                step = rec.steps[j]
                if step[0] == "blend":
                    rec.commander.blend_to(step[1], step[2], step[3], step[4])
                elif step[0] == "play":
                    rec.commander.play(step[1], step[2], step[3])
                j += 1
            rec.loaded_end = j
        ahead = copy.deepcopy(
            rec.commander
        )  # the proposed step: taken only if the deploy's echo is near it
        token, hands, _label = ahead.tick(now)
        if self._behind(
            token, 2
        ):  # over two slew steps from the echo, or no echo: no motion (the last packet again)
            self._hold_back("lowering")
            return self._repeat_pose()
        self._held = None
        rec.commander = ahead
        self._last_pose = PosePacket(tuple(float(v) for v in token), tuple(float(v) for v in hands))
        self._last_kind = "pose"
        if not rec.commander.busy:
            rec.i, rec.loaded_end = rec.loaded_end, None
        return [pose_action(self._last_pose)]
