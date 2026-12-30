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

"""Parts of the key console's core that need none of its state: the action types, `console_state.json`, the
records of a switch, a hand-back and a recovery, and the history of the holds the console sent."""

from collections.abc import Mapping
from dataclasses import dataclass
import json
import os
from pathlib import Path
import tempfile
from typing import Any, Literal

import numpy as np

from dimos.robot.unitree.g1.handover.loop_motion import PoseCommander
from dimos.robot.unitree.g1.handover.planner_hold import G1_UPPER_BODY_JOINT_INDICES, PlannerHold
from dimos.robot.unitree.g1.handover.recovery import Step
from dimos.robot.unitree.g1.handover.relay import Frame, PosePacket
from dimos.robot.unitree.g1.handover.telemetry import numbers

MAX_TOKEN_STEP = 0.05  # token slew per tick (global constraint)
ENGAGE_SILENCE_S = 3.0  # engage table: feedback gone for 3 s; the second `e` within 3 s
ENGAGE_CONFIRM_S = 5.0  # engaged when PLANNER shows within 5 s
EXECUTED_KEPT = 50
STATE_FILE = "console_state.json"
RESTART_WORD = "restarted"
_SLEW_EPS = 1e-5

PoseAction = tuple[Literal["pose"], tuple[float, ...], tuple[float, ...]]
ModeAction = tuple[Literal["mode"], bool]
EngageAction = tuple[Literal["engage"]]
PlannerAction = tuple[Literal["planner"], bytes, PlannerHold]
Action = PoseAction | ModeAction | EngageAction | PlannerAction
Feedback = tuple[dict[str, Any], bytes, float]
QuitCheck = Literal["ok", "confirm", "refused"]


# ---- console_state.json (read and written by the console process, not by the core) ------------------------------


def load_console_state(directory: Path | str) -> dict[str, Any] | None:
    """The saved state of the last console in this relay folder, or None (absent or unreadable)."""
    try:
        data = json.loads((Path(directory) / STATE_FILE).read_text())
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def save_console_state(directory: Path | str, state: Mapping[str, Any]) -> None:
    """Atomic: a temporary file, fsync, rename."""
    directory = Path(directory)
    fd, tmp = tempfile.mkstemp(dir=directory, prefix=".console_state.", suffix=".tmp")
    try:
        with os.fdopen(fd, "w") as f:
            json.dump(dict(state), f)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, directory / STATE_FILE)
    except BaseException:
        Path(tmp).unlink(missing_ok=True)
        raise


# ---- internal state ---------------------------------------------------------------------------------------------


@dataclass
class SentHold:
    """A hold the console sent; it stays in the history until `history_s` after its last send."""

    hold: PlannerHold
    episode: int
    at: float


@dataclass
class PoseSwitch:
    issued_at: float
    index_before: int | None
    faulted: bool = False


@dataclass
class HandBack:
    """The hold-before-command order of one hand-back attempt (a module frame, or the console's recovery)."""

    episode: int
    hold: PlannerHold | None  # the first hold; None: the console measures it when it starts
    frame: Frame | None  # the module's hand-back frame, acknowledged with the first PLANNER command
    started_at: float | None = None  # first hold sent
    command_at: float | None = None  # first PLANNER command sent
    index_before: int | None = None
    faulted: bool = False
    gave_up: bool = (
        False  # after the switch deadline no command could go out: none goes out any more
    )
    said: bool = False  # the console said so (in a recovery, where `l` is the retry)


@dataclass
class RecoveryState:
    steps: list[Step]
    deadline: float
    commander: PoseCommander
    no_snapshot: bool
    i: int = 0
    go: bool = False
    paused: bool = False
    loaded_end: int | None = None
    announced: int | None = None


def pose_action(p: PosePacket) -> PoseAction:
    return ("pose", p.token, p.hands)


def echo_token(fb: Mapping[str, Any]) -> np.ndarray | None:
    """The deploy's echoed token (`token_state`): 64 finite numbers, or None. It needs no other field."""
    return numbers(fb.get("token_state"), 64)


def deploy_pose(fb: Mapping[str, Any]) -> PosePacket | None:
    """The deploy's current packet: `token_state` and this tick's hand targets."""
    token = echo_token(fb)
    left, right = (numbers(fb.get(f"{side}_hand_q_target"), 7) for side in ("left", "right"))
    if token is None or left is None or right is None:
        return None
    return PosePacket(tuple(token.tolist()), (*left.tolist(), *right.tolist()))


class HoldHistory:
    """Every hold the console sent in the last `span_s` seconds (from any source), with the hand-back attempt
    ("episode") it was sent for. A hold sent again is refreshed: it leaves the history `span_s` after its last send."""

    def __init__(self, span_s: float, agreement_rad: float) -> None:
        self.span_s, self.agreement_rad = span_s, agreement_rad
        self.entries: list[SentHold] = []

    def expire(self, now: float) -> None:
        self.entries = [s for s in self.entries if now - s.at <= self.span_s]

    def clear(self) -> None:
        self.entries.clear()

    def remember(self, hold: PlannerHold, now: float, episode: int | None = None) -> None:
        """Refresh `hold` (and move it to `episode` when given), or add it."""
        for sent in self.entries:
            if sent.hold == hold:
                sent.at = now
                if episode is not None:
                    sent.episode = episode
                return
        self.entries.append(SentHold(hold, 0 if episode is None else episode, now))

    def __contains__(self, hold: PlannerHold) -> bool:
        return any(s.hold == hold for s in self.entries)

    def newest(self) -> PlannerHold | None:
        return max(self.entries, key=lambda s: s.at).hold if self.entries else None

    def agrees(self, hold: PlannerHold, fb: Mapping[str, Any] | None) -> bool:
        """The joints measured in `fb` (17 upper body, 14 hands) are within `agreement_rad` of the hold's encoded
        (float32) targets."""
        fb = fb or {}
        body = numbers(fb.get("body_q_measured_motor"), 29)
        left, right = (numbers(fb.get(f"{side}_hand_q_measured"), 7) for side in ("left", "right"))
        if body is None or left is None or right is None:
            return False
        measured = np.concatenate([body[G1_UPPER_BODY_JOINT_INDICES], left, right])
        target = np.asarray(hold.upper_body + hold.left_hand + hold.right_hand, np.float32)
        return (
            measured.shape == target.shape
            and float(np.abs(measured - target.astype(np.float64)).max()) <= self.agreement_rad
        )

    def all_agree(self, fb: Mapping[str, Any] | None) -> bool:
        return all(self.agrees(s.hold, fb) for s in self.entries)

    def other_disagrees(self, episode: int, fb: Mapping[str, Any] | None) -> bool:
        """A hold of another source (restart stream, earlier recovery or hand-back) disagrees with the joints."""
        return any(s.episode != episode and not self.agrees(s.hold, fb) for s in self.entries)
