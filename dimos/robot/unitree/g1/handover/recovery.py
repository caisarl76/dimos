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

"""The console's recovery plan when the module dies (design, "Recovery when the module dies").

`plan` turns the snapshot of the last executed frame, the last executed packet and the console's own mode state into
steps for the console's recovery commander. Every blend gets `slow` times its ticks, and every recorded row is held for
`slow` ticks with linear steps to the next row (`slow_rows`). The token slew limit is the commander's (0.05).
"""

from typing import Any, Literal

import numpy as np

from dimos.robot.unitree.g1.handover.loop_control import (
    BLEND_TICKS,
    HANDBACK_TICKS,
    STANCE_HOLD_TICKS,
    TRIAL_STAGES,
)
from dimos.robot.unitree.g1.handover.loop_motion import ReadyPose
from dimos.robot.unitree.g1.handover.relay import Snapshot

BlendStep = tuple[Literal["blend"], np.ndarray, np.ndarray, int, str]
PlayStep = tuple[Literal["play"], np.ndarray, np.ndarray, str]
Step = (
    BlendStep
    | PlayStep
    | tuple[Literal["handback"]]
    | tuple[Literal["confirm_pose"]]
    | tuple[Literal["hold"]]
)
HOLD: tuple[Literal["hold"]] = ("hold",)
HANDBACK: tuple[Literal["handback"]] = ("handback",)
CONFIRM_POSE: tuple[Literal["confirm_pose"]] = ("confirm_pose",)
# A path segment: (kind, label, target token or rows, target hands or rows, base ticks)
_Segment = tuple[str, str, np.ndarray, np.ndarray, int]


def slow_rows(rows: Any, k: int) -> np.ndarray:
    """`len(rows) * k` rows: row i is the start of k linear steps to row i+1; the last row is held k ticks."""
    rows = np.asarray(rows, np.float32)
    if k < 1 or rows.ndim != 2 or len(rows) == 0:
        raise ValueError(
            f"slow_rows needs [T, D] rows with T > 0 and k >= 1, got {rows.shape}, {k}"
        )
    following = np.vstack([rows[1:], rows[-1:]])
    weights = (np.arange(k, dtype=np.float32) / np.float32(k))[None, :, None]
    out = rows[:, None, :] + weights * (following - rows)[:, None, :]
    return np.asarray(out.reshape(len(rows) * k, rows.shape[1]), np.float32)


def _tile(vector: Any, n: int) -> np.ndarray:
    return np.tile(np.asarray(vector, np.float32), (n, 1))


def _raise_path(ready: ReadyPose) -> list[_Segment]:
    """`LoopController.raise_` from the stance to READY."""
    return [
        ("blend", "to raise start", ready.raise_tokens[0], ready.raise_hands[0], BLEND_TICKS),
        ("play", "raise", ready.raise_tokens, ready.raise_hands, len(ready.raise_tokens)),
        ("blend", "to ready", ready.token, ready.hands, BLEND_TICKS),
    ]


def _lower_path(ready: ReadyPose, planner: np.ndarray, stance_hands: np.ndarray) -> list[_Segment]:
    """`LoopController.end` from READY to the hand-back blend's end (the stance token is the planner token)."""
    zero = np.zeros(14, np.float32)
    return [
        ("blend", "to lower start", ready.lower_tokens[0], ready.lower_hands[0], BLEND_TICKS),
        ("play", "lower", ready.lower_tokens, ready.lower_hands, len(ready.lower_tokens)),
        ("blend", "blend out", planner, stance_hands, BLEND_TICKS),
        (
            "play",
            "hold rest",
            _tile(planner, STANCE_HOLD_TICKS),
            _tile(stance_hands, STANCE_HOLD_TICKS),
            STANCE_HOLD_TICKS,
        ),
        ("blend", "handback blend", planner, zero, HANDBACK_TICKS),
    ]


def _steps(segments: list[_Segment], slow: int) -> list[Step]:
    out: list[Step] = []
    for kind, label, tokens, hands, ticks in segments:
        if kind == "blend":
            out.append(
                (
                    "blend",
                    np.asarray(tokens, np.float32),
                    np.asarray(hands, np.float32),
                    ticks * slow,
                    label,
                )
            )
        else:
            out.append(("play", slow_rows(tokens, slow), slow_rows(hands, slow), label))
    return out


def _rest(
    segments: list[_Segment],
    cursor: tuple[str, int, int] | None,
    last_token: np.ndarray,
    last_hands: np.ndarray,
    slow: int,
) -> list[Step] | None:
    """The rest of `segments` from the frame `cursor` points at; [] when the cursor is None (the path played out); None
    when the cursor names no segment of the path (unknown position: the caller holds).

    A cut blend becomes a blend from the last executed packet to its target over its ticks left (times `slow`); a cut
    recording goes on from its next row, with the last executed packet as the start of the first slow step."""
    if cursor is None:
        return []
    label, index, length = cursor
    at = next((n for n, seg in enumerate(segments) if seg[1] == label), None)
    if at is None or segments[at][4] != length or not 0 <= index < length:
        return None
    kind, _, tokens, hands, ticks = segments[at]
    head: Step
    if kind == "blend":
        head = (
            "blend",
            np.asarray(tokens, np.float32),
            np.asarray(hands, np.float32),
            (ticks - index) * slow,
            label,
        )
    else:
        rows_t = np.vstack(
            [np.asarray(last_token, np.float32)[None], np.asarray(tokens, np.float32)[index:]]
        )
        rows_h = np.vstack(
            [np.asarray(last_hands, np.float32)[None], np.asarray(hands, np.float32)[index:]]
        )
        head = ("play", slow_rows(rows_t, slow)[1:], slow_rows(rows_h, slow)[1:], label)
    return [head, *_steps(segments[at + 1 :], slow)]


def plan(
    snapshot: Snapshot | None,
    last_token: Any,
    last_hands: Any,
    mode: str,
    switch_confirmed: bool,
    ready: ReadyPose,
    slow: int,
) -> list[Step]:
    """The recovery table. `mode` is the mode the console sent last (`planner`, `pose`, else none);
    `switch_confirmed` says whether the deploy confirmed it. Unknown positions only hold."""
    if mode == "planner":
        # PLANNER switch issued, not confirmed: measured hold every tick, confirm. Else: keep the measured hold.
        return [HANDBACK] if not switch_confirmed else [HOLD]
    if mode != "pose":
        return [HOLD]
    head: list[Step] = [] if switch_confirmed else [CONFIRM_POSE]
    if snapshot is None or snapshot.planner is None:
        return [*head, HOLD]  # no snapshot (a dead module after a console restart): hold only
    planner = np.asarray(snapshot.planner, np.float32)
    stance_hands = np.asarray(
        snapshot.stance_hands if snapshot.stance_hands is not None else np.zeros(14), np.float32
    )
    last_token = np.asarray(last_token, np.float32).reshape(64)
    last_hands = np.asarray(last_hands, np.float32).reshape(14)
    lowering = [*_steps(_lower_path(ready, planner, stance_hands), slow), HANDBACK]
    if (
        not switch_confirmed
    ):  # POSE switch issued, not confirmed: after the confirmation, as "stance"
        return [*head, *_steps(_lower_path(ready, planner, stance_hands)[-1:], slow), HANDBACK]
    if snapshot.phase == "COMPLETED":
        # The lowering is complete and only the hand-back is open (its attempt ended in POSE: the hold disagreed).
        return [HANDBACK]
    stage = snapshot.frozen_stage if snapshot.stage == "frozen" else snapshot.stage
    if stage == "stance":
        return [*_steps(_lower_path(ready, planner, stance_hands)[-1:], slow), HANDBACK]
    if stage == "raise":
        rest = _rest(_raise_path(ready), snapshot.cursor, last_token, last_hands, slow)
        return [HOLD] if rest is None else [*rest, *lowering]
    if stage in ("ready", "rearm"):
        return lowering
    if stage in TRIAL_STAGES:
        return [("blend", ready.token, ready.hands, BLEND_TICKS * slow, "to ready"), *lowering]
    if stage in ("lower", "handback"):
        rest = _rest(
            _lower_path(ready, planner, stance_hands), snapshot.cursor, last_token, last_hands, slow
        )
        return [HOLD] if rest is None else [*rest, HANDBACK]
    return [HOLD]
