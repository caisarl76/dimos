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

# Ported from GR00T-WholeBodyControl gear_sonic/utils/inference/harness_control.py (_compatible_feedback) at 6a92e49 (Apache-2.0).

"""Telemetry gate: which feedback messages count, and how old the newest one may be."""

from collections.abc import Mapping
from numbers import Integral
from typing import Any, Literal

import numpy as np

FEEDBACK_MAX_AGE_S = 0.5

Observation = Literal["new", "duplicate", "restart", "incompatible"]


def numbers(value: Any, n: int, *, finite: bool = True) -> np.ndarray | None:
    """`value` as `n` finite numbers (`finite=False`: NaN and inf pass), or None. Text, None, ragged data and a
    boolean anywhere in it are not numbers (numpy would turn "1" into 1.0 and [True, 0.5] into [1.0, 0.5]). It never
    raises: every reader of a numeric feedback field decodes through this."""
    try:
        array = np.asarray(value)
        if array.dtype.kind not in "iuf":
            return None
        if not isinstance(
            value, np.ndarray
        ) and any(  # before the coercion: numpy has promoted a bool by now
            isinstance(v, bool | np.bool_) for v in np.asarray(value, dtype=object).reshape(-1)
        ):
            return None
        array = array.astype(np.float64).reshape(-1)
    except Exception:
        return None
    return array if array.shape == (n,) and (not finite or bool(np.isfinite(array).all())) else None


def feedback_index(msg: Mapping[str, Any]) -> int | None:
    """`index`: a whole number (not a boolean), or None."""
    index = msg.get("index")
    return None if isinstance(index, bool) or not isinstance(index, Integral) else int(index)


def feedback_mode(msg: Mapping[str, Any]) -> int | None:
    """`planner_reference_active`: 1 (PLANNER), 0 (POSE), or None when it is not one clean number 0 or 1. The gate
    and every switch decision read the mode through this one function."""
    value = numbers(msg.get("planner_reference_active"), 1)
    return int(value[0]) if value is not None and value[0] in (0, 1) else None


def compatible(msg: Mapping[str, Any]) -> bool:
    """Native `_compatible_feedback`, except that a missing hand-valid flag is incompatible (the deploy sends them),
    and so are a mode that is not exactly 0 or 1 (an unknown mode confirms no switch) and a field that is not made
    of numbers."""
    capability = numbers(msg.get("harness_planner_hold_enabled"), 1)
    # The controller reports stale or absent Dex3 feedback through these flags.
    stale_hand = any(
        not (msg.get(key) is True or (isinstance(msg.get(key), np.bool_) and bool(msg.get(key))))
        for key in ("left_hand_feedback_valid", "right_hand_feedback_valid")
    )
    return bool(
        numbers(msg.get("body_q_measured_motor"), 29) is not None
        and capability is not None
        and capability[0] == 1
        and feedback_mode(msg) is not None
        and numbers(msg.get("left_hand_q_measured"), 7) is not None
        and numbers(msg.get("right_hand_q_measured"), 7) is not None
        and not stale_hand
    )


class TelemetryGate:
    """The feedback index must advance. A repeated index does not refresh the age; an index that goes back means the
    deploy restarted (the caller freezes and needs a new engage). "Back" is judged against the highest index of every
    message with a valid index, compatible or not, and before the payload. An incompatible message drops the newest
    one."""

    def __init__(self) -> None:
        self.latest: dict[str, Any] | None = None
        self.latest_at: float | None = None
        self.index: int | None = None  # of the newest compatible message
        self.high: int | None = None  # of every message with a valid index

    def observe(self, msg: dict[str, Any], received_at: float) -> Observation:
        index = feedback_index(msg)
        if index is None:
            self.latest = self.latest_at = None
            return "incompatible"
        if self.high is not None and index < self.high:
            return "restart"
        self.high = index
        if not compatible(msg):
            self.latest = self.latest_at = None
            return "incompatible"
        if self.index is not None and index == self.index:
            return "duplicate"
        self.latest, self.latest_at, self.index = msg, received_at, index
        return "new"

    def fresh(self, now: float) -> bool:
        return (
            self.latest is not None
            and self.latest_at is not None
            and max(0.0, now - self.latest_at) <= FEEDBACK_MAX_AGE_S
        )
