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

import numpy as np
import pytest

from dimos.robot.unitree.g1.handover.planner_hold import planner_active
from dimos.robot.unitree.g1.handover.telemetry import (
    FEEDBACK_MAX_AGE_S,
    TelemetryGate,
    compatible,
    feedback_mode,
    numbers,
)


def msg(index=10, **over):
    m = {
        "index": index,
        "body_q_measured_motor": [0.0] * 29,
        "left_hand_q_measured": [0.0] * 7,
        "right_hand_q_measured": [0.0] * 7,
        "left_hand_feedback_valid": True,
        "right_hand_feedback_valid": True,
        "harness_planner_hold_enabled": [1.0],
        "planner_reference_active": [1.0],
    }
    m.update(over)
    return m


def test_duplicate_does_not_refresh_age():
    gate = TelemetryGate()
    assert gate.observe(msg(5), 1.0) == "new"
    assert gate.observe(msg(5), 1.4) == "duplicate"
    assert gate.latest_at == 1.0 and gate.index == 5
    assert gate.fresh(1.4) and not gate.fresh(1.6)  # the age counts from the first receive


def test_rollback_is_restart():
    gate = TelemetryGate()
    gate.observe(msg(100), 1.0)
    assert gate.observe(msg(3), 1.1) == "restart"
    assert gate.index == 100  # nothing is taken over; the caller freezes and needs a new engage


def test_missing_hand_flag_incompatible():
    for key in ("left_hand_feedback_valid", "right_hand_feedback_valid"):
        m = msg()
        del m[key]
        assert not compatible(m)
        assert TelemetryGate().observe(m, 1.0) == "incompatible"


def test_false_hand_flag_incompatible():
    assert compatible(msg(left_hand_feedback_valid=np.True_))
    assert not compatible(msg(right_hand_feedback_valid=False))
    assert not compatible(msg(left_hand_feedback_valid=np.False_))
    assert not compatible(msg(left_hand_feedback_valid=1))


def test_no_planner_hold_capability_incompatible():
    m = msg()
    del m["harness_planner_hold_enabled"]
    assert not compatible(m)
    assert not compatible(msg(harness_planner_hold_enabled=[0.0]))
    assert not compatible(msg(body_q_measured_motor=[0.0] * 28))
    assert not compatible(msg(body_q_measured_motor=[float("nan")] + [0.0] * 28))
    assert compatible(msg())


def test_fresh_until_half_second():
    gate = TelemetryGate()
    assert not gate.fresh(0.0)
    gate.observe(msg(1), 10.0)
    assert FEEDBACK_MAX_AGE_S == 0.5
    assert gate.fresh(10.5) and not gate.fresh(10.5001)
    gate.observe(
        msg(1, harness_planner_hold_enabled=[0.0]), 10.6
    )  # not an advance, not usable either
    assert gate.observe(msg(2, harness_planner_hold_enabled=[0.0]), 10.7) == "incompatible"
    assert not gate.fresh(10.7)  # an incompatible message drops the newest one


def test_rollback_with_incompatible_payload_is_restart():
    """Codex branch review 1, finding 7: the index is judged before the payload."""
    gate = TelemetryGate()
    assert gate.observe(msg(100), 0.0) == "new"
    assert gate.observe(msg(1, left_hand_feedback_valid=False), 0.02) == "restart"
    assert gate.observe(msg(True), 0.04) == "incompatible"  # not an index at all


def test_unknown_mode_incompatible():
    """Codex branch review 1, finding 5: `planner_reference_active` must be present and exactly 0 or 1."""
    assert compatible(msg(planner_reference_active=[0.0])) and compatible(msg())
    for value in ([], [0.5], [2], [float("nan")], [0.0, 1.0], "x", None):
        assert not compatible(msg(planner_reference_active=value)), value
    m = msg()
    del m["planner_reference_active"]
    assert not compatible(m)


# ---- Codex branch review 2 (2026-12-22) -----------------------------------------------------------------------------


def test_rollback_after_an_incompatible_advance_is_restart():
    """Finding 4: the index is compared with the highest index of every message with a valid index, compatible or
    not."""
    gate = TelemetryGate()
    assert gate.observe(msg(3), 1.0) == "new"
    assert gate.observe(msg(1000, body_q_measured_motor=[0.0] * 3), 1.02) == "incompatible"
    assert gate.observe(msg(5), 1.04) == "restart"


@pytest.mark.parametrize(
    "mode", [["1"], "1", [True], True, [1.0, 1.0], [float("nan")], None, [0.5]]
)
def test_mode_decoded_once_for_gate_and_switch(mode):
    """Finding 3: one decode for the gate and for the switch confirmation; text and booleans are not numbers."""
    m = msg(planner_reference_active=mode)
    assert feedback_mode(m) is None and not compatible(m) and not planner_active(m)


def test_clean_modes():
    assert feedback_mode(msg(planner_reference_active=[1.0])) == 1
    assert feedback_mode(msg(planner_reference_active=[0])) == 0
    assert feedback_mode(msg(planner_reference_active=1.0)) == 1


@pytest.mark.parametrize(
    "field,value",
    [
        ("body_q_measured_motor", ["0"] * 29),
        ("harness_planner_hold_enabled", ["1"]),
        ("left_hand_q_measured", ["0"] * 7),
    ],
)
def test_text_is_not_a_number_in_any_field(field, value):
    assert not compatible(msg(**{field: value}))


# ---- Codex branch review 3 (2026-12-22) -----------------------------------------------------------------------------


@pytest.mark.parametrize(
    "value,n",
    [
        ([False] + [0.0] * 63, 64),
        ([0.0] * 63 + [True], 64),
        ([np.bool_(True)], 1),
        (np.array([True]), 1),
        (np.array([1, True], dtype=object), 2),
        ([1.0, None], 2),
        ([1.0, "2"], 2),
        ({}, 4),
        ({"a": 1}, 1),
        ([[1.0, 2.0], [3.0]], 3),
        (b"\x00" * 4, 4),
    ],
)
def test_numbers_rejects_every_element_that_is_not_a_number(value, n):
    """Finding I: a boolean among numbers is not a number (numpy would make it 0.0 or 1.0)."""
    assert numbers(value, n) is None


def test_numbers_accepts_numbers():
    assert numbers([1, 2.5, np.float32(3)], 3).tolist() == [1.0, 2.5, 3.0]
    assert numbers(np.arange(4, dtype=np.int64), 4).tolist() == [0.0, 1.0, 2.0, 3.0]
    assert numbers(1.0, 1).tolist() == [1.0] and numbers([[1.0, 2.0]], 2).tolist() == [1.0, 2.0]
    assert (
        numbers([float("nan")], 1) is None and numbers([float("nan")], 1, finite=False) is not None
    )
