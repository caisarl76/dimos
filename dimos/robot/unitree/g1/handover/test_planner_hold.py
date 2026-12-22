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

import copy
import json
from pathlib import Path
import struct

import numpy as np
import pytest

from dimos.robot.unitree.g1.handover.planner_hold import (
    G1_UPPER_BODY_JOINT_INDICES,
    HEADER_SIZE,
    PlannerHold,
    encode_planner_hold,
    measured_hold,
    planner_active,
)

GOLDEN = json.loads((Path(__file__).parent / "test_data/golden_planner_hold.json").read_text())
CASES = {c["name"]: c for c in GOLDEN["cases"]}


def facing_of(message: bytes) -> tuple[float, ...]:
    return struct.unpack_from("<3f", message, len(b"planner") + HEADER_SIZE + 4 + 12)


@pytest.mark.parametrize("name", list(CASES))
def test_hold_bytes_match_native(name):
    case = CASES[name]
    hold = measured_hold(case["feedback"])
    assert encode_planner_hold(hold, case["feedback"]).hex() == case["native_hex"]
    assert hold.feedback_index == case["feedback"]["index"]
    body = np.asarray(case["feedback"]["body_q_measured_motor"])
    assert hold.measured == tuple(body[G1_UPPER_BODY_JOINT_INDICES])
    assert len(hold.upper_body) == 17 and hold.left_hand == tuple(case["feedback"]["left_hand_q"])


def test_hold_clips_inward_and_keeps_measured():
    feedback = copy.deepcopy(CASES["active_a"]["feedback"])
    feedback["body_q_measured_motor"][12] = 2.618  # waist yaw exactly on its limit
    hold = measured_hold(feedback)
    assert hold.measured[0] == 2.618 and hold.upper_body[0] < 2.618
    assert np.float32(hold.upper_body[0]) <= np.float32(2.618) and hold.upper_body[0] == float(
        np.float32(hold.upper_body[0])
    )


@pytest.mark.parametrize("joint", [12, 15, 22, 28])
def test_hold_refuses_arm_out_of_bounds(joint):
    feedback = copy.deepcopy(CASES["active_a"]["feedback"])
    feedback["body_q_measured_motor"][joint] = 9.0
    with pytest.raises(ValueError, match="exceeds"):
        measured_hold(feedback)
    feedback["body_q_measured_motor"][joint] = float("nan")
    with pytest.raises(ValueError):
        measured_hold(feedback)


def test_hold_refuses_missing_heading():
    feedback = copy.deepcopy(CASES["active_a"]["feedback"])
    del feedback["base_quat"]
    with pytest.raises(ValueError, match="heading"):
        measured_hold(feedback)
    feedback["base_quat"] = [0.0, 0.0, 0.0, 0.0]
    with pytest.raises(ValueError, match="heading"):
        measured_hold(feedback)
    # the reference heading is needed to encode while the planner reference is active
    case = CASES["active_a"]
    hold = measured_hold(case["feedback"])
    for broken in ({"reference_heading_quat": None}, {"reference_heading_quat": [0.0] * 4}):
        bad = {**case["feedback"], **broken}
        with pytest.raises(ValueError):
            encode_planner_hold(hold, bad)
    with pytest.raises(ValueError):
        encode_planner_hold(
            hold, {k: v for k, v in case["feedback"].items() if k != "planner_reference_active"}
        )


def test_planner_inactive_gives_neutral_facing():
    case = CASES["inactive_a"]
    feedback = case["feedback"]
    assert not planner_active(feedback)
    hold = measured_hold(feedback)
    assert hold.yaw != 0.0
    assert facing_of(encode_planner_hold(hold, feedback)) == (1.0, 0.0, 0.0)
    active = CASES["active_a"]["feedback"]
    assert planner_active(active)
    assert facing_of(encode_planner_hold(measured_hold(active), active)) != (1.0, 0.0, 0.0)


def test_planner_inactive_without_heading_still_encodes():
    case = CASES["inactive_b"]
    feedback = {k: v for k, v in case["feedback"].items() if k != "reference_heading_quat"}
    message = encode_planner_hold(measured_hold(feedback), feedback)
    assert message.hex() == case["native_hex"]  # the native bytes, which needed a valid heading
    assert isinstance(measured_hold(feedback), PlannerHold)


@pytest.mark.parametrize(
    "value", [{}, "abcd", [True, False, False, False], [[1.0, 0.0], [0.0]], b"abcd"]
)
def test_quaternions_that_are_not_four_numbers_raise_value_error(value):
    """Codex branch review 3, finding E: both quaternion fields go through the shared decoder: a dict, text or a
    boolean gives the `ValueError` the callers handle, never a `TypeError`."""
    case = CASES["active_a"]
    with pytest.raises(ValueError):
        measured_hold({**case["feedback"], "base_quat": value, "base_quat_measured": value})
    hold = measured_hold(case["feedback"])
    with pytest.raises(ValueError):
        encode_planner_hold(hold, {**case["feedback"], "reference_heading_quat": value})
