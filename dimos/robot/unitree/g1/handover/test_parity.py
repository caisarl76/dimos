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

"""The port against the original loop (gear_sonic at 6a92e49): generated scenarios, golden files made by the
original (docs/artifacts/g1_bottle_handover/parity/demo_make_golden.py), compared tick by tick."""

from pathlib import Path

import numpy as np
import pytest

from dimos.robot.unitree.g1.handover import parity_scenarios as ps
from dimos.robot.unitree.g1.handover.lerobot_sonic_policy import TokenStream
from dimos.robot.unitree.g1.handover.loop_control import LoopController
from dimos.robot.unitree.g1.handover.loop_episode import HandoverDetector
from dimos.robot.unitree.g1.handover.loop_motion import PoseCommander, load_ready_pose
from dimos.robot.unitree.g1.handover.loop_records import TrialWriter

GOLDEN = Path(__file__).parent / "test_data"
RECORDING = Path(
    "/mnt/data/jihun/g1_eval_sessions/g1_handover_loop_robot_20261208_pr21/sessions/pr21-1208-r1"
)


def make_controller(hooks):
    controller = LoopController(
        PoseCommander(0.05),
        load_ready_pose(),
        hooks,
        make_stream=lambda: TokenStream(50, blend_s=0.3, max_token_step=0.05, anchor_s=1.0),
        right_order=np.arange(7),
        trial_args={"parity": True},
        model="parity-model",
    )
    return controller, lambda: TrialWriter.flush(10)


def golden(name):
    parts = sorted(GOLDEN.glob(f"golden_{name}_*.npz"), key=lambda p: int(p.stem.rsplit("_", 1)[1]))
    assert parts, f"no golden files for {name}"
    return [dict(np.load(p)) for p in parts]


@pytest.mark.parametrize("name", ps.SCENARIOS)
def test_port_matches_original(name):
    trace = ps.run_scenario(make_controller, ps.SCENARIOS[name])
    parts = golden(name)
    assert sum(len(p["digest"]) for p in parts) == len(trace["token"])
    start = 0
    for part in parts:
        ours = ps.pack(trace, start, start + ps.PART_TICKS)
        n = len(part["digest"])
        bad = np.flatnonzero(ours["digest"] != part["digest"])
        assert not len(bad), f"{name}: token/hands differ first at tick {start + bad[0]}"
        for field in ps.FIELDS:
            want, got = ps.unpack_field(part, field), ps.unpack_field(ours, field)
            first = next((k for k in range(n) if want[k] != got[k]), None)
            assert first is None, (
                f"{name}: {field} differs at tick {start + first}: {want[first]!r} != {got[first]!r}"
            )
        assert np.array_equal(ours["full_token"], part["full_token"])
        assert np.array_equal(ours["full_hands"], part["full_hands"])
        start += n


EXPECTED = {
    "guard_cap": ("guard", "end:completed"),
    "guard_chunk_age": ("guard", "end:no valid chunk for 1 s"),
    "guard_state_age": ("freeze_reason", "robot state 0.30 s old"),
    "guard_camera_age": ("freeze_reason", "camera frame 0.60 s old"),
    "guard_speed": ("guard", None),
    "guard_range": ("guard", None),
    "guard_echo": ("freeze_reason", None),
    "failed_first_chunk": ("freeze_reason", "first chunk inference failed"),
    "malformed_first_chunk": ("freeze_reason", "invalid policy result"),
    "malformed_replan_chunk": ("freeze_reason", "invalid policy result"),
    "malformed_state": ("freeze_reason", "invalid robot state"),
}


@pytest.mark.parametrize("name", EXPECTED)
def test_golden_scenarios_reach_their_verdict(name):
    """The scenarios must exercise what they are named for, or the parity above proves nothing."""
    field, text = EXPECTED[name]
    seen = {v for p in golden(name) for v in ps.unpack_field(p, field)}
    if text is None:
        word = {
            "guard_speed": "rad/s",
            "guard_range": "training range",
            "guard_echo": "token_state",
        }
        assert any(word[name] in v for v in seen), seen
    else:
        assert text in seen or any(text in v for v in seen), seen


def test_golden_full_session_visits_every_stage():
    stages = {v for p in golden("full_session") for v in ps.unpack_field(p, "stage")}
    assert {"stance", "raise", "ready", "hold_rest", "first_chunk", "blend_in", "episode"} <= stages
    assert {"await_take", "to_ready", "lower", "handback"} <= stages
    takes = {v for p in golden("full_session") for v in ps.unpack_field(p, "take")}
    assert "3" in takes  # taken by torque (bit 1) with the wrist empty (bit 2)


def test_december_detector_does_not_fire_early():
    """On the ten recorded December trials the handover detector, fed the right hand mean with the wall clock,
    does not fire before the last row, and the open time at the last row is within one 20 ms tick of ``open_s``.
    The firing tick itself cannot be checked: the recorder closes the trial one tick before the detector fires, so
    the last row is the tick before the end and the end reason is not in the log."""
    if not RECORDING.exists():
        pytest.skip(f"{RECORDING} is missing")
    for trial in range(10):
        with np.load(RECORDING / f"trial_{trial:03d}.npz", allow_pickle=True) as npz:
            hand, wall = npz["state"][:, 21:28].mean(1), npz["wall"]
        detector = HandoverDetector()
        fired = [detector.update(float(h), float(t)) for h, t in zip(hand, wall, strict=True)]
        assert not any(fired[:-1]), (
            f"trial {trial} fired at row {fired.index(True)} of {len(fired)}"
        )
        assert detector.open_since is not None, f"trial {trial}: hand not open at the last row"
        assert abs((wall[-1] - detector.open_since) - detector.open_s) <= 0.02, trial
