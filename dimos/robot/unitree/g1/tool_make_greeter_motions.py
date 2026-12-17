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

"""Builds arm gestures as dance-kit motions for SonicMotionPlayer: the greeter's four, and the
show's answers to the applause and closing talk.

greet_invite, greet_take, greet_entrance and greet_wave are the arm clips the greeter plays with
--natural; ovation, closing_talk and wave_hello_mirror are clips made the same way for the show
(gestures/SOURCE.md).
Each plays once, with the shoulders rolled out as the greeter does (sonic_arm_skill). Legs,
waist and root stay at the dance kit's standing start pose (row 0 of bad_hit), as in wave_x3, so
both feet are level in every row and a pause or stop never waits. The approach to the clip and
the way back are smooth blends whose joint speed stays under BLEND_DQ. Rows are 50 Hz: root xyz,
quat wxyz, 29 joints in motor order.

Each motion is refused if an arm comes within 2 cm of the body or the other arm, row by row: the
greeter's own path check, on gear_sonic's scene_43dof.xml (a pair that is already that near in the
start pose may come at most 5 mm nearer).

    python -m dimos.robot.unitree.g1.tool_make_greeter_motions OUT_DIR --scene scene_43dof.xml
"""

import argparse
import math
from pathlib import Path

import numpy as np

from dimos.robot.unitree.g1.imported_gestures import CLIP_DIR, UB_LIMITS, _check_limit, parse_clip
from dimos.robot.unitree.g1.sonic_arm_reference import MOTOR_NAMES, ArmCollisionChecker
from dimos.robot.unitree.g1.sonic_arm_skill import _clip_rows

DATA = Path(__file__).parent / "test_data" / "motion_player"
CLIPS = {
    "greet_invite": "invite_natural",
    "greet_take": "take_left_natural",  # the robot shows its left side (user, 2026-12-17)
    "greet_entrance": "entrance_right_natural",
    "greet_wave": "wave_natural",
    "ovation": "ovation_natural",
    "closing_talk": "talk_natural",
    "wave_hello_mirror": "wave_hello_mirror_natural",
}
RATE = 50
BLEND_DQ = 2.0  # rad/s, the most a joint moves in a blend (the greeter's max-dq)
MIN_BLEND_S = 1.0
# rad/s, the most a joint may move in a motion. greet_wave (6.1) is the fastest clip the greeter
# ran on a robot; raise it only after a faster clip has run on hardware.
MAX_DQ = 6.5


def _blend(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Smoothstep from a to b, without the two end rows. Its peak speed is 1.5 x the mean."""
    seconds = max(MIN_BLEND_S, 1.5 * float(np.abs(b - a).max()) / BLEND_DQ)
    n = math.ceil(seconds * RATE)
    s = np.arange(1, n) / n
    s = s * s * (3 - 2 * s)
    return np.asarray(a + (b - a) * s[:, None])


def build(name: str) -> np.ndarray:
    base = np.load(DATA / "bad_hit.npz")["q"][0].astype(np.float64)
    start = base[7:]
    clip = _clip_rows(parse_clip((CLIP_DIR / f"{CLIPS[name]}.csv").read_text(), name), start)
    for joint in (16, 23):  # parse_clip checked the CSV, not the CLIP_ROLL_OUT shift
        for value in (clip[:, joint].min(), clip[:, joint].max()):
            _check_limit(MOTOR_NAMES[joint], float(value), UB_LIMITS[MOTOR_NAMES[joint]], name)
    joints = np.vstack([start[None], _blend(start, clip[0]), clip, _blend(clip[-1], start), start])
    peak = float(np.abs(np.diff(joints, axis=0)).max() * RATE)
    if peak > MAX_DQ:
        raise ValueError(f"{name}: a joint moves at {peak:.1f} rad/s, over {MAX_DQ:g}")
    q = np.tile(base, (len(joints), 1))
    q[:, 7:] = joints
    return q


def contact(q: np.ndarray, scene: Path) -> str | None:
    """The first body an arm comes near on the way, or None."""
    checker = ArmCollisionChecker(scene, arms=("left", "right"))
    return checker.first_contact(q[:, 7:], every=1, start=q[0, 7:])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("out", type=Path, help="the kit's motion folder")
    parser.add_argument(
        "--scene", type=Path, required=True, help="scene_43dof.xml: the arm paths are checked"
    )
    args = parser.parse_args()
    for name in CLIPS:
        q = build(name)
        peak = float(np.abs(np.diff(q[:, 7:], axis=0)).max() * RATE)
        if near := contact(q, args.scene):
            raise SystemExit(f"{name}: an arm comes within 2 cm of the {near}; not written")
        np.savez(
            args.out / f"{name}.npz",
            q=q.astype(np.float32),
            fps=np.float64(RATE),
            feet_level=np.ones(len(q), bool),
            hand=np.zeros((len(q), 7), np.float32),
        )
        print(
            f"{name}: {len(q)} rows, {(len(q) - 1) / RATE:.2f} s, peak {peak:.1f} rad/s, no contact"
        )
