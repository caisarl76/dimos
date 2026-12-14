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

"""Builds test_data/motion_player/wave_x3.npz: a gentle test motion for SonicMotionPlayer.

The greeter's wave (arms only), three times, with its idle tail cut. Legs, waist and root stay
at the dance kit's standing start pose (row 0 of bad_hit), so both feet are level in every row
and a pause or stop never waits. Rows are 50 Hz: root xyz, quat wxyz, 29 joints in motor order.

    python -m dimos.robot.unitree.g1.tool_make_wave_x3 [OUT.npz]
"""

from pathlib import Path
import sys

import numpy as np

from dimos.robot.unitree.g1.sonic_arm_reference import MOTOR_NAMES

HERE = Path(__file__).parent
CLIP = HERE / "gestures" / "clips" / "wave_natural.csv"
DATA = HERE / "test_data" / "motion_player"
RATE, REPS, ACTIVE_S, LEAD_S, JOIN_S = 50, 3, 4.24, 1.0, 0.5


def _blend(a: np.ndarray, b: np.ndarray, seconds: float) -> np.ndarray:
    """Smoothstep from a to b, without the two end rows."""
    n = int(seconds * RATE)
    s = np.arange(1, n) / n
    s = s * s * (3 - 2 * s)
    return np.asarray(a + (b - a) * s[:, None])


def build() -> np.ndarray:
    columns = CLIP.read_text().splitlines()[0].split(",")
    index = [7 + MOTOR_NAMES.index(name) for name in columns]
    arm = np.loadtxt(CLIP, delimiter=",", skiprows=1)[: int(ACTIVE_S * RATE) + 1]
    base = np.load(DATA / "bad_hit.npz")["q"][0].astype(np.float64)
    start = base[index]
    parts = [start[None], _blend(start, arm[0], LEAD_S)]
    for rep in range(REPS):
        parts.append(arm)
        if rep < REPS - 1:
            parts.append(_blend(arm[-1], arm[0], JOIN_S))
    parts += [_blend(arm[-1], start, LEAD_S), start[None]]
    q = np.tile(base, (sum(len(p) for p in parts), 1))
    q[:, index] = np.vstack(parts)
    return q


if __name__ == "__main__":
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else DATA / "wave_x3.npz"
    q = build()
    np.savez(
        out,
        q=q.astype(np.float32),
        fps=np.float64(RATE),
        feet_level=np.ones(len(q), bool),
        hand=np.zeros((len(q), 7), np.float32),
    )
    print(f"{out}: {len(q)} rows, {(len(q) - 1) / RATE:.2f} s")
