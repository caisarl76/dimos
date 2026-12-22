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

# Ported from GR00T-WholeBodyControl at 6a92e49 (Apache-2.0): gear_sonic/utils/inference/standing_reset.py (first command),
# planner_heading_frame.py, harness_profile.py (joint bounds), gear_sonic/utils/teleop/xr_upperbody_bridge.py
# (anchor_frame_planner_heading, build_stop_standing_command) and zmq/zmq_planner_sender.py (build_planner_message).

"""The measured planner hold: the first command of the native StandingReset with the measured hands.

The deploy clears the old arm and hand targets when it enters PLANNER, so a plain idle packet would leave the arms
without a target. The hold keeps the arms and hands where they are measured now.
"""

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import json
import math
import struct
from typing import Any

import numpy as np

from dimos.robot.unitree.g1.handover.telemetry import feedback_index, feedback_mode, numbers

HEADER_SIZE = 1280
# Planner order of the 17 upper-body joints, as body motor indices (the arms interleave).
G1_UPPER_BODY_JOINT_INDICES = [12, 13, 14, 15, 22, 16, 23, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28]
# Motor order and limits from g1_29dof_with_hand.xml (waist motors 12-14, right arm 22-28, left arm 15-21).
WAIST_BOUNDS = {
    "waist_yaw_joint": (-2.618, 2.618),
    "waist_roll_joint": (-0.52, 0.52),
    "waist_pitch_joint": (-0.52, 0.52),
}
RIGHT_ARM_BOUNDS = {
    "right_shoulder_pitch_joint": (-3.0892, 2.6704),
    "right_shoulder_roll_joint": (-2.2515, 1.5882),
    "right_shoulder_yaw_joint": (-2.618, 2.618),
    "right_elbow_joint": (-1.0472, 2.0944),
    "right_wrist_roll_joint": (-1.97222, 1.97222),
    "right_wrist_pitch_joint": (-1.61443, 1.61443),
    "right_wrist_yaw_joint": (-1.61443, 1.61443),
}
LEFT_ARM_BOUNDS = {
    "left_shoulder_pitch_joint": (-3.0892, 2.6704),
    "left_shoulder_roll_joint": (-1.5882, 2.2515),
    "left_shoulder_yaw_joint": (-2.618, 2.618),
    "left_elbow_joint": (-1.0472, 2.0944),
    "left_wrist_roll_joint": (-1.97222, 1.97222),
    "left_wrist_pitch_joint": (-1.61443, 1.61443),
    "left_wrist_yaw_joint": (-1.61443, 1.61443),
}
# Waist and both arms, motors 12-28 in motor order (WAIST + LEFT + RIGHT bounds), as planner indices.
_BOUNDED_PLANNER_INDICES = [G1_UPPER_BODY_JOINT_INDICES.index(m) for m in range(12, 29)]


@dataclass(frozen=True)
class PlannerHold:
    """`upper_body` is in planner order, clipped to the bounds; `measured` is the same 17 joints before clipping
    (carried through relay, console and packet log); `feedback_index` is the index of the feedback it came from."""

    upper_body: tuple[float, ...]
    left_hand: tuple[float, ...]
    right_hand: tuple[float, ...]
    yaw: float
    measured: tuple[float, ...]
    feedback_index: int


def _vector(value: Any, size: int) -> np.ndarray:
    array = numbers(value, size)
    if array is None:
        raise ValueError(f"Standing reset requires {size} finite joint values")
    return array.copy()


def _quat_yaw(quat: Any) -> float | None:
    array = numbers(quat, 4)
    if array is None:
        return None
    norm = float(np.linalg.norm(array))
    if norm <= 1e-9:
        return None
    w, x, y, z = array / norm
    return float(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def _heading_yaw(feedback: Mapping[str, Any]) -> float | None:
    for key in ("base_quat", "base_quat_measured"):
        quat = feedback.get(key)
        if quat is None:
            continue
        yaw = _quat_yaw(quat)
        if yaw is not None:
            return yaw
    return None


def _command_bounds() -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    model_low, model_high = np.asarray(
        list(WAIST_BOUNDS.values())
        + list(LEFT_ARM_BOUNDS.values())
        + list(RIGHT_ARM_BOUNDS.values())
    ).T
    # The planner encodes positions as float32. Round each endpoint inward.
    low32, high32 = model_low.astype(np.float32), model_high.astype(np.float32)
    command_low = np.where(low32 < model_low, np.nextafter(low32, high32), low32)
    command_high = np.where(high32 > model_high, np.nextafter(high32, low32), high32)
    return model_low, model_high, command_low, command_high


def measured_hold(feedback: Mapping[str, Any]) -> PlannerHold:
    """Raises ValueError: a joint is missing or not finite, the waist or an arm is outside the G1 limits, there is
    no valid measured heading or no feedback index."""
    body = _vector(
        feedback.get(
            "body_q_measured_motor", feedback.get("body_q_measured", feedback.get("body_q"))
        ),
        29,
    )
    left = _vector(feedback.get("left_hand_q_measured", feedback.get("left_hand_q")), 7)
    right = _vector(feedback.get("right_hand_q_measured", feedback.get("right_hand_q")), 7)
    index = feedback_index(feedback)
    if index is None:
        raise ValueError("Standing reset requires the feedback index")
    yaw = _heading_yaw(feedback)
    if yaw is None:
        raise ValueError("Standing reset requires a valid measured heading")
    upper = body[G1_UPPER_BODY_JOINT_INDICES]
    model_low, model_high, command_low, command_high = _command_bounds()
    measured = upper[_BOUNDED_PLANNER_INDICES]
    if np.any(measured < model_low) or np.any(measured > model_high):
        raise ValueError("Measured waist or arm exceeds G1 joint limits")
    clipped = upper.copy()
    clipped[_BOUNDED_PLANNER_INDICES] = np.clip(measured, command_low, command_high)
    return PlannerHold(
        upper_body=tuple(clipped.tolist()),
        left_hand=tuple(left.tolist()),
        right_hand=tuple(right.tolist()),
        yaw=yaw,
        measured=tuple(upper.tolist()),
        feedback_index=index,
    )


def planner_active(feedback: Mapping[str, Any]) -> bool:
    return feedback_mode(feedback) == 1


def _facing(yaw: float) -> tuple[float, float, float]:
    """Native: the unit facing vector rotated by the yaw, then normalised in the plane."""
    x, y = math.cos(yaw) * 1.0, math.sin(yaw) * 1.0
    norm = float(math.hypot(x, y))
    if norm <= 1e-9:
        return (float(math.cos(yaw)), float(math.sin(yaw)), 0.0)
    return (float(x / norm), float(y / norm), 0.0)


def _inverse_rotate(vector: Sequence[float], yaw: float) -> tuple[float, float, float]:
    c, s = math.cos(yaw), math.sin(yaw)
    vx, vy, vz = vector
    return (c * vx + s * vy, -s * vx + c * vy, vz)


def _reference_frame(
    facing: tuple[float, float, float], feedback: Mapping[str, Any]
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """(facing, movement) in the planner's reference frame. With planner_reference_active = 0 the neutral facing is used and
    the heading is not checked (the deploy clears it while the planner initializes; native raises here)."""
    active = feedback_mode(feedback)
    if active is None:
        raise ValueError("Missing valid planner reference telemetry")
    if active == 0:
        return (1.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    yaw = _quat_yaw(feedback.get("reference_heading_quat"))
    if yaw is None:
        raise ValueError("Missing valid planner reference telemetry")
    return _inverse_rotate(facing, yaw), _inverse_rotate((0.0, 0.0, 0.0), yaw)


def _build_planner_message(
    movement: Sequence[float],
    facing: Sequence[float],
    upper_body_position: Sequence[float],
    left_hand: Sequence[float],
    right_hand: Sequence[float],
) -> bytes:
    """`build_planner_message` of the native sender for mode 0, speed 0.0, height -1.0 and zero
    upper-body velocity."""
    velocity = (0.0,) * len(upper_body_position)
    fields: list[dict[str, Any]] = [
        {"name": "mode", "dtype": "i32", "shape": [1]},
        {"name": "movement", "dtype": "f32", "shape": [3]},
        {"name": "facing", "dtype": "f32", "shape": [3]},
        {"name": "speed", "dtype": "f32", "shape": [1]},
        {"name": "height", "dtype": "f32", "shape": [1]},
    ]
    payload = struct.pack("<i", 0) + struct.pack("<fff", *(float(v) for v in movement))
    payload += struct.pack("<fff", *(float(v) for v in facing))
    payload += struct.pack("<f", 0.0) + struct.pack("<f", -1.0)
    for name, values in (
        ("upper_body_position", upper_body_position),
        ("upper_body_velocity", velocity),
        ("left_hand_joints", left_hand),
        ("right_hand_joints", right_hand),
    ):
        fields.append({"name": name, "dtype": "f32", "shape": [len(values)]})
        payload += b"".join(struct.pack("<f", float(v)) for v in values)
    header = json.dumps(
        {"v": 1, "endian": "le", "count": 1, "fields": fields}, separators=(",", ":")
    ).encode("utf-8")
    if len(header) > HEADER_SIZE:
        raise ValueError(f"Header too large: {len(header)} > {HEADER_SIZE}")
    return b"planner" + header.ljust(HEADER_SIZE, b"\x00") + payload


def encode_planner_hold(hold: PlannerHold, feedback: Mapping[str, Any]) -> bytes:
    """The hold as a planner message, its facing turned into the reference frame of `feedback` (raises ValueError
    when the reference telemetry is missing; with planner_reference_active = 0 it needs no heading)."""
    facing, movement = _reference_frame(_facing(hold.yaw), feedback)
    try:
        return _build_planner_message(
            movement, facing, hold.upper_body, hold.left_hand, hold.right_hand
        )
    except (TypeError, OverflowError, struct.error) as exc:
        raise ValueError(f"invalid planner command: {exc}") from exc
