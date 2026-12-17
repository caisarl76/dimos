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

"""Pure byte encoders for the inspected PC2 external C++ SONIC protocol.

No transport, controller lifecycle or execution API is provided. Validation
covers wire representation, not joint limits, collision or motion safety.
"""

from __future__ import annotations

from collections.abc import Sequence
import json
import math
from numbers import Real
import struct
from typing import Any

import numpy as np
from numpy.typing import NDArray

HEADER_SIZE = 1280


def _message(topic: bytes, version: int, fields: list[dict[str, Any]], payload: bytes) -> bytes:
    header = json.dumps(
        {"v": version, "endian": "le", "count": 1, "fields": fields}, separators=(",", ":")
    ).encode("ascii")
    return topic + header.ljust(HEADER_SIZE, b"\0") + payload


def encode_command(*, start: bool, stop: bool, planner: bool) -> bytes:
    """Encode explicit v1 control flags without sending them.

    ``planner`` selects planner (True) or streamed references (False).
    ``stop`` requests controller shutdown/damping, not a task pause. False
    start and stop allow a mode-only request; receipt is not acknowledged.
    """
    for name, value in (("start", start), ("stop", stop), ("planner", planner)):
        if not isinstance(value, bool):
            raise ValueError(f"{name} must be a bool")
    if start and stop:
        raise ValueError("start and stop cannot both be True")
    fields = [{"name": name, "dtype": "u8", "shape": [1]} for name in ("start", "stop", "planner")]
    return _message(b"command", 1, fields, struct.pack("BBB", start, stop, planner))


def _float32_vector(values: Sequence[float], size: int, name: str) -> bytes:
    if len(values) != size:
        raise ValueError(f"{name} must contain {size} values")
    for value in values:
        if isinstance(value, bool) or not isinstance(value, Real):
            raise ValueError(f"{name} must contain finite float32 numbers")
        try:
            finite = math.isfinite(value)
        except OverflowError as exc:
            raise ValueError(f"{name} must contain finite float32 numbers") from exc
        if not finite:
            raise ValueError(f"{name} must contain finite float32 numbers")
    try:
        return struct.pack(f"<{size}f", *values)
    except (OverflowError, struct.error) as exc:
        raise ValueError(f"{name} must contain finite float32 numbers") from exc


def encode_token_reference(
    *,
    token: Sequence[float],
    left_hand: Sequence[float],
    right_hand: Sequence[float],
    frame_index: int,
) -> bytes:
    """Encode one v4 reference: 64 latent values and seven motor slots per hand.

    Both hands are required, in the installed publisher's motor-slot order;
    no permutation or anatomical mapping is applied. Tokens are SONIC latent
    references, not Cartesian poses or arm joint goals. ``frame_index`` is a
    nonnegative signed int64; it does not establish acknowledgement or expiry.
    """
    if (
        isinstance(frame_index, bool)
        or not isinstance(frame_index, int)
        or not 0 <= frame_index < 2**63
    ):
        raise ValueError("frame_index must be a nonnegative signed int64")
    payload = (
        _float32_vector(token, 64, "token")
        + struct.pack("<q", frame_index)
        + _float32_vector(left_hand, 7, "left_hand")
        + _float32_vector(right_hand, 7, "right_hand")
    )
    fields = [
        {"name": "token_state", "dtype": "f32", "shape": [1, 64]},
        {"name": "frame_index", "dtype": "i64", "shape": [1]},
        {"name": "left_hand_joints", "dtype": "f32", "shape": [1, 7]},
        {"name": "right_hand_joints", "dtype": "f32", "shape": [1, 7]},
    ]
    return _message(b"pose", 4, fields, payload)


def encode_planner_motion(
    mode: int,
    movement: Sequence[float],
    facing: Sequence[float],
    speed: float,
    left_hand: Sequence[float],
    right_hand: Sequence[float],
) -> bytes:
    """Encode a planner message with hand joints: stand (mode 0) or slow walk (mode 1).

    Only these two modes are admitted, and a walk only at 0.10-0.30 m/s (SONIC's SLOW_WALK
    spans 0.1-0.8 m/s; sonic_navigation commissioned 0.10-0.20, the show's operator walk uses
    0.30). Mode 0 must have zero movement. Height stays unset.
    """
    if type(mode) is not int or mode not in (0, 1):
        raise ValueError("only planner modes 0 (idle) and 1 (slow walk) are admitted")
    values = [*movement, *facing, speed]
    if len(movement) != 3 or len(facing) != 3 or not all(math.isfinite(v) for v in values):
        raise ValueError("movement and facing must be three finite values, speed finite")
    if facing[2] != 0 or abs(math.hypot(facing[0], facing[1]) - 1) > 1e-3:
        raise ValueError("facing must be a horizontal unit vector")
    if mode == 0 and (any(movement) or speed > 0):
        raise ValueError("idle requires zero movement and no speed")
    if mode == 1 and (movement[2] != 0 or abs(math.hypot(movement[0], movement[1]) - 1) > 1e-3):
        raise ValueError("walking movement must be a horizontal unit vector")
    if mode == 1 and not 0.1 - 1e-6 <= speed <= 0.3 + 1e-6:
        raise ValueError("walking speed must be within 0.10-0.30 m/s")
    fields = [
        {"name": "mode", "dtype": "i32", "shape": [1]},
        {"name": "movement", "dtype": "f32", "shape": [3]},
        {"name": "facing", "dtype": "f32", "shape": [3]},
        {"name": "speed", "dtype": "f32", "shape": [1]},
        {"name": "height", "dtype": "f32", "shape": [1]},
        {"name": "left_hand_joints", "dtype": "f32", "shape": [7]},
        {"name": "right_hand_joints", "dtype": "f32", "shape": [7]},
    ]
    payload = (
        struct.pack("<i3f3f2f", mode, *movement, *facing, speed, -1.0)
        + _float32_vector(left_hand, 7, "left_hand")
        + _float32_vector(right_hand, 7, "right_hand")
    )
    return _message(b"planner", 1, fields, payload)


def encode_planner_idle(left_hand: Sequence[float], right_hand: Sequence[float]) -> bytes:
    """Encode a planner message that stands still (mode 0, speed and height unset)."""
    return encode_planner_motion(0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), -1.0, left_hand, right_hand)


def encode_pose_window(
    joint_pos: NDArray[Any],
    joint_vel: NDArray[Any],
    body_quat: NDArray[Any],
    frame_index: NDArray[Any],
    left_hand: Sequence[float],
    right_hand: Sequence[float],
) -> bytes:
    """Encode one v1 pose window; inputs are already in IsaacLab joint order."""
    frames = np.asarray(frame_index)
    if not np.issubdtype(frames.dtype, np.integer):
        raise ValueError("frame_index must have an integer dtype")
    arrays: dict[str, NDArray[Any]] = {
        "joint_pos": np.asarray(joint_pos, np.float32),
        "joint_vel": np.asarray(joint_vel, np.float32),
        "body_quat": np.asarray(body_quat, np.float32),
        "frame_index": frames.astype(np.int64),
        "left_hand_joints": np.asarray(left_hand, np.float32),
        "right_hand_joints": np.asarray(right_hand, np.float32),
    }
    n = len(arrays["joint_pos"])
    shapes = {
        "joint_pos": (n, 29),
        "joint_vel": (n, 29),
        "body_quat": (n, 4),
        "frame_index": (n,),
        "left_hand_joints": (7,),
        "right_hand_joints": (7,),
    }
    for name, shape in shapes.items():
        if n < 1 or arrays[name].shape != shape:
            raise ValueError(f"{name} must have shape {shape} with N >= 1")
        if arrays[name].dtype == np.float32 and not np.isfinite(arrays[name]).all():
            raise ValueError(f"{name} must be finite float32")
    dtypes = {np.dtype(np.float32): "f32", np.dtype(np.int64): "i64"}
    fields = [
        {"name": k, "dtype": dtypes[v.dtype], "shape": list(v.shape)} for k, v in arrays.items()
    ]
    payload = b"".join(np.ascontiguousarray(v).tobytes() for v in arrays.values())
    return _message(b"pose", 1, fields, payload)
