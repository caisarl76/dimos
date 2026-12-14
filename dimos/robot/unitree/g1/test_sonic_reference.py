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

import hashlib
import json
from pathlib import Path
import struct

import numpy as np
import pytest

from dimos.robot.unitree.g1.sonic_reference import (
    encode_command,
    encode_planner_idle,
    encode_pose_window,
    encode_token_reference,
)


@pytest.fixture
def golden():
    return json.loads((Path(__file__).parent / "test_data/sonic_reference_golden.json").read_text())


def test_command_bytes_match_installed_streamer(golden):
    for case in golden["commands"]:
        packet = encode_command(start=case["start"], stop=case["stop"], planner=case["planner"])
        assert hashlib.sha256(packet).hexdigest() == case["sha256"]
        assert len(packet) == case["bytes"]


@pytest.mark.parametrize("planner", [False, True])
def test_mode_only_command_does_not_imply_start_or_stop(planner):
    packet = encode_command(start=False, stop=False, planner=planner)
    assert packet[:7] == b"command"
    assert packet[1287:] == bytes([0, 0, int(planner)])
    assert json.loads(packet[7:1287].rstrip(b"\0")) == {
        "v": 1,
        "endian": "le",
        "count": 1,
        "fields": [
            {"name": "start", "dtype": "u8", "shape": [1]},
            {"name": "stop", "dtype": "u8", "shape": [1]},
            {"name": "planner", "dtype": "u8", "shape": [1]},
        ],
    }


def test_contradictory_command_is_rejected():
    with pytest.raises(ValueError, match="start.*stop"):
        encode_command(start=True, stop=True, planner=True)


@pytest.mark.parametrize("field", ["start", "stop", "planner"])
@pytest.mark.parametrize("value", [0, 1, "false", None])
def test_command_flags_require_booleans(field, value):
    args = {"start": False, "stop": False, "planner": True, field: value}
    with pytest.raises(ValueError, match=field):
        encode_command(**args)


def test_token_reference_matches_installed_streamer_without_hand_permutation(golden):
    case = golden["pose"]
    packet = encode_token_reference(
        token=case["token"],
        left_hand=case["left"],
        right_hand=case["right"],
        frame_index=case["frame_index"],
    )
    assert hashlib.sha256(packet).hexdigest() == case["sha256"]
    assert len(packet) == 1604
    assert packet[:4] == b"pose"
    assert json.loads(packet[4:1284].rstrip(b"\0")) == {
        "v": 4,
        "endian": "le",
        "count": 1,
        "fields": [
            {"name": "token_state", "dtype": "f32", "shape": [1, 64]},
            {"name": "frame_index", "dtype": "i64", "shape": [1]},
            {"name": "left_hand_joints", "dtype": "f32", "shape": [1, 7]},
            {"name": "right_hand_joints", "dtype": "f32", "shape": [1, 7]},
        ],
    }
    assert struct.unpack_from("<64f", packet, 1284) == tuple(case["token"])
    assert struct.unpack_from("<q", packet, 1540) == (case["frame_index"],)
    assert struct.unpack_from("<7f", packet, 1548) == tuple(case["left"])
    assert struct.unpack_from("<7f", packet, 1576) == tuple(case["right"])


@pytest.fixture
def reference_args():
    return {"token": [0.0] * 64, "left_hand": [0.0] * 7, "right_hand": [0.0] * 7, "frame_index": 0}


@pytest.mark.parametrize("field", ["token", "left_hand", "right_hand"])
@pytest.mark.parametrize("delta", [-1, 1])
def test_reference_rejects_wrong_dimensions(reference_args, field, delta):
    reference_args[field] = [0.0] * (len(reference_args[field]) + delta)
    with pytest.raises(ValueError, match=field):
        encode_token_reference(**reference_args)


@pytest.mark.parametrize("field", ["token", "left_hand", "right_hand"])
@pytest.mark.parametrize(
    "value", [float("nan"), float("inf"), -float("inf"), 1e40, True, "0", None, [0]]
)
def test_reference_rejects_invalid_float32_values(reference_args, field, value):
    reference_args[field][0] = value
    with pytest.raises(ValueError, match=field):
        encode_token_reference(**reference_args)


@pytest.mark.parametrize("index", [-1, 2**63, 1.0, True, "1", None])
def test_reference_rejects_invalid_frame_index(reference_args, index):
    reference_args["frame_index"] = index
    with pytest.raises(ValueError, match="frame_index"):
        encode_token_reference(**reference_args)


@pytest.mark.parametrize("index", [0, 2**63 - 1])
def test_reference_preserves_int64_boundaries(reference_args, index):
    reference_args["frame_index"] = index
    packet = encode_token_reference(**reference_args)
    assert struct.unpack_from("<q", packet, 1540) == (index,)


# Tiny local copy of the kit's wire builders (zmq_planner_sender.py), so tests do not import the kit.
_DT = {np.dtype(np.float32): "f32", np.dtype(np.int64): "i64"}
_R_OPEN = [0.0, 0.724, 0.0, 0.4, 0.0, 0.4, 0.0]
_L_OPEN = [-v for v in _R_OPEN]


def _kit_header(fields, version=1):
    h = json.dumps(
        {"v": version, "endian": "le", "count": 1, "fields": fields}, separators=(",", ":")
    ).encode("utf-8")
    return h.ljust(1280, b"\x00")


def _kit_command(start, stop, planner):
    fields = [{"name": n, "dtype": "u8", "shape": [1]} for n in ("start", "stop", "planner")]
    return b"command" + _kit_header(fields) + struct.pack("BBB", start, stop, planner)


def _kit_planner_idle(left, right):
    fields = [
        {"name": "mode", "dtype": "i32", "shape": [1]},
        {"name": "movement", "dtype": "f32", "shape": [3]},
        {"name": "facing", "dtype": "f32", "shape": [3]},
        {"name": "speed", "dtype": "f32", "shape": [1]},
        {"name": "height", "dtype": "f32", "shape": [1]},
    ]
    payload = struct.pack("<i", 0) + struct.pack("<3f", 0, 0, 0) + struct.pack("<3f", 1, 0, 0)
    payload += struct.pack("<ff", -1.0, -1.0)
    for name, v in (("left_hand_joints", left), ("right_hand_joints", right)):
        fields.append({"name": name, "dtype": "f32", "shape": [len(v)]})
        payload += struct.pack(f"<{len(v)}f", *v)
    return b"planner" + _kit_header(fields) + payload


def _kit_pose(arrays):
    fields = [{"name": k, "dtype": _DT[v.dtype], "shape": list(v.shape)} for k, v in arrays.items()]
    body = b"".join(np.ascontiguousarray(v).tobytes() for v in arrays.values())
    return b"pose" + _kit_header(fields, 1) + body


def test_planner_idle_matches_kit_bytes():
    assert encode_planner_idle(_L_OPEN, _R_OPEN) == _kit_planner_idle(_L_OPEN, _R_OPEN)


def test_pose_window_matches_kit_bytes():
    ramp = np.arange(61 * 29, dtype=np.float64).reshape(61, 29) / 100.0
    quat = np.tile([1.0, 0.0, 0.0, 0.0], (61, 1))
    frames = np.arange(7, 68)
    expected = _kit_pose(
        {
            "joint_pos": ramp.astype(np.float32),
            "joint_vel": (ramp * 2).astype(np.float32),
            "body_quat": quat.astype(np.float32),
            "frame_index": frames.astype(np.int64),
            "left_hand_joints": np.array(_L_OPEN, np.float32),
            "right_hand_joints": np.array(_R_OPEN, np.float32),
        }
    )
    assert encode_pose_window(ramp, ramp * 2, quat, frames, _L_OPEN, _R_OPEN) == expected


@pytest.mark.parametrize(
    "start,stop,planner",
    [(True, False, True), (True, False, False), (False, True, False), (False, False, True)],
)
def test_command_matches_kit_bytes(start, stop, planner):
    assert encode_command(start=start, stop=stop, planner=planner) == _kit_command(
        start, stop, planner
    )


def _pose_args():
    n = 3
    return {
        "joint_pos": np.zeros((n, 29)),
        "joint_vel": np.zeros((n, 29)),
        "body_quat": np.tile([1.0, 0.0, 0.0, 0.0], (n, 1)),
        "frame_index": np.arange(n),
        "left_hand": _L_OPEN,
        "right_hand": _R_OPEN,
    }


@pytest.mark.parametrize(
    "key,value",
    [
        ("joint_pos", np.zeros((3, 28))),
        ("joint_vel", np.zeros((2, 29))),
        ("body_quat", np.zeros((3, 3))),
        ("frame_index", np.arange(2)),
        ("frame_index", np.arange(3, dtype=float)),
        ("left_hand", [0.0] * 6),
        ("right_hand", [0.0] * 8),
        ("joint_pos", np.full((3, 29), np.nan)),
        ("joint_vel", np.full((3, 29), np.inf)),
        ("joint_pos", np.full((3, 29), 1e300)),
        ("body_quat", np.full((3, 4), np.nan)),
        ("left_hand", [np.nan] * 7),
        ("joint_pos", np.zeros((0, 29))),
    ],
)
def test_pose_window_rejects_bad_input(key, value):
    args = _pose_args()
    args[key] = value
    with pytest.raises(ValueError):
        encode_pose_window(**args)
