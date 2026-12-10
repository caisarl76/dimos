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

"""G1 MID-360 mount and waist chain for SONIC navigation, read from g1.urdf.

The URDF does not carry the MID-360's upside-down mounting, so the torso edge
adds a 180 degree roll (as the groot_wbc blueprint does). yourdfpy has no
aarch64 build, so the joint origins are read with the standard library.
"""

from __future__ import annotations

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3

G1_URDF = Path(__file__).resolve().parent / "g1.urdf"

# rt/lowstate motor indices, ordering from make_humanoid_joints("g1").
WAIST_YAW_IDX = 12
WAIST_ROLL_IDX = 13
WAIST_PITCH_IDX = 14


def _origin(joint: str) -> tuple[Vector3, Vector3]:
    node = ET.parse(G1_URDF).getroot().find(f"joint[@name='{joint}']/origin")
    assert node is not None, f"{joint} has no origin in {G1_URDF}"
    xyz, rpy = ([float(v) for v in node.get(k, "0 0 0").split()] for k in ("xyz", "rpy"))
    return Vector3(*xyz), Vector3(*rpy)


_MID360_XYZ, _MID360_RPY = _origin("mid360_joint")
_WAIST_ROLL_XYZ, _ = _origin("waist_roll_joint")


def torso_to_mid360() -> Transform:
    """torso_link -> the MID-360's own frame: URDF mount plus the upside-down roll."""
    return Transform(
        translation=_MID360_XYZ,
        rotation=Quaternion.from_euler(_MID360_RPY)
        * Quaternion.from_euler(Vector3(math.pi, 0.0, 0.0)),
        frame_id="torso_link",
        child_frame_id="mid360_link",
    )


def base_to_torso(waist_yaw: float, waist_roll: float, waist_pitch: float) -> Transform:
    """base_link -> torso_link through the g1.urdf waist chain."""
    yaw = Transform(
        rotation=Quaternion.from_euler(Vector3(0.0, 0.0, waist_yaw)),
        frame_id="base_link",
        child_frame_id="waist_yaw_link",
    )
    roll = Transform(
        translation=_WAIST_ROLL_XYZ,
        rotation=Quaternion.from_euler(Vector3(waist_roll, 0.0, 0.0)),
        frame_id="waist_yaw_link",
        child_frame_id="waist_roll_link",
    )
    pitch = Transform(
        rotation=Quaternion.from_euler(Vector3(0.0, waist_pitch, 0.0)),
        frame_id="waist_roll_link",
        child_frame_id="torso_link",
    )
    return yaw + roll + pitch
