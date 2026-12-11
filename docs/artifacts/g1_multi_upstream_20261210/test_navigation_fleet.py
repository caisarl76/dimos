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

"""The fleet harness's reading of reference packets: what counts as idle after a stop."""

import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parent))

from demo_navigation_fleet import decode_reference, idle_rows

from dimos.robot.unitree.g1.sonic_navigation import (
    PlannerIntent,
    encode_navigation_control,
    encode_planner,
)
from dimos.robot.unitree.g1.sonic_reference import encode_command


def heading(yaw: float) -> tuple[float, float, float]:
    return (math.cos(yaw), math.sin(yaw), 0.0)


def planner(mode: int, facing_yaw: float, speed: float = 0.0) -> dict:
    movement = heading(0.0) if mode else (0.0, 0.0, 0.0)
    row = decode_reference(
        encode_planner(
            PlannerIntent(mode, movement, heading(facing_yaw), speed), sequence=1, deadline=1.0
        )
    )
    assert row is not None
    return row


def test_packets_decode_to_their_fields() -> None:
    walk = planner(1, 0.1, 0.2)
    assert walk["mode"] == 1 and math.isclose(walk["speed"], 0.2, rel_tol=1e-6)
    assert math.isclose(math.atan2(walk["facing"][1], walk["facing"][0]), 0.1, rel_tol=1e-6)
    end = decode_reference(encode_navigation_control("end", sequence=2, deadline=1.0))
    assert end == {"topic": "command", "action": "end"}
    # The operator's mode-only start command carries no navigation action.
    assert decode_reference(encode_command(start=True, stop=False, planner=True)) is None


def test_idle_is_silence_or_idle_packets_holding_one_heading() -> None:
    assert idle_rows([])["idle"]
    assert idle_rows([planner(0, 0.5), planner(0, 0.51)])["idle"]
    assert not idle_rows([planner(0, 0.5), planner(1, 0.5, 0.1)])["idle"]
    # A turn in place: mode 0, zero speed, the facing moving.
    turn = idle_rows([planner(0, 0.5), planner(0, 0.6)])
    assert not turn["idle"] and turn["walk_packets"] == 0
    assert math.isclose(turn["facing_spread_rad"], 0.1, rel_tol=1e-3)
    # Across +-pi the spread is the short way round.
    assert idle_rows([planner(0, math.pi - 0.005), planner(0, -math.pi + 0.005)])["idle"]
