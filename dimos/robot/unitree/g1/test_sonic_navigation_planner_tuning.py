# Copyright 2025-2026 Dimensional Inc.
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

"""The SONIC sim runs the real controller, so it must not get the Go2 simulation tuning."""

import math

from dimos.core.global_config import GlobalConfig
from dimos.navigation.go2.replanning_a_star.module import ReplanningAStarPlanner
from dimos.robot.unitree.g1.blueprints.navigation.unitree_g1_sonic_navigation_peer import (
    peer_parts,
)
from dimos.robot.unitree.g1.sonic_navigation import NavigationLimits


def _planner_kwargs() -> dict[str, object]:
    (atom,) = [
        a for a in peer_parts().solidify().active_blueprints if a.module is ReplanningAStarPlanner
    ]
    return dict(atom.kwargs)


def test_peer_blueprint_pins_simulation_tuning_off() -> None:
    assert _planner_kwargs()["simulation_tuning"] is False


def test_simulated_peer_planner_never_rotates_above_the_commissioned_yaw_rate() -> None:
    module = ReplanningAStarPlanner(g=GlobalConfig(simulation="mujoco"), **_planner_kwargs())
    try:
        wz = module._planner._local_planner._controller.rotate(math.pi / 2).angular.z
    finally:
        module.stop()
    assert 0.0 < abs(wz) <= NavigationLimits().max_yaw_rate + 1e-9
