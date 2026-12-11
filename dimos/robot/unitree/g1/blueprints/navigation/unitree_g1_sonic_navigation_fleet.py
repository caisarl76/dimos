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

"""SONIC navigation for the robots in ROBOT_IPS, one run, no agent (spec 6.4).

Each robot's pc2 half runs on its Host g1-<id> (started on that pc2); the peer halves run on
the Host of this machine. The fleet validators run before any fragment starts:

    ROBOT_IPS=192.168.0.222,192.168.0.224 dimos run unitree-g1-sonic-navigation-fleet
"""

from dimos.core.global_config import global_config
from dimos.robot.unitree.g1.sonic_navigation_fleet import fleet_parts
from dimos.robot.unitree.g1.sonic_navigation_graph import (
    validate_sonic_navigation_fleet,
    validate_sonic_navigation_fleet_placement,
)

# No n_workers: globals reach every Host; each Host sets its own in its environment.
unitree_g1_sonic_navigation_fleet = (
    fleet_parts(global_config, skills=False)
    .global_config(robot_model="unitree_g1", viewer="none")
    .placement_validators(validate_sonic_navigation_fleet_placement)
    .validators(validate_sonic_navigation_fleet)
)
