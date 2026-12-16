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

"""Recorded G1 dances on the robots in ROBOT_IPS, from one run on the workstation (issue #48).

Each robot's SonicMotionExecutor runs on its Host g1-<id> (started on its PC2, beside the stock
SONIC deploy); its skills run here, beside one McpServer on loopback. The person at each robot
engages and disengages on that PC2's local endpoint (POST http://127.0.0.1:7791/engage,
/disengage); the key console (sonic_dance_keys.py --local-port 7791) pauses and stops. The
executor has no engage RPC (RUNBOOK.md section 10). The fleet page
(http://127.0.0.1:7792/ by default; --sonicfleetdancepage.host <LAN address> to share it) plays
and stops one robot or all. The fleet validators run before any fragment starts:

    ROBOT_IPS=192.168.0.222,192.168.0.224 dimos run unitree-g1-sonic-dance-fleet
"""

from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.global_config import global_config
from dimos.robot.unitree.g1.sonic_dance_fleet import (
    dance_fleet_parts,
    validate_dance_fleet,
    validate_dance_fleet_placement,
)
from dimos.robot.unitree.g1.sonic_fleet_dance_page import SonicFleetDancePage

# No n_workers: globals reach every Host; each Host sets its own in its environment.
unitree_g1_sonic_dance_fleet = (
    autoconnect(
        dance_fleet_parts(global_config),
        McpServer.blueprint(host="127.0.0.1"),
        SonicFleetDancePage.blueprint(),
    )
    .global_config(robot_model="unitree_g1", viewer="none")
    .placement_validators(validate_dance_fleet_placement)
    .validators(validate_dance_fleet)
)
