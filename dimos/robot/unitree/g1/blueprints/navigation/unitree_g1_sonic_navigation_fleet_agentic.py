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

"""The SONIC navigation fleet plus each robot's skills, one McpServer and one agent.

Tools are named per robot (g1_222__walk_to moves robot 222). The skills run beside the
McpServer on this machine; the operator still begins each robot's navigation request.

    ROBOT_IPS=192.168.0.222,192.168.0.224 dimos run unitree-g1-sonic-navigation-fleet-agentic
"""

from dimos.agents.agent import Agent
from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.global_config import global_config
from dimos.robot.unitree.g1.blueprints.agentic.unitree_g1_sonic_navigation_agent import (
    G1_SONIC_NAVIGATION_MODEL,
)
from dimos.robot.unitree.g1.sonic_navigation_fleet import fleet_parts, fleet_prompt
from dimos.robot.unitree.g1.sonic_navigation_graph import (
    validate_sonic_navigation_fleet,
    validate_sonic_navigation_fleet_placement,
)

unitree_g1_sonic_navigation_fleet_agentic = (
    autoconnect(
        fleet_parts(global_config, skills=True),
        # The skills reach robot motion: loopback only.
        McpServer.blueprint(host="127.0.0.1"),
        Agent.blueprint(model=G1_SONIC_NAVIGATION_MODEL, system_prompt=fleet_prompt(global_config)),
    )
    .global_config(robot_model="unitree_g1", viewer="none")
    .placement_validators(validate_sonic_navigation_fleet_placement)
    .validators(validate_sonic_navigation_fleet)
)
