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

"""Recorded G1 dances through the stock SONIC deploy, started from a web page. No LLM agent.

Run it on the robot's PC2 after the operator starts the stock deploy (docker/g1-demo/pc2-dance.sh
and RUNBOOK.md "Dance on PC2"):

    dimos run unitree-g1-sonic-dance --sonicdancepage.host=0.0.0.0 \\
        --sonicmotionplayer.kit-dir=~/dance/kit

The page is http://<pc2-ip>:7790/ (`--sonicdancepage.port`): a Play button per motion. Engage,
disengage, pause and stop are not on the page; the person at the robot's terminal does them.
MCP stays on loopback, so only a shell on PC2 can pause or stop.
"""

from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect
from dimos.robot.unitree.g1.sonic_dance_page import SonicDancePage
from dimos.robot.unitree.g1.sonic_motion_player import SonicMotionPlayer

unitree_g1_sonic_dance = autoconnect(
    SonicMotionPlayer.blueprint(),
    McpServer.blueprint(),
    SonicDancePage.blueprint(),
)
