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

"""The pc2 agentic navigation graph plus the head camera and the agent's observe skill.

G1HeadCamera reads the frames that ``g1_head_camera_server.py`` publishes on pc2
(a separate process; start it before this graph). RGB only: no depth, no camera_info.
"""

from dimos.agents.skills.observe_skill import ObserveSkill
from dimos.core.coordination.blueprints import autoconnect
from dimos.robot.unitree.g1.blueprints.navigation.unitree_g1_sonic_navigation_pc2_agentic import (
    unitree_g1_sonic_navigation_pc2_agentic,
)
from dimos.robot.unitree.g1.head_camera import G1HeadCamera

unitree_g1_sonic_navigation_pc2_agentic_camera = autoconnect(
    unitree_g1_sonic_navigation_pc2_agentic,
    # The camera server listens on pc2 itself, on its default port, on every robot.
    G1HeadCamera.blueprint(endpoint="tcp://127.0.0.1:5555"),
    ObserveSkill.blueprint(),
)
