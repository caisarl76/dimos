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

"""G1 with a frontier LLM agent: planner walking and the head camera, on the GR00T WBC MuJoCo sim.

The default model is gpt-6.2-astra on genon, which serves only chat completions and
names models ``openai/<model>``; set ``OPENAI_BASE_URL=https://api.genon.ai/v1`` and
``OPENAI_API_KEY`` to the genon key. Pick another model with
``--agent.model anthropic:claude-opus-5-5`` (or ``google_genai:...``, ``openai:...``).
The real G1 walks with the SONIC stack, which is not ported yet, so the blueprint
refuses to build without ``--simulation mujoco``.
The ``unitree-g1-agentic-cockpit`` blueprint adds a cockpit (camera, map, chat, stats) to it.
"""

from dimos.agents.agent import Agent
from dimos.agents.mcp.mcp_server import McpServer
from dimos.agents.skills.move_to import MoveToSkillContainer
from dimos.agents.skills.observe_skill import ObserveSkill
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.global_config import global_config
from dimos.robot.unitree.g1.base_tf import G1BaseTf
from dimos.robot.unitree.g1.blueprints.primitive.unitree_g1_groot_wbc import (
    unitree_g1_groot_wbc,
)
from dimos.robot.unitree.g1.system_prompt import G1_SYSTEM_PROMPT


def _requires_mujoco() -> str | None:
    if global_config.simulation == "mujoco":
        return None
    return (
        "unitree-g1-agentic runs only with --simulation mujoco until the G1-SONIC "
        "hardware stack is ported"
    )


unitree_g1_agentic = autoconnect(
    unitree_g1_groot_wbc,
    G1BaseTf.blueprint(),
    MoveToSkillContainer.blueprint(),
    ObserveSkill.blueprint(),
    McpServer.blueprint(),
    Agent.blueprint(model="openai:openai/gpt-6.2-astra", system_prompt=G1_SYSTEM_PROMPT),
).requirements(_requires_mujoco)
