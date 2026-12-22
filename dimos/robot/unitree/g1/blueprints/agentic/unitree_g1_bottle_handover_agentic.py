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

"""G1 bottle handover: the BottleHandover module, its MCP server and an LLM agent that relays the user's requests.

The key console (python -m dimos.robot.unitree.g1.handover.console, in tmux) must run beside it: it alone sends to
the SONIC deploy. See docs/superpowers/specs/2026-12-17-g1-bottle-handover-skill-design.md.
"""

from dimos.agents.agent import Agent
from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect
from dimos.robot.unitree.g1.handover.module import BottleHandover
from dimos.robot.unitree.g1.handover.prompts import BOTTLE_HANDOVER_SYSTEM_PROMPT

unitree_g1_bottle_handover_agentic = autoconnect(
    BottleHandover.blueprint(),
    McpServer.blueprint(),
    Agent.blueprint(
        model="openai:openai/gpt-6.1-terra", system_prompt=BOTTLE_HANDOVER_SYSTEM_PROMPT
    ),
).global_config(n_workers=3)
