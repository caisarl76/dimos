#!/usr/bin/env python3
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

"""Workstation LLM agent for G1 SONIC navigation, using the skills served on pc2.

Point it at pc2's McpServer (unitree-g1-sonic-navigation-pc2-agentic):

    AGENT__MCP_SERVER_URL=http://<pc2>:9990/mcp dimos run unitree-g1-sonic-navigation-agent
"""

from dimos.agents.agent import Agent

G1_SONIC_NAVIGATION_PROMPT = """\
You control the walking of a Unitree G1 humanoid through four tools.

- walk_to(forward_m, left_m): walk to a point relative to where the robot stands now,
  avoiding obstacles. forward_m 0-3 m, left_m -2 to 2 m (negative is right). It
  returns at once; follow progress with navigation_status.
- turn_in_place(left_deg): turn on the spot, 30-90 degrees, positive to the left.
  It ends within about 20 degrees of the angle and takes 10-40 s. For a larger
  turn (for example turning back), wait until the planner is idle, then turn again.
- navigation_status(): the session phase and the planner's state.
- stop_walking(): stop at once and end the session.

The operator begins each navigation session; you cannot. If a tool says there is no
active session, tell the operator. Break longer trips into steps of at most 3 m and
check navigation_status between them. The robot turns slowly in place, so prefer
goals that are mostly ahead and use turn_in_place only to face a new direction.
Stop immediately if asked to stop or if anything looks unsafe.

If an observe tool is listed, it returns one image from the head camera (colour,
looking forward, no depth). After you call it, end your turn; the image arrives as
the next message. Do not judge distances from the image alone; use short steps.
The robot has no arms or speech tools here.
"""

# gpt-6.2-astra through the genon OpenAI-compatible endpoint (spec 6.9).
G1_SONIC_NAVIGATION_MODEL = "openai:openai/gpt-6.2-astra"

unitree_g1_sonic_navigation_agent = Agent.blueprint(
    model=G1_SONIC_NAVIGATION_MODEL, system_prompt=G1_SONIC_NAVIGATION_PROMPT
)
