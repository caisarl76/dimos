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

"""The G1 sim agent with an authored cockpit: head camera over the agent chat on
the left, costmap and path on the right. No click or teleop: the agent owns goals.

Separate file on purpose: cockpit() needs the [web] extra at import time,
and `unitree-g1-agentic` itself must stay importable without it.
"""

from dimos.core.coordination.blueprints import autoconnect
from dimos.robot.unitree.g1.blueprints.unitree_g1_agentic import unitree_g1_agentic
from dimos.web.cockpit import Chat, Col, Map2D, Row, Stats, Video, cockpit

unitree_g1_agentic_cockpit = autoconnect(
    unitree_g1_agentic,
    cockpit(
        layout=Row(
            Col(Video("color_image", title="Head camera"), Chat(title="Agent")),
            Map2D(path="path", title="Costmap and path"),
            shares=[1, 1],
        ),
        pages=[Stats()],
    ),
)
