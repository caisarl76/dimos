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


"""Agent skills for SONIC navigation, beside the pc2 execution owner.

By default the skills only act inside a navigation request the operator began: they
never call begin_navigation (operator decision, 2026-10-21). Setting
``auto_begin_navigation`` lets walk_to begin one itself; it is for supervised tests
and simulation, never the default on a robot. pc2 has no position, so a
goal is sent relative to the robot (base_link) and the workstation peer turns it
into odom. An LLM agent on the workstation reaches them through McpServer.
"""

from __future__ import annotations

import math
import time
from typing import Any, Protocol

from dimos.agents.annotation import skill
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.hosted.protocol import is_hosted_rpc_name
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.robot.unitree.g1.sonic_navigation_frames import namespaced_frame
from dimos.spec.utils import Spec

# Bounds for one agent goal: about what an operator watches at once.
MAX_FORWARD_M = 3.0
MAX_LEFT_M = 2.0
MIN_DISTANCE_M = 0.3
# A turn in place ends once the heading is within the planner's 0.35 rad (20 deg)
# arrival tolerance, so smaller turns would not move. The real G1 turns in place at
# 2-5 deg/s and the planner gives up a rotation after 30 s, so cap one turn at 90 deg.
MIN_TURN_DEG = 30.0
MAX_TURN_DEG = 90.0
# The peer serves one control request at a time and answers a status call that
# arrives meanwhile with fault "control_busy" (not a planner fault). On 222 an LLM
# read it as a fault and stopped the robot (session 2026-12-04-4), so ask again.
BUSY_RETRIES = 3
BUSY_RETRY_SECONDS = 0.1
# After begin_navigation the session rearms, then turns active on native feedback.
_ACTIVE_WAIT_S = 2.0


class SonicNavigationExecutionSpec(Spec, Protocol):
    def get_navigation_status(self) -> dict[str, Any]: ...
    def begin_navigation(self) -> dict[str, Any]: ...
    def set_navigation_goal(self, request_id: str, goal: PoseStamped) -> bool: ...
    def end_navigation(self) -> dict[str, Any]: ...


class SonicNavigationPeerStatusSpec(Spec, Protocol):
    def get_navigation_peer_status(self) -> dict[str, Any]: ...


class SonicNavigationSkillsConfig(ModuleConfig):
    # The operator gate. False: only the operator begins a navigation session.
    auto_begin_navigation: bool = False


class SonicNavigationSkills(Module):
    config: SonicNavigationSkillsConfig
    _execution: SonicNavigationExecutionSpec
    _peer: SonicNavigationPeerStatusSpec

    @rpc
    def start(self) -> None:
        # A Host's own environment can set this where the root's fleet validator cannot see it;
        # after a heartbeat expiry an agent must not re-open a session (spec 6.8, no resume).
        if is_hosted_rpc_name(self.config.rpc_name) and self.config.auto_begin_navigation:
            raise RuntimeError("a hosted SonicNavigationSkills refuses auto_begin_navigation")
        super().start()

    @skill
    def walk_to(self, forward_m: float, left_m: float = 0.0) -> str:
        """Walk to a point relative to where the robot stands now, avoiding obstacles.

        Works only while the operator has begun a navigation session. Returns at once;
        call navigation_status to follow progress.

        Args:
            forward_m: Metres ahead of the robot, 0 to 3.
            left_m: Metres to the robot's left (negative is right), -2 to 2.
        """
        if not (
            math.isfinite(forward_m)
            and math.isfinite(left_m)
            and 0.0 <= forward_m <= MAX_FORWARD_M
            and abs(left_m) <= MAX_LEFT_M
            and math.hypot(forward_m, left_m) >= MIN_DISTANCE_M
        ):
            return (
                f"Refused: the target must be 0-{MAX_FORWARD_M:g} m ahead, within "
                f"{MAX_LEFT_M:g} m to either side and at least {MIN_DISTANCE_M:g} m away."
            )
        return self._send_goal(
            forward_m,
            left_m,
            math.atan2(left_m, forward_m),
            f"Walking to {forward_m:.2f} m ahead, {left_m:.2f} m left.",
        )

    @skill
    def turn_in_place(self, left_deg: float) -> str:
        """Turn on the spot without walking. The turn ends within about 20 degrees of
        the asked angle and takes 10-40 s; follow it with navigation_status.

        Works only while the operator has begun a navigation session. Returns at once.
        The planner refuses the turn when an obstacle is within about 0.4 m, or
        cancels it if the robot moves off the spot; it never walks during a turn. A
        refused turn leaves the planner idle within seconds with the robot facing the
        same way: before the next step, check with observe if you have it, or ask
        the operator. For more than 90 degrees, wait until navigation_status shows the planner idle,
        then turn again.

        Args:
            left_deg: Degrees to turn, positive to the left, negative to the right;
                30 to 90 either way.
        """
        if not (math.isfinite(left_deg) and MIN_TURN_DEG <= abs(left_deg) <= MAX_TURN_DEG):
            return (
                f"Refused: the turn must be {MIN_TURN_DEG:g}-{MAX_TURN_DEG:g} degrees "
                "to either side."
            )
        side = "left" if left_deg > 0 else "right"
        return self._send_goal(
            0.0,
            0.0,
            math.radians(left_deg),
            f"Turning {abs(left_deg):.0f} degrees {side} in place.",
        )

    def _send_goal(self, forward_m: float, left_m: float, yaw: float, started: str) -> str:
        status = self._execution.get_navigation_status()
        if status.get("phase") != "active" and self.config.auto_begin_navigation:
            try:
                self._execution.begin_navigation()
            except Exception as exc:
                return f"Not walking: could not begin a navigation session: {exc}"
            deadline = time.monotonic() + _ACTIVE_WAIT_S
            status = self._execution.get_navigation_status()
            while status.get("phase") != "active" and time.monotonic() < deadline:
                time.sleep(0.05)
                status = self._execution.get_navigation_status()
        if status.get("phase") != "active" or not status.get("request_id"):
            return (
                f"Not walking: no active navigation session (phase {status.get('phase')}). "
                "The operator must begin one first."
            )
        goal = PoseStamped(
            frame_id=namespaced_frame(self, "base_link"),
            position=Vector3(forward_m, left_m, 0.0),
            orientation=Quaternion.from_euler(Vector3(0.0, 0.0, yaw)),
        )
        try:
            accepted = self._execution.set_navigation_goal(status["request_id"], goal)
        except Exception as exc:
            return f"Goal refused: {exc}"
        if accepted is not True:
            return "Goal refused by the navigation stack."
        return started

    @skill
    def stop_walking(self) -> str:
        """Stop walking now and end the navigation session (the operator begins a new one)."""
        status = self._execution.end_navigation()
        return f"Stopping: navigation phase {status.get('phase')}."

    @skill
    def navigation_status(self) -> str:
        """Report the navigation session and the planner's progress toward the goal."""
        status = self._execution.get_navigation_status()
        try:
            for attempt in range(BUSY_RETRIES):
                if attempt:
                    time.sleep(BUSY_RETRY_SECONDS)
                peer = self._peer.get_navigation_peer_status()
                if peer.get("fault") != "control_busy":
                    break
            if peer.get("fault") == "control_busy":
                planner = "planner busy answering another request (not a fault); ask again"
            else:
                planner = f"planner state {peer.get('state')}, fault {peer.get('fault')}"
        except Exception as exc:
            planner = f"peer status unavailable ({type(exc).__name__})"
        return f"Navigation phase {status.get('phase')}, fault {status.get('fault')}; {planner}."


sonic_navigation_skills = SonicNavigationSkills.blueprint
