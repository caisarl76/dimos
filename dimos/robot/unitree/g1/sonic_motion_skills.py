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

"""One robot's dance skills on the workstation (fleet motion design 6.1, 6.4).

In the fleet blueprint each robot namespace `g1_<id>` has this module on the workstation, beside
the McpServer, and its SonicMotionExecutor on the robot's PC2. The skills call the executor; the
result of a play comes back as a tool update when the executor reports that run ended.
"""

from __future__ import annotations

import threading
from typing import Any, Protocol

from dimos.agents.annotation import current_skill_context, skill
from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.agents.skill_result import NOT_STARTED, SkillResult
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.robot.unitree.g1.sonic_motion_fleet_core import wiring_problem
from dimos.spec.utils import Spec
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

TOOL = "play_motion"
LINK_LOST = "Link to the robot lost; the result is unknown."
NOT_REPORTED = "The robot no longer reports this motion; the result is unknown."
SYNC_PAUSE = "A synchronized run cannot be paused from the workstation."
STOPPED = "The workstation side stopped; the robot's result is not known here."


class MotionExecutorSpec(Spec, Protocol):
    def play(self, name: str, music: bool = True) -> dict[str, Any]: ...
    def stop_motion(self) -> str: ...
    def pause_motion(self) -> str: ...
    def get_motion_status(self) -> dict[str, Any]: ...
    def list_motions(self) -> list[str]: ...


class FleetStopSpec(Spec, Protocol):
    def stop_one(self, robot: str) -> str: ...


class SonicMotionSkillsConfig(ModuleConfig):
    robot_id: str = ""  # this robot's id in the fleet (for the fleet's stop)
    poll_s: float = 0.2  # status poll while a play is followed (5 Hz)
    lost_after: int = 3  # failed status reads in a row that end the follow as "link lost"
    call_timeout_s: float = 0.3  # per status read; "link lost" takes about 3 x (poll + this)


class SonicMotionSkills(Module):
    """Dance skills for one robot; the motion runs on that robot's executor."""

    config: SonicMotionSkillsConfig
    _executor: MotionExecutorSpec
    _fleet: FleetStopSpec | None = None  # the workstation's fleet module, when there is one

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._halt = threading.Event()  # set by stop(): every follow thread ends
        self._follows: set[threading.Thread] = set()

    @rpc
    def start(self) -> None:
        super().start()
        # Its play and the fleet's stop for robot_id must reach one robot (review R5-1). With
        # a fleet, an empty id would skip its coordinated stop (review R7-8).
        if self._fleet is not None and not self.config.robot_id:
            raise ValueError("SonicMotionSkills: a fleet's robot skills need robot_id")
        if self.config.robot_id:
            why = wiring_problem(self._executor, self.config.robot_id)
            if why is not None:
                raise ValueError(f"SonicMotionSkills: {why}")

    @rpc
    def stop(self) -> None:
        self._halt.set()
        for thread in list(self._follows):
            thread.join(timeout=2.0)
        super().stop()

    @skill(uses=[CAP_MOVEMENT], lifecycle="background")
    def play_motion(self, name: str, music: bool = True) -> str | SkillResult:
        """Play a named recorded whole-body motion (a dance) on this robot, legs included.

        Requires the operator to have engaged SONIC control at the robot; this skill never starts
        or stops control. The robot holds the motion's start pose for a moment, plays the motion,
        then returns to the start pose and SONIC's planner takes over standing. Call this robot's
        stop_motion to stop early. Returns at once; a tool update reports the result.

        Args:
            name: The motion's name, as in the robot's dance kit (for example "bad_hit").
            music: Play the motion's music on this robot's speaker.
        """
        reply = self._executor.play(name, music)
        text = str(reply.get("text", ""))
        play_id = reply.get("play_id")
        if not reply.get("ok") or not play_id:
            if (current_skill_context() or {}).get("acquire_token"):
                # Nothing started, no stream will release this call's movement hold: the
                # MCP server gives it back at once, to a play still followed if this call took
                # its hold over (CapabilityRegistry.undo; reviews PR60-6, R5-8, R9-5).
                return SkillResult(message=text, metadata={NOT_STARTED: True})
            return text
        self.start_tool(TOOL)
        key = self._detach_stream(str(play_id))
        thread = threading.Thread(
            target=self._follow, args=(key, str(play_id)), name=f"follow-{play_id}", daemon=True
        )
        self._follows.add(thread)
        thread.start()
        return text

    @skill
    def stop_motion(self) -> str:
        """Stop this robot's running motion: it slows to a stop where both feet are level, returns to the start pose, then SONIC's planner takes over standing."""
        if self._fleet is not None and self.config.robot_id:
            # The fleet's stop: in a synchronized run every robot stops at once (design 6.10).
            return self._fleet.stop_one(self.config.robot_id)
        return self._executor.stop_motion()

    @skill
    def pause_motion(self) -> str:
        """Pause this robot's running motion: it slows to a stop where both feet are level and holds that pose. Use stop_motion to return to the start pose."""
        status = self._executor.get_motion_status()
        if status.get("sync") and not status.get("detached"):
            return SYNC_PAUSE
        return self._executor.pause_motion()

    @skill
    def motion_status(self) -> str:
        """This robot's dance state: what plays, how far, and the last result."""
        return _describe(self._executor.get_motion_status())

    def _detach_stream(self, play_id: str) -> str:
        """Move the stream just opened under TOOL to a key of this play's own, so a later play
        opens a fresh stream and this play's report touches only its own (as the player does)."""
        key = f"{TOOL}#{play_id}"
        with self._tools_lock:
            stream = self._tools.pop(TOOL, None)
            if stream is not None:
                self._tools[key] = stream
        return key

    def _read_status(self) -> Any:
        """One status read with the per-call timeout (a Spec call would wait 120 s)."""
        proxy: Any = self._executor
        if not hasattr(proxy, "rpc"):  # a plain object in unit tests
            return proxy.get_motion_status()
        result, unsubscribe = proxy.rpc.call_sync(
            f"{proxy.remote_name}/get_motion_status",
            ((), {}),
            rpc_timeout=self.config.call_timeout_s,
        )
        unsubscribe()
        return result

    def _follow(self, key: str, play_id: str) -> None:
        """Read the status until the executor reports this play ended; send its result.
        A failed read, a timeout or a status that is not a dict counts as one failure."""
        failed = 0
        text = LINK_LOST
        try:
            while not self._halt.wait(self.config.poll_s):
                try:
                    status = self._read_status()
                    if not isinstance(status, dict):
                        raise TypeError(f"bad status {type(status).__name__}")
                    failed = 0
                except Exception:
                    failed += 1
                    if failed >= self.config.lost_after:
                        break
                    continue
                last = status.get("last")
                if isinstance(last, dict) and last.get("run_id") == play_id:
                    text = str(last.get("text", ""))
                    break
                if status.get("run_id") != play_id:
                    text = NOT_REPORTED
                    break
            else:
                text = STOPPED
        finally:
            try:
                self.tool_update(key, text)
            finally:
                try:
                    self.stop_tool(key)
                finally:
                    self._follows.discard(threading.current_thread())


def _describe(status: dict[str, Any]) -> str:
    """A short line for the agent and the operator."""
    state = status.get("state", "unknown")
    parts = [f"state {state}"]
    if status.get("name"):
        parts.append(f"motion {status['name']} at {float(status.get('motion_time_s') or 0):.1f} s")
    if status.get("leaving"):
        parts.append(f"ending ({status['leaving']})")
    parts.append("engaged" if status.get("engaged") else "not engaged")
    if status.get("engaged") and not status.get("approved"):
        parts.append(f"needs a new engage: {status.get('why') or 'see the robot'}")
    if not status.get("feedback_fresh"):
        parts.append("no fresh feedback from the SONIC deploy")
    last = status.get("last")
    if isinstance(last, dict):
        parts.append(f"last result: {last.get('text')}")
    return "; ".join(parts)
