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

"""Robot-agnostic navigation skills: move_to, stop_moving, wait, current_time."""

from __future__ import annotations

import datetime
import math
import threading
import time
from typing import Any

from dimos.agents.annotation import skill
from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.agents.skill_result import SkillResult
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.navigation.base import NavigationState
from dimos.navigation.go2.replanning_a_star.spec import NavigationInterfaceSpec

_POSE_TIMEOUT = 5.0

# stop_moving confirms a stop once the pose moved less than this over _STILL_WINDOW seconds.
_STOP_TIMEOUT = 5.0
_STILL_WINDOW = 0.5
_STILL_DISTANCE_M = 0.02
_STILL_HEADING_DEG = 2.0


def _goal_pose(
    current: PoseStamped, x: float, y: float, degrees: float | None, relative: bool
) -> PoseStamped:
    """Where move_to sends the robot, in the world frame."""
    euler = current.orientation.to_euler()
    if relative:
        position = current.position + current.orientation.rotate_vector(Vector3(x, y, 0))
        yaw = euler.yaw + math.radians(degrees or 0.0)
    else:
        position = Vector3(x, y, current.position.z)
        yaw = euler.yaw if degrees is None else math.radians(degrees)
    orientation = Quaternion.from_euler(Vector3(euler.roll, euler.pitch, yaw))
    return PoseStamped(position=position, orientation=orientation, frame_id="world")


def _pose_text(pose: PoseStamped) -> str:
    yaw = math.degrees(pose.orientation.to_euler().yaw)
    return f"x={pose.position.x:.2f} y={pose.position.y:.2f} heading={yaw:.0f}deg"


class MoveToSkillContainer(Module):
    """Navigation skills that work on any robot with a NavigationInterfaceSpec planner."""

    _navigation: NavigationInterfaceSpec

    tf: In[TFMessage]

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        # A second move_to (or stop_moving) supersedes a running one via the generation.
        self._lock = threading.Lock()
        self._generation = 0
        self._active = False

    @rpc
    def start(self) -> None:
        super().start()
        # Subscribe before the first skill call so incoming poses are retained.
        self.tfbuffer  # noqa: B018

    @rpc
    def stop(self) -> None:
        super().stop()

    @skill(uses=[CAP_MOVEMENT])
    def move_to(
        self, x: float = 0.0, y: float = 0.0, degrees: float | None = None, relative: bool = False
    ) -> SkillResult:
        """Move to a position and wait until the robot arrives or gives up.

        By default x, y are world coordinates in meters: the frame odometry and the
        lidar readouts use, +x east and +y north. degrees is the world heading to
        face on arrival (0 = +x, 90 = +y).

        With relative=True, x is forward and y is left in meters from where the
        robot stands now, and degrees is a turn relative to its current heading.

        Example calls:

            move_to(x=3.2, y=-0.5)                   # go to world (3.2, -0.5)
            move_to(x=3.2, y=-0.5, degrees=90)       # ...and end up facing north
            move_to(x=2, y=-1, relative=True)        # 2 m forward, 1 m right
            move_to(x=-1, relative=True)             # back up 1 m
            move_to(degrees=-90, relative=True)      # turn right 90 degrees in place
            move_to(y=3, degrees=90, relative=True)  # 3 m left, and face that way

        Returns the outcome and where the robot ended up, in world coordinates.
        """
        x, y = float(x), float(y)
        degrees = None if degrees is None else float(degrees)

        with self._lock:
            self._generation += 1
            generation = self._generation
            replacing = self._active
            self._active = True
        try:
            if replacing:
                self._navigation.cancel_goal(reason="move_to: replaced by a newer move_to")

            # Startup may complete before the first TF message reaches this module.
            tf = self.tfbuffer.get("world", "base_link", forward_tolerance=_POSE_TIMEOUT)
            if tf is None:
                return SkillResult(
                    "Failed to get the position of the robot.",
                    metadata=_move_metadata("no_pose", None, None, None),
                )

            goal = _goal_pose(tf.to_pose(), x, y, degrees, relative)
            self._navigation.set_goal(goal)
            text, outcome, reason = self._wait_for_goal(generation)

            tf = self.tfbuffer.get("world", "base_link")
            if tf is None:
                now = "unknown"
                distance = heading_error = None
            else:
                pose = tf.to_pose()
                now = _pose_text(pose)
                goal_euler = goal.orientation.to_euler()
                distance = math.hypot(
                    goal.position.x - pose.position.x, goal.position.y - pose.position.y
                )
                heading_error = abs(
                    math.degrees(
                        math.remainder(
                            goal_euler.yaw - pose.orientation.to_euler().yaw, 2 * math.pi
                        )
                    )
                )
            return SkillResult(
                f"{text}. Robot is at {now}; goal was {_pose_text(goal)}.",
                metadata=_move_metadata(outcome, distance, heading_error, reason),
            )
        finally:
            with self._lock:
                if self._generation == generation:
                    self._active = False

    def _wait_for_goal(
        self, generation: int, timeout: float = 100.0, settle: float = 2.0
    ) -> tuple[str, str, str | None]:
        """Block until the planner arrives, gives up, or `timeout` passes.

        The planner drops out of FOLLOWING_PATH for a moment every time it
        replans, so a pause only counts as the end once it has lasted `settle`
        seconds without the goal being reached.

        Returns (text, outcome, cancel_reason). A newer move_to or stop_moving
        (a different `generation`) ends the wait as "superseded".
        """
        superseded = ("Navigation superseded by a newer command", "superseded", None)

        # TODO: Improve this. This is not a nice way to do it. I should
        # subscribe to arrival/cancellation events instead.
        time.sleep(1.0)

        deadline = time.monotonic() + timeout
        idle_since: float | None = None
        while time.monotonic() < deadline:
            if self._generation != generation:
                return superseded
            if self._navigation.is_goal_reached():
                return "Navigation goal reached", "reached", None
            if self._navigation.get_state() == NavigationState.FOLLOWING_PATH:
                idle_since = None
            elif idle_since is None:
                idle_since = time.monotonic()
            elif time.monotonic() - idle_since > settle:
                reason = self._navigation.get_goal_cancel_reason()
                # An ended goal always leaves a reason (or reached). Idle without one is the
                # planner still retrying a goal it has no path to yet, so keep waiting.
                if reason is not None:
                    outcome = "cancelled" if self._navigation.is_goal_cancelled() else "failed"
                    return f"Navigation {outcome}: {reason}", outcome, reason
            time.sleep(0.1)
        if self._generation != generation:
            return superseded
        return "Navigation timed out", "timed_out", None

    @skill
    def stop_moving(self) -> SkillResult:
        """Stop any walking at once and wait until the robot stands still.

        Use this to interrupt a move_to or any other movement. It returns only
        after the planner is idle and the robot has stopped moving.
        """
        with self._lock:
            self._generation += 1
            self._active = False
        self._navigation.cancel_goal(reason="stop_moving: stop requested")

        deadline = time.monotonic() + _STOP_TIMEOUT
        last_ts: float | None = None
        samples: list[tuple[float, float, float, float]] = []  # (clock, x, y, yaw)
        fresh = False
        moving = True
        while True:
            now = time.monotonic()
            tf = self.tfbuffer.get("world", "base_link")
            fresh = tf is not None and last_ts is not None and tf.ts > last_ts
            if tf is not None:
                if fresh:
                    pose = tf.to_pose()
                    samples.append(
                        (now, pose.position.x, pose.position.y, pose.orientation.to_euler().yaw)
                    )
                last_ts = tf.ts
            # Keep one sample at or before the window start so the window is fully covered.
            while len(samples) > 1 and samples[1][0] <= now - _STILL_WINDOW:
                samples.pop(0)
            if samples and now - samples[0][0] >= _STILL_WINDOW:
                _, x0, y0, yaw0 = samples[0]
                _, x1, y1, yaw1 = samples[-1]
                moving = (
                    math.hypot(x1 - x0, y1 - y0) >= _STILL_DISTANCE_M
                    or abs(math.degrees(math.remainder(yaw1 - yaw0, 2 * math.pi)))
                    >= _STILL_HEADING_DEG
                )
                if (
                    not moving
                    and fresh
                    and self._navigation.get_state() == NavigationState.IDLE
                    and tf is not None
                ):
                    return SkillResult(
                        f"Stopped. Robot is at {_pose_text(tf.to_pose())}.",
                        metadata={"cancel_reason": self._navigation.get_goal_cancel_reason()},
                    )
            if now >= deadline:
                break
            time.sleep(0.1)

        state = self._navigation.get_state()
        if not fresh:
            detail = "the robot pose was stale"
        elif moving:
            detail = "the robot was still moving"
        else:
            detail = "the planner was not idle"
        raise RuntimeError(f"Stop not confirmed: planner state is {state.name}; {detail}.")

    @skill
    def wait(self, seconds: float) -> str:
        """Wait for a specified amount of time.

        Args:
            seconds: Seconds to wait
        """
        time.sleep(seconds)
        return f"Wait completed with length={seconds}s"

    @skill
    def current_time(self) -> str:
        """Provides current time."""
        return str(datetime.datetime.now())


def _move_metadata(
    outcome: str, distance: float | None, heading_error: float | None, reason: str | None
) -> dict[str, Any]:
    # Rounded: the model reads these numbers back to the operator verbatim.
    return {
        "outcome": outcome,
        "remaining_distance_m": None if distance is None else round(distance, 2),
        "heading_error_deg": None if heading_error is None else round(heading_error, 1),
        "cancel_reason": reason,
    }
