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

from collections.abc import Callable, Iterator
from itertools import count
import math
import threading
from typing import Any
from unittest.mock import MagicMock

import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.agents.skills import move_to
from dimos.agents.skills.move_to import MoveToSkillContainer
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.navigation.base import NavigationState
from dimos.navigation.go2.replanning_a_star.module import ReplanningAStarPlanner
from dimos.robot.unitree.unitree_skill_container import UnitreeSkillContainer


class FakeNavigation:
    """Records calls and lets a test drive the planner state."""

    def __init__(self) -> None:
        self.calls: list[str] = []
        self.state = NavigationState.FOLLOWING_PATH
        self.reached = False
        self.polled = threading.Event()
        self.cancel_reason: str | None = None

    def set_goal(self, goal: PoseStamped) -> bool:
        self.calls.append("set_goal")
        return True

    def cancel_goal(self, reason: str = "") -> bool:
        self.calls.append("cancel_goal")
        self.cancel_reason = reason
        self.state = NavigationState.IDLE
        return True

    def get_state(self) -> NavigationState:
        self.polled.set()
        return self.state

    def is_goal_reached(self) -> bool:
        return self.reached

    def is_goal_cancelled(self) -> bool:
        return False

    def get_goal_cancel_reason(self) -> str | None:
        return self.cancel_reason


def _tf(x: float, y: float, yaw_deg: float, ts: float) -> Transform:
    return Transform(
        translation=Vector3(x, y, 0.3),
        rotation=Quaternion.from_euler(Vector3(0, 0, math.radians(yaw_deg))),
        child_frame_id="base_link",
        ts=ts,
    )


@pytest.fixture
def nav() -> FakeNavigation:
    return FakeNavigation()


@pytest.fixture
def skill(nav: FakeNavigation, mocker: MockerFixture) -> Iterator[MoveToSkillContainer]:
    module = MoveToSkillContainer()
    mocker.patch.object(module, "_navigation", nav, create=True)
    yield module
    module.stop()


@pytest.fixture
def tfbuffer(mocker: MockerFixture) -> MagicMock:
    prop = mocker.patch.object(MoveToSkillContainer, "tfbuffer", new_callable=mocker.PropertyMock)
    prop.return_value.get.return_value = _tf(1.0, 1.0, 0.0, 1.0)
    return prop.return_value.get  # type: ignore[no-any-return]


@pytest.fixture
def clock(mocker: MockerFixture) -> MagicMock:
    """Fake clock: sleep() advances monotonic() without waiting."""
    now = [0.0]
    fake = mocker.patch.object(move_to, "time")
    fake.monotonic.side_effect = lambda: now[0]
    fake.sleep.side_effect = lambda s: now.__setitem__(0, now[0] + s)
    return fake


def _run(fn: Callable[[], Any], out: list[Any]) -> threading.Thread:
    thread = threading.Thread(target=lambda: out.append(fn()))
    thread.start()
    return thread


def test_move_to_is_superseded_by_a_newer_move_to(
    skill: MoveToSkillContainer, nav: FakeNavigation, tfbuffer: MagicMock
) -> None:
    first: list[Any] = []
    second: list[Any] = []
    t1 = _run(lambda: skill.move_to(x=1, relative=True), first)
    assert nav.polled.wait(5)
    t2 = _run(lambda: skill.move_to(x=2, relative=True), second)
    t1.join(5)
    assert first[0].metadata["outcome"] == "superseded"
    assert first[0].message.startswith("Navigation superseded by a newer command.")
    nav.state = NavigationState.FOLLOWING_PATH
    nav.reached = True
    t2.join(5)
    assert second[0].metadata["outcome"] == "reached"
    assert nav.calls == ["set_goal", "cancel_goal", "set_goal"]
    assert nav.cancel_reason == "move_to: replaced by a newer move_to"


def test_move_to_waits_through_an_idle_planner_without_a_reason(
    skill: MoveToSkillContainer, nav: FakeNavigation, tfbuffer: MagicMock, clock: MagicMock
) -> None:
    """The planner retries a goal with no path for a few seconds, idle and with no reason."""
    nav.state = NavigationState.IDLE
    nav.is_goal_reached = lambda: clock.monotonic() >= 5.0  # type: ignore[method-assign]

    result = skill.move_to(x=1, relative=True)

    assert result.metadata["outcome"] == "reached"


def test_move_to_reports_residuals_when_reached(
    skill: MoveToSkillContainer, nav: FakeNavigation, tfbuffer: MagicMock, clock: MagicMock
) -> None:
    nav.reached = True

    result = skill.move_to(x=3, y=1, degrees=90)

    assert result.metadata["outcome"] == "reached"
    assert result.metadata["remaining_distance_m"] == pytest.approx(2.0)
    assert result.metadata["heading_error_deg"] == pytest.approx(90.0)
    assert result.metadata["cancel_reason"] is None


def test_move_to_without_pose(
    skill: MoveToSkillContainer, tfbuffer: MagicMock, clock: MagicMock
) -> None:
    tfbuffer.return_value = None

    result = skill.move_to(x=1)

    assert result.message == "Failed to get the position of the robot."
    assert result.metadata == {
        "outcome": "no_pose",
        "remaining_distance_m": None,
        "heading_error_deg": None,
        "cancel_reason": None,
    }


def test_stop_moving_succeeds_when_idle_and_still(
    skill: MoveToSkillContainer, nav: FakeNavigation, tfbuffer: MagicMock, clock: MagicMock
) -> None:
    ts = count(1)
    tfbuffer.side_effect = lambda *a, **k: _tf(1.0, 1.0, 0.0, next(ts))

    result = skill.stop_moving()

    assert result.message == "Stopped. Robot is at x=1.00 y=1.00 heading=0deg."
    assert result.metadata == {"cancel_reason": "stop_moving: stop requested"}
    assert nav.calls == ["cancel_goal"]


def test_stop_moving_raises_while_pose_changes(
    skill: MoveToSkillContainer, nav: FakeNavigation, tfbuffer: MagicMock, clock: MagicMock
) -> None:
    ticks = count(1)

    def moving(*a: Any, **k: Any) -> Transform:
        n = next(ticks)
        return _tf(0.1 * n, 0.0, 0.0, n)

    tfbuffer.side_effect = moving

    with pytest.raises(RuntimeError, match="Stop not confirmed.*IDLE.*still moving"):
        skill.stop_moving()


def test_stop_moving_raises_when_pose_is_stale(
    skill: MoveToSkillContainer, nav: FakeNavigation, tfbuffer: MagicMock, clock: MagicMock
) -> None:
    with pytest.raises(RuntimeError, match="Stop not confirmed.*stale"):
        skill.stop_moving()


def test_stop_moving_supersedes_a_running_move_to(
    skill: MoveToSkillContainer, nav: FakeNavigation, tfbuffer: MagicMock
) -> None:
    ts = count(1)
    tfbuffer.side_effect = lambda *a, **k: _tf(1.0, 1.0, 0.0, next(ts) * 0.01)
    moved: list[Any] = []
    thread = _run(lambda: skill.move_to(x=1, relative=True), moved)
    assert nav.polled.wait(5)

    stopped = skill.stop_moving()

    thread.join(5)
    assert moved[0].metadata["outcome"] == "superseded"
    assert stopped.message.startswith("Stopped.")
    assert nav.cancel_reason == "stop_moving: stop requested"


def test_skill_capabilities() -> None:
    assert MoveToSkillContainer.move_to.__skill_uses__ == [CAP_MOVEMENT]  # type: ignore[attr-defined]
    assert MoveToSkillContainer.stop_moving.__skill_uses__ == []  # type: ignore[attr-defined]
    # Subclasses inherit the skills.
    module = UnitreeSkillContainer()
    names = {s.func_name for s in module.get_skills()}
    module.stop()
    assert {"move_to", "stop_moving", "wait", "current_time", "execute_sport_command"} <= names


def test_planner_clears_terminal_state_on_new_goal() -> None:
    module = ReplanningAStarPlanner()
    try:
        planner = module._planner
        planner.handle_odom(Pose(position=[1.0, 1.0, 0.3]))
        planner.handle_global_costmap(
            OccupancyGrid(grid=np.zeros((50, 50), dtype=np.int8), resolution=0.1, origin=Pose())
        )
        planner.handle_goal_request(PoseStamped(position=[2.0, 1.0, 0.3]))
        module.cancel_goal(reason="test: cancelled")
        assert module.is_goal_cancelled()
        assert module.get_goal_cancel_reason() == "test: cancelled"

        planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))

        assert not module.is_goal_reached()
        assert not module.is_goal_cancelled()
        assert module.get_goal_cancel_reason() is None
    finally:
        module.stop()
