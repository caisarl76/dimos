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


"""Agent skills on pc2: only inside an operator-begun request, bounded, relative goals."""

import math
from types import SimpleNamespace

import pytest

from dimos.robot.unitree.g1.sonic_navigation_skills import SonicNavigationSkills


class FakeExecution:
    def __init__(self, phase: str = "active") -> None:
        self.phase, self.goals, self.ended = phase, [], 0
        self.refuse: str | None = None
        self.begun = 0
        self.begin_error: str | None = None

    def get_navigation_status(self) -> dict:
        return {"phase": self.phase, "request_id": "req-1", "fault": None, "pose_ready": False}

    def set_navigation_goal(self, request_id: str, goal) -> bool:
        if self.refuse:
            raise RuntimeError(self.refuse)
        self.goals.append((request_id, goal))
        return True

    def begin_navigation(self) -> dict:
        self.begun += 1
        if self.begin_error:
            raise RuntimeError(self.begin_error)
        self.phase = "active"
        return {"phase": "rearming"}

    def end_navigation(self) -> dict:
        self.ended += 1
        self.phase = "stopping"
        return {"phase": self.phase}


@pytest.fixture
def skills():
    module = SonicNavigationSkills()
    execution = FakeExecution()
    module._execution = execution
    module._peer = SimpleNamespace(
        get_navigation_peer_status=lambda: {"state": "following_path", "fault": None}
    )
    yield module, execution
    module.stop()


def test_walk_to_sends_a_base_relative_goal_in_the_active_request(skills) -> None:
    module, execution = skills
    reply = module.walk_to(1.5, 0.5)
    ((request_id, goal),) = execution.goals
    assert request_id == "req-1" and goal.frame_id == "base_link"
    assert (goal.position.x, goal.position.y) == (1.5, 0.5)
    assert goal.orientation.euler[2] == pytest.approx(math.atan2(0.5, 1.5))
    assert "walking" in reply.lower()


def test_walk_to_needs_an_operator_begun_request(skills) -> None:
    module, execution = skills
    execution.phase = "disarmed"
    assert "operator" in module.walk_to(1.0)
    assert execution.goals == []


@pytest.mark.parametrize(("forward", "left"), [(3.5, 0.0), (0.0, 2.5), (0.1, 0.1), (math.nan, 0.0)])
def test_walk_to_refuses_out_of_bounds_targets(skills, forward, left) -> None:
    module, execution = skills
    assert "refused" in module.walk_to(forward, left).lower()
    assert execution.goals == []


def test_walk_to_reports_an_execution_refusal(skills) -> None:
    module, execution = skills
    execution.refuse = "navigation goal rejected or admission closed (peer refused)"
    assert "peer refused" in module.walk_to(1.0)


@pytest.mark.parametrize("degrees", [45.0, -90.0])
def test_turn_in_place_sends_a_heading_at_the_robot(skills, degrees) -> None:
    module, execution = skills
    reply = module.turn_in_place(degrees)
    assert reply.startswith(f"Turning {abs(degrees):.0f} degrees")
    ((request_id, goal),) = execution.goals
    assert request_id == "req-1" and goal.frame_id == "base_link"
    assert (goal.position.x, goal.position.y) == (0.0, 0.0)
    assert goal.orientation.euler[2] == pytest.approx(math.radians(degrees))


@pytest.mark.parametrize("degrees", [0.0, 20.0, -29.0, 91.0, -180.0, math.nan, math.inf])
def test_turn_in_place_refuses_out_of_bounds_angles(skills, degrees) -> None:
    module, execution = skills
    assert module.turn_in_place(degrees).startswith("Refused")
    assert execution.goals == []


def test_turn_in_place_needs_an_operator_begun_request(skills) -> None:
    module, execution = skills
    execution.phase = "disarmed"
    assert "operator" in module.turn_in_place(60.0)
    assert execution.goals == [] and execution.begun == 0


def test_stop_walking_ends_the_request(skills) -> None:
    module, execution = skills
    assert "stopping" in module.stop_walking()
    assert execution.ended == 1


def test_navigation_status_includes_the_peer_planner(skills) -> None:
    module, _ = skills
    status = module.navigation_status()
    assert "active" in status and "following_path" in status
    module._peer = SimpleNamespace(get_navigation_peer_status=lambda: 1 / 0)
    assert "peer status unavailable" in module.navigation_status()


def test_navigation_status_asks_again_while_the_peer_is_busy(skills, monkeypatch) -> None:
    module, _ = skills
    monkeypatch.setattr("dimos.robot.unitree.g1.sonic_navigation_skills.BUSY_RETRY_SECONDS", 0.0)
    replies = iter(
        [{"state": None, "fault": "control_busy"}, {"state": "following_path", "fault": None}]
    )
    module._peer = SimpleNamespace(get_navigation_peer_status=lambda: next(replies))
    status = module.navigation_status()
    assert "following_path" in status and "control_busy" not in status
    busy = {"state": None, "fault": "control_busy"}
    module._peer = SimpleNamespace(get_navigation_peer_status=lambda: busy)
    status = module.navigation_status()
    # The busy reply must not read as a planner fault: an LLM stops the robot on it.
    assert "planner busy" in status and "control_busy" not in status, status


def test_walk_to_never_begins_a_session_by_default(skills) -> None:
    module, execution = skills
    execution.phase = "disarmed"

    reply = module.walk_to(1.0)

    assert reply.startswith("Not walking: no active navigation session (phase disarmed)")
    assert execution.begun == 0 and execution.goals == []


def test_walk_to_begins_a_session_only_when_auto_begin_is_set() -> None:
    module = SonicNavigationSkills(auto_begin_navigation=True)
    execution = FakeExecution(phase="disarmed")
    module._execution = execution
    try:
        assert module.walk_to(1.0).startswith("Walking to 1.00 m ahead")
        assert execution.begun == 1 and len(execution.goals) == 1

        # An active session is used as it is.
        module.walk_to(1.0)
        assert execution.begun == 1

        execution.phase, execution.begin_error = (
            "disarmed",
            "confirmed native planner handback required",
        )
        reply = module.walk_to(1.0)
        assert reply == (
            "Not walking: could not begin a navigation session: "
            "confirmed native planner handback required"
        )
        assert len(execution.goals) == 2
    finally:
        module.stop()


def test_walk_to_namespace_goal_frame_is_namespaced() -> None:
    module = SonicNavigationSkills(instance_name="g1_222/sonicnavigationskills")
    execution = FakeExecution()
    module._execution = execution
    try:
        module.walk_to(1.0)
        assert execution.goals[0][1].frame_id == "g1_222/base_link"
    finally:
        module.stop()


HOSTED = "runs/r1/hosts/h/modules/g1_222/sonicnavigationskills"


def test_hosted_skills_refuse_auto_begin() -> None:
    module = SonicNavigationSkills(auto_begin_navigation=True, rpc_name=HOSTED)
    try:
        with pytest.raises(RuntimeError, match="auto_begin_navigation"):
            module.start()
    finally:
        module.stop()


@pytest.mark.parametrize(
    "kwargs",
    [
        {"auto_begin_navigation": False, "rpc_name": HOSTED},
        {"auto_begin_navigation": True, "rpc_name": "runs/r1/modules/sonicnavigationskills"},
    ],
)
def test_skills_start_unless_hosted_with_auto_begin(kwargs: dict[str, object]) -> None:
    module = SonicNavigationSkills(**kwargs)
    try:
        module.start()
    finally:
        module.stop()
