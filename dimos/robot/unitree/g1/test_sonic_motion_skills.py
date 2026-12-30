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

"""SonicMotionSkills against a fake executor (plan Task 4A): no Host, no deploy."""

from __future__ import annotations

from collections.abc import Iterator
import threading
import time
from typing import Any

import pytest

from dimos.agents.mcp.tool_stream import TOOL_STREAM_STOPPED_METHOD
from dimos.robot.unitree.g1.sonic_motion_skills import (
    LINK_LOST,
    NOT_REPORTED,
    STOPPED,
    SYNC_PAUSE,
    TOOL,
    SonicMotionSkills,
)
from dimos.robot.unitree.g1.sonic_test_support import wait_until


class FakeExecutor:
    """The executor's RPC surface; tests set its status and replies."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.status: dict[str, Any] = {"state": "idle", "run_id": None, "last": None}
        self.reply: dict[str, Any] = {"ok": True, "text": "play_motion started", "play_id": "p1"}
        self.fail_status = False
        self.calls: list[str] = []

    def play(self, name: str, music: bool = True) -> dict[str, Any]:
        self.calls.append(f"play {name} {music}")
        if self.reply.get("ok"):
            self.set(state="hold", run_id=self.reply["play_id"], name=name)
        return dict(self.reply)

    def stop_motion(self) -> str:
        self.calls.append("stop_motion")
        return "stopping"

    def pause_motion(self) -> str:
        self.calls.append("pause_motion")
        return "pausing"

    def get_motion_status(self) -> dict[str, Any]:
        if self.fail_status:
            raise TimeoutError("no answer")
        with self.lock:
            return dict(self.status)

    def list_motions(self) -> list[str]:
        return ["wave"]

    def set(self, **fields: Any) -> None:
        with self.lock:
            self.status.update(fields)

    def end(self, play_id: str, text: str) -> None:
        self.set(state="idle", run_id=None, last={"run_id": play_id, "text": text})


@pytest.fixture
def fake() -> FakeExecutor:
    return FakeExecutor()


@pytest.fixture
def skills(fake: FakeExecutor, tool_transport: Any, mocker: Any) -> Iterator[SonicMotionSkills]:
    module = SonicMotionSkills(poll_s=0.01)
    module._executor = fake  # type: ignore[assignment]
    module.updates = mocker.spy(module, "tool_update")  # type: ignore[attr-defined]
    module.stops = mocker.spy(module, "stop_tool")  # type: ignore[attr-defined]
    yield module
    module.stop()


def _update(module: Any) -> str:
    wait_until(lambda: module.stops.call_count == 1, 5.0)
    assert module.updates.call_count == 1
    key, text = module.updates.call_args.args
    assert key.startswith(f"{TOOL}#")
    return str(text)


def test_skill_names() -> None:
    skills = {
        n
        for n in dir(SonicMotionSkills)
        if getattr(getattr(SonicMotionSkills, n), "__skill__", False)
    }
    assert skills == {"play_motion", "stop_motion", "pause_motion", "motion_status"}
    assert not {n for n in dir(SonicMotionSkills) if "engage" in n}


def test_play_reports_the_executor_result(skills: Any, fake: FakeExecutor) -> None:
    assert skills.play_motion("wave", music=False) == "play_motion started"
    assert fake.calls == ["play wave False"]
    fake.set(state="play")
    fake.end("p1", "wave finished; control returned to SONIC's planner")
    assert _update(skills) == "wave finished; control returned to SONIC's planner"
    assert skills._tools == {}


def test_refused_play_opens_no_stream(skills: Any, fake: FakeExecutor) -> None:
    fake.reply = {"ok": False, "text": "SONIC control is not engaged", "play_id": None}
    assert skills.play_motion("wave") == "SONIC control is not engaged"
    assert skills._tools == {} and skills.updates.call_count == 0


def _stop_tokens(transport: Any) -> list[Any]:
    return [
        c.args[0]["params"].get("token")
        for c in transport.publish.call_args_list
        if c.args[0].get("method") == TOOL_STREAM_STOPPED_METHOD
    ]


def test_refused_play_gives_its_mcp_hold_back(
    skills: Any, fake: FakeExecutor, tool_transport: Any
) -> None:
    fake.reply = {"ok": False, "text": "SONIC control is not engaged", "play_id": None}
    skills.play_motion("wave", _mcp_context={"acquire_token": "t1"})
    assert _stop_tokens(tool_transport) == ["t1"]  # movement is free for the next skill
    skills.play_motion("wave")  # a plain RPC holds nothing
    assert _stop_tokens(tool_transport) == ["t1"]


def test_refused_retry_during_a_play_hands_its_hold_to_the_live_stream(
    skills: Any, fake: FakeExecutor, tool_transport: Any
) -> None:
    skills.play_motion("wave", _mcp_context={"acquire_token": "t1"})
    fake.reply = {"ok": False, "text": "play_motion is already running", "play_id": None}
    skills.play_motion("wave", _mcp_context={"acquire_token": "t2"})
    assert _stop_tokens(tool_transport) == []  # the play still runs and holds movement
    fake.end("p1", "wave finished")
    wait_until(lambda: _stop_tokens(tool_transport) == ["t2"], 5.0)


def test_a_follow_that_ends_during_the_hand_over_releases_the_newest_token(
    skills: Any, fake: FakeExecutor, tool_transport: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Review PR60-6 residual: the play ends between finding its stream and the rebind."""
    skills.play_motion("wave", _mcp_context={"acquire_token": "t1"})
    stream = skills._tools[f"{TOOL}#p1"]
    rebind = stream.rebind_acquire_token

    def racing() -> None:
        assert skills._tools_lock.locked()  # the follow cannot take the stream out meanwhile
        fake.end("p1", "wave finished")
        time.sleep(0.3)  # the follow thread reaches stop_tool and waits for the lock
        rebind()

    monkeypatch.setattr(stream, "rebind_acquire_token", racing)
    fake.reply = {"ok": False, "text": "play_motion is already running", "play_id": None}
    skills.play_motion("wave", _mcp_context={"acquire_token": "t2"})
    wait_until(lambda: _stop_tokens(tool_transport) == ["t2"], 5.0)


def test_link_lost_after_three_failed_reads(skills: Any, fake: FakeExecutor) -> None:
    skills.play_motion("wave")
    fake.fail_status = True
    assert _update(skills) == LINK_LOST


def test_two_failed_reads_do_not_end_the_follow(skills: Any, fake: FakeExecutor) -> None:
    skills.config.poll_s = 0.05
    skills.play_motion("wave")
    fake.fail_status = True
    threading.Event().wait(0.08)  # one or two failed reads
    fake.fail_status = False
    threading.Event().wait(0.1)
    assert skills.stops.call_count == 0
    fake.end("p1", "wave stopped at 1.0 s")
    assert _update(skills) == "wave stopped at 1.0 s"


def test_a_run_the_executor_forgot_is_reported_unknown(skills: Any, fake: FakeExecutor) -> None:
    skills.play_motion("wave")
    fake.set(state="idle", run_id=None, last={"run_id": "other", "text": "x"})
    assert _update(skills) == NOT_REPORTED


def test_a_second_play_gets_its_own_stream(skills: Any, fake: FakeExecutor) -> None:
    skills.play_motion("wave")
    fake.end("p1", "first")
    _update(skills)
    fake.reply = {"ok": True, "text": "play_motion started", "play_id": "p2"}
    skills.play_motion("wave")
    wait_until(lambda: f"{TOOL}#p2" in skills._tools)
    fake.end("p2", "second")
    wait_until(lambda: skills.stops.call_count == 2, 5.0)
    assert skills.updates.call_args.args == (f"{TOOL}#p2", "second")


def test_stop_goes_to_the_executor(skills: Any, fake: FakeExecutor) -> None:
    assert skills.stop_motion() == "stopping"
    assert fake.calls == ["stop_motion"]


def test_pause_refused_for_a_sync_member(skills: Any, fake: FakeExecutor) -> None:
    fake.set(sync=True, detached=False)
    assert skills.pause_motion() == SYNC_PAUSE
    fake.set(sync=True, detached=True)
    assert skills.pause_motion() == "pausing"
    fake.set(sync=False, detached=False)
    assert skills.pause_motion() == "pausing"
    assert fake.calls == ["pause_motion", "pause_motion"]


def test_motion_status_line(skills: Any, fake: FakeExecutor) -> None:
    fake.set(
        state="play",
        name="wave",
        motion_time_s=3.25,
        engaged=True,
        approved=False,
        why="the last motion ended with an error",
        feedback_fresh=True,
        last={"run_id": "p0", "text": "wave finished"},
    )
    assert skills.motion_status() == (
        "state play; motion wave at 3.2 s; engaged; needs a new engage: the last motion ended "
        "with an error; last result: wave finished"
    )


def test_bad_status_counts_as_a_failed_read(skills: Any, fake: FakeExecutor) -> None:
    skills.play_motion("wave")
    fake.get_motion_status = lambda: ["not", "a", "dict"]  # type: ignore[method-assign]
    assert _update(skills) == LINK_LOST


def test_module_stop_ends_the_follow(fake: FakeExecutor, tool_transport: Any, mocker: Any) -> None:
    module = SonicMotionSkills(poll_s=0.01)
    module._executor = fake  # type: ignore[assignment]
    updates = mocker.spy(module, "tool_update")
    module.play_motion("wave")
    (thread,) = module._follows
    module.stop()
    assert not thread.is_alive()
    assert updates.call_args.args[1] == STOPPED


def test_many_plays_leave_no_follow_thread(skills: Any, fake: FakeExecutor) -> None:
    for i in range(100):
        fake.reply = {"ok": True, "text": "play_motion started", "play_id": f"p{i}"}
        skills.play_motion("wave")
        fake.end(f"p{i}", f"run {i}")
        wait_until(lambda i=i: skills.stops.call_count == i + 1, 5.0)
    wait_until(lambda: not skills._follows, 5.0)
    assert not [t for t in threading.enumerate() if t.name.startswith("follow-")]


def test_stop_goes_through_the_fleet_when_there_is_one(skills: Any, fake: FakeExecutor) -> None:
    class Fleet:
        asked: list[str] = []

        def stop_one(self, robot: str) -> str:
            self.asked.append(robot)
            return "all stopped"

    fleet = Fleet()
    skills._fleet = fleet
    skills.config.robot_id = "222"
    assert skills.stop_motion() == "all stopped"
    assert fleet.asked == ["222"] and fake.calls == []
