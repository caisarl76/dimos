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
from typing import Any

import pytest

from dimos.robot.unitree.g1.sonic_motion_skills import (
    LINK_LOST,
    NOT_REPORTED,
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
