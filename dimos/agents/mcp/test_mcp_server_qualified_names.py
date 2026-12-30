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

from __future__ import annotations

import asyncio
import json
from types import SimpleNamespace
from typing import Any

import pytest

from dimos.agents.mcp.mcp_server import (
    McpServer,
    app,
    handle_request,
    qualified_tool_name,
)
from dimos.core.module import SkillInfo

SCHEMA = json.dumps(
    {"type": "object", "description": "Walk somewhere", "properties": {}, "required": []}
)


class FakeRpc:
    def __init__(self) -> None:
        self.targets: list[str] = []

    def call_sync(self, target: str, payload: Any) -> tuple[str, Any]:
        self.targets.append(target)
        return "ok", lambda: None


def _module(instance_name: str, remote_name: str) -> Any:
    return SimpleNamespace(
        instance_name=instance_name,
        remote_name=remote_name,
        get_skills=lambda: [SkillInfo("Skills", "walk_to", SCHEMA)],
    )


def _register(modules: list[Any]) -> FakeRpc:
    fake_rpc = FakeRpc()
    McpServer.on_system_modules(SimpleNamespace(rpc=fake_rpc), modules)  # type: ignore[arg-type]
    return fake_rpc


@pytest.fixture(autouse=True)
def _restore_app_state(monkeypatch: pytest.MonkeyPatch) -> None:
    # Re-setting each attribute registers it with monkeypatch, which restores it after the test.
    for name in ("skills", "skills_by_name", "rpc_calls"):
        monkeypatch.setattr(app.state, name, getattr(app.state, name))


@pytest.fixture
def fake_modules() -> list[Any]:
    return [
        _module("g1_222/skills", "runs/a/222"),
        _module("g1_224/skills", "runs/a/224"),
    ]


def _list_tools() -> dict[str, Any]:
    response = asyncio.run(
        handle_request({"method": "tools/list", "id": 1}, app.state.skills, app.state.rpc_calls)
    )
    assert response is not None
    return {t["name"]: t for t in response["result"]["tools"]}


def test_plain_name_without_namespace() -> None:
    assert qualified_tool_name("sonicnavigationskills", "walk_to") == "walk_to"
    assert qualified_tool_name(None, "walk_to") == "walk_to"


def test_namespace_prefix() -> None:
    assert qualified_tool_name("g1_222/sonicnavigationskills", "walk_to") == "g1_222__walk_to"
    assert (
        qualified_tool_name("fleet/g1_222/sonicnavigationskills", "walk_to")
        == "fleet__g1_222__walk_to"
    )


def test_two_namespaced_copies_give_two_tools(fake_modules: list[Any]) -> None:
    _register(fake_modules)
    tools = _list_tools()
    assert sorted(tools) == ["g1_222__walk_to", "g1_224__walk_to"]
    assert tools["g1_224__walk_to"]["description"] == "[robot g1_224] Walk somewhere"
    assert app.state.rpc_calls["g1_224__walk_to"].remote_name == "runs/a/224"


def test_plain_modules_keep_names_and_descriptions() -> None:
    _register([_module("skills", "runs/a/skills")])
    tools = _list_tools()
    assert list(tools) == ["walk_to"]
    assert tools["walk_to"]["description"] == "Walk somewhere"


def test_real_collision_fails_at_startup() -> None:
    with pytest.raises(RuntimeError, match="g1_222__walk_to"):
        _register([_module("g1_222/skills", "runs/a/1"), _module("g1_222/other", "runs/a/2")])


@pytest.mark.parametrize("robot,other", [("g1_224", "g1_222"), ("g1_222", "g1_224")])
def test_qualified_call_reaches_own_module(fake_modules: list[Any], robot: str, other: str) -> None:
    fake_rpc = _register(fake_modules)
    remote = {"g1_222": "runs/a/222", "g1_224": "runs/a/224"}

    response = asyncio.run(
        handle_request(
            {
                "method": "tools/call",
                "id": 2,
                "params": {"name": f"{robot}__walk_to", "arguments": {}},
            },
            app.state.skills,
            app.state.rpc_calls,
        )
    )
    assert response is not None
    assert fake_rpc.targets == [f"{remote[robot]}/walk_to"]
    assert not any(t.startswith(remote[other]) for t in fake_rpc.targets)


def test_qualified_skills_hold_their_own_robots_capabilities() -> None:
    """Review R5-7: a robot's play must not refuse the other robot's play."""

    def mod(instance: str) -> Any:
        info = SkillInfo("Skills", "play_motion", SCHEMA, uses=("movement",))
        return SimpleNamespace(
            instance_name=instance, remote_name=instance, get_skills=lambda: [info]
        )

    _register([mod("g1_222/skills"), mod("g1_224/skills"), mod("plain")])
    by_name = app.state.skills_by_name
    assert by_name["g1_222__play_motion"].uses == ("g1_222/movement",)
    assert by_name["g1_224__play_motion"].uses == ("g1_224/movement",)
    assert by_name["play_motion"].uses == ("movement",)
