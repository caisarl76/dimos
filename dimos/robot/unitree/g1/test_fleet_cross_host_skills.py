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

"""Namespaced skills on the workstation reach their own robot's hosted modules, never the other's."""

from __future__ import annotations

import time
from typing import Any

import requests

from dimos.robot.unitree.g1.fleet_cross_host_fixtures import (  # noqa: F401
    ThreeHosts,
    ToyFleet,
    three_hosts,
    toy_fleet,
)


def _rpc(url: str, method: str, params: dict[str, Any] | None = None) -> Any:
    reply = requests.post(
        url,
        json={"jsonrpc": "2.0", "id": 1, "method": method, "params": params or {}},
        timeout=30,
    )
    reply.raise_for_status()
    body = reply.json()
    assert "error" not in body, body
    return body["result"]


def mcp_tools_list(url: str) -> set[str]:
    deadline = time.monotonic() + 30.0
    while True:
        try:
            tools = {t["name"] for t in _rpc(url, "tools/list")["tools"]}
            if any(name.endswith("__walk_to") for name in tools):
                return tools
            last: Any = sorted(tools)
        except requests.ConnectionError as exc:
            last = exc
        assert time.monotonic() < deadline, f"McpServer never listed the robot skills: {last}"
        time.sleep(0.2)


def mcp_call(url: str, name: str, **arguments: Any) -> str:
    result = _rpc(url, "tools/call", {"name": name, "arguments": arguments})
    return "".join(part.get("text", "") for part in result["content"])


def test_tools_route_to_own_namespace(toy_fleet: ToyFleet) -> None:
    url = toy_fleet.mcp_url
    tools = mcp_tools_list(url)
    for ns in ("g1_222", "g1_224"):
        assert {f"{ns}__walk_to", f"{ns}__navigation_status", f"{ns}__stop_walking"} <= tools

    assert toy_fleet.placement["g1_222/fakeexecution"] == "g1-222"
    assert toy_fleet.placement["g1_224/fakerelay"] == "g1-224"
    for ns in ("g1_222", "g1_224"):
        assert toy_fleet.placement[f"{ns}/sonicnavigationskills"] == "workstation"
    assert toy_fleet.placement["mcpserver"] == "workstation"

    mcp_call(url, "g1_224__walk_to", forward_m=1.0)
    (goal,) = toy_fleet.records("g1-224")
    assert goal["call"] == "goal" and goal["request_id"] == "g1_224-req"
    assert toy_fleet.records("g1-222") == []

    mcp_call(url, "g1_222__walk_to", forward_m=1.0)
    assert [r["request_id"] for r in toy_fleet.records("g1-222")] == ["g1_222-req"]
    assert len(toy_fleet.records("g1-224")) == 1

    status_224 = mcp_call(url, "g1_224__navigation_status")
    assert "relay-g1_224" in status_224 and "relay-g1_222" not in status_224
    status_222 = mcp_call(url, "g1_222__navigation_status")
    assert "relay-g1_222" in status_222 and "relay-g1_224" not in status_222

    mcp_call(url, "g1_222__stop_walking")
    assert [r["call"] for r in toy_fleet.records("g1-222")] == ["goal", "end"]
    assert [r["call"] for r in toy_fleet.records("g1-224")] == ["goal"]

    daemons = toy_fleet.hosts.daemons
    for name in ("workstation", "g1-222", "g1-224"):
        assert daemons[name].describe().active_run_ids == ("fleet-toy-1",)
