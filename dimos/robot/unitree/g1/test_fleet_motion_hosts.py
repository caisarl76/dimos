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

"""Fleet dance on stand-in Hosts (fleet motion design step P2, plan Task 4B): each robot's
executor hosted on its Host against a fake stock deploy, its skills and one McpServer on the
workstation. Loopback only."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import json
import time
from typing import Any

import requests

from dimos.agents.mcp.test_tool_stream import _read_sse_notifications
from dimos.robot.unitree.g1.fleet_test_support import (  # noqa: F401  (fixtures)
    DanceFleet,
    dance_extra,
    dance_fleet,
    dance_overrides,
    dance_robot_ids,
    three_hosts,
)
from dimos.robot.unitree.g1.sonic_test_support import wait_until
from dimos.robot.unitree.g1.test_fleet_cross_host_skills import _rpc
from dimos.robot.unitree.g1.test_sonic_motion_player import _assert_safe_ending, _kind


def _tools(url: str) -> set[str]:
    deadline = time.monotonic() + 30.0
    tools: set[str] = set()
    while True:
        try:
            tools = {t["name"] for t in _rpc(url, "tools/list")["tools"]}
            if any(t.endswith("__play_motion") for t in tools):
                return tools
        except requests.ConnectionError:
            pass
        assert time.monotonic() < deadline, f"McpServer never listed the robot skills: {tools}"
        time.sleep(0.2)


def _call(url: str, tool: str, token: str = "", **arguments: Any) -> str:
    params: dict[str, Any] = {"name": tool, "arguments": arguments}
    if token:
        params["_meta"] = {"progressToken": token}
    result = _rpc(url, "tools/call", params)
    return "".join(part.get("text", "") for part in result["content"])


def _play_and_wait_result(fleet: DanceFleet, robot: str, **arguments: Any) -> tuple[str, str]:
    """Call g1_<robot>__play_motion and wait for its tool update on the SSE channel."""
    _tools(fleet.mcp_url)
    with ThreadPoolExecutor(max_workers=1) as pool:
        frames = pool.submit(_read_sse_notifications, fleet.mcp_url, 1, 60.0)
        time.sleep(0.5)  # the SSE GET is open before the call
        reply = _call(fleet.mcp_url, f"g1_{robot}__play_motion", token=f"pt-{robot}", **arguments)
        got = frames.result(timeout=90)
    assert got, "no tool update arrived"
    return reply, json.dumps(got)


def test_tools_are_qualified(dance_fleet: DanceFleet) -> None:
    tools = _tools(dance_fleet.mcp_url)
    for robot in ("222", "224"):
        assert {
            f"g1_{robot}__play_motion",
            f"g1_{robot}__stop_motion",
            f"g1_{robot}__pause_motion",
            f"g1_{robot}__motion_status",
        } <= tools
    assert not {t for t in tools if "engage" in t}
    assert dance_fleet.placement["g1_222/sonicmotionexecutor"] == "g1-222"
    assert dance_fleet.placement["g1_224/sonicmotionexecutor"] == "g1-224"
    assert dance_fleet.placement["g1_222/sonicmotionskills"] == "workstation"


def test_play_to_end_result_reaches_the_workstation(dance_fleet: DanceFleet) -> None:
    reply, frames = _play_and_wait_result(dance_fleet, "222", name="wave", music=False)
    assert reply.startswith("play_motion started"), reply
    assert "wave finished" in frames and "control returned to SONIC's planner" in frames, frames
    _assert_safe_ending(dance_fleet.deploys["222"].log)
    assert not any(_kind(p) == "pose" for _, p in dance_fleet.deploys["224"].log)
    assert dance_fleet.status("222")["last"]["end_reason"] == "completed"


def test_stop_mid_play(dance_fleet: DanceFleet) -> None:
    _tools(dance_fleet.mcp_url)
    assert _call(dance_fleet.mcp_url, "g1_224__play_motion", name="lean", music=False)
    wait_until(lambda: dance_fleet.status("224")["state"] == "play", 10.0)
    assert "returns to the start pose" in _call(dance_fleet.mcp_url, "g1_224__stop_motion")
    wait_until(lambda: dance_fleet.status("224")["last"] is not None, 30.0)
    last = dance_fleet.status("224")["last"]
    assert last["end_reason"] == "stopped_by_request" and "stopped at" in last["text"], last
    _assert_safe_ending(dance_fleet.deploys["224"].log)
    assert dance_fleet.status("222")["state"] == "idle"


def test_engage_only_through_the_local_endpoint(dance_fleet: DanceFleet) -> None:
    tools = _tools(dance_fleet.mcp_url)
    assert not {t for t in tools if "engage" in t}
    assert dance_fleet.local("222", "/engage") == "Already engaged."


def test_status_through_mcp(dance_fleet: DanceFleet) -> None:
    _tools(dance_fleet.mcp_url)
    text = _call(dance_fleet.mcp_url, "g1_222__motion_status")
    assert text.startswith("state idle") and "engaged" in text, text


def test_local_stop_with_the_workstation_side_gone(dance_fleet: DanceFleet) -> None:
    """The workstation Host goes away mid-play: the local stop (or the heartbeat) still ends it
    safely on the robot's own Host, with no workstation in the path."""
    _tools(dance_fleet.mcp_url)
    _call(dance_fleet.mcp_url, "g1_222__play_motion", name="lean", music=False)
    wait_until(lambda: dance_fleet.status("222")["state"] == "play", 10.0)
    dance_fleet.hosts.daemons["workstation"].stop("fleet-dance-1")
    dance_fleet.local("222", "/stop")
    wait_until(lambda: dance_fleet.status("222")["last"] is not None, 30.0)
    assert dance_fleet.status("222")["last"]["end_reason"] in ("stopped_local", "heartbeat_expired")
    _assert_safe_ending(dance_fleet.deploys["222"].log)
