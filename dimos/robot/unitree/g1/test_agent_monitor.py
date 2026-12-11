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

"""Pure logic of the read-only agent monitor: events in, alerts and text out."""

from collections.abc import Iterator
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
from types import SimpleNamespace
from typing import Any

from langchain_core.messages import AIMessage, HumanMessage, ToolMessage
import pytest
import requests
import zenoh

from dimos.agents.agent import Agent
from dimos.agents.mcp.constants import DEFAULT_MCP_URL
from dimos.agents.mcp.mcp_server import _jsonrpc_tool_error
from dimos.robot.unitree.g1.agent_monitor import (
    PROFILES,
    SIM_MOVE,
    SIM_STOP,
    SONIC_MOVE,
    SONIC_STOP,
    Budgets,
    LogFollower,
    MonitorState,
    NavStatus,
    _alert_keys,
    _parse_args,
    alerts,
    observe_agent,
    observe_idle,
    observe_native_row,
    observe_navigation_status,
    observe_topic,
    parse_navigation_status,
    parse_watch,
    poll_navigation_status,
    render,
    run_topic,
    snapshot,
)
from dimos.robot.unitree.g1.deploy.sonic_navigation.pc2_tools import walk_agent
from dimos.robot.unitree.g1.sonic_navigation_skills import SonicNavigationSkills

B = Budgets(watch={"odom": 1.0, "color_image": 2.0})


def _s(**kw: Any) -> MonitorState:
    return MonitorState(started=0.0, **kw)


def has(s: MonitorState, prefix: str, now: float, b: Budgets = B) -> bool:
    return any(a.startswith(prefix) for a in alerts(s, b, now))


def call(name: str, cid: str) -> AIMessage:
    return AIMessage("", tool_calls=[{"name": name, "args": {}, "id": cid}])


def result(name: str, cid: str, text: str) -> ToolMessage:
    return ToolMessage(text, tool_call_id=cid, name=name)


ACTIVE = "Navigation phase active, fault None; planner state idle, fault None."
STOPPING = "Navigation phase stopping, fault None; planner state idle, fault None."
DISARMED = "Navigation phase disarmed, fault None; planner state idle, fault None."
FAULT = "Navigation phase fault, fault feedback_lost; planner state idle, fault None."
STOPPING_REPLY = "Stopping: navigation phase stopping."


# --- topics
def test_fresh_topics_raise_nothing() -> None:
    s = _s()
    observe_topic(s, "odom", 9.5)
    observe_topic(s, "color_image", 9.0)
    assert alerts(s, B, 10.0) == []


def test_stale_pose_is_named_with_its_age() -> None:
    s = _s()
    observe_topic(s, "odom", 7.0)
    observe_topic(s, "color_image", 9.9)
    assert alerts(s, B, 10.0) == ["STALE odom 3.0s"]


def test_topic_never_seen_waits_only_after_grace() -> None:
    s = _s()
    assert alerts(s, B, 4.0) == []
    assert alerts(s, B, 6.0) == ["WAITING odom", "WAITING color_image"]


# --- LLM
def test_llm_slow_after_human_message_and_cleared_by_reply() -> None:
    s = _s()
    observe_idle(s, False, 5.0)
    observe_agent(s, HumanMessage("go"), 5.0)
    assert "LLM_SLOW 25.0s" in alerts(s, B, 30.0)
    observe_agent(s, AIMessage("ok"), 30.0)
    assert not has(s, "LLM_SLOW", 31.0)


def test_no_llm_alert_when_started_mid_turn_or_idle() -> None:
    s = _s()
    observe_idle(s, False, 1.0)
    assert not has(s, "LLM_SLOW", 100.0)
    observe_agent(s, HumanMessage("go"), 100.0)
    observe_idle(s, True, 101.0)
    assert not has(s, "LLM_SLOW", 200.0)


def test_running_tool_is_not_llm_wait() -> None:
    s = _s()
    observe_agent(s, HumanMessage("go"), 1.0)
    observe_agent(s, call(SIM_MOVE, "c1"), 2.0)
    assert not has(s, "LLM_SLOW", 90.0)


# --- sim stop
STOPPED = json.dumps(
    {"message": "Stopped. Robot is at x=0.00 y=0.00 heading=0deg.", "duration_ms": 900.0}
)


def test_sim_stop_unconfirmed_then_confirmed() -> None:
    s = _s()
    observe_agent(s, call(SIM_STOP, "c9"), 10.0)
    assert not has(s, "STOP_UNCONFIRMED", 14.0)
    assert "STOP_UNCONFIRMED 6.0s" in alerts(s, B, 16.0)
    observe_agent(s, result(SIM_STOP, "c9", STOPPED), 16.5)
    assert not has(s, "STOP_", 17.0)


def test_sim_stop_error_text_with_success_status_is_stop_failed() -> None:
    # The exact text the agent wrapper returns for a failed tool call; status stays "success".
    s = _s()
    observe_agent(s, call(SIM_STOP, "c1"), 1.0)
    observe_agent(
        s,
        result(
            SIM_STOP,
            "c1",
            "Stop not confirmed: planner state is FOLLOWING_PATH; the robot was still moving.",
        ),
        2.0,
    )
    assert "STOP_FAILED" in alerts(s, B, 3.0)
    observe_agent(s, call(SIM_STOP, "c2"), 4.0)
    observe_agent(s, result(SIM_STOP, "c2", STOPPED), 5.0)
    assert not has(s, "STOP_", 6.0)


@pytest.fixture
def mcp_client() -> Iterator[Agent]:
    client = Agent(mcp_server_url=DEFAULT_MCP_URL)
    try:
        yield client
    finally:
        client.stop()


def test_stop_error_payload_through_the_real_agent_wrapper(
    mcp_client: Agent, monkeypatch: pytest.MonkeyPatch
) -> None:
    # MCP server shape for a tool exception: _jsonrpc_tool_error(...)["result"].
    payload = {
        "content": [
            {
                "type": "text",
                "text": "Error running tool 'stop_moving': RuntimeError: Stop not confirmed",
            }
        ],
        "isError": True,
    }
    monkeypatch.setattr(mcp_client, "_mcp_tool_call", lambda name, args: payload)
    tool = mcp_client._mcp_tool_to_langchain({"name": SIM_STOP, "description": "d"})
    text = tool.invoke({})  # the string that becomes ToolMessage.content
    s = _s()
    observe_agent(s, call(SIM_STOP, "c1"), 1.0)
    observe_agent(s, result(SIM_STOP, "c1", text), 2.0)
    assert "STOP_FAILED" in alerts(s, B, 3.0)


# --- SONIC stop
def test_sonic_stop_result_alone_is_not_confirmation() -> None:
    s = _s(mcp_configured=True)
    observe_navigation_status(s, ACTIVE, 9.0)
    observe_agent(s, call(SONIC_STOP, "c1"), 10.0)
    observe_agent(s, result(SONIC_STOP, "c1", STOPPING_REPLY), 10.2)
    observe_navigation_status(s, STOPPING, 12.0)
    assert "STOP_UNCONFIRMED 6.0s" in alerts(s, B, 16.0)


def test_disarmed_is_shown_but_never_confirms_a_sonic_stop() -> None:
    # A normal stop and a restart between two polls give the same two answers: the old
    # process says stopping, the new one starts disarmed. The status has no session id.
    s = _s(mcp_configured=True)
    observe_agent(s, call(SONIC_STOP, "c1"), 10.0)
    observe_agent(s, result(SONIC_STOP, "c1", STOPPING_REPLY), 10.2)
    observe_navigation_status(s, DISARMED, 12.0)
    assert "STOP_UNCONFIRMED 7.0s" in alerts(s, B, 17.0)
    out = render(s, B, 17.0)
    assert "stop: disarmed observed; not linked to the stop (no session id)" in out
    assert "native IDLE" not in out
    observe_agent(s, result(SONIC_MOVE, "w", WALKING), 18.0)  # a new goal ends the question
    assert not has(s, "STOP_", 19.0)


def test_poll_started_before_the_stop_result_does_not_confirm() -> None:
    s = _s(mcp_configured=True)
    observe_agent(s, call(SONIC_STOP, "c1"), 10.0)
    observe_agent(s, result(SONIC_STOP, "c1", STOPPING_REPLY), 10.2)
    observe_navigation_status(s, DISARMED, 10.4, started=9.9)  # sent before the stop result
    assert s.stop_note == "" and has(s, "STOP_UNCONFIRMED", 16.0)


def test_stop_on_an_already_disarmed_session_is_not_a_native_ack() -> None:
    s = _s(mcp_configured=True)
    observe_agent(s, call(SONIC_STOP, "c1"), 10.0)
    observe_agent(s, result(SONIC_STOP, "c1", "Stopping: navigation phase disarmed."), 10.2)
    observe_navigation_status(s, DISARMED, 12.0)
    assert not has(s, "STOP_", 30.0)
    assert "stop: session already disarmed" in render(s, B, 13.0)


def test_sonic_stop_result_with_fault_or_unknown_text_is_stop_failed() -> None:
    for text in ("Stopping: navigation phase fault.", "Error running tool 'stop_walking': boom"):
        s = _s(mcp_configured=True)
        observe_agent(s, call(SONIC_STOP, "c1"), 1.0)
        observe_agent(s, result(SONIC_STOP, "c1", text), 1.1)
        assert "STOP_FAILED" in alerts(s, B, 2.0)
        observe_agent(s, call(SONIC_STOP, "c2"), 3.0)  # a later stop the session took
        observe_agent(s, result(SONIC_STOP, "c2", STOPPING_REPLY), 3.1)
        assert not has(s, "STOP_FAILED", 4.0) and has(s, "STOP_UNCONFIRMED", 9.0)


def test_fault_after_a_lost_poll_is_a_nav_fault_not_the_stop_failing() -> None:
    s = _s(mcp_configured=True)
    observe_agent(s, call(SONIC_STOP, "c1"), 1.0)
    observe_agent(s, result(SONIC_STOP, "c1", STOPPING_REPLY), 1.1)
    observe_navigation_status(s, None, 2.0)  # poll failed: still pending
    assert has(s, "STOP_UNCONFIRMED", 7.0)
    assert "MCP_UNREACHABLE" in alerts(s, B, 7.0)
    observe_navigation_status(s, FAULT, 8.0)  # the current session faulted; whose stop is unknown
    assert has(s, "NAV_FAULT", 9.0) and has(s, "STOP_UNCONFIRMED", 9.0)
    assert not has(s, "STOP_FAILED", 9.0)


def test_sonic_stop_without_mcp_poll_never_confirms() -> None:
    s = _s(mcp_configured=False)
    observe_agent(s, call(SONIC_STOP, "c1"), 1.0)
    observe_agent(s, result(SONIC_STOP, "c1", STOPPING_REPLY), 1.1)
    assert has(s, "STOP_UNCONFIRMED", 60.0)


# --- goals
def _move(outcome: str) -> ToolMessage:
    text = json.dumps({"message": "m", "duration_ms": 1.0, "metadata": {"outcome": outcome}})
    return result(SIM_MOVE, "x", text)


WALKING = "Walking to 1.00 m ahead, 0.00 m left."


def test_sim_goal_failures_and_reset() -> None:
    s = _s()
    for t, o in ((1.0, "cancelled"), (2.0, "timed_out"), (3.0, "superseded")):
        observe_agent(s, _move(o), t)
    assert not has(s, "GOAL_FAILS", 3.5)
    observe_agent(s, _move("failed"), 4.0)
    assert "GOAL_FAILS 3" in alerts(s, B, 5.0)
    observe_agent(s, _move("reached"), 6.0)
    assert not has(s, "GOAL_FAILS", 7.0)


def test_sim_move_without_a_known_outcome_is_unknown_not_a_failure() -> None:
    s = _s()
    error = _jsonrpc_tool_error(1, "Error running tool 'move_to': TimeoutError: no reply")
    for i in range(3):
        observe_agent(s, result(SIM_MOVE, f"e{i}", error["result"]["content"][0]["text"]), 1.0 + i)
    observe_agent(s, _move("no_path"), 4.0)  # not an outcome move_to defines
    assert s.goal_failures == 0 and not has(s, "GOAL_FAILS", 5.0)
    assert "move_to: result unknown: " in render(s, B, 5.0)
    observe_agent(s, _move("no_pose"), 6.0)
    assert s.goal_failures == 1 and s.move_note == ""


def test_sonic_counts_walk_refusals_in_a_row_and_not_cancels() -> None:
    s = _s()
    for i in range(3):  # accepted goals, each cancelled by a stop: nothing to count
        observe_agent(s, call(SONIC_MOVE, f"w{i}"), 10.0 * i)
        observe_agent(s, result(SONIC_MOVE, f"w{i}", WALKING), 10.0 * i + 0.1)
        observe_agent(s, call(SONIC_STOP, f"s{i}"), 10.0 * i + 2.0)
    assert s.walk_refusals == 0 and s.goal_failures == 0
    for i in range(3):
        refused = "Not walking: no active navigation session (phase disarmed)."
        observe_agent(s, result(SONIC_MOVE, f"r{i}", refused), 40.0 + i)
    assert "WALK_REFUSALS 3" in alerts(s, B, 43.0)
    assert not has(s, "GOAL_FAILS", 43.0)
    observe_agent(s, result(SONIC_MOVE, "ok", WALKING), 44.0)
    assert s.walk_refusals == 0 and not has(s, "WALK_REFUSALS", 45.0)


def test_walk_to_tool_errors_are_unknown_not_refusals() -> None:
    s = _s(mcp_configured=True)
    # The text the agent's MCP wrapper puts in the ToolMessage when the tool raises.
    error = _jsonrpc_tool_error(1, "Error running tool 'walk_to': TimeoutError: no reply")
    text = error["result"]["content"][0]["text"]
    for i in range(3):
        observe_agent(s, result(SONIC_MOVE, f"e{i}", text), 10.0 + i)
    assert s.walk_refusals == 0 and not has(s, "WALK_REFUSALS", 13.0)
    assert "walk_to: result unknown: Error running tool 'walk_to'" in render(s, B, 13.0)
    observe_agent(s, result(SONIC_MOVE, "r", "Goal refused by the navigation stack."), 14.0)
    assert s.walk_refusals == 1 and s.move_note == ""


def test_walk_to_goal_timeout_is_unknown_not_a_refusal() -> None:
    def lost_reply(request_id: str, goal: Any) -> bool:
        raise TimeoutError("RPC call to 'set_navigation_goal' timed out after 120.0 seconds")

    skills = SonicNavigationSkills()
    skills._execution = SimpleNamespace(
        get_navigation_status=lambda: {"phase": "active", "request_id": "req-1"},
        set_navigation_goal=lost_reply,
    )
    try:
        text = skills.walk_to(1.0)  # the goal may have been taken; only the reply was lost
    finally:
        skills.stop()
    s = _s(mcp_configured=True)
    for i in range(3):
        observe_agent(s, result(SONIC_MOVE, f"t{i}", text), 10.0 + i)
    assert text.startswith("Goal refused: ") and s.walk_refusals == 0
    assert not has(s, "WALK_REFUSALS", 13.0) and s.move_note.startswith("walk_to: result unknown")


# --- status text and display
def test_parse_navigation_status() -> None:
    assert parse_navigation_status(ACTIVE) == NavStatus("active", "None", "idle", ACTIVE)
    down = "Navigation phase active, fault None; peer status unavailable (TimeoutError)."
    parsed = parse_navigation_status(down)
    assert parsed is not None and parsed.peer_state is None
    assert parse_navigation_status("garbage") is None


def test_nav_fault_cases() -> None:
    s = _s(mcp_configured=True)
    observe_navigation_status(s, ACTIVE, 1.0)
    assert not has(s, "NAV_FAULT", 1.5)
    for text in (
        FAULT,
        "Navigation phase active, fault None; peer status unavailable (TimeoutError).",
        "garbage",
    ):
        observe_navigation_status(s, text, 2.0)
        assert has(s, "NAV_FAULT", 2.5)


def test_odd_tool_content_does_not_crash() -> None:
    s = _s()
    observe_agent(s, call(SIM_STOP, "x"), 0.5)
    observe_agent(
        s,
        ToolMessage([{"type": "text", "text": "not json"}], tool_call_id="x", name=SIM_STOP),
        1.0,
    )
    observe_agent(s, result(SIM_MOVE, "y", "not json"), 2.0)
    assert "STOP_FAILED" in alerts(s, B, 3.0)


def test_render_labels_the_three_readiness_fields_separately() -> None:
    s = _s(mcp_configured=True)
    observe_topic(s, "odom", 7.0)
    observe_navigation_status(s, ACTIVE, 9.0)
    out = render(s, B, 10.0)
    assert "STALE odom 3.0s" in out
    assert "color_image" in out
    assert "session phase (pc2): active" in out
    assert "peer planner (workstation): idle" in out


def test_snapshot_is_json_safe_and_records_the_agent_turn() -> None:
    s = _s()
    observe_topic(s, "odom", 1.0)
    observe_agent(s, call("navigation_status", "n1"), 1.0)
    observe_agent(s, result("navigation_status", "n1", ACTIVE), 1.5)
    observe_agent(s, AIMessage("The session is active."), 2.0)
    snap = json.loads(json.dumps(snapshot(s, B, 2.5)))
    assert snap["agent"]["last_call"] == "navigation_status"
    assert snap["agent"]["last_result"] == "navigation_status"
    assert snap["agent"]["last_reply_age_s"] == 0.5
    assert snap["topics"]["odom"]["age_s"] == 1.5


# --- native guard (hardware sampler log)
class _FakeExecution:
    """The slice of the execution RPC that walk_agent.Agent.sample() reads."""

    def get_navigation_status(self) -> dict[str, Any]:
        return {"phase": "disarmed", "fault": None, "pose_ready": True}

    def get_feedback(self) -> object:
        return SimpleNamespace(
            index=7,
            received_monotonic=99.0,
            base_quat_measured=(math.cos(0.25), 0.0, 0.0, math.sin(0.25)),
            planner_guard=SimpleNamespace(
                mode=1,
                applied_sequence=12,
                high_water=12,
                latched=False,
                lease_armed=True,
                fault=None,
            ),
        )


def _row(**kw: Any) -> dict[str, Any]:
    """A real sampler row, so this test breaks if the sampler format changes."""
    row = walk_agent.Agent(_FakeExecution(), clock=lambda: 100.0).sample()
    row.update(kw)
    return row


def test_native_guard_line_from_a_fresh_sampler_row() -> None:
    s = _s(native_log_configured=True)
    row = _row(monotonic=100.00, feedback_monotonic=99.98, mode=0, latched=False, lease_armed=False)
    observe_native_row(s, json.dumps(row), 10.0)
    out = render(s, B, 10.5)
    assert (
        "native guard (pc2 sampler): IDLE, latched False, lease_armed False, "
        "feedback age 0.02 s, row 0.5 s old"
    ) in out
    assert not has(s, "NATIVE_LOG_STALE", 10.5)


def test_native_guard_is_unknown_when_samples_stop_or_never_start() -> None:
    s = _s(native_log_configured=True)
    assert "native guard (pc2 sampler): unknown (no row yet)" in render(s, B, 1.0)
    observe_native_row(s, json.dumps(_row(monotonic=100.0, feedback_monotonic=99.98, mode=0)), 10.0)
    assert "native guard (pc2 sampler): unknown (samples stopped 5.0 s ago)" in render(s, B, 15.0)
    assert "NATIVE_LOG_STALE 5.0s" in alerts(s, B, 15.0)


def test_native_error_row_and_bad_json_do_not_count_as_samples() -> None:
    s = _s(native_log_configured=True)
    observe_native_row(s, "not json", 1.0)
    observe_native_row(s, json.dumps({"monotonic": 5.0, "error": "x"}), 2.0)
    assert s.native_row is None
    observe_native_row(s, json.dumps(_row(feedback=False)), 3.0)  # a row, but no guard fields
    assert "native guard (pc2 sampler): no feedback" in render(s, B, 3.5)


# --- review fixes
def test_nameless_failed_stop_result_is_stop_failed() -> None:
    for tool in (SIM_STOP, SONIC_STOP):
        s = _s()
        observe_agent(s, call(tool, "c1"), 1.0)
        observe_agent(s, ToolMessage("No result: boom", tool_call_id="c1"), 2.0)
        assert "STOP_FAILED" in alerts(s, B, 3.0)
        assert not s.stop_called


def test_repeated_sonic_stop_keeps_the_oldest_unconfirmed_age() -> None:
    s = _s(mcp_configured=True)
    observe_agent(s, call(SONIC_STOP, "c1"), 1.0)
    observe_agent(s, result(SONIC_STOP, "c1", STOPPING_REPLY), 1.1)
    observe_agent(s, call(SONIC_STOP, "c2"), 5.5)
    observe_agent(s, result(SONIC_STOP, "c2", STOPPING_REPLY), 5.6)
    observe_navigation_status(s, DISARMED, 6.0, started=5.4)
    observe_navigation_status(s, STOPPING, 6.5, started=6.4)
    assert "STOP_UNCONFIRMED 6.0s" in alerts(s, B, 7.0)


def test_render_survives_a_sampler_row_with_missing_keys() -> None:
    s = _s(native_log_configured=True)
    observe_native_row(s, json.dumps({"feedback": True, "mode": 1, "monotonic": 1.0}), 1.0)
    assert "feedback age unknown" in render(s, B, 1.5)


def test_latched_mode_zero_is_not_named_idle() -> None:
    s = _s(native_log_configured=True)
    row = _row(monotonic=100.0, feedback_monotonic=99.98, mode=0, latched=True)
    observe_native_row(s, json.dumps(row), 1.0)
    out = render(s, B, 1.5)
    assert "mode 0, latched True" in out
    assert "IDLE" not in out


# --- command line
def test_run_topic_keeps_only_the_selected_domain() -> None:
    assert run_topic("dimos/odom#geometry_msgs.PoseStamped", "") == "odom"
    assert run_topic("dimos-domains/a/odom#geometry_msgs.PoseStamped", "a") == "odom"
    assert run_topic("dimos/odom/geometry_msgs.PoseStamped", "") == "odom"  # real key layout
    assert run_topic("dimos-domains/b/odom#geometry_msgs.PoseStamped", "a") is None
    assert run_topic("dimos-domains/b/odom#geometry_msgs.PoseStamped", "") is None
    assert run_topic("dimos/odom#geometry_msgs.PoseStamped", "a") is None


def test_a_second_domain_cannot_mask_a_stale_topic() -> None:
    # Two runs publish "odom". Run "a" stops at t=1; run "b" keeps publishing.
    s = MonitorState(started=0.0)
    b = Budgets(watch={"odom": 1.0})
    for t in (0.5, 1.0):
        for key in ("dimos-domains/a/odom#x", "dimos-domains/b/odom#x"):
            if name := run_topic(key, "a"):
                observe_topic(s, name, t)
    for t in (2.0, 3.0, 4.0):
        if name := run_topic("dimos-domains/b/odom#x", "a"):
            observe_topic(s, name, t)
    assert alerts(s, b, 4.0) == ["STALE odom 3.0s"]


def test_mcp_poll_failure_returns_none(monkeypatch: pytest.MonkeyPatch) -> None:
    def boom(*a: Any, **k: Any) -> None:
        raise requests.ConnectionError("down")

    monkeypatch.setattr(requests, "post", boom)
    assert poll_navigation_status("http://127.0.0.1:1/mcp") is None


def test_mcp_poll_success_returns_the_status_text(monkeypatch: pytest.MonkeyPatch) -> None:
    # The shape `dimos mcp call` parses: JSON-RPC result with a text content list.
    reply = {"jsonrpc": "2.0", "id": "x", "result": {"content": [{"type": "text", "text": ACTIVE}]}}
    sent: dict[str, Any] = {}

    def post(url: str, json: dict[str, Any], timeout: float) -> Any:
        sent.update(json)
        return SimpleNamespace(status_code=200, raise_for_status=lambda: None, json=lambda: reply)

    monkeypatch.setattr(requests, "post", post)
    assert poll_navigation_status("http://127.0.0.1:1/mcp") == ACTIVE
    assert sent["method"] == "tools/call"
    assert sent["params"] == {"name": "navigation_status", "arguments": {}}


def test_watch_flag_overrides_and_adds() -> None:
    got = parse_watch(PROFILES["sim"].watch, ["odom=0.5", "lidar=3"])
    assert got == {"odom": 0.5, "color_image": 2.0, "lidar": 3.0}
    for bad in ("odom", "odom=abc", "odom=0", "odom=-1", "=2"):
        with pytest.raises(Exception, match="--watch"):
            parse_watch({}, [bad])


def test_log_follower_sees_new_lines_and_keeps_a_partial_one(tmp_path: Path) -> None:
    path = tmp_path / "native.jsonl"
    path.write_text("old\n")
    follower = LogFollower(path)
    assert follower.read_lines() == []  # starts from the end
    with path.open("a") as f:
        f.write("one\ntwo\nthr")
        f.flush()
        assert follower.read_lines() == ["one", "two"]
        f.write("ee\n")
        f.flush()
        assert follower.read_lines() == ["three"]


def test_log_follower_waits_for_a_missing_file(tmp_path: Path) -> None:
    path = tmp_path / "later.jsonl"
    follower = LogFollower(path)
    assert follower.read_lines() == []
    path.write_text("a\n")
    assert follower.read_lines() == ["a"]


# --- second review fixes
def test_failed_polls_render_unknown_last() -> None:
    s = _s(mcp_configured=True)
    observe_navigation_status(s, DISARMED, 2.0)
    observe_navigation_status(s, None, 4.0)
    out = render(s, B, 5.0)
    assert "session phase (pc2): unknown (last: disarmed)" in out
    assert "peer planner (workstation): unknown (last: idle)" in out
    observe_navigation_status(s, DISARMED, 62.0)
    assert snapshot(s, B, 62.5)["mcp_ok"] is True


def test_replayed_or_unnumbered_native_rows_are_dropped() -> None:
    s = _s(native_log_configured=True)
    observe_native_row(s, json.dumps({"feedback": True, "mode": 1}), 1.0)
    observe_native_row(s, json.dumps({"feedback": True, "monotonic": "5"}), 1.0)
    assert s.native_row is None
    observe_native_row(s, json.dumps({"feedback": True, "monotonic": 5.0}), 2.0)
    observe_native_row(s, json.dumps({"feedback": True, "monotonic": 5.0}), 3.0)  # replay
    observe_native_row(s, json.dumps({"feedback": True, "monotonic": 4.0}), 4.0)  # older
    assert s.native_row_at == 2.0
    observe_native_row(s, json.dumps({"feedback": True, "monotonic": 6.0}), 5.0)
    assert s.native_row_at == 5.0


def test_unknown_flag_is_an_argparse_error() -> None:
    with pytest.raises(SystemExit):
        _parse_args(["--profile", "sim", "--mcp_url", "x"])
    assert _parse_args(["--profile", "sim", "--transport", "lcm"]).profile == "sim"


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _router(port: int) -> Any:
    config = zenoh.Config()
    config.insert_json5("mode", '"router"')
    config.insert_json5("listen/endpoints", f'["tcp/127.0.0.1:{port}"]')
    config.insert_json5("scouting/multicast/enabled", "false")
    return zenoh.open(config)


def test_camera_router_brings_only_color_image(tmp_path: Path) -> None:
    peer, pc2 = _free_port(), _free_port()
    routers = [_router(peer), _router(pc2)]
    pub_config = zenoh.Config()
    pub_config.insert_json5("mode", '"client"')
    pub_config.insert_json5("connect/endpoints", f'["tcp/127.0.0.1:{pc2}"]')
    publisher = zenoh.open(pub_config)
    domain, log = f"cam{pc2}", tmp_path / "monitor.jsonl"
    env = {**os.environ, "ZENOH_MODE": "client", "ZENOH_CONNECT": f"tcp/127.0.0.1:{peer}"}
    env |= {"ZENOH_SCOUTING": "false", "ZENOH_MULTICAST": "false"}
    monitor = subprocess.Popen(
        [
            *(sys.executable, "-m", "dimos.robot.unitree.g1.agent_monitor", "--profile", "sonic"),
            *("--domain", domain, "--router", f"tcp/127.0.0.1:{peer}"),
            *("--camera-router", f"tcp/127.0.0.1:{pc2}", "--log", str(log)),
        ],
        env=env,
        stdout=subprocess.DEVNULL,
    )
    try:
        deadline = time.monotonic() + 20
        topics: dict[str, Any] = {}
        while time.monotonic() < deadline and not (topics.get("color_image") or {}).get("age_s"):
            # On the pc2 router: the camera and a stream the monitor must not pull over.
            publisher.put(f"dimos-domains/{domain}/color_image/sensor_msgs.Image", b"x")
            publisher.put(f"dimos-domains/{domain}/lidar_raw/sensor_msgs.PointCloud2", b"x")
            time.sleep(0.1)
            lines = log.read_text().splitlines() if log.exists() else []
            topics = json.loads(lines[-1])["topics"] if lines else {}
        assert topics["color_image"]["age_s"] is not None
        assert topics["color_image"]["budget_s"] == 2.0
        assert topics["lidar_raw"]["age_s"] is None
    finally:
        monitor.send_signal(signal.SIGINT)
        monitor.wait(timeout=10)
        publisher.close()
        for router in routers:
            router.close()


def test_render_shows_notes_and_callback_errors() -> None:
    s = _s(notes=["a static note"])
    assert "callback errors" not in render(s, B, 1.0)
    s.callback_errors, s.last_callback_error = 2, "ValueError: bad"
    out = render(s, B, 1.0)
    assert "a static note" in out
    assert "callback errors: 2 (last: ValueError: bad)" in out
    snap = snapshot(s, B, 1.0)
    assert snap["callback_errors"] == 2 and snap["last_callback_error"] == "ValueError: bad"


def test_log_follower_restarts_after_truncate(tmp_path: Path) -> None:
    path = tmp_path / "native.jsonl"
    path.write_text("old line that is long\n")
    follower = LogFollower(path)
    assert follower.read_lines() == []
    path.write_text("new\n")  # truncated: shorter than the read position
    assert follower.read_lines() == ["new"]


def test_idle_only_when_latched_is_false() -> None:
    s = _s(native_log_configured=True)
    observe_native_row(
        s,
        json.dumps({"feedback": True, "mode": 0, "monotonic": 1.0, "feedback_monotonic": 0.9}),
        1.0,
    )
    out = render(s, B, 1.5)
    assert "mode 0, latched None" in out and "IDLE" not in out


def test_mcp_poll_with_a_wrong_reply_shape_returns_none(monkeypatch: pytest.MonkeyPatch) -> None:
    def post(url: str, json: dict[str, Any], timeout: float) -> Any:
        return SimpleNamespace(status_code=200, raise_for_status=lambda: None, json=lambda: [1])

    monkeypatch.setattr(requests, "post", post)
    assert poll_navigation_status("http://127.0.0.1:1/mcp") is None


BUSY = "Navigation phase active, fault None; planner state idle, fault control_busy."


def nav_alerts(s: MonitorState, now: float) -> list[str]:
    return [a for a in alerts(s, B, now) if not a.startswith("WAITING")]


def test_control_busy_shows_at_once_and_alerts_from_the_third_poll() -> None:
    s = MonitorState(started=0.0, mcp_configured=True)
    observe_navigation_status(s, BUSY, 1.0, 0.9)
    assert "peer planner (workstation): idle, fault control_busy" in render(s, B, 1.5)
    assert nav_alerts(s, 1.5) == nav_alerts(s, 2.9) == []  # one reply, two screens
    observe_navigation_status(s, BUSY, 3.0, 2.9)
    assert not has(s, "PEER_CONTROL_BUSY", 3.5)
    observe_navigation_status(s, BUSY, 5.0, 4.9)
    assert nav_alerts(s, 5.5) == ["PEER_CONTROL_BUSY 3 polls"]
    observe_navigation_status(s, ACTIVE, 7.0, 6.9)  # a normal reply clears it at once
    assert nav_alerts(s, 7.5) == []


def test_bell_rings_once_when_a_count_alert_starts_not_as_it_grows() -> None:
    def rings(before: list[str], after: list[str]) -> bool:
        return bool(_alert_keys(after) - _alert_keys(before))

    busy = [f"PEER_CONTROL_BUSY {n} polls" for n in (3, 4)]
    assert rings([], busy[:1]) and not rings(busy[:1], busy[1:])
    assert rings([], busy[:1])  # cleared, then the third poll again
    assert not rings(["WALK_REFUSALS 3"], ["WALK_REFUSALS 4"])
    assert not rings(["STALE odom 1.2s"], ["STALE odom 2.2s"])
    assert rings(["STALE odom 1.2s"], ["STALE odom 2.2s", "STALE color_image 2.1s"])


def test_control_busy_streak_breaks_on_a_failed_poll_or_another_fault() -> None:
    s = MonitorState(started=0.0, mcp_configured=True)
    for t, text in ((1.0, BUSY), (3.0, BUSY), (5.0, None), (7.0, BUSY), (9.0, BUSY)):
        observe_navigation_status(s, text, t, t - 0.1)
    assert s.busy_polls == 2 and not has(s, "PEER_CONTROL_BUSY", 9.5)
    other = "Navigation phase active, fault None; planner state idle, fault no_path."
    observe_navigation_status(s, other, 11.0, 10.9)
    assert s.busy_polls == 0 and nav_alerts(s, 11.5) == [f"NAV_FAULT {other}"]


def test_session_fault_alerts_at_once_beside_control_busy() -> None:
    s = MonitorState(started=0.0, mcp_configured=True)
    text = "Navigation phase fault, fault feedback_lost; planner state idle, fault control_busy."
    observe_navigation_status(s, text, 1.0, 0.9)
    assert nav_alerts(s, 1.5) == [f"NAV_FAULT {text}"]


def test_fresh_sampler_row_cannot_refresh_old_guard_feedback() -> None:
    s = _s(native_log_configured=True)
    row = _row(monotonic=100.0, feedback_monotonic=97.2, mode=0, latched=False)
    observe_native_row(s, json.dumps(row), 10.0)
    assert "native guard (pc2 sampler): unknown" in render(s, B, 10.5)
