# G1 Frontier Agent Monitoring Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Give the operator one written command per plan step (sim, SONIC two-host, real robot) that shows what the robot and the LLM do, and that raises a visible alert on a stale pose, a stale camera or an LLM stall.

**Architecture:** Step 1 gets a Cockpit layout (camera, costmap and path, agent chat, stats page). Steps 2 and 3 keep the existing `rerun_view.py` for the map. One new read-only workstation process, `agent_monitor.py`, runs beside any step. It measures topic age on one run's qualified topics, LLM wait time, stop confirmation and goal outcomes, polls `navigation_status` over MCP, and prints alerts. The validated pc2 and peer graphs do not change.

**Tech Stack:** Python 3.12, `dimos.web.cockpit`, `dimos.protocol.pubsub.impl.zenohpubsub`, `dimos.core.transport_factory.make_transport`, `requests`, pytest.

**Spec:** GitHub issue caisarl76/dimos#33 (`gh issue view 33 --repo caisarl76/dimos --json title,body`). Decisions the issue leaves open are in the next section. Revision 2 (2026-12-01) applies an external review; the "Evidence rules" table is the result. Revision 3 (2026-12-02) applies the second review: a stop needs proof that it entered `stopping`, the native guard line reads the walk-harness sampler log, Step 2 needs a real agent turn, and the two-host attachment uses the PID the run records.

## Design decisions (spec addendum)

| Issue item | Decision |
|---|---|
| Step 1 "one view" | New blueprint `unitree-g1-agentic-cockpit` = `unitree_g1_agentic` + `cockpit(Video, Map2D(path=...), Chat, page Stats)`. Cockpit panels carry a `stale N s` badge. The G1 Rerun config hides `world/color_image` on purpose and Rerun has no transcript panel. |
| Step 1 Rerun, `agentspy`, trace directory | No code. Flags in the written command. |
| Step 2 "port `rerun_view.py` and the readiness probe" | Already in this worktree: `rerun_view` imports, 26 readiness tests pass (rerun twice on 2026-12-01). Live checks are Task 5. |
| Step 2 "SONIC readiness next to the agent" | The monitor polls the `navigation_status` skill and prints its fields with exact labels (see Evidence rules). |
| Step 3 alerts | The alert table below. pc2 CPU and thermal load is a manual terminal for the first hardware run. |

### Evidence rules (what the monitor accepts as proof)

| Question | Proof | Not proof |
|---|---|---|
| Sim stop confirmed? | A `stop_moving` tool result whose text is JSON with `message` starting `Stopped.` (`MoveToSkillContainer.stop_moving` returns it only after the planner is idle and the pose is still). | Any other text. A failed tool call reaches the agent as plain exception text: `Agent._mcp_tool_to_langchain.call_tool` drops MCP `isError`, so `ToolMessage.status` stays `success`. |
| SONIC stop confirmed? | Both: (a) the `stop_walking` result says `Stopping: navigation phase stopping.` (this stop moved the session into `stopping`), and (b) a `navigation_status` poll that **started after** that result reports phase `disarmed`. From `stopping`, the session reaches `disarmed` only after the native IDLE acknowledgement, the peer cancel confirmation and settling (`SonicNavigationSession.tick`). | Phase `stopping`. A poll that started before the result, even if it returns after it. No `--mcp-url`. |
| SONIC stop with nothing to stop? | The result says phase `disarmed` or `pose`: `SonicNavigationSession.end` returns at once and sends nothing. The display says `stop: session already disarmed`. No alert. Native IDLE stays `unknown`. | This is not a native acknowledgement. |
| SONIC stop failed? | The result says phase `fault`, or any other text, or a poll that started after the result reports phase `fault`. | |
| Goal ended without arrival (SONIC)? | A `goal_reached` message with `data == False` on the peer router. `GlobalPlanner.cancel_goal` publishes `Bool(arrived)` once per terminal outcome. A `False` that follows a stop tool call for the same goal is a cancel and is not counted. | `walk_to` returning `Walking to …` (that is goal acceptance only). |
| Goal ended without arrival (sim)? | A `move_to` tool result with `metadata.outcome` other than `reached` or `superseded` (`move_to` blocks until the terminal outcome). | |
| Native SONIC IDLE? | `native IDLE: confirmed by session` only from the confirmed-stop rule above. Otherwise `native IDLE: unknown`. | Peer planner state `idle`. That is the workstation planner, not the native controller. An already-disarmed stop result. |
| Native guard state (hardware)? | The newest row of the walk-harness sampler log (`walk_agent.py` writes `/verification/walk-<session>.jsonl` at 25 Hz): `mode`, `latched`, `lease_armed`, and feedback age = row `monotonic` minus row `feedback_monotonic` (both are pc2 clocks). The row must have reached the workstation less than `--native-budget` seconds ago. | A row older than the budget (the display says `unknown`, samples stopped). An error row. A row with `feedback` false. |

**Open requirements, not closed by this plan:**
- The native guard line works only while the walk harness runs (its sampler writes the log). Guard fields that the sampler does not record (`planner_confirmed`, the guard's own feedback age) stay open until a pc2 re-provision adds a read-only skill.
- The sampler writes through a buffered file, so rows arrive in bursts about 1 s apart. `--native-budget` defaults to 3 s for this reason. The real burst size is checked on the first hardware run.
- The `GOAL_FAILS` counter cannot tell a planner failure from a cancel that is not a stop tool call (for example the harness ending the session); the runbook says so.

### Alert table (defaults are calibration knobs)

| Alert | Condition | Default |
|---|---|---|
| `WAITING <topic>` | topic never received since start, after the grace time | `--grace 5` |
| `STALE <topic> <age>s` | time since last receipt > budget | sim: `odom` 1.0, `color_image` 2.0. sonic: `odometry` 1.0, `lidar_raw` 1.0, `imu_raw` 1.0. Override or add with `--watch name=seconds` |
| `LLM_SLOW <s>s` | last agent message is a Human or Tool message, agent not idle, wait > budget | `--llm-budget 20` |
| `STOP_UNCONFIRMED <s>s` | a stop tool call has no proof (Evidence rules) after budget | `--stop-budget 5` |
| `STOP_FAILED` | a stop result that is not proof (sim); a SONIC stop result with phase `fault` or unknown text; or phase `fault` in a poll started after the stop result. Stays until a later confirmed stop | |
| `NATIVE_LOG_STALE <s>s` | `--native-log` is set and no new sampler row arrived within the budget | `--native-budget 3` |
| `GOAL_FAILS <n>` | n goals in a row that were refused or ended without arrival | `--goal-fail-limit 3` |
| `NAV_FAULT <text>` | session phase `fault`, a session fault other than `None`, peer status unavailable, or status text that does not parse | poll every `--mcp-period 2` |
| `MCP_UNREACHABLE` | the MCP poll fails or times out | timeout 1 s |

## Global Constraints

- Do not commit. Leave every change uncommitted for the user's review.
- Never add `Co-Authored-By` trailers.
- Do not change `unitree_g1_sonic_navigation_pc2*.py`, `unitree_g1_sonic_navigation_peer.py`, `sonic_navigation_skills.py`, or anything under `deploy/sonic_navigation/pc2/`.
- No hardcoded ports or URLs in code: MCP port from `dimos.agents.mcp.mcp_server.DEFAULT_MCP_PORT`, peer router default from `rerun_view.ROUTER`, sim router from `demo_navigation_two_host.PORTS["router_peer"]`.
- Imports at top of file. Type annotations everywhere; `uv run mypy` on new files must pass. HTTP through `requests`.
- The Cockpit blueprint lives in its own file (`cockpit()` needs the `web` extra at import time).
- After adding the blueprint: `uv run pytest dimos/robot/test_all_blueprints_generation.py`.
- Scripts that are not tests start with `demo_`.

## Review Focus

1. A watched topic that never arrives must show `WAITING`. Test in Task 2.
2. A monitor started in the middle of an agent turn must not raise `LLM_SLOW` from a message it never saw. Test in Task 2.
3. Tool content that is a list of blocks, or text that is not JSON, must not crash, and for a stop it must count as "not proof". Test in Task 2.
4. An unreachable MCP URL gives `MCP_UNREACHABLE`, the loop keeps running, and a pending SONIC stop stays pending. Tests in Tasks 2 and 3.
5. A stop sent to a session that is already disarmed must not show a native acknowledgement, and a poll that started before the stop must not confirm it. Tests in Task 2.
6. A second run in another Zenoh domain that publishes the same topic name must not keep a stale topic looking fresh. Test in Task 3.

---

### Task 1: Cockpit layout for the G1 sim agent

**Files:**
- Create: `dimos/robot/unitree/g1/blueprints/agentic/unitree_g1_agentic_cockpit.py`
- Modify (generated): `dimos/robot/all_blueprints.py`
- Reference: `dimos/robot/unitree/go2/blueprints/agentic/unitree_go2_agentic_cockpit.py`, `dimos/web/cockpit.py`

**Interfaces:**
- Consumes: `unitree_g1_agentic`. Streams `color_image`, `global_costmap`, `odom` (PoseStamped), `path`, `human_input`, `agent`, `agent_idle`.
- Produces: module-level `unitree_g1_agentic_cockpit`, CLI name `unitree-g1-agentic-cockpit`.

- [ ] **Step 1: Write the blueprint**

```python
unitree_g1_agentic_cockpit = autoconnect(
    unitree_g1_agentic,
    cockpit(
        layout=Row(
            Col(Video("color_image", title="Head camera"), Chat(title="Agent")),
            Map2D(path="path", title="Costmap and path"),
            shares=[1, 1],
        ),
        pages=[Stats()],
    ),
)
```

`Chat` declares a tx channel `audio_in`. If the build refuses it without a consumer, add `VoiceInput.blueprint()` as the Go2 file does. No `click=` and no `Teleop`: the agent owns goals here.

- [ ] **Step 2: Regenerate the registry.** Run `uv run pytest dimos/robot/test_all_blueprints_generation.py`, then `uv run dimos list | grep g1-agentic`. Expected: both `unitree-g1-agentic` and `unitree-g1-agentic-cockpit`.

- [ ] **Step 3: Check the sim-only guard.** Run `uv run dimos run unitree-g1-agentic-cockpit`. Expected: refuses with "runs only with --simulation mujoco".

- [ ] **Step 4: Live check.** Run `uv run dimos --simulation mujoco --viewer rerun run --local-relay unitree-g1-agentic-cockpit --agent.trace-dir logs/llm-trace/cockpit-check`. Expected: `http://127.0.0.1:7780/` shows the camera with an fps badge, the costmap with the robot pose, and the chat. Type "move forward 1 meter": the path draws, the transcript shows the `move_to` call, and `logs/llm-trace/cockpit-check/000-request.json` exists. Needs the genon key and `data/mujoco_menagerie`.

- [ ] **Step 5: Report** the changed files. Do not commit.

---

### Task 2: Monitor logic (pure, no I/O)

**Files:**
- Create: `dimos/robot/unitree/g1/agent_monitor.py`
- Test: `dimos/robot/unitree/g1/test_agent_monitor.py`
- Reference for the wrapper test: `dimos/agents/agent.py` (`_mcp_tool_to_langchain`), `dimos/agents/mcp/test_mcp_client_unit.py` (fixture `configured_mcp_client`), `dimos/agents/mcp/mcp_server.py` (`_jsonrpc_tool_error`)

**Interfaces (Task 3 uses these exact names):**

```python
SIM_STOP, SONIC_STOP = "stop_moving", "stop_walking"
SIM_MOVE, SONIC_MOVE = "move_to", "walk_to"

@dataclass(frozen=True)
class Profile:
    watch: dict[str, float]            # topic name -> max age, seconds
    goal_topic: str | None             # Bool topic with terminal goal outcomes

PROFILES: dict[str, Profile] = {
    "sim": Profile({"odom": 1.0, "color_image": 2.0}, None),
    "sonic": Profile({"odometry": 1.0, "lidar_raw": 1.0, "imu_raw": 1.0}, "goal_reached"),
}

@dataclass
class Budgets:
    watch: dict[str, float]
    grace_s: float = 5.0
    llm_s: float = 20.0
    stop_s: float = 5.0
    goal_fail_limit: int = 3
    native_budget_s: float = 3.0

@dataclass(frozen=True)
class NavStatus:
    phase: str                 # pc2 execution session phase
    session_fault: str         # "None" when clear
    peer_state: str | None     # workstation planner state; None = peer status unavailable
    raw: str

def parse_navigation_status(text: str) -> NavStatus | None   # None = text does not parse

@dataclass
class MonitorState:
    started: float
    mcp_configured: bool = False
    last_seen: dict[str, float] = field(default_factory=dict)
    waiting_llm_since: float | None = None
    stop_called: dict[str, tuple[str, float]] = field(default_factory=dict)  # call id -> (tool, call time)
    stop_awaiting_disarm: tuple[float, float] | None = None   # (call time, result time); set only by a result with phase `stopping`
    stop_note: str = ""                                       # "session already disarmed" after such a result
    stop_failed: bool = False
    stop_since_goal: bool = False
    goal_failures: int = 0
    last_tool: str = ""
    nav: NavStatus | None = None
    nav_raw: str | None = None
    nav_polled_at: float | None = None
    native_idle_confirmed_at: float | None = None
    native_log_configured: bool = False
    native_row: dict[str, Any] | None = None                  # newest sampler row
    native_row_at: float | None = None                        # workstation receipt time
    last_call: tuple[str, float] | None = None                # newest agent tool call (name, time)
    last_result: tuple[str, float] | None = None              # newest tool result (tool name, time)
    last_reply_at: float | None = None                        # newest AI message without tool calls
    mcp_ok: bool = True

def observe_topic(state: MonitorState, name: str, now: float) -> None
def observe_agent(state: MonitorState, msg: BaseMessage, now: float) -> None
def observe_idle(state: MonitorState, idle: bool, now: float) -> None
def observe_goal_reached(state: MonitorState, arrived: bool, now: float) -> None
def observe_navigation_status(state: MonitorState, text: str | None, now: float, started: float | None = None) -> None
    # text None = poll failed. started = when the poll request was sent (default: now).
def observe_native_row(state: MonitorState, line: str, now: float) -> None   # one JSON line of the sampler log; bad JSON is ignored
def alerts(state: MonitorState, budgets: Budgets, now: float) -> list[str]
def render(state: MonitorState, budgets: Budgets, now: float) -> str
def snapshot(state: MonitorState, budgets: Budgets, now: float) -> dict[str, Any]  # JSON-safe, for --log
```

All times are `time.monotonic()` values passed in by the caller.

- [ ] **Step 1: Write the failing tests**

```python
B = Budgets(watch={"odom": 1.0, "color_image": 2.0})
def _s(**kw) -> MonitorState: return MonitorState(started=0.0, **kw)
def has(s, prefix, now, b=B) -> bool: return any(a.startswith(prefix) for a in alerts(s, b, now))
def call(name, cid): return AIMessage("", tool_calls=[{"name": name, "args": {}, "id": cid}])
def result(name, cid, text): return ToolMessage(text, tool_call_id=cid, name=name)
ACTIVE = "Navigation phase active, fault None; planner state idle, fault None."
STOPPING = "Navigation phase stopping, fault None; planner state idle, fault None."
DISARMED = "Navigation phase disarmed, fault None; planner state idle, fault None."
FAULT = "Navigation phase fault, fault feedback_lost; planner state idle, fault None."

# --- topics
def test_fresh_topics_raise_nothing():
    s = _s(); observe_topic(s, "odom", 9.5); observe_topic(s, "color_image", 9.0)
    assert alerts(s, B, 10.0) == []

def test_stale_pose_is_named_with_its_age():
    s = _s(); observe_topic(s, "odom", 7.0); observe_topic(s, "color_image", 9.9)
    assert alerts(s, B, 10.0) == ["STALE odom 3.0s"]

def test_topic_never_seen_waits_only_after_grace():
    s = _s()
    assert alerts(s, B, 4.0) == []
    assert alerts(s, B, 6.0) == ["WAITING odom", "WAITING color_image"]

# --- LLM
def test_llm_slow_after_human_message_and_cleared_by_reply():
    s = _s(); observe_idle(s, False, 5.0); observe_agent(s, HumanMessage("go"), 5.0)
    assert "LLM_SLOW 25.0s" in alerts(s, B, 30.0)
    observe_agent(s, AIMessage("ok"), 30.0)
    assert not has(s, "LLM_SLOW", 31.0)

def test_no_llm_alert_when_started_mid_turn_or_idle():
    s = _s(); observe_idle(s, False, 1.0)
    assert not has(s, "LLM_SLOW", 100.0)
    observe_agent(s, HumanMessage("go"), 100.0); observe_idle(s, True, 101.0)
    assert not has(s, "LLM_SLOW", 200.0)

def test_running_tool_is_not_llm_wait():
    s = _s(); observe_agent(s, HumanMessage("go"), 1.0); observe_agent(s, call(SIM_MOVE, "c1"), 2.0)
    assert not has(s, "LLM_SLOW", 90.0)

# --- sim stop
STOPPED = json.dumps({"message": "Stopped. Robot is at x=0.00 y=0.00 heading=0deg.", "duration_ms": 900.0})

def test_sim_stop_unconfirmed_then_confirmed():
    s = _s(); observe_agent(s, call(SIM_STOP, "c9"), 10.0)
    assert not has(s, "STOP_UNCONFIRMED", 14.0)
    assert "STOP_UNCONFIRMED 6.0s" in alerts(s, B, 16.0)
    observe_agent(s, result(SIM_STOP, "c9", STOPPED), 16.5)
    assert not has(s, "STOP_", 17.0)

def test_sim_stop_error_text_with_success_status_is_stop_failed():
    # The exact text the agent wrapper returns for a failed tool call; status stays "success".
    s = _s(); observe_agent(s, call(SIM_STOP, "c1"), 1.0)
    observe_agent(s, result(SIM_STOP, "c1", "Stop not confirmed: planner state is FOLLOWING_PATH; the robot was still moving."), 2.0)
    assert "STOP_FAILED" in alerts(s, B, 3.0)
    observe_agent(s, call(SIM_STOP, "c2"), 4.0); observe_agent(s, result(SIM_STOP, "c2", STOPPED), 5.0)
    assert not has(s, "STOP_", 6.0)

def test_stop_error_payload_through_the_real_agent_wrapper(configured_mcp_client, monkeypatch):
    # MCP server shape for a tool exception: _jsonrpc_tool_error(...)["result"].
    payload = {"content": [{"type": "text", "text": "Error running tool 'stop_moving': Stop not confirmed"}], "isError": True}
    monkeypatch.setattr(configured_mcp_client, "_mcp_tool_call", lambda name, args: payload)
    tool = configured_mcp_client._mcp_tool_to_langchain({"name": SIM_STOP, "description": "d"})
    text = tool.invoke({})                      # the string that becomes ToolMessage.content
    s = _s(); observe_agent(s, call(SIM_STOP, "c1"), 1.0); observe_agent(s, result(SIM_STOP, "c1", text), 2.0)
    assert "STOP_FAILED" in alerts(s, B, 3.0)
```

Take the error text for the last test from what `mcp_server.py` really sends at its `_jsonrpc_tool_error` call for a tool exception. Import the fixture the way `test_mcp_client_unit.py` gets it (move it to a `conftest.py` only if it is not importable).

```python
# --- SONIC stop
def test_sonic_stop_result_alone_is_not_confirmation():
    s = _s(mcp_configured=True); observe_navigation_status(s, ACTIVE, 9.0)
    observe_agent(s, call(SONIC_STOP, "c1"), 10.0)
    observe_agent(s, result(SONIC_STOP, "c1", "Stopping: navigation phase stopping."), 10.2)
    observe_navigation_status(s, STOPPING, 12.0)
    assert "STOP_UNCONFIRMED 6.0s" in alerts(s, B, 16.0)

def test_sonic_stop_needs_a_disarmed_poll_started_after_the_result():
    s = _s(mcp_configured=True); observe_navigation_status(s, DISARMED, 9.0)   # old poll: not proof
    observe_agent(s, call(SONIC_STOP, "c1"), 10.0)
    observe_agent(s, result(SONIC_STOP, "c1", "Stopping: navigation phase stopping."), 10.2)
    assert has(s, "STOP_UNCONFIRMED", 16.0)
    observe_navigation_status(s, DISARMED, 16.5)
    assert not has(s, "STOP_", 17.0) and s.native_idle_confirmed_at == 16.5

def test_poll_started_before_the_stop_result_does_not_confirm():
    s = _s(mcp_configured=True); observe_agent(s, call(SONIC_STOP, "c1"), 10.0)
    observe_agent(s, result(SONIC_STOP, "c1", "Stopping: navigation phase stopping."), 10.2)
    observe_navigation_status(s, DISARMED, 10.4, started=9.9)    # sent before the stop, returned after
    assert s.native_idle_confirmed_at is None and has(s, "STOP_UNCONFIRMED", 16.0)
    observe_navigation_status(s, DISARMED, 16.6, started=16.5)
    assert not has(s, "STOP_", 17.0)

def test_stop_on_an_already_disarmed_session_is_not_a_native_ack():
    s = _s(mcp_configured=True); observe_agent(s, call(SONIC_STOP, "c1"), 10.0)
    observe_agent(s, result(SONIC_STOP, "c1", "Stopping: navigation phase disarmed."), 10.2)
    observe_navigation_status(s, DISARMED, 12.0)
    assert not has(s, "STOP_", 30.0) and s.native_idle_confirmed_at is None
    out = render(s, B, 13.0)
    assert "stop: session already disarmed" in out and "native IDLE: unknown" in out

def test_sonic_stop_result_with_fault_or_unknown_text_is_stop_failed():
    for text in ("Stopping: navigation phase fault.", "Error running tool 'stop_walking': boom"):
        s = _s(mcp_configured=True); observe_agent(s, call(SONIC_STOP, "c1"), 1.0)
        observe_agent(s, result(SONIC_STOP, "c1", text), 1.1)
        assert "STOP_FAILED" in alerts(s, B, 2.0)

def test_sonic_stop_fault_and_lost_mcp():
    s = _s(mcp_configured=True); observe_agent(s, call(SONIC_STOP, "c1"), 1.0)
    observe_agent(s, result(SONIC_STOP, "c1", "Stopping: navigation phase stopping."), 1.1)
    observe_navigation_status(s, None, 2.0)                       # poll failed: still pending
    assert has(s, "STOP_UNCONFIRMED", 7.0) and "MCP_UNREACHABLE" in alerts(s, B, 7.0)
    observe_navigation_status(s, FAULT, 8.0)
    assert "STOP_FAILED" in alerts(s, B, 9.0) and has(s, "NAV_FAULT", 9.0)

def test_sonic_stop_without_mcp_poll_never_confirms():
    s = _s(mcp_configured=False); observe_agent(s, call(SONIC_STOP, "c1"), 1.0)
    observe_agent(s, result(SONIC_STOP, "c1", "Stopping: navigation phase stopping."), 1.1)
    assert has(s, "STOP_UNCONFIRMED", 60.0)

# --- goals
def _move(outcome): return result(SIM_MOVE, "x", json.dumps({"message": "m", "duration_ms": 1.0, "metadata": {"outcome": outcome}}))
WALKING = "Walking to 1.00 m ahead, 0.00 m left."

def test_sim_goal_failures_and_reset():
    s = _s()
    for t, o in ((1.0, "no_path"), (2.0, "timed_out"), (3.0, "superseded")): observe_agent(s, _move(o), t)
    assert not has(s, "GOAL_FAILS", 3.5)
    observe_agent(s, _move("failed"), 4.0)
    assert "GOAL_FAILS 3" in alerts(s, B, 5.0)
    observe_agent(s, _move("reached"), 6.0)
    assert not has(s, "GOAL_FAILS", 7.0)

def test_three_accepted_sonic_goals_that_each_fail_in_planning():
    s = _s()
    for i in range(3):
        observe_agent(s, call(SONIC_MOVE, f"g{i}"), 10.0 * i)
        observe_agent(s, result(SONIC_MOVE, f"g{i}", WALKING), 10.0 * i + 0.1)   # accepted: no reset
        observe_goal_reached(s, False, 10.0 * i + 4.0)
    assert "GOAL_FAILS 3" in alerts(s, B, 30.0)
    observe_goal_reached(s, True, 40.0)
    assert not has(s, "GOAL_FAILS", 41.0)

def test_sonic_refusal_counts_and_stop_cancel_does_not():
    s = _s()
    observe_agent(s, result(SONIC_MOVE, "a", "Goal refused by the navigation stack."), 1.0)
    assert s.goal_failures == 1
    observe_agent(s, result(SONIC_MOVE, "b", WALKING), 2.0)
    observe_agent(s, call(SONIC_STOP, "c"), 3.0)
    observe_goal_reached(s, False, 3.5)             # cancel caused by the stop
    assert s.goal_failures == 1

# --- status text and display
def test_parse_navigation_status():
    assert parse_navigation_status(ACTIVE) == NavStatus("active", "None", "idle", ACTIVE)
    down = "Navigation phase active, fault None; peer status unavailable (TimeoutError)."
    assert parse_navigation_status(down).peer_state is None
    assert parse_navigation_status("garbage") is None

def test_nav_fault_cases():
    s = _s(mcp_configured=True); observe_navigation_status(s, ACTIVE, 1.0)
    assert not has(s, "NAV_FAULT", 1.5)
    for text in (FAULT, "Navigation phase active, fault None; peer status unavailable (TimeoutError).", "garbage"):
        observe_navigation_status(s, text, 2.0); assert has(s, "NAV_FAULT", 2.5)

def test_odd_tool_content_does_not_crash():
    s = _s(); observe_agent(s, call(SIM_STOP, "x"), 0.5)
    observe_agent(s, ToolMessage([{"type": "text", "text": "not json"}], tool_call_id="x", name=SIM_STOP), 1.0)
    observe_agent(s, result(SIM_MOVE, "y", "not json"), 2.0)
    assert "STOP_FAILED" in alerts(s, B, 3.0)

def test_render_labels_the_three_readiness_fields_separately():
    s = _s(mcp_configured=True); observe_topic(s, "odom", 7.0); observe_navigation_status(s, ACTIVE, 9.0)
    out = render(s, B, 10.0)
    assert "STALE odom 3.0s" in out and "color_image" in out
    assert "session phase (pc2): active" in out
    assert "peer planner (workstation): idle" in out
    assert "native IDLE: unknown" in out
    s2 = _s(mcp_configured=True); observe_agent(s2, call(SONIC_STOP, "c"), 1.0)
    observe_agent(s2, result(SONIC_STOP, "c", "Stopping: navigation phase stopping."), 1.1)
    observe_navigation_status(s2, DISARMED, 2.0)
    assert "native IDLE: confirmed by session 1.0 s ago" in render(s2, B, 3.0)

def test_snapshot_is_json_safe_and_records_the_agent_turn():
    s = _s(); observe_topic(s, "odom", 1.0)
    observe_agent(s, call("navigation_status", "n1"), 1.0)
    observe_agent(s, result("navigation_status", "n1", ACTIVE), 1.5)
    observe_agent(s, AIMessage("The session is active."), 2.0)
    snap = json.loads(json.dumps(snapshot(s, B, 2.5)))
    assert snap["agent"]["last_call"] == "navigation_status" and snap["agent"]["last_result"] == "navigation_status"
    assert snap["agent"]["last_reply_age_s"] == 0.5 and snap["topics"]["odom"]["age_s"] == 1.5

# --- native guard (hardware sampler log)
def _row(**kw):   # a real row: walk_agent.Agent.sample() with the fake execution of test_walk_agent.py
    ...

def test_native_guard_line_from_a_fresh_sampler_row():
    s = _s(native_log_configured=True)
    observe_native_row(s, json.dumps(_row(monotonic=100.00, feedback_monotonic=99.98, mode=0, latched=False, lease_armed=False)), 10.0)
    out = render(s, B, 10.5)
    assert "native guard (pc2 sampler): IDLE, latched False, lease_armed False, feedback age 0.02 s, row 0.5 s old" in out
    assert not has(s, "NATIVE_LOG_STALE", 10.5)

def test_native_guard_is_unknown_when_samples_stop_or_never_start():
    s = _s(native_log_configured=True)
    assert "native guard (pc2 sampler): unknown (no row yet)" in render(s, B, 1.0)
    observe_native_row(s, json.dumps(_row(monotonic=100.0, feedback_monotonic=99.98, mode=0)), 10.0)
    assert "native guard (pc2 sampler): unknown (samples stopped 5.0 s ago)" in render(s, B, 15.0)
    assert "NATIVE_LOG_STALE 5.0s" in alerts(s, B, 15.0)

def test_native_error_row_and_bad_json_do_not_count_as_samples():
    s = _s(native_log_configured=True)
    observe_native_row(s, "not json", 1.0); observe_native_row(s, json.dumps({"monotonic": 5.0, "error": "x"}), 2.0)
    assert s.native_row is None
    observe_native_row(s, json.dumps(_row(feedback=False)), 3.0)     # no feedback: a row, but no guard fields
    assert "native guard (pc2 sampler): no feedback" in render(s, B, 3.5)
```

- [ ] **Step 2: Run to see them fail.** `uv run pytest dimos/robot/unitree/g1/test_agent_monitor.py -q`. Expected: FAIL, `agent_monitor` not found.

- [ ] **Step 3: Implement the Interfaces block**

Rules the tests do not fully pin:
- Tool text: the content string, or the first text block when the content is a list.
- `parse_navigation_status` matches the exact format of `SonicNavigationSkills.navigation_status`: `Navigation phase {phase}, fault {fault}; planner state {state}, fault {fault}.` or `…; peer status unavailable ({Type}).`
- `observe_agent`: a Human or Tool message sets `waiting_llm_since`; any AI message clears it. A `move_to`/`walk_to` tool call clears `stop_since_goal`; a stop tool call sets it.
- `observe_goal_reached(True)` resets `goal_failures`; `False` adds one unless `stop_since_goal`.
- `walk_to` result not starting with `Walking to` adds one failure. A `Walking to` result changes nothing.
- SONIC stop result: parse `Stopping: navigation phase {phase}.`; `stopping` -> pending (`stop_awaiting_disarm`), `disarmed`/`pose` -> `stop_note`, anything else -> `stop_failed`. A poll confirms or fails a pending stop only when its `started` is later than the result time.
- Native guard: mode names come from the constants the deploy code already uses (see `pc2_tools/operator_start.py` and `workstation/walk_harness.py`, where mode 0 with `latched` false is IDLE); print the number for a mode with no name. `_row` in the tests must build its row with `walk_agent.Agent.sample()` so the test breaks if the sampler format changes.
- `last_call`, `last_result`, `last_reply_at` are updated by `observe_agent` and reported in `snapshot()["agent"]` as names and ages.
- `native_idle_confirmed_at` is set only by the confirmed-stop rule and cleared by the next move tool call or by a poll with phase `rearming` or `active`.
- `STOP_UNCONFIRMED` ages count from the stop tool call time.
- Alert order: topics in `budgets.watch` order, then LLM, stop, goal, nav, MCP.
- `render`: one line per watched topic (age, budget); one agent line (`idle`, `waiting for LLM 12.3 s`, `running <tool>`); when `mcp_configured`, the three labelled lines plus the poll age and the `stop:` note if any; when `native_log_configured`, the `native guard (pc2 sampler):` line; then one line per alert.

- [ ] **Step 4: Run tests and mypy.** `uv run pytest dimos/robot/unitree/g1/test_agent_monitor.py -q && uv run mypy dimos/robot/unitree/g1/agent_monitor.py`. Expected: all pass.

- [ ] **Step 5: Report** the changed files. Do not commit.

---

### Task 3: Monitor command line (subscriptions, MCP poll, display)

**Files:**
- Modify: `dimos/robot/unitree/g1/agent_monitor.py`
- Test: `dimos/robot/unitree/g1/test_agent_monitor.py`
- Reference: `deploy/sonic_navigation/workstation/rerun_view.py` (Zenoh client on a router), `dimos/protocol/pubsub/impl/zenohpubsub.py` (`KEY_PREFIX`, key layout `dimos/<name>` and `dimos-domains/<domain>/<name>`, `subscribe`), `dimos/cli/agentspy/agentspy.py` (`make_transport("/agent")`, `apply_transport_arg`), the `dimos mcp call` code under `dimos/cli/` (request and reply shape)

**Interfaces:**

```python
def run_topic(key: str, domain: str) -> str | None
    # "dimos/odom#geometry_msgs.PoseStamped", ""  -> "odom"
    # "dimos-domains/a/odom#...", "a"             -> "odom"
    # a key of another domain, or of the default domain when domain != "" -> None
def poll_navigation_status(mcp_url: str, timeout_s: float = 1.0) -> str | None   # None on any request error
def main() -> None
```

CLI: `python -m dimos.robot.unitree.g1.agent_monitor --profile {sim,sonic} [--domain NAME] [--router ENDPOINT] [--mcp-url URL] [--watch NAME=SECONDS ...] [--grace 5] [--llm-budget 20] [--stop-budget 5] [--goal-fail-limit 3] [--mcp-period 2] [--native-log PATH] [--native-budget 3] [--log PATH]`

`--domain` defaults to `global_config.zenoh_domain`. `--watch` overrides or adds to the profile. `--log` appends one `snapshot()` JSON line per second. `--native-log` is a local file that the monitor follows from its end (the runbook fills it with `ssh pc2 tail -F`); each new line goes to `observe_native_row`.

- [ ] **Step 1: Write the failing tests**

```python
def test_run_topic_keeps_only_the_selected_domain():
    assert run_topic("dimos/odom#geometry_msgs.PoseStamped", "") == "odom"
    assert run_topic("dimos-domains/a/odom#geometry_msgs.PoseStamped", "a") == "odom"
    assert run_topic("dimos-domains/b/odom#geometry_msgs.PoseStamped", "a") is None
    assert run_topic("dimos-domains/b/odom#geometry_msgs.PoseStamped", "") is None
    assert run_topic("dimos/odom#geometry_msgs.PoseStamped", "a") is None

def test_a_second_domain_cannot_mask_a_stale_topic():
    # Two runs publish "odom". Run "a" stops at t=1; run "b" keeps publishing.
    s = MonitorState(started=0.0); b = Budgets(watch={"odom": 1.0})
    for t in (0.5, 1.0):
        for key in ("dimos-domains/a/odom#x", "dimos-domains/b/odom#x"):
            if (name := run_topic(key, "a")): observe_topic(s, name, t)
    for t in (2.0, 3.0, 4.0):
        if (name := run_topic("dimos-domains/b/odom#x", "a")): observe_topic(s, name, t)
    assert alerts(s, b, 4.0) == ["STALE odom 3.0s"]

def test_mcp_poll_failure_returns_none(monkeypatch):
    def boom(*a, **k): raise requests.ConnectionError("down")
    monkeypatch.setattr(requests, "post", boom)
    assert poll_navigation_status("http://127.0.0.1:1/mcp") is None

def test_mcp_poll_success_returns_the_status_text(monkeypatch):
    # Fake reply in the exact shape `dimos mcp call navigation_status` parses.
    ...
    assert poll_navigation_status(url) == ACTIVE

def test_watch_flag_overrides_and_adds():
    assert parse_watch(PROFILES["sim"].watch, ["odom=0.5", "lidar=3"]) == {"odom": 0.5, "color_image": 2.0, "lidar": 3.0}
```

Add `parse_watch(base: dict[str, float], items: list[str]) -> dict[str, float]`; a malformed item or a non-positive number is an argparse error.

- [ ] **Step 2: Run to see them fail.** Expected: the new tests FAIL.

- [ ] **Step 3: Implement**

- Sensor bus: with `--router`, `Zenoh(mode="client", connect=[router], scouting=False, multicast=False)`; without it, a default `Zenoh()`. Subscribe to this run's keys only: one wildcard subscription on `dimos/**` when the domain is empty, else `dimos-domains/<domain>/**`, and pass every key through `run_topic`. Do not call `subscribe_all` (it joins every domain). Receipt time is enough; decode only `goal_topic` (a `Bool`) to call `observe_goal_reached`.
- With `--transport lcm` topics have no domain; print one line that says cross-run isolation is not available on LCM.
- Agent bus: `make_transport("/agent")` and `make_transport("/agent_idle")` on the default transport with the same domain, as `agentspy` does. Confirm the idle topic name with `dimos spy` in Step 5.
- One lock around `MonitorState`.
- Main loop at 1 Hz: every `--mcp-period` seconds record `started = time.monotonic()`, then call `observe_navigation_status(state, poll_navigation_status(url), now, started)` when `--mcp-url` is set; clear the screen with an ANSI code; print `render(...)`; print `\a` when the alert list gains an entry; append `snapshot(...)` to `--log`. Ctrl-C exits cleanly.

- [ ] **Step 4: Run tests and mypy.** Expected: all pass.

- [ ] **Step 5: Write the local model stub** `dimos/robot/unitree/g1/demo_slow_llm.py`: a stdlib `http.server` on `127.0.0.1:<--port>` that logs the request path, waits `--delay` seconds (default 0), then returns one minimal valid chat-completion reply with the text `ok`. With `--tool NAME`, a request whose last message is not a tool result gets a reply with one tool call to `NAME` (no arguments); a request whose last message is a tool result gets the text `ok`. Task 5 uses this inside the simulator namespace, which has no route to a real model. Start the sim once against it to read the path the agent really posts to, and serve that shape.

- [ ] **Step 6: Live checks on the sim.** Use `--log logs/monitor/<name>.jsonl` in each and keep the files as evidence.

1. Stream loss. Terminal 1: Task 1 Step 4 command. Terminal 2: `uv run python -m dimos.robot.unitree.g1.agent_monitor --profile sim`. Expected: no alert. Then `dimos stop`: `STALE odom` and `STALE color_image` within 3 s, bell rings.
2. Run isolation. Start the sim with `--zenoh-domain a` and the monitor with `--domain a`. In a third terminal run a small publisher that sends `odom` (a `PoseStamped`) at 5 Hz in domain `b` (a `python - <<EOF` snippet with `global_config.update(zenoh_domain="b")` and `make_transport`; do not start a second sim, because two G1 sims share LCM control topics that the domain does not isolate). Check with `dimos --zenoh-domain b topic echo odom` that it publishes. Then stop the sim. Expected: `STALE odom` although domain `b` still publishes `odom`.
3. LLM stall. `python dimos/robot/unitree/g1/demo_slow_llm.py --port 18999 --delay 45`, start the sim with `OPENAI_BASE_URL=http://127.0.0.1:18999/v1`, then `dimos agent-send "hello"`. **Required:** the monitor shows `LLM_SLOW` from 20 s after the send, and the alert clears when the stub answers at 45 s. An immediate error reply is a failed check, not a pass.
4. Stop. Ask the agent to move 3 m, then call `dimos mcp call stop_moving`. Note in the report: an MCP call made outside the agent does not appear on `/agent`, so the monitor tracks only stops the agent makes. Then ask the agent to stop and confirm no `STOP_` alert remains after `Stopped.`

- [ ] **Step 7: Report** the changed files and the four log files. Do not commit.

---

### Task 4: Written commands and runbook

**Files:**
- Create: `docs/platforms/humanoid/g1/agent-monitoring.md`
- Modify: `dimos/robot/unitree/g1/deploy/sonic_navigation/README.md` (one "Monitoring" paragraph with a link, after the "Viewer" block)
- Modify: `dimos/robot/unitree/g1/blueprints/unitree_g1_agentic.py` (one docstring line that names the cockpit blueprint)

- [ ] **Step 1: Write `agent-monitoring.md`** with these sections.

Step 1, sim:
```bash
dimos --simulation mujoco --viewer rerun run --local-relay unitree-g1-agentic-cockpit \
  --agent.trace-dir logs/llm-trace/$(date +%Y%m%d-%H%M%S)
python -m dimos.robot.unitree.g1.agent_monitor --profile sim --log logs/monitor/$(date +%Y%m%d-%H%M%S).jsonl
```
Optional: `dimos agentspy`, `dimos spy`, `dimos top`, `dimos log -f`. Say that two sims on one machine need `--zenoh-domain <name>` and the monitor's `--domain <name>`.

Step 2, two-host sim: the command of Task 5 Step 2 (`monitor_two_host.sh`), with the note that the sim runs in a private network namespace, so the Rerun web page is not reachable from the host browser; the map view is checked on the hardware harness.

Step 3, real robot (workstation, after the walk harness shows its menu):
```bash
PYTHONPATH=$PWD .venv/bin/python dimos/robot/unitree/g1/deploy/sonic_navigation/workstation/rerun_view.py
AGENT__MCP_SERVER_URL=http://<pc2>:9990/mcp dimos run unitree-g1-sonic-navigation-agent \
  --agent.trace-dir logs/llm-trace/$(date +%Y%m%d-%H%M%S)
python -m dimos.robot.unitree.g1.agent_monitor --profile sonic \
  --router tcp/127.0.0.1:17211 --mcp-url http://<pc2>:9990/mcp \
  --native-log logs/monitor/native.jsonl --log logs/monitor/$(date +%Y%m%d-%H%M%S).jsonl
ssh pc2 'tail -n 1 -F <pc2 run directory>/walk-<session>.jsonl' > logs/monitor/native.jsonl
dimos agentspy
ssh pc2 'tegrastats --interval 2000 & while sleep 2; do echo "loadavg $(cut -d" " -f1-3 /proc/loadavg) / $(nproc) cpus"; done'
```
Before the session: `bash launch.sh --check-only` on pc2 (the readiness probe).

Also include:
- The alert table, with a column "what the operator does". On the real robot the first action for every alert is the native stop.
- The Evidence rules table, word for word, and the display labels: `session phase (pc2)`, `peer planner (workstation)`, `native IDLE`, `native guard (pc2 sampler)`, `stop:`. State that phase `active` means the operator began a session, and that `native IDLE: unknown` is the normal reading until a stop is confirmed.
- A screen layout for Step 3: left Rerun; right top monitor; right middle `agentspy`; right bottom the pc2 load terminal.

State these limits plainly:
- pc2 limits are initial values: load average above the CPU count, or a `tegrastats` temperature within 10 °C of its trip point (`/sys/class/thermal/thermal_zone*/trip_point_0_temp`). Marked "to confirm on the first hardware run".
- **Camera alert on hardware: pending.** The `sonic` profile has no camera row until the head-camera stream is ported (decision B1). Then run with `--watch color_image=2.0`.
- Native guard line: it reads the walk-harness sampler log, so it works only while the harness runs. `<pc2 run directory>` is the host directory that `launch.sh` mounts at `/verification`; `<session>` is the harness output directory name. Rows arrive in bursts (buffered file); `unknown (samples stopped …)` for more than a few seconds means the sampler or the ssh tail stopped. Not yet run on hardware. Guard fields the sampler does not record stay open until a pc2 re-provision.
- `GOAL_FAILS` counts refusals and goals that ended without arrival. A session ended by the harness also counts.
- The monitor sees only stops the agent makes. An operator's native stop or a direct MCP call does not appear on `/agent`.
- Topic age is receipt age on the workstation. Source-stamp checks stay in the readiness probe and `NavigationReadiness`.

- [ ] **Step 2: Add the README paragraph and the docstring line.**

- [ ] **Step 3: Check.** `pre-commit run --files <the three files>` with `.venv` active, and the docs tests if the repo runs fenced blocks (follow neighbouring pages for skip markers). Expected: clean.

- [ ] **Step 4: Report** the changed files. Do not commit.

---

### Task 5: Two-host sim attachment, agent turn, and hardware observation

The two-host simulator cannot be monitored as it is: `run_two_host.sh` runs in a private user and network namespace, its peer router is port 18612 (`PORTS["router_peer"]`), it builds `unitree_g1_sonic_navigation_pc2` without an MCP server, and it calls `SonicNavigationSkills` directly. The namespace has no route to a real model. Task 5 owns the `--agentic` flag (no other work item has it).

**Files:**
- Modify: `docs/artifacts/g1_navigation_sonic_20261013/demo_navigation_two_host.py` (`build_pc2`, manifest), `demo_navigation_sim.py` (argument pass-through), `run_two_host.sh` (optional second argument)
- Create: `docs/artifacts/g1_navigation_sonic_20261013/monitor_two_host.sh`

**Interfaces:**
- Consumes: the monitor CLI and `demo_slow_llm.py --tool` of Task 3.
- Produces: `run_two_host.sh <run-name> --agentic` and `monitor_two_host.sh <run-name> {monitor|agent} [log path]`.

- [ ] **Step 1: Add `--agentic` to the simulator.** With the flag, `build_pc2` solidifies `unitree_g1_sonic_navigation_pc2_agentic` and sets the `McpServer` host to `127.0.0.1` through the same `BlueprintConfigParser` input it already builds (the graph validator refuses all interfaces). Without the flag nothing changes. The manifest (`<output>/manifest.json`, which already has `netns` and `ports`) gains `"pid": os.getpid()` always, and `"mcp_url"` with the flag.

- [ ] **Step 2: Write `monitor_two_host.sh <run-name> {monitor|agent} [log path]`.** It reads `two-host-sim/<run-name>/manifest.json` for `pid`, `netns`, `ports.router_peer` and `mcp_url`. It refuses to continue unless `/proc/<pid>` exists and `readlink /proc/<pid>/ns/net` equals the manifest `netns` (a stale manifest or a reused PID must not put the monitor in the wrong namespace). Do not search by process name: the outer launcher's command line contains the same text. Then it runs `nsenter --target <pid> --user --net --preserve-credentials` with one of:
  - `monitor`: `.venv/bin/python -m dimos.robot.unitree.g1.agent_monitor --profile sonic --router tcp/127.0.0.1:<router_peer> --mcp-url <mcp_url> --log <log path>`
  - `agent`: starts `demo_slow_llm.py --tool navigation_status --port <free port>` in the background, then `dimos run unitree-g1-sonic-navigation-agent` with `AGENT__MCP_SERVER_URL=<mcp_url>` and `OPENAI_BASE_URL` set to the stub, and stops the stub on exit.

  The agent and the monitor must share a Zenoh path for `/agent` inside the namespace. `lo` there may not support multicast scouting. If the monitor does not see the agent's messages, run both as Zenoh clients of the peer router (`ZENOH_MODE=client`, `ZENOH_CONNECT=tcp/127.0.0.1:<router_peer>`, scouting and multicast off, in the script's environment for both modes) and record that choice in the script comment.

- [ ] **Step 3: Verify from one run.** Terminal 1: `bash docs/artifacts/g1_navigation_sonic_20261013/run_two_host.sh monitor-check --agentic`. Once the runner log shows the rearm, terminal 2: `monitor_two_host.sh monitor-check monitor logs/monitor/two-host.jsonl`, terminal 3: `monitor_two_host.sh monitor-check agent`, then inside the namespace send one message to the agent (`dimos agent-send "report navigation status"` through the same `nsenter`, or add an `ask` mode to the script). Needs the GR00T checkout and TensorRT (frontier Step 2 prerequisites).

Required in `logs/monitor/two-host.jsonl`, all from this run:
- at least one line where `odometry`, `lidar_raw` and `imu_raw` have ages under budget, and in the same line or within 5 s of it `agent.last_call == "navigation_status"`, `agent.last_result == "navigation_status"` and a `last_reply_age_s` (the agent turn went through the run's MCP server);
- at least one line with a parsed `navigation_status` from the monitor's own poll (session phase and peer planner state);
- when the script's outage or disconnect case runs, a `STALE` or `NAV_FAULT` line (stream loss proven in sim);
- when the script stops a session, the phase goes `stopping` then `disarmed`.

State in the report that the model in this check is a scripted stub: the check proves the path agent -> MCP -> skills -> monitor, not model behaviour.

Also confirm the simulator's own verdict is unchanged with `--agentic` (same pass/fail cases as a run without it). If the 2 s MCP poll or the agent turn changes the verdict, raise `--mcp-period`, send the agent message only between scripted cases, and record what was needed.

- [ ] **Step 4 (needs pc2 reachable, frontier Step 3): hardware observation.** Run the Step 3 layout of the runbook, with the `--native-log` tail, while the robot stands in a commissioned walk-harness session. Do not inject faults. Observe the operator's normal shutdown: the harness ends the session (expect phase `stopping` then `disarmed`, and the native guard line going to IDLE with a small feedback age), the operator runs `stop.sh` (it stops the graph container only; expect the same `STALE odometry` alert that the sim showed, and `native guard: unknown (samples stopped …)`), then the operator shuts down the native controller in its own terminal. Record the size of the sampler-log bursts and set `--native-budget` from it. Record idle and walking `tegrastats` temperatures and load average, and replace the initial pc2 limits in the runbook. Keep the monitor log with the session evidence. The hardware camera alert stays pending.

- [ ] **Step 5: Report** the changed files and logs. Do not commit.
