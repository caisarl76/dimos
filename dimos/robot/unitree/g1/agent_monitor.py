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

"""Read-only agent monitor: observed events in, alerts and text out.

The logic functions take ``time.monotonic()`` values from the caller and do no I/O.
``main`` is the command line around them (Zenoh subscriptions, MCP poll, display).
"""

import argparse
from collections.abc import Callable
from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import re
import signal
import sys
import threading
import time
from typing import IO, Any

from langchain_core.messages import AIMessage, BaseMessage, HumanMessage, ToolMessage

from dimos.agents.mcp.mcp_adapter import McpAdapter
from dimos.core.global_config import global_config
from dimos.core.transport_factory import apply_transport_arg, make_transport
from dimos.msgs.helpers import resolve_msg_type
from dimos.protocol.pubsub.impl.lcmpubsub import LCMPubSubBase
from dimos.protocol.pubsub.impl.zenohpubsub import Topic, ZenohPubSubBase

SIM_STOP, SONIC_STOP = "stop_moving", "stop_walking"
SIM_MOVE, SONIC_MOVE = "move_to", "walk_to"
# move_to's failure outcomes (dimos/agents/skills/move_to.py). Others count nothing.
MOVE_FAILED = ("failed", "cancelled", "timed_out", "no_pose")
# walk_to's refusal replies (sonic_navigation_skills.py). Its exception replies ("Goal refused:
# <exc>", "Not walking: could not begin ...") may follow a lost reply to an accepted call, so
# they are unknown, not refusals.
WALK_REFUSED = (
    "Refused:",
    "Not walking: no active navigation session",
    "Goal refused by the navigation stack",
)

# Native planner modes the deploy code accepts (sonic_feedback: "IDLE/SLOW_WALK").
_NATIVE_MODES: dict[Any, str] = {0: "IDLE", 1: "SLOW_WALK"}
_SESSION_STOP_RE = re.compile(r"Stopping: navigation phase (\w+)\.")
_STATUS_RE = re.compile(
    r"Navigation phase (\S+), fault ([^;]*); "
    r"(?:planner state (\S+), fault ([^;]*)|peer status unavailable \(\w*\))\."
)


@dataclass(frozen=True)
class Profile:
    watch: dict[str, float]  # topic name -> max age, seconds


PROFILES: dict[str, Profile] = {
    "sim": Profile({"odom": 1.0, "color_image": 2.0}),
    "sonic": Profile({"odometry": 1.0, "lidar_raw": 1.0, "imu_raw": 1.0}),
}
# control_busy = the peer's control slot was in use for that one request (a resend is
# safe). One reply can show on two screens, so count polls, not screens.
BUSY_POLLS = 3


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
    phase: str  # pc2 execution session phase
    session_fault: str  # "None" when clear
    peer_state: str | None  # workstation planner state; None = peer status unavailable
    raw: str
    peer_fault: str | None = None  # workstation planner fault, shown on the peer line


def parse_navigation_status(text: str) -> NavStatus | None:
    """Parse the text of SonicNavigationSkills.navigation_status; None if it does not match."""
    m = _STATUS_RE.fullmatch(text.strip())
    if m is None:
        return None
    peer_fault = None if m.group(4) in (None, "None") else m.group(4)
    return NavStatus(m.group(1), m.group(2), m.group(3), text, peer_fault)


@dataclass
class MonitorState:
    started: float
    mcp_configured: bool = False
    last_seen: dict[str, float] = field(default_factory=dict)
    waiting_llm_since: float | None = None
    stop_called: dict[str, tuple[str, float]] = field(default_factory=dict)  # id -> (tool, time)
    # SONIC stop the session took ("stopping") whose end the monitor cannot link to it:
    # (call time, result time). Cleared by the next accepted walk_to.
    stop_unconfirmed: tuple[float, float] | None = None
    stop_note: str = ""  # "session already disarmed" after such a result
    stop_failed: bool = False
    goal_failures: int = 0  # sim: move_to results without arrival, in a row
    walk_refusals: int = 0  # SONIC: walk_to refusals in a row
    move_note: str = ""  # newest move_to/walk_to result whose outcome is unknown
    busy_polls: int = 0  # status polls in a row whose peer fault is control_busy
    last_tool: str = ""
    nav: NavStatus | None = None
    nav_raw: str | None = None
    nav_polled_at: float | None = None
    native_log_configured: bool = False
    native_row: dict[str, Any] | None = None  # newest sampler row
    native_row_at: float | None = None  # workstation receipt time
    last_call: tuple[str, float] | None = None  # newest agent tool call (name, time)
    last_result: tuple[str, float] | None = None  # newest tool result (tool name, time)
    last_reply_at: float | None = None  # newest AI message without tool calls
    mcp_ok: bool = True
    notes: list[str] = field(default_factory=list)  # static lines shown on every screen
    callback_errors: int = 0
    last_callback_error: str = ""


def _tool_text(content: Any) -> str:
    """The content string, or the first text block when the content is a list."""
    if isinstance(content, str):
        return content
    if isinstance(content, list):
        for block in content:
            if isinstance(block, str):
                return block
            if isinstance(block, dict) and isinstance(block.get("text"), str):
                return str(block["text"])
    return ""


def _json_dict(text: str) -> dict[str, Any]:
    try:
        value = json.loads(text)
    except ValueError:
        return {}
    return value if isinstance(value, dict) else {}


def observe_topic(state: MonitorState, name: str, now: float) -> None:
    state.last_seen[name] = now


def observe_idle(state: MonitorState, idle: bool, now: float) -> None:
    if idle:
        state.waiting_llm_since = None


def _observe_result(state: MonitorState, msg: ToolMessage, now: float) -> None:
    text = _tool_text(msg.content)
    # A failed turn stores a result with no tool name; recover it from the call.
    name, call_time = state.stop_called.pop(msg.tool_call_id, (msg.name or "", now))
    name = name or msg.name or ""
    state.last_result = (msg.name or name, now)
    if name == SIM_STOP:
        if str(_json_dict(text).get("message", "")).startswith("Stopped."):
            state.stop_failed = False
        else:
            state.stop_failed = True
    elif name == SONIC_STOP:
        m = _SESSION_STOP_RE.fullmatch(text.strip())
        phase = m.group(1) if m else None
        state.stop_note = ""
        if phase in ("stopping", "disarmed", "pose"):
            state.stop_failed = False  # this stop call worked; an earlier failure is replaced
        if phase == "stopping":
            pending = state.stop_unconfirmed
            state.stop_unconfirmed = (min(call_time, pending[0]) if pending else call_time, now)
        elif phase in ("disarmed", "pose"):
            state.stop_note = "session already disarmed"
        else:
            state.stop_failed = True
    elif name == SIM_MOVE:
        outcome = _json_dict(text).get("metadata", {})
        outcome = outcome.get("outcome") if isinstance(outcome, dict) else None
        state.move_note = ""
        if outcome == "reached":
            state.goal_failures = 0
        elif outcome in MOVE_FAILED:
            state.goal_failures += 1
        elif outcome != "superseded":  # no outcome, e.g. "Error running tool ...": unknown
            state.move_note = f"move_to: result unknown: {text[:120]}"
    elif name == SONIC_MOVE:
        # Only acceptance is visible: goal_reached=False is also every cancel, and the
        # MCP status has no per-goal end reason. A tool error ("Error running tool ...")
        # says nothing about acceptance: shown as unknown, not counted.
        state.move_note = ""
        if text.startswith("Walking to"):
            state.walk_refusals = 0
            state.stop_unconfirmed = None  # a new goal: the old stop is no longer the question
        elif text.startswith(WALK_REFUSED):
            state.walk_refusals += 1
        else:
            state.move_note = f"walk_to: result unknown: {text[:120]}"


def observe_agent(state: MonitorState, msg: BaseMessage, now: float) -> None:
    if isinstance(msg, HumanMessage):
        state.waiting_llm_since = now
    elif isinstance(msg, ToolMessage):
        state.waiting_llm_since = now
        _observe_result(state, msg, now)
    elif isinstance(msg, AIMessage):
        state.waiting_llm_since = None
        if not msg.tool_calls:
            state.last_reply_at = now
        for tc in msg.tool_calls:
            name = tc["name"]
            state.last_call = (name, now)
            state.last_tool = name
            if name in (SIM_STOP, SONIC_STOP):
                state.stop_called[str(tc.get("id"))] = (name, now)
            elif name in (SIM_MOVE, SONIC_MOVE):
                state.stop_note = ""


def observe_navigation_status(
    state: MonitorState, text: str | None, now: float, started: float | None = None
) -> None:
    """text None = poll failed. started = when the poll request was sent (default: now)."""
    if text is None:
        state.mcp_ok = False
        state.busy_polls = 0
        return
    started = now if started is None else started
    state.mcp_ok = True
    state.nav_raw = text
    state.nav = nav = parse_navigation_status(text)
    state.nav_polled_at = now
    busy = nav is not None and nav.peer_fault == "control_busy"
    state.busy_polls = state.busy_polls + 1 if busy else 0
    # The status has no execution session id, and a restarted execution process also starts
    # disarmed, so a poll neither confirms nor fails a stop (a fault shows as NAV_FAULT).
    # Restore a confirmation once the stop result and the status name the same session.
    pending = state.stop_unconfirmed
    if pending is not None and started > pending[1] and nav is not None:
        if nav.phase == "disarmed":
            state.stop_note = "disarmed observed; not linked to the stop (no session id)"


def observe_native_row(state: MonitorState, line: str, now: float) -> None:
    """One JSON line of the sampler log. Bad JSON and error rows are ignored."""
    row = _json_dict(line)
    if not row or "error" in row:
        return
    mono = row.get("monotonic")
    if isinstance(mono, bool) or not isinstance(mono, int | float) or not math.isfinite(mono):
        return
    last = None if state.native_row is None else state.native_row.get("monotonic")
    if last is not None and not mono > last:  # a replayed old row is not fresh
        return
    state.native_row, state.native_row_at = row, now


def alerts(state: MonitorState, budgets: Budgets, now: float) -> list[str]:
    out: list[str] = []
    for name, budget in budgets.watch.items():
        seen = state.last_seen.get(name)
        if seen is None:
            if now - state.started > budgets.grace_s:
                out.append(f"WAITING {name}")
        elif now - seen > budget:
            out.append(f"STALE {name} {now - seen:.1f}s")
    if state.waiting_llm_since is not None and now - state.waiting_llm_since > budgets.llm_s:
        out.append(f"LLM_SLOW {now - state.waiting_llm_since:.1f}s")
    call_times = [t for _, t in state.stop_called.values()]
    if state.stop_unconfirmed is not None:
        call_times.append(state.stop_unconfirmed[0])
    out += [f"STOP_UNCONFIRMED {now - t:.1f}s" for t in call_times if now - t > budgets.stop_s]
    if state.stop_failed:
        out.append("STOP_FAILED")
    if state.native_log_configured:
        ref = state.started if state.native_row_at is None else state.native_row_at
        if now - ref > budgets.native_budget_s:
            out.append(f"NATIVE_LOG_STALE {now - ref:.1f}s")
    if state.goal_failures >= budgets.goal_fail_limit:
        out.append(f"GOAL_FAILS {state.goal_failures}")
    if state.walk_refusals >= budgets.goal_fail_limit:
        out.append(f"WALK_REFUSALS {state.walk_refusals}")
    if state.nav_raw is not None:
        nav = state.nav
        if nav is None:
            out.append(f"NAV_FAULT unparseable status: {state.nav_raw}")
        elif (
            nav.phase == "fault"
            or nav.session_fault != "None"
            or nav.peer_state is None
            or (nav.peer_fault and nav.peer_fault != "control_busy")
        ):
            out.append(f"NAV_FAULT {nav.raw}")
    if state.busy_polls >= BUSY_POLLS:
        out.append(f"PEER_CONTROL_BUSY {state.busy_polls} polls")
    if state.mcp_configured and not state.mcp_ok:
        out.append("MCP_UNREACHABLE")
    return out


def _age(at: float | None, now: float) -> float | None:
    return None if at is None else round(now - at, 3)


def _agent_line(state: MonitorState, now: float) -> str:
    if state.waiting_llm_since is not None:
        return f"agent: waiting for LLM {now - state.waiting_llm_since:.1f} s"
    call, res = state.last_call, state.last_result
    if call is not None and (res is None or res[1] <= call[1]):
        return f"agent: running {call[0]}"
    return "agent: idle"


def _native_guard_line(state: MonitorState, budgets: Budgets, now: float) -> str:
    label = "native guard (pc2 sampler): "
    row, at = state.native_row, state.native_row_at
    if row is None or at is None:
        return label + "unknown (no row yet)"
    age = now - at
    if age > budgets.native_budget_s:
        return label + f"unknown (samples stopped {age:.1f} s ago)"
    if not row.get("feedback"):
        return label + "no feedback"
    feedback_time = row.get("feedback_monotonic")
    if not isinstance(feedback_time, (int, float)) or not math.isfinite(feedback_time):
        return label + "unknown (feedback age unknown)"
    feedback_age = row["monotonic"] - feedback_time
    if feedback_age < 0 or feedback_age + age > budgets.native_budget_s:
        return (
            label + f"unknown (feedback age at sampling {feedback_age:.2f} s, row {age:.1f} s old)"
        )
    mode, latched = row.get("mode"), row.get("latched")
    mode_name = (
        _NATIVE_MODES[0]
        if mode == 0 and latched is False
        else ("mode 0" if mode == 0 else _NATIVE_MODES.get(mode, str(mode)))
    )
    return label + (
        f"{mode_name}, latched {latched}, lease_armed {row.get('lease_armed')}, "
        f"feedback age {feedback_age:.2f} s, row {age:.1f} s old"
    )


def render(state: MonitorState, budgets: Budgets, now: float) -> str:
    lines = list(state.notes)
    for name, budget in budgets.watch.items():
        seen = state.last_seen.get(name)
        age = "never seen" if seen is None else f"{now - seen:.1f} s ago"
        lines.append(f"{name}: {age} (budget {budget:.1f} s)")
    lines.append(_agent_line(state, now))
    if state.mcp_configured:
        nav = state.nav
        phase = "unknown" if state.nav_raw is None else "unparseable" if nav is None else nav.phase
        peer = "unknown" if nav is None else nav.peer_state or "unavailable"
        if nav is not None and nav.peer_fault:
            peer += f", fault {nav.peer_fault}"
        if state.nav_raw is not None and (not state.mcp_ok or nav is None):
            phase, peer = f"unknown (last: {phase})", f"unknown (last: {peer})"
        poll = (
            "no poll yet"
            if state.nav_polled_at is None
            else f"{now - state.nav_polled_at:.1f} s ago"
        )
        lines += [
            f"session phase (pc2): {phase}",
            f"peer planner (workstation): {peer}",
            f"navigation poll: {poll}",
        ]
        if state.stop_note:
            lines.append(f"stop: {state.stop_note}")
    if state.move_note:
        lines.append(state.move_note)
    if state.native_log_configured:
        lines.append(_native_guard_line(state, budgets, now))
    if state.callback_errors:
        lines.append(
            f"callback errors: {state.callback_errors} (last: {state.last_callback_error})"
        )
    lines += alerts(state, budgets, now)
    return "\n".join(lines)


def snapshot(state: MonitorState, budgets: Budgets, now: float) -> dict[str, Any]:
    """JSON-safe view of the state, for --log."""
    call, res = state.last_call, state.last_result
    waiting = state.waiting_llm_since
    nav = state.nav
    return {
        "t": now,
        "alerts": alerts(state, budgets, now),
        "topics": {
            name: {"age_s": _age(state.last_seen.get(name), now), "budget_s": budget}
            for name, budget in budgets.watch.items()
        },
        "agent": {
            "last_call": None if call is None else call[0],
            "last_call_age_s": None if call is None else _age(call[1], now),
            "last_result": None if res is None else res[0],
            "last_result_age_s": None if res is None else _age(res[1], now),
            "last_reply_age_s": _age(state.last_reply_at, now),
            "waiting_llm_s": _age(waiting, now),
        },
        "nav": None
        if nav is None
        else {
            "phase": nav.phase,
            "session_fault": nav.session_fault,
            "peer_state": nav.peer_state,
            "raw": nav.raw,
            "poll_age_s": _age(state.nav_polled_at, now),
        },
        "native": None
        if state.native_row is None
        else {**state.native_row, "row_age_s": _age(state.native_row_at, now)},
        "stop_note": state.stop_note,
        "move_note": state.move_note,
        "mcp_ok": state.mcp_ok,
        "callback_errors": state.callback_errors,
        "last_callback_error": state.last_callback_error,
        "notes": state.notes,
    }


# --- command line
def run_topic(key: str, domain: str) -> str | None:
    """Topic name of a Zenoh key in the selected domain; None for any other domain."""
    prefix = f"dimos-domains/{domain}/" if domain else "dimos/"
    if not key.startswith(prefix):
        return None
    name = key[len(prefix) :].split("#")[0]
    base, _, last = name.rpartition("/")
    return base if base and resolve_msg_type(last) is not None else name


def poll_navigation_status(mcp_url: str, timeout_s: float = 1.0) -> str | None:
    """The text of the ``navigation_status`` tool; None on any error or odd reply."""
    try:
        adapter = McpAdapter(mcp_url, timeout=math.ceil(timeout_s))
        return adapter.call_tool_text("navigation_status")
    except Exception:
        return None


def parse_watch(base: dict[str, float], items: list[str]) -> dict[str, float]:
    """Profile watch list with NAME=SECONDS overrides; a bad item is an argparse error."""
    out = dict(base)
    for item in items:
        name, _, seconds = item.partition("=")
        try:
            value = float(seconds)
        except ValueError:
            value = math.nan
        if not name or not value > 0 or math.isinf(value):
            raise argparse.ArgumentTypeError(f"--watch expects NAME=SECONDS (> 0), got {item!r}")
        out[name] = value
    return out


class LogFollower:
    """``tail -f`` from the end of a file. Waits for the file; keeps a partial last line."""

    def __init__(self, path: Path) -> None:
        self._path = path
        self._file: IO[str] | None = None
        self._inode = -1
        self._partial = ""
        self._open(from_end=True)

    def _open(self, from_end: bool) -> None:
        try:
            self._file = self._path.open(errors="replace")
            self._inode = os.fstat(self._file.fileno()).st_ino
        except OSError:
            self._file = None
            return
        if from_end:
            self._file.seek(0, 2)

    def read_lines(self) -> list[str]:
        if self._file is None:
            self._open(from_end=False)  # the file appeared after the start: read all of it
            if self._file is None:
                return []
        try:
            st = self._path.stat()
            if st.st_ino != self._inode or st.st_size < self._file.tell():
                self._file.close()  # rotated or truncated: read the new file from its start
                self._partial = ""
                self._open(from_end=False)
                if self._file is None:
                    return []
        except OSError:
            pass
        self._partial += self._file.read()
        *lines, self._partial = self._partial.split("\n")
        return lines


def _alert_keys(items: list[str]) -> set[str]:
    """Alerts without their changing age or count, so a growing one is not a new alert."""
    return {re.sub(r" [\d.]+(s| polls)?$", "", a) for a in items}


def _parse_args(argv: list[str]) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--profile", choices=sorted(PROFILES), required=True)
    p.add_argument("--domain", default=global_config.zenoh_domain)
    p.add_argument("--router", default=None, help="Zenoh router endpoint; default: peer mode")
    p.add_argument(
        "--camera-router",
        default=None,
        help="Second Zenoh router that carries color_image (pc2's own router); only that topic",
    )
    p.add_argument("--mcp-url", default=None, help="MCP URL to poll; default: no poll")
    p.add_argument("--watch", action="append", default=[], metavar="NAME=SECONDS")
    p.add_argument("--grace", type=float, default=5.0)
    p.add_argument("--llm-budget", type=float, default=20.0)
    p.add_argument("--stop-budget", type=float, default=5.0)
    p.add_argument("--goal-fail-limit", type=int, default=3)
    p.add_argument("--mcp-period", type=float, default=2.0)
    p.add_argument("--native-log", type=Path, default=None)
    p.add_argument("--native-budget", type=float, default=3.0)
    p.add_argument("--log", type=Path, default=None)
    p.add_argument("--transport", default=None)  # applied by apply_transport_arg
    args = p.parse_args(argv)
    try:
        args.watch = parse_watch(PROFILES[args.profile].watch, args.watch)
        if args.camera_router:
            args.watch.setdefault("color_image", 2.0)
    except argparse.ArgumentTypeError as e:
        p.error(str(e))
    return args


def main() -> None:
    argv = sys.argv[1:]
    apply_transport_arg(sys.argv)
    args = _parse_args(argv)
    global_config.update(zenoh_domain=args.domain)
    budgets = Budgets(
        watch=args.watch,
        grace_s=args.grace,
        llm_s=args.llm_budget,
        stop_s=args.stop_budget,
        goal_fail_limit=args.goal_fail_limit,
        native_budget_s=args.native_budget,
    )
    state = MonitorState(
        started=time.monotonic(),
        mcp_configured=bool(args.mcp_url),
        native_log_configured=bool(args.native_log),
    )
    lock = threading.Lock()

    def guarded(fn: Callable[..., None]) -> Callable[..., None]:
        """A callback error must show on the display, not vanish in the transport thread."""

        def wrapper(*a: Any) -> None:
            try:
                fn(*a)
            except Exception as e:
                with lock:
                    state.callback_errors += 1
                    state.last_callback_error = f"{type(e).__name__}: {e}"

        return wrapper

    @guarded
    def on_sensor(name: str | None, data: bytes) -> None:
        if name is None:
            return
        with lock:
            observe_topic(state, name, time.monotonic())

    @guarded
    def on_agent(msg: Any) -> None:
        with lock:
            if isinstance(msg, BaseMessage):
                observe_agent(state, msg, time.monotonic())

    @guarded
    def on_idle(msg: Any) -> None:
        with lock:
            observe_idle(state, bool(msg), time.monotonic())

    @guarded
    def on_zenoh(data: bytes, topic: Any) -> None:
        on_sensor(run_topic(str(topic.topic), args.domain), data)

    @guarded
    def on_lcm(data: bytes, topic: Any) -> None:
        on_sensor(str(topic.topic).lstrip("/").split("#")[0], data)

    # One wildcard subscription for this run's keys; run_topic drops the rest.
    # subscribe_all would join every domain.
    camera_bus: ZenohPubSubBase | None = None
    if global_config.transport == "zenoh":
        bus: ZenohPubSubBase | LCMPubSubBase
        bus = (
            ZenohPubSubBase(mode="client", connect=[args.router], scouting=False, multicast=False)
            if args.router
            else ZenohPubSubBase()
        )
        bus.start()
        prefix = f"dimos-domains/{args.domain}/" if args.domain else "dimos/"
        bus.subscribe(Topic(prefix + "**"), on_zenoh)
        if args.camera_router:
            # Only the camera key: a wildcard here would pull every pc2 stream over the link.
            camera_bus = ZenohPubSubBase(
                mode="client", connect=[args.camera_router], scouting=False, multicast=False
            )
            camera_bus.start()
            camera_bus.subscribe(Topic(prefix + "color_image/**"), on_zenoh)
    else:
        if args.camera_router:
            sys.exit("--camera-router needs the zenoh transport")
        state.notes.append(
            "Transport is LCM: topics have no domain, so cross-run isolation is not available."
        )
        bus = LCMPubSubBase()
        bus.start()
        bus.subscribe_all(on_lcm)
    agent_transport = make_transport("/agent")
    idle_transport = make_transport("/agent_idle")
    agent_transport.subscribe(on_agent)
    idle_transport.subscribe(on_idle)

    follower = LogFollower(args.native_log) if args.native_log else None
    if args.log:
        args.log.parent.mkdir(parents=True, exist_ok=True)
    log_file = args.log.open("a") if args.log else None

    def interrupt(*_: Any) -> None:
        # Once: a second signal (uv forwards one too) must not break the cleanup below.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        raise KeyboardInterrupt

    # An exception, not an Event.set(): that can deadlock on its own lock in a handler.
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)

    def poll_loop() -> None:
        # Own thread: a slow or dead MCP server must not freeze the display.
        while True:
            started = time.monotonic()
            text = poll_navigation_status(args.mcp_url)
            with lock:
                observe_navigation_status(state, text, time.monotonic(), started)
            time.sleep(max(0.0, started + args.mcp_period - time.monotonic()))

    if args.mcp_url:
        threading.Thread(target=poll_loop, daemon=True).start()

    previous: list[str] = []
    next_tick = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            with lock:
                for line in follower.read_lines() if follower else []:
                    observe_native_row(state, line, now)
                now = time.monotonic()
                out = render(state, budgets, now)
                current = alerts(state, budgets, now)
                snap = snapshot(state, budgets, now) if log_file else None
            bell = "\a" if _alert_keys(current) - _alert_keys(previous) else ""
            print("\033[2J\033[H" + out + bell, flush=True)
            previous = current
            if log_file is not None:
                log_file.write(json.dumps(snap) + "\n")
                log_file.flush()
            next_tick = max(next_tick + 1.0, time.monotonic())
            time.sleep(max(0.0, next_tick - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        agent_transport.stop()
        idle_transport.stop()
        bus.stop()
        if camera_bus is not None:
            camera_bus.stop()
        if log_file is not None:
            log_file.close()


if __name__ == "__main__":
    main()
