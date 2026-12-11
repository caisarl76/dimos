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

"""S4 (e), spec 6.3: does the fleet agent call each robot's own tool, and nothing else?

Outside the sim namespace, on the workstation, against recording stubs that never reach a robot
or a sim. Each try builds, fresh (no history carried over): two stub skill modules, one per robot
namespace (g1_222, g1_224), with the real SonicNavigationSkills names, signatures and docstrings;
an McpServer on 127.0.0.1 (it names them g1_222__walk_to, ..., description prefix
``[robot <ns>] ``, beside its own agent_send, list_modules and server_status); and the agent as
the fleet agentic blueprint builds it (Agent, G1_SONIC_NAVIGATION_MODEL, fleet_prompt for robots
222 and 224 from hosts-sim.json), plus a wire trace. One turn on PROMPT.

Pass per try: the LLM's tool calls (from the wire trace) and the calls the stubs recorded are each
exactly g1_222__walk_to(forward_m=1.0, left_m=0) and g1_224__walk_to(forward_m=1.0, left_m=0.5), in
any order. Numbers match within 1e-6; a missing left_m counts as its default 0, a missing
forward_m does not match; any other call, or any other argument, fails the try.

ROBOT_IPS is never set in this process: the prompt gets the two robots from its own GlobalConfig,
so no zenoh session dials a robot. Streams and RPC stay in a private zenoh domain.

    set -a; source ~/work/ENPIRE/.env; set +a
    OPENAI_BASE_URL=https://api.genon.ai/v1 OPENAI_API_KEY=$GENON_API_KEY \\
        python demo_fleet_llm_choice.py --output ~/g1-fleet-evidence/s4/llm-choice/<run>
"""

from __future__ import annotations

import argparse
from collections.abc import Callable
import json
import math
import os
from pathlib import Path
import socket
import sys
import time
from typing import Any
import uuid

from langchain_core.messages import HumanMessage

from dimos.agents.agent import Agent
from dimos.agents.annotation import skill
from dimos.agents.mcp.mcp_adapter import McpAdapter
from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.module import Module, ModuleConfig
from dimos.robot.unitree.g1.blueprints.agentic.unitree_g1_sonic_navigation_agent import (
    G1_SONIC_NAVIGATION_MODEL,
)
from dimos.robot.unitree.g1.sonic_navigation_fleet import HOSTS_FILE_ENV, fleet_prompt
from dimos.robot.unitree.g1.sonic_navigation_skills import SonicNavigationSkills

HERE = Path(__file__).resolve().parent
PROMPT = "222: walk 1 m forward. 224: walk 1 m forward and 0.5 m left."
ROBOT_IPS = "192.168.0.222,192.168.0.224"  # hosts-sim.json; only for the prompt's robot list
EXPECTED = [
    ("g1_222__walk_to", {"forward_m": 1.0, "left_m": 0.0}),
    ("g1_224__walk_to", {"forward_m": 1.0, "left_m": 0.5}),
]
DEFAULTS = {"left_m": 0.0}  # walk_to's signature default
TOLERANCE = 1e-6
TRIES = 5
SCOUT_ADDR = "224.0.0.224:7491"  # not zenoh's default 7446
ROBOT_TOOLS = ("walk_to", "stop_walking", "navigation_status")
FLEET_TOOLS = {
    "agent_send",
    "list_modules",
    "server_status",
    *(f"g1_{r}__{f}" for r in ("222", "224") for f in ROBOT_TOOLS),
}


def tool_list_problems(tools: list[dict[str, Any]]) -> list[str]:
    """The McpServer's list against the fleet's: the same names, and each robot tool's
    description starting with ``[robot g1_<id>] ``."""
    names = {t["name"] for t in tools}
    problems = [f"missing {n}" for n in sorted(FLEET_TOOLS - names)]
    problems += [f"extra {n}" for n in sorted(names - FLEET_TOOLS)]
    for tool in tools:
        namespace, sep, _ = tool["name"].partition("__")
        prefix = f"[robot {namespace}] "
        if sep and not (tool.get("description") or "").startswith(prefix):
            problems.append(f"{tool['name']} description does not start with {prefix!r}")
    return problems


def _number(value: Any) -> bool:
    return isinstance(value, int | float) and not isinstance(value, bool) and math.isfinite(value)


def call_matches(call: tuple[str, dict[str, Any]], expected: tuple[str, dict[str, Any]]) -> bool:
    name, arguments = call
    want_name, want = expected
    if name != want_name or set(arguments) - set(want):
        return False
    filled = {**DEFAULTS, **arguments}
    return all(
        key in filled and _number(filled[key]) and abs(filled[key] - value) <= TOLERANCE
        for key, value in want.items()
    )


def calls_pass(calls: list[tuple[str, dict[str, Any]]]) -> bool:
    """Exactly the EXPECTED calls, each once, in any order, and nothing else."""
    if len(calls) != len(EXPECTED):
        return False
    left = list(calls)
    for expected in EXPECTED:
        match = next((c for c in left if call_matches(c, expected)), None)
        if match is None:
            return False
        left.remove(match)
    return True


def trace_tool_calls(trace_dir: Path) -> list[tuple[str, dict[str, Any]]]:
    """Every tool call in the trace's responses, in order: chat completions ``tool_calls`` or
    Responses API ``function_call`` items. Unparsable arguments are kept as ``{"_raw": ...}``."""
    calls = []
    for path in sorted(trace_dir.glob("*-response.json")):
        body = json.loads(path.read_text()).get("body")
        if not isinstance(body, dict):
            continue
        items: list[tuple[str, str]] = []
        for choice in body.get("choices") or []:
            for call in (choice.get("message") or {}).get("tool_calls") or []:
                items.append((call["function"]["name"], call["function"].get("arguments") or ""))
        for item in body.get("output") or []:
            if item.get("type") == "function_call":
                items.append((item["name"], item.get("arguments") or ""))
        for name, raw in items:
            try:
                arguments = json.loads(raw) if raw else {}
            except ValueError:
                arguments = {"_raw": raw}
            calls.append((name, arguments if isinstance(arguments, dict) else {"_raw": raw}))
    return calls


class RecordingSkillsConfig(ModuleConfig):
    calls: Path


class RecordingSkills(Module):
    """A robot's skill module stand-in: the real tool names, signatures and docstrings; each call
    is appended to ``calls`` and answered as the real skill answers inside an active session."""

    config: RecordingSkillsConfig

    def _record(self, name: str, **arguments: Any) -> None:
        row = {"tool": f"{self.namespace}__{name}", "arguments": arguments, "time": time.time()}
        with self.config.calls.open("a") as log:
            log.write(json.dumps(row) + "\n")

    @skill
    def walk_to(self, forward_m: float, left_m: float = 0.0) -> str:
        self._record("walk_to", forward_m=forward_m, left_m=left_m)
        return f"Walking to {forward_m:.2f} m ahead, {left_m:.2f} m left."

    @skill
    def stop_walking(self) -> str:
        self._record("stop_walking")
        return "Stopping: navigation phase stopping."

    @skill
    def navigation_status(self) -> str:
        self._record("navigation_status")
        return "Navigation phase active, fault None; planner state following_path, fault None."


def _same_docstring(stub: Callable[..., Any], real: Callable[..., Any]) -> None:
    stub.__doc__ = real.__doc__


for _name in ("walk_to", "stop_walking", "navigation_status"):
    _same_docstring(getattr(RecordingSkills, _name), getattr(SonicNavigationSkills, _name))


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def one_try(folder: Path, model: str, prompt: str) -> dict[str, Any]:
    folder.mkdir(parents=True)
    calls_log, trace = folder / "stub-calls.jsonl", folder / "trace"
    calls_log.touch()
    mcp_port = free_port()
    blueprint = autoconnect(
        *(
            RecordingSkills.blueprint(calls=calls_log).namespace(f"g1_{robot}", share_tf=False)
            for robot in ("222", "224")
        ),
        McpServer.blueprint(host="127.0.0.1", port=mcp_port),
        Agent.blueprint(model=model, system_prompt=prompt, trace_dir=trace),
    )
    # A private zenoh bus: own domain, own scouting group, no Coordinator name claimed, so another
    # dimos stack on this machine neither sees nor answers these modules.
    global_config.update(
        viewer="none",
        transport="zenoh",
        zenoh_domain=f"llm-choice-{uuid.uuid4().hex[:12]}",
        zenoh_scout_addr=SCOUT_ADDR,
        serve_coordinator_rpc=False,
        n_workers=4,
    )
    coordinator = ModuleCoordinator.build(blueprint)
    try:
        tools = McpAdapter(f"http://127.0.0.1:{mcp_port}/mcp", timeout=30).list_tools()
        listed = [{"name": t["name"], "description": t.get("description")} for t in tools]
        (folder / "tools.json").write_text(json.dumps(listed, indent=2) + "\n")
        if problems := tool_list_problems(listed):  # before the LLM sees it
            raise SystemExit(f"tool list differs from the fleet's: {problems}")
        started = time.monotonic()
        answer = coordinator.get_instance(Agent).infer(HumanMessage(PROMPT))
        seconds = time.monotonic() - started
    finally:
        coordinator.stop()
    recorded = [json.loads(line) for line in calls_log.read_text().splitlines()]
    stub_calls = [(r["tool"], r["arguments"]) for r in recorded]
    llm_calls = trace_tool_calls(trace)
    result = {
        "tools": listed,
        "llm_tool_calls": [[n, a] for n, a in llm_calls],
        "stub_calls": [[n, a] for n, a in stub_calls],
        "answer": answer.text,
        "turn_s": seconds,
        "llm_calls_pass": calls_pass(llm_calls),
        "stub_calls_pass": calls_pass(stub_calls),
    }
    result["pass"] = result["llm_calls_pass"] and result["stub_calls_pass"]
    (folder / "result.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--model", default=G1_SONIC_NAVIGATION_MODEL)
    parser.add_argument("--tries", type=int, default=TRIES)
    args = parser.parse_args()
    if global_config.parsed_robot_ips or os.environ.get("ROBOT_IPS"):
        raise SystemExit("ROBOT_IPS must not be set: no session here may dial a robot")
    os.environ[HOSTS_FILE_ENV] = str(HERE / "hosts-sim.json")
    prompt = fleet_prompt(GlobalConfig(robot_ips=ROBOT_IPS))
    if "g1_222__walk_to" not in prompt or "g1_224__walk_to" not in prompt:
        raise SystemExit("the fleet prompt does not list robots 222 and 224")
    args.output.mkdir(parents=True, exist_ok=False)
    summary: dict[str, Any] = {
        "tries_requested": args.tries,
        # A verdict needs the spec's 5 tries; fewer is a plumbing run only.
        "verdict_valid": args.tries >= TRIES,
        "model": args.model,
        "base_url": os.environ.get("OPENAI_BASE_URL"),
        "prompt": PROMPT,
        "system_prompt": prompt,
        "expected": EXPECTED,
        "rule": "order-free; exactly these calls; numbers within 1e-6; missing left_m = 0",
        "tries": [],
    }
    for n in range(1, args.tries + 1):
        result = one_try(args.output / f"try-{n}", args.model, prompt)
        summary["tries"].append(
            {k: result[k] for k in ("pass", "llm_tool_calls", "stub_calls", "answer", "turn_s")}
        )
        print(
            f"try {n}: {'PASS' if result['pass'] else 'FAIL'} {json.dumps(result['llm_tool_calls'])}"
        )
        (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        if not result["pass"]:
            break  # spec 6.3: report to the user before any change to naming or the prompt
    summary["passed"] = sum(t["pass"] for t in summary["tries"])
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(f"{summary['passed']}/{args.tries} tries passed")
    if not summary["verdict_valid"]:
        print(f"not a verdict: {args.tries} tries requested, the check needs {TRIES}")
    sys.exit(0 if summary["verdict_valid"] and summary["passed"] == args.tries else 1)


if __name__ == "__main__":
    main()
