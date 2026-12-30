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

"""The fleet harness's pure logic: reference packets (idle, walking), readiness rows, DDS
writer attribution, CPU lists, the sim-only TF block, and the LLM check's call matching."""

import importlib.util
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))

import demo_fleet_llm_choice as llm_choice
import demo_navigation_fleet as fleet_module
from demo_navigation_fleet import (
    cpu_list,
    dds_attribution,
    dds_verdict,
    decode_reference,
    idle_rows,
    pinned,
    readiness_view,
    walking_through,
)

from dimos.robot.unitree.g1.sonic_navigation import (
    PlannerIntent,
    encode_navigation_control,
    encode_planner,
)
from dimos.robot.unitree.g1.sonic_reference import encode_command


def heading(yaw: float) -> tuple[float, float, float]:
    return (math.cos(yaw), math.sin(yaw), 0.0)


def planner(mode: int, facing_yaw: float, speed: float = 0.0) -> dict:
    movement = heading(0.0) if mode else (0.0, 0.0, 0.0)
    row = decode_reference(
        encode_planner(
            PlannerIntent(mode, movement, heading(facing_yaw), speed), sequence=1, deadline=1.0
        )
    )
    assert row is not None
    return row


def test_packets_decode_to_their_fields() -> None:
    walk = planner(1, 0.1, 0.2)
    assert walk["mode"] == 1 and math.isclose(walk["speed"], 0.2, rel_tol=1e-6)
    assert math.isclose(math.atan2(walk["facing"][1], walk["facing"][0]), 0.1, rel_tol=1e-6)
    end = decode_reference(encode_navigation_control("end", sequence=2, deadline=1.0))
    assert end == {"topic": "command", "action": "end"}
    # The operator's mode-only start command carries no navigation action.
    assert decode_reference(encode_command(start=True, stop=False, planner=True)) is None


def test_idle_is_silence_or_idle_packets_holding_one_heading() -> None:
    assert idle_rows([])["idle"]
    assert idle_rows([planner(0, 0.5), planner(0, 0.51)])["idle"]
    assert not idle_rows([planner(0, 0.5), planner(1, 0.5, 0.1)])["idle"]
    # A turn in place: mode 0, zero speed, the facing moving.
    turn = idle_rows([planner(0, 0.5), planner(0, 0.6)])
    assert not turn["idle"] and turn["walk_packets"] == 0
    assert math.isclose(turn["facing_spread_rad"], 0.1, rel_tol=1e-3)
    # Across +-pi the spread is the short way round.
    assert idle_rows([planner(0, math.pi - 0.005), planner(0, -math.pi + 0.005)])["idle"]


def test_latch_evidence_keeps_the_idle_result(monkeypatch: pytest.MonkeyPatch) -> None:
    """(e) evidence: after_stop_until_new_begin is the idle check, not the later settle."""
    idle = {
        "end_command_after_event_s": 0.95,
        "planner_packets": 0,
        "walk_packets": 0,
        "idle": True,
    }
    settle = {"settled": True, "settle_s": 0.5}
    fleet = object.__new__(fleet_module.Fleet)
    fleet.results = {"cases": []}
    fleet.ns = "g1_222"
    fleet.root = SimpleNamespace(pid=2**31 - 1)  # no such process, even if os.kill ran
    fleet.beats = []
    fleet.execution = SimpleNamespace(
        set_navigation_goal=Mock(
            side_effect=ValueError("goal belongs to an inactive navigation request")
        )
    )
    stubs = {
        "walk_until_moving": lambda name: {"reply": "Walking to 2.00 m ahead"},
        "nav": lambda: {"request_id": "old"},
        "walks": lambda start, end=math.inf: [start + 0.1] if start < 0 else [],
        "pump": lambda seconds: None,
        "first_fault_since": lambda mark: (1.0, "root heartbeat expired"),
        "wait": lambda condition, timeout, name: 0.0,
        "pelvis": lambda: (0.0, 0.0, 0.0),
        "tool": lambda name, **arguments: "Not walking: no active navigation session",
        "moving": lambda: False,
        "recover": lambda name: settle,
        "after_stop": lambda event, end: idle,
        "begin": lambda name: None,
        "walk": lambda forward: ("Walking to 1.00 m ahead", (1.0, 0.0), (0.0, 0.0, 0.0)),
        "walked": lambda start: 0.4,
        "operator_end": lambda name: settle,
    }
    for name, stub in stubs.items():
        setattr(fleet, name, stub)
    monkeypatch.setattr(fleet_module.os, "kill", lambda pid, sig: None)
    clock = iter(range(-10, 1000))
    monkeypatch.setattr(fleet_module.time, "monotonic", lambda: float(next(clock)))

    fleet.case_latch_same_run()

    (case,) = fleet.results["cases"]
    assert case["evidence"]["after_stop_until_new_begin"] == idle
    assert case["evidence"]["settled_after_new_request"] == settle


def at(row: dict, t: float) -> dict:
    return {**row, "monotonic": t}


def test_walking_through_needs_mode_1_without_gaps() -> None:
    walk, idle = planner(1, 0.0, 0.2), planner(0, 0.0)
    steady = [at(walk, 10.0 + 0.02 * i) for i in range(151)]  # 10.0 .. 13.0
    assert walking_through(steady, 10.0, 13.0)["walking"]
    # A hole longer than WALKING_GAP_S, or no walk at the window's end, is not walking.
    holed = [r for r in steady if not 11.0 < r["monotonic"] < 11.3]
    assert not walking_through(holed, 10.0, 13.0)["walking"]
    assert not walking_through(steady, 10.0, 13.5)["walking"]
    # One idle packet inside the window: the robot did not keep walking.
    mixed = [*steady, at(idle, 12.0)]
    result = walking_through(mixed, 10.0, 13.0)
    assert not result["walking"] and result["other_planner_packets"] == 1
    assert not walking_through([], 10.0, 13.0)["walking"]


def readiness_row(ready: bool, **valid: bool) -> dict:
    inputs = {name: [0.05, 0.0, valid.get(name, True)] for name in fleet_module.INPUT_BUDGETS}
    return {"monotonic": 1.0, "ready": ready, "fault": None, "inputs": inputs}


def test_readiness_view_separates_base_tf_from_the_other_inputs() -> None:
    blocked = readiness_view(readiness_row(False, base_tf=False))
    assert not blocked["blocked_valid"] and blocked["others_valid"] and not blocked["ready"]
    both = readiness_view(readiness_row(False, base_tf=False, global_map=False))
    assert not both["others_valid"] and both["invalid_others"] == ["global_map"]
    assert readiness_view(readiness_row(True))["blocked_valid"]
    missing = readiness_row(False)
    del missing["inputs"]["base_tf"]
    assert not readiness_view(missing)["blocked_valid"]


def snapshot(counts: dict, writers: dict, participants: dict) -> dict:
    return {"counts": counts, "writers": writers, "participants": participants}


def test_dds_attribution_maps_writers_to_pairs_by_process() -> None:
    snap = snapshot(
        counts={"rt/lowcmd": {"11": 5, "12": 2}, "rt/lowstate": {"13": 7, "14": 1, "15": 4}},
        writers={
            "11": {"topic": "rt/lowcmd", "participant": "p-ctl"},
            "12": {"topic": "rt/lowcmd", "participant": "p-other"},
            "13": {"topic": "rt/lowstate", "participant": "p-sim"},
            "14": {"topic": "rt/lowstate", "participant": "p-nopid"},
        },
        participants={"p-ctl": 100, "p-other": 300, "p-sim": 101, "p-nopid": None},
    )
    counts = dds_attribution(snap, {100: "222", 101: "222", 200: "224"})
    # 300: a process of no pair; 14: no pid; 15: a writer not yet identified.
    assert counts == {
        "rt/lowcmd": {"222": 5, "other": 2},
        "rt/lowstate": {"222": 7, "unknown": 5},
    }


def test_dds_verdict_needs_own_samples_and_no_foreign_ones() -> None:
    own = {"rt/lowcmd": {"222": 9}, "rt/lowstate": {"222": 9}}
    other = {"rt/lowcmd": {"224": 9}, "rt/lowstate": {"224": 9}}
    assert dds_verdict({"222": own, "224": other}, {"222": own, "224": other})["pass"]
    # A recorder that never connected cannot pass.
    empty = {"rt/lowcmd": {}, "rt/lowstate": {}}
    assert not dds_verdict({"222": own, "224": empty}, {"222": own, "224": empty})["pass"]
    # Its own pair seen before, but nothing during the walk: not shown to be listening.
    assert not dds_verdict({"222": own, "224": other}, {"222": own, "224": empty})["pass"]
    # One sample from 222's writers on 224's domain, or from an unknown writer, fails.
    for intruder in ("222", "unknown", "other"):
        leak = {"rt/lowcmd": {"224": 9, intruder: 1}, "rt/lowstate": {"224": 9}}
        verdict = dds_verdict({"222": own, "224": leak}, {"222": own, "224": other})
        assert not verdict["pass"]
        assert verdict["recorders"]["224"]["foreign"]["rt/lowcmd"] == {intruder: 1}


def test_cpu_lists_and_pinning() -> None:
    assert cpu_list("88-95,184-191") == [*range(88, 96), *range(184, 192)]
    assert len(cpu_list("80-87,176-183")) == 16
    assert cpu_list("3") == [3]
    assert not set(cpu_list("88-95,184-191")) & set(cpu_list("80-87,176-183"))
    assert pinned(["a"], None) == ["a"]
    assert pinned(["a", "b"], "1-2") == ["taskset", "-c", "1-2", "a", "b"]


def test_tf_block_drops_only_the_flagged_namespace(tmp_path: Path) -> None:
    spec = importlib.util.spec_from_file_location(
        "fleet_site", HERE / "fleet-site/sitecustomize.py"
    )
    assert spec is not None and spec.loader is not None
    site = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(site)  # no SONIC_* variables here: installs no hook

    class Out:
        def __init__(self) -> None:
            self.sent: list = []

        def publish(self, message: object) -> None:
            self.sent.append(message)

    class Receiver:
        def __init__(self, namespace: str) -> None:
            self.namespace, self.tf, self.odometry = namespace, Out(), Out()

        def observe_lio_odometry(self, msg: object) -> None:
            self.odometry.publish(msg)
            self.tf.publish(msg)

    site.block_tf(SimpleNamespace(SonicNavigationSensorReceiver=Receiver), tmp_path)
    a, b = Receiver("g1_222"), Receiver("g1_224")
    (tmp_path / "g1_224").touch()
    for receiver in (a, b):
        receiver.observe_lio_odometry(1)
    assert (a.tf.sent, b.tf.sent) == ([1], [])
    assert b.odometry.sent == [1]  # its other output keeps flowing
    (tmp_path / "g1_224").unlink()
    b.observe_lio_odometry(2)
    assert b.tf.sent == [2]


WALK_222 = ("g1_222__walk_to", {"forward_m": 1.0, "left_m": 0})
WALK_224 = ("g1_224__walk_to", {"forward_m": 0, "left_m": 0.5})


def test_llm_choice_needs_exactly_the_two_calls() -> None:
    passes = llm_choice.calls_pass
    assert passes([WALK_222, WALK_224]) and passes([WALK_224, WALK_222])
    assert passes([("g1_222__walk_to", {"forward_m": 1}), WALK_224])  # left_m defaults to 0
    assert passes([("g1_222__walk_to", {"forward_m": 1.0000005, "left_m": 0}), WALK_224])
    assert not passes([("g1_222__walk_to", {"forward_m": 1.00001, "left_m": 0}), WALK_224])
    assert not passes([("g1_224__walk_to", {"left_m": 0.5}), WALK_222])  # forward_m has no default
    assert not passes([WALK_222, ("g1_224__walk_to", {"forward_m": 0.0})])  # 224's left dropped
    # Each robot's arguments on the other robot's tool.
    assert not passes([("g1_222__walk_to", WALK_224[1]), ("g1_224__walk_to", WALK_222[1])])
    assert not passes([WALK_222])
    assert not passes([WALK_222, WALK_224, ("g1_222__navigation_status", {})])
    assert not passes([WALK_222, WALK_222])
    assert not passes([("g1_224__walk_to", {"forward_m": 1.0, "left_m": 0}), WALK_224])
    assert not passes([("walk_to", {"forward_m": 1.0}), WALK_224])  # an unqualified name
    assert not passes([("g1_222__walk_to", {"forward_m": True, "left_m": 0}), WALK_224])
    assert not passes([("g1_222__walk_to", {**WALK_222[1], "speed": 1}), WALK_224])


def test_llm_choice_reads_tool_calls_from_the_wire_trace(tmp_path: Path) -> None:
    chat = {
        "choices": [
            {
                "message": {
                    "tool_calls": [
                        {"function": {"name": "g1_222__walk_to", "arguments": '{"forward_m": 1}'}},
                        {"function": {"name": "g1_224__walk_to", "arguments": "not json"}},
                    ]
                }
            }
        ]
    }
    responses = {"output": [{"type": "function_call", "name": "x", "arguments": "{}"}]}
    (tmp_path / "000-response.json").write_text(json.dumps({"body": chat}))
    (tmp_path / "001-response.json").write_text(json.dumps({"body": responses}))
    (tmp_path / "002-response.json").write_text(
        json.dumps({"body": {"choices": [{"message": {}}]}})
    )
    assert llm_choice.trace_tool_calls(tmp_path) == [
        ("g1_222__walk_to", {"forward_m": 1}),
        ("g1_224__walk_to", {"_raw": "not json"}),
        ("x", {}),
    ]


def test_llm_stubs_carry_the_real_skill_docstrings() -> None:
    from dimos.robot.unitree.g1.sonic_navigation_skills import SonicNavigationSkills

    for name in ("walk_to", "stop_walking", "navigation_status"):
        assert (
            getattr(llm_choice.RecordingSkills, name).__doc__
            == getattr(SonicNavigationSkills, name).__doc__
        )


def test_llm_tool_list_needs_the_fleet_names_and_robot_prefixes() -> None:
    good = [
        {"name": n, "description": (f"[robot {n.partition('__')[0]}] x" if "__" in n else "x")}
        for n in sorted(llm_choice.FLEET_TOOLS)
    ]
    assert llm_choice.tool_list_problems(good) == []
    unprefixed = [{**t, "description": "x"} if t["name"] == "g1_224__walk_to" else t for t in good]
    assert llm_choice.tool_list_problems(unprefixed) == [
        "g1_224__walk_to description does not start with '[robot g1_224] '"
    ]
    swapped = [
        {**t, "description": "[robot g1_222] x"} if t["name"] == "g1_224__walk_to" else t
        for t in good
    ]
    assert llm_choice.tool_list_problems(swapped)
    assert llm_choice.tool_list_problems([*good, {"name": "walk_to", "description": ""}]) == [
        "extra walk_to"
    ]


def s4_pair(monkeypatch: pytest.MonkeyPatch) -> tuple:
    """Two stubbed robots in one group, recording which robot each step acts on."""
    log: list = []
    results: dict = {"cases": [], "load": {}}
    fleets = []
    for robot in ("222", "224"):
        f = object.__new__(fleet_module.Fleet)
        f.id, f.ns, f.results = robot, f"g1_{robot}", results
        f.proof = SimpleNamespace(latest={"pelvis": [0.0, 0.0, 0.8]})
        f.sim = SimpleNamespace(stop=lambda r=robot: log.append(("sim_stop", r)))

        def tool(name: str, r: str = robot, **arguments: object) -> str:
            log.append(("tool", r, name, arguments))
            return {"walk_to": "Walking", "stop_walking": "Stopping"}.get(name, "status")

        stubs = {
            "tool": tool,
            "begin": lambda name, r=robot: log.append(("begin", r)),
            "walk": lambda forward, left=0.0, r=robot: (
                log.append(("walk", r, forward, left)) or ("Walking", (forward, left), (0, 0, 0))
            ),
            "walked": lambda start: 1.0,
            "moving": lambda: True,
            "pump": lambda seconds: None,
            "wait": lambda condition, timeout, name: 0.0,
            "recover": lambda name: {"settled": True},
            "operator_end": lambda name: {"settled": True},
            "latched_since": lambda mark: False,
            "cpu_groups": lambda: {},
            "cpu_read": lambda groups: {},
            "stop_check": lambda event, r=robot: {"robot": r, "pass": True},
            "keeps_walking": lambda event, pelvis, r=robot: {"robot": r, "pass": True},
            "first_fault_since": lambda mark: (None, None),
        }
        for name, stub in stubs.items():
            setattr(f, name, stub)
        fleets.append(f)
    for f in fleets:
        f.group = fleets
    monkeypatch.setattr(fleet_module, "GOAL_TOLERANCE_M", 10.0)  # "arrived" at once
    return fleets, log, results


def test_s4_cases_act_on_the_right_robot(monkeypatch: pytest.MonkeyPatch) -> None:
    (lead, other), log, results = s4_pair(monkeypatch)
    lead.case_two_goals()
    lead.case_stop_one()
    lead.case_sim_one_down()
    two, stop, down = results["cases"]
    assert [c["pass"] for c in results["cases"]] == [True, True, True]
    walks = [e for e in log if e[0] == "walk"]
    assert walks[:2] == [("walk", "222", 1.0, 0.0), ("walk", "224", 0.0, 0.5)]
    assert two["evidence"]["robots"]["224"]["call"] == [
        "g1_224__walk_to",
        {"forward_m": 0.0, "left_m": 0.5},
    ]
    # (c): the stop goes to 222's own tool; 222 is judged stopped, 224 kept walking.
    assert [e for e in log if e[:3] == ("tool", "222", "stop_walking")]
    assert not [e for e in log if e[:3] == ("tool", "224", "stop_walking")]
    assert stop["evidence"]["stopped"] == {"222": {"robot": "222", "pass": True}}
    assert stop["evidence"]["kept_walking"] == {"224": {"robot": "224", "pass": True}}
    # (d): 224's sim is the one stopped; 222 kept walking, 224 judged stopped.
    assert [e for e in log if e[0] == "sim_stop"] == [("sim_stop", "224")]
    assert down["evidence"]["kept_walking"] == {"222": {"robot": "222", "pass": True}}
    assert down["evidence"]["stopped"] == {"224": {"robot": "224", "pass": True}}

    # The extra diagonal case: 224 gets (1.0, 0.5); reported apart, never in the verdict cases.
    lead.case_two_goals_diagonal()
    assert len(results["cases"]) == 3
    (extra,) = results["extra_cases"]
    assert extra["name"] == "two_goals_diagonal" and extra["pass"]
    assert [e for e in log if e[0] == "walk"][-2:] == [
        ("walk", "222", 1.0, 0.0),
        ("walk", "224", 1.0, 0.5),
    ]


def test_s4_not_both_walking_is_a_failing_case_not_an_abort(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    (lead, other), log, results = s4_pair(monkeypatch)

    def timeout(condition: object, limit: float, name: str) -> float:
        raise TimeoutError(name)

    lead.wait = timeout
    other.moving = lambda: False
    lead.case_sim_one_down()
    (case,) = results["cases"]
    assert case["name"] == "sim_one_down" and not case["pass"]
    assert case["evidence"]["robots"]["224"]["moving"] is False
    assert not [e for e in log if e[0] == "sim_stop"]


def test_stall_summary_finds_rpc_errors_and_gaps() -> None:
    samples = [{"monotonic": 10.0 + 0.05 * i} for i in range(100)]  # 10.0 .. 14.95
    inputs = [{"monotonic": 10.0 + 0.02 * i} for i in range(250)]
    calm = fleet_module.stall_summary(samples, inputs, 10.0, 14.95)
    assert not calm["stalled"] and calm["rpc_errors"] == 0
    hole = [r for r in inputs if not 13.2 < r["monotonic"] < 13.9]
    stalled = fleet_module.stall_summary(
        [*samples, {"monotonic": 13.3, "error": "TimeoutError"}], hole, 10.0, 14.95
    )
    assert stalled["stalled"] and stalled["rpc_errors"] == 1
    assert math.isclose(stalled["first_rpc_error_s"], 3.3)
    assert stalled["max_input_gap_s"] > 0.6
    assert math.isclose(stalled["max_input_gap_from_s"], 3.2, abs_tol=0.03)
    # Nothing at all in the window is one gap over the whole window.
    assert fleet_module.stall_summary([], [], 0.0, 2.0)["max_input_gap_s"] == 2.0


def load_fleet_site(monkeypatch: pytest.MonkeyPatch, **env: str) -> object:
    """fleet-site/sitecustomize.py as a module, with only the given SONIC_* variables set."""
    for name in (
        "SONIC_TWO_HOST_OUTPUT",
        "SONIC_FLEET_PIDS",
        "SONIC_FLEET_TF_BLOCK",
        "SONIC_FLEET_COSTMAP_BLOCK",
    ):
        monkeypatch.delenv(name, raising=False)
    for name, value in env.items():
        monkeypatch.setenv(name, value)
    monkeypatch.setattr(sys, "meta_path", list(sys.meta_path))  # hooks vanish after the test
    spec = importlib.util.spec_from_file_location(
        "fleet_site", HERE / "fleet-site/sitecustomize.py"
    )
    assert spec is not None and spec.loader is not None
    site = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(site)
    return site


def test_costmap_switch_is_installed_only_in_the_sim_harness(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    before = len(sys.meta_path)
    load_fleet_site(monkeypatch)
    assert len(sys.meta_path) == before  # no SONIC_* variable: no hook at all
    load_fleet_site(monkeypatch, SONIC_FLEET_COSTMAP_BLOCK=str(tmp_path))
    hooks = [f for f in sys.meta_path if getattr(f, "name", None) == "dimos.mapping.costmapper"]
    assert len(hooks) == 1


def test_costmap_switch_drops_only_the_flagged_namespace(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    site = load_fleet_site(monkeypatch)

    class Out:
        def __init__(self) -> None:
            self.sent: list = []

        def publish(self, message: object) -> None:
            self.sent.append(message)

    class CostMapper:
        def __init__(self, **kwargs: object) -> None:
            self.namespace = str(kwargs["namespace"])
            self.global_costmap = Out()

    site.block_costmap(SimpleNamespace(CostMapper=CostMapper), tmp_path)
    a, b = CostMapper(namespace="g1_222"), CostMapper(namespace="g1_224")
    one, two = SimpleNamespace(ts=1.0), SimpleNamespace(ts=2.0)
    (tmp_path / "g1_222").touch()
    for mapper in (a, b):
        mapper.global_costmap.publish(one)
    assert (a.global_costmap.sent, b.global_costmap.sent) == ([], [one])
    # The dropped output is counted: the worker keeps consuming its input.
    dropped = json.loads((tmp_path / "g1_222.dropped").read_text())
    assert dropped["dropped"] == 1 and dropped["stamp"] == 1.0
    (tmp_path / "g1_222").unlink()
    a.global_costmap.publish(two)
    assert a.global_costmap.sent == [two]


def test_truth_stand_in_pauses_no_zenoh_session() -> None:
    """Only the root latch (S3 (e)), the S3 (h) two-host path (its own private router) and the
    fault-injection diagnostic may SIGSTOP; the fleet truth stand-in must not (S4 Finding 2)."""
    source = (HERE / "demo_navigation_fleet.py").read_text()
    calls = [line.strip() for line in source.splitlines() if "signal.SIGSTOP)" in line]
    assert calls == [
        "os.kill(self.root.pid, signal.SIGSTOP)",
        "os.kill(pid, signal.SIGSTOP)",
        "os.kill(cost[0], signal.SIGSTOP)",
    ]
    fault = source[source.index("def run_diag_fault") : source.index("def run(self)")]
    assert "os.kill(cost[0], signal.SIGSTOP)" in fault
    truth = source[source.index("def truth_setup") : source.index("def resume_paused")]
    assert "SIGSTOP)" not in truth and "signal.SIGTERM" in truth
