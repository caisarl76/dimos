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

"""The fleet dance robot list, blueprint and validators (fleet motion design 6.13; plan Task 6B).
Graph-level only: no Host, no deploy (the hosted runs are in test_fleet_motion_hosts.py)."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest

from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import Blueprint, autoconnect
from dimos.core.coordination.module_coordinator import resolve_module_refs, run_validators
from dimos.core.global_config import GlobalConfig
from dimos.robot.all_blueprints import all_blueprints
from dimos.robot.unitree.g1.sonic_dance_fleet import (
    LOCAL_CONTROL_PORT,
    dance_fleet_parts,
    dance_robots,
    validate_dance_fleet,
    validate_dance_fleet_placement,
)
from dimos.robot.unitree.g1.sonic_motion_player import SonicMotionExecutor, SonicMotionPlayer
from dimos.robot.unitree.g1.sonic_navigation_fleet import HOSTS_FILE_ENV

HOSTS = {
    "222": {"ip": "10.0.0.222", "kit_dir": "/kits/222"},
    "224": {"ip": "10.0.0.224", "reference_port": 15556, "local_control_port": 17791},
}


@pytest.fixture
def hosts(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    path = tmp_path / "hosts.json"
    path.write_text(json.dumps(HOSTS))
    monkeypatch.setenv(HOSTS_FILE_ENV, str(path))
    return path


def _fleet(ips: str) -> Blueprint:
    return (
        autoconnect(
            dance_fleet_parts(GlobalConfig(robot_ips=ips)), McpServer.blueprint(host="127.0.0.1")
        )
        .placement_validators(validate_dance_fleet_placement)
        .validators(validate_dance_fleet)
        .solidify()
    )


def _kwargs(bp: Blueprint) -> dict[str, dict[str, Any]]:
    return {atom.name: dict(atom.kwargs) for atom in bp.active_blueprints}


def _placement(bp: Blueprint, **moved: str) -> dict[str, str]:
    """Each executor on its robot's Host, everything else on the workstation, then `moved`."""
    placement = {}
    for atom in bp.active_blueprints:
        robot = atom.name.split("/", 1)[0]
        on_robot = atom.module is SonicMotionExecutor
        placement[atom.name] = f"g1-{robot[3:]}" if on_robot else "workstation"
    return {**placement, **moved}


def test_robot_list(hosts: Path) -> None:
    robots = dance_robots(GlobalConfig(robot_ips="10.0.0.224,10.0.0.222"))
    assert [(r.id, r.host_name) for r in robots] == [("224", "g1-224"), ("222", "g1-222")]


@pytest.mark.parametrize(
    ("ips", "message"),
    [
        ("", "No robot IPs"),
        ("10.0.0.222,10.0.0.222", "lists a robot twice"),
        ("10.0.0.9", "is not in"),
    ],
)
def test_robot_list_errors(hosts: Path, ips: str, message: str) -> None:
    with pytest.raises(ValueError, match=message):
        dance_robots(GlobalConfig(robot_ips=ips))


def test_bad_robot_list_fails_at_build_not_import(hosts: Path) -> None:
    bp = _fleet("10.0.0.9")
    with pytest.raises(ValueError, match="is not in"):
        run_validators(bp, {})


def test_two_robots_graph(hosts: Path) -> None:
    bp = _fleet("10.0.0.222,10.0.0.224")
    kwargs = _kwargs(bp)
    assert set(kwargs) == {
        "g1_222/sonicmotionexecutor",
        "g1_222/sonicmotionskills",
        "g1_224/sonicmotionexecutor",
        "g1_224/sonicmotionskills",
        "mcpserver",
        "sonicmotionfleet",
    }
    assert kwargs["sonicmotionfleet"]["robot_ids"] == ["222", "224"]
    e222, e224 = kwargs["g1_222/sonicmotionexecutor"], kwargs["g1_224/sonicmotionexecutor"]
    assert e222["require_root_heartbeat"] is True and e224["require_root_heartbeat"] is True
    assert e222["kit_dir"] == "/kits/222" and e222["local_control_port"] == LOCAL_CONTROL_PORT
    assert e224["reference_port"] == 15556 and e224["local_control_port"] == 17791
    hosted = {name for p in bp.hosted_placements if not p.local for name in p.module_names}
    assert hosted == {"g1_222/sonicmotionexecutor", "g1_224/sonicmotionexecutor"}
    run_validators(bp, {}, _placement(bp))


def test_skills_reach_their_own_executor(hosts: Path) -> None:
    refs = resolve_module_refs(_fleet("10.0.0.222,10.0.0.224"))
    assert refs == {
        ("g1_222/sonicmotionskills", "_executor"): "g1_222/sonicmotionexecutor",
        ("g1_224/sonicmotionskills", "_executor"): "g1_224/sonicmotionexecutor",
        ("g1_222/sonicmotionskills", "_fleet"): "sonicmotionfleet",
        ("g1_224/sonicmotionskills", "_fleet"): "sonicmotionfleet",
        ("sonicmotionfleet", "_executor_0"): "g1_222/sonicmotionexecutor",
        ("sonicmotionfleet", "_executor_1"): "g1_224/sonicmotionexecutor",
    }


@pytest.mark.parametrize("count", [1, 2, 8])
def test_robot_count_limits(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, count: int) -> None:
    """Slots 0..n-1 are remapped in robot order; the rest stay empty (None)."""
    ids = [str(100 + i) for i in range(count)]
    path = tmp_path / "hosts.json"
    path.write_text(json.dumps({rid: {"ip": f"10.0.1.{rid}"} for rid in ids}))
    monkeypatch.setenv(HOSTS_FILE_ENV, str(path))
    refs = resolve_module_refs(_fleet(",".join(f"10.0.1.{rid}" for rid in ids)))
    slots = {
        ref: target for (consumer, ref), target in refs.items() if consumer == "sonicmotionfleet"
    }
    assert slots == {f"_executor_{i}": f"g1_{rid}/sonicmotionexecutor" for i, rid in enumerate(ids)}


def test_nine_robots_refused(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    ids = [str(100 + i) for i in range(9)]
    path = tmp_path / "hosts.json"
    path.write_text(json.dumps({rid: {"ip": f"10.0.1.{rid}"} for rid in ids}))
    monkeypatch.setenv(HOSTS_FILE_ENV, str(path))
    with pytest.raises(ValueError, match="MAX_FLEET_ROBOTS = 8"):
        run_validators(_fleet(",".join(f"10.0.1.{rid}" for rid in ids)), {})


@pytest.mark.parametrize(
    ("module", "field", "value", "message"),
    [
        ("g1_222/sonicmotionexecutor", "require_root_heartbeat", False, "must be True"),
        ("g1_224/sonicmotionexecutor", "root_heartbeat_expiry_seconds", 1.5, "at most 1.0 s"),
        ("g1_222/sonicmotionexecutor", "heartbeat_drop_flag", "/tmp/drop", "only in simulation"),
        ("g1_224/sonicmotionexecutor", "local_control_port", None, "must be set"),
    ],
)
def test_validator_names_module_and_field(
    hosts: Path, module: str, field: str, value: Any, message: str
) -> None:
    bp = _fleet("10.0.0.222,10.0.0.224")
    with pytest.raises(ValueError, match=message) as info:
        validate_dance_fleet(bp, {module: {field: value}})
    assert module in str(info.value)


@pytest.mark.parametrize(
    ("module", "field", "value", "message"),
    [
        ("sonicmotionfleet", "robot_ids", ["224", "222"], "do not match its executor slots"),
        ("sonicmotionfleet", "robot_ids", ["222"], "do not match its executor slots"),
        ("g1_222/sonicmotionskills", "robot_id", "224", "robot_id must be '222'"),
    ],
)
def test_a_stop_reaches_the_robot_it_names(
    hosts: Path, module: str, field: str, value: Any, message: str
) -> None:
    """An override that reorders robot_ids would send g1_222's stop to 224 (review R5-1)."""
    bp = _fleet("10.0.0.222,10.0.0.224")
    validate_dance_fleet(bp, {})
    with pytest.raises(ValueError, match=message):
        validate_dance_fleet(bp, {module: {field: value}})


def test_skills_wired_to_another_robots_executor_refused(hosts: Path) -> None:
    """Review R6-2: play would reach 224 while stop goes to 222."""
    bp = _fleet("10.0.0.222,10.0.0.224")
    crossed = bp.remappings(
        [("g1_222/sonicmotionskills", "_executor", "g1_224/sonicmotionexecutor")]
    )
    with pytest.raises(ValueError, match="_executor must be g1_222/sonicmotionexecutor"):
        validate_dance_fleet(crossed, {})


def test_single_robot_player_refused_in_a_fleet(hosts: Path) -> None:
    bp = autoconnect(
        _fleet("10.0.0.222"), SonicMotionPlayer.blueprint().namespace("g1_9")
    ).solidify()
    with pytest.raises(ValueError, match="single-robot SonicMotionPlayer"):
        validate_dance_fleet(bp, {})


def test_executor_outside_a_robot_namespace_refused() -> None:
    bp = autoconnect(
        SonicMotionExecutor.blueprint(require_root_heartbeat=True),
        McpServer.blueprint(host="127.0.0.1"),
    ).solidify()
    with pytest.raises(ValueError, match="outside a g1_<id> robot namespace"):
        validate_dance_fleet(bp, {})


def test_placement_executor_must_be_on_its_robot(hosts: Path) -> None:
    bp = _fleet("10.0.0.222,10.0.0.224")
    with pytest.raises(ValueError, match="g1_224/sonicmotionexecutor must run on g1-224"):
        run_validators(bp, {}, _placement(bp, **{"g1_224/sonicmotionexecutor": "g1-222"}))
    with pytest.raises(ValueError, match="must run on g1-222, not workstation"):
        run_validators(bp, {}, _placement(bp, **{"g1_222/sonicmotionexecutor": "workstation"}))


def test_placement_skill_module_on_a_robot_host_refused(hosts: Path) -> None:
    bp = _fleet("10.0.0.222,10.0.0.224")
    with pytest.raises(ValueError, match="g1_222/sonicmotionskills must not run on robot Host"):
        run_validators(bp, {}, _placement(bp, **{"g1_222/sonicmotionskills": "g1-222"}))


def test_plain_build_is_refused(hosts: Path) -> None:
    """Without Hosts every module is "local": the executors are not on their robots."""
    with pytest.raises(ValueError, match="must run on g1-222, not local"):
        run_validators(_fleet("10.0.0.222"), {})


def test_public_blueprint_is_registered() -> None:
    assert all_blueprints["unitree-g1-sonic-dance-fleet"].endswith(":unitree_g1_sonic_dance_fleet")
