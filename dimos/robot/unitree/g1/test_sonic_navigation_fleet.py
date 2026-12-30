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

"""Fleet blueprints: placement, namespace-local references, and refusals before any start."""

from __future__ import annotations

from functools import partial
import json
from pathlib import Path
import pprint
import time
from typing import Any

import pytest
import zmq

from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import Blueprint, MetaBlueprint, autoconnect
from dimos.core.coordination.module_coordinator import (
    ModuleCoordinator,
    resolve_module_refs,
    run_validators,
)
from dimos.core.global_config import global_config
from dimos.core.module import Module
from dimos.core.stream import Out
from dimos.hosted.deploy import deployed
from dimos.hosted.fragment_compiler import resolve_hosted_assignments
from dimos.hosted.machine import code_revision
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.robot.unitree.g1.blueprints.navigation.unitree_g1_sonic_navigation_pc2 import (
    unitree_g1_sonic_navigation_pc2,
)
from dimos.robot.unitree.g1.blueprints.navigation.unitree_g1_sonic_navigation_peer import (
    unitree_g1_sonic_navigation_peer,
)
from dimos.robot.unitree.g1.fleet_test_support import (  # noqa: F401
    FleetRuntime,
    ThreeHosts,
    fleet_runtime,
    load_public_blueprint,
    three_hosts,
)
from dimos.robot.unitree.g1.sonic_navigation_fleet import (
    fleet_parts,
    fleet_robots,
    robot_blueprint,
)
from dimos.robot.unitree.g1.sonic_navigation_graph import (
    explicit_interface,
    resolved_edges,
    validate_sonic_navigation_fleet,
    validate_sonic_navigation_fleet_placement,
)
from dimos.robot.unitree.g1.sonic_navigation_peer_module import SonicNavigationPeerModule
from dimos.robot.unitree.g1.sonic_navigation_skills import SonicNavigationSkills
from dimos.robot.unitree.g1.test_fleet_cross_host_skills import mcp_tools_list

FLEET = "unitree_g1_sonic_navigation_fleet"
AGENTIC = "unitree_g1_sonic_navigation_fleet_agentic"


def _check_name(check: Any) -> tuple[str, tuple[tuple[str, str], ...]]:
    if isinstance(check, partial):
        keywords = tuple(sorted((k, repr(v)) for k, v in check.keywords.items()))
        return f"{check.func.__module__}.{check.func.__qualname__}", keywords
    return f"{check.__module__}.{check.__qualname__}", ()


def graph_of(blueprint: Blueprint | MetaBlueprint) -> dict[str, Any]:
    bp = blueprint.solidify() if isinstance(blueprint, MetaBlueprint) else blueprint
    return {
        "atoms": sorted(
            (
                a.name,
                f"{a.module.__module__}.{a.module.__qualname__}",
                tuple(sorted((k, repr(v)) for k, v in a.kwargs.items())),
            )
            for a in bp.active_blueprints
        ),
        "edges": sorted(f"{a.__name__}.{b}->{c.__name__}.{d}" for a, b, c, d in resolved_edges(bp)),
        "remappings": sorted((k, repr(v)) for k, v in bp.remapping_map.items()),
        "refs": sorted(resolve_module_refs(bp).items()),
        "global_config": sorted((k, repr(v)) for k, v in bp.global_config_overrides.items()),
        "validators": [_check_name(c) for c in bp.validator_checks],
        "hosted": list(bp.hosted_placements),
    }


# Taken from 2416dec49b, before pc2_parts()/peer_parts() existed (pprint of graph_of).
SNAPSHOT_PC2 = {
    "atoms": [
        (
            "sonicexecutionmodule",
            "dimos.robot.unitree.g1.sonic_execution_module.SonicExecutionModule",
            (("navigation_enabled", "True"),),
        ),
        (
            "sonicnavigationrelaymodule",
            "dimos.robot.unitree.g1.sonic_navigation_relay_module.SonicNavigationRelayModule",
            (),
        ),
        (
            "sonicnavigationsensorsender",
            "dimos.robot.unitree.g1.sonic_navigation_sensor_module.SonicNavigationSensorSender",
            (),
        ),
    ],
    "edges": ["SonicNavigationRelayModule.navigation_input->SonicExecutionModule.navigation_input"],
    "remappings": [],
    "refs": [(("sonicexecutionmodule", "_navigation_control"), "sonicnavigationrelaymodule")],
    "global_config": [("n_workers", "3"), ("robot_model", "'unitree_g1'"), ("viewer", "'none'")],
    "validators": [
        (
            "dimos.robot.unitree.g1.sonic_navigation_graph.validate_sonic_navigation_graph",
            (("role", "'pc2'"),),
        )
    ],
    "hosted": [],
}
SNAPSHOT_PEER = {
    "atoms": [
        (
            "costmapper",
            "dimos.mapping.costmapper.CostMapper",
            (
                (
                    "config",
                    "HeightCostConfig(resolution=0.05, frame_id=None, can_pass_under=1.4, can_climb=0.1, "
                    "ignore_noise=0.05, smoothing=1.0)",
                ),
                ("initial_safe_radius_meters", "0.0"),
            ),
        ),
        (
            "movementmanager",
            "dimos.navigation.movement_manager.movement_manager.MovementManager",
            (),
        ),
        ("pointlio", "dimos.hardware.sensors.lidar.pointlio.module.PointLio", ()),
        (
            "raytracingvoxelmap",
            "dimos.mapping.ray_tracing.module.RayTracingVoxelMap",
            (("voxel_size", "0.05"), ("worker_threads", "2")),
        ),
        (
            "replanningastarplanner",
            "dimos.navigation.go2.replanning_a_star.module.ReplanningAStarPlanner",
            (
                ("initial_rotation_tolerance", "0.7853981633974483"),
                ("min_angular_velocity", "0.0"),
                ("nerf_speed", "0.36363636363636365"),
                ("robot_rotation_diameter", "0.8"),
                ("robot_width", "0.6"),
                ("simulation_tuning", "False"),
            ),
        ),
        (
            "sonicnavigationpeermodule",
            "dimos.robot.unitree.g1.sonic_navigation_peer_module.SonicNavigationPeerModule",
            (),
        ),
        (
            "sonicnavigationsensorreceiver",
            "dimos.robot.unitree.g1.sonic_navigation_sensor_module.SonicNavigationSensorReceiver",
            (),
        ),
    ],
    "edges": [
        "CostMapper.global_costmap->ReplanningAStarPlanner.global_costmap",
        "CostMapper.global_costmap->SonicNavigationPeerModule.global_costmap",
        "MovementManager.cmd_vel->SonicNavigationPeerModule.cmd_vel",
        "MovementManager.stop_movement->ReplanningAStarPlanner.stop_movement",
        "PointLio.lidar->RayTracingVoxelMap.lidar",
        "PointLio.lidar->SonicNavigationPeerModule.lidar",
        "PointLio.odometry->SonicNavigationSensorReceiver.lio_odometry",
        "PointLio.tf->RayTracingVoxelMap.tf",
        "PointLio.tf->SonicNavigationPeerModule.tf",
        "RayTracingVoxelMap.global_map->CostMapper.global_map",
        "RayTracingVoxelMap.global_map->SonicNavigationPeerModule.global_map",
        "ReplanningAStarPlanner.nav_cmd_vel->MovementManager.nav_cmd_vel",
        "SonicNavigationSensorReceiver.imu_raw->PointLio.imu_raw",
        "SonicNavigationSensorReceiver.imu_raw->SonicNavigationPeerModule.imu_raw",
        "SonicNavigationSensorReceiver.lidar_raw->PointLio.lidar_raw",
        "SonicNavigationSensorReceiver.lidar_raw->SonicNavigationPeerModule.lidar_raw",
        "SonicNavigationSensorReceiver.odometry->ReplanningAStarPlanner.odometry",
        "SonicNavigationSensorReceiver.odometry->SonicNavigationPeerModule.odometry",
        "SonicNavigationSensorReceiver.tf->RayTracingVoxelMap.tf",
        "SonicNavigationSensorReceiver.tf->SonicNavigationPeerModule.tf",
    ],
    "remappings": [(("pointlio", "odometry"), "'lio_odometry'")],
    "refs": [(("sonicnavigationpeermodule", "_planner_spec"), "replanningastarplanner")],
    "global_config": [
        ("n_workers", "5"),
        ("robot_model", "'unitree_g1'"),
        ("simulation", "''"),
        ("viewer", "'none'"),
    ],
    "validators": [
        (
            "dimos.robot.unitree.g1.sonic_navigation_graph.validate_sonic_navigation_graph",
            (("role", "'peer'"),),
        )
    ],
    "hosted": [],
}


def test_single_robot_blueprints_unchanged() -> None:
    assert graph_of(unitree_g1_sonic_navigation_pc2) == SNAPSHOT_PC2, pprint.pformat(
        graph_of(unitree_g1_sonic_navigation_pc2)
    )
    assert graph_of(unitree_g1_sonic_navigation_peer) == SNAPSHOT_PEER


@pytest.fixture
def fleet_222_224(fleet_runtime: FleetRuntime) -> Blueprint:
    return load_public_blueprint(AGENTIC).solidify()


def placement_of(blueprint: Blueprint, hosts: ThreeHosts) -> dict[str, str]:
    names = {d.host_id: d.name for d in hosts.descriptors}
    assignments = resolve_hosted_assignments(
        blueprint, hosts.descriptors, local_host_id=hosts.workstation_id, revision=code_revision()
    )
    return {module: names[host_id] for module, host_id in assignments.items()}


def no_fragments(hosts: ThreeHosts) -> bool:
    return all(d.describe().active_run_ids == () for d in hosts.daemons.values())


def test_two_robots_placement(fleet_222_224: Blueprint, three_hosts: ThreeHosts) -> None:
    placement = placement_of(fleet_222_224, three_hosts)
    assert placement["g1_222/sonicexecutionmodule"] == "g1-222"
    assert placement["g1_224/sonicnavigationrelaymodule"] == "g1-224"
    assert placement["g1_222/sonicnavigationskills"] == placement["mcpserver"] == "workstation"
    assert placement["g1_224/sonicnavigationpeermodule"] == "workstation"
    validate_sonic_navigation_fleet_placement(fleet_222_224, {}, placement)


def test_skill_references_stay_in_namespace(fleet_222_224: Blueprint) -> None:
    refs = resolve_module_refs(fleet_222_224)
    assert refs[("g1_224/sonicnavigationskills", "_execution")] == "g1_224/sonicexecutionmodule"
    assert refs[("g1_224/sonicnavigationskills", "_peer")] == "g1_224/sonicnavigationrelaymodule"
    assert refs[("g1_222/sonicnavigationskills", "_execution")] == "g1_222/sonicexecutionmodule"


def test_validator_rejects_a_reference_into_another_namespace(fleet_222_224: Blueprint) -> None:
    crossed = fleet_222_224.remappings(
        [("g1_224/sonicnavigationskills", "_execution", "g1_222/sonicexecutionmodule")]
    )
    with pytest.raises(ValueError, match="g1_224/sonicnavigationskills._execution"):
        validate_sonic_navigation_fleet(crossed, {})


def test_fleet_graph_passes_its_validators_and_sets_fleet_kwargs(
    fleet_222_224: Blueprint,
) -> None:
    validate_sonic_navigation_fleet(fleet_222_224, {})
    # A plain build places everything "local": the pc2 half must be hosted on its robot.
    with pytest.raises(ValueError, match="g1_222/sonicexecutionmodule"):
        run_validators(fleet_222_224, {})
    kwargs = {atom.name: atom.kwargs for atom in fleet_222_224.active_blueprints}
    for ns in ("g1_222", "g1_224"):
        # The voxel map looks up TF world_frame -> cloud frame with the raw value.
        assert kwargs[f"{ns}/raytracingvoxelmap"]["world_frame"] == f"{ns}/odom"
        assert kwargs[f"{ns}/sonicexecutionmodule"]["require_root_heartbeat"] is True
        assert kwargs[f"{ns}/sonicnavigationpeermodule"]["require_root_heartbeat"] is True
    assert kwargs["mcpserver"]["host"] == "127.0.0.1"
    assert "g1_222__walk_to" in kwargs["agent"]["system_prompt"]


@pytest.mark.parametrize(
    ("module", "field", "value"),
    [
        ("g1_222/sonicexecutionmodule", "require_root_heartbeat", False),
        ("g1_224/sonicnavigationpeermodule", "require_root_heartbeat", False),
        ("g1_222/sonicnavigationskills", "auto_begin_navigation", True),
        ("g1_222/sonicexecutionmodule", "root_heartbeat_expiry_seconds", 1.5),
        ("g1_224/sonicnavigationpeermodule", "root_heartbeat_expiry_seconds", 2.0),
        ("g1_222/sonicexecutionmodule", "heartbeat_drop_flag", "/tmp/drop"),
        ("mcpserver", "host", "0.0.0.0"),
    ],
)
def test_validator_names_module_and_field(
    fleet_222_224: Blueprint, module: str, field: str, value: Any
) -> None:
    with pytest.raises(ValueError, match=f"{module}.{field}"):
        validate_sonic_navigation_fleet(fleet_222_224, {module: {field: value}})


def test_validator_rejects_drop_flag_on_hardware(
    fleet_222_224: Blueprint, monkeypatch: pytest.MonkeyPatch
) -> None:
    drop = {"g1_222/sonicexecutionmodule": {"heartbeat_drop_flag": "/tmp/drop"}}
    monkeypatch.setattr(global_config, "simulation", "")
    with pytest.raises(ValueError, match="heartbeat_drop_flag"):
        validate_sonic_navigation_fleet(fleet_222_224, drop)
    monkeypatch.setattr(global_config, "simulation", "mujoco")
    validate_sonic_navigation_fleet(fleet_222_224, drop)


def test_unknown_robot_ip_fails_build(
    fleet_runtime: FleetRuntime, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(global_config, "robot_ips", "192.168.0.250")
    with pytest.raises(ValueError, match=r"192\.168\.0\.250"):
        fleet_robots(global_config)
    blueprint = load_public_blueprint(FLEET)  # importing must still work (blueprint registry)
    with pytest.raises(ValueError, match=r"192\.168\.0\.250"):
        ModuleCoordinator.build(blueprint)
    monkeypatch.setattr(global_config, "robot_ips", None)
    with pytest.raises(ValueError, match="ROBOT_IPS"):
        fleet_robots(global_config)
    monkeypatch.setattr(global_config, "robot_ips", "192.168.0.222")
    monkeypatch.setenv("G1_SONIC_HOSTS_FILE", str(fleet_runtime.hosts_file.with_name("none.json")))
    with pytest.raises(ValueError, match="hosts file"):
        fleet_robots(global_config)


OVERRIDES_OFF = {"g1_222/sonicexecutionmodule": {"require_root_heartbeat": False}}


def test_hosted_entry_refuses_heartbeat_off_before_any_start(
    fleet_222_224: Blueprint, three_hosts: ThreeHosts
) -> None:
    with pytest.raises(ValueError, match="require_root_heartbeat"):
        with deployed(
            fleet_222_224,
            three_hosts.root,
            run_id="r1",
            local_host_id=three_hosts.workstation_id,
            descriptors=three_hosts.descriptors,
            overrides=OVERRIDES_OFF,
        ):
            pass
    assert no_fragments(three_hosts)


def test_hosted_entry_runs_fork_validators(
    fleet_222_224: Blueprint, three_hosts: ThreeHosts
) -> None:
    def refuse(blueprint: Blueprint, module_kwargs: Any) -> None:
        raise ValueError("fork validator refused")

    with pytest.raises(ValueError, match="fork validator refused"):
        with deployed(
            fleet_222_224.validators(refuse),
            three_hosts.root,
            run_id="r1",
            local_host_id=three_hosts.workstation_id,
            descriptors=three_hosts.descriptors,
        ):
            pass
    assert no_fragments(three_hosts)


def test_placement_rejects_skill_on_pc2(
    fleet_runtime: FleetRuntime, three_hosts: ThreeHosts
) -> None:
    blueprint = (
        autoconnect(
            fleet_parts(global_config, skills=False),
            SonicNavigationSkills.blueprint().hosted(host="g1-222").namespace("g1_222"),
            McpServer.blueprint(host="127.0.0.1"),
        )
        .placement_validators(validate_sonic_navigation_fleet_placement)
        .validators(validate_sonic_navigation_fleet)
        .solidify()
    )
    with pytest.raises(ValueError, match="g1_222/sonicnavigationskills"):
        with deployed(
            blueprint,
            three_hosts.root,
            run_id="r1",
            local_host_id=three_hosts.workstation_id,
            descriptors=three_hosts.descriptors,
        ):
            pass
    assert no_fragments(three_hosts)


@pytest.mark.parametrize("name", [FLEET, AGENTIC])
def test_public_blueprints_deploy_through_hosted_entry(
    fleet_runtime: FleetRuntime, three_hosts: ThreeHosts, mcp_port: int, name: str
) -> None:
    blueprint = load_public_blueprint(name).solidify()
    with deployed(
        blueprint,
        three_hosts.root,
        run_id="fleet-public",
        local_host_id=three_hosts.workstation_id,
        descriptors=three_hosts.descriptors,
        overrides=fleet_runtime.overrides(blueprint),
    ) as placement:
        assert placement["g1_222/sonicexecutionmodule"] == "g1-222"
        assert placement["g1_224/sonicnavigationsensorsender"] == "g1-224"
        assert placement["g1_224/sonicnavigationpeermodule"] == "workstation"
        for daemon in three_hosts.daemons.values():
            assert daemon.describe().active_run_ids == ("fleet-public",)
        if name == AGENTIC:
            tools = mcp_tools_list(f"http://127.0.0.1:{mcp_port}/mcp")
            assert {"g1_222__walk_to", "g1_224__walk_to"} <= tools
    assert no_fragments(three_hosts)


@pytest.mark.parametrize(
    ("variable", "value", "reason"),
    [
        ("G1_222_SONICEXECUTIONMODULE__REQUIRE_ROOT_HEARTBEAT", "false", "requires require_root"),
        ("G1_222_SONICEXECUTIONMODULE__HEARTBEAT_DROP_FLAG", "{tmp}/drop", "only in simulation"),
    ],
)
def test_host_only_bad_config_refused_on_that_host(
    fleet_runtime: FleetRuntime,
    three_hosts: ThreeHosts,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    variable: str,
    value: str,
    reason: str,
) -> None:
    # Set in this shared test process, so every Host and the root have it; only the namespaced
    # name scopes it to g1_222. The root's validators see blueprint kwargs and root overrides only.
    monkeypatch.setenv(variable, value.format(tmp=tmp_path))
    monkeypatch.delenv("SIMULATION", raising=False)
    blueprint = load_public_blueprint(FLEET).solidify()
    reference = fleet_runtime.profile("222")["reference_bind"]
    with zmq.Context() as context, context.socket(zmq.SUB) as sub:
        sub.setsockopt(zmq.SUBSCRIBE, b"")
        sub.connect(reference)
        with pytest.raises(RuntimeError, match="g1-222"):
            with deployed(
                blueprint,
                three_hosts.root,
                run_id="r1",
                local_host_id=three_hosts.workstation_id,
                descriptors=three_hosts.descriptors,
                overrides=fleet_runtime.overrides(blueprint),
            ):
                pass
        time.sleep(0.2)
        assert sub.poll(0) == 0  # no reference message from g1-222
    assert no_fragments(three_hosts)
    logs = three_hosts.log_root / "g1-222"
    assert any(reason in p.read_text(errors="replace") for p in logs.rglob("*") if p.is_file())


def test_hosts_file_override_is_read(fleet_runtime: FleetRuntime) -> None:
    robots = fleet_robots(global_config)
    assert [(r.id, r.ip, r.host_name) for r in robots] == [
        ("222", "192.168.0.222", "g1-222"),
        ("224", "192.168.0.224", "g1-224"),
    ]
    assert json.loads(fleet_runtime.hosts_file.read_text())["224"]["ip"] == "192.168.0.224"


def rewrite_hosts(runtime: FleetRuntime, robot: str, **changes: Any) -> None:
    profiles = json.loads(runtime.hosts_file.read_text())
    profiles[robot].update(changes)
    for key in [k for k, v in changes.items() if v is ...]:
        del profiles[robot][key]
    runtime.hosts_file.write_text(json.dumps(profiles))


def test_off_nominal_mount_is_refused(fleet_runtime: FleetRuntime) -> None:
    mount = fleet_runtime.profile("224")["torso_to_sensor"]
    rewrite_hosts(fleet_runtime, "224", torso_to_sensor=[mount[0] + 0.05, *mount[1:]])
    with pytest.raises(ValueError, match="224 torso_to_sensor .* not the nominal mount"):
        fleet_robots(global_config)
    with pytest.raises(ValueError, match="nominal mount"):
        run_validators(load_public_blueprint(FLEET).solidify(), {})


def test_unaccepted_mount_keeps_the_peer_unready(fleet_runtime: FleetRuntime) -> None:
    rewrite_hosts(fleet_runtime, "224", torso_to_sensor=None)
    robot = fleet_robots(global_config)[1]
    kwargs = {
        atom.name: atom.kwargs
        for atom in robot_blueprint(robot, skills=False).solidify().blueprints
    }
    assert kwargs["g1_224/sonicnavigationsensorreceiver"]["torso_to_sensor"] is None
    peer_kwargs = kwargs["g1_224/sonicnavigationpeermodule"]
    assert peer_kwargs["extrinsic_valid"] is False
    peer = SonicNavigationPeerModule(
        **{**peer_kwargs, "link_bind": "tcp://127.0.0.1:*", "require_root_heartbeat": False}
    )
    try:
        snapshot = peer._monitor.snapshot(now=10.0)
        assert not snapshot.ready and snapshot.fault == "extrinsic_unverified"
    finally:
        peer.stop()


@pytest.mark.parametrize(
    ("changes", "match"),
    [({"ip": ...}, "222 .* has no ip"), ({"peer_endpoint": ...}, "222 .* has no peer_endpoint")],
)
def test_hosts_entry_without_required_keys_is_refused(
    fleet_runtime: FleetRuntime, changes: dict[str, Any], match: str
) -> None:
    rewrite_hosts(fleet_runtime, "222", **changes)
    with pytest.raises(ValueError, match=match):
        fleet_robots(global_config)
    load_public_blueprint(FLEET)  # still imports; the build refuses


def test_two_hosts_entries_with_one_ip_are_refused(fleet_runtime: FleetRuntime) -> None:
    rewrite_hosts(fleet_runtime, "224", ip="192.168.0.222")
    with pytest.raises(ValueError, match="share IP 192.168.0.222"):
        fleet_robots(global_config)


class _OutsideCmdVel(Module):
    cmd_vel: Out[Twist]


def test_validator_refuses_a_producer_from_outside_the_namespace(fleet_222_224: Blueprint) -> None:
    intruder = _OutsideCmdVel.blueprint().remappings(
        [(_OutsideCmdVel, "cmd_vel", "g1_222/cmd_vel")]
    )
    graph = autoconnect(fleet_222_224, intruder).solidify()
    with pytest.raises(ValueError) as refused:
        validate_sonic_navigation_fleet(graph, {})
    assert "_outsidecmdvel.cmd_vel connects to g1_222/cmd_vel" in str(refused.value)
    assert "g1_222/cmd_vel has more than one producer" in str(refused.value)


def _good_placement(blueprint: Blueprint) -> dict[str, str]:
    pc2 = {"sonicnavigationsensorsender", "sonicnavigationrelaymodule", "sonicexecutionmodule"}
    return {
        atom.name: f"g1-{atom.name[3:6]}" if atom.name.split("/")[-1] in pc2 else "workstation"
        for atom in blueprint.active_blueprints
    }


@pytest.mark.parametrize(
    ("module", "host", "match"),
    [
        ("g1_222/sonicexecutionmodule", "g1-224", "g1_222/sonicexecutionmodule must run on g1-222"),
        ("g1_224/sonicnavigationsensorsender", "workstation", "must run on g1-224"),
        ("g1_222/sonicnavigationpeermodule", "lab", "root's Host"),
        ("agent", "g1-222", "agent must not run on robot Host g1-222"),
        ("g1_224/sonicnavigationskills", "lab", "must run beside mcpserver"),
        ("mcpserver", None, "need exactly one McpServer"),
    ],
)
def test_placement_rules(
    fleet_222_224: Blueprint, module: str, host: str | None, match: str
) -> None:
    blueprint = fleet_222_224
    good = _good_placement(blueprint)
    validate_sonic_navigation_fleet_placement(blueprint, {}, good)
    if host is None:
        blueprint = blueprint.disabled_modules(McpServer)
        placement = _good_placement(blueprint)
    else:
        placement = {**good, module: host}
    with pytest.raises(ValueError, match=match):
        validate_sonic_navigation_fleet_placement(blueprint, {}, placement)


@pytest.mark.parametrize(
    ("host", "ok"),
    [
        ("0", False),
        ("0.0.0.0", False),
        ("::", False),
        ("", False),
        (None, False),
        ("example.lan", False),
        ("127.0.0.1", True),
        ("localhost", True),
        ("192.168.0.62", True),
    ],
)
def test_mcp_host_must_name_one_interface(
    fleet_222_224: Blueprint, host: str | None, ok: bool
) -> None:
    assert explicit_interface(host) is ok
    if not ok:
        with pytest.raises(ValueError, match="mcpserver.host"):
            validate_sonic_navigation_fleet(fleet_222_224, {"mcpserver": {"host": host}})
