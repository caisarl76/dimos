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

"""Exact per-host graph validation for the two independent SONIC navigation blueprints,
and for the fleet graph that holds one of each per ``g1_<id>`` robot namespace.

Each role names its allowed modules and the exact resolved producer -> consumer
stream edges, so extra modules, alternate sources, extra consumers and
remappings all fail before any worker, socket or control-mode startup. This
cannot see processes outside the blueprint; inspect runtime ownership before
launch.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from collections.abc import Mapping
from dataclasses import dataclass
import inspect
import ipaddress
import re
import socket
from typing import Any, Literal

from dimos.agents.mcp.mcp_server import McpServer
from dimos.agents.skills.observe_skill import ObserveSkill
from dimos.core.coordination.blueprints import Blueprint, BlueprintAtom
from dimos.core.coordination.module_coordinator import resolve_module_refs
from dimos.core.global_config import global_config
from dimos.core.module import ModuleBase
from dimos.hardware.sensors.lidar.pointlio.module import PointLio
from dimos.hosted.heartbeat import MAX_HOSTED_EXPIRY_S
from dimos.mapping.costmapper import CostMapper
from dimos.mapping.ray_tracing.module import RayTracingVoxelMap
from dimos.navigation.go2.replanning_a_star.local_planner import LocalPlanner
from dimos.navigation.go2.replanning_a_star.module import ReplanningAStarPlanner
from dimos.navigation.movement_manager.movement_manager import MovementManager
from dimos.robot.unitree.g1.head_camera import G1HeadCamera
from dimos.robot.unitree.g1.sonic_execution_module import SonicExecutionModule
from dimos.robot.unitree.g1.sonic_navigation_peer_module import SonicNavigationPeerModule
from dimos.robot.unitree.g1.sonic_navigation_relay_module import SonicNavigationRelayModule
from dimos.robot.unitree.g1.sonic_navigation_sensor_module import (
    SonicNavigationSensorReceiver,
    SonicNavigationSensorSender,
)
from dimos.robot.unitree.g1.sonic_navigation_skills import SonicNavigationSkills
from dimos.robot.unitree.g1.sonic_service_module import SonicServiceModule

Role = Literal["peer", "pc2"]
Edge = tuple[type[ModuleBase], str, type[ModuleBase], str]

_ENDPOINT = re.compile(r"^tcp://[^:/\s]+:(\d{1,5})$")


@dataclass(frozen=True)
class _RoleGraph:
    required: frozenset[type[ModuleBase]]
    optional: frozenset[type[ModuleBase]]
    edges: frozenset[Edge]
    endpoints: tuple[tuple[type[ModuleBase], str], ...]
    # Edges between optional modules: allowed, not required.
    optional_edges: frozenset[Edge] = frozenset()


_R, _PL, _RM = SonicNavigationSensorReceiver, PointLio, RayTracingVoxelMap
_CM, _AS, _MM, _P = CostMapper, ReplanningAStarPlanner, MovementManager, SonicNavigationPeerModule

ROLES: Mapping[Role, _RoleGraph] = {
    "peer": _RoleGraph(
        required=frozenset({_R, _PL, _RM, _CM, _AS, _MM, _P}),
        optional=frozenset(),
        edges=frozenset(
            {
                (_R, "lidar_raw", _PL, "lidar_raw"),
                (_R, "lidar_raw", _P, "lidar_raw"),
                (_R, "imu_raw", _PL, "imu_raw"),
                (_R, "imu_raw", _P, "imu_raw"),
                (_PL, "odometry", _R, "lio_odometry"),
                (_PL, "lidar", _RM, "lidar"),
                (_PL, "lidar", _P, "lidar"),
                (_PL, "tf", _RM, "tf"),
                (_PL, "tf", _P, "tf"),
                (_R, "tf", _RM, "tf"),
                (_R, "tf", _P, "tf"),
                (_R, "odometry", _AS, "odometry"),
                (_R, "odometry", _P, "odometry"),
                (_RM, "global_map", _CM, "global_map"),
                (_RM, "global_map", _P, "global_map"),
                (_CM, "global_costmap", _AS, "global_costmap"),
                (_CM, "global_costmap", _P, "global_costmap"),
                (_AS, "nav_cmd_vel", _MM, "nav_cmd_vel"),
                (_MM, "stop_movement", _AS, "stop_movement"),
                (_MM, "cmd_vel", _P, "cmd_vel"),
            }
        ),
        endpoints=((_R, "cloud_endpoint"), (_R, "state_endpoint"), (_P, "link_bind")),
    ),
    "pc2": _RoleGraph(
        required=frozenset(
            {SonicNavigationSensorSender, SonicNavigationRelayModule, SonicExecutionModule}
        ),
        optional=frozenset(
            {SonicServiceModule, SonicNavigationSkills, McpServer, G1HeadCamera, ObserveSkill}
        ),
        edges=frozenset(
            {
                (
                    SonicNavigationRelayModule,
                    "navigation_input",
                    SonicExecutionModule,
                    "navigation_input",
                )
            }
        ),
        endpoints=(
            (SonicNavigationSensorSender, "cloud_bind"),
            (SonicNavigationSensorSender, "state_bind"),
            (SonicNavigationRelayModule, "peer_endpoint"),
            (SonicExecutionModule, "reference_bind"),
            (SonicExecutionModule, "feedback_endpoint"),
            (G1HeadCamera, "endpoint"),
        ),
        # The camera reaches only the agent's observe skill, never the control graph.
        optional_edges=frozenset({(G1HeadCamera, "color_image", ObserveSkill, "color_image")}),
    ),
}


StreamEnds = dict[tuple[str, type], list[tuple[BlueprintAtom, str]]]


def stream_ends(blueprint: Blueprint) -> tuple[StreamEnds, StreamEnds]:
    """Producers and consumers, as (atom, stream name), of each resolved (name, type) key."""
    producers: StreamEnds = defaultdict(list)
    consumers: StreamEnds = defaultdict(list)
    for atom in blueprint.active_blueprints:
        for stream in atom.streams:
            name = blueprint.remapping_map.get((atom.name, stream.name), stream.name)
            key = (name, stream.type)
            if stream.direction in ("out", "inout"):
                producers[key].append((atom, stream.name))  # type: ignore[index]
            if stream.direction in ("in", "inout"):
                consumers[key].append((atom, stream.name))  # type: ignore[index]
    return producers, consumers


def resolved_edges(blueprint: Blueprint) -> set[Edge]:
    producers, consumers = stream_ends(blueprint)
    return {
        (p.module, ps, c.module, cs)
        for key, ends in producers.items()
        for p, ps in ends
        for c, cs in consumers.get(key, [])
    }


def explicit_interface(host: Any) -> bool:
    """A numeric address of one interface (not 0.0.0.0 / :: / "0") or "localhost"."""
    if host == "localhost":
        return True
    if not isinstance(host, str) or not host:
        return False
    try:
        address = socket.getaddrinfo(host, None, flags=socket.AI_NUMERICHOST)[0][4][0]
        return not ipaddress.ip_address(address).is_unspecified
    except (OSError, ValueError):
        return False


def validate_sonic_navigation_graph(
    blueprint: Blueprint,
    module_kwargs: Mapping[str, Mapping[str, Any]] | None = None,
    *,
    role: Role,
) -> None:
    """Raise ValueError unless this is exactly the ``role`` graph; a Blueprint validator."""
    graph = ROLES[role]
    atoms = blueprint.active_blueprints
    kwargs = {
        atom.module: {**atom.kwargs, **(module_kwargs or {}).get(atom.name, {})} for atom in atoms
    }
    counts = Counter(atom.module for atom in atoms)
    problems = []
    unknown = sorted(m.__name__ for m in counts if m not in graph.required | graph.optional)
    if unknown:
        problems.append(f"modules not allowed on {role}: {', '.join(unknown)}")
    duplicated = sorted(m.__name__ for m, n in counts.items() if n > 1)
    if duplicated:
        problems.append(f"duplicate owners: {', '.join(duplicated)}")
    missing = sorted(m.__name__ for m in graph.required if m not in counts)
    if missing:
        problems.append(f"missing required modules: {', '.join(missing)}")
    if any(not isinstance(target, str) for target in blueprint.remapping_map.values()):
        problems.append("module reference remapping is not permitted")
    if not unknown and not duplicated:
        actual = resolved_edges(blueprint)

        def names(edges: set[Edge]) -> str:
            return ", ".join(sorted(f"{a.__name__}.{b}->{c.__name__}.{d}" for a, b, c, d in edges))

        extra = actual - graph.edges - graph.optional_edges
        if extra:
            problems.append(f"unexpected connection: {names(extra)}")
        if graph.edges - actual:
            problems.append(f"missing connection: {names(set(graph.edges) - actual)}")
    ports: dict[str, str] = {}
    for module, field in graph.endpoints:
        if module not in kwargs:
            continue
        value = kwargs[module].get(field)
        match = _ENDPOINT.match(value) if isinstance(value, str) else None
        label = f"{module.__name__}.{field}"
        if match is None:
            problems.append(f"endpoint {label} must be an explicit tcp://host:port")
        elif match[1] in ports:
            problems.append(f"endpoint {label} reuses port {match[1]} of {ports[match[1]]}")
        else:
            ports[match[1]] = label
    if role == "peer":
        if kwargs.get(CostMapper, {}).get("initial_safe_radius_meters", 0.0) != 0:
            problems.append("CostMapper initial_safe_radius_meters must be 0")
        if kwargs.get(ReplanningAStarPlanner, {}).get("min_angular_velocity") != 0:
            problems.append("ReplanningAStarPlanner min_angular_velocity must be 0")
        # The pc2 execution rejects walking above 0.2 m/s, so an uncapped follower never moves.
        nerf = kwargs.get(ReplanningAStarPlanner, {}).get("nerf_speed", 1.0)
        if not isinstance(nerf, (int, float)) or LocalPlanner._speed * nerf > 0.2 + 1e-9:
            problems.append("ReplanningAStarPlanner nerf_speed must cap the follower at 0.2 m/s")
        claimed = kwargs.get(SonicNavigationPeerModule, {}).get("extrinsic_valid", False)
        if claimed and kwargs.get(SonicNavigationSensorReceiver, {}).get("torso_to_sensor") is None:
            problems.append("extrinsic_valid requires a commissioned torso_to_sensor extrinsic")
    else:
        if kwargs.get(SonicExecutionModule, {}).get("navigation_enabled") is not True:
            problems.append("SonicExecutionModule navigation_enabled must be True")
        # The skills reach robot motion: serve them on one chosen interface only.
        if McpServer in kwargs and not explicit_interface(kwargs[McpServer].get("host")):
            problems.append("McpServer host must be an explicit interface address")
    if problems:
        raise ValueError(f"SONIC navigation {role} graph rejected: " + "; ".join(problems))


_FLEET_NAMESPACE = re.compile(r"^g1_([0-9A-Za-z]+)$")
_PC2_ROLE = ROLES["pc2"].required
_PEER_ROLE = ROLES["peer"].required
_FLEET_ROBOT_MODULES = _PC2_ROLE | _PEER_ROLE | {SonicNavigationSkills}
_HEARTBEAT_MODULES = (SonicExecutionModule, SonicNavigationPeerModule)
# The 2 s stop bound (spec 6.8) assumes this expiry.
_MAX_HEARTBEAT_EXPIRY_S = MAX_HOSTED_EXPIRY_S


def _fleet_role(module: type[ModuleBase]) -> str:
    if module in _PEER_ROLE:
        return "peer"
    return "skills" if module is SonicNavigationSkills else "pc2"


def _role_blueprint(blueprint: Blueprint, atoms: list[Any]) -> Blueprint:
    names = {atom.name for atom in atoms}
    return Blueprint(
        blueprints=tuple(atoms),
        remapping_map={k: v for k, v in blueprint.remapping_map.items() if k[0] in names},
    )


def _is_skill_module(module: type[ModuleBase]) -> bool:
    return any(
        hasattr(inspect.getattr_static(module, name, None), "__skill__") for name in dir(module)
    )


def validate_sonic_navigation_fleet(
    blueprint: Blueprint, module_kwargs: Mapping[str, Mapping[str, Any]] | None = None
) -> None:
    """Raise ValueError unless every ``g1_<id>`` namespace is one robot's pc2 and peer graph,
    in fleet mode (root heartbeat on, at most 1 s, operator-only begin) and self-contained."""
    kwargs = {
        atom.name: {**atom.kwargs, **(module_kwargs or {}).get(atom.name, {})}
        for atom in blueprint.active_blueprints
    }
    robots: dict[str, list[Any]] = defaultdict(list)
    problems = []
    for atom in blueprint.active_blueprints:
        namespace = atom.name.rsplit("/", 1)[0] if "/" in atom.name else ""
        if _FLEET_NAMESPACE.match(namespace):
            robots[namespace].append(atom)
            if atom.module not in _FLEET_ROBOT_MODULES:
                problems.append(f"{atom.name}: {atom.module.__name__} is not a fleet robot module")
        elif atom.module in _FLEET_ROBOT_MODULES:
            problems.append(f"{atom.name} is outside a g1_<id> robot namespace")
    if not robots:
        problems.append("no g1_<id> robot namespace")
    for namespace, atoms in sorted(robots.items()):
        roles: tuple[Role, ...] = ("pc2", "peer")
        for role in roles:
            members = [atom for atom in atoms if _fleet_role(atom.module) == role]
            try:
                validate_sonic_navigation_graph(
                    _role_blueprint(blueprint, members), module_kwargs, role=role
                )
            except ValueError as error:
                problems.append(f"{namespace}: {error}")
        if sum(atom.module is SonicNavigationSkills for atom in atoms) > 1:
            problems.append(f"{namespace}: more than one SonicNavigationSkills")
    for atom in blueprint.active_blueprints:
        values = kwargs[atom.name]
        if atom.module in _HEARTBEAT_MODULES:
            if values.get("require_root_heartbeat") is not True:
                problems.append(f"{atom.name}.require_root_heartbeat must be True in a fleet")
            expiry = values.get("root_heartbeat_expiry_seconds", _MAX_HEARTBEAT_EXPIRY_S)
            if not isinstance(expiry, (int, float)) or expiry > _MAX_HEARTBEAT_EXPIRY_S:
                problems.append(
                    f"{atom.name}.root_heartbeat_expiry_seconds must be at most "
                    f"{_MAX_HEARTBEAT_EXPIRY_S} s (the 2 s stop bound)"
                )
            if values.get("heartbeat_drop_flag") is not None and not global_config.simulation:
                problems.append(f"{atom.name}.heartbeat_drop_flag is allowed only in simulation")
        # An agent could otherwise re-open a session after a heartbeat expiry (no resume, 6.8).
        if atom.module is SonicNavigationSkills and values.get("auto_begin_navigation", False):
            problems.append(f"{atom.name}.auto_begin_navigation must be False in a fleet")
        if atom.module is McpServer and not explicit_interface(values.get("host")):
            problems.append(f"{atom.name}.host must be an explicit interface address")
    problems.extend(_namespace_stream_problems(blueprint))
    for (consumer, reference), provider in sorted(resolve_module_refs(blueprint).items()):
        namespace = consumer.rsplit("/", 1)[0] if "/" in consumer else ""
        if namespace and not provider.startswith(f"{namespace}/"):
            problems.append(f"{consumer}.{reference} resolves to {provider}, outside {namespace}")
    if problems:
        raise ValueError("SONIC navigation fleet graph rejected: " + "; ".join(problems))


def _robot_namespace(name: str) -> str:
    """``g1_<id>`` of ``g1_<id>/...``; "" for anything else."""
    head = name.split("/", 1)[0] if "/" in name else ""
    return head if _FLEET_NAMESPACE.match(head) else ""


def _namespace_stream_problems(blueprint: Blueprint) -> list[str]:
    """Robot streams stay inside their namespace; one producer each (tf aside: two feed it)."""
    producers, consumers = stream_ends(blueprint)
    problems = []
    for key in sorted({*producers, *consumers}, key=lambda k: (str(k[0]), str(k[1]))):
        name = key[0]
        stream_ns = _robot_namespace(name)
        for atom, stream in [*producers.get(key, []), *consumers.get(key, [])]:
            atom_ns = _robot_namespace(atom.name)
            if (atom_ns or stream_ns) and atom_ns != stream_ns:
                problems.append(
                    f"{atom.name}.{stream} connects to {name}, across a robot namespace"
                )
        robot_producers = producers.get(key, [])
        if stream_ns and not name.endswith("/tf") and len(robot_producers) > 1:
            names = ", ".join(sorted(f"{atom.name}.{stream}" for atom, stream in robot_producers))
            problems.append(f"{name} has more than one producer: {names}")
    return problems


def validate_sonic_navigation_fleet_placement(
    blueprint: Blueprint,
    module_kwargs: Mapping[str, Mapping[str, Any]],
    placement: Mapping[str, str],
) -> None:
    """Raise ValueError unless each robot's pc2 half is on Host ``g1-<id>``, its peer half on
    the root's Host, every skill module beside the one McpServer, and nothing else on a robot."""
    hosted = {
        name
        for constraint in blueprint.hosted_placements
        if not constraint.local
        for name in constraint.module_names
    }
    atoms = blueprint.active_blueprints
    root_hosts = {placement[atom.name] for atom in atoms if atom.name not in hosted}
    problems = []
    if len(root_hosts) != 1:
        problems.append(f"cannot tell the root's Host from {sorted(root_hosts)}")
    root_host = next(iter(root_hosts)) if len(root_hosts) == 1 else None
    servers = [atom.name for atom in atoms if atom.module is McpServer]
    skills = [atom.name for atom in atoms if _is_skill_module(atom.module)]
    if skills and len(servers) != 1:
        problems.append(f"skill modules {', '.join(skills)} need exactly one McpServer")
    for atom in atoms:
        host = placement[atom.name]
        robot = _FLEET_NAMESPACE.match(atom.name.rsplit("/", 1)[0] if "/" in atom.name else "")
        robot_host = f"g1-{robot[1]}" if robot is not None else None
        if robot_host is not None and atom.module in _PC2_ROLE:
            if host != robot_host:
                problems.append(f"{atom.name} must run on {robot_host}, not {host}")
        elif host.startswith("g1-"):
            problems.append(f"{atom.name} must not run on robot Host {host}")
        if robot_host is not None and atom.module in _PEER_ROLE and host != root_host:
            problems.append(f"{atom.name} must run on the root's Host {root_host}, not {host}")
        if atom.name in skills and len(servers) == 1 and host != placement[servers[0]]:
            problems.append(
                f"{atom.name} must run beside {servers[0]} on {placement[servers[0]]}, not {host}"
            )
    if problems:
        raise ValueError("SONIC navigation fleet placement rejected: " + "; ".join(problems))
