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

"""Dances for several G1 robots in one run (fleet motion design 6.13).

Per robot ``<id>`` from ``ROBOT_IPS``, under ``.namespace("g1_<id>", share_tf=False)``: the
SonicMotionExecutor hosted on Host ``g1-<id>`` (that robot's PC2), SonicMotionSkills local (on
the root's Host, beside the one McpServer). A robot's entry in the hosts file needs only ``ip``;
it may also set ``kit_dir``, ``reference_port``, ``feedback_endpoint``, ``music_iface`` and
``local_control_port`` (default LOCAL_CONTROL_PORT).
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from functools import partial
import json
from typing import Any

from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import Blueprint, MetaBlueprint, autoconnect
from dimos.core.coordination.module_coordinator import resolve_module_refs
from dimos.core.global_config import GlobalConfig, global_config
from dimos.robot.unitree.g1.sonic_motion_fleet import MAX_FLEET_ROBOTS, SonicMotionFleet
from dimos.robot.unitree.g1.sonic_motion_player import SonicMotionExecutor, SonicMotionPlayer
from dimos.robot.unitree.g1.sonic_motion_skills import SonicMotionSkills
from dimos.robot.unitree.g1.sonic_navigation_fleet import hosts_file
from dimos.robot.unitree.g1.sonic_navigation_graph import (
    _FLEET_NAMESPACE,
    _MAX_HEARTBEAT_EXPIRY_S,
    _is_skill_module,
)

LOCAL_CONTROL_PORT = 7791  # beside the single-robot dance page's 7790
_PROFILE_KEYS = ("kit_dir", "reference_port", "feedback_endpoint", "music_iface")


@dataclass(frozen=True)
class DanceRobot:
    id: str
    ip: str
    host_name: str
    profile: dict[str, Any] = field(hash=False)


def dance_robots(g: GlobalConfig) -> list[DanceRobot]:
    """One robot per ``ROBOT_IPS`` entry, in order; an empty, repeated or unknown IP raises."""
    ips = g.parsed_robot_ips
    if not ips:
        raise ValueError(
            "No robot IPs: set ROBOT_IPS to the robots' pc2 IPs in the root process environment "
            "only (not --robot-ips)"
        )
    if len(set(ips)) != len(ips):
        raise ValueError(f"ROBOT_IPS lists a robot twice: {', '.join(ips)}")
    if len(ips) > MAX_FLEET_ROBOTS:
        raise ValueError(
            f"ROBOT_IPS lists {len(ips)} robots; the fleet dance takes at most "
            f"MAX_FLEET_ROBOTS = {MAX_FLEET_ROBOTS}"
        )
    path = hosts_file()
    try:
        profiles: dict[str, dict[str, Any]] = json.loads(path.read_text())
    except (OSError, ValueError) as error:
        raise ValueError(f"Cannot read the robot hosts file {path}: {error}") from error
    by_ip: dict[str, tuple[str, dict[str, Any]]] = {}
    for robot_id, profile in profiles.items():
        if "ip" not in profile:
            raise ValueError(f"Robot {robot_id} in {path} has no ip")
        if profile["ip"] in by_ip:
            other = by_ip[profile["ip"]][0]
            raise ValueError(f"Robots {other} and {robot_id} in {path} share IP {profile['ip']}")
        by_ip[profile["ip"]] = (robot_id, profile)
    robots = []
    for ip in ips:
        if ip not in by_ip:
            raise ValueError(f"Robot IP {ip} is not in {path} (known: {', '.join(sorted(by_ip))})")
        robot_id, profile = by_ip[ip]
        robots.append(DanceRobot(robot_id, ip, f"g1-{robot_id}", profile))
    return robots


def robot_blueprint(robot: DanceRobot) -> MetaBlueprint:
    """One robot: its executor hosted on its PC2, its skills local, in ``g1_<id>``."""
    p = robot.profile
    executor = SonicMotionExecutor.blueprint(
        **{key: p[key] for key in _PROFILE_KEYS if key in p},
        local_control_port=p.get("local_control_port", LOCAL_CONTROL_PORT),
        require_root_heartbeat=True,
    ).hosted(host=robot.host_name)
    return autoconnect(executor, SonicMotionSkills.blueprint(robot_id=robot.id)).namespace(
        f"g1_{robot.id}", share_tf=False
    )


def _refuse(message: str, blueprint: Blueprint, module_kwargs: Mapping[str, Any]) -> None:
    # The message, not the exception: a blueprint must survive the codec (CBOR) to its Hosts.
    raise ValueError(message)


def dance_fleet_parts(g: GlobalConfig) -> MetaBlueprint:
    """Every robot of ``g``; a robot list error is kept and raised at build, not at import."""
    try:
        robots = dance_robots(g)
    except ValueError as error:
        return autoconnect().validators(partial(_refuse, str(error)))
    fleet = SonicMotionFleet.blueprint(robot_ids=[robot.id for robot in robots])
    return autoconnect(*(robot_blueprint(robot) for robot in robots), fleet).remappings(
        [
            (SonicMotionFleet, f"_executor_{slot}", f"g1_{robot.id}/sonicmotionexecutor")
            for slot, robot in enumerate(robots)
        ]
    )


def validate_dance_fleet(
    blueprint: Blueprint, module_kwargs: Mapping[str, Mapping[str, Any]] | None = None
) -> None:
    """Raise ValueError unless every executor and robot skill module sits in a ``g1_<id>``
    namespace (one each per robot), every executor is in fleet mode (root heartbeat on, at most
    1 s, no sim drop flag outside simulation), and the single-robot player is absent."""
    kwargs = {
        atom.name: {**atom.kwargs, **(module_kwargs or {}).get(atom.name, {})}
        for atom in blueprint.active_blueprints
    }
    problems = []
    counts: dict[tuple[str, type], int] = {}
    for atom in blueprint.active_blueprints:
        namespace = atom.name.rsplit("/", 1)[0] if "/" in atom.name else ""
        if issubclass(atom.module, SonicMotionPlayer):
            problems.append(f"{atom.name}: the single-robot SonicMotionPlayer is not for a fleet")
            continue
        if atom.module not in (SonicMotionExecutor, SonicMotionSkills):
            continue
        if not _FLEET_NAMESPACE.match(namespace):
            problems.append(f"{atom.name} is outside a g1_<id> robot namespace")
            continue
        key = (namespace, atom.module)
        counts[key] = counts.get(key, 0) + 1
        if atom.module is SonicMotionExecutor:
            values = kwargs[atom.name]
            if values.get("require_root_heartbeat") is not True:
                problems.append(f"{atom.name}.require_root_heartbeat must be True in a fleet")
            expiry = values.get("root_heartbeat_expiry_seconds", _MAX_HEARTBEAT_EXPIRY_S)
            if not isinstance(expiry, (int, float)) or expiry > _MAX_HEARTBEAT_EXPIRY_S:
                problems.append(
                    f"{atom.name}.root_heartbeat_expiry_seconds must be at most "
                    f"{_MAX_HEARTBEAT_EXPIRY_S} s"
                )
            if values.get("local_control_port") is None:
                problems.append(f"{atom.name}.local_control_port must be set (the local stop)")
            if values.get("heartbeat_drop_flag") is not None and not global_config.simulation:
                problems.append(f"{atom.name}.heartbeat_drop_flag is allowed only in simulation")
            if values.get("sync_test_switches") is not None and not global_config.simulation:
                problems.append(f"{atom.name}.sync_test_switches is allowed only in simulation")
    problems += _slot_problems(blueprint, kwargs)
    for (namespace, module), n in sorted(counts.items(), key=lambda kv: kv[0][0]):
        if n > 1:
            problems.append(f"{namespace}: more than one {module.__name__}")
    if not any(module is SonicMotionExecutor for _, module in counts):
        problems.append("no robot executor")
    if problems:
        raise ValueError("Fleet dance graph rejected: " + "; ".join(problems))


def _slot_problems(blueprint: Blueprint, kwargs: Mapping[str, Mapping[str, Any]]) -> list[str]:
    """The fleet's ``robot_ids[i]`` must be the robot whose executor fills slot i, and each
    skill module's ``robot_id`` its own namespace's: a stop must reach the robot it names."""
    refs = resolve_module_refs(blueprint)
    problems = []
    for atom in blueprint.active_blueprints:
        if issubclass(atom.module, SonicMotionFleet):
            ids = [str(rid) for rid in kwargs[atom.name].get("robot_ids", [])]
            slots = {i: refs.get((atom.name, f"_executor_{i}")) for i in range(MAX_FLEET_ROBOTS)}
            wired = [target for _, target in sorted(slots.items()) if target is not None]
            want = [f"g1_{rid}/sonicmotionexecutor" for rid in ids]
            if wired != want or any(slots[i] != target for i, target in enumerate(want)):
                problems.append(
                    f"{atom.name}.robot_ids {ids} do not match its executor slots {wired}"
                )
        elif issubclass(atom.module, SonicMotionSkills) and "/" in atom.name:
            robot = _FLEET_NAMESPACE.match(atom.name.rsplit("/", 1)[0])
            rid = kwargs[atom.name].get("robot_id", "")
            if robot is not None and rid != robot[1]:
                problems.append(f"{atom.name}.robot_id must be {robot[1]!r}, not {rid!r}")
            own = refs.get((atom.name, "_executor"))
            mine = f"{atom.name.rsplit('/', 1)[0]}/sonicmotionexecutor"
            if robot is not None and own != mine:
                problems.append(f"{atom.name}._executor must be {mine}, not {own}")
    return problems


def validate_dance_fleet_placement(
    blueprint: Blueprint,
    module_kwargs: Mapping[str, Mapping[str, Any]],
    placement: Mapping[str, str],
) -> None:
    """Raise ValueError unless each executor is on its robot's Host ``g1-<id>``, nothing else
    is on a robot Host, and every skill module runs beside the one McpServer."""
    atoms = blueprint.active_blueprints
    servers = [atom.name for atom in atoms if atom.module is McpServer]
    skills = [atom.name for atom in atoms if _is_skill_module(atom.module)]
    problems = []
    if skills and len(servers) != 1:
        problems.append(f"skill modules {', '.join(skills)} need exactly one McpServer")
    for atom in atoms:
        host = placement[atom.name]
        robot = _FLEET_NAMESPACE.match(atom.name.rsplit("/", 1)[0] if "/" in atom.name else "")
        if atom.module is SonicMotionExecutor and robot is not None:
            if host != f"g1-{robot[1]}":
                problems.append(f"{atom.name} must run on g1-{robot[1]}, not {host}")
        elif host.startswith("g1-"):
            problems.append(f"{atom.name} must not run on robot Host {host}")
        if atom.name in skills and len(servers) == 1 and host != placement[servers[0]]:
            problems.append(
                f"{atom.name} must run beside {servers[0]} on {placement[servers[0]]}, not {host}"
            )
    if problems:
        raise ValueError("Fleet dance placement rejected: " + "; ".join(problems))
