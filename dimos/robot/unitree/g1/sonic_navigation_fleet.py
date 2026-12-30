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

"""SONIC navigation for several G1 robots in one run (spec 6.4).

Per robot ``<id>``, under ``.namespace("g1_<id>", share_tf=False)``: the pc2 half hosted on
Host ``g1-<id>`` (its pc2), the peer half and the skills local, on the root's Host. Robots
come from ``ROBOT_IPS``, each IP looked up in the pc2 ``hosts.json`` (``G1_SONIC_HOSTS_FILE``
overrides its path, for sim and tests). A hosts entry may also set the endpoints below;
otherwise the hardware values of ``pc2/package/config/pc2-graph.json`` apply.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from functools import partial
import json
import os
from pathlib import Path
from typing import Any

from dimos.core.coordination.blueprints import Blueprint, MetaBlueprint, autoconnect
from dimos.core.global_config import GlobalConfig
from dimos.robot.unitree.g1.blueprints.navigation.unitree_g1_sonic_navigation_pc2 import (
    pc2_parts,
)
from dimos.robot.unitree.g1.blueprints.navigation.unitree_g1_sonic_navigation_peer import (
    peer_parts,
)
from dimos.robot.unitree.g1.sonic_navigation_mount import torso_to_mid360
from dimos.robot.unitree.g1.sonic_navigation_readiness import INPUT_BUDGETS
from dimos.robot.unitree.g1.sonic_navigation_skills import SonicNavigationSkills

HOSTS_FILE_ENV = "G1_SONIC_HOSTS_FILE"
DEFAULT_HOSTS_FILE = Path(__file__).parent / "deploy/sonic_navigation/pc2/hosts.json"


@dataclass(frozen=True)
class FleetRobot:
    id: str
    ip: str
    host_name: str
    peer_endpoint: str
    profile: dict[str, Any] = field(hash=False)


def hosts_file() -> Path:
    return Path(os.environ.get(HOSTS_FILE_ENV) or DEFAULT_HOSTS_FILE)


def fleet_robots(g: GlobalConfig) -> list[FleetRobot]:
    """One robot per ``ROBOT_IPS`` entry, in order; an empty list or an unknown IP raises."""
    ips = g.parsed_robot_ips
    if not ips:
        # Not --robot-ips: a root CLI flag is pinned into every hosted fragment, whose zenoh
        # sessions would then also dial <robot ip>:7447.
        raise ValueError(
            "No robot IPs: set ROBOT_IPS to the robots' pc2 IPs in the root process environment "
            "only (not --robot-ips)"
        )
    if len(set(ips)) != len(ips):
        raise ValueError(f"ROBOT_IPS lists a robot twice: {', '.join(ips)}")
    path = hosts_file()
    try:
        profiles: dict[str, dict[str, Any]] = json.loads(path.read_text())
    except (OSError, ValueError) as error:
        raise ValueError(f"Cannot read the robot hosts file {path}: {error}") from error
    by_ip: dict[str, tuple[str, dict[str, Any]]] = {}
    for robot_id, profile in profiles.items():
        missing = [key for key in ("ip", "peer_endpoint") if key not in profile]
        if missing:
            raise ValueError(f"Robot {robot_id} in {path} has no {', '.join(missing)}")
        if profile["ip"] in by_ip:
            other = by_ip[profile["ip"]][0]
            raise ValueError(f"Robots {other} and {robot_id} in {path} share IP {profile['ip']}")
        by_ip[profile["ip"]] = (robot_id, profile)
    robots = []
    for ip in ips:
        if ip not in by_ip:
            raise ValueError(f"Robot IP {ip} is not in {path} (known: {', '.join(sorted(by_ip))})")
        robot_id, profile = by_ip[ip]
        # As assemble.py: a mount is either not yet accepted (null) or the nominal one.
        mount = profile.get("torso_to_sensor")
        if mount is not None and not _is_nominal_mount(mount):
            raise ValueError(f"Robot {robot_id} torso_to_sensor {mount} is not the nominal mount")
        robots.append(FleetRobot(robot_id, ip, f"g1-{robot_id}", profile["peer_endpoint"], profile))
    return robots


def _is_nominal_mount(given: Any) -> bool:
    """Seven finite numbers, each within 1e-9 of torso_to_mid360() as xyz + xyzw."""
    mount = torso_to_mid360()
    t, q = mount.translation, mount.rotation
    nominal = [t.x, t.y, t.z, q.x, q.y, q.z, q.w]
    return (
        isinstance(given, list)
        and len(given) == len(nominal)
        and all(
            isinstance(a, int | float) and not isinstance(a, bool) and abs(a - b) <= 1e-9
            for a, b in zip(given, nominal, strict=True)
        )
    )


def robot_blueprint(robot: FleetRobot, *, skills: bool) -> MetaBlueprint:
    """One robot: pc2 half hosted on its pc2, peer half (and skills) local, in ``g1_<id>``."""
    p, ns = robot.profile, f"g1_{robot.id}"
    cloud = p.get("cloud_bind", f"tcp://{robot.ip}:17101")
    state = p.get("state_bind", f"tcp://{robot.ip}:17102")
    torso_to_sensor = p.get("torso_to_sensor")
    pc2 = pc2_parts(
        sender={
            "cloud_bind": cloud,
            "state_bind": state,
            "network_interface": p.get("network_interface", "enP8p1s0"),
            "dds_domain": p.get("dds_domain", 0),
        },
        relay={"peer_endpoint": robot.peer_endpoint},
        execution={
            "reference_bind": p.get("reference_bind", "tcp://127.0.0.1:5556"),
            "feedback_endpoint": p.get("feedback_endpoint", "tcp://127.0.0.1:5557"),
            "profile": {
                "name": f"pc2-{robot.id}-native-navigation",
                "source_fps": 50,
                "right_hand_order": "native",
                "handback_policy": "native_planner",
            },
            # host_start.sh mounts the Host's state folder at /xdg/state.
            "journal_dir": p.get("journal_dir", "/xdg/state/sonic-navigation-journal"),
            "require_root_heartbeat": True,
        },
    ).hosted(host=robot.host_name)
    peer = peer_parts(
        receiver={
            "cloud_endpoint": cloud,
            "state_endpoint": state,
            "torso_to_sensor": torso_to_sensor,
        },
        # The voxel map looks up TF world_frame -> cloud frame with this raw value.
        voxel_map={"world_frame": f"{ns}/odom"},
        peer={
            "link_bind": robot.peer_endpoint,
            "extrinsic_valid": torso_to_sensor is not None,
            "clock_domains": dict.fromkeys(INPUT_BUDGETS, "mid360"),
            "require_root_heartbeat": True,
        },
    )
    parts: list[Blueprint | MetaBlueprint] = [pc2, peer]
    if skills:
        parts.append(SonicNavigationSkills.blueprint())
    return autoconnect(*parts).namespace(ns, share_tf=False)


def _refuse(error: ValueError, blueprint: Blueprint, module_kwargs: Mapping[str, Any]) -> None:
    raise error


def fleet_parts(g: GlobalConfig, *, skills: bool) -> MetaBlueprint:
    """Every robot of ``g``; a robot list error is kept and raised at build, not at import."""
    try:
        robots = fleet_robots(g)
    except ValueError as error:
        return autoconnect().validators(partial(_refuse, error))
    return autoconnect(*(robot_blueprint(robot, skills=skills) for robot in robots))


def fleet_prompt(g: GlobalConfig) -> str:
    """The agent prompt: the robots of ``g`` and how their tool names map to them."""
    try:
        ids = [robot.id for robot in fleet_robots(g)]
    except ValueError:
        ids = []
    robots = "\n".join(
        f"- robot {i}: g1_{i}__walk_to, g1_{i}__navigation_status, g1_{i}__stop_walking"
        for i in ids
    )
    return f"""\
You control the walking of {len(ids)} Unitree G1 humanoids. Every tool belongs to one robot;
its name starts with that robot's namespace:

{robots}

Rule: tool `g1_<id>__walk_to` moves robot `<id>` and no other robot. To move two robots, call
each robot's own tool. Never use one robot's tool for another robot.

- g1_<id>__walk_to(forward_m, left_m): walk to a point relative to where that robot stands now,
  avoiding obstacles. forward_m 0-3 m, left_m -2 to 2 m (negative is right). It returns at
  once; follow progress with that robot's navigation_status.
- g1_<id>__navigation_status(): that robot's session phase and planner state.
- g1_<id>__stop_walking(): stop that robot at once and end its session.

The operator begins each robot's navigation session; you cannot. If a tool says there is no
active session, tell the operator which robot. Break longer trips into steps of at most 3 m.
The robots cannot turn quickly in place, so prefer goals that are mostly ahead. Stop a robot
immediately if asked to or if anything looks unsafe.
"""
