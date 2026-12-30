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

"""Three loopback Hosts (workstation, g1-222, g1-224) for fleet tests.

`three_hosts` is the bare cluster; `toy_fleet` deploys one namespaced toy robot per stand-in
(fake execution + fake relay hosted on it, the real SonicNavigationSkills on the workstation
beside one McpServer). `fleet_runtime` lets the real fleet blueprints start on loopback: a
hosts file with loopback endpoints, a no-op Unitree SDK for the DDS readers (DDS on `lo`
only), a stand-in native binary and a canned agent model. Import them into a test module.
"""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import ExitStack
from dataclasses import dataclass
import importlib.util
import json
from pathlib import Path
import socket
import time
from typing import Any

import pytest
import requests

from dimos.agents.agent import Agent
from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import Blueprint, MetaBlueprint, autoconnect
from dimos.core.core import rpc
from dimos.core.global_config import global_config
from dimos.core.module import Module, ModuleConfig
from dimos.hardware.sensors.lidar.pointlio.module import PointLio
from dimos.hosted.config import HostConfig
from dimos.hosted.daemon import HostDaemon
from dimos.hosted.deploy import deployed, wait_for_hosts
from dimos.hosted.machine import code_revision
from dimos.hosted.protocol import HostDescriptor
from dimos.mapping.ray_tracing.module import RayTracingVoxelMap
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.protocol.rpc.zenohrpc import ZenohRPC
from dimos.protocol.service.zenohservice import ZenohSessionPool
from dimos.robot.unitree.g1.sonic_dance_fleet import (
    dance_fleet_parts,
    validate_dance_fleet,
    validate_dance_fleet_placement,
)
from dimos.robot.unitree.g1.sonic_navigation_fleet import HOSTS_FILE_ENV
from dimos.robot.unitree.g1.sonic_navigation_mount import torso_to_mid360
from dimos.robot.unitree.g1.sonic_navigation_skills import SonicNavigationSkills
from dimos.robot.unitree.g1.test_sonic_motion_player import FakeDeploy, _make_kit

NAMESPACES = {"g1-222": "g1_222", "g1-224": "g1_224"}


def free_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return int(probe.getsockname()[1])


class FakeConfig(ModuleConfig):
    namespace: str = ""
    record_path: str = ""


def _record(config: FakeConfig, **entry: Any) -> None:
    with open(config.record_path, "a") as f:
        f.write(json.dumps(entry) + "\n")


class FakeExecution(Module):
    """Stands in for the hosted execution owner; records what the skills send it."""

    config: FakeConfig

    @rpc
    def get_navigation_status(self) -> dict[str, Any]:
        return {"phase": "active", "request_id": f"{self.config.namespace}-req"}

    @rpc
    def begin_navigation(self) -> dict[str, Any]:
        return {"phase": "active"}

    @rpc
    def set_navigation_goal(self, request_id: str, goal: PoseStamped) -> bool:
        _record(self.config, call="goal", request_id=request_id, x=goal.position.x)
        return True

    @rpc
    def end_navigation(self) -> dict[str, Any]:
        _record(self.config, call="end")
        return {"phase": "idle"}


class FakeRelay(Module):
    config: FakeConfig

    @rpc
    def get_navigation_peer_status(self) -> dict[str, Any]:
        return {"state": f"relay-{self.config.namespace}", "fault": None}


@dataclass
class ThreeHosts:
    root: ZenohRPC
    descriptors: tuple[HostDescriptor, ...]
    workstation_id: str
    daemons: dict[str, HostDaemon]  # by Host name
    log_root: Path


@dataclass
class ToyFleet:
    mcp_url: str
    placement: dict[str, str]  # module -> Host name
    hosts: ThreeHosts
    record_dir: Path

    def records(self, host: str) -> list[dict[str, Any]]:
        path = self.record_dir / f"{NAMESPACES[host]}.jsonl"
        return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []


@pytest.fixture
def three_hosts(tmp_path: Path) -> Iterator[ThreeHosts]:
    revision = code_revision()
    ports = {name: free_port() for name in ("workstation", "g1-222", "g1-224")}

    def config(name: str, port: int) -> HostConfig:
        base = HostConfig(
            name=name,
            listen=f"tcp/127.0.0.1:{port}",
            autodiscovery=False,
            single_run=name != "workstation",
        )
        if name == "workstation":
            return base
        return base.model_copy(update={"connect": f"tcp/127.0.0.1:{ports['workstation']}"})

    daemons = {
        name: HostDaemon(
            config(name, port),
            host_id=f"{name}-id",
            revision=revision,
            log_root=tmp_path / name,
        )
        for name, port in ports.items()
    }
    with ExitStack() as stack:
        for daemon in daemons.values():
            stack.enter_context(daemon.serve())
        pool = ZenohSessionPool()
        stack.callback(pool.close_all)
        root = ZenohRPC(
            session_pool=pool,
            mode="client",
            connect=[daemons["workstation"].client_endpoint],
            multicast=False,
        )
        root.start()
        stack.callback(root.stop)
        descriptors = wait_for_hosts(root, set(daemons), timeout=20.0)
        yield ThreeHosts(root, descriptors, "workstation-id", daemons, tmp_path)


def _robot(host: str, record_dir: Path) -> Blueprint:
    ns = NAMESPACES[host]
    cfg = {"namespace": ns, "record_path": str(record_dir / f"{ns}.jsonl")}
    hosted = autoconnect(FakeExecution.blueprint(**cfg), FakeRelay.blueprint(**cfg))
    return (
        autoconnect(hosted.solidify().hosted(host=host), SonicNavigationSkills.blueprint())
        .solidify()
        .namespace(ns)
    )


@pytest.fixture
def toy_fleet(three_hosts: ThreeHosts, tmp_path: Path, mcp_port: int) -> Iterator[ToyFleet]:
    record_dir = tmp_path / "records"
    record_dir.mkdir()
    # The session's MCP port (dimos/conftest.py): MCPSERVER__PORT in the env beats a blueprint kwarg.
    port = mcp_port
    app = (
        autoconnect(
            *[_robot(host, record_dir) for host in NAMESPACES],
            McpServer.blueprint(host="127.0.0.1", port=port),
        )
        .solidify()
        .global_config(n_workers=1)
    )
    with deployed(
        app,
        three_hosts.root,
        run_id="fleet-toy-1",
        local_host_id=three_hosts.workstation_id,
        descriptors=three_hosts.descriptors,
    ) as placement:
        yield ToyFleet(f"http://127.0.0.1:{port}/mcp", dict(placement), three_hosts, record_dir)


# The sender's lazy DDS imports, minus the robot: the readers open and stay empty.
_SDK_TYPES = {
    "geometry_msgs": ("Quaternion_", "Vector3_"),
    "std_msgs": ("Header_",),
    "sensor_msgs": ("PointCloud2_",),
    "unitree_hg": ("LowState_",),
}
_STRUCT = (
    "@dataclass\nclass {name}(IdlStruct, typename='{package}.msg.dds_.{name}'):\n    x: int = 0\n"
)
_SDK_STUB = {
    "unitree_sdk2py/core/channel.py": "def ChannelFactoryInitialize(*args, **kwargs):\n    pass\n",
    **{
        f"unitree_sdk2py/idl/{package}/msg/dds_/__init__.py": (
            "from dataclasses import dataclass\nfrom cyclonedds.idl import IdlStruct\n\n"
            + "\n".join(_STRUCT.format(name=name, package=package) for name in names)
        )
        for package, names in _SDK_TYPES.items()
    },
}
_LOOPBACK_DDS = (
    "<CycloneDDS><Domain><General><Interfaces><NetworkInterface name='lo'/></Interfaces>"
    "<AllowMulticast>false</AllowMulticast></General></Domain></CycloneDDS>"
)
FLEET_ROBOTS = ("222", "224")


@dataclass
class FleetRuntime:
    hosts_file: Path
    native_stub: Path
    model_fixture: Path

    def profile(self, robot: str) -> dict[str, Any]:
        return dict(json.loads(self.hosts_file.read_text())[robot])

    def overrides(self, blueprint: Blueprint) -> dict[str, dict[str, Any]]:
        """Root overrides that swap native binaries and the LLM for stand-ins."""
        native = {"executable": str(self.native_stub), "build_command": None, "source_dir": None}
        values: dict[str, dict[str, Any]] = {}
        for atom in blueprint.active_blueprints:
            if atom.module in (PointLio, RayTracingVoxelMap):
                values[atom.name] = dict(native)
            elif atom.module is Agent:
                values[atom.name] = {"model_fixture": str(self.model_fixture)}
        return values


@pytest.fixture
def fleet_runtime(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> FleetRuntime:
    mount = torso_to_mid360()
    t, q = mount.translation, mount.rotation

    def endpoint() -> str:
        return f"tcp://127.0.0.1:{free_port()}"

    profiles = {
        robot: {
            "ip": f"192.168.0.{robot}",
            "peer_endpoint": endpoint(),
            "cloud_bind": endpoint(),
            "state_bind": endpoint(),
            "reference_bind": endpoint(),
            "feedback_endpoint": endpoint(),
            "network_interface": "lo",
            "dds_domain": 230,
            "journal_dir": str(tmp_path / f"journal-{robot}"),
            "torso_to_sensor": [t.x, t.y, t.z, q.x, q.y, q.z, q.w],
        }
        for robot in FLEET_ROBOTS
    }
    hosts_file = tmp_path / "hosts.json"
    hosts_file.write_text(json.dumps(profiles, indent=2))
    stubs = tmp_path / "stubs"
    for name, text in _SDK_STUB.items():
        (stubs / name).parent.mkdir(parents=True, exist_ok=True)
        (stubs / name).write_text(text)
    native = tmp_path / "native-stand-in"
    native.write_text("#!/bin/sh\nexec sleep 3600\n")
    native.chmod(0o755)
    model = tmp_path / "model.json"
    model.write_text(json.dumps({"responses": []}))

    monkeypatch.setenv(HOSTS_FILE_ENV, str(hosts_file))
    monkeypatch.setattr(
        global_config, "robot_ips", ",".join(f"192.168.0.{r}" for r in FLEET_ROBOTS)
    )
    # Spawned fragments start with this process's sys.path, and their workers with theirs.
    monkeypatch.syspath_prepend(str(stubs))
    monkeypatch.setenv("CYCLONEDDS_URI", _LOOPBACK_DDS)
    monkeypatch.delenv("RECORD", raising=False)
    return FleetRuntime(hosts_file, native, model)


def load_public_blueprint(name: str) -> MetaBlueprint:
    """A fresh import of a fleet blueprint file, so it reads this test's ROBOT_IPS and hosts file."""
    path = Path(__file__).parent / "blueprints" / "navigation" / f"{name}.py"
    spec = importlib.util.spec_from_file_location(f"_fresh_{name}", path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    blueprint: MetaBlueprint = getattr(module, name)
    return blueprint


# ---------------------------------------------------------------- fleet dance (motion executor)

DANCE_FAST: dict[str, Any] = dict(
    hold_s=1.5, return_s=0.4, settle_s=0.2, confirm_s=0.6, music_iface="test0"
)
DANCE_RUN = "fleet-dance-1"


@dataclass
class DanceFleet:
    mcp_url: str
    placement: dict[str, str]  # module -> Host name
    hosts: ThreeHosts
    deploys: dict[str, FakeDeploy]  # robot id -> its fake stock deploy
    local_urls: dict[str, str]  # robot id -> the executor's local control endpoint
    kits: dict[str, Path]  # robot id -> its own dance kit
    switches: dict[str, Path]  # robot id -> its sim test switch file

    def local(self, robot: str, action: str) -> str:
        reply = requests.post(self.local_urls[robot] + action, timeout=10)
        reply.raise_for_status()
        return str(reply.json()["text"])

    def status(self, robot: str) -> dict[str, Any]:
        reply = requests.get(self.local_urls[robot] + "/status", timeout=10)
        reply.raise_for_status()
        body: dict[str, Any] = reply.json()
        return body

    def engage(self, robot: str) -> None:
        deadline = time.monotonic() + 30.0
        while True:
            try:
                if self.local(robot, "/engage").startswith("Engaged"):
                    return
            except requests.RequestException:
                pass
            assert time.monotonic() < deadline, f"robot {robot} never engaged"
            time.sleep(0.2)

    def switch(self, robot: str, **values: Any) -> None:
        self.switches[robot].write_text(json.dumps(values))

    def fleet(self, method: str, *args: Any, timeout: float = 30.0) -> Any:
        """Call a SonicMotionFleet RPC (the page's calls) from this test process."""
        name = f"runs/{DANCE_RUN}/hosts/{self.hosts.workstation_id}/modules/sonicmotionfleet"
        result, unsubscribe = self.hosts.root.call_sync(
            f"{name}/{method}", (args, {}), rpc_timeout=timeout
        )
        unsubscribe()
        return result


@pytest.fixture
def dance_overrides() -> dict[str, dict[str, Any]]:
    """Per robot executor config overrides; a test parametrizes this fixture to change it."""
    return {}


@pytest.fixture
def dance_extra() -> tuple[Any, ...]:
    """More blueprints on the workstation (the page test overrides this)."""
    return ()


@pytest.fixture
def dance_robot_ids() -> tuple[str, ...]:
    return FLEET_ROBOTS


@pytest.fixture
def dance_fleet(
    three_hosts: ThreeHosts,
    tmp_path: Path,
    mcp_port: int,
    monkeypatch: pytest.MonkeyPatch,
    dance_overrides: dict[str, dict[str, Any]],
    dance_robot_ids: tuple[str, ...],
    dance_extra: tuple[Any, ...],
) -> Iterator[DanceFleet]:
    """Per robot a fake stock deploy (in this process), its own kit and test switch file, and
    its executor hosted on the robot's stand-in Host; the skills, the fleet module and one
    McpServer on the workstation. Simulation is on (the test switches need it)."""
    robots = dance_robot_ids
    kits = {}
    for robot in robots:
        (tmp_path / f"kit-{robot}").mkdir()
        kits[robot] = _make_kit(tmp_path / f"kit-{robot}")
    switches = {robot: tmp_path / f"switches-{robot}.json" for robot in robots}
    for path in switches.values():
        path.write_text("{}")
    deploys = {robot: FakeDeploy() for robot in robots}
    local_ports = {robot: free_port() for robot in robots}
    profiles = {
        robot: {
            "ip": f"192.168.0.{robot}",
            "kit_dir": str(kits[robot]),
            "reference_port": deploys[robot].reference_port,
            "feedback_endpoint": deploys[robot].endpoint,
            "local_control_port": local_ports[robot],
        }
        for robot in robots
    }
    hosts_file = tmp_path / "dance-hosts.json"
    hosts_file.write_text(json.dumps(profiles, indent=2))
    monkeypatch.setenv(HOSTS_FILE_ENV, str(hosts_file))
    monkeypatch.setattr(global_config, "simulation", "mujoco")
    g = global_config.model_copy(update={"robot_ips": ",".join(f"192.168.0.{r}" for r in robots)})
    app = (
        autoconnect(
            dance_fleet_parts(g), McpServer.blueprint(host="127.0.0.1", port=mcp_port), *dance_extra
        )
        .placement_validators(validate_dance_fleet_placement)
        .validators(validate_dance_fleet)
        .solidify()
        .global_config(n_workers=1)
    )
    overrides = {
        f"g1_{robot}/sonicmotionexecutor": {
            **DANCE_FAST,
            "sync_test_switches": str(switches[robot]),
            **dance_overrides.get(robot, {}),
        }
        for robot in robots
    }
    try:
        with deployed(
            app,
            three_hosts.root,
            run_id=DANCE_RUN,
            local_host_id=three_hosts.workstation_id,
            descriptors=three_hosts.descriptors,
            overrides=overrides,
            global_overrides={"simulation": "mujoco"},
        ) as placement:
            fleet = DanceFleet(
                f"http://127.0.0.1:{mcp_port}/mcp",
                dict(placement),
                three_hosts,
                deploys,
                {r: f"http://127.0.0.1:{p}" for r, p in local_ports.items()},
                kits,
                switches,
            )
            for robot in robots:
                fleet.engage(robot)
            yield fleet
    finally:
        for d in deploys.values():
            d.close()
