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
beside one McpServer). Import both into a conftest or test module.
"""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import ExitStack
from dataclasses import dataclass
import json
from pathlib import Path
import socket
from typing import Any

import pytest

from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import Blueprint, autoconnect
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.hosted.config import HostConfig
from dimos.hosted.daemon import HostDaemon
from dimos.hosted.deploy import deployed, wait_for_hosts
from dimos.hosted.machine import code_revision
from dimos.hosted.protocol import HostDescriptor
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.protocol.rpc.zenohrpc import ZenohRPC
from dimos.protocol.service.zenohservice import ZenohSessionPool
from dimos.robot.unitree.g1.sonic_navigation_skills import SonicNavigationSkills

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
