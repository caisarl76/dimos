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

"""Fleet motion design 6.1, step P0.5: one workstation module reaches the module of one type in
each robot namespace, each on its own Host. Identity, isolation, lifecycle, and the measured
behavior of a call timeout."""

from __future__ import annotations

from collections.abc import Callable, Iterator
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
import json
import os
from pathlib import Path
import time
from typing import Any

import pytest

from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect
from dimos.hosted.deploy import deployed
from dimos.robot.unitree.g1.fleet_rpc_reach_test_support import Caller, Echo
from dimos.robot.unitree.g1.fleet_test_support import (  # noqa: F401  (fixtures)
    NAMESPACES,
    ThreeHosts,
    three_hosts,
)
from dimos.robot.unitree.g1.test_fleet_cross_host_skills import _rpc, mcp_call

RUN_ID = "fleet-reach-1"
ROBOTS = {"222": "g1-222", "224": "g1-224"}  # robot id -> Host name


@dataclass
class ReachFleet:
    url: str
    hosts: ThreeHosts
    markers: Path
    pool: ThreadPoolExecutor

    def ask(
        self,
        robot_id: str,
        method: str,
        seconds: float = 0.0,
        timeout: float = 5.0,
        token: str = "",
    ) -> Any:
        reply = mcp_call(
            self.url,
            "ask",
            robot_id=robot_id,
            method=method,
            seconds=seconds,
            timeout=timeout,
            token=token,
        )
        return json.loads(reply)

    def ask_async(self, *args: Any, **kwargs: Any) -> Future[Any]:
        return self.pool.submit(self.ask, *args, **kwargs)

    def marker(self, robot_id: str, name: str) -> Path:
        return self.markers / f"{NAMESPACES[ROBOTS[robot_id]]}.{name}"

    def stop_host_fragment(self, robot_id: str) -> None:
        self.hosts.daemons[ROBOTS[robot_id]].stop(RUN_ID)


def wait_until(condition: Callable[[], bool], timeout: float) -> None:
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, "condition not met in time"
        time.sleep(0.01)


def _alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    return True


@pytest.fixture
def reach_fleet(three_hosts: ThreeHosts, tmp_path: Path, mcp_port: int) -> Iterator[ReachFleet]:
    markers = tmp_path / "markers"
    markers.mkdir()
    robots = [
        Echo.blueprint(namespace=NAMESPACES[host], marker_dir=str(markers))
        .hosted(host=host)
        .namespace(NAMESPACES[host])
        for host in ROBOTS.values()
    ]
    app = (
        autoconnect(
            *robots,
            Caller.blueprint(robot_ids=list(ROBOTS)),
            McpServer.blueprint(host="127.0.0.1", port=mcp_port),
        )
        .remappings(
            [
                (Caller, f"_echo_{slot}", f"{NAMESPACES[host]}/echo")
                for slot, host in enumerate(ROBOTS.values())
            ]
        )
        .solidify()
        .global_config(n_workers=1)
    )
    url = f"http://127.0.0.1:{mcp_port}/mcp"
    with ThreadPoolExecutor(max_workers=4) as pool:
        with deployed_app(app, three_hosts) as placement:
            assert placement["g1_222/echo"] == "g1-222" and placement["g1_224/echo"] == "g1-224"
            assert placement["caller"] == "workstation"
            wait_until(lambda: _has_tool(url, "ask"), timeout=30.0)
            yield ReachFleet(url, three_hosts, markers, pool)


def deployed_app(app: Any, hosts: ThreeHosts) -> Any:
    return deployed(
        app,
        hosts.root,
        run_id=RUN_ID,
        local_host_id=hosts.workstation_id,
        descriptors=hosts.descriptors,
    )


def _has_tool(url: str, name: str) -> bool:
    try:
        return name in {tool["name"] for tool in _rpc(url, "tools/list")["tools"]}
    except Exception:
        return False


def test_identity(reach_fleet: ReachFleet) -> None:
    for _ in range(3):
        assert reach_fleet.ask("222", "who")["result"] == "g1_222"
        assert reach_fleet.ask("224", "who")["result"] == "g1_224"


def test_slow_instance_does_not_delay_the_other(reach_fleet: ReachFleet) -> None:
    slow = reach_fleet.ask_async("222", "slow", seconds=2.0)
    wait_until(reach_fleet.marker("222", "slow_started").exists, timeout=3.0)
    reply = reach_fleet.ask("224", "who")
    assert reply["result"] == "g1_224"
    assert reply["elapsed_s"] < 0.3
    assert not slow.done() and not reach_fleet.marker("222", "slow_done").exists()
    assert slow.result(timeout=10)["result"] == "slow:g1_222"


def test_stopped_host_fails_fast_and_alone(reach_fleet: ReachFleet) -> None:
    assert reach_fleet.ask("222", "who")["result"] == "g1_222"
    reach_fleet.stop_host_fragment("222")
    assert reach_fleet.ask("224", "who")["result"] == "g1_224"
    reply = reach_fleet.ask("222", "who", timeout=1.0)
    assert reply["error"] == "TimeoutError"
    assert reply["elapsed_s"] < 1.5
    assert reach_fleet.ask("224", "who")["elapsed_s"] < 0.3


def test_call_timeout_behavior(reach_fleet: ReachFleet) -> None:
    """Measured for the plan's lease numbers (printed with -s; only the first is a limit)."""
    slow = reach_fleet.ask_async("222", "slow", seconds=2.0, timeout=0.3)
    wait_until(reach_fleet.marker("222", "slow_started").exists, timeout=3.0)
    # A second call to the same instance while its handler is busy.
    second = reach_fleet.ask("222", "who", timeout=3.0)
    assert second["result"] == "g1_222"
    assert second["elapsed_s"] < 0.3
    assert not reach_fleet.marker("222", "slow_done").exists()  # returned before the handler ended
    first = slow.result(timeout=10)
    assert first["error"] == "TimeoutError"
    assert 0.2 <= first["elapsed_s"] <= 0.4
    # After the abandoned handler ended: the late answer must not reach a later call.
    wait_until(reach_fleet.marker("222", "slow_done").exists, timeout=5.0)
    later = reach_fleet.ask("222", "who")
    assert later["result"] == "g1_222"
    print(
        "\nMEASURED "
        + json.dumps(
            {
                "timeout_0.3_returned_after_s": round(first["elapsed_s"], 3),
                "second_call_same_instance": second,
                "call_after_abandoned": later,
            }
        )
    )


def test_late_answer_never_reaches_another_call(reach_fleet: ReachFleet) -> None:
    """Calls with their own tokens run while an abandoned call's late answer comes back."""
    for attempt in range(3):
        reach_fleet.marker("222", "slow_done").unlink(missing_ok=True)
        reach_fleet.marker("222", "slow_started").unlink(missing_ok=True)
        slow = reach_fleet.ask_async("222", "slow", seconds=0.6, timeout=0.3)
        wait_until(reach_fleet.marker("222", "slow_started").exists, timeout=3.0)
        replies = []
        # From before the timeout to well after the late answer (handler ends at 0.6 s).
        deadline = time.monotonic() + 1.2
        n = 0
        while time.monotonic() < deadline:
            token = f"{attempt}-{n}"
            replies.append((token, reach_fleet.ask("222", "tag", token=token)))
            n += 1
        assert slow.result(timeout=5)["error"] == "TimeoutError"
        assert reach_fleet.marker("222", "slow_done").exists()  # the late answer was sent
        assert n >= 10
        for token, reply in replies:
            assert reply.get("result") == f"tag:g1_222:{token}", (token, reply)


def test_timeouts_leave_nothing_behind(reach_fleet: ReachFleet) -> None:
    """Plan Task 9 Step 0 (a): 100 timed-out calls, then 100 good ones, on one proxy."""
    reply = json.loads(
        mcp_call(reach_fleet.url, "ask_many", robot_id="222", n=100, seconds=0.05, timeout=0.01)
    )
    print("\nMEASURED " + json.dumps(reply))
    assert reply["timeouts"] >= 90, reply
    assert reply["pending_after"] == reply["pending_before"] == 0, reply
    assert reply["threads_after"] <= reply["threads_before"] + 2, reply


def test_run_stops_cleanly(three_hosts: ThreeHosts, tmp_path: Path, mcp_port: int) -> None:
    gen = reach_fleet.__wrapped__(three_hosts, tmp_path, mcp_port)  # type: ignore[attr-defined]
    fleet = next(gen)
    pids = [int(fleet.marker(robot, "pid").read_text()) for robot in ROBOTS]
    assert all(_alive(pid) for pid in pids)
    t0 = time.monotonic()
    with pytest.raises(StopIteration):
        next(gen)
    assert time.monotonic() - t0 < 60.0
    wait_until(lambda: not any(_alive(pid) for pid in pids), timeout=15.0)
