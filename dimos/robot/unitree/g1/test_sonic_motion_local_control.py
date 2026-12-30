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

"""The motion executor's local control endpoint and the reference port rule (fleet motion design
6.8, 6.9; plan Task 6A)."""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
import socket
import threading
import time
from typing import Any

import pytest
import requests
import zmq

from dimos.core.global_config import GlobalConfig
from dimos.robot.unitree.g1.sonic_motion_player import SonicMotionExecutor
from dimos.robot.unitree.g1.sonic_test_support import WAIT_S, wait_until
from dimos.robot.unitree.g1.test_sonic_motion_executor import _ended, _phase_is
from dimos.robot.unitree.g1.test_sonic_motion_player import (
    FAST,
    FakeDeploy,
    _assert_safe_ending,
    _free_port,
    _kind,
    _make_kit,
)


@pytest.fixture
def kit(tmp_path: Path) -> Path:
    return _make_kit(tmp_path)


@pytest.fixture
def deploy() -> Iterator[FakeDeploy]:
    d = FakeDeploy()
    yield d
    d.close()


@contextmanager
def _local(kit: Path, deploy: FakeDeploy) -> Iterator[tuple[SonicMotionExecutor, str]]:
    port = _free_port()
    executor = SonicMotionExecutor(
        kit_dir=kit,
        reference_port=deploy.reference_port,
        feedback_endpoint=deploy.endpoint,
        local_control_port=port,
        **FAST,
    )
    executor.start()
    url = f"http://127.0.0.1:{port}"
    try:
        wait_until(executor._fresh)
        time.sleep(0.2)  # ZMQ slow joiner
        wait_until(lambda: _post(url, "/engage").startswith("Engaged"))
        yield executor, url
    finally:
        executor.stop()


def _post(url: str, path: str) -> str:
    reply = requests.post(url + path, timeout=5)
    reply.raise_for_status()
    return str(reply.json()["text"])


def _status(url: str) -> dict[str, Any]:
    reply = requests.get(url + "/status", timeout=5)
    reply.raise_for_status()
    body: dict[str, Any] = reply.json()
    return body


def test_engage_through_the_endpoint_only(kit: Path, deploy: FakeDeploy) -> None:
    with _local(kit, deploy) as (executor, url):
        assert executor.get_motion_status()["engaged"]
        assert not hasattr(SonicMotionExecutor, "engage")
        assert not hasattr(SonicMotionExecutor, "disengage")
        assert _post(url, "/disengage").startswith("Disengaged")
        assert not executor.get_motion_status()["engaged"]


def test_local_stop_needs_no_rpc(kit: Path, deploy: FakeDeploy) -> None:
    with _local(kit, deploy) as (executor, url):
        executor.play("lean", music=False)
        wait_until(lambda: _phase_is(executor, "play"))
        assert "returns to the start pose" in _post(url, "/stop")
        assert _status(url)["leaving"] == "stopped_local"
        last = _ended(executor)
    assert last["end_reason"] == "stopped_local" and last["confirmed"], last
    _assert_safe_ending(deploy.log)


def test_local_freeze_ends_the_run_as_local(kit: Path, deploy: FakeDeploy) -> None:
    with _local(kit, deploy) as (executor, url):
        executor.play("wave", music=False)
        wait_until(lambda: _phase_is(executor, "play"))
        _post(url, "/freeze")
        last = _ended(executor)
    assert last["end_reason"] == "stopped_local", last


def test_local_pause_then_stop(kit: Path, deploy: FakeDeploy) -> None:
    with _local(kit, deploy) as (executor, url):
        executor.play("wave", music=False)
        wait_until(lambda: _phase_is(executor, "play"))
        _post(url, "/pause")
        wait_until(lambda: _phase_is(executor, "paused"))
        assert _status(url)["state"] == "paused"
        _post(url, "/stop")
        last = _ended(executor)
    assert last["end_reason"] == "stopped_local", last


def test_status_and_refused_requests_change_nothing(kit: Path, deploy: FakeDeploy) -> None:
    with _local(kit, deploy) as (executor, url):
        for _ in range(20):
            assert _status(url)["state"] == "idle"
        assert _post(url, "/pause") == "No motion is running."
        assert _post(url, "/stop") == "No motion is running."
        executor.play("wave", music=False)
        wait_until(lambda: _phase_is(executor, "play"))
        before = executor._run
        assert _post(url, "/engage") == "A motion is running; nothing sent."
        assert _post(url, "/disengage") == "A motion is running; stop it first. Nothing sent."
        for _ in range(20):
            _status(url)
        status = executor.get_motion_status()
        assert executor._run is before and status["leaving"] == "" and not status["detached"]
        assert _phase_is(executor, "play")
        executor.stop_motion()
        _ended(executor)


def test_unknown_route_is_404(kit: Path, deploy: FakeDeploy) -> None:
    with _local(kit, deploy) as (_, url):
        assert requests.post(url + "/play", timeout=5).status_code == 404
        assert requests.get(url + "/stop", timeout=5).status_code == 404


def test_endpoint_refuses_other_addresses(kit: Path, deploy: FakeDeploy) -> None:
    """Bound to 127.0.0.1 alone: another address of this machine gets no answer."""
    with _local(kit, deploy) as (_, url):
        port = int(url.rsplit(":", 1)[1])
        with pytest.raises(requests.ConnectionError):
            requests.get(f"http://127.0.0.2:{port}/status", timeout=2)


def test_endpoint_closes_with_the_module(kit: Path, deploy: FakeDeploy) -> None:
    with _local(kit, deploy) as (_, url):
        assert _status(url)["engaged"]
    with pytest.raises(requests.ConnectionError):
        requests.get(url + "/status", timeout=2)


def test_bind_conflict_fails_start_and_sends_nothing(kit: Path, deploy: FakeDeploy) -> None:
    ctx = zmq.Context()
    holder = ctx.socket(zmq.PUB)
    holder.bind(f"tcp://*:{deploy.reference_port}")  # navigation or another player owns it
    try:
        executor = SonicMotionExecutor(
            kit_dir=kit,
            reference_port=deploy.reference_port,
            feedback_endpoint=deploy.endpoint,
            **FAST,
        )
        with pytest.raises(RuntimeError, match="is held by another program"):
            executor.start()
        assert executor._tx is None and executor._pub is None
        executor.stop()
        time.sleep(0.3)
        assert deploy.log == []  # the deploy's SUB got nothing from anyone
    finally:
        holder.close(linger=0)
        ctx.term()


def test_local_stop_without_the_workstation(kit: Path, deploy: FakeDeploy) -> None:
    """No root, no RPC, no heartbeat in this process at all: only the loopback call ends it."""
    with _local(kit, deploy) as (executor, url):
        executor.play("lean", music=False)
        wait_until(lambda: _phase_is(executor, "play"))
        run = executor._run
        assert run is not None
        _post(url, "/stop")
        wait_until(lambda: run.reported.is_set(), WAIT_S)
    assert any(_kind(p) == "pose" for _, p in deploy.log)
    _assert_safe_ending(deploy.log)


def test_local_port_taken_start_fails_cleanly_and_can_start_again(
    kit: Path, deploy: FakeDeploy, mocker: Any
) -> None:
    unsubscribe = mocker.Mock()
    subscribe = mocker.patch(
        "dimos.robot.unitree.g1.sonic_motion_player.subscribe_root_heartbeat",
        return_value=unsubscribe,
    )
    port = _free_port()
    config: dict[str, Any] = dict(
        kit_dir=kit,
        reference_port=deploy.reference_port,
        feedback_endpoint=deploy.endpoint,
        local_control_port=port,
        require_root_heartbeat=True,
        g=GlobalConfig(zenoh_domain="run-1"),
        **FAST,
    )
    holder = socket.socket()
    holder.bind(("127.0.0.1", port))
    holder.listen()
    failed = SonicMotionExecutor(**config)
    try:
        with pytest.raises(OSError):
            failed.start()
        assert subscribe.call_count == 1 and unsubscribe.call_count == 1  # subscription dropped
        assert failed._tx is None and failed._rx is None and failed._ctx is None
        # None of the executor's own threads is left (the module's RPC threads are the
        # framework's and end with stop() below).
        assert not {"motion-local", "motion-rx", "motion-tx"} & {
            t.name for t in threading.enumerate()
        }
        probe = zmq.Context()  # the reference port was never taken
        pub = probe.socket(zmq.PUB)
        pub.bind(f"tcp://*:{deploy.reference_port}")
        pub.close(linger=0)
        probe.term()
        assert deploy.log == []
    finally:
        failed.stop()
        holder.close()
    again = SonicMotionExecutor(**config)
    again.start()
    try:
        url = f"http://127.0.0.1:{port}"
        wait_until(again._fresh)
        time.sleep(0.2)
        wait_until(lambda: _post(url, "/engage").startswith("Engaged"))
    finally:
        again.stop()
