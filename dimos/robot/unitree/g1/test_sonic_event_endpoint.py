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

from collections.abc import Iterator
import json
import os
from pathlib import Path
import socket
import threading
import time
from typing import Any

import pytest
import requests

from dimos.robot.unitree.g1.sonic_event_endpoint import (
    _start_ticks,
    read_show_state,
    serve_event,
    write_show_state,
)
from dimos.robot.unitree.g1.sonic_motion_player import SonicMotionExecutor
from dimos.robot.unitree.g1.sonic_test_support import wait_until
from dimos.robot.unitree.g1.test_sonic_motion_player import (
    FAST,
    FakeDeploy,
    _free_port,
    _make_kit,
)

RUN = "0123456789abcdef0123456789abcdef"


class FakeExecutor:
    """Records the calls; answers like the Executor."""

    def __init__(self) -> None:
        self.calls: list[tuple[str, tuple[Any, ...]]] = []

    def _record(self, name: str, *args: Any) -> dict[str, Any]:
        self.calls.append((name, args))
        return {"ok": True, "text": name}

    def clock_probe(self) -> dict[str, float]:
        self.calls.append(("clock_probe", ()))
        return {"wall_s": 1.0, "mono_s": 2.0}

    def _status(self) -> dict[str, Any]:
        return {"state": "idle"}

    def sync_prepare(self, run_id: str, name: str, music: bool, start_wall_s: float) -> Any:
        return self._record("sync_prepare", run_id, name, music, start_wall_s)

    def sync_commit(self, run_id: str) -> Any:
        return self._record("sync_commit", run_id)

    def sync_cancel(self, run_id: str) -> Any:
        return self._record("sync_cancel", run_id)

    def sync_keepalive(self, run_id: str) -> Any:
        return self._record("sync_keepalive", run_id)

    def sync_release(self, run_id: str) -> Any:
        return self._record("sync_release", run_id)

    def stop_run(self, run_id: str) -> Any:
        return self._record("stop_run", run_id)


def _serve(
    allowed: str = "127.0.0.1", show: Path | None = None
) -> Iterator[tuple[FakeExecutor, str]]:
    ex = FakeExecutor()
    port = _free_port()
    close = serve_event(ex, "127.0.0.1", port, allowed, show)  # type: ignore[arg-type]
    try:
        yield ex, f"http://127.0.0.1:{port}"
    finally:
        close()


@pytest.fixture
def served() -> Iterator[tuple[FakeExecutor, str]]:
    yield from _serve()


def test_prepare_passes_the_arguments(served: tuple[FakeExecutor, str]) -> None:
    ex, url = served
    body = {"run_id": RUN, "name": "bad_hit", "music": True, "start_wall_s": 1234.5}
    reply = requests.post(url + "/prepare", json=body, timeout=5)
    assert reply.status_code == 200 and reply.json()["text"] == "sync_prepare"
    assert ex.calls == [("sync_prepare", (RUN, "bad_hit", True, 1234.5))]


@pytest.mark.parametrize(
    "path,name", [("/commit", "sync_commit"), ("/cancel", "sync_cancel"),
                  ("/keepalive", "sync_keepalive"), ("/release", "sync_release"),
                  ("/stop_run", "stop_run")]
)  # fmt: skip
def test_run_scoped_calls(served: tuple[FakeExecutor, str], path: str, name: str) -> None:
    ex, url = served
    reply = requests.post(url + path, json={"run_id": RUN}, timeout=5)
    assert reply.status_code == 200
    assert ex.calls == [(name, (RUN,))]


def test_clock_and_status(served: tuple[FakeExecutor, str]) -> None:
    _, url = served
    assert requests.get(url + "/clock", timeout=5).json() == {"wall_s": 1.0, "mono_s": 2.0}
    status = requests.get(url + "/status", timeout=5).json()
    assert status["state"] == "idle"
    assert status["show"]["state"] == "SHOW_UNKNOWN"  # no show state file configured


def test_other_address_is_refused() -> None:
    for ex, url in _serve(allowed="10.9.9.9"):
        reply = requests.post(url + "/commit", json={"run_id": RUN}, timeout=5)
        assert reply.status_code == 403
        assert requests.get(url + "/status", timeout=5).status_code == 403
        assert ex.calls == []


@pytest.mark.parametrize("path", ["/engage", "/disengage", "/play", "/walk", "/stop", "/nothing"])
def test_only_the_event_paths(served: tuple[FakeExecutor, str], path: str) -> None:
    ex, url = served
    assert requests.post(url + path, json={"run_id": RUN}, timeout=5).status_code == 404
    assert ex.calls == []


@pytest.mark.parametrize(
    "body",
    [
        {"run_id": RUN, "name": "bad_hit", "music": True, "start_wall_s": float("nan")},
        {"run_id": RUN, "name": "bad_hit", "music": True, "start_wall_s": "1"},
        {"run_id": RUN, "name": "../x", "music": True, "start_wall_s": 1.0},
        {"run_id": RUN, "name": "bad_hit", "music": 1, "start_wall_s": 1.0},
        {"run_id": "short", "name": "bad_hit", "music": True, "start_wall_s": 1.0},
        {"run_id": RUN, "name": "bad_hit", "music": True},
        {"run_id": RUN, "name": "bad_hit", "music": True, "start_wall_s": 1.0, "x": 1},
        {"run_id": RUN, "name": "bad_hit", "music": True, "start_wall_s": -1.0},
        {"run_id": RUN, "name": "bad_hit", "music": True, "start_wall_s": 0},
        {"run_id": RUN, "name": "bad_hit", "music": True, "start_wall_s": float("inf")},
    ],
)
def test_bad_prepare_is_refused(served: tuple[FakeExecutor, str], body: dict[str, Any]) -> None:
    ex, url = served
    data = json.dumps(body, allow_nan=True)
    reply = requests.post(url + "/prepare", data=data, timeout=5)
    assert reply.status_code == 400
    assert ex.calls == []


def test_bad_bodies_are_refused(served: tuple[FakeExecutor, str]) -> None:
    ex, url = served
    for data in ["not json", "[1]", json.dumps({"run_id": RUN, "pad": "x" * 5000})]:
        assert requests.post(url + "/commit", data=data, timeout=5).status_code == 400
    assert ex.calls == []


def test_an_executor_error_is_a_500(served: tuple[FakeExecutor, str]) -> None:
    ex, url = served

    def boom(run_id: str) -> Any:
        raise RuntimeError("dropped")

    ex.sync_commit = boom  # type: ignore[method-assign]
    reply = requests.post(url + "/commit", json={"run_id": RUN}, timeout=5)
    assert reply.status_code == 500 and "dropped" in reply.json()["text"]


def _raw(path: Path, **over: Any) -> None:
    body = {"state": "SHOW_WAITING", "pid": os.getpid(), "pid_start": _start_ticks(os.getpid()),
            "mono_s": time.monotonic()}  # fmt: skip
    body.update(over)
    path.write_text(json.dumps(body))


def test_read_show_state(tmp_path: Path) -> None:
    path = tmp_path / "show.json"
    assert read_show_state(None)["state"] == "SHOW_UNKNOWN"
    assert read_show_state(path)["state"] == "SHOW_UNKNOWN"  # no file
    path.write_text("{")
    assert read_show_state(path)["state"] == "SHOW_UNKNOWN"  # broken
    write_show_state(path, "SHOW_WAITING")
    assert read_show_state(path) == {"state": "SHOW_WAITING", "why": ""}
    write_show_state(path, "SHOW_RUNNING")
    assert read_show_state(path)["state"] == "SHOW_RUNNING"
    with pytest.raises(ValueError):
        write_show_state(path, "SHOW_DANCING")


@pytest.mark.parametrize(
    "over",
    [
        {"mono_s": time.monotonic() - 5.0},  # stale
        {"mono_s": time.monotonic() + 60.0},  # from the future
        {"mono_s": float("nan")},
        {"mono_s": "1"},
        {"pid": 0},
        {"pid": -5},
        {"pid": True},
        {"pid": 2**22 + 12345},  # no such process
        {"pid_start": 1},  # same pid, another process (reused pid)
        {"state": "SHOW_DANCING"},
    ],
)
def test_read_show_state_refuses(tmp_path: Path, over: dict[str, Any]) -> None:
    path = tmp_path / "show.json"
    _raw(path, **over)
    assert read_show_state(path)["state"] == "SHOW_UNKNOWN"


def test_status_reports_the_show_file(tmp_path: Path) -> None:
    path = tmp_path / "show.json"
    write_show_state(path, "SHOW_WAIT_REQUESTED")
    for _, url in _serve(show=path):
        status = requests.get(url + "/status", timeout=5).json()
        assert status["show"]["state"] == "SHOW_WAIT_REQUESTED"


@pytest.mark.parametrize(
    ("bind", "allowed"),
    [("0.0.0.0", "127.0.0.1"), ("::", "127.0.0.1"), ("", "127.0.0.1"), ("*", "127.0.0.1"),
     ("127.0.0.1", "0.0.0.0"), ("127.0.0.1", "192.168.0.0/24"), ("127.0.0.1", "ws")],
)  # fmt: skip
def test_addresses_must_be_one_host(bind: str, allowed: str) -> None:
    with pytest.raises(ValueError):
        serve_event(FakeExecutor(), bind, _free_port(), allowed, None)  # type: ignore[arg-type]


def test_a_stalled_client_is_dropped_and_others_go_on() -> None:
    ex = FakeExecutor()
    port = _free_port()
    close = serve_event(ex, "127.0.0.1", port, "127.0.0.1", None, request_timeout_s=0.5)  # type: ignore[arg-type]
    try:
        stalled = socket.create_connection(("127.0.0.1", port), timeout=5)
        stalled.sendall(b"POST /commit HTTP/1.1\r\nContent-Length: 100\r\n\r\n{")
        url = f"http://127.0.0.1:{port}"
        assert requests.get(url + "/clock", timeout=2).status_code == 200  # not blocked
        stalled.settimeout(3.0)
        t0 = time.monotonic()
        try:
            closed = stalled.recv(1024) == b""  # the server drops it after 0.5 s
        except ConnectionResetError:
            closed = True
        assert closed and time.monotonic() - t0 < 2.0
        stalled.close()
        assert ("sync_commit", (RUN,)) not in ex.calls
    finally:
        close()


# ------------------------------------------------------------- with the real Executor


def _config(tmp_path: Path, deploy: FakeDeploy, port: int) -> dict[str, Any]:
    return dict(
        kit_dir=_make_kit(tmp_path),
        reference_port=deploy.reference_port,
        feedback_endpoint=deploy.endpoint,
        event_bind="127.0.0.1",
        event_port=port,
        event_allowed_ip="127.0.0.1",
        **FAST,
    )


def test_executor_serves_the_event_endpoint(tmp_path: Path) -> None:
    deploy = FakeDeploy()
    port = _free_port()
    executor = SonicMotionExecutor(**_config(tmp_path, deploy, port))
    executor.start()
    try:
        url = f"http://127.0.0.1:{port}"
        wait_until(executor._fresh)
        status = requests.get(url + "/status", timeout=5).json()
        assert status["state"] == "idle" and status["show"]["state"] == "SHOW_UNKNOWN"
        assert set(requests.get(url + "/clock", timeout=5).json()) == {"wall_s", "mono_s"}
        reply = requests.post(url + "/stop_run", json={"run_id": RUN}, timeout=5)
        assert reply.status_code == 200
    finally:
        executor.stop()
        deploy.close()
    with pytest.raises(OSError):  # closed with the module
        socket.create_connection(("127.0.0.1", port), timeout=1).close()


def test_event_endpoint_needs_an_allowed_address(tmp_path: Path) -> None:
    deploy = FakeDeploy()
    config = _config(tmp_path, deploy, _free_port())
    config["event_allowed_ip"] = None
    executor = SonicMotionExecutor(**config)
    try:
        with pytest.raises(ValueError):
            executor.start()
        assert executor._ctx is None and deploy.log == []
    finally:
        executor.stop()
        deploy.close()


def test_taken_event_port_fails_the_start_and_cleans_up(tmp_path: Path) -> None:
    deploy = FakeDeploy()
    port = _free_port()
    config = _config(tmp_path, deploy, port)
    holder = socket.socket()
    holder.bind(("127.0.0.1", port))
    holder.listen()
    failed = SonicMotionExecutor(**config)
    try:
        with pytest.raises(OSError):
            failed.start()
        assert failed._tx is None and failed._rx is None and failed._ctx is None
        assert not {"motion-event", "motion-rx", "motion-tx"} & {
            t.name for t in threading.enumerate()
        }
        assert deploy.log == []
    finally:
        failed.stop()
        holder.close()
    again = SonicMotionExecutor(**config)
    again.start()
    try:
        url = f"http://127.0.0.1:{port}"
        assert requests.get(url + "/status", timeout=5).status_code == 200
    finally:
        again.stop()
        deploy.close()
