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

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import socket
import sys
import threading
from typing import Any

import pytest

from dimos.robot.unitree.g1 import sonic_dance_keys
from dimos.robot.unitree.g1.sonic_dance_keys import Console


class _FakeEndpoint:
    """Real loopback server on a free port; records (method, path) of every request."""

    def __init__(self) -> None:
        self.requests: list[tuple[str, str]] = []
        fake = self

        class Handler(BaseHTTPRequestHandler):
            def _reply(self) -> None:
                fake.requests.append((self.command, self.path))
                data = json.dumps({"text": f"ok {self.path}"}).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self) -> None:
                self._reply()

            def do_POST(self) -> None:
                self._reply()

            def log_message(self, *args: Any) -> None:
                pass

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.url = f"http://127.0.0.1:{self.server.server_address[1]}"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self) -> None:
        self.server.shutdown()
        self.server.server_close()


@pytest.fixture
def endpoint() -> Any:
    fake = _FakeEndpoint()
    yield fake
    fake.close()


def _press(console: Console, ch: str) -> None:
    thread = console.press(ch)
    if thread is not None:
        thread.join(5)


@pytest.mark.parametrize(
    ("key", "route", "tool"),
    [
        ("p", "/pause", "pause_motion"),
        ("i", "/stop", "stop_motion"),
        ("f", "/freeze", "freeze_motion"),
    ],
)
def test_each_key_posts_its_route_once_and_prints_tool_and_text(
    endpoint: _FakeEndpoint, key: str, route: str, tool: str
) -> None:
    lines: list[str] = []
    console = Console(endpoint.url, out=lines.append, freeze=True, local=True)
    _press(console, key)
    assert endpoint.requests == [("POST", route)]
    assert f" {key} -> {tool}: ok {route} (" in lines[0], lines


def test_freeze_key_does_nothing_when_disabled(endpoint: _FakeEndpoint) -> None:
    lines: list[str] = []
    console = Console(endpoint.url, out=lines.append, local=True)
    _press(console, "f")
    assert endpoint.requests == [] and "disabled" in lines[0]


def test_not_sent_when_nothing_is_listening() -> None:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    lines: list[str] = []
    _press(Console(f"http://127.0.0.1:{port}", out=lines.append, local=True), "p")
    assert "NOT SENT: cannot connect to local endpoint" in lines[0], lines


def test_check_gets_status(endpoint: _FakeEndpoint) -> None:
    lines: list[str] = []
    Console(endpoint.url, out=lines.append, local=True).check()
    assert lines == ["local endpoint answers"]
    assert endpoint.requests == [("GET", "/status")]


def test_port_and_local_port_are_mutually_exclusive(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(sys, "argv", ["sonic_dance_keys", "--port", "1", "--local-port", "2"])
    with pytest.raises(SystemExit) as exc:
        sonic_dance_keys.main()
    assert exc.value.code == 2
