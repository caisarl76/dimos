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

"""The 12/23 event's sync endpoint on a PC2 (event sync design 4.1, 4.8).

The workstation's event coordinator reaches the motion Executor's tested sync calls over the
event Wi-Fi through this endpoint (no dimos host in the event). It binds one address and answers
one client address (the workstation): the event router carries only the workstation, a MacBook
and the two PC2s and staff control who joins, so there is no token (user, 2026-12-16). The body
checks are there against bugs, not attackers.

    GET  /clock                                 -> clock_probe()
    GET  /status                                -> the Executor's status, its show console's state in "show"
    POST /prepare {run_id, name, music, start_wall_s[, line]}
    POST /commit | /cancel | /keepalive | /stop_run {run_id}

Nothing else: engage, disengage, a solo play, walking and SONIC's shutdown are never here.
"""

from __future__ import annotations

from collections.abc import Callable
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
import json
import math
import re
import threading
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from dimos.robot.unitree.g1.sonic_motion_player import SonicMotionExecutor

MAX_BODY = 4096
_RUN_ID = re.compile(r"^[0-9a-f]{32}$")
_NAME = re.compile(r"^[A-Za-z0-9_]{1,64}$")


def _run_id(body: dict[str, Any]) -> str:
    if set(body) != {"run_id"} or not isinstance(body["run_id"], str):
        raise ValueError("expected exactly {run_id}")
    if not _RUN_ID.match(body["run_id"]):
        raise ValueError("run_id must be 32 hex digits")
    return body["run_id"]


def _prepare(body: dict[str, Any]) -> tuple[str, str, bool, float, str]:
    if set(body) - {"line"} != {"run_id", "name", "music", "start_wall_s"}:
        raise ValueError("expected exactly {run_id, name, music, start_wall_s[, line]}")
    run_id = _run_id({"run_id": body["run_id"]})
    name, music, start = body["name"], body["music"], body["start_wall_s"]
    if not isinstance(name, str) or not _NAME.match(name):
        raise ValueError("name must be 1-64 of A-Z a-z 0-9 _")
    if not isinstance(music, bool):
        raise ValueError("music must be true or false")
    if (
        isinstance(start, bool)
        or not isinstance(start, (int, float))
        or not math.isfinite(start)
        or start <= 0
    ):
        raise ValueError("start_wall_s must be a finite number above 0")
    line = body.get("line", "")
    if not isinstance(line, str) or ("line" in body and not _NAME.match(line)):
        raise ValueError("line must be 1-64 of A-Z a-z 0-9 _")
    return run_id, name, music, float(start), line


def check_addresses(bind: str, allowed_ip: str) -> None:
    """Both must be one concrete IP address: never a wildcard bind (design 4.8)."""
    for what, value in (("event_bind", bind), ("event_allowed_ip", allowed_ip)):
        try:
            address = ipaddress.ip_address(value)
        except ValueError as error:
            raise ValueError(f"{what} must be one IP address, not {value!r}") from error
        if address.is_unspecified or address.is_multicast:
            raise ValueError(f"{what} must be one host address, not {value!r}")


def serve_event(
    executor: SonicMotionExecutor,
    bind: str,
    port: int,
    allowed_ip: str,
    request_timeout_s: float = 5.0,
) -> Callable[[], None]:
    """Serve the event endpoint on bind:port from a daemon thread; returns its closer. A client
    that stops sending mid-request is dropped after request_timeout_s (a Wi-Fi cut)."""
    check_addresses(bind, allowed_ip)
    posts: dict[str, Callable[[dict[str, Any]], Any]] = {
        "/prepare": lambda b: executor.sync_prepare(*_prepare(b)),
        "/commit": lambda b: executor.sync_commit(_run_id(b)),
        "/cancel": lambda b: executor.sync_cancel(_run_id(b)),
        "/keepalive": lambda b: executor.sync_keepalive(_run_id(b)),
        "/release": lambda b: executor.sync_release(_run_id(b)),
        "/stop_run": lambda b: executor.stop_run(_run_id(b)),
    }
    gets: dict[str, Callable[[], Any]] = {
        "/clock": executor.clock_probe,
        "/status": lambda: {**executor._status(), "show": executor._show_status()},
    }

    class Handler(BaseHTTPRequestHandler):
        timeout = request_timeout_s  # socket timeout per connection

        def do_GET(self) -> None:
            if not self._allowed():
                return
            action = gets.get(self.path)
            if action is None:
                self._json(404, {"text": f"Unknown path {self.path}"})
                return
            self._call(lambda: action())

        def do_POST(self) -> None:
            if not self._allowed():
                return
            action = posts.get(self.path)
            if action is None:
                self._json(404, {"text": f"Unknown path {self.path}"})
                return
            try:
                length = int(self.headers.get("Content-Length", ""))
                if not 0 < length <= MAX_BODY:
                    raise ValueError(f"body must be 1-{MAX_BODY} bytes")
                body = json.loads(self.rfile.read(length))
                if not isinstance(body, dict):
                    raise ValueError("body must be a JSON object")
                # Check the fields before calling: a bad request changes nothing.
                _prepare(body) if self.path == "/prepare" else _run_id(body)
            except ValueError as error:
                self._json(400, {"text": f"Bad request: {error}"})
                return
            self._call(lambda: action(body))

        def _allowed(self) -> bool:
            if self.client_address[0] == allowed_ip:
                return True
            self._json(403, {"text": "This endpoint answers only the event workstation."})
            return False

        def _call(self, call: Callable[[], Any]) -> None:
            try:
                self._json(200, call())
            except Exception as error:
                self._json(500, {"text": f"{type(error).__name__}: {error}"})

        def _json(self, code: int, body: Any) -> None:
            data = json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, format: str, *args: Any) -> None:
            pass

    server = ThreadingHTTPServer((bind, port), Handler)
    server.daemon_threads = True
    thread = threading.Thread(target=server.serve_forever, name="motion-event", daemon=True)
    thread.start()

    def close() -> None:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2.0)

    return close
