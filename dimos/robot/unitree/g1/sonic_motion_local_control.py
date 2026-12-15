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

"""The motion executor's local control (fleet motion design 6.8): HTTP on 127.0.0.1 only.

It runs inside the executor's own process and calls its methods directly: no RPC, no zenoh, no
workstation in the path, so the person at the robot can stop a dance with the workstation gone.
It is the only way to engage or disengage a fleet executor.

    POST /stop /pause /freeze /engage /disengage   -> {"text": <reply>}
    GET  /status                                   -> the executor's status dict

Trust: every process and logged-in user of the PC2 can reach it (the Host container uses host
networking); no machine else can. That is accepted for development and the isolated checks.
"""

from __future__ import annotations

from collections.abc import Callable
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from dimos.robot.unitree.g1.sonic_motion_player import SonicMotionExecutor

HOST = "127.0.0.1"  # never configurable: the endpoint must not be reachable from the LAN


def serve(executor: SonicMotionExecutor, port: int) -> Callable[[], None]:
    """Serve the endpoint on 127.0.0.1:`port` from a daemon thread; returns its closer."""
    actions: dict[str, Callable[[], str]] = {
        "/stop": executor._local_stop,
        "/pause": executor._local_pause,
        "/freeze": executor._local_freeze,
        "/engage": executor._engage,
        "/disengage": executor._disengage,
    }

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self) -> None:
            action = actions.get(self.path)
            if action is None:
                self._json(404, {"text": f"Unknown action {self.path}"})
                return
            self._json(200, {"text": action()})

        def do_GET(self) -> None:
            if self.path != "/status":
                self._json(404, {"text": f"Unknown path {self.path}"})
                return
            self._json(200, executor.get_motion_status())

        def _json(self, code: int, body: dict[str, Any]) -> None:
            data = json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, format: str, *args: Any) -> None:
            pass

    server = ThreadingHTTPServer((HOST, port), Handler)
    server.daemon_threads = True
    thread = threading.Thread(target=server.serve_forever, name="motion-local", daemon=True)
    thread.start()

    def close() -> None:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2.0)

    return close
