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

"""Key console for the person at the robot's terminal: one keypress stops the dance.

One HTTP session to the dance blueprint's MCP server on 127.0.0.1 (or, with --local-port, to the
motion executor's loopback endpoint: POST /pause /stop /freeze, GET /status); each key sends one JSON-RPC
tools/call at once (no CLI start-up), on its own thread, so a key is never held up by a call in
flight. The request goes out first; the line with the reply is printed afterwards. The terminal
switches to key mode before anything is printed and keeps keys typed earlier; the READY line says
which keys are live. The freeze keys are off unless started with --enable-freeze.

None of these keys is an emergency stop: SONIC keeps control of the motors.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable
import os
import sys
import termios
import threading
import time
import tty
from typing import Any

import requests

from dimos.agents.mcp.constants import DEFAULT_MCP_PORT

KEYS = {"p": "pause_motion", "i": "stop_motion", "f": "freeze_motion", " ": "freeze_motion"}
FREEZE = "freeze_motion"
LOCAL_ROUTES = {"pause_motion": "/pause", "stop_motion": "/stop", "freeze_motion": "/freeze"}
QUIT = {"q", "\x03", "\x04"}  # q, Ctrl-C, Ctrl-D
TIMEOUT_S = 2.0
FREEZE_OFF = (
    "freeze is disabled in this console; p pauses, i returns. Start with --enable-freeze to use it"
)
NOT_EMERGENCY = "None of these keys is an emergency stop: SONIC keeps control of the motors."


def _reply_text(body: dict[str, Any]) -> str:
    if "error" in body:
        return f"error: {body['error'].get('message', body['error'])}"
    result = body.get("result", {})
    text = " ".join(c.get("text", "") for c in result.get("content", []))
    return f"error: {text}" if result.get("isError") else text


def _nothing_left(exc: Exception) -> bool:
    """Certain that no byte of the request left: the connection itself failed (refused, no
    route, connect timeout). A drop after connecting may have delivered the request."""
    if isinstance(exc, requests.ConnectTimeout):
        return True
    reason = getattr(exc.args[0], "reason", None) if exc.args else None
    return type(reason).__name__ == "NewConnectionError"  # urllib3's, not a declared dependency


class Console:
    def __init__(
        self,
        url: str,
        session: Any = None,
        out: Callable[[str], None] = print,
        freeze: bool = False,
        local: bool = False,
    ) -> None:
        self.url = url  # local: the endpoint's base URL
        self.local = local
        self.session = session if session is not None else requests.Session()
        self.out = out
        self.freeze = freeze
        self._print = threading.Lock()
        self._id = 0

    def legend(self) -> str:
        f = (
            "    f SPACE  freeze_motion  starts slowing down at once, without waiting for level feet,"
            "\n                            then a slow return to the start pose"
            if self.freeze
            else "    f SPACE  disabled       (start with --enable-freeze to use freeze_motion)"
        )
        return "\n".join(
            [
                "    p        pause_motion   slows to a level-feet stop and holds",
                "    i        stop_motion    slows to a level-feet stop, returns to the start pose",
                f,
                "    q Ctrl-C quit this console only (sends nothing; a running dance goes on)",
                NOT_EMERGENCY,
            ]
        )

    def ready_line(self) -> str:
        live = "p i f SPACE q" if self.freeze else "p i q"
        return f"READY: keys are live: {live}"

    def call(self, method: str, params: dict[str, Any] | None = None) -> dict[str, Any]:
        self._id += 1
        payload: dict[str, Any] = {"jsonrpc": "2.0", "id": self._id, "method": method}
        if params is not None:
            payload["params"] = params
        r = self.session.post(self.url, json=payload, timeout=TIMEOUT_S)
        r.raise_for_status()
        return r.json()  # type: ignore[no-any-return]

    def call_local(self, tool: str) -> str:
        r = self.session.post(self.url + LOCAL_ROUTES[tool], timeout=TIMEOUT_S)
        r.raise_for_status()
        return str(r.json()["text"])

    def press(self, ch: str) -> threading.Thread | None:
        """Send the key's tool call on a new thread at once; None when nothing is sent."""
        tool = KEYS.get(ch)
        if tool == FREEZE and not self.freeze:
            self.say(FREEZE_OFF)
            return None
        if tool is None:
            self.say(f"key {ch!r} does nothing: {self.ready_line().split(': ', 1)[1]}")
            return None
        thread = threading.Thread(target=self._send, args=(ch, tool), daemon=True)
        thread.start()
        return thread

    def _send(self, ch: str, tool: str) -> None:
        t0 = time.monotonic()
        try:
            text = (
                self.call_local(tool)
                if self.local
                else _reply_text(self.call("tools/call", {"name": tool, "arguments": {}}))
            )
        except Exception as exc:
            if _nothing_left(exc):
                what = "local endpoint" if self.local else "MCP"
                text = (
                    f"NOT SENT: cannot connect to {what} at {self.url}; is the blueprint running?"
                )
            else:
                text = (
                    "NO REPLY: it may or may not have been applied - press the key again"
                    f" ({type(exc).__name__})"
                )
        ms = (time.monotonic() - t0) * 1000
        key = "SPACE" if ch == " " else ch
        self.say(f"{time.strftime('%H:%M:%S')} {key} -> {tool}: {text} ({ms:.0f} ms)")

    def say(self, line: str) -> None:
        with self._print:
            self.out(line)

    def check(self) -> None:
        """Print whether the MCP server answers and which of the live keys' tools it lacks."""
        if self.local:
            try:
                r = self.session.get(self.url + "/status", timeout=TIMEOUT_S)
                r.raise_for_status()
                r.json()
            except Exception as exc:
                self.say(
                    f"local endpoint at {self.url} does not answer ({type(exc).__name__}):"
                    " keys will fail"
                )
            else:
                self.say("local endpoint answers")
            return
        try:
            tools = {t["name"] for t in self.call("tools/list")["result"]["tools"]}
        except Exception as exc:
            self.say(
                f"MCP server at {self.url} does not answer ({type(exc).__name__}): keys will fail"
            )
            return
        wanted = {t for t in KEYS.values() if self.freeze or t != FREEZE}
        missing = sorted(wanted - tools)
        self.say(
            f"MCP server answers; missing tools: {', '.join(missing)}"
            if missing
            else "MCP server answers; all live keys have their tools"
        )


def run(console: Console, fd: int) -> None:
    """Key mode first (keeping keys typed before it), READY, then read single keys until
    q / Ctrl-C / EOF; the MCP check runs beside the reader. The terminal is restored on exit."""
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd, termios.TCSANOW)  # TCSANOW: no flush of keys already typed
        console.say(console.legend())
        console.say(console.ready_line())
        threading.Thread(target=console.check, daemon=True).start()
        while True:
            data = os.read(fd, 32)
            if not data:
                break
            for ch in data.decode(errors="replace"):
                if ch in QUIT:
                    return
                console.press(ch)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        console.say("console closed; nothing was sent for the quit key")


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ports = p.add_mutually_exclusive_group()
    ports.add_argument("--port", type=int, default=DEFAULT_MCP_PORT, help="MCP port on 127.0.0.1")
    ports.add_argument(
        "--local-port",
        type=int,
        help="talk to the motion executor's loopback endpoint on this port instead of MCP",
    )
    p.add_argument(
        "--enable-freeze",
        action="store_true",
        help="make f and SPACE send freeze_motion (not yet validated on hardware)",
    )
    a = p.parse_args()
    if a.local_port is not None:
        console = Console(f"http://127.0.0.1:{a.local_port}", freeze=a.enable_freeze, local=True)
    else:
        console = Console(f"http://127.0.0.1:{a.port}/mcp", freeze=a.enable_freeze)
    run(console, sys.stdin.fileno())


if __name__ == "__main__":
    main()
