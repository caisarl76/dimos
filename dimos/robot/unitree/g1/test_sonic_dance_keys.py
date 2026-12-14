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
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import termios
import threading
import time
from typing import Any

import pytest

from dimos.robot.unitree.g1.sonic_dance_keys import KEYS, Console

REPO = Path(__file__).resolve().parents[4]


class _Reply:
    def __init__(self, text: str) -> None:
        self.text = text

    def raise_for_status(self) -> None:
        pass

    def json(self) -> dict[str, Any]:
        return {"result": {"content": [{"type": "text", "text": self.text}]}}


class _Session:
    """Records each post in `events`; a post for a tool in `hold` waits until it is released."""

    def __init__(self, events: list[str]) -> None:
        self.events = events
        self.hold: dict[str, threading.Event] = {}

    def post(self, url: str, json: dict[str, Any], timeout: float) -> _Reply:
        tool = json["params"]["name"]
        self.events.append(f"post {tool}")
        if tool in self.hold:
            self.hold[tool].wait(5)
        return _Reply(f"{tool} done")


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def test_keys_map_to_the_three_stop_tools_only() -> None:
    assert KEYS == {
        "p": "pause_motion",
        "i": "stop_motion",
        "f": "freeze_motion",
        " ": "freeze_motion",
    }


def test_request_goes_out_before_the_print_and_a_held_call_does_not_block_freeze() -> None:
    events: list[str] = []
    session = _Session(events)
    console = Console("http://127.0.0.1:1/mcp", session=session, out=events.append, freeze=True)
    session.hold["pause_motion"] = threading.Event()
    slow = console.press("p")  # in flight, no reply yet
    fast = console.press(" ")
    assert fast is not None and slow is not None
    fast.join(5)
    assert events[:2] == ["post pause_motion", "post freeze_motion"]
    assert "SPACE -> freeze_motion: freeze_motion done" in events[2]
    session.hold["pause_motion"].set()
    slow.join(5)
    assert "p -> pause_motion: pause_motion done" in events[3]
    assert console.press("x") is None and "does nothing" in events[4] and len(events) == 5


def test_freeze_keys_send_nothing_unless_enabled() -> None:
    events: list[str] = []
    console = Console("http://127.0.0.1:1/mcp", session=_Session(events), out=events.append)
    assert console.press("f") is None and console.press(" ") is None
    assert not any(e.startswith("post") for e in events), events
    assert (
        events
        == [
            "freeze is disabled in this console; p pauses, i returns. "
            "Start with --enable-freeze to use it"
        ]
        * 2
    )
    assert "f SPACE" in console.legend() and "disabled" in console.legend()
    assert "READY: keys are live: p i q" in console.ready_line()
    enabled = Console("http://127.0.0.1:1/mcp", session=_Session([]), out=print, freeze=True)
    assert "READY: keys are live: p i f SPACE q" in enabled.ready_line()
    assert "without waiting for level feet" in enabled.legend()


def _press_and_wait(console: Console, key: str) -> None:
    thread = console.press(key)
    assert thread is not None
    thread.join(10)


def test_not_sent_only_when_nothing_is_listening() -> None:
    events: list[str] = []
    console = Console(f"http://127.0.0.1:{_free_port()}/mcp", out=events.append)
    _press_and_wait(console, "p")
    assert "NOT SENT" in events[0], events


def test_a_dropped_connection_after_the_request_says_it_may_have_been_applied() -> None:
    """A server that reads the whole request, records it, and closes without a reply."""
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen()
    received: list[bytes] = []

    def serve() -> None:
        conn, _ = server.accept()
        data = b""
        while b"\r\n\r\n" not in data:
            data += conn.recv(4096)
        head, body = data.split(b"\r\n\r\n", 1)
        length = int(
            next(
                ln.split(b":")[1]
                for ln in head.split(b"\r\n")
                if ln.lower().startswith(b"content-length")
            )
        )
        while len(body) < length:
            body += conn.recv(4096)
        received.append(body)
        conn.close()

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    events: list[str] = []
    console = Console(f"http://127.0.0.1:{server.getsockname()[1]}/mcp", out=events.append)
    _press_and_wait(console, "p")
    thread.join(5)
    server.close()
    assert len(received) == 1 and b"pause_motion" in received[0]
    assert "NOT SENT" not in events[0], events
    assert "NO REPLY: it may or may not have been applied" in events[0], events


class _FakeMcp:
    """tools/list answers after `delay` s; every tools/call is recorded and answered at once."""

    def __init__(self, delay: float) -> None:
        self.calls: list[str] = []
        fake = self

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self) -> None:
                body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                if body["method"] == "tools/list":
                    time.sleep(delay)
                    names = ["pause_motion", "stop_motion", "freeze_motion"]
                    result: dict[str, Any] = {"tools": [{"name": n} for n in names]}
                else:
                    fake.calls.append(body["params"]["name"])
                    result = {"content": [{"type": "text", "text": "ok"}]}
                data = json.dumps({"jsonrpc": "2.0", "id": body["id"], "result": result}).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def log_message(self, format: str, *args: Any) -> None:
                pass

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()


@pytest.fixture
def slow_mcp() -> Iterator[_FakeMcp]:
    fake = _FakeMcp(delay=0.5)
    yield fake
    fake.server.shutdown()
    fake.server.server_close()


def _spawn_console(port: int) -> tuple[subprocess.Popen[bytes], int, int, list[str]]:
    master, slave = os.openpty()
    proc = subprocess.Popen(
        [sys.executable, "-m", "dimos.robot.unitree.g1.sonic_dance_keys", "--port", str(port)],
        cwd=REPO,
        stdin=slave,
        stdout=slave,
        stderr=slave,
        start_new_session=True,
    )
    lines: list[str] = []

    def read() -> None:
        buf = b""
        while True:
            try:
                data = os.read(master, 4096)
            except OSError:
                return
            if not data:
                return
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                lines.append(line.decode(errors="replace").rstrip("\r"))

    threading.Thread(target=read, daemon=True).start()
    return proc, master, slave, lines


def _wait(pred: Any, timeout: float = 20.0) -> None:
    end = time.monotonic() + timeout
    while not pred():
        assert time.monotonic() < end, "timed out"
        time.sleep(0.01)


def test_key_right_after_the_ready_line_is_sent_once_while_the_mcp_check_is_slow(
    slow_mcp: _FakeMcp,
) -> None:
    """With tools/list delayed 0.5 s: a key typed before the ready line is delivered once (the
    terminal keeps typed input across the switch to key mode), and a key typed right after the
    ready line is delivered once; q restores the terminal."""
    proc, master, slave, lines = _spawn_console(slow_mcp.port)
    try:
        before = termios.tcgetattr(slave)
        os.write(master, b"i")  # typed before the console is ready
        _wait(lambda: any(ln.startswith("READY") for ln in lines))
        os.write(master, b"p")  # right after the ready line, the MCP check still waiting
        _wait(lambda: sum("-> pause_motion" in ln for ln in lines) == 1)
        _wait(lambda: sum("-> stop_motion" in ln for ln in lines) == 1)
        _wait(lambda: any("MCP server answers" in ln for ln in lines))
        os.write(master, b"q")
        assert proc.wait(10) == 0
        time.sleep(0.2)
        assert sorted(slow_mcp.calls) == ["pause_motion", "stop_motion"], (slow_mcp.calls, lines)
        assert termios.tcgetattr(slave) == before
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
        os.close(master)
        os.close(slave)
