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

from dimos.robot.unitree.g1.sonic_dance_keys import (
    ESC,
    KEYS,
    Console,
    WalkConsole,
    _KeyFilter,
    run,
)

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


class _WalkSession:
    """Answers walk calls as the player does; records every call's params."""

    def __init__(self) -> None:
        self.posted: list[dict[str, Any]] = []

    def post(self, url: str, json: dict[str, Any], timeout: float) -> _Reply:
        params = json["params"]
        self.posted.append(params)
        if params["name"] != "walk":
            return _Reply(f"{params['name']} done")
        direction = params["arguments"]["direction"]
        if direction == "stop":
            return _Reply("Walk stopped; the robot stands.")
        return _Reply(f"Walking {direction} at 0.4 m/s for up to 0.8 s; repeat to keep moving.")


def test_the_walk_console_switches_a_walk_on_and_off_and_stops_it_for_other_keys() -> None:
    session, said = _WalkSession(), []
    console = WalkConsole("http://unused/mcp", 5.0, session=session, out=said.append)
    walks = lambda: [c["arguments"]["direction"] for c in session.posted if c["name"] == "walk"]  # noqa: E731
    assert console.press("8") is not None
    _wait(lambda: len(walks()) >= 3)  # one press: the console repeats the call
    assert set(walks()) == {"forward"} and console.walking
    time.sleep(1.1)  # a second press, not the key held
    console.press("8").join(2)  # type: ignore[union-attr]
    assert walks()[-1] == "stop" and not console.walking
    time.sleep(1.1)
    console.press("4")
    _wait(lambda: "left" in walks())
    console.press("p").join(2)  # type: ignore[union-attr]
    _wait(lambda: walks()[-1] == "stop")
    assert not console.walking
    assert session.posted[-1]["name"] in ("pause_motion", "walk")
    assert any(c["name"] == "pause_motion" for c in session.posted)
    assert "8 2 4 6" in console.ready_line() and "f SPACE" not in console.legend()
    assert console.wanted_tools() == {"pause_motion", "stop_motion", "walk"}


def test_the_walk_console_stops_a_walk_by_itself_after_walk_max_s() -> None:
    session, said = _WalkSession(), []
    console = WalkConsole("http://unused/mcp", 0.5, session=session, out=said.append)
    console.press("2").join(5)  # type: ignore[union-attr]
    assert not console.walking
    last = session.posted[-1]
    assert last["name"] == "walk" and last["arguments"]["direction"] == "stop"
    assert all(c["arguments"].get("max_s") == 0.5 for c in session.posted[:-1])
    assert "0.5 s limit" in said[-1]


def test_the_walk_keys_need_the_flag_and_refuse_freeze(tmp_path: Path) -> None:
    run = [sys.executable, "-m", "dimos.robot.unitree.g1.sonic_dance_keys"]
    for extra in (["--enable-freeze"], ["--local-port", "1"]):
        out = subprocess.run(
            [*run, "--walk-max-s", "2", *extra], capture_output=True, text=True, timeout=60
        )
        assert out.returncode == 2 and "--walk-max-s goes with neither" in out.stderr
    out = subprocess.run([*run, "--walk-max-s", "31"], capture_output=True, text=True, timeout=60)
    assert out.returncode == 2


def test_quit_ends_the_repeats_at_once_and_waits_for_a_stop() -> None:
    session, said = _WalkSession(), []
    console = WalkConsole("http://unused/mcp", 5.0, session=session, out=said.append)
    thread = console.press("8")
    _wait(lambda: len(session.posted) >= 2)
    console.shutdown()
    assert session.posted[-1]["arguments"]["direction"] == "stop"
    n = len(session.posted)
    thread.join(2)  # type: ignore[union-attr]
    time.sleep(0.4)
    assert len(session.posted) == n  # no walk call after the stop
    assert console.quit.is_set() and not console.walking


def test_quit_right_after_a_stand_still_sends_its_own_stop() -> None:
    """A stand() whose call is still out: quit does not take it as done."""
    session, said = _WalkSession(), []
    console = WalkConsole("http://unused/mcp", 5.0, session=session, out=said.append)
    console.press("8")
    _wait(lambda: len(session.posted) >= 1)
    session_post = session.post
    held = threading.Event()

    def slow(url: str, json: dict[str, Any], timeout: float) -> _Reply:
        if json["params"]["arguments"].get("direction") == "stop" and not held.is_set():
            held.set()
            time.sleep(3)  # the key's stop hangs
        return session_post(url, json, timeout)

    session.post = slow  # type: ignore[method-assign]
    console.stand()
    _wait(held.is_set)
    console.shutdown()  # sends a second stop and waits for it
    assert [c["arguments"]["direction"] for c in session.posted][-1] == "stop"


def test_a_quit_without_a_walk_sends_nothing() -> None:
    session = _WalkSession()
    console = WalkConsole("http://unused/mcp", 5.0, session=session, out=lambda line: None)
    console.shutdown()
    assert session.posted == []


def test_a_walk_key_typed_before_ready_is_dropped_even_when_handled_late() -> None:
    """Codex review: keys buffered before READY never start a walk, however slow the console
    is to handle them; a fresh press after READY does."""
    session, said = _WalkSession(), []
    console = WalkConsole("http://unused/mcp", 5.0, session=session, out=said.append)
    press = console.press

    def slow(ch: str) -> Any:
        if ch == "x":
            time.sleep(0.6)  # longer than any time-based guard
        return press(ch)

    console.press = slow  # type: ignore[method-assign]
    master, slave = os.openpty()
    try:
        os.write(master, b"x8")  # typed before the console is up
        reader = threading.Thread(target=run, args=(console, slave), daemon=True)
        reader.start()
        _wait(lambda: any("before READY is dropped" in line for line in said))
        assert not [c for c in session.posted if c["name"] == "walk"]
        time.sleep(1.1)  # a fresh press, not a held key
        os.write(master, b"8")
        _wait(lambda: any(c["name"] == "walk" for c in session.posted))
        os.write(master, b"q")
        reader.join(5)
        assert session.posted[-1]["arguments"]["direction"] == "stop"  # quit stood the robot
    finally:
        os.close(master)
        os.close(slave)


def test_quit_while_the_first_walk_reply_is_out_still_sends_a_stop() -> None:
    """Codex review: the first walk call reached the player but its reply is late."""
    session, said = _WalkSession(), []
    console = WalkConsole("http://unused/mcp", 5.0, session=session, out=said.append)
    post, release = session.post, threading.Event()

    def late(url: str, json: dict[str, Any], timeout: float) -> _Reply:
        reply = post(url, json, timeout)
        if json["params"]["arguments"]["direction"] != "stop":
            release.wait(5)
        return reply

    session.post = late  # type: ignore[method-assign]
    thread = console.press("8")
    _wait(lambda: len(session.posted) == 1)
    console.shutdown()
    release.set()
    thread.join(5)  # type: ignore[union-attr]
    assert [c["arguments"]["direction"] for c in session.posted] == ["forward", "stop"]


def test_a_walk_key_held_since_before_ready_never_starts_a_walk() -> None:
    """Codex review: the repeats of a held key arrive after the buffered one was dropped."""
    session, said = _WalkSession(), []
    console = WalkConsole("http://unused/mcp", 5.0, session=session, out=said.append)
    master, slave = os.openpty()
    try:
        os.write(master, b"8")  # held before the console is up
        reader = threading.Thread(target=run, args=(console, slave), daemon=True)
        reader.start()
        _wait(lambda: any(line.startswith("READY") for line in said))
        i = next(n for n, line in enumerate(said) if line.startswith("READY"))
        assert any("before READY is dropped" in line for line in said[:i])  # before READY
        for _ in range(10):  # the keyboard's repeats, 0.1 s apart
            time.sleep(0.1)
            os.write(master, b"8")
        time.sleep(0.3)
        assert not [c for c in session.posted if c["name"] == "walk"]
        os.write(master, b"q")
        reader.join(5)
    finally:
        os.close(master)
        os.close(slave)


@pytest.mark.parametrize(
    ("reads", "keys"),
    [
        (["\x1b8"], [ESC]),  # Alt+8
        (["\x1b[1;8A"], [ESC]),  # a modified arrow: its digits are no walk keys
        (["\x1b[2", "4~"], [ESC]),  # split between reads
        (["\x1bOA"], [ESC]),  # SS3 arrow
        (["\x1b[6~5"], [ESC, "5"]),  # a stop key right after the sequence counts
        (["\x1b\x1b8"], [ESC, ESC]),  # a second Esc starts a new sequence
        (["\x1b[6~8"], [ESC, ESC]),  # no walk key so soon after an Esc
        (["\x9b2~"], [ESC]),  # 8-bit CSI
        (["\ufffdi"], [ESC, "i"]),  # an undecodable byte starts no sequence: i still stops
        (["\x1b[1;5\x03"], [ESC, "\x03"]),  # Ctrl-C still quits inside a sequence
    ],
)
def test_escape_sequences_are_not_walk_keys(reads: list[str], keys: list[str]) -> None:
    """Review R5-4: digits inside terminal escape sequences must not start a walk."""
    keyfilter = _KeyFilter()
    assert [k for text in reads for k in keyfilter.feed(text, 0.0)] == keys


def test_a_key_after_a_lone_esc_press_counts() -> None:
    keyfilter = _KeyFilter()
    assert keyfilter.feed(ESC, 0.0) == [ESC]
    assert keyfilter.feed("8", 0.09) == [ESC]  # a slow Alt+8: no walk key
    assert keyfilter.feed("8", 1.0) == ["8"]


def test_an_unfinished_sequence_does_not_eat_a_later_key() -> None:
    keyfilter = _KeyFilter()
    assert keyfilter.feed("\x1b[1;", 0.0) == [ESC]
    assert keyfilter.feed("i", 0.1) == ["i"]  # the stop key after the gap counts


def test_alt_8_on_a_terminal_starts_no_walk() -> None:
    session, said = _WalkSession(), []
    console = WalkConsole("http://unused/mcp", 5.0, session=session, out=said.append)
    master, slave = os.openpty()
    try:
        reader = threading.Thread(target=run, args=(console, slave), daemon=True)
        reader.start()
        _wait(lambda: any(line.startswith("READY") for line in said))
        time.sleep(1.1)  # past the pre-READY guard: a fresh 8 would walk
        os.write(master, b"\x1b8\x1b[1;8B")
        time.sleep(0.5)
        assert not [c for c in session.posted if c["name"] == "walk"]
        os.write(master, b"q")
        reader.join(5)
    finally:
        os.close(master)
        os.close(slave)


def test_the_repeat_of_a_suppressed_walk_key_starts_no_walk() -> None:
    """Review R7-2: Esc, then 8 (suppressed), then the keyboard's repeat of 8."""
    session, said = _WalkSession(), []
    console = WalkConsole("http://unused/mcp", 5.0, session=session, out=said.append)
    master, slave = os.openpty()
    try:
        reader = threading.Thread(target=run, args=(console, slave), daemon=True)
        reader.start()
        _wait(lambda: any(line.startswith("READY") for line in said))
        time.sleep(1.1)
        os.write(master, b"\x1b")
        time.sleep(0.1)
        os.write(master, b"8")
        time.sleep(0.4)
        os.write(master, b"8")  # within the walk keys' quiet time of the suppressed one
        time.sleep(0.5)
        assert not [
            c
            for c in session.posted
            if c["name"] == "walk" and c["arguments"]["direction"] != "stop"
        ]
        os.write(master, b"q")
        reader.join(5)
    finally:
        os.close(master)
        os.close(slave)


@pytest.mark.parametrize(
    "writes",
    [
        [(0.0, b"\x1b8"), (0.4, b"8"), (0.45, b"8"), (0.5, b"8")],  # Alt let go, 8 held
        [(0.0, b"\x1b"), (0.13, b"["), (0.34, b"2~")],  # a split sequence, slow
        [(0.0, b"\x1b[1"), (0.18, b";"), (0.35, b"8A")],
    ],
)
def test_nothing_near_an_escape_starts_a_walk(writes: list[tuple[float, bytes]]) -> None:
    """Review R8-1, R8-2."""
    session, said = _WalkSession(), []
    console = WalkConsole("http://unused/mcp", 5.0, session=session, out=said.append)
    master, slave = os.openpty()
    try:
        reader = threading.Thread(target=run, args=(console, slave), daemon=True)
        reader.start()
        _wait(lambda: any(line.startswith("READY") for line in said))
        time.sleep(1.1)
        t0 = time.monotonic()
        for at, data in writes:
            time.sleep(max(0.0, t0 + at - time.monotonic()))
            os.write(master, data)
        time.sleep(0.4)
        assert not [
            c
            for c in session.posted
            if c["name"] == "walk" and c["arguments"]["direction"] != "stop"
        ]
        os.write(master, b"q")
        reader.join(5)
    finally:
        os.close(master)
        os.close(slave)


def test_a_character_split_between_reads_leaves_the_next_key_alone() -> None:
    """Review R8-3: "é" split across two reads, then i (stop_motion)."""
    session, said = _WalkSession(), []
    console = WalkConsole("http://unused/mcp", 5.0, session=session, out=said.append)
    master, slave = os.openpty()
    try:
        reader = threading.Thread(target=run, args=(console, slave), daemon=True)
        reader.start()
        _wait(lambda: any(line.startswith("READY") for line in said))
        os.write(master, "é".encode()[:1])
        time.sleep(0.1)
        os.write(master, "é".encode()[1:] + b"i")
        _wait(lambda: any(c["name"] == "stop_motion" for c in session.posted))
        os.write(master, b"q")
        reader.join(5)
    finally:
        os.close(master)
        os.close(slave)


def test_slow_output_cannot_use_up_the_quiet_time() -> None:
    """Review R9-1: arrival times decide, not dispatch times."""
    keyfilter = _KeyFilter()
    assert keyfilter.feed("\x9b1;8A", 0.0) == [ESC]
    assert keyfilter.feed("\x1b", 0.0) == [ESC]
    assert keyfilter.feed("[2~", 0.095) == ["[", ESC, "~"]


@pytest.mark.parametrize("prefix", ["\x1b\ufffd", "\x1b[\ufffd", "\ufffd"])
def test_an_undecodable_byte_ends_a_sequence(prefix: str) -> None:
    """Review R9-4: the i after it is the stop key."""
    assert _KeyFilter().feed(prefix + "i", 0.0)[-1] == "i"


def test_a_partial_character_stands_a_walk() -> None:
    """Review R9-2: 8 walks, then a lone 0xc3 waits for its next byte."""
    session, said = _WalkSession(), []
    console = WalkConsole("http://unused/mcp", 5.0, session=session, out=said.append)
    master, slave = os.openpty()
    try:
        reader = threading.Thread(target=run, args=(console, slave), daemon=True)
        reader.start()
        _wait(lambda: any(line.startswith("READY") for line in said))
        time.sleep(1.1)
        os.write(master, b"8")
        _wait(lambda: any(c["name"] == "walk" for c in session.posted))
        os.write(master, b"\xc3")
        t0 = time.monotonic()  # well before the walk's own 5 s end (review R10-6)
        _wait(lambda: session.posted[-1]["arguments"].get("direction") == "stop", 1.0)
        assert time.monotonic() - t0 < 1.0
        os.write(master, b"q")
        reader.join(5)
    finally:
        os.close(master)
        os.close(slave)


@pytest.mark.parametrize(
    "writes",
    [
        [(0.0, b"\x9b1;"), (0.08, b"8A")],
        [(0.0, b"\x1b"), (0.095, b"["), (0.115, b"2~")],
    ],
)
def test_slow_output_between_reads_starts_no_walk(writes: list[tuple[float, bytes]]) -> None:
    """Review R10-1: the console's output blocks 1.05 s on each unknown key; the next read's
    keys still arrived within the quiet time of the Esc."""
    session, said = _WalkSession(), []

    def out(line: str) -> None:
        if "does nothing" in line:
            time.sleep(1.05)
        said.append(line)

    console = WalkConsole("http://unused/mcp", 5.0, session=session, out=out)
    master, slave = os.openpty()
    try:
        reader = threading.Thread(target=run, args=(console, slave), daemon=True)
        reader.start()
        _wait(lambda: any(line.startswith("READY") for line in said))
        time.sleep(1.1)
        t0 = time.monotonic()
        for at, data in writes:
            time.sleep(max(0.0, t0 + at - time.monotonic()))
            os.write(master, data)
        time.sleep(3.5)  # every slow line is out
        assert not [
            c
            for c in session.posted
            if c["name"] == "walk" and c["arguments"]["direction"] != "stop"
        ]
        os.write(master, b"q")
        reader.join(5)
    finally:
        os.close(master)
        os.close(slave)


def test_a_walk_key_handled_late_does_not_restart_the_walk() -> None:
    """Review R11-1: 8 walks; x stands it, and its line blocks 1.05 s; another 8 came 61 ms
    after the first. It arrived within the quiet time: no walk."""
    session, said = _WalkSession(), []

    def out(line: str) -> None:
        if "does nothing" in line:
            time.sleep(1.05)
        said.append(line)

    console = WalkConsole("http://unused/mcp", 5.0, session=session, out=out)
    master, slave = os.openpty()
    try:
        reader = threading.Thread(target=run, args=(console, slave), daemon=True)
        reader.start()
        _wait(lambda: any(line.startswith("READY") for line in said))
        time.sleep(1.1)
        os.write(master, b"8")
        _wait(lambda: any(c["name"] == "walk" for c in session.posted))
        os.write(master, b"x")
        time.sleep(0.06)
        os.write(master, b"8")
        time.sleep(1.6)
        walks = [c["arguments"]["direction"] for c in session.posted if c["name"] == "walk"]
        assert walks[-1] == "stop", walks
        os.write(master, b"q")
        reader.join(5)
    finally:
        os.close(master)
        os.close(slave)


def test_quit_sends_no_renewal_before_the_stop() -> None:
    """Review R11-2: q while walking: the stop comes next, no forward renewal first."""
    session, said = _WalkSession(), []
    console = WalkConsole("http://unused/mcp", 5.0, session=session, out=said.append)
    master, slave = os.openpty()
    try:
        reader = threading.Thread(target=run, args=(console, slave), daemon=True)
        reader.start()
        _wait(lambda: any(line.startswith("READY") for line in said))
        time.sleep(1.1)
        os.write(master, b"8")
        _wait(lambda: any(c["name"] == "walk" for c in session.posted))
        time.sleep(0.15)
        before = len(session.posted)
        os.write(master, b"q")
        reader.join(5)
        after = [c["arguments"]["direction"] for c in session.posted[before:]]
        assert after and after[0] == "stop", after
    finally:
        os.close(master)
        os.close(slave)


def test_a_reader_that_cannot_start_still_restores_the_terminal(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Review R12-6."""
    session, said = _WalkSession(), []
    console = WalkConsole("http://unused/mcp", 5.0, session=session, out=said.append)
    real = threading.Thread.start

    def start(self: threading.Thread) -> None:
        if self.name == "console-keys":
            raise RuntimeError("no thread")
        real(self)

    monkeypatch.setattr(threading.Thread, "start", start)
    master, slave = os.openpty()
    try:
        before = termios.tcgetattr(slave)
        with pytest.raises(RuntimeError, match="no thread"):
            run(console, slave)
        assert termios.tcgetattr(slave) == before
    finally:
        os.close(master)
        os.close(slave)
