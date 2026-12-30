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
import math
import os
import re
import select
import sys
import termios
import threading
import time
import tty
from typing import Any

import requests

from dimos.agents.mcp.constants import DEFAULT_MCP_PORT

WALK = "walk"
WALK_KEYS = {"8": "forward", "2": "backward", "4": "left", "6": "right", "5": "stop", " ": "stop"}
# A walk key is a switch. While it is on, the console repeats the walk call this often: a call
# is in force for the player's walk_burst_s (0.8 s), so the robot stands by itself within that
# time when the console or the player's MCP server dies.
WALK_REPEAT_S = 0.2
# A walk starts only after this long without a walk key and since a walk ended by itself (see
# WalkConsole.walk): longer than a keyboard's delay before the first repeat (0.25 to 0.66 s), so
# a held key never starts a walk again.
WALK_KEY_QUIET_S = 1.0
WALK_MAX_S = 30.0  # the longest --walk-max-s; the player refuses a longer walk too
WALKING = "Walking "  # with the direction: the start of the reply to a walk call it accepted
KEYS_READ_S = 0.5  # the reader takes the keys typed before it at once; far more than it needs
WALK_STARTS = {k for k, d in WALK_KEYS.items() if d != "stop"}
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

    def shutdown(self) -> None:
        """The console ends: run() calls this first, before anything that may block."""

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

    def wanted_tools(self) -> set[str]:
        return {t for t in KEYS.values() if self.freeze or t != FREEZE}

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
        wanted = self.wanted_tools()
        missing = sorted(wanted - tools)
        self.say(
            f"MCP server answers; missing tools: {', '.join(missing)}"
            if missing
            else "MCP server answers; all live keys have their tools"
        )


class WalkConsole(Console):
    """The keys above and the walk keys 8 2 4 6 (a switch each) and 5 SPACE (stand); the
    blueprint needs walk-enabled. Every other key also stops a walk."""

    def __init__(self, url: str, walk_max_s: float = 5.0, **kwargs: Any) -> None:
        super().__init__(url, **kwargs)
        self.walk_max_s = walk_max_s
        self.quit = threading.Event()  # set when the console closes: a walk stops
        # The walk switch: the direction that is on ("" when off) and a count that goes up with
        # every change, so a repeat thread knows when another key took over.
        self._walk_lock = threading.RLock()
        self._walk_on = ""
        self._walk_gen = 0
        self._walk_key = -math.inf  # the time of the last walk key
        self._walk_said = ""  # the last walk reply printed (the repeats give the same one)
        self._walk_sent = False  # a walk was started in this console: quit sends a stop

    def walk_legend(self, when: str = "") -> list[str]:
        return [
            f"    8 2 4 6  walk forward / backward, turn left / right{when}:",
            "             one short press starts, the same key again stops, another key",
            "             changes the direction (a held key stops the walk); it stops by",
            f"             itself after {self.walk_max_s:g} s",
            "             (needs walk-enabled on the blueprint)",
            "    5 SPACE  stand (stop walking) at once",
        ]

    def legend(self) -> str:
        """No freeze keys here: SPACE stands the robot."""
        return "\n".join(
            [
                "    p        pause_motion   slows to a level-feet stop and holds",
                "    i        stop_motion    slows to a level-feet stop, returns to the start pose",
                *self.walk_legend(", not during a motion"),
                "    q Ctrl-C quit this console only (a walk stops; a running dance goes on)",
                NOT_EMERGENCY,
            ]
        )

    def ready_line(self) -> str:
        return "READY: keys are live: p i q 8 2 4 6 5 SPACE"

    def wanted_tools(self) -> set[str]:
        return super().wanted_tools() | {WALK}

    def walk(self, direction: str) -> threading.Thread | None:
        """One walk key: start, stop or change the walk. None when nothing is sent.

        A key that is held down cannot be told from a second press, so every doubtful key event
        stops the walk and none starts one: a walk starts (or changes direction) only after
        WALK_KEY_QUIET_S without a walk key. Holding a key, or pressing keys fast, ends with the
        robot standing."""
        # One step with a walk that ends by itself (_walk_repeat): a key meant to stop it must
        # not find it gone and start the next one.
        with self._walk_lock:
            now = time.monotonic()
            quiet = now - self._walk_key >= WALK_KEY_QUIET_S
            self._walk_key = now
            on = self._walk_on
            if direction == "stop" or direction == on or (on and not quiet):
                # Nothing to stop and a stop was just sent: a held key, not a stop per repeat.
                return self.stand() if on or quiet else None
            if not quiet:
                return None
            if self._walk_refused():
                return None
            self._walk_gen += 1
            self._walk_on = direction
            self._walk_sent = True
            thread = threading.Thread(
                target=self._walk_repeat, args=(direction, self._walk_gen, now), daemon=True
            )
        thread.start()
        return thread

    def _walk_refused(self) -> bool:
        """A start key is dropped (said why) when True."""
        return False

    def _walk_gone(self) -> str | None:
        """Checked before each repeat: why the walk must end now (the robot is no longer this
        console's), or None."""
        return None

    def drop_walk_key(self, ch: str) -> None:
        """A walk key typed before READY: dropped, and it counts as a walk key for the 1 s
        quiet time, so the repeats of a key held since then never start a walk."""
        with self._walk_lock:
            self._walk_key = time.monotonic()
        self.say(f"walk key {ch!r} typed before READY is dropped; press it again")

    def shutdown(self) -> None:
        """Repeats end at once, then one stop is sent and waited for (bounded by the call's
        timeout), also when a stand() of a key is still out: the robot stands before exit."""
        with self._walk_lock:
            self.quit.set()
            self._walk_gen += 1
            self._walk_on = ""
            sent = self._walk_sent
        if sent:
            try:
                text = self._send_walk("stop", time.monotonic())
            except KeyboardInterrupt:  # a second Ctrl-C while the stop is out
                text = "interrupted"
            if not text.startswith("Walk stopped"):
                self.say(
                    "THE STOP AT QUIT IS NOT CONFIRMED: the robot stands when the last call ends"
                )

    @property
    def walking(self) -> bool:
        return bool(self._walk_on)

    def stand(self) -> threading.Thread:
        """Switch the walk off and send one stop call on its own thread."""
        with self._walk_lock:
            self._walk_gen += 1
            self._walk_on = ""
        # The player orders the calls by this stamp, not by their arrival: a walk call that
        # arrives after this stop is refused there.
        thread = threading.Thread(
            target=self._send_walk, args=("stop", time.monotonic()), daemon=True
        )
        thread.start()
        return thread

    def _walk_repeat(self, direction: str, gen: int, since: float) -> None:
        """Repeat the walk call while the switch is on. Ends, with a stop call, when the player
        refuses a call, after walk_max_s, or when the console closes; ends with nothing when
        another key took over (that key sent what is needed)."""
        self._walk_calls(direction, gen, since, None)

    def _walk_calls(self, direction: str, gen: int, since: float, refused: str | None) -> None:
        while True:
            now = time.monotonic()
            if self._walk_gen != gen:
                return
            if self.quit.is_set():
                why = "the console closes"
                break
            if refused is not None:
                why = f"not started: {refused}"
                break
            if (gone := self._walk_gone()) is not None:
                why = gone
                break
            if not now - since < self.walk_max_s:
                why = f"the {self.walk_max_s:g} s limit; press the key again to go on"
                break
            # `since` names this press: the player refuses the repeats once it ended the walk
            # itself (a safety check, an engage), until the operator presses the key again.
            text = self._send_walk(direction, now, since)
            if self._walk_gen != gen:
                return
            if not text.startswith(f"{WALKING}{direction} "):  # not "Walking is disabled ..."
                why = "the call was not accepted"
                break
            burst = re.search(r"for up to ([0-9.]+) s", text)
            if burst and float(burst[1]) < 2 * WALK_REPEAT_S < self.walk_max_s:
                # Each call would end before the next one: the robot starts and stops, and
                # does not walk (seen on robot 224 with walk-burst-s=0.1, 2026-12-17).
                why = (
                    f"the blueprint runs with walk-burst-s={burst[1]}, too short for the walk "
                    "keys: start it again without --sonicmotionplayer.walk-burst-s"
                )
                break
            self.quit.wait(WALK_REPEAT_S)
        with self._walk_lock:
            if self._walk_gen != gen:
                return
            self._walk_gen += 1
            self._walk_on = ""
            # A key pressed now was meant to stop this walk: it must not start one.
            self._walk_key = time.monotonic()
        self._send_walk("stop", time.monotonic())
        self.say(f"{time.strftime('%H:%M:%S')} walk {direction} ended: {why}")

    def _send_walk(self, direction: str, sent_at: float, since: float = 0.0) -> str:
        try:
            arguments = {"direction": direction, "sent_at": sent_at, "since": since}
            if since:  # the player ends the walk there too, also when the stop call is lost
                arguments["max_s"] = self.walk_max_s
            text = _reply_text(self.call("tools/call", {"name": WALK, "arguments": arguments}))
        except Exception as exc:
            text = f"NO REPLY ({type(exc).__name__}); the robot stands when the last call ends"
        if text != self._walk_said:
            self._walk_said = text
            self.say(f"{time.strftime('%H:%M:%S')} walk {direction}: {text}")
        return text

    def press(self, ch: str) -> threading.Thread | None:
        if ch in WALK_KEYS:
            return self.walk(WALK_KEYS[ch])
        if self._walk_on:
            self.stand()  # any other key: the robot stands
        return super().press(ch)


def _walk_max(text: str) -> float:
    value = float(text)
    if not 0 < value <= WALK_MAX_S:  # Also a NaN.
        raise argparse.ArgumentTypeError(f"must be over 0 and at most {WALK_MAX_S:g} s")
    return value


def run(console: Console, fd: int) -> None:
    """Key mode first (keeping keys typed before it), READY, then read single keys until
    q / Ctrl-C / EOF; the MCP check runs beside the reader. The terminal is restored on exit."""
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd, termios.TCSANOW)  # TCSANOW: no flush of keys already typed
        console.say(console.legend())

        def keys(buffered: bool) -> bool:
            """Handle one read; False: quit or EOF."""
            data = os.read(fd, 32)
            if not data:
                return False
            for ch in data.decode(errors="replace"):
                if ch in QUIT:
                    return False
                if buffered and ch in WALK_STARTS and isinstance(console, WalkConsole):
                    console.drop_walk_key(ch)
                else:
                    console.press(ch)
            return True

        def drain() -> bool:
            """The keys already typed: their stops and quit count, a walk key does not start a
            walk. False: quit or EOF."""
            while select.select([fd], [], [], 0)[0]:
                if not keys(buffered=True):
                    return False
            return True

        # Before READY and again once it is printed (its output may block): only a fresh press
        # after READY moves the robot.
        if not drain():
            return
        console.say(console.ready_line())
        if not drain():
            return
        threading.Thread(target=console.check, daemon=True).start()
        while keys(buffered=False):
            pass
    except KeyboardInterrupt:
        pass
    finally:
        try:
            console.shutdown()  # first: a walk ends before the terminal restore, which may block
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
            console.say("console closed")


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
    p.add_argument(
        "--walk-max-s",
        type=_walk_max,
        help="add the walk keys 8 2 4 6 (a switch each; stops by itself after this long) and\n"
        "5 SPACE (stand); the blueprint needs walk-enabled. Not with --local-port or\n"
        "--enable-freeze",
    )
    a = p.parse_args()
    if a.walk_max_s is not None:
        if a.local_port is not None or a.enable_freeze:
            p.error("--walk-max-s goes with neither --local-port nor --enable-freeze")
        run(WalkConsole(f"http://127.0.0.1:{a.port}/mcp", a.walk_max_s), sys.stdin.fileno())
        return
    if a.local_port is not None:
        console = Console(f"http://127.0.0.1:{a.local_port}", freeze=a.enable_freeze, local=True)
    else:
        console = Console(f"http://127.0.0.1:{a.port}/mcp", freeze=a.enable_freeze)
    run(console, sys.stdin.fileno())


if __name__ == "__main__":
    main()
