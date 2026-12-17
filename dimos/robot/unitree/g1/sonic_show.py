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

"""Show console for the person at the robot's terminal: [voice line, then dance] in a loop.

It drives the dance blueprint (unitree-g1-sonic-dance) through its MCP server on 127.0.0.1, as the
dance key console does. It never engages or disengages SONIC and never opens the SONIC port. Each
act plays its voice line (a wav, by the robot's g1_audio.py), calls play_motion with music, and
waits for the motion's stop notice. The loop starts nothing until `s` is pressed.

    s  start, or go on with the next act
    w  wait: a running dance plays to its end, then nothing new starts; the robot stands in
       SONIC's planner
    p  pause_motion and i stop_motion, as in the dance key console; the loop then waits for s
    e  end: the running dance plays to its end, then the closing motion with its line
       (--closing); the show is over. SONIC still stands the robot: only the operator stops it
       (s does nothing while the show ends; w, p or i cancels the ending)
    q  quit this console only (a running dance goes on to its end)
    8 2 4 6  walk forward, walk backward, turn left, turn right: only while the loop waits, and
       only if the blueprint runs with --sonicmotionplayer.walk-enabled=true. A key is a switch:
       one short press starts the walk, the same key again (or 5) stops it, another walk key
       changes the direction. Do not hold a key: a held key, or keys pressed fast, stop the
       walk. A walk stops by itself after --walk-max-s; press the key again to go on
    5 SPACE  stand (stop walking) at once

The loop also waits for `s` when a dance does not start, does not end clean, or the show time is
over. Run it on the robot's PC2 after the blueprint is up and the operator has engaged:

    python -m dimos.robot.unitree.g1.sonic_show bad_hit:12_dance_bad catch_long:13_dance_catch

The greeter acts (no music; each line is heard as its gesture starts; a rest between acts; a
fresh random order each cycle):

    python -m dimos.robot.unitree.g1.sonic_show --no-music --line-with-dance --shuffle \
        --gap-s 3 greet_invite:06_invite greet_take:07_take greet_entrance:10_entrance \
        greet_wave:11_wave
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Iterator
import itertools
import math
from pathlib import Path
import random
import re
import shlex
import subprocess
import sys
import threading
import time
from typing import Any, Protocol

from dimos.agents.mcp.constants import DEFAULT_MCP_PORT
from dimos.agents.mcp.mcp_adapter import McpAdapter
from dimos.robot.unitree.g1.greeter import GestureStream, shuffled
from dimos.robot.unitree.g1.sonic_dance_keys import KEYS, Console, _reply_text, run

TOOL = "play_motion"
STARTED = f"{TOOL} started"
CLEAN = "control returned to SONIC's planner"  # in the result of a motion that ended confirmed
FINISHED = "finished;"  # after the motion's name in the result of a motion that played to its end
SPEAK_TIMEOUT_S = 30.0
PLAY_TIMEOUT_S = 10  # as the dance page: play_motion answers at once (at most about 2.5 s)
UP_WAIT_S = 5.0
WALK = "walk"
JUST_WALKED = "just walked"  # play_motion's refusal until the robot stands after a walk
WALK_KEYS = {"8": "forward", "2": "backward", "4": "left", "6": "right", "5": "stop", " ": "stop"}
# A walk key is a switch. While it is on, the console repeats the walk call this often: a call
# is in force for the player's walk_burst_s (0.8 s), so the robot stands by itself within that
# time when the console or the player's MCP server dies.
WALK_REPEAT_S = 0.2
# A walk starts only after this long without a walk key and since a walk ended by itself (see
# ShowConsole.walk): longer than a keyboard's delay before the first repeat (0.25 to 0.66 s), so
# a held key never starts a walk again.
WALK_KEY_QUIET_S = 1.0
WALK_MAX_S = 30.0  # the longest --walk-max-s; the player refuses a longer walk too
WALKING = "Walking "  # with the direction: the start of the reply to a walk call it accepted
_POLL_S = 0.2

Act = tuple[str, str]  # motion, voice line ("" for none)


class Stream(Protocol):
    up: threading.Event
    ended: threading.Event
    result: str | None


def parse_act(text: str) -> Act:
    motion, _, line = text.partition(":")
    if not motion:
        raise argparse.ArgumentTypeError(f"bad act {text!r}: want <motion>[:<line>]")
    return motion, line


def speaker(command: str, lines_dir: str, volume: int) -> Callable[[str], str | None]:
    """A speak(line) that plays lines_dir/<line>.wav to its end; it returns the error, if any."""
    argv = [str(Path(a).expanduser()) for a in shlex.split(command)]
    folder = Path(lines_dir).expanduser()

    def speak(line: str) -> str | None:
        try:
            done = subprocess.run(
                [*argv, "play", str(folder / f"{line}.wav"), str(volume)],
                capture_output=True,
                text=True,
                timeout=SPEAK_TIMEOUT_S,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            return f"{type(exc).__name__}: {exc}"
        return None if done.returncode == 0 else (done.stderr or done.stdout).strip()[-300:]

    return speak


class Show:
    """The loop: one act at a time while `go` is set. `acts` repeat in order, forever."""

    def __init__(
        self,
        acts: list[Act],
        start: Callable[[str, bool], str],
        speak: Callable[[str], str | None],
        stream: Stream,
        say: Callable[[str], None] = print,
        duration_s: float = 300.0,
        act_s: float = 50.0,
        timeout_s: float = 120.0,
        gap_s: float = 0.0,
        shuffle: bool = False,
        line_with_dance: bool = False,
        line_delay_s: float = 0.0,
        music: bool = True,
        after: str | None = None,
        closing: Act | None = None,
        closing_delay_s: float = 1.5,
    ) -> None:
        self.acts = acts
        self.start = start
        self.speak = speak
        self.stream = stream
        self.say = say
        self.duration_s = duration_s
        self.act_s = act_s  # an act starts only if this much show time is left
        self.timeout_s = timeout_s  # no stop notice this long after a start: stop waiting
        self.gap_s = gap_s  # rest after an act
        self.shuffle = shuffle  # a fresh random order each cycle, as the greeter
        # The line starts line_delay_s after the dance is accepted (the player first holds the
        # start pose), not before it: for acts without music.
        self.line_with_dance = line_with_dance
        self.line_delay_s = line_delay_s
        self.music = music  # the acts play with their music
        # A motion without music after each act that ended clean (the answer to the applause).
        # Not after an act the operator made the last one with w, p, i or e.
        self.after = after
        # The e key: after the running act, this motion plays without music while its line is
        # heard (the line starts closing_delay_s after the motion is accepted), then the show
        # is over.
        self.closing = closing
        self.closing_delay_s = closing_delay_s
        self.go = threading.Event()
        self.end = threading.Event()  # e: the closing is pending or plays
        self.quit = threading.Event()
        # Orders a start against the wait keys: a key is handled either before the start's gate
        # check (nothing starts) or after play_motion has answered (the key's stop finds the
        # motion). A key waits for a start in flight (play_motion answers in about 20 ms).
        self._order = threading.Lock()
        self._cut = False  # w, p, i or e during the act: no --after motion
        self._t0: float | None = None  # the show clock: from the first `s`, waits included

    def resume(self) -> None:
        if self.end.is_set():
            self.say("s does nothing while the show ends (e); w, p or i cancels the ending")
            return
        self.go.set()
        self.say("s: the loop goes on with the next act")

    def hold(self, why: str) -> None:
        """w, p, i, or a failure: nothing new starts, a pending closing included."""
        with self._order:
            self.go.clear()
            self._cut = True
            ending = self.end.is_set()
            self.end.clear()
        self.say(
            f"WAITING ({why}); s goes on" + ("; the ending (e) is cancelled" if ending else "")
        )

    def finish(self) -> None:
        with self._order:
            self.go.clear()
            self._cut = True
            self.end.set()
        self.say("e: the running act plays to its end, then the closing; nothing new starts")

    def _speak_with(self, line: str, delay_s: float) -> None:
        """The line of a running motion: not when the motion has already ended (stopped or
        failed) before the line's start."""
        if not self.stream.ended.wait(delay_s) and not self.quit.is_set():
            self._speak(line)

    def _speak(self, line: str) -> None:
        self.say(f"line {line}")
        error = self.speak(line)
        if error:
            self.say(f"line {line} failed, the dance goes on: {error}")

    def _play(
        self,
        motion: str,
        music: bool,
        line: str = "",
        delay_s: float = 0.0,
        gate: threading.Event | None = None,
    ) -> tuple[bool, bool]:
        """Start one motion and wait for its end: (it started, it played to its end and SONIC's
        planner has the robot). Otherwise the loop is on hold. `line` starts delay_s after the
        motion is accepted. `gate` (self.go; self.end for the closing): cleared by a wait key
        before the start, nothing starts."""
        gate = gate or self.go
        reply: str | None = None
        for _ in range(4):  # after a walk the player first lets the robot stand
            with self._order:
                if self.quit.is_set() or not gate.is_set():
                    break  # w, p, i (or e, for an act) before the start: nothing starts
                self.stream.ended.clear()
                self.stream.result = None
                try:
                    reply = self.start(motion, music)
                except Exception as exc:
                    reply = f"{type(exc).__name__}: {exc}"
            if JUST_WALKED not in reply or self.quit.wait(1.0):
                break
        if reply is None or (JUST_WALKED in reply and not gate.is_set()):
            return False, False  # held before anything started
        if not reply.startswith(STARTED):
            self.hold(f"{motion} not started: {reply}")
            return False, False
        self.say(f"dance {motion} started")
        if line:
            threading.Thread(target=self._speak_with, args=(line, delay_s), daemon=True).start()
        if not self.stream.ended.wait(self.timeout_s):
            self.hold(f"no stop notice from {motion} after {self.timeout_s:g} s")
            return True, False
        if self.quit.is_set():
            return True, False
        result = self.stream.result
        if result is None:
            self.hold(f"no result from {motion}: the MCP stream was lost")
            return True, False
        # Another motion's late notice, a stop, a pause's end and a failure do not pass, also
        # when the planner has the robot again.
        if not result.startswith(f"{motion} {FINISHED}") or CLEAN not in result:
            self.hold(f"{motion} did not end clean: {result}")
            return True, False
        self.say(f"dance {motion} ended: {result}")
        return True, True

    def _close(self) -> None:
        """The e key's ending: the closing motion with its line, then the show is over. `end`
        stays set meanwhile: s and a second e do nothing, and w, p or i (or a failure) cancels."""
        self._t0 = None
        if self.closing is not None:
            if self.stream.up.wait(UP_WAIT_S):
                self._play(self.closing[0], False, self.closing[1], self.closing_delay_s, self.end)
            else:
                self.say("the MCP stream is down: no closing")
        if self.end.is_set():  # not cancelled, and the closing ended clean
            self.end.clear()
            self.say("THE SHOW IS OVER (e). SONIC still stands the robot; s starts a new show")

    def run(self) -> None:
        acts: Iterator[Act] = (
            shuffled(self.acts, random.Random()) if self.shuffle else itertools.cycle(self.acts)
        )
        act = next(acts)
        while not self.quit.is_set():
            if self.end.is_set():
                self._close()
                continue
            if not self.go.wait(_POLL_S):
                continue
            now = time.monotonic()
            if self._t0 is None:
                self._t0 = now
            if now - self._t0 + self.act_s > self.duration_s:
                self._t0 = None
                self.hold(
                    f"the show time of {self.duration_s:g} s is over; a new show starts with s"
                )
                continue
            if not self.stream.up.wait(UP_WAIT_S):
                self.hold("the MCP stream is down; is the blueprint running?")
                continue
            motion, line = act
            self._cut = False
            if line and not self.line_with_dance:
                self._speak(line)
            if not self.go.is_set():
                continue  # w during the line: the same act plays again after s
            started, clean = self._play(
                motion, self.music, line if self.line_with_dance else "", self.line_delay_s
            )
            if started:
                act = next(acts)
            if not clean:
                continue
            if self.after and not self._cut and self.go.is_set():
                if not self._play(self.after, False)[1]:
                    continue
            self.quit.wait(self.gap_s)


class ShowConsole(Console):
    def __init__(self, url: str, show: Show, walk_max_s: float = 5.0, **kwargs: Any) -> None:
        super().__init__(url, **kwargs)
        self.show = show
        self.walk_max_s = walk_max_s
        # The walk switch: the direction that is on ("" when off) and a count that goes up with
        # every change, so a repeat thread knows when another key took over.
        self._walk_lock = threading.Lock()
        self._walk_on = ""
        self._walk_gen = 0
        self._walk_key = -math.inf  # the time of the last walk key
        self._walk_said = ""  # the last walk reply printed (the repeats give the same one)

    def legend(self) -> str:
        return "\n".join(
            [
                "    s        start, or go on with the next act",
                "    w        wait: the running dance plays to its end, then nothing new starts",
                "    p        pause_motion   slows to a level-feet stop and holds; the loop waits",
                "    i        stop_motion    returns to the start pose now; the loop waits",
                "    e        end: the running act plays to its end, then the closing line and",
                "             its motion; the show is over (SONIC still stands the robot)",
                "    8 2 4 6  walk forward / backward, turn left / right, while the loop waits:",
                "             one short press starts, the same key again stops, another key",
                "             changes the direction (a held key stops the walk); it stops by",
                f"             itself after {self.walk_max_s:g} s",
                "             (needs walk-enabled on the blueprint)",
                "    5 SPACE  stand (stop walking) at once",
                "    q Ctrl-C quit this console only (a walk stops; a running dance goes on)",
                "None of these keys is an emergency stop: SONIC keeps control of the motors.",
            ]
        )

    def ready_line(self) -> str:
        return "READY: keys are live: s w e p i q 8 2 4 6 5 SPACE"

    def walk(self, direction: str) -> threading.Thread | None:
        """One walk key: start, stop or change the walk. None when nothing is sent.

        A key that is held down cannot be told from a second press, so every doubtful key event
        stops the walk and none starts one: a walk starts (or changes direction) only after
        WALK_KEY_QUIET_S without a walk key. Holding a key, or pressing keys fast, ends with the
        robot standing."""
        now = time.monotonic()
        quiet = now - self._walk_key >= WALK_KEY_QUIET_S
        self._walk_key = now
        on = self._walk_on
        if direction == "stop" or direction == on or (on and not quiet):
            # Nothing to stop and a stop was just sent: a held key, not one stop call per repeat.
            return self.stand() if on or quiet else None
        if not quiet:
            return None
        if self.show.go.is_set():
            self.say("the walk keys work only while the loop waits: press w first")
            return None
        with self._walk_lock:
            self._walk_gen += 1
            gen = self._walk_gen
            self._walk_on = direction
        thread = threading.Thread(target=self._walk_repeat, args=(direction, gen, now), daemon=True)
        thread.start()
        return thread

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
        while True:
            now = time.monotonic()
            if self._walk_gen != gen:
                return
            if self.show.quit.is_set():
                why = "the console closes"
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
            self.show.quit.wait(WALK_REPEAT_S)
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
            self.stand()  # any other key: the robot stands (before the next act, the closing)
        if ch == "s":
            self.show.resume()
            return None
        if ch == "w":
            self.show.hold("w")
            return None
        if ch == "e":
            self.show.finish()
            return None
        if ch in KEYS:
            self.show.hold(ch)
        return super().press(ch)


def _walk_max(text: str) -> float:
    value = float(text)
    if not 0 < value <= WALK_MAX_S:  # Also a NaN.
        raise argparse.ArgumentTypeError(f"must be over 0 and at most {WALK_MAX_S:g} s")
    return value


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument("acts", nargs="+", type=parse_act, help="<motion>[:<line>], played in order")
    p.add_argument("--port", type=int, default=DEFAULT_MCP_PORT, help="MCP port on 127.0.0.1")
    p.add_argument("--duration-s", type=float, default=300.0, help="show time from the first s")
    p.add_argument("--act-s", type=float, default=50.0, help="show time one act needs")
    p.add_argument("--lines-dir", default="~/lines", help="the folder of <line>.wav (16 kHz mono)")
    p.add_argument(
        "--voice-command",
        default="~/miniconda3/envs/unitree/bin/python ~/g1_audio.py",
        help="the robot's '<python> <path>/g1_audio.py'",
    )
    p.add_argument("--voice-volume", type=int, default=100, help="0..100")
    p.add_argument("--no-music", action="store_true", help="play the motions without music")
    p.add_argument("--after", help="a motion without music after each act (not after w, p, i, e)")
    p.add_argument(
        "--closing",
        type=parse_act,
        help="<motion>[:<line>] for the e key: the motion without music, with its line",
    )
    p.add_argument(
        "--closing-delay-s",
        type=float,
        default=1.5,
        help="the closing line starts this long after its motion is accepted",
    )
    p.add_argument(
        "--walk-max-s",
        type=_walk_max,
        default=5.0,
        help="a walk switched on with 8 2 4 6 stops by itself after this long",
    )
    p.add_argument("--gap-s", type=float, default=0.0, help="rest after each act")
    p.add_argument("--shuffle", action="store_true", help="a fresh random order each cycle")
    p.add_argument(
        "--line-with-dance",
        action="store_true",
        help="start the line when the motion is accepted, not before it (use with --no-music)",
    )
    p.add_argument(
        "--line-delay-s",
        type=float,
        default=0.0,
        help="with --line-with-dance: wait this long after the motion is accepted",
    )
    a = p.parse_args()
    url = f"http://127.0.0.1:{a.port}/mcp"
    stream = GestureStream(url, TOOL)
    mcp = McpAdapter(url, timeout=PLAY_TIMEOUT_S)
    show = Show(
        a.acts,
        lambda motion, music: mcp.call_tool_text(TOOL, {"name": motion, "music": music}),
        speaker(a.voice_command, a.lines_dir, a.voice_volume),
        stream,
        duration_s=a.duration_s,
        act_s=a.act_s,
        gap_s=a.gap_s,
        shuffle=a.shuffle,
        line_with_dance=a.line_with_dance,
        line_delay_s=a.line_delay_s,
        music=not a.no_music,
        after=a.after,
        closing=a.closing,
        closing_delay_s=a.closing_delay_s,
    )
    console = ShowConsole(url, show, walk_max_s=a.walk_max_s)
    show.say = console.say  # one print lock for the keys' replies and the loop's lines
    stream.start()
    threading.Thread(target=show.run, name="show", daemon=True).start()
    try:
        run(console, sys.stdin.fileno())
    finally:
        show.quit.set()
        if console.walking:
            console.stand().join(2.0)  # the robot stands before the console ends
        stream.close()


if __name__ == "__main__":
    main()
