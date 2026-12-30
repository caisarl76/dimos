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
waits for the motion's stop notice. The loop of acts starts only with `s`; `t` (with --step)
starts one step motion on its own.

    s  start, or go on with the next act
    w  wait: a running dance plays to its end, then nothing new starts; the robot stands in
       SONIC's planner
    p  pause_motion and i stop_motion, as in the dance key console; the loop then waits for s
    e  end: the running dance plays to its end, then the closing motion with its line
       (--closing); the show is over. SONIC still stands the robot: only the operator stops it
       (s does nothing while the show ends; w, p or i cancels the ending)
    q  quit this console only (a running dance goes on to its end)
    t  with --step: one step-in-place motion, without music or line (the next of the --step
       motions, in turn). At once when the loop waits, else after the running act; the loop
       then goes on as before. It moves the feet of a robot that has stood for a long time
       (ankle motor heat). Each press counts; w, p, i, e (and d, g with --greeter) take the
       steps that have not started away. A t typed before READY, or within 1 s of the last t
       (a held key), is dropped (--sync: refused until confirmed)
    d g  with --greeter: choose the dances (d) or the greeter acts (g). The running act plays to
       its end, nothing new starts; s then starts the chosen acts from the first one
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

Both in one console (the keys d and g choose; the greeter acts have no time limit):

    python -m dimos.robot.unitree.g1.sonic_show bad_hit:12_dance_bad catch_long:13_dance_catch \
        --greeter greet_invite:06_invite greet_take:07_take
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Collection, Iterator
import contextlib
from dataclasses import dataclass
import itertools
import math
from pathlib import Path
import random
import shlex
import subprocess
import sys
import threading
import time
from typing import Any, Protocol
import unicodedata

from dimos.agents.mcp.constants import DEFAULT_MCP_PORT
from dimos.agents.mcp.mcp_adapter import McpAdapter
from dimos.robot.unitree.g1.greeter import GestureStream, shuffled
from dimos.robot.unitree.g1.sonic_dance_keys import (
    ESC,
    KEYS,
    KEYS_READ_S,
    WALK_KEY_QUIET_S,
    WALK_KEYS,
    WALK_STARTS,
    WalkConsole,
    _walk_max,
    run,
)
from dimos.robot.unitree.g1.sonic_show_link import SHOW_PORT, USE, ShowClient

TOOL = "play_motion"
STARTED = f"{TOOL} started"
CLEAN = "control returned to SONIC's planner"  # in the result of a motion that ended confirmed
FINISHED = "finished;"  # after the motion's name in the result of a motion that played to its end
SPEAK_TIMEOUT_S = 30.0
PLAY_TIMEOUT_S = 10  # as the dance page: play_motion answers at once (at most about 2.5 s)
UP_WAIT_S = 5.0
JUST_WALKED = "just walked"  # play_motion's refusal until the robot stands after a walk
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
    # An option typed with a dash argparse does not know (an editor's em dash for --) would
    # become an act, and the loop would stop when it reaches it.
    if unicodedata.category(motion[0]) == "Pd":
        raise argparse.ArgumentTypeError(
            f"bad act {text!r}: a motion name does not start with a dash; an option needs --"
        )
    return motion, line


def speaker(
    command: str, lines_dir: str, volume: int, link: ShowClient | None = None
) -> Callable[[str], str | None]:
    """A speak(line) that plays lines_dir/<line>.wav to its end; it returns the error, if any.
    With a link, the playing process holds it too: the robot stays in use until the line ends,
    also when this console dies."""
    argv = [str(Path(a).expanduser()) for a in shlex.split(command)]
    folder = Path(lines_dir).expanduser()

    def speak(line: str) -> str | None:
        try:
            with link.held() if link is not None else contextlib.nullcontext() as fd:
                if link is not None and fd is None:
                    return "the link to the player was lost"
                done = subprocess.run(
                    [*argv, "play", str(folder / f"{line}.wav"), str(volume)],
                    capture_output=True,
                    text=True,
                    timeout=SPEAK_TIMEOUT_S,
                    pass_fds=() if fd is None else (fd,),
                )
        except (OSError, subprocess.TimeoutExpired) as exc:
            return f"{type(exc).__name__}: {exc}"
        return None if done.returncode == 0 else (done.stderr or done.stdout).strip()[-300:]

    return speak


@dataclass
class Program:
    """A set of acts and the way the loop plays them."""

    name: str
    acts: list[Act]
    music: bool = True  # the acts play with their music
    # The line starts line_delay_s after the dance is accepted (the player first holds the start
    # pose), not before it: for acts without music.
    line_with_dance: bool = False
    line_delay_s: float = 0.0
    shuffle: bool = False  # a fresh random order each cycle, as the greeter
    gap_s: float = 0.0  # rest after an act
    # A motion without music after each act that ended clean (the answer to the applause). Not
    # after an act the operator made the last one with w, p, i, e, d or g.
    after: str | None = None
    # The e key: after the running act, this motion plays without music while its line is heard,
    # then the show is over.
    closing: Act | None = None
    duration_s: float = 300.0  # the show time from the first s; math.inf: no limit
    act_s: float = 50.0  # an act starts only if this much show time is left

    def order(self) -> Iterator[Act]:
        return shuffled(self.acts, random.Random()) if self.shuffle else itertools.cycle(self.acts)


class Show:
    """The loop: one act at a time while `go` is set. The acts of the chosen program repeat,
    forever. A new show (after the show time, after e, after d or g) starts at the first act."""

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
        greeter: Program | None = None,
        link: ShowClient | None = None,
        step: list[str] | None = None,
    ) -> None:
        # The programs by their key. d: the acts given here; g: the greeter acts, if any.
        self.programs = {
            "d": Program(
                "the dances" if greeter else "the acts",
                acts,
                music,
                line_with_dance,
                line_delay_s,
                shuffle,
                gap_s,
                after,
                closing,
                duration_s,
                act_s,
            )
        }
        if greeter is not None:
            self.programs["g"] = greeter
        self.program = self.programs["d"]
        # --sync: the robot is shared with the two-robot dance. The loop, its lines and the walk
        # start only with the player's yes over this link (None: as ever, without asking).
        self.link = link
        self.start = start
        self.speak = speak
        self.stream = stream
        self.say = say
        self.timeout_s = timeout_s  # no stop notice this long after a start: stop waiting
        # The closing line starts this long after its motion is accepted.
        self.closing_delay_s = closing_delay_s
        self.go = threading.Event()
        self.end = threading.Event()  # e: the closing is pending or plays
        self.quit = threading.Event()
        self._wake = threading.Event()  # s or e: the waiting loop looks at once, not at its poll
        # t: step-in-place motions are asked for (one per press, _step_n of them, under _order).
        # The loop plays them between two acts or while it waits. A wait key, a choice or e
        # takes all that have not started away: it clears them and raises _step_gen, so a step
        # the loop took before the key starts nothing after it.
        self.step = threading.Event()  # _step_n > 0
        self._step_n = 0
        self._step_gen = 0
        self._steps = list(step) if step else None
        self._step_i = 0  # the next of _steps; it goes on only when a step has started
        # A step is taken by the loop (from its start call to its end): w takes the steps asked
        # for away, not this one, so the walk keys wait for it (review P61-F2-2).
        self.step_on = False
        # Orders a start against the wait keys: a key is handled either before the start's gate
        # check (nothing starts) or after play_motion has answered (the key's stop finds the
        # motion). A key waits for a start in flight (play_motion answers in about 20 ms).
        self._order = threading.Lock()
        self._cut = False  # w, p, i, e, d or g during the act: no --after motion
        self._t0: float | None = None  # the show clock: from the first `s`, waits included
        self._fresh = True  # the next act is the program's first: a new show
        self._pressed = False  # s took the loop out of a wait
        # Goes up with each choice (d, g), under _order. What the loop took before a choice
        # (an act, its line, its --after motion, a closing) starts nothing after it.
        self._gen = 0

    def resume(self) -> None:
        if self.end.is_set():
            self.say("s does nothing while the show ends (e); w, p or i cancels the ending")
            return
        if not self.go.is_set():
            self._pressed = True
        self.go.set()
        self._wake.set()
        self.say("s: the loop goes on with the next act")

    def _claim(self, step_gen: int | None = None) -> bool:
        """The robot is this loop's for lines and motions (kept until _release); otherwise the
        loop is on hold: nothing is kept for later. `step_gen`: for a step (see hold)."""
        why = None if self.link is None else self.link.claim("show")
        if why is not None:
            self.hold(f"nothing started: {why}", step_gen=step_gen)
        return why is None

    def _release(self) -> None:
        if self.link is not None:
            self.link.free("show")

    def hold(self, why: str, step_gen: int | None = None) -> None:
        """w, p, i, or a failure: nothing new starts, a pending closing included. `step_gen`: the
        failure of a step; nothing when that step was taken away since (a newer e stays)."""
        with self._order:
            if step_gen is not None and step_gen != self._step_gen:
                return
            self.go.clear()
            self._cut = True
            ending = self.end.is_set()
            self.end.clear()
            self._drop_steps()
        self.say(
            f"WAITING ({why}); s goes on" + ("; the ending (e) is cancelled" if ending else "")
        )

    def select(self, key: str) -> None:
        """d or g: choose the program. As w, the running act plays to its end and nothing new
        starts; s then starts the chosen acts from the first one."""
        if "g" not in self.programs:
            self.say(f"key {key!r} does nothing: this console was started without --greeter")
            return
        program = self.programs[key]
        with self._order:
            self.go.clear()
            self._cut = True
            ending = self.end.is_set()
            self.end.clear()
            self._drop_steps()
            self.program = program
            self._fresh = True
            self._gen += 1
        self.say(
            f"WAITING ({key}: {program.name} chosen); s starts them from the first act"
            + ("; the ending (e) is cancelled" if ending else "")
        )

    def finish(self) -> None:
        with self._order:
            self.go.clear()
            self._cut = True
            self.end.set()
            self._drop_steps()
        self._wake.set()
        self.say("e: the running act plays to its end, then the closing; nothing new starts")

    def _drop_steps(self) -> None:
        """Under _order: the steps asked for and not started are taken away."""
        self._step_n = 0
        self._step_gen += 1
        self.step.clear()

    def step_once(self) -> None:
        """t: ask for one more step-in-place motion."""
        if self._steps is None:
            self.say("key 't' does nothing: this console was started without --step")
            return
        # As s: the ending first, before the wait for _order (a closing start holds it, and its
        # refusal's hold clears `end`: a t that waited would then pass, review P61-R7-1).
        gen = self._step_gen
        ending = self.end.is_set()
        if not ending:
            with self._order:
                ending = self.end.is_set() or gen != self._step_gen  # a hold while it waited
                if not ending:
                    self._step_n += 1
                    self.step.set()
                going, n = self.go.is_set(), self._step_n
        if ending:
            self.say("t does nothing while the show ends (e) or a wait key is handled")
            return
        self._wake.set()
        # Published first, then the reply, as s does: the loop sees the step at once.
        self.say(
            "t: the step motion plays "
            + (
                "after the running act, then the loop goes on"
                if going
                else "when nothing else plays (at once if the loop waits)"
            )
            + (f" ({n} asked for)" if n > 1 else "")
        )

    def _step(self, gen: int) -> None:
        """One step-in-place motion, without music. A failure makes the loop wait, as for an act;
        a step taken away since the loop took it (gen: _step_gen then; w, p, i, d, g, e) does
        nothing, not even that."""
        assert self._steps is not None
        with self._order:
            if gen != self._step_gen:
                return
            motion = self._steps[self._step_i]
        if not self.stream.up.wait(UP_WAIT_S):
            self.hold("the MCP stream is down; is the blueprint running?", step_gen=gen)
            return
        self.step_on = True
        try:
            started, _ = self._play(motion, False, gate=self.step, step_gen=gen)
        finally:
            self.step_on = False
        if started:
            with self._order:
                self._step_i = (self._step_i + 1) % len(self._steps)
                if gen == self._step_gen:  # not taken away during it: one request is done
                    self._step_n -= 1
                    if self._step_n == 0:
                        self.step.clear()

    def _speak_with(self, line: str, delay_s: float, who: str) -> None:
        """The line of a running motion: not when the motion has already ended (stopped or
        failed) before the line's start."""
        try:
            if not self.stream.ended.wait(delay_s) and not self.quit.is_set():
                self._speak(line)
        finally:
            if self.link is not None:
                self.link.free(who)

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
        gen: int | None = None,
        after: bool = False,
        step_gen: int | None = None,
        yield_step: bool = False,
    ) -> tuple[bool, bool]:
        """Start one motion and wait for its end: (it started, it played to its end and SONIC's
        planner has the robot). Otherwise the loop is on hold. `line` starts delay_s after the
        motion is accepted. `gate` (self.go; self.end for the closing): cleared by a wait key
        before the start, nothing starts. `gen`: the choice (d, g) the motion belongs to; after
        another choice, nothing starts. `after`: the --after motion, which a wait key during its
        act), also when s came after it. `step_gen`: a step, which w, p, i, d, g or e took away
        when _step_gen has gone up since."""
        gate = gate or self.go

        def gone() -> bool:
            return (
                self.quit.is_set()
                or not gate.is_set()
                or gen not in (None, self._gen)
                or step_gen not in (None, self._step_gen)
                # An act before its line yields to a step asked for (t, after w and s while the
                # act waited for its claim or the stream, review P61-F-2).
                or (yield_step and self._step_n > 0)
            )

        reply: str | None = None
        for _ in range(4):  # after a walk the player first lets the robot stand
            with self._order:
                if gone():
                    break  # w, p, i, d, g (or e, for an act) before the start: nothing starts
                if after and self._cut:
                    break
                self.stream.ended.clear()
                self.stream.result = None
                # After the clear: a loss from here on sets `ended` again (GestureStream).
                if not self.stream.up.is_set():
                    reply = "the MCP stream is down, the motion's end could not be heard"
                    break
                # Each start, retries, the closing and --after too: the claim may be gone
                # since it was made (review R5-6).
                if self.link is not None and not self.link.owned():
                    reply = "the link to the player was lost"
                    break
                try:
                    reply = self.start(motion, music)
                except Exception as exc:
                    reply = f"{type(exc).__name__}: {exc}"
            if JUST_WALKED not in reply or self.quit.wait(1.0):
                break
        if reply is None or (JUST_WALKED in reply and gone()):
            return False, False  # held (or another choice) while the robot was made to stand
        if not reply.startswith(STARTED):
            self.hold(f"{motion} not started: {reply}", step_gen=step_gen)
            return False, False
        self.say(f"dance {motion} started")
        if line:
            who = f"line {time.monotonic_ns()}"
            if self.link is not None:
                self.link.add(who)  # from now until it has ended: the robot is in use
            threading.Thread(
                target=self._speak_with, args=(line, delay_s, who), daemon=True
            ).start()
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
        with self._order:
            closing, gen = self.program.closing, self._gen
        if closing is not None:
            if self.stream.up.wait(UP_WAIT_S):
                self._play(closing[0], False, closing[1], self.closing_delay_s, self.end, gen)
            else:
                self.say("the MCP stream is down: no closing")
        with self._order:
            # Not cancelled, the closing ended clean, and no other choice since: an e after a
            # d or g is a new ending, for the loop's next turn.
            over = self.end.is_set() and gen == self._gen
            if over:
                self.end.clear()
                self._fresh = True
        if over:
            self.say("THE SHOW IS OVER (e). SONIC still stands the robot; s starts a new show")

    def run(self) -> None:
        program = self.program
        acts = program.order()
        act = next(acts)
        while not self.quit.is_set():
            self._wake.clear()  # before the looks below: a key after them ends the wait
            if self.end.is_set():
                if self._claim():
                    self._close()
                continue
            if self.step.is_set():
                with self._order:
                    if self._step_n == 0:
                        continue  # taken away since the look above
                    gen = self._step_gen  # before the claim, which can take a while
                if self._claim(gen):  # --sync: as an act, only with the player's yes
                    self._step(gen)
                continue
            if not self.go.is_set():
                self._release()  # A motion that still runs (p, a lost notice) the player sees.
                self._wake.wait(_POLL_S)
                continue
            # One step with the keys: a wait key or a choice comes either before it (nothing
            # of this turn starts) or after it (it stops what this turn started).
            with self._order:
                if not self.go.is_set() or self._step_n:
                    continue  # a t since the look above plays first (review P61-R8-1)
                pressed, self._pressed = self._pressed, False
                if self.link is not None and pressed and self._t0 is not None:
                    # The show time ended while the loop waited (for the two-robot dance): this
                    # s starts the new show at once.
                    left = program.duration_s - (time.monotonic() - self._t0)
                    self._fresh = self._fresh or left < program.act_s
                if self._fresh:  # a new show: the chosen program, from its first act
                    self._fresh = False
                    self._t0 = None
                    program = self.program
                    acts = program.order()
                    act = next(acts)
                gen = self._gen
                now = time.monotonic()
                if self._t0 is None:
                    self._t0 = now
                over = now - self._t0 + program.act_s > program.duration_s
                self._cut = over
                if over:  # as hold(), and the next s starts a new show
                    self._fresh = True
                    self.go.clear()
            if over:
                self.say(
                    f"WAITING (the show time of {program.duration_s:g} s is over; a new show "
                    "starts with s); s goes on"
                )
                continue
            if not self._claim():  # first: a refused s must not wait here and start later
                continue
            if not self.stream.up.wait(UP_WAIT_S):
                self.hold("the MCP stream is down; is the blueprint running?")
                continue
            motion, line = act
            if self._step_n:
                continue  # a t: the step first, then this act (its line not started yet)
            spoken = bool(line and not program.line_with_dance)
            if spoken and self.go.is_set() and gen == self._gen:
                self._speak(line)
            if not self.go.is_set() or gen != self._gen:
                continue  # w during the line: the same act plays again after s
            started, clean = self._play(
                motion,
                program.music,
                line if program.line_with_dance else "",
                program.line_delay_s,
                gen=gen,
                yield_step=not spoken,  # once its line has started the act plays (P61-F2-1)
            )
            if started:
                act = next(acts)
            if not clean:
                continue
            if program.after and not self._cut and self.go.is_set():
                if not self._play(program.after, False, gen=gen, after=True)[1]:
                    continue
            self._gap(program.gap_s)

    def _gap(self, gap_s: float) -> None:
        """The rest after an act: a step asked for (t), the ending (e) or quit cuts it short."""
        deadline = time.monotonic() + gap_s
        while not (self.quit.is_set() or self.step.is_set() or self.end.is_set()):
            left = deadline - time.monotonic()
            if left <= 0:
                return
            # t and e set it after their event: no lost wakeup. quit does not: the poll.
            self._wake.wait(min(left, _POLL_S))
            self._wake.clear()


class ShowConsole(WalkConsole):
    def __init__(self, url: str, show: Show, walk_max_s: float = 5.0, **kwargs: Any) -> None:
        super().__init__(url, walk_max_s, **kwargs)
        self.show = show
        self.quit = show.quit
        self._t_key = -math.inf  # the arrival of the last t (a dropped or refused one too)

    def legend(self) -> str:
        return "\n".join(
            [
                "    s        start, or go on with the next act",
                "    w        wait: the running dance plays to its end, then nothing new starts",
                "    p        pause_motion   slows to a level-feet stop and holds; the loop waits",
                "    i        stop_motion    returns to the start pose now; the loop waits",
                "    e        end: the running act plays to its end, then the closing line and",
                "             its motion; the show is over (SONIC still stands the robot)",
                *(
                    [
                        "    d g      choose the dances (d) or the greeter acts (g): the running",
                        "             act plays to its end; s starts the chosen acts from the first",
                    ]
                    if "g" in self.show.programs
                    else []
                ),
                *(
                    [
                        "             while the loop waits the workstation can start the two-robot",
                        "             dance; during it s, e, t and the walk keys are refused, and",
                        "             p and i stop both robots",
                    ]
                    if self.show.link is not None
                    else []
                ),
                *(
                    [
                        "    t        one step-in-place motion (moves the feet): at once when the",
                        "             loop waits, else after the running act",
                    ]
                    if self.show._steps is not None
                    else []
                ),
                *self.walk_legend(", while the loop waits"),
                "    q Ctrl-C quit this console only (a walk stops; a running dance goes on)",
                "None of these keys is an emergency stop: SONIC keeps control of the motors.",
            ]
        )

    def ready_line(self) -> str:
        choose = " d g" if "g" in self.show.programs else ""
        step = " t" if self.show._steps is not None else ""
        return f"READY: keys are live: s w e{choose}{step} p i q 8 2 4 6 5 SPACE"

    def check(self) -> None:
        """On its own thread, beside the reader of the keys: the link starts only after the keys
        typed before this console was up have been read, so a start key among them is dropped."""
        if self.show.link is not None:
            time.sleep(KEYS_READ_S)
            self.show.link.start()
        super().check()

    def _not_ready(self) -> bool:
        """--sync: the player has not confirmed this console yet, or had not when the key
        arrived (its dispatch came later). A start key pressed then is dropped, not kept until
        the player confirms."""
        link = self.show.link
        at = time.monotonic() if self.key_at is None else self.key_at
        if link is None or (link.state and at >= link.ready_at):
            return False
        self.say("not ready: the player has not confirmed this console yet; press the key again")
        return True

    def _walk_refused(self) -> bool:
        if self.show.go.is_set():
            self.say("the walk keys work only while the loop waits: press w first")
            return True
        if self.show.step.is_set() or self.show.step_on:
            self.say("the walk keys wait for the step motion (t) to end")
            return True
        return self._not_ready()

    def _walk_repeat(self, direction: str, gen: int, since: float) -> None:
        """Repeat the walk call while the switch is on. Ends, with a stop call, when the player
        refuses a call, after walk_max_s, or when the console closes; ends with nothing when
        another key took over (that key sent what is needed)."""
        link, who = self.show.link, f"walk {gen}"
        try:
            self._walk_calls(direction, gen, since, None if link is None else link.claim(who))
        finally:
            if link is not None:
                link.free(who)

    def _walk_gone(self) -> str | None:
        """The link went away after the claim: no further repeat, also when the lost notice
        (link_lost) is late."""
        link = self.show.link
        return None if link is None or link.state == USE else "the link to the player was lost"

    def link_lost(self) -> None:
        """The player or its link is gone: a walk stops and the loop waits."""
        if self.walking:
            self.stand()
        self.show.hold("the link to the player was lost")

    def start_keys(self) -> Collection[str]:
        return WALK_STARTS | ({"t"} if self.show._steps is not None else set())

    def drop_buffered(self, ch: str) -> bool:
        if ch == "t":  # a start key: only a fresh press after READY moves the robot
            self._t_repeat()
            self.say("key 't' typed before READY is dropped; press it again")
            return True
        return super().drop_buffered(ch)

    def _t_repeat(self) -> bool:
        """A t within WALK_KEY_QUIET_S of the last t: a held key's repeat, not a press. Each
        one moves the quiet time on, so a held t never starts a step."""
        at = time.monotonic() if self.key_at is None else self.key_at
        last, self._t_key = self._t_key, max(self._t_key, at)
        return at - last < WALK_KEY_QUIET_S

    def press(self, ch: str) -> threading.Thread | None:
        if ch in WALK_KEYS:
            return self.walk(WALK_KEYS[ch])
        if self._walk_on:
            self.stand()  # any other key: the robot stands (before the next act, the closing)
        if ch == ESC:  # also a t the filter turned into one (Alt+t, the end of a sequence):
            self._t_repeat()  # a held t after it is a repeat (review P61-F-1)
        if ch == "t":
            if self._t_repeat():
                self.say("t within 1 s of the last t (a held key?) is dropped; press it again")
            elif not self._not_ready():
                self.show.step_once()
            return None
        if ch in "se" and self._not_ready():
            return None
        if ch == "s":
            self.show.resume()
            return None
        if ch == "w":
            self.show.hold("w")
            return None
        if ch == "e":
            self.show.finish()
            return None
        if ch in "dg":
            self.show.select(ch)
            return None
        if ch in KEYS:
            self.show.hold(ch)
        return super().press(ch)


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
    p.add_argument(
        "--greeter",
        nargs="+",
        type=parse_act,
        metavar="ACT",
        help="a second set of acts, chosen with the g key (d: back to the acts above): no music,\n"
        "the line with the gesture, a fresh random order each cycle, no time limit",
    )
    p.add_argument(
        "--step",
        nargs="+",
        metavar="MOTION",
        help="the t key: one of these motions per press, in turn, without music (a\n"
        "step-in-place motion and its mirror image, so that sideways drift cancels)",
    )
    p.add_argument("--greeter-gap-s", type=float, default=3.0, help="rest after a greeter act")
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
    p.add_argument(
        "--sync",
        action="store_true",
        help="share the robot with the two-robot dance: the player must run with\n"
        f"--sonicmotionplayer.show-port={SHOW_PORT}. While the loop waits (w) the workstation\n"
        "can start a dance on both robots; s goes on after it. During it p acts as i",
    )
    a = p.parse_args()
    url = f"http://127.0.0.1:{a.port}/mcp"
    stream = GestureStream(url, TOOL)
    mcp = McpAdapter(url, timeout=PLAY_TIMEOUT_S)
    link = ShowClient(SHOW_PORT) if a.sync else None
    show = Show(
        a.acts,
        lambda motion, music: mcp.call_tool_text(TOOL, {"name": motion, "music": music}),
        speaker(a.voice_command, a.lines_dir, a.voice_volume, link),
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
        greeter=a.greeter
        and Program(
            "the greeter acts",
            a.greeter,
            music=False,
            line_with_dance=True,
            shuffle=True,
            gap_s=a.greeter_gap_s,
            duration_s=math.inf,
        ),
        link=link,
        step=a.step,
    )
    console = ShowConsole(url, show, walk_max_s=a.walk_max_s)
    show.say = console.say  # one print lock for the keys' replies and the loop's lines
    stream.start()
    if link is not None:
        link.say = console.say
        link.on_lost = console.link_lost  # the console starts it (ShowConsole.check)
    threading.Thread(target=show.run, name="show", daemon=True).start()
    try:
        run(console, sys.stdin.fileno())
    finally:
        show.quit.set()  # run() already stood the robot (WalkConsole.shutdown)
        if link is not None:
            link.close()  # a line that still plays holds its own copy
        stream.close()


if __name__ == "__main__":
    main()
