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

"""The two-robot show (sync-test/loop-plan.md): 224's solo show order on both robots.

[224 says which dance comes -> both dance -> both do the applause motion] for every song, `rounds`
times, then the closing (224 speaks and moves, 222 stands), then the show is over. `finish` skips
the rounds that are left: the closing comes after the running dance and its applause. It never goes on by itself after
a stop, a robot's own stop, a refused start or an unclean ending: `go` is needed again, and the
next act follows. An act that no robot has played yet comes again.
"""

from __future__ import annotations

from collections.abc import Callable
import threading
import time

from dimos.robot.unitree.g1.event_sync import (
    APPLAUSE_LEAD_S,
    CLOCK_FAILED,
    LINE_LEAD_S,
    STARTED,
    EventFleet,
)
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

CLOCK_TRIES = 3
NO_COUNTS = "Nothing started: a robot does not answer now, or runs an older player. Try again."
SETTLE_S = 4.0  # at most; a cancelled run is given up after 2 s (result_wait_s)
_POLL_S = 0.05


class DanceLoop:
    def __init__(
        self,
        fleet: EventFleet,
        songs: list[str],
        applause: str | None,
        say: Callable[[str], None],
        closing: str | None = None,
        rounds: int = 1,
    ) -> None:
        if rounds < 1:
            raise ValueError("rounds must be 1 or more")
        for song in [*songs, *(s for s in (applause, closing) if s)]:
            if song not in fleet.pairs:
                raise ValueError(f"{song!r} is not in the approved table")
        for song in songs:
            if fleet.pairs[song][fleet.music_robot].line is None:
                raise ValueError(f"{song!r} has no announcement (line) in the approved table")
        if not songs:
            raise ValueError("the loop needs a song")
        self.fleet, self.songs, self.applause, self.say = fleet, songs, applause, say
        self.closing, self.rounds = closing, rounds
        self.acts = [*songs, *([closing] if closing else [])]
        self._lock = threading.Lock()  # going and waiting change together
        self._going = self._waiting = False
        self._next = 0  # the act that starts next
        self._round = 0  # of the songs, from 0
        self._finishing = False  # the operator asked for the closing
        self._thread: threading.Thread | None = None

    def going(self) -> bool:
        with self._lock:
            return self._going

    def go(self) -> None:
        """Start, or go on with the next song. Taken now, on the key: any stop from here on,
        here or at a robot, differs from these counts and ends the loop's starts."""
        counts = self.fleet.stop_counts()
        with self._lock:
            if self._going:
                said = "The show goes on." if self._waiting else "The show is running."
                self._waiting = False
            elif counts is None:
                said = NO_COUNTS
            else:
                said = f"The show goes on with {self._upcoming()!r}{self._where()}."
                self._going, self._waiting = True, False
                self._thread = threading.Thread(
                    target=self._run, args=counts, name="dance-loop", daemon=True
                )
                self._thread.start()
        self.say(said)

    def wait(self) -> None:
        """The running dance plays to its end; nothing starts after it. An act that is still being
        prepared does not start."""
        with self._lock:
            self._waiting = self._going
            said = (
                "The running dance plays to its end, then the show waits."
                if self._going
                else "The show is waiting already."
            )
        self.say(said)

    def finish(self) -> None:
        """No more rounds: the closing comes after the running dance and its applause."""
        with self._lock:
            self._finishing = True
            going = self._going
        then = self.closing or "the end of the show"
        self.say(
            f"After the running dance and its applause: {then}."
            if going
            else f"l goes on with {then}."
        )

    def _upcoming(self) -> str:
        """The act the next start plays (under _lock): c moves it to the closing."""
        if self._finishing and self._next < len(self.songs):
            return self.closing or "the end of the show"
        return self.acts[self._next]

    def _where(self) -> str:
        if self._next >= len(self.songs) or self._finishing or self.rounds == 1:
            return ""
        return f" (round {self._round + 1}/{self.rounds})"

    def _advance(self) -> bool:
        """The act after the played one. True: the show is over, the next l starts it again."""
        last = len(self.songs) - 1
        with self._lock:
            finishing = self._finishing
        if self._next > last:  # the closing
            return self._restart()
        if not finishing and self._next < last:
            self._next += 1
        elif not finishing and self._round + 1 < self.rounds:
            self._next, self._round = 0, self._round + 1
        elif self.closing:
            self._next = len(self.songs)
        else:
            return self._restart()
        return False

    def _restart(self) -> bool:
        """The show is over. _run clears c again when the show ends: a c in the last applause."""
        with self._lock:
            self._next = self._round = 0
            self._finishing = False
        return True

    def close(self) -> None:
        """Nothing starts any more; a running dance is stopped."""
        if self.going():
            self.fleet.stop_motion_all()
        if self._thread is not None:
            self._thread.join(timeout=15.0)

    # ------------------------------------------------------------------ the loop's thread

    def _run(self, after: int, stops: dict[str, int]) -> None:
        try:
            why = self._acts(after, stops)
        except Exception as error:
            logger.exception("The two-robot show failed")
            why = f"{type(error).__name__}: {error}"
        with self._lock:
            if self._thread is threading.current_thread():  # else: l has started the next one
                self._going = self._waiting = False
                if why is None:
                    self._finishing = False
            upcoming = self._upcoming()
        self.say(
            f"THE SHOW IS OVER; l starts it again with {self.acts[0]!r}"
            if why is None
            else f"WAITING ({why}); l goes on with {upcoming!r}"
        )

    def _acts(self, after: int, stops: dict[str, int]) -> str | None:
        """Act after act; returns why the show waits now, None at its end."""
        while not self._ends():
            with self._lock:
                skip = self._finishing and self._next < len(self.songs)
            if skip and not self.closing:  # c with no dance played after it
                self._restart()
                return None
            if skip:
                self._next = len(self.songs)
            act = self.acts[self._next]
            dance = act != self.closing
            lead_s = LINE_LEAD_S if dance else APPLAUSE_LEAD_S  # the closing speaks as it moves
            if not self._start(act, after, stops, dance, lead_s).startswith(STARTED):
                return "w" if self._wanted() else f"{act} did not start"
            why = self._over()
            over = self.fleet.event_report()["played"] and self._advance()
            if why is not None:
                return f"{act} did not end clean: {why}"
            if dance and self.applause is not None and not self._wanted():
                try:
                    reply = self._start(self.applause, after, stops, False, APPLAUSE_LEAD_S)
                    if reply.startswith(STARTED):
                        why = self._over()
                        if why is not None:
                            return f"{self.applause} did not end clean: {why}"
                    elif not reply.startswith(CLOCK_FAILED):
                        # Only the clock check leaves an applause out: anything else may be a stop.
                        return "w" if self._wanted() else f"{self.applause} did not start"
                finally:
                    if over:  # the show is already over: a c in its last applause is spent
                        with self._lock:
                            self._finishing = False
            if over:
                return None
        return "w"

    def _wanted(self) -> bool:
        """The operator asked to wait."""
        with self._lock:
            return self._waiting

    def _ends(self) -> bool:
        """The operator asked to wait: the loop ends here, in one step with a later go()."""
        with self._lock:
            if self._waiting:
                self._going = False
            return self._waiting

    def _start(
        self, song: str, after: int, stops: dict[str, int], announce: bool, lead_s: float
    ) -> str:
        """play_song's reply; a refused clock check is tried again."""
        reply = ""
        for _ in range(CLOCK_TRIES):
            reply = self.fleet.play_song(song, after, announce, stops, lead_s, self._wanted)
            self.say(reply)
            if not reply.startswith(CLOCK_FAILED) or self._wanted():
                break
        return reply

    def _over(self) -> str | None:
        """Wait for the run's end. None: its robots finished it and stand; else what happened."""
        while (report := self.fleet.event_report())["phase"] != "done":
            time.sleep(_POLL_S)
        reasons = {**report["results"], **report["end_reasons"]}
        clean = (
            not report["why"]
            and set(report["results"].values()) == {"confirmed"}
            and set(report["end_reasons"].values()) == {"completed"}
        )
        if not clean:
            return str(report["why"] or reasons)
        self._settle()
        return None

    def _settle(self) -> None:
        """Wait until the last run is over and both robots are idle again, so the next act is not
        refused for that moment (a robot reports its result just before it is idle)."""
        since, limit = time.monotonic(), time.monotonic() + SETTLE_S
        while time.monotonic() < limit and not (
            self.fleet.event_report()["phase"] == "done" and self.fleet.idle_since(since)
        ):
            time.sleep(_POLL_S)
