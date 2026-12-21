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

"""The two-robot dance loop (sync-test/loop-plan.md): 224's solo show order on both robots.

[224 says which dance comes -> both dance -> both do the applause motion], song after song, again
and again, until the operator waits or stops. The loop never goes on by itself after a stop, a
robot's own stop, a refused start or an unclean ending: `go` is needed again, and the next song
follows. A dance that no robot has played yet comes again.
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
        self, fleet: EventFleet, songs: list[str], applause: str | None, say: Callable[[str], None]
    ) -> None:
        for song in [*songs, *([applause] if applause else [])]:
            if song not in fleet.pairs:
                raise ValueError(f"{song!r} is not in the approved table")
        for song in songs:
            if fleet.pairs[song][fleet.music_robot].line is None:
                raise ValueError(f"{song!r} has no announcement (line) in the approved table")
        if not songs:
            raise ValueError("the loop needs a song")
        self.fleet, self.songs, self.applause, self.say = fleet, songs, applause, say
        self._lock = threading.Lock()  # going and waiting change together
        self._going = self._waiting = False
        self._next = 0  # the song that starts next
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
                said = "The loop goes on." if self._waiting else "The loop is running."
                self._waiting = False
            elif counts is None:
                said = NO_COUNTS
            else:
                said = f"The loop goes on with {self.songs[self._next]!r}."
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
                "The running dance plays to its end, then the loop waits."
                if self._going
                else "The loop is waiting already."
            )
        self.say(said)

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
            logger.exception("The dance loop failed")
            why = f"{type(error).__name__}: {error}"
        with self._lock:
            if self._thread is threading.current_thread():  # else: l has started the next one
                self._going = self._waiting = False
        self.say(f"WAITING ({why}); l goes on with {self.songs[self._next]!r}")

    def _acts(self, after: int, stops: dict[str, int]) -> str:
        """Act after act; returns why the loop waits now."""
        while not self._ends():
            song = self.songs[self._next]
            if not self._start(song, after, stops, True, LINE_LEAD_S):
                return "w" if self._wanted() else f"{song} did not start"
            why = self._over()
            if self.fleet.event_report()["played"]:
                self._next = (self._next + 1) % len(self.songs)
            if why is not None:
                return f"{song} did not end clean: {why}"
            if self.applause is None or self._wanted():
                continue
            # An applause that cannot start is left out; after a stop the next dance is refused
            # for the same reason, as `after` and `stops` stay those of the l key.
            if self._start(self.applause, after, stops, False, APPLAUSE_LEAD_S):
                why = self._over()
                if why is not None:
                    return f"{self.applause} did not end clean: {why}"
            else:
                self._settle()  # a prepare or commit that failed on one robot is taken back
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
    ) -> bool:
        reply = ""
        for _ in range(CLOCK_TRIES):
            reply = self.fleet.play_song(song, after, announce, stops, lead_s, self._wanted)
            self.say(reply)
            if not reply.startswith(CLOCK_FAILED) or self._wanted():
                break
        return reply.startswith(STARTED)

    def _over(self) -> str | None:
        """Wait for the run's end. None: both robots finished it and stand; else what happened."""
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
