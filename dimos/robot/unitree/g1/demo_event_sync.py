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

"""The 12/23 event's two-robot dance console on the workstation (event sync design 4.2).

Run it inside a tmux session on the workstation (the MacBook only attaches over SSH, so a lost
SSH link does not end it), from the checkout whose code it should run:

    tmux new -s aix-sync
    cd ~/work/dimos-g1-aix1223 && python -m dimos.robot.unitree.g1.demo_event_sync \\
        --robot 224=http://<224 PC2 IP>:7793 --robot 222=http://<222 PC2 IP>:7793 \\
        --pairs ~/aix-1223/sync-pairs.json [--correct-clock] \\
        [--loop bad catch kiss --rounds 100 --after applause --closing closing]

Keys: p <song>  start the song on both robots;  s  stop both;  r  report;  q  quit (stops a
run first). With --loop also: l  play the show once (each song's announcement, dance and applause,
then the closing), or go on with its next act;  w  the running dance plays to its end, then the show
waits;  c  no more rounds (--rounds): the closing comes after the running dance and its applause.
The robots stop by their lease 1 s after this console ends without stopping them.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable
import json
from pathlib import Path
import threading

import dimos
from dimos.robot.unitree.g1.event_loop import NO_COUNTS, DanceLoop
from dimos.robot.unitree.g1.event_sync import EventFleet


def _robots(values: list[str]) -> dict[str, str]:
    """NAME=http://IP:PORT pairs; a name or an endpoint given twice is an error (review R21)."""
    out: dict[str, str] = {}
    for value in values:
        name, _, url = value.partition("=")
        if not name or not url.startswith("http://"):
            raise SystemExit(f"--robot wants NAME=http://IP:PORT, not {value!r}")
        if name in out:
            raise SystemExit(f"robot {name} is given twice")
        out[name] = url.rstrip("/")
    return out


class Console:
    """The console's keys. A start runs in its own thread, so `s` and `q` work while the
    clocks are measured and the robots prepare (review R17)."""

    def __init__(
        self,
        fleet: EventFleet,
        say: Callable[[str], None] = print,
        songs: list[str] | None = None,
        applause: str | None = None,
        closing: str | None = None,
        rounds: int = 1,
    ) -> None:
        self.fleet, self.say = fleet, say
        self.loop = DanceLoop(fleet, songs, applause, say, closing, rounds) if songs else None
        self.legend = (
            "l (show) | w (wait) | c (closing next) | " if songs else ""
        ) + "p <song> | s | r | q"
        self.starting: threading.Thread | None = None

    def key(self, line: str) -> bool:
        """Handle one line; False means quit."""
        if line.startswith("p "):
            if self.loop is not None and self.loop.going():
                self.say("The show is running; press w and wait for its dance to end.")
            elif self.starting is not None and self.starting.is_alive():
                self.say("A start is being set up; press s to cancel it.")
            elif (counts := self.fleet.stop_counts()) is None:
                self.say(NO_COUNTS)
            else:
                # Review R23, and a stop pressed at a robot during the setup.
                song, (after, stops) = line[2:].strip(), counts
                self.starting = threading.Thread(
                    target=lambda: self.say(self.fleet.play_song(song, after, False, stops)),
                    name="event-start",
                )
                self.starting.start()
        elif line == "s":
            self.say(self.fleet.stop_motion_all())
        elif line == "l" and self.loop is not None:
            if self.starting is not None and self.starting.is_alive():
                self.say("A start is being set up; press s to cancel it.")
            else:
                self.loop.go()
        elif line == "w" and self.loop is not None:
            self.loop.wait()
        elif line == "c" and self.loop is not None:
            self.loop.finish()
        elif line == "r":
            self.say(json.dumps(self.fleet.event_report(), indent=1))
        elif line == "q":
            return False
        elif line:
            self.say(self.legend)
        return True

    def close(self) -> None:
        """Stop a run that is being set up or still going, then end the coordinator."""
        busy = self.starting is not None and self.starting.is_alive()
        if busy or self.fleet.event_report().get("phase") not in (None, "done"):
            self.say(self.fleet.stop_motion_all())
        if self.starting is not None:
            self.starting.join(timeout=15.0)
        if self.loop is not None:
            self.loop.close()
        self.fleet.stop()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--robot", action="append", required=True, help="NAME=http://IP:7793")
    parser.add_argument("--pairs", type=Path, required=True, help="the approved table (JSON)")
    parser.add_argument("--loop", nargs="+", default=[], metavar="SONG", help="the l key's songs")
    parser.add_argument("--closing", help="a table entry played once after the last loop song")
    parser.add_argument("--rounds", type=int, default=1, help="how often the loop songs play")
    parser.add_argument("--after", help="the applause: a table entry played after each loop song")
    parser.add_argument("--correct-clock", action="store_true", help="no chrony: correct per robot")
    parser.add_argument("--show-robot", default="224", help="the robot whose show loop must wait")
    parser.add_argument(
        "--no-show-check", action="store_true", help="no show loop runs (tests only); say so"
    )
    args = parser.parse_args()
    # Review R16: the shared venv imports another checkout unless run from this one.
    print(f"code: {Path(dimos.__file__).parent.parent}")
    if args.no_show_check:
        print("WARNING: the show loop's state is not checked before a start")
    if (args.after or args.closing) and not args.loop:
        parser.error("--after and --closing go with --loop")
    console = Console(
        EventFleet(
            urls=_robots(args.robot),
            pairs_file=args.pairs.expanduser(),
            correct_clock=args.correct_clock,
            show_robot=None if args.no_show_check else args.show_robot,
        ),
        songs=args.loop,
        applause=args.after,
        closing=args.closing,
        rounds=args.rounds,
    )
    console.fleet.start()
    if args.loop:
        after = f", each with {args.after}" if args.after else ""
        end = f" -> {args.closing}" if args.closing else ""
        times = "once" if args.rounds == 1 else f"{args.rounds} rounds"
        print(f"show (l), {times}: {' -> '.join(args.loop)}{after}{end}; c: the closing next")
    print(f"songs: {', '.join(console.fleet.pairs)}.  {console.legend}")
    try:
        while console.key(input("> ").strip()):
            pass
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        console.close()


if __name__ == "__main__":
    main()
