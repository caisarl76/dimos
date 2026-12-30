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

"""The 12/23 event's coordinator on the workstation (event sync design 4.1-4.6a).

The fleet coordinator (SonicMotionFleet: status polls, leases, a member that leaves stops the
others, results, unknown after a wait) with two changes: it reaches each robot's event endpoint
over HTTP instead of dimos RPC, and the setup uses the event rules (no root heartbeat, the show
loop must wait on 224, the clock may be corrected per robot, each robot plays its own approved
motion and only 224 plays music). Run it from demo_event_sync.py.
"""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path
import time
from typing import Any

import requests

from dimos.robot.unitree.g1.sonic_event_rules import (
    EVENT_ROBOTS,
    WALL_JUMP_S,
    ClockPlan,
    ClockSample,
    check_prepared,
    event_ready,
    load_pairs,
    plan_clock,
    skew_verdict,
    start_for,
)
from dimos.robot.unitree.g1.sonic_motion_fleet import SonicMotionFleet, _SyncRun

CLOCK_PROBES = 30  # per robot; Wi-Fi: more probes for one short round trip (design 4.3)
STOPS_FRESH_S = 1.0  # the polls run at 5 Hz
STARTED = "Synchronized run"  # how a play_song reply begins when a run was started
STOPPED = "Stopped during the setup; nothing started."
CLOCK_FAILED = "Clock check failed"  # and when only the clock check refused it
LINE_LEAD_S = 8.0  # from the prepare to the dance with an announcement before it
APPLAUSE_LEAD_S = 4.5  # from the prepare to the applause: its hold, 1 s and the calls
CLOCK_BUDGET_S = 6.0  # the whole clock check, both robots (review R17)
CLOCK_CALL_S = 0.5

_POSTS = {
    "sync_commit": "/commit",
    "sync_cancel": "/cancel",
    "sync_keepalive": "/keepalive",
    "sync_release": "/release",
    "stop_run": "/stop_run",
}


def _result(res: Any) -> str:
    """A member's result as the event reports it: an ending the executor did not confirm is
    never a success (review R9)."""
    if not isinstance(res, dict):
        return "unknown"
    if "unknown" in res or "detached" in res:
        return "unknown"
    if "not_started" in res:
        return "not_started"
    return "confirmed" if res.get("confirmed") is True else "failed"


class EventFleet(SonicMotionFleet):
    """Two robots, one song, a synchronized start; a robot that stops stops the other."""

    _own_stop_reference = False  # _set_up checks stop_counts (review R23)
    _rpc_slots = False  # the event endpoint over HTTP, not _executor_i

    def __init__(
        self,
        urls: dict[str, str],
        pairs_file: Path,
        correct_clock: bool = False,
        show_robot: str | None = "224",
        music_robot: str = "224",
        **kwargs: Any,
    ) -> None:
        if music_robot not in urls:
            raise ValueError(f"music robot {music_robot!r} is not one of {sorted(urls)}")
        # A bad table, or music for another robot than music_robot, fails before anything runs.
        self.pairs = load_pairs(pairs_file, music_robot=music_robot)
        # Review R21: a wrong setup fails here, before anything runs.
        for song, robots in self.pairs.items():
            if set(urls) != set(EVENT_ROBOTS) or not set(robots) <= set(urls):
                raise ValueError(
                    f"robots {sorted(urls)} do not match the table's {song!r}: {sorted(robots)}"
                )
        if len(set(urls.values())) != len(urls):
            raise ValueError(f"two robots share an endpoint: {urls}")
        if show_robot is not None and show_robot not in urls:
            raise ValueError(f"show robot {show_robot!r} is not one of {sorted(urls)}")
        super().__init__(robot_ids=list(urls), **kwargs)
        self.urls = dict(urls)
        self.correct_clock = correct_clock
        self.show_robot = show_robot
        self.music_robot = music_robot
        self._clock: dict[str, ClockPlan] = {}
        self._starts: dict[str, dict[str, float]] = {}  # run_id -> robot -> start sent
        # Review R23: operator stops counted, so a stop that comes after a start was asked for
        # but before its run is registered still cancels it.
        self._stops = 0
        self._stopped_at = ""  # the robot where the last stop was pressed; "": here
        self._seen_stops: dict[str, int] = {}  # each robot's own count, from its last answer
        self._start_after = 0
        # The current play_song's options (under _setup).
        self._announce = False
        self._want_stops: dict[str, int] | None = None
        self._unwanted: Callable[[], bool] = lambda: False
        self._run_stops: dict[str, int] | None = None  # _want_stops of the run that was taken
        self._lead_s = self.config.lead_s

    # ------------------------------------------------------------------ transport

    def _call(self, robot: str, method: str, *args: Any, timeout: float | None = None) -> Any:
        """One HTTP request to `robot`'s event endpoint (a new connection each time, so a late
        answer can never be read as the answer to a later request)."""
        t = self.config.call_timeout_s if timeout is None else timeout
        url = self.urls[robot]
        if method == "get_motion_status":
            reply = requests.get(url + "/status", timeout=t)
        elif method == "clock_probe":
            reply = requests.get(url + "/clock", timeout=t)
        elif method == "sync_prepare":
            run_id, name, music, start, line = args
            body = {"run_id": run_id, "name": name, "music": music, "start_wall_s": start}
            if line:
                body["line"] = line
            reply = requests.post(url + "/prepare", json=body, timeout=t)
        elif method in _POSTS:
            reply = requests.post(url + _POSTS[method], json={"run_id": args[0]}, timeout=t)
        else:
            raise LookupError(f"{method} is not on the event endpoint")
        if reply.status_code != 200:
            raise RuntimeError(f"robot {robot} {method}: HTTP {reply.status_code} {reply.text}")
        answer = reply.json()
        self._note_stops(robot, answer)
        return answer

    def _note_stops(self, robot: str, answer: Any) -> None:
        """A stop pressed at a robot, first told by any of its answers, counts as one pressed here:
        no start asked for before it goes on, also when that answer was the robot's last."""
        stops = answer.get("stops") if isinstance(answer, dict) else None
        if isinstance(stops, int):
            with self._lock:
                if self._seen_stops.setdefault(robot, stops) != stops:
                    self._seen_stops[robot] = stops
                    self._stops += 1
                    self._stopped_at = robot

    def _stop_robots(self, robots: list[str]) -> dict[str, str]:
        """The event endpoint stops only the sync run (stop_run of the current run id)."""
        with self._lock:
            run = self._run
        if run is None:
            return {robot: "no synchronized run" for robot in robots}
        run_id = run.run_id
        replies = self._all(
            robots, lambda robot: self._call(robot, "stop_run", run_id, timeout=3.0)
        )
        return {
            robot: str(reply.get("text", "")) if isinstance(reply, dict)
            else f"no answer ({type(reply).__name__})"
            for robot, reply in replies.items()
        }  # fmt: skip

    # ------------------------------------------------------------------ the event's start

    def stop_count(self) -> int:
        """Operator stops so far; read it when a start is asked for, pass it to play_song."""
        with self._lock:
            return self._stops

    def stop_counts(self) -> tuple[int, dict[str, int]] | None:
        """stop_count() and each robot's own count of operator stops, as last polled, at one moment
        (no request: a stop pressed after this call is never in it). None: a robot has no fresh
        status, or an older player."""
        now, out = time.monotonic(), {}
        with self._lock:
            for robot in self._robots.values():
                stops = (robot.status or {}).get("stops")
                if not isinstance(stops, int) or now - robot.status_t > STOPS_FRESH_S:
                    return None
                out[robot.id] = stops
            return self._stops, out

    def _stopped(self, run: _SyncRun, phase: str) -> bool:
        return super()._stopped(run, phase) or (phase == "setup" and self._unwanted())

    def idle_since(self, t_mono: float) -> bool:
        """Every robot said it is idle in a status asked for after `t_mono`."""
        with self._lock:
            return all(
                r.status_t >= t_mono and (r.status or {}).get("state") == "idle"
                for r in self._robots.values()
            )

    def _halt_run(self, why: str) -> list[str]:
        with self._lock:
            self._stops += 1
            self._stopped_at = ""
        return super()._halt_run(why)

    def play_song(
        self,
        song: str,
        after: int | None = None,
        announce: bool = False,
        stops: dict[str, int] | None = None,
        lead_s: float | None = None,
        unwanted: Callable[[], bool] = lambda: False,
    ) -> str:
        """Start `song` on both robots at the same time (the approved table names each robot's
        motion and the music robot). Returns once the start time is set, or why nothing started.
        `after` is stop_count() when the start was asked for: a stop since then cancels it.
        `announce`: the music robot says the song's line first. `stops`: the robots' counts at
        the same moment as `after`: a stop pressed at a robot since then cancels the start too.
        `unwanted`: asked until the commit; once true, nothing starts (it must not use the
        fleet)."""
        if not self._setup.acquire(blocking=False):
            return "A synchronized run is being set up; nothing started."
        try:
            with self._lock:
                self._start_after = self._stops if after is None else after
            self._announce, self._want_stops, self._unwanted = announce, stops, unwanted
            self._lead_s = self.config.lead_s if lead_s is None else lead_s
            reply = self._play_all(song, self.music_robot, self._has_music(song))
            if reply == STOPPED and self._stopped_at:
                reply += f" A stop or pause was pressed at the robot {self._stopped_at}."
            return reply
        finally:
            self._want_stops = None  # this start's only; the run keeps _run_stops
            self._setup.release()

    def _members(self, name: str) -> list[str]:
        # An unknown song: every robot; _set_up refuses it. A robot with a null entry stands.
        return [r for r in self._robots if r in self.pairs.get(name, self._robots)]

    def _coordinate_once(self, now: float) -> None:
        """Also: a stop pressed at a robot that only stands in this run (224's closing) finds no
        motion there; its count ends the others' run. A standing robot that does not answer ends
        nothing: its player may be switched off already."""
        with self._lock:
            run, want = self._run, self._run_stops
            if run is not None and run.phase == "active" and want is not None:
                for robot in set(self._robots) - set(run.members):
                    stops = (self._robots[robot].status or {}).get("stops")
                    if isinstance(stops, int) and stops != want[robot]:
                        run.keep.clear()  # as for a member that left the plan
                        run.phase = "stopping"
                        run.why = f"robot {robot}: a stop or pause was pressed"
        super()._coordinate_once(now)

    def _has_music(self, song: str) -> bool:
        return any(a.music_sha256 is not None for a in self.pairs.get(song, {}).values())

    def _set_up(self, run: _SyncRun, name: str, music_robot: str, music: bool) -> str:
        members, run_id = run.members, run.run_id
        stopped = STOPPED
        with self._lock:  # the run is registered now, so a later stop reaches it directly
            if self._stops != self._start_after:
                return stopped
            self._run_stops = self._want_stops  # a start refused later does not change it
        approved = self.pairs.get(name)
        if approved is None:
            return f"Song {name!r} is not in the approved table; nothing started."
        if set(approved) != set(members):
            return f"The approved table names {sorted(approved)}, not {sorted(members)}; nothing started."
        if music_robot != self.music_robot or music != self._has_music(name):
            # The inherited play_motion_all takes its own music arguments; the table decides.
            return f"The music of {name!r} is set by the approved table; nothing started."
        everyone = set(self._robots)
        if set(members) != everyone and set(self._want_stops or {}) != everyone:
            return f"{name!r} needs the robots' stop counts (stops); nothing started."
        # 1. Both ready, from a fresh read; the show loop on its robot must wait (design 4.5b).
        for robot in members:
            try:
                status = self._call(robot, "get_motion_status", timeout=1.0)
            except Exception as error:
                return f"Robot {robot} does not answer ({type(error).__name__}); nothing started."
            why = event_ready(status, show_required=robot == self.show_robot)
            if why is not None:
                return f"Robot {robot} is not ready: {why}. Nothing started."
        if self._stopped(run, "setup"):
            return stopped
        # 2. Clocks (design 4.3): the estimate is the clock part of the start error only. The
        # robots' probes alternate, so both are measured in the same window; a stop or the
        # budget ends the check (review R17, R20).
        samples: dict[str, list[ClockSample]] = {robot: [] for robot in members}
        tried = dict.fromkeys(members, 0)
        end = time.monotonic() + CLOCK_BUDGET_S
        wall_base = time.time() - time.monotonic()
        for _ in range(CLOCK_PROBES):
            if time.monotonic() > end:
                break
            for robot in members:
                if self._stopped(run, "setup"):
                    return stopped
                tried[robot] += 1
                t0w, t0m = time.time(), time.monotonic()
                try:
                    wall = float(self._call(robot, "clock_probe", timeout=CLOCK_CALL_S)["wall_s"])
                except Exception:
                    continue
                samples[robot].append(ClockSample(t0w, time.time(), wall, t0m, time.monotonic()))
        plan = plan_clock(samples, self.correct_clock, tried)
        if plan.verdict == "refuse":
            return f"{CLOCK_FAILED}: {plan.text}. Nothing started."
        with self._lock:
            self._clock[run_id] = plan
        if self._stopped(run, "setup"):
            return stopped
        # 3. Prepare: each robot its approved motion, its own start time, music as approved.
        # One wall/monotonic pair for the whole run: a later step of this host's clock moves
        # neither T (the robots keep it on their monotonic clocks) nor the release limit.
        t_now, t_mono = time.time(), time.monotonic()
        if abs((t_now - t_mono) - wall_base) > WALL_JUMP_S:
            return (
                "The workstation clock was set during the clock check; nothing started. Try again."
            )
        t_wall = t_now + self._lead_s
        starts = {robot: start_for(robot, t_wall, plan, self.correct_clock) for robot in members}
        with self._lock:
            self._starts[run_id] = starts
        replies = self._all(
            members,
            lambda robot: self._call(
                robot,
                "sync_prepare",
                run_id,
                approved[robot].motion,
                approved[robot].music_sha256 is not None,
                starts[robot],
                (approved[robot].line or "") if self._announce else "",
                timeout=self.config.prepare_timeout_s,
            ),
        )
        if self._stopped(run, "setup"):
            self._cancel_all(members, run_id)
            return stopped
        # 4. The event checks (review R7, R12): same play conditions, approved files, music.
        answers = {
            robot: reply if isinstance(reply, dict)
            else {"ok": False, "text": f"no answer ({type(reply).__name__})"}
            for robot, reply in replies.items()
        }  # fmt: skip
        problems = check_prepared(name, answers, self.pairs, self._announce, self._want_stops)
        if problems:
            self._cancel_all(members, run_id)
            return f"{'; '.join(problems)}. Nothing started."
        # 5. Commit, as the fleet: leases only once every commit succeeded.
        with self._lock:
            stop_before_commit = run.phase != "setup" or self._unwanted()
            if not stop_before_commit:
                run.phase, run.since = "committing", time.monotonic()
                # The earliest T of any robot's own clock: the release is judged before that.
                early = min(starts[r] - plan.offsets[r] - plan.uncertainty[r] for r in members)
                run.start_mono = t_mono + (early - t_now)
        if stop_before_commit:
            self._cancel_all(members, run_id)
            return stopped
        commits = self._all(
            members,
            lambda robot: self._call(
                robot, "sync_commit", run_id, timeout=self.config.prepare_timeout_s
            ),
        )
        bad = [r for r, v in commits.items() if not (isinstance(v, dict) and v.get("ok"))]
        with self._lock:
            halted = run.phase != "committing"
            if not halted and bad:
                run.phase = "cancelled"
                run.why = f"commit failed on robot {', '.join(bad)}"
            elif not halted:
                run.phase = "active"
                run.keep = set(members)
        if halted:
            self._cancel_all(members, run_id)
            return stopped
        if bad:
            self._cancel_all(members, run_id)
            return (
                f"Commit failed on robot {', '.join(bad)}; the run was cancelled. Nothing started."
            )
        lead = self._lead_s - (time.monotonic() - t_mono)
        sound = f"music from {music_robot}" if music else "no music"
        return f"{STARTED} {run_id[:8]} of {name!r} starts in {lead:.1f} s ({sound}); {plan.text}."

    # ------------------------------------------------------------------ the report

    def event_report(self) -> dict[str, Any]:
        """The current or last run: per robot confirmed / failed / unknown / not_started, the
        end reasons, and the measured dispatch skew with its verdict (design 4.4)."""
        with self._lock:
            run = self._run
            if run is None:
                return {"phase": None}
            plan = self._clock.get(run.run_id)
            starts = dict(self._starts.get(run.run_id, {}))
            results = dict(run.results)
            phase, why, alarm = run.phase, run.why, run.alarm
            released = set(run.released_t)
        errors = {
            m: float(r["start_error_s"])
            for m, r in results.items()
            if isinstance(r, dict) and isinstance(r.get("start_error_s"), (int, float))
        }
        skew = skew_verdict(errors, plan.estimate_s) if len(errors) == 2 and plan else None
        return {
            "run_id": run.run_id,
            "song": run.name,
            "phase": phase,
            "why": why,
            "alarm": alarm,
            "results": {m: _result(r) for m, r in results.items()},
            "end_reasons": {
                m: r.get("end_reason") for m, r in results.items() if isinstance(r, dict)
            },
            "clock": plan.text if plan else None,
            "clock_offsets_s": dict(plan.offsets) if plan else None,
            "starts_sent_wall_s": starts,
            "start_error_s": errors,
            # A robot played: it says so, or it had the go and its result is lost.
            "played": bool(errors)
            or any(m in released and _result(r) == "unknown" for m, r in results.items()),
            "skew_s": skew[0] if skew else None,
            "skew": skew[1] if skew else None,
        }
