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

"""Pure rules for the 12/23 event's two-robot synchronized dance (event sync design 4.2-4.4).

The event differs from the fleet (sonic_motion_fleet_core) on purpose: the two robots play
different motion files and only one plays music, so their play conditions are checked in three
parts (between the robots, against an approved table, the music setting), there is no root
heartbeat, and the clock may be corrected per robot instead of required to agree. No I/O except
reading the approved table.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field as dc_field
import json
import math
from pathlib import Path
import re
from typing import Any, Literal, NamedTuple

from dimos.robot.unitree.g1.sonic_motion_fleet_core import MIN_SYNC_HOLD_S, dex3_problem

PAIR_FIELDS: tuple[str, ...] = (
    "frames",
    "duration_s",
    "speed",
    "hold_s",
    "ramp_s",
    "settle_s",
    "look",
    "return_s",
    "enter_blend",
)
# Each pair field's own check: frames, look > 0 (int); durations and speed > 0; waits >= 0.
_FIELD_OK: dict[str, Callable[[Any], bool]] = {
    "frames": lambda v: isinstance(v, int) and not isinstance(v, bool) and v > 0,
    "look": lambda v: isinstance(v, int) and not isinstance(v, bool) and v > 0,
    "duration_s": lambda v: _finite(v) and v > 0,
    "speed": lambda v: _finite(v) and v > 0,
    "return_s": lambda v: _finite(v) and v > 0,
    "hold_s": lambda v: _finite(v) and v >= 0,
    "ramp_s": lambda v: _finite(v) and v >= 0,
    "settle_s": lambda v: _finite(v) and v >= 0,
    "enter_blend": lambda v: isinstance(v, bool),
}
EVENT_ROBOTS = ("224", "222")
MUSIC_ROBOT = "224"
TARGET_S = 0.020
LIMIT_S = 0.050
_SHA = re.compile(r"^[0-9a-f]{64}$")
_NAME = re.compile(r"^[A-Za-z0-9_]{1,64}$")  # as the event endpoint accepts


def _finite(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


@dataclass(frozen=True)
class Approved:
    """One robot's approved files for a song. music_sha256 None: this robot plays no music.
    motion: the motion's name in that robot's kit (what the coordinator asks it to prepare).
    hand_pose: the hands it must play with ("open" or "fist"); None: not pinned. A _dex3 motion
    needs "fist" (the robot refuses it otherwise)."""

    motion_sha256: str
    music_sha256: str | None
    motion: str = ""
    hand_pose: str | None = None
    line: str | None = None  # the announcement before this song in the loop (the music robot)
    line_sha256: str | None = None


def load_pairs(
    path: Path, robots: tuple[str, ...] = EVENT_ROBOTS, music_robot: str = MUSIC_ROBOT
) -> dict[str, dict[str, Approved]]:
    """The approved table: {song: {robot: {"motion_sha256", "music_sha256"|null, ...}}}. Every
    song names exactly `robots`; only `music_robot` may have a music hash, every other robot null.
    Every entry must name music_sha256 itself: a song plays no music only when all of them are an
    explicit null (a quiet motion, such as a wave), never because the field was left out. Such a
    motion must have no music file in any kit: the robots report the file they have, played or
    not, and check_prepared refuses it. A robot whose whole entry is an explicit null stands while
    the others play (224's closing); it is left out of the result. The music robot always plays."""
    try:
        data = json.loads(path.read_text())
    except (OSError, ValueError) as error:
        raise ValueError(f"cannot read the approved table {path}: {error}") from error
    if not isinstance(data, dict) or not data:
        raise ValueError("the approved table must be an object of songs")
    out: dict[str, dict[str, Approved]] = {}
    for song, entries in data.items():
        if not isinstance(entries, dict) or set(entries) != set(robots):
            raise ValueError(f"song {song!r}: expected exactly the robots {list(robots)}")
        out[song] = {}
        for robot, entry in entries.items():
            if entry is None and robot != music_robot:
                continue
            name = entry.get("motion") if isinstance(entry, dict) else None
            if not isinstance(name, str) or not _NAME.match(name):
                raise ValueError(f"{song}/{robot}: motion must be a kit motion name")
            motion = entry.get("motion_sha256") if isinstance(entry, dict) else None
            if "music_sha256" not in entry:
                raise ValueError(f"{song}/{robot}: music_sha256 is missing (null: no music)")
            music = entry["music_sha256"]
            if not isinstance(motion, str) or not _SHA.match(motion):
                raise ValueError(f"{song}/{robot}: motion_sha256 must be 64 hex digits")
            if music is not None and (not isinstance(music, str) or not _SHA.match(music)):
                raise ValueError(f"{song}/{robot}: music_sha256 must be 64 hex digits or null")
            if music is not None and robot != music_robot:
                raise ValueError(f"{song}/{robot}: only {music_robot} plays music")
            hand = entry.get("hand_pose")
            if hand not in (None, "open", "fist"):
                raise ValueError(f"{song}/{robot}: hand_pose must be open or fist")
            line, line_sha = entry.get("line"), entry.get("line_sha256")
            if (line is None) != (line_sha is None):
                raise ValueError(f"{song}/{robot}: line and line_sha256 go together")
            if line is not None and robot != music_robot:
                raise ValueError(f"{song}/{robot}: only {music_robot} speaks")
            if line is not None and not (isinstance(line, str) and _NAME.match(line)):
                raise ValueError(f"{song}/{robot}: line must be a name")
            if line_sha is not None and not (isinstance(line_sha, str) and _SHA.match(line_sha)):
                raise ValueError(f"{song}/{robot}: line_sha256 must be 64 hex digits")
            out[song][robot] = Approved(motion, music, name, hand, line, line_sha)
    return out


def check_prepared(
    song: str,
    replies: dict[str, dict[str, Any]],
    pairs: dict[str, dict[str, Approved]],
    announce: bool = False,
    stops: dict[str, int] | None = None,
) -> list[str]:
    """Problems with the robots' prepare replies (empty: all good): the pair fields must agree
    between the robots, each motion must be the approved one, the music must be as approved, and
    with `announce` the announcement too. `stops`: each robot's count of operator stops when the
    loop was started; another count now means that a person stopped it since."""
    approved = pairs.get(song)
    if approved is None:
        return [f"song {song!r} is not in the approved table"]
    problems: list[str] = []
    conditions: dict[str, dict[str, Any]] = {}
    for robot, reply in replies.items():
        cond = reply.get("conditions") if isinstance(reply, dict) else None
        if not (isinstance(reply, dict) and reply.get("ok") is True and isinstance(cond, dict)):
            text = reply.get("text") if isinstance(reply, dict) else None
            problems.append(f"{robot}: not prepared ({text or 'bad reply'})")
            continue
        if stops is not None and reply.get("stops") != stops.get(robot):
            problems.append(f"{robot}: a stop or pause was pressed at the robot")
        if reply.get("needs_release") is not True or reply.get("play_check") is not True:
            # it would play on the keepalives alone, or on with a dead pose input
            problems.append(f"{robot}: runs an older player without the release or the play check")
            continue
        bad = [f for f in PAIR_FIELDS if not _FIELD_OK[f](cond.get(f))]
        if bad:
            problems.append(f"{robot}: missing or bad play conditions {bad}")
            continue
        conditions[robot] = cond
        if cond["hold_s"] < MIN_SYNC_HOLD_S:
            problems.append(f"{robot}: hold_s is under {MIN_SYNC_HOLD_S:g} s, too short to release")
        want = approved.get(robot)
        if want is None:
            problems.append(f"{robot}: not in the approved table for {song!r}")
            continue
        if (dex3 := dex3_problem(want.motion, cond)) is not None:
            problems.append(f"{robot}: {dex3}")
        if want.hand_pose is not None and cond.get("hand_pose") != want.hand_pose:
            problems.append(
                f"{robot}: hands are {cond.get('hand_pose')}, approved {want.hand_pose}"
            )
        if cond.get("motion_sha256") != want.motion_sha256:
            problems.append(f"{robot}: motion is not the approved file")
        if announce and cond.get("line_sha256") != want.line_sha256:
            problems.append(f"{robot}: the line is not the approved line")
        if "music_sha256" not in cond:  # left out is not "no music file"
            problems.append(f"{robot}: does not report its music file")
        elif cond["music_sha256"] != want.music_sha256:
            problems.append(
                f"{robot}: its kit has a music file, but it is approved without music"
                if want.music_sha256 is None
                else f"{robot}: music is not the approved music"
            )
    for robot in set(approved) - set(replies):
        problems.append(f"{robot}: no prepare reply")
    names = sorted(conditions)
    for field in PAIR_FIELDS:
        values = {robot: conditions[robot].get(field) for robot in names}
        if len(set(map(repr, values.values()))) > 1:
            problems.append(f"{field} differs between the robots: {values}")
    return problems


def event_ready(status: Any, show_required: bool) -> str | None:
    """None when the robot can join the event's sync dance, else the first reason it cannot.
    As the fleet's ready() without the root heartbeat (the event runs no dimos root); with
    show_required the robot's show loop must have reached SHOW_WAITING."""
    if not isinstance(status, dict) or "state" not in status:
        return "no valid status"
    if status["state"] != "idle":
        return f"not idle ({status['state']})"
    if not status.get("engaged"):
        return "not engaged"
    if not status.get("approved"):
        return f"needs a new engage: {status.get('why') or 'see the robot'}"
    if not status.get("feedback_fresh"):
        return "no fresh feedback from the SONIC deploy"
    if not status.get("planner_active"):
        return "the deploy does not report planner control"
    if status.get("detached"):
        return "detached"
    if show_required:
        show = status.get("show")
        state = show.get("state") if isinstance(show, dict) else None
        if state != "SHOW_WAITING":
            return f"the show loop is not waiting ({state or 'no show state'})"
    return None


class ClockSample(NamedTuple):
    """One clock probe: workstation wall and monotonic times just before and just after the
    request, and the robot's wall time in the answer."""

    t0_wall: float
    t1_wall: float
    robot_wall: float
    t0_mono: float
    t1_mono: float


MIN_SAMPLES = 10  # valid samples per robot, of CLOCK_PROBES tries (review R20)
MAX_RTT_S = 0.5  # a longer round trip says nothing useful about the clock
WALL_JUMP_S = 0.005  # wall and monotonic disagree by more: the workstation clock changed
MAX_WINDOW_S = 10.0  # all robots' samples within this span (interleaved probes)
CLOCK_JUMP_S = 0.005  # a sample off the best offset by more than both round trips allow (R24)


@dataclass(frozen=True)
class ClockPlan:
    """The clock estimate before a start. estimate_s is the clock part of the start error only:
    scheduling, tick alignment and controller delays come on top (design 4.3, review R8)."""

    offsets: dict[str, float]  # robot clock minus workstation clock, s
    uncertainty: dict[str, float]  # half the shortest round trip, s
    estimate_s: float
    verdict: Literal["target", "allowed", "refuse"]
    text: str
    samples: dict[str, tuple[int, int]] = dc_field(default_factory=dict)  # robot -> (valid, tried)


def _valid(x: ClockSample) -> bool:
    if not all(_finite(v) for v in x):
        return False
    rtt = x.t1_mono - x.t0_mono
    return 0.0 <= rtt <= MAX_RTT_S and abs((x.t1_wall - x.t0_wall) - rtt) <= WALL_JUMP_S


def plan_clock(
    samples: dict[str, list[ClockSample]], correct: bool, tried: dict[str, int] | None = None
) -> ClockPlan:
    """The shortest valid round trip per robot gives its offset and uncertainty. A sample is
    valid when its numbers are finite, its round trip (monotonic) is 0-0.5 s and the workstation
    wall clock moved as the monotonic one did. Refused with fewer than MIN_SAMPLES valid samples
    per robot or when the samples span more than MAX_WINDOW_S. Without correction (synced clocks
    assumed) the estimate is the offset spread plus the uncertainties; with correction it is the
    uncertainties alone."""
    offsets: dict[str, float] = {}
    uncertainty: dict[str, float] = {}
    counts: dict[str, tuple[int, int]] = {}
    valid_all: list[ClockSample] = []
    for robot, plist in samples.items():
        good = [x for x in plist if _valid(x)]
        counts[robot] = (len(good), (tried or {}).get(robot, len(plist)))
        if len(good) < MIN_SAMPLES:
            n, t = counts[robot]
            return ClockPlan(offsets, uncertainty, math.inf, "refuse",
                             f"too few valid clock samples from {robot} ({n} of {t})", counts)  # fmt: skip
        valid_all += good
        best = min(good, key=lambda x: x.t1_mono - x.t0_mono)
        offsets[robot] = best.robot_wall - (best.t0_wall + best.t1_wall) / 2
        uncertainty[robot] = (best.t1_mono - best.t0_mono) / 2
    if valid_all:
        span = max(x.t1_mono for x in valid_all) - min(x.t0_mono for x in valid_all)
        if span > MAX_WINDOW_S:
            return ClockPlan(offsets, uncertainty, math.inf, "refuse",
                             f"clock samples span {span:.1f} s (limit {MAX_WINDOW_S:g} s)", counts)  # fmt: skip
        # Review R24: the clocks must also hold still between the samples. The workstation's
        # wall-minus-monotonic stays put, and every sample of a robot agrees with its best one
        # within both round trips; else a clock was set during the check.
        ws = [x.t0_wall - x.t0_mono for x in valid_all]
        if max(ws) - min(ws) > WALL_JUMP_S:
            return ClockPlan(offsets, uncertainty, math.inf, "refuse",
                             "the workstation clock changed during the check; measure again", counts)  # fmt: skip
        for robot, plist in samples.items():
            for x in filter(_valid, plist):
                off = x.robot_wall - (x.t0_wall + x.t1_wall) / 2
                room = (x.t1_mono - x.t0_mono) / 2 + uncertainty[robot] + CLOCK_JUMP_S
                if abs(off - offsets[robot]) > room:
                    return ClockPlan(offsets, uncertainty, math.inf, "refuse",
                                     f"robot {robot}'s clock changed during the check; measure again", counts)  # fmt: skip
    estimate = sum(uncertainty.values())
    if not correct and offsets:
        estimate += max(offsets.values()) - min(offsets.values())
    verdict: Literal["target", "allowed", "refuse"] = (
        "target" if estimate <= TARGET_S else "allowed" if estimate <= LIMIT_S else "refuse"
    )
    parts = ", ".join(
        f"{r} {offsets[r] * 1000:+.1f}±{uncertainty[r] * 1000:.1f} ms "
        f"({counts[r][0]}/{counts[r][1]} samples)"
        for r in sorted(offsets)
    )
    mode = "corrected" if correct else "synced clocks assumed"
    text = f"clock ({mode}): estimate {estimate * 1000:.1f} ms -> {verdict} ({parts})"
    return ClockPlan(offsets, uncertainty, estimate, verdict, text, counts)


def start_for(robot: str, t_wall: float, plan: ClockPlan, correct: bool) -> float:
    """The start time to send `robot`, on its own wall clock."""
    return t_wall + plan.offsets[robot] if correct else t_wall


def skew_verdict(start_error_s: dict[str, float], clock_estimate_s: float) -> tuple[float, str]:
    """Dispatch skew between two robots (difference of their start errors, each measured on the
    robot's own clock against the time it was sent) and its verdict. The clock estimate bounds
    how wrong the skew can be: "target"/"allowed" only when the bound is within the limit,
    "fail" only when the skew is over the limit even at its best, otherwise "undecided"."""
    a, b = list(start_error_s.values())
    skew = abs(a - b)
    if skew + clock_estimate_s <= TARGET_S:
        return skew, "target"
    if skew + clock_estimate_s <= LIMIT_S:
        return skew, "allowed"
    if skew - clock_estimate_s > LIMIT_S:
        return skew, "fail"
    return skew, "undecided"
