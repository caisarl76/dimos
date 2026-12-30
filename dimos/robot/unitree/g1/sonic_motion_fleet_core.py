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

"""Pure fleet-coordination rules for the G1 fleet dance (fleet motion design 6.3 to 6.10).

No I/O, no threads, no RPC. The fleet coordinator feeds these functions the status dicts and
timings it collected, and acts on the answers.
"""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass
import math
from typing import Any, Literal

# (t0, t1, wall_s): workstation wall time before the call, after the answer, and the robot's wall
# time read in its handler.
Probe = tuple[float, float, float]

# A motion checked with closed fists at speed 1.0 only (Dex3 dance check): any name that holds it,
# in any case.
DEX3_SUFFIX = "_dex3"


def dex3_problem(motion: str, conditions: Any) -> str | None:
    """Why a prepared `motion` must not play with these conditions, or None. A _dex3 motion needs
    a reply that says hand_pose "fist" and speed 1.0: a player without hand_pose (older than the
    Dex3 rule) sends open hands, so it is refused too."""
    if DEX3_SUFFIX not in motion.lower():
        return None
    cond = conditions if isinstance(conditions, dict) else {}
    if cond.get("hand_pose") != "fist" or cond.get("speed") != 1.0:
        return (
            f"{motion} plays only with closed fists at speed 1.0; the robot reports hand_pose "
            f"{cond.get('hand_pose')!r}, speed {cond.get('speed')!r}"
        )
    return None


# A sync run's hold must fit the release: pose mode confirmed (about 0.4 s), a status read, the
# release and its answer (calls of up to 0.3 s on slow Wi-Fi), 0.3 s before T.
MIN_SYNC_HOLD_S = 1.5


@dataclass(frozen=True)
class ClockVerdict:
    """Result of the clock check across robots."""

    ok: bool
    offsets: dict[str, tuple[float, float]]  # robot -> (offset_s, uncertainty_s)
    pairs: list[tuple[str, str, float]]  # (a, b, error_s) for every pair
    text: str


def clock_pairs(probes: dict[str, list[Probe]], limit_s: float = 0.010) -> ClockVerdict:
    """Estimate each robot's clock offset and check every pair is within the limit."""
    offsets: dict[str, tuple[float, float]] = {}
    for robot, plist in probes.items():
        if not plist:
            return ClockVerdict(False, offsets, [], f"clock check: no probe answers from {robot}")
        t0, t1, wall = min(plist, key=lambda p: p[1] - p[0])
        offsets[robot] = (wall - (t0 + t1) / 2, (t1 - t0) / 2)

    names = list(offsets)
    pairs: list[tuple[str, str, float]] = []
    for i, a in enumerate(names):
        for b in names[i + 1 :]:
            err = abs(offsets[a][0] - offsets[b][0]) + offsets[a][1] + offsets[b][1]
            pairs.append((a, b, err))

    ok = all(err <= limit_s for _, _, err in pairs)
    if not pairs:
        return ClockVerdict(True, offsets, pairs, "clock check: one robot, nothing to compare")
    a, b, err = max(pairs, key=lambda p: p[2])
    text = (
        f"clock check: {a}-{b} error {err * 1000:.1f} ms "
        f"(offsets {offsets[a][0] * 1000:+.1f}/{offsets[b][0] * 1000:+.1f} ms, "
        f"uncertainty {offsets[a][1] * 1000:.1f}/{offsets[b][1] * 1000:.1f} ms), "
        f"limit {limit_s * 1000:.1f} ms"
    )
    return ClockVerdict(ok, offsets, pairs, text)


def conditions_differ(conditions: dict[str, dict[str, Any]]) -> list[tuple[str, str]]:
    """List (robot, item) where a robot's play condition differs from the first robot's."""
    if len(conditions) < 2:
        return []
    robots = list(conditions)
    ref = conditions[robots[0]]
    missing = object()
    out: list[tuple[str, str]] = []
    for robot in robots[1:]:
        cond = conditions[robot]
        for item in set(ref) | set(cond):
            if ref.get(item, missing) != cond.get(item, missing):
                out.append((robot, item))
    return sorted(out)


def _number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def valid_status(status: Any) -> bool:
    """True when the status has every field the fleet logic reads, with the right types and
    finite numbers. Anything else is a failed read (it never reaches the arithmetic)."""
    if not isinstance(status, dict):
        return False
    last = status.get("last")
    return (
        isinstance(status.get("state"), str)
        and isinstance(status.get("leaving"), str)
        and isinstance(status.get("detached"), bool)
        and isinstance(status.get("run_id"), (str, type(None)))
        and _number(status.get("lag_s"))
        and _number(status.get("lag_max_s"))
        and (status.get("start_error_s") is None or _number(status.get("start_error_s")))
        and (last is None or (isinstance(last, dict) and isinstance(last.get("run_id"), str)))
    )


def ready(status: Any) -> str | None:
    """None when the robot can join a sync run, else the first reason it cannot."""
    if not isinstance(status, dict) or "state" not in status:
        return "no valid status"
    state = status["state"]
    if state != "idle":
        return f"not idle ({state})"
    if not status.get("engaged"):
        return "not engaged"
    if not status.get("approved"):
        return f"needs a new engage: {status.get('why') or 'see the robot'}"
    if not status.get("feedback_fresh"):
        return "no fresh feedback from the SONIC deploy"
    if not status.get("planner_active"):
        return "the deploy does not report planner control"
    if status.get("heartbeat_fresh") is not True:
        return "no fresh root heartbeat"
    if status.get("detached"):
        return "detached"
    return None


def left_plan(status: Any, expected: set[str], link_lost: bool, run_id: str) -> str | None:
    """Why a sync member left the plan, or None while it follows the plan."""
    if link_lost:
        return "link_lost"
    if not valid_status(status):
        return "bad_status"
    state = status["state"]
    current = status["run_id"]
    if current is not None and current != run_id:
        return "other_run"  # busy with another run (or an old one), not this one
    if status["leaving"]:
        return str(status["leaving"])
    last = status.get("last")
    if state in ("idle", "ended") and isinstance(last, dict) and last.get("run_id") == run_id:
        reason = last.get("end_reason")
        return None if reason == "completed" else str(reason)
    if state not in expected:
        return f"state:{state}"
    return None


def action_for(state: str, detached: bool) -> Literal["cancel", "stop_run", "none"]:
    """What to send a robot that must stop, given its state."""
    if detached:
        return "none"
    if state in ("prepared", "committed", "hold"):
        return "cancel"
    if state == "play":
        return "stop_run"
    return "none"


@dataclass(frozen=True)
class DriftVerdict:
    """How far apart the robots are, and whether to stop."""

    drift_s: float
    mark: Literal["ok", "drift", "out_of_sync"]
    stop: bool


class DriftWatch:
    """Judges the spread of "behind" times across robots during a sync play."""

    def __init__(
        self,
        mark_s: float = 0.020,
        out_s: float = 0.050,
        out_for_s: float = 1.0,
        lag_stop_s: float = 0.2,
        drift_action: Literal["warn", "stop"] = "warn",
    ) -> None:
        self._mark_s = mark_s
        self._out_s = out_s
        self._out_for_s = out_for_s
        self._lag_stop_s = lag_stop_s
        self._drift_action = drift_action
        self._above_since: float | None = None

    def update(
        self, samples: dict[str, tuple[float, float]], now: float, late: Iterable[float] = ()
    ) -> DriftVerdict:
        """samples: robot -> (behind_s, lag_max_s). behind_s = start_error_s + lag_s. `late`:
        more peak lateness values (robots of the run past their play) for the lag stop."""
        behind = [b for b, _ in samples.values()]
        drift = max(behind) - min(behind) if len(behind) >= 2 else 0.0

        if drift > self._out_s:
            if self._above_since is None:
                self._above_since = now
        else:
            self._above_since = None

        mark: Literal["ok", "drift", "out_of_sync"]
        if self._above_since is not None and now - self._above_since >= self._out_for_s:
            mark = "out_of_sync"
        elif drift > self._mark_s:
            mark = "drift"
        else:
            mark = "ok"

        lags = [*(lag for _, lag in samples.values()), *late]
        stop = any(lag > self._lag_stop_s for lag in lags) or (
            self._drift_action == "stop" and mark == "out_of_sync"
        )
        return DriftVerdict(drift, mark, stop)


class PollHealth:
    """Tracks the last good status answer so a timer can tell when the link is lost."""

    def __init__(self, link_lost_s: float = 0.8, now: float = 0.0) -> None:
        self._link_lost_s = link_lost_s
        self._last_ok = now

    def ok(self, now: float) -> None:
        """Record a good answer."""
        self._last_ok = now

    def lost(self, now: float) -> bool:
        """True when the last good answer (or creation) is older than the limit."""
        return now - self._last_ok > self._link_lost_s


def wiring_problem(proxy: object, robot: str) -> str | None:
    """Why `proxy` (an injected executor reference) is not robot `robot`'s executor, if it is
    not. Checked where the module runs, after its Host merged its own environment: a stop must
    reach the robot it names (review R5-1). A reference without a name (a test object) passes."""
    name = getattr(proxy, "instance_name", None)
    want = f"g1_{robot}/sonicmotionexecutor"
    if not isinstance(name, str) or name == want or name.endswith(f"/{want}"):
        return None
    return f"robot {robot}'s executor reference is {name}, not {want}"
