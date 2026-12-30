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

"""The pass rules of design "Checks" item 7 for simulation runs: each rule true, false, inconclusive (missing
evidence) or n/a (the rule does not apply to the case), with its value and limit.

SIMULATION FIXTURE ONLY.

    UV_CACHE_DIR=/mnt/data/jihun/uv-cache uv run --no-sync python docs/artifacts/g1_bottle_handover_sim/analyze.py \\
        RUN [RUN ...] [--reference NORMAL_RUN] [--no-repo-copy] [--no-run-copy]

RUN is a run name under /mnt/data/jihun/g1_bottle_handover_sim/runs or a path. Each run gets `result.json` in its
folder (unless --no-run-copy) and a copy in `docs/artifacts/g1_bottle_handover_sim/runs/<name>/result.json` (unless
--no-repo-copy).

Sources: what the console sent from `session/console_send.bin` (pace, one packet per tick, send gaps, the first
recovery packet); what the deploy got from the feedback recorder, compared only between consecutive feedback indices
(echoed token slew, switch confirmations); motion from the simulator's per-step file `physics.bin.gz` (200 Hz); deploy
stops from the deploy's log lines and the feedback stream; times of the scripted steps from `events.jsonl` marks.

Windows (one per rule, written into each rule's `window`):
- echoed token and sent pose packets: from the first pose packet the console sends (before it the deploy moves its own
  token) to the run end (console-kill-trial: from 1 s before the kill); the user, 2026-12-22;
- hold: from the console's "MODULE LOST" to the lowering (`l` or the countdown); for the PLANNER rows to the run end
  (`planner`) or to the PLANNER confirmation (`planner-pending`);
- slow lowering: from the lowering start to the first PLANNER command after it; the normal lowering: from the
  `finish_bottle_handover` call to the first PLANNER command after it (the reference for the slow-lowering rule is
  that peak in the normal run named by --reference, else the first normal run analyzed);
- standing: from 1 s to 5 s after the PLANNER confirmation (first feedback with planner_reference_active = 1 after
  the command); the user, 2026-12-21 (before: from the confirmation);
- restart window: from the console kill to 5.5 s after the restarted console's first packet;
- hand-back (planner packets delayed or dropped): from the first planner hold after `finish_bottle_handover` to 5 s
  after the PLANNER confirmation. The startup settling (fingers can move by themselves 4-5 s after the grounded
  startup) is before every window; it is reported separately as `startup_settling` (from +3 s to the console's first
  packet after the engage, at most +10 s), not judged.
Speeds are per physics step: |q(k+1) - q(k)| / (sim time step), the maximum over the 14 arm joints. Motion is the
largest |q(t) - q(window start)| over the window and the joints.
"""

import argparse
from collections import defaultdict
from itertools import pairwise
import json
from pathlib import Path
import re
import sys
from typing import Any

import msgpack  # type: ignore[import-untyped]
import numpy as np

from dimos.robot.unitree.g1.handover.console import (
    FLAG_DRIVING,
    FLAG_FROZEN,
    FLAG_NEW_FRAME,
    FLAG_RECOVERY,
    FLAG_RESTART,
    KIND_ENGAGE,
    KIND_MODE_PLANNER,
    KIND_MODE_POSE,
    KIND_PLANNER,
    KIND_POSE,
    read_send_log,
)
from dimos.robot.unitree.g1.handover.planner_hold import G1_UPPER_BODY_JOINT_INDICES

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from run_sim import (  # type: ignore[import-not-found]
    RUNS,
    physics_records,
    read_feedback,
)

SLEW = 0.05
SLEW_EPS = 1e-5
STOP_LINES = re.compile(
    r"Stopping control|Safety check failed|initialization timeout|EMERGENCY STOP|-> STOP|"
    r"Error initializing planner|Disabling planner"
)
RESTART_WINDOW_S = 5.5
# The recovery's pose ticks for the rows with a fixed path, times the run's slow factor (blends and recorded rows).
LOWERING_BASE_TICKS = (
    50 + 83 + 50 + 100 + 100
)  # blend, lower rows, blend out, hold rest, hand-back blend


NOT_APPLICABLE = "n/a"
VERDICTS = ("true", "false", "inconclusive", NOT_APPLICABLE)


def rule(
    name: str,
    ok: bool | None | str,
    value: Any,
    limit: Any = None,
    window: str = "",
    note: str = "",
) -> dict[str, Any]:
    """`ok`: True, False, None (inconclusive: the evidence cannot decide) or NOT_APPLICABLE (the rule does not apply
    to this case; distinct from inconclusive)."""
    return {
        "rule": name,
        "verdict": ok
        if ok == NOT_APPLICABLE
        else "inconclusive"
        if ok is None
        else "true"
        if ok
        else "false",
        "value": value,
        "limit": limit,
        "window": window,
        **({"note": note} if note else {}),
    }


def r6(x: Any) -> Any:
    if isinstance(x, float | np.floating):
        return round(float(x), 6)
    return x


class Run:
    def __init__(self, path: Path) -> None:
        self.path = path
        self.name = path.name
        info = json.loads((path / "run.json").read_text())
        self.scenario: str = info["args"].get("scenario") or ""
        # runs made before `--slow` existed used the console's default of that time, 3
        self.slow: int = int(info["args"].get("slow", 3))
        self.events = [json.loads(x) for x in (path / "events.jsonl").read_text().splitlines()]
        self.marks: dict[str, list[dict[str, Any]]] = defaultdict(list)
        for e in self.events:
            if e["event"] == "mark":
                self.marks[e["name"]].append(e)
        self.stopping = next((e["t"] for e in self.events if e["event"] == "stopping"), None)
        self.startup = next((e["t"] for e in self.events if e["event"] == "startup"), None)
        self.errors = [e.get("error") for e in self.events if e["event"] == "error"]
        session = path / "session"
        self.sends = (
            read_send_log(session / "console_send.bin")
            if (session / "console_send.bin").exists()
            else []
        )
        self.console: list[tuple[float, str]] = []
        if (session / "console_events.jsonl").exists():
            for x in (session / "console_events.jsonl").read_text().splitlines():
                e = json.loads(x)
                if e.get("kind") == "console":
                    self.console.append((float(e["t"]), str(e["text"])))
        lines = (
            path / "console-lines.jsonl"
        )  # the terminal: complete also when the console is killed
        if lines.exists():
            for x in lines.read_text().splitlines():
                e = json.loads(x)
                self.console.append((float(e["t"]), re.sub(r"^\d\d:\d\d:\d\d ", "", e["line"])))
        self.console.sort()
        self.fb_t: list[float] = []
        self.fb: list[dict[str, Any]] = []
        for t, _wall, raw in read_feedback(path / "feedback.msgpack"):
            if raw.startswith(b"g1_debug"):
                self.fb_t.append(t)
                self.fb.append(msgpack.unpackb(raw[len(b"g1_debug") :], raw=False))
        self.fbt = np.asarray(self.fb_t)
        self.index = np.asarray([int(m["index"]) for m in self.fb])
        self.active = np.asarray([float(m["planner_reference_active"][0]) > 0.5 for m in self.fb])
        fmt, records = physics_records(path)
        rec = np.asarray([r[:32] for r in records], np.float64) if records else np.zeros((0, 32))
        self.sim_t, self.ph_t = rec[:, 0], rec[:, 1]
        self.arm, self.hand, self.pelvis = rec[:, 3:17], rec[:, 17:31], rec[:, 31]
        words = fmt["struct"].count("Q")
        self.case = np.asarray([any(r[32 : 32 + words]) for r in records], bool)
        self.sonic = [json.loads(x) for x in (path / "sonic-lines.jsonl").read_text().splitlines()]
        self.filter: list[list[Any]] = []
        if (path / "filter.msgpack").exists():
            with (path / "filter.msgpack").open("rb") as f:
                self.filter = [
                    [t_in, t_out, topic.decode(), bytes(flags)]
                    for t_in, t_out, topic, flags in msgpack.Unpacker(f, raw=False)
                ]

    # ---- lookups ------------------------------------------------------------------------------------------------

    def mark(self, name: str, n: int = 0, **match: Any) -> float | None:
        """The time of the n-th matching mark; for an MCP call, the time the call was sent."""
        rows = [m for m in self.marks.get(name, []) if all(m.get(k) == v for k, v in match.items())]
        return float(rows[n].get("started", rows[n]["t"])) if len(rows) > n else None

    def line(self, pattern: str, after: float = 0.0, before: float = float("inf")) -> float | None:
        regex = re.compile(pattern)
        return next((t for t, x in self.console if after <= t <= before and regex.search(x)), None)

    def last_line(self, pattern: str, before: float) -> float | None:
        regex = re.compile(pattern)
        hits = [t for t, x in self.console if t <= before and regex.search(x)]
        return hits[-1] if hits else None

    def first_send(self, kind: int, after: float) -> float | None:
        return next((r["t"] for r in self.sends if r["kind"] == kind and r["t"] >= after), None)

    def confirm_after(self, t: float, active: bool) -> float | None:
        """The receive time of the first feedback with an index past the last one before `t` and the given mode."""
        before = self.index[self.fbt < t]
        last = before.max() if len(before) else -1
        ok = np.where((self.fbt >= t) & (self.index > last) & (self.active == active))[0]
        return float(self.fbt[ok[0]]) if len(ok) else None

    def planner_at(self, t: float) -> bool:
        """True if the newest feedback received by `t` reported PLANNER (the mode the deploy was in)."""
        i = int(np.searchsorted(self.fbt, t)) - 1
        return bool(self.active[i]) if i >= 0 else False

    def ph(self, t0: float, t1: float) -> np.ndarray:
        return np.where((self.ph_t >= t0) & (self.ph_t <= t1))[0]

    def motion(self, joints: np.ndarray, t0: float, t1: float) -> float | None:
        k = self.ph(t0, t1)
        if len(k) < 2:
            return None
        q = joints[k]
        return float(np.abs(q - q[0]).max())

    def peak_speed(self, t0: float, t1: float) -> float | None:
        k = self.ph(t0, t1)
        if len(k) < 2:
            return None
        dt = np.diff(self.sim_t[k])
        dq = np.abs(np.diff(self.arm[k], axis=0))
        good = dt > 0
        return float((dq[good] / dt[good, None]).max()) if good.any() else None

    def pelvis_change(self, t0: float, t1: float) -> float | None:
        k = self.ph(t0, t1)
        return float(np.ptp(self.pelvis[k])) if len(k) > 1 else None

    def end(self) -> float:
        return self.stopping if self.stopping is not None else float(self.ph_t[-1])

    def ticks(self) -> list[list[dict[str, Any]]]:
        """The send log grouped per console run and tick, in order."""
        groups: dict[tuple[str, int], list[dict[str, Any]]] = {}
        for r in self.sends:
            groups.setdefault((r["run"], r["tick"]), []).append(r)
        return list(groups.values())


# ---- rules shared by several scenarios ----------------------------------------------------------------------------


def no_deploy_stop(run: Run) -> dict[str, Any]:
    end = run.end()
    lines = [x["line"] for x in run.sonic if x["t"] < end and STOP_LINES.search(x["line"])]
    t = run.fbt[run.fbt < end]
    if len(t) < 2:
        return rule("no deploy stop", None, "no feedback", window="engage to run end")
    gap, tail = float(np.diff(t).max()), float(end - t[-1])
    ok = not lines and gap <= 0.5 and tail <= 0.5
    value = {
        "stop_lines": lines[:5],
        "max_feedback_gap_s": r6(gap),
        "feedback_age_at_end_s": r6(tail),
    }
    return rule(
        "no deploy stop",
        ok,
        value,
        "no stop line; feedback gap <= 0.5 s; feedback until the end",
        "first feedback to the run end (the O-equivalent stop)",
    )


def one_engage(run: Run) -> dict[str, Any]:
    engages = sum(r["kind"] == KIND_ENGAGE for r in run.sends)
    stops = sum(
        1
        for _, _, topic, flags in run.filter
        if topic == "command" and len(flags) == 3 and flags[1]
    )
    note = "the send log cannot hold stop=true (no such packet kind)"
    if run.filter:
        note += f"; the filter saw {stops} command(s) with stop=1"
    return rule(
        "one engage, no stop command", engages == 1 and stops == 0, engages, 1, "whole run", note
    )


def startup_settling(run: Run) -> dict[str, Any]:
    """Motion with only the engage sent: from 3 s after the grounded startup (its reset is over) to the console's
    first packet after the engage, at most to +10 s. Scripted runs call prepare about 2-3 s after the startup, so
    their window is short or empty; the manual smoke run waited 17 s."""
    if run.startup is None:
        return {"value": None}
    first = next(
        (r["t"] for r in run.sends if r["kind"] != KIND_ENGAGE and r["t"] > run.startup), run.end()
    )
    t0, t1 = run.startup + 3, min(run.startup + 10, first)
    return {
        "window": "startup receipt +3 s to the first console packet after the engage (at most +10 s)",
        "window_s": r6(max(0.0, t1 - t0)),
        "finger_motion_rad": r6(run.motion(run.hand, t0, t1)) if t1 > t0 else None,
        "arm_motion_rad": r6(run.motion(run.arm, t0, t1)) if t1 > t0 else None,
    }


def pelvis_above(run: Run) -> dict[str, Any]:
    if run.startup is None:
        return rule("pelvis above 0.70 m", None, "no startup")
    k = run.ph(run.startup + 3, run.end())
    low = float(run.pelvis[k].min()) if len(k) else None
    return rule(
        "pelvis above 0.70 m",
        None if low is None else low > 0.70,
        r6(low),
        "> 0.70",
        "startup +3 s to end",
    )


def hold_rule(
    run: Run, t0: float | None, t1: float | None, what: str, speed_limit: float = 0.5
) -> list[dict[str, Any]]:
    if t0 is None or t1 is None:
        return [rule(f"{what}: pelvis < 2 cm, arm < 0.5 rad/s", None, "window not found")]
    z, v = run.pelvis_change(t0, t1), run.peak_speed(t0, t1)
    w = f"{what} ({t1 - t0:.1f} s)"
    return [
        rule(
            f"{what}: pelvis height change",
            covered_verdict(z, run.ph_t[-1], t1, 0.02),
            r6(z),
            "< 0.02 m",
            w,
        ),
        rule(
            f"{what}: arm joint speed",
            covered_verdict(v, run.ph_t[-1], t1, speed_limit),
            r6(v),
            f"< {speed_limit} rad/s",
            w,
        ),
        {
            "rule": f"{what}: arm motion (info)",
            "value": r6(run.motion(run.arm, t0, t1)),
            "window": w,
        },
    ]


def command_received(run: Run, sent: float, planner: bool) -> float:
    """When the deploy got the mode command first sent at `sent`: the filter's forward time, else the send time."""
    flag = 1 if planner else 0
    out = [
        m[1]
        for m in run.filter
        if m[2] == "command" and len(m[3]) == 3 and m[3][0] == 0 and m[3][2] == flag and m[1] >= 0
    ]
    later = [t for t in out if t >= sent - 1e-3]
    return min(later) if later else sent


def handback(
    run: Run, after: float, what: str, judge_standing: bool = False
) -> tuple[list[dict[str, Any]], float | None]:
    """PLANNER confirmed within 2 s of the command the deploy received; then 5 s standing (arm < 0.1 rad: a rule of
    the recovery rows only, `judge_standing`; elsewhere reported as info)."""
    t_line = run.line(r"PLANNER confirmed", after)
    issued = run.last_line(r"PLANNER command issued", t_line) if t_line is not None else None
    if issued is None:
        return [
            rule(f"{what}: PLANNER confirmed within 2 s", None, "no PLANNER confirmation")
        ], None
    sent = run.first_send(KIND_MODE_PLANNER, issued - 0.05) or issued
    got = command_received(run, sent, True)
    conf = run.confirm_after(got, True)
    out = [
        rule(
            f"{what}: PLANNER confirmed within 2 s",
            None if conf is None else conf - got <= 2.0,
            None if conf is None else r6(conf - got),
            "<= 2 s",
            "deploy receipt of the first PLANNER command to the first feedback with planner_reference_active = 1",
        )
    ]
    if conf is not None:
        # The user, 2026-12-21: the window starts 1 s after the confirmation (the deploy itself settles the arm about
        # 0.1 rad within 0.5 s of entering PLANNER, also in a normal hand-back: 0.112-0.131 rad); it still ends 5 s
        # after the confirmation; the limit stays 0.1 rad.
        m = run.motion(run.arm, conf + 1, conf + 5)
        ok = covered_verdict(m, run.ph_t[-1], conf + 5, 0.1)
        name = f"{what}: standing, arm motion"
        window = "PLANNER confirmed +1 s to +5 s"
        if judge_standing:
            out.append(rule(name, ok, r6(m), "< 0.1 rad", window))
        else:
            out.append({"rule": name + " (info)", "value": r6(m), "window": window})
        out.append(
            {
                "rule": f"{what}: arm motion from the confirmation (info, the window before 2026-12-21)",
                "value": r6(run.motion(run.arm, conf, conf + 5)),
                "window": "PLANNER confirmed to +5 s",
            }
        )
        first = next(
            (r["t"] for r in run.sends if r["t"] >= after and r["kind"] == KIND_PLANNER), None
        )
        if first is not None:
            out.append(
                {
                    "rule": f"{what}: arm and finger motion (info)",
                    "value": {
                        "arm_rad": r6(run.motion(run.arm, first, conf + 5)),
                        "finger_rad": r6(run.motion(run.hand, first, conf + 5)),
                    },
                    "window": "first hand-back hold to PLANNER confirmed + 5 s",
                }
            )
    return out, conf


def lowering_peak(run: Run, t0: float | None) -> tuple[float | None, float | None]:
    if t0 is None:
        return None, None
    t1 = run.first_send(KIND_MODE_PLANNER, t0)
    return (run.peak_speed(t0, t1) if t1 is not None else None), t1


# ---- scenarios ------------------------------------------------------------------------------------------------------


def analyze_normal(run: Run) -> list[dict[str, Any]]:
    out = []
    ticks = run.ticks()
    driving = [g for g in ticks if g[0]["flags"] & FLAG_DRIVING and g[0]["mode"] == "pose"]
    new = [bool(g[0]["flags"] & FLAG_NEW_FRAME) for g in driving]
    pairs = sum(
        1
        for a, b in pairwise(driving)
        if a[0]["run"] == b[0]["run"]
        and b[0]["tick"] == a[0]["tick"] + 1
        and not a[0]["flags"] & FLAG_NEW_FRAME
        and not b[0]["flags"] & FLAG_NEW_FRAME
    )
    share = sum(new) / len(new) if new else None
    out.append(
        rule(
            "pace: POSE ticks the module drives that carry a new frame",
            None if share is None else share >= 0.99 and pairs == 0,
            {"ticks": len(new), "share": r6(share), "two_misses_in_a_row": pairs},
            ">= 0.99, never two misses in a row",
            "send log, ticks flagged driving in POSE (frozen ticks of the raise stop excluded)",
        )
    )
    pose_ticks = [g for g in ticks if g[0]["mode"] == "pose"]
    bad = [len([r for r in g if r["kind"] == KIND_POSE]) for g in pose_ticks]
    bad_n = sum(1 for n in bad if n != 1)
    out.append(
        rule(
            "one pose packet per console tick in POSE",
            bool(pose_ticks) and bad_n == 0,
            {"pose_ticks": len(pose_ticks), "ticks_not_one": bad_n},
            0,
            "send log, ticks whose status mode is pose",
        )
    )
    gaps_all, gaps_pose = [], []
    by_run: dict[str, list[list[dict[str, Any]]]] = defaultdict(list)
    accepted = run.line(r"session \w+ accepted") or 0.0
    for g in ticks:
        if g[0]["t"] >= accepted:
            by_run[g[0]["run"]].append(g)
    engage = next((r["t"] for r in run.sends if r["kind"] == KIND_ENGAGE), None)
    first = next((r["t"] for r in run.sends if r["kind"] != KIND_ENGAGE), None)
    for groups in by_run.values():
        for a, b in pairwise(groups):
            gap = (b[0]["t"] - a[0]["t"]) * 1000
            gaps_all.append(gap)
            if a[0]["mode"] == "pose" and b[0]["mode"] == "pose":
                gaps_pose.append(gap)
    if gaps_all:
        p99, top = float(np.percentile(gaps_all, 99)), float(max(gaps_all))
        out.append(
            rule(
                "send gaps: 99% <= 25 ms, none > 40 ms",
                p99 <= 25 and top <= 40,
                {
                    "gaps": len(gaps_all),
                    "p99_ms": r6(p99),
                    "max_ms": r6(top),
                    "engage_to_first_packet_s": None
                    if engage is None or first is None
                    else r6(first - engage),
                    "pose_only": {
                        "gaps": len(gaps_pose),
                        "p99_ms": r6(float(np.percentile(gaps_pose, 99))) if gaps_pose else None,
                        "max_ms": r6(max(gaps_pose)) if gaps_pose else None,
                    },
                },
                "p99 <= 25 ms, max <= 40 ms",
                "send log, consecutive ticks of one console run from the session's acceptance (all modes); before "
                "it the console has no packet to send after the engage (engage_to_first_packet_s)",
            )
        )
    out.extend(echo_slew(run, 0.0, run.end(), "to the run end"))
    out.extend(stop_resume_raise(run))
    trials = sorted(
        {m.group(1) for _, x in run.console if (m := re.search(r"trial (\d+) started", x))}
    )
    results = run.path / "session/results.jsonl"
    verdicts = [json.loads(x) for x in results.read_text().splitlines()] if results.exists() else []
    out.append(
        rule(
            "3 trials run and scored",
            len(trials) == 3 and len(verdicts) == 3,
            {
                "trials_started": len(trials),
                "verdicts": [
                    (v["trial"], v["verdict"], v["reason"], v["episode_end"]) for v in verdicts
                ],
                "person": [
                    (m.get("trial"), m.get("why")) for m in run.marks.get("person_take", [])
                ],
                "scores": [
                    (m.get("trial"), m.get("key"), m.get("why")) for m in run.marks.get("score", [])
                ],
            },
            3,
            "whole run",
        )
    )
    finish = run.mark("mcp", tool="finish_bottle_handover")
    peak, t1 = lowering_peak(run, finish)
    out.append(
        {
            "rule": "normal lowering peak arm speed (reference for the slow lowering)",
            "value": r6(peak),
            "window": "finish_bottle_handover call to the first PLANNER command"
            + ("" if t1 is None or finish is None else f" ({t1 - finish:.1f} s)"),
        }
    )
    if finish is not None:
        out.extend(handback(run, finish, "hand-back after finish")[0])
    out.append(no_deploy_stop(run))
    out.append(one_engage(run))
    return out


def echo_steps(index: Any, active: Any, tokens: Any) -> tuple[list[float], int, int, int]:
    """(steps, missing entries, gaps, recorded entries). Steps: the echoed token's step between consecutive feedback indices, for every
    pair whose later message reports POSE: POSE to POSE, and the PLANNER to POSE pair of a POSE entry (the token the
    deploy starts POSE on against its last planner token). Pairs that end in PLANNER are not judged: there the deploy
    moves its own token. Missing entries: POSE entries whose two messages are not consecutive indices (the entry step
    was not recorded: no evidence for it). Gaps: POSE to POSE pairs with an index missing between (not judged).
    Recorded entries: PLANNER to POSE pairs with consecutive indices (a recording that starts in POSE has none)."""
    steps, missing, gaps, entries = [], 0, 0, 0
    for a in range(len(index) - 1):
        b = a + 1
        if active[b]:
            continue
        if index[b] == index[a] + 1:
            ta, tb = np.asarray(tokens[a], np.float64), np.asarray(tokens[b], np.float64)
            steps.append(float(np.abs(tb - ta).max()))
            entries += bool(active[a])
        elif active[a]:
            missing += 1
        else:
            gaps += 1
    return steps, missing, gaps, entries


def covered_verdict(
    motion: float | None, recorded_until: float, deadline: float, limit: float
) -> bool | None:
    """A motion rule over a window that ends at `deadline`: inconclusive when the recording ends before it."""
    return None if motion is None or recorded_until < deadline else motion < limit


def echo_verdict(
    steps: list[float], missing: int, entries: int, entry_expected: bool
) -> bool | None:
    """False: a recorded step is over two slew steps. None (inconclusive): no step recorded, or a POSE entry was not
    recorded (its two messages are not consecutive, or the window has a POSE entry (`entry_expected`) and the
    feedback has no entry pair at all, e.g. the recording starts in POSE), so the rule cannot be called true. Else
    True. A window inside POSE (`entry_expected` false) needs no entry pair."""
    if steps and max(steps) > 2 * SLEW + SLEW_EPS:
        return False
    return None if not steps or missing or (entry_expected and not entries) else True


def echo_slew(run: Run, t0: float, t1: float, what: str) -> list[dict[str, Any]]:
    """The user, 2026-12-22. (i) Every pose packet the console sends is at most one slew step from the previous one it
    sent (the same console run). (ii) The deploy's echoed token moves at most two slew steps between consecutive
    feedback messages (`echo_steps`): console and deploy are unsynchronised 50 Hz loops, so the deploy can skip one
    packet. Both windows start at the first pose packet the console sends (before it the deploy moves its own
    token)."""
    first = next((r["t"] for r in run.sends if r["kind"] == KIND_POSE), None)
    if first is None:
        return [
            rule(
                "console's sent pose packets and the deploy's echoed token", None, "no pose packet"
            )
        ]
    t0 = max(t0, first)
    sent = [r for r in run.sends if r["kind"] == KIND_POSE and t0 <= r["t"] <= t1]
    # The user, 2026-12-22 (second set): a pair is exempt when the later packet was sent while the deploy's newest
    # feedback reported PLANNER (the deploy ignores pose packets there; the hand-over moment is covered by (ii)).
    pairs = [(a, b) for a, b in pairwise(sent) if a["run"] == b["run"]]
    sent_steps = [
        float(np.abs(b["token"] - a["token"]).max()) for a, b in pairs if not run.planner_at(b["t"])
    ]
    exempt = [
        float(np.abs(b["token"] - a["token"]).max()) for a, b in pairs if run.planner_at(b["t"])
    ]
    top_sent = max(sent_steps) if sent_steps else None
    k = np.where((run.fbt >= t0) & (run.fbt <= t1))[0]
    steps, missing, gaps, entries = echo_steps(
        run.index[k], run.active[k], [run.fb[i]["token_state"] for i in k]
    )
    # The window has a POSE entry when the console sent a POSE command in it (a window inside POSE has none).
    entry_expected = any(r["kind"] == KIND_MODE_POSE and t0 <= r["t"] <= t1 for r in run.sends)
    top = max(steps) if steps else None
    return [
        rule(
            "every pose packet the console sends is at most one slew step from the previous one it sent",
            None if top_sent is None else top_sent <= SLEW + SLEW_EPS,
            {
                "max_step": r6(top_sent),
                "pairs": len(sent_steps),
                "exempt_planner_pairs": len(exempt),
                "exempt_max_step": r6(max(exempt) if exempt else None),
            },
            f"<= {SLEW}",
            f"send log, consecutive pose packets of one console run, from the first pose packet, {what}",
            "pairs whose later packet was sent while the deploy's newest feedback reported PLANNER are exempt (the "
            "user, 2026-12-22): the deploy ignores pose packets there",
        ),
        rule(
            "deploy's echoed token moves at most two slew steps between consecutive feedback messages",
            echo_verdict(steps, missing, entries, entry_expected),
            {
                "max_step": r6(top),
                "pairs": len(steps),
                "pose_entry_expected": entry_expected,
                "pose_entries_recorded": entries,
                "pose_entries_not_recorded": missing,
                "pose_pairs_with_an_index_gap": gaps,
            },
            f"<= {2 * SLEW}",
            f"feedback, consecutive indices, the later one in POSE (the PLANNER to POSE pair of a POSE entry "
            f"included), from the first pose packet, {what}",
            "inconclusive when a POSE entry's step was not recorded: its two messages are not consecutive indices, "
            "or the console sent a POSE command in the window and the feedback has no PLANNER to POSE pair",
        ),
    ]


def stop_resume_raise(run: Run) -> list[dict[str, Any]]:
    """From the send log's per-tick frozen flag: the frozen ticks repeat one packet (the last executed one), and the
    first tick after the release is one slew step from it."""
    stop = run.mark("mcp", tool="stop_bottle_handover")
    ready = run.mark("state", what="READY")
    poses = [g for g in run.ticks() if any(r["kind"] == KIND_POSE for r in g)]
    first = next((i for i, g in enumerate(poses) if g[0]["flags"] & FLAG_FROZEN), None)
    if stop is None or first is None:
        return [rule("stop and resume in the raise", None, "stop or frozen ticks not found")]
    last = first
    while last + 1 < len(poses) and poses[last + 1][0]["flags"] & FLAG_FROZEN:
        last += 1

    def token(g: list[dict[str, Any]]) -> np.ndarray:
        return next(r["token"] for r in g if r["kind"] == KIND_POSE)

    held = [token(g) for g in poses[first : last + 1]]
    spread = float(max(np.abs(t - held[0]).max() for t in held))
    repeat = float(np.abs(held[0] - token(poses[first - 1])).max()) if first > 0 else None
    step = float(np.abs(token(poses[last + 1]) - held[-1]).max()) if last + 1 < len(poses) else None
    released = poses[last + 1][0]["t"] if last + 1 < len(poses) else None
    after = ready is not None and released is not None and ready > released
    ok = spread == 0.0 and repeat == 0.0 and step is not None and step <= SLEW + SLEW_EPS and after
    return [
        rule(
            "stop and resume in the raise",
            ok,
            {
                "stage_at_stop": next(
                    (m.get("stage") for m in run.marks["state"] if m.get("what") == "raise"), None
                ),
                "stop_call_to_first_frozen_tick_ms": r6((poses[first][0]["t"] - stop) * 1000),
                "frozen_ticks": len(held),
                "first_frozen_tick_repeats_last_packet": repeat == 0.0,
                "frozen_token_spread": r6(spread),
                "resume_step": r6(step),
                "ready_after_resume": after,
            },
            "frozen ticks repeat the last packet; resume step <= 0.05; READY reached",
            "send log, the block of frozen POSE ticks and its neighbours",
        )
    ]


def recovery_ticks(run: Run, start: float) -> int:
    """Recovery ticks with a pose packet from `start` (the lowering) to the recovery's first PLANNER command."""
    end = run.first_send(KIND_MODE_PLANNER, start) or run.end()
    return len(
        {
            (r["run"], r["tick"])
            for r in run.sends
            if start <= r["t"] < end and r["flags"] & FLAG_RECOVERY and r["kind"] == KIND_POSE
        }
    )


def first_recovery_packet(run: Run, lost: float, row: str) -> dict[str, Any]:
    before = [
        r
        for r in run.sends
        if r["t"] < lost
        and not r["flags"] & FLAG_RECOVERY
        and r["kind"] in (KIND_POSE, KIND_PLANNER)
    ]
    after = [
        r
        for r in run.sends
        if r["t"] >= lost and r["flags"] & FLAG_RECOVERY and r["kind"] in (KIND_POSE, KIND_PLANNER)
    ]
    if not before or not after:
        return rule(
            "first recovery packet within the slew limit of the last one", None, "packets not found"
        )
    a, b = before[-1], after[0]
    if a["kind"] == KIND_POSE and b["kind"] == KIND_POSE:
        step = float(np.abs(b["token"] - a["token"]).max())
        if run.planner_at(a["t"]) and run.planner_at(b["t"]):
            return rule(
                "first recovery packet within the slew limit of the last one",
                NOT_APPLICABLE,
                r6(step),
                f"<= {SLEW} (token)",
                "send log: last packet before the loss, first recovery packet",
                "both packets were sent while the deploy reported PLANNER, which ignores pose packets (the user, "
                "2026-12-22); the step is shown, not judged",
            )
        return rule(
            "first recovery packet within the slew limit of the last one",
            step <= SLEW + SLEW_EPS,
            r6(step),
            f"<= {SLEW} (token)",
            "send log: last packet before the loss, first recovery packet",
        )
    if a["kind"] == KIND_PLANNER and b["kind"] == KIND_PLANNER:
        diff = float(
            max(
                np.abs(b["upper"] - a["upper"]).max(),
                np.abs(b["planner_hands"] - a["planner_hands"]).max(),
            )
        )
        return rule(
            "first recovery packet within the slew limit of the last one",
            True if diff == 0.0 else None,
            {"hold_target_change_rad": r6(diff)},
            "0 (the same hold) or the token slew",
            "send log",
            "both packets are planner holds: the slew limit is about tokens; an identical hold changes nothing",
        )
    kinds = {KIND_POSE: "pose", KIND_PLANNER: "planner hold"}
    return rule(
        "first recovery packet within the slew limit of the last one",
        NOT_APPLICABLE if row == "planner" else None,
        {"last": kinds[a["kind"]], "first_recovery": kinds[b["kind"]]},
        f"<= {SLEW}",
        "send log",
        "a pose packet cannot be compared with a planner hold; for the `planner` row the rule does not apply (the "
        "user, 2026-12-21); the arm motion during the hold is judged by the hold rule",
    )


def analyze_kill(
    run: Run, reference: float | None, reference_run: str | None
) -> list[dict[str, Any]]:
    m = re.fullmatch(r"kill-(.+)-case-(in|out)", run.scenario)
    assert m
    row, case_out = m.group(1), m.group(2) == "out"
    out: list[dict[str, Any]] = []
    kill = run.mark("kill_module")
    lost = run.line(r"MODULE LOST", kill or 0.0) if kill is not None else None
    if kill is None or lost is None:
        return [rule("module lost", None, "no kill or no MODULE LOST line")]
    lowering = run.mark("lowering")
    if row == "ready" and case_out:
        lowering = run.line(r"countdown over: lowering", lost)
    ticks = recovery_ticks(run, lowering if lowering is not None else lost)
    expected = {
        "planner": 0,
        "planner-pending": 0,
        "stance": 100 * run.slow,
        "pose-pending": 100 * run.slow,
        "ready": LOWERING_BASE_TICKS * run.slow,
        "trial": (50 + LOWERING_BASE_TICKS) * run.slow,
    }.get(row)
    lowering_ticks = LOWERING_BASE_TICKS * run.slow
    if expected is not None:
        ok = abs(ticks - expected) <= 2
    elif row == "raise":
        ok = ticks > lowering_ticks
    else:  # lower
        ok = 0 < ticks < lowering_ticks
    out.append(
        rule(
            "recovery took the row's path",
            ok,
            {"recovery_pose_ticks": ticks, "kill_to_loss_s": r6(lost - kill)},
            expected
            if expected is not None
            else ("> " if row == "raise" else "< ") + str(lowering_ticks),
            "send log: recovery pose ticks from the lowering start (loss for hold rows) to the first PLANNER command",
        )
    )
    out.append(first_recovery_packet(run, lost, row))
    hold_end = lowering if row not in ("planner", "planner-pending") else run.end()
    if row == "planner-pending":  # the hold goes on until the issued switch is confirmed
        hold_end = run.line(r"PLANNER confirmed", lost)
    if hold_end is not None:
        # The user, 2026-12-29: 1.0 rad/s in the `planner` row (the deploy is in PLANNER; posture B 0.515-0.570 rad/s
        # in 2 of 6 `kill-planner-case-out` runs, as in `cross-packets-planner`); 0.5 rad/s in the other rows.
        out.extend(hold_rule(run, lost, hold_end, "hold", 1.0 if row == "planner" else 0.5))
    if row not in ("planner", "planner-pending"):
        peak, t1 = lowering_peak(run, lowering)
        limit = None if reference is None else reference / 2
        out.append(
            rule(
                "slow lowering peak arm speed at most half the normal lowering's",
                None if peak is None or limit is None else peak <= limit,
                {
                    "peak": r6(peak),
                    "normal_peak": r6(reference),
                    "normal_run": reference_run,
                    "slow": run.slow,
                },
                None if limit is None else f"<= {r6(limit)}",
                "lowering start to the first PLANNER command"
                + ("" if t1 is None or lowering is None else f" ({t1 - lowering:.1f} s)"),
            )
        )
    out.append(pelvis_above(run))
    if row != "planner":
        out.extend(
            handback(
                run, lost - 3.0 if row == "planner-pending" else lost, "recovery hand-back", True
            )[0]
        )
    removed = run.mark("touch", file="remove-case-1")
    k = run.ph(removed if removed is not None else lost, run.end())
    contacts = int(run.case[k].sum())
    if case_out:
        out.append(
            rule(
                "no case contact",
                None if removed is None else contacts == 0,
                contacts,
                0,
                "case removal to the run end (physics steps with a robot-case contact)",
            )
        )
    else:
        out.append(
            {
                "rule": "case contacts (recorded, not judged)",
                "value": contacts,
                "window": "loss to run end",
            }
        )
    out.append(no_deploy_stop(run))
    out.append(one_engage(run))
    return out


def restart_window(run: Run) -> tuple[float | None, float | None]:
    kill = run.mark("kill_console")
    if kill is None:
        return None, None
    first = next((r["t"] for r in run.sends if r["t"] > kill and r["flags"] & FLAG_RESTART), None)
    return kill, None if first is None else first + RESTART_WINDOW_S


def cross_packets(run: Run) -> list[dict[str, Any]]:
    kill, end = restart_window(run)
    if kill is None or end is None:
        return [rule("restart window", None, "no console kill or no restarted console")]
    window = [r for r in run.sends if kill < r["t"] <= end and r["flags"] & FLAG_RESTART]
    holds = [r for r in window if r["kind"] == KIND_PLANNER]
    poses = [r for r in window if r["kind"] == KIND_POSE]
    mode_at = run.active[np.searchsorted(run.fbt, kill) - 1] if len(run.fbt) else None
    out = [
        rule(
            "the restart window sent both packet kinds",
            bool(holds) and bool(poses),
            {
                "pose": len(poses),
                "planner": len(holds),
                "deploy_mode": "planner" if mode_at else "pose",
            },
            "> 0 each",
            "kill to 5.5 s after the restarted console's first packet",
        )
    ]
    if holds:
        diff = max(float(np.abs(r["upper"] - r["measured"]).max()) for r in holds)
        out.append(
            rule(
                "logged hold targets equal the measured joints they were built from",
                diff <= 1e-5,
                {"max_abs_diff_rad": r6(diff), "holds": len(holds)},
                "<= 1e-5",
                "restart window, send log (upper vs measured)",
            )
        )
        by_index = {int(m["index"]): m for m in run.fb}
        matched, worst = 0, 0.0
        for r in holds:
            m = by_index.get(int(r["feedback_index"]))
            if m is None:
                continue
            body = np.asarray(m["body_q_measured_motor"], np.float32)[G1_UPPER_BODY_JOINT_INDICES]
            hands = np.asarray(
                list(m["left_hand_q_measured"]) + list(m["right_hand_q_measured"]), np.float32
            )
            d = max(
                float(np.abs(body - r["measured"]).max()),
                float(np.abs(hands - r["planner_hands"]).max()),
            )
            worst = max(worst, d)
            matched += d <= 1e-6
        out.append(
            rule(
                "each hold's feedback index matches a recorded message with the same measured joints",
                matched == len(holds),
                {"matched": matched, "holds": len(holds), "max_abs_diff_rad": r6(worst)},
                "all",
                "restart window, send log against the feedback recorder",
            )
        )
    # The user, 2026-12-22 (second set): 1.0 rad/s in `cross-packets-planner` (its arm speed depends on the standing
    # posture, 0.24-0.68 rad/s in 26 runs); 0.5 rad/s elsewhere.
    speed_limit = 1.0 if run.scenario == "cross-packets-planner" else 0.5
    out.extend(hold_rule(run, kill, end, "restart window, arm in the simulator", speed_limit))
    moved = run.motion(run.arm, kill, end)
    # The user, 2026-12-22: 0.15 rad where the deploy is in PLANNER (on entering PLANNER / at its first hold it settles
    # the arm about 0.1 rad: 0.065-0.107 rad in 10 runs on h100_174); 0.1 rad in POSE.
    limit = 0.15 if mode_at else 0.1
    out.append(
        rule(
            "restart window: the arm does not move",
            None if end is None else covered_verdict(moved, run.ph_t[-1], end, limit),
            {
                "arm_motion_rad": r6(moved),
                "distinct_holds_sent": len({r["upper"].tobytes() for r in holds}),
            },
            f"< {limit} rad",
            "kill to 5.5 s after the restarted console's first packet",
            "the design gives no number for 'do not move the arm'; 0.1 rad is its standing limit (analysis choice); "
            "0.15 rad where the deploy is in PLANNER (the user, 2026-12-22)",
        )
    )
    return out


def analyze_console_kill(run: Run) -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []
    kill = run.mark("kill_console")
    if kill is None:
        return [rule("console kill", None, "no kill mark")]
    old = [r for r in run.sends if r["t"] < kill]
    new = [r for r in run.sends if r["t"] > kill and old and r["run"] != old[-1]["run"]]
    if run.scenario == "console-kill-trial":
        a = next((r for r in reversed(old) if r["kind"] == KIND_POSE), None)
        b = next((r for r in new if r["kind"] == KIND_POSE), None)
        step = None if a is None or b is None else float(np.abs(b["token"] - a["token"]).max())
        # The old console's last flushed record can be up to 0.2 s old (SIGKILL); the deploy's echo just before the
        # new console's first packet is the packet it really held.
        echo = None
        if b is not None:
            k = np.searchsorted(run.fbt, b["t"]) - 1
            if k >= 0 and not run.active[k]:
                echo = float(np.abs(b["token"] - np.asarray(run.fb[k]["token_state"])).max())
        out.append(
            rule(
                "no jump above the slew limit (sent): new console's first pose vs the deploy's held token",
                None if echo is None else echo <= SLEW + SLEW_EPS,
                {
                    "vs_deploy_echo": r6(echo),
                    "vs_old_console_last_flushed_record": r6(step),
                    "last_flushed_record_age_at_kill_s": None if a is None else r6(kill - a["t"]),
                },
                f"<= {SLEW}",
                "send log of the new console against the feedback just before its first packet",
            )
        )
        out.extend(echo_slew(run, kill - 1.0, run.end(), "kill - 1 s to the run end"))
        out.extend(cross_packets(run))
    elif run.scenario.startswith("cross-packets"):
        out.extend(cross_packets(run))
    else:
        planner = "planner" in run.scenario
        kill_end = restart_window(run)[1]
        issued = run.last_line(
            r"PLANNER command issued" if planner else r"POSE switch issued", kill
        )
        # The killed console's last 0.2 s of send-log records may be unflushed: the console line marks the command.
        sent = (
            run.first_send(KIND_MODE_PLANNER if planner else KIND_MODE_POSE, issued - 0.05)
            if issued is not None
            else None
        )
        if issued is not None and (sent is None or sent > kill):
            sent = issued
        got = command_received(run, sent, planner) if sent is not None else None
        conf = run.confirm_after(got - 0.03, planner) if got is not None else None
        out.append(
            rule(
                "the switch issued before the kill finishes (deploy in the new mode)",
                None if conf is None else True,
                {
                    "command_to_confirm_s": None if conf is None or got is None else r6(conf - got),
                    "confirmed_before_kill": None if conf is None else conf < kill,
                    "kill_after_command_ms": None if sent is None else r6((kill - sent) * 1000),
                    "first_new_console_packet_after_kill_s": r6(new[0]["t"] - kill)
                    if new
                    else None,
                    "deploy_mode_at_end": "planner"
                    if run.active[run.fbt <= run.end()][-1]
                    else "pose",
                },
                f"feedback in {'PLANNER' if planner else 'POSE'} after the command",
                "feedback after the command",
                "when the deploy confirmed before the restarted console's first packet, the old console's packets "
                "finished it",
            )
        )
        if kill_end is not None:
            window = [
                r
                for r in run.sends
                if kill < r["t"] <= kill_end
                and r["flags"] & FLAG_RESTART
                and r["kind"] == KIND_PLANNER
            ]
            out.append(
                {
                    "rule": "restart window: planner holds sent (info)",
                    "value": {
                        "holds": len(window),
                        "distinct": len({r["upper"].tobytes() for r in window}),
                    },
                }
            )
        if planner and "delayed" in run.scenario:
            delays = [
                m[1] - m[0]
                for m in run.filter
                if m[2] == "command"
                and len(m[3]) == 3
                and m[3][0] == 0
                and m[3][2] == 1
                and m[1] >= 0
            ]
            out.append(
                {
                    "rule": "PLANNER command delay in the filter (info)",
                    "value": {
                        "commands": len(delays),
                        "median_s": r6(float(np.median(delays))) if delays else None,
                    },
                }
            )
            end = conf + 5 if conf is not None else None
            out.extend(hold_rule(run, kill, end, "kill to PLANNER confirmed + 5 s"))
        else:
            # The user, 2026-12-29: 1.0 rad/s in `console-kill-planner-command` (the kill comes in the hand-back;
            # 0.322-0.551 rad/s in 6 runs); 0.5 rad/s in `console-kill-pose-command`.
            out.extend(hold_rule(run, kill, kill_end, "restart window", 1.0 if planner else 0.5))
    out.append(no_deploy_stop(run))
    out.append(one_engage(run))
    return out


def analyze_planner_packets(run: Run) -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []
    drop = "drop" in run.scenario
    armed = run.mark("filter")
    planner = [m for m in run.filter if m[2] == "planner" and armed is not None and m[0] >= armed]
    dropped = sum(1 for m in planner if m[1] < 0)
    delays = [m[1] - m[0] for m in planner if m[1] >= 0]
    out.append(
        {
            "rule": "filter effect (info)",
            "value": {
                "planner_packets": len(planner),
                "dropped": dropped,
                "delay_median_s": r6(float(np.median(delays))) if delays else None,
                "delay_min_s": r6(min(delays)) if delays else None,
            },
        }
    )
    ok_filter = (
        (dropped == len(planner) and planner) if drop else (bool(delays) and min(delays) >= 0.49)
    )
    out.append(
        rule(
            "filter applied to every planner packet",
            bool(ok_filter),
            len(planner),
            "all",
            "from the filter mark",
        )
    )
    if "restart" in run.scenario:
        kill, end = restart_window(run)
        for name, joints, limit in (("arm", run.arm, 0.1), ("finger", run.hand, 0.3)):
            m = run.motion(joints, kill, end) if kill is not None and end is not None else None
            out.append(
                rule(
                    f"restart window: {name} motion",
                    None if end is None else covered_verdict(m, run.ph_t[-1], end, limit),
                    r6(m),
                    f"< {limit} rad",
                    "kill to 5.5 s after the restarted console's first packet",
                )
            )
    finish = run.mark("mcp", tool="finish_bottle_handover")
    start = next(
        (
            r["t"]
            for r in run.sends
            if finish is not None and r["t"] > finish and r["kind"] == KIND_PLANNER
        ),
        None,
    )
    hb, conf = handback(run, finish or 0.0, "hand-back")
    out.extend(hb)
    for name, joints, limit in (("arm", run.arm, 0.1), ("finger", run.hand, 0.3)):
        m = run.motion(joints, start, conf + 5) if start is not None and conf is not None else None
        out.append(
            rule(
                f"hand-back: {name} motion",
                None if conf is None else covered_verdict(m, run.ph_t[-1], conf + 5, limit),
                r6(m),
                f"< {limit} rad",
                "first hand-back hold to PLANNER confirmed + 5 s",
            )
        )
    out.append(no_deploy_stop(run))
    out.append(one_engage(run))
    return out


def analyze_smoke(run: Run) -> list[dict[str, Any]]:
    pose_line = run.line(r"POSE confirmed")
    sent = run.first_send(KIND_MODE_POSE, 0.0)
    conf = run.confirm_after(sent, False) if sent is not None else None
    # a manual run (no marks): the hand-back starts at the console's first hold of the hand-back
    finish = run.mark("mcp", tool="finish_bottle_handover") or run.line(r"hand-back: hold sent")
    return [
        rule(
            "POSE confirmed",
            pose_line is not None and conf is not None,
            {
                "console_line": pose_line is not None,
                "command_to_feedback_s": None if conf is None or sent is None else r6(conf - sent),
            },
            "confirmed",
            "first POSE command to the first feedback with planner_reference_active = 0",
        ),
        *(handback(run, finish, "hand-back after finish")[0] if finish is not None else []),
        *echo_slew(run, 0.0, run.end(), "to the run end"),
        no_deploy_stop(run),
        one_engage(run),
    ]


def pose_entry_transient(run: Run) -> dict[str, Any] | None:
    """Info, not judged (the user, 2026-12-22): the arm in the 1.0 s after the first feedback that shows POSE after
    PLANNER. The deploy's own policy can move the right wrist for about 0.6 s there while the console's token is
    constant. `raise_started`: the sent pose token moved in the window (a commanded motion)."""
    entry = next(
        (i for i in range(1, len(run.active)) if run.active[i - 1] and not run.active[i]), None
    )
    if entry is None:
        return None
    t0 = float(run.fbt[entry])
    t1 = t0 + 1.0
    k = run.ph(t0, t1)
    if len(k) < 2:
        return None
    names = json.loads((run.path / "physics-format.json").read_text())["arm_joints"]
    dq = np.abs(run.arm[k] - run.arm[k[0]])
    dt = np.diff(run.sim_t[k])
    speed = np.abs(np.diff(run.arm[k], axis=0)) / np.where(dt > 0, dt, np.inf)[:, None]
    mj, ms = (
        np.unravel_index(dq.argmax(), dq.shape)[1],
        np.unravel_index(speed.argmax(), speed.shape)[1],
    )
    poses = [r for r in run.sends if r["kind"] == KIND_POSE]
    before = [r for r in poses if r["t"] < t0]
    inside = [r for r in poses if t0 <= r["t"] <= t1]
    ref = before[-1] if before else inside[0] if inside else None
    change = (
        None
        if ref is None
        else max((float(np.abs(r["token"] - ref["token"]).max()) for r in inside), default=0.0)
    )
    return {
        "rule": "POSE entry transient (info)",
        "value": {
            "arm_motion_rad": r6(dq.max()),
            "arm_motion_joint": names[mj],
            "peak_arm_speed_rad_s": r6(speed.max()),
            "peak_arm_speed_joint": names[ms],
            "raise_started": None if change is None else change > SLEW_EPS,
            "sent_token_change": r6(change),
        },
        "window": "first feedback with planner_reference_active = 0 after PLANNER, to +1.0 s",
    }


def analyze(run: Run, reference: float | None, reference_run: str | None) -> dict[str, Any]:
    s = run.scenario
    if s == "normal":
        rules = analyze_normal(run)
    elif s.startswith("kill-"):
        rules = analyze_kill(run, reference, reference_run)
    elif s.startswith(("console-kill", "cross-packets", "planner-start-delayed")):
        rules = analyze_console_kill(run)
    elif s.startswith("planner-"):
        rules = analyze_planner_packets(run)
    else:
        rules = analyze_smoke(run)
    transient = pose_entry_transient(run)
    if transient is not None:
        rules.append(transient)
    judged = [r for r in rules if "verdict" in r]
    if run.errors:
        judged.append(rule("scenario ran to its end", False, run.errors))
        rules.append(judged[-1])
    return {
        "run": run.name,
        "scenario": s,
        "slow": run.slow,
        "all_true": all(r["verdict"] in ("true", NOT_APPLICABLE) for r in judged),
        "verdicts": {v: sum(r["verdict"] == v for r in judged) for v in VERDICTS},
        "rules": rules,
        "info": {
            "startup_settling": startup_settling(run),
            "pelvis_min_after_startup": pelvis_above(run)["value"],
            "physics_steps": len(run.ph_t),
            "feedback_messages": len(run.fb),
            "send_records": len(run.sends),
            "frozen_send_ticks": sum(1 for g in run.ticks() if g[0]["flags"] & FLAG_FROZEN),
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("runs", nargs="+")
    parser.add_argument("--reference", help="the normal run whose lowering peak is the reference")
    parser.add_argument("--no-repo-copy", action="store_true")
    parser.add_argument("--no-run-copy", action="store_true", help="leave the run folder untouched")
    args = parser.parse_args()
    paths = [Path(r) if "/" in r else RUNS / r for r in args.runs]
    reference = reference_run = None
    ref_path = (
        Path(args.reference)
        if args.reference and "/" in args.reference
        else RUNS / args.reference
        if args.reference
        else None
    )
    candidates = (
        [ref_path]
        if ref_path
        else [
            p
            for p in paths
            if json.loads((p / "run.json").read_text())["args"].get("scenario") == "normal"
        ]
    )
    for p in candidates:
        ref = Run(p)
        finish = ref.mark("mcp", tool="finish_bottle_handover")
        reference = lowering_peak(ref, finish)[0]
        reference_run = ref.name
        break
    for p in paths:
        result = analyze(Run(p), reference, reference_run)
        text = json.dumps(result, indent=1, default=str) + "\n"
        if not args.no_run_copy:
            (p / "result.json").write_text(text)
        if not args.no_repo_copy:
            repo = HERE / "runs" / p.name
            repo.mkdir(parents=True, exist_ok=True)
            (repo / "result.json").write_text(text)
        print(f"{result['run']}: {result['verdicts']}")
        for r in result["rules"]:
            if "verdict" in r:
                print(
                    f"  {r['verdict']:>12}  {r['rule']}: {json.dumps(r['value'], default=str)[:150]}  [{r['limit']}]"
                )
            else:
                print(f"  {'info':>12}  {r['rule']}: {json.dumps(r['value'], default=str)[:150]}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
