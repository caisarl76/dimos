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

"""Dance check: plays a dance in four cases, fixes the arm motion in a closed loop, and judges.

Cases: 1 original motion on the default hand, 2 original on the Dex3 fist, 3 fixed on the Dex3 fist,
4 fixed on the default hand. `python -m dimos.robot.unitree.g1.sonic_dance_check --motion <npz>
--out <dir> --fidelity <fidelity.json> --clearance <clearance.json>` writes the reports and videos
and exits 0 on PASS, 2 NOT_FIXED, 3 INVALID, 4 REGRESSION, 5 when a gate, the margin, the output
directory or its lock is refused, 1 on any other error (an exception; the traceback is printed).

The output directory holds one dance, and one runner at a time (an exclusive lock on `.lock`).
The lock is advisory: it protects cooperating runners of this tool. A writer that ignores it can
replace a file in the directory; the consumer's hash comparison (below) catches that.
Two kinds of refusal (exit 5): before the lifecycle (the lock is held, or the directory holds
another dance: nothing is changed, verdict.json is not written) and after the retirement of old
state (a gate, the margin or the profiles: verdict REFUSED is recorded).
`verdict.json` is the state of the directory after a normal completion ("dance" is the motion name;
an old verdict.json without "dance" is matched by the file names instead):
  RUNNING     a runner is working (or died without a trace); no final file, no reports.
  PASS        "file" and "sha256" name the approved `<name>_dex3.npz`; both reports exist.
  NOT_FIXED   reports exist; no final file (the candidate is `<name>_dex3.candidate.npz`).
  INVALID     reports exist; a run fell or had a solver warning; no final file.
  REGRESSION  reports exist; the fixed motion adds a hand stretch the original did not have.
  REFUSED     recorded after retirement; no final file (an earlier one is now `.previous.npz`),
              no candidate, no reports.
  ERROR       an exception ("reason"); no final file, no reports (cleanup failures are printed).
An interrupted run can leave a PASS verdict.json with missing reports or no final file: that is not
an approval. A file called `<name>_dex3.npz` is safe to use only when verdict.json says PASS, has a
"sha256", and the SHA-256 of that file equals it; a consumer must check all of that.
The sub-command `clearance` measures how much more clearance the simulation shows than the
measured joints of robot 224 had, and writes clearance.json.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Mapping
import contextlib
import dataclasses
import datetime
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import traceback
from typing import Any, Literal

import cv2
import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.robot.unitree.g1.sonic_dance_contacts import (
    DIST_MAX,
    HAND_KINDS,
    HIP_KINDS,
    KINDS,
    Gaps,
    Stretch,
    _is_hand,
    _step_labels,
    gaps,
    stretches,
    summary,
    unmeasured,
    write_contacts,
)
from dimos.robot.unitree.g1.sonic_dance_fidelity import (
    DOCS_DIR,
    KIT_LOGS,
    LONGEST_GAP_MAX_S,
    MARGIN_FLOOR_M,
    PATH_WINDOW_S,
    RUN_DIR,
    load_states,
    motion_fps,
    record_span,
)
from dimos.robot.unitree.g1.sonic_dance_fix import (
    ARM_COLS,
    CHANGE_VEL_CAP,
    MAX_CHANGE,
    fix_motion,
    write_fixed,
)
from dimos.robot.unitree.g1.sonic_dance_sim import (
    DEFAULT_HAND,
    DEX3,
    FINGER_FREE_ERR_MAX,
    HANDBACK_TICKS,
    Commanded,
    DanceRobot,
    Profile,
    _sha256,
    commanded,
    common_knobs,
    enter_mismatched,
    fell,
    hand_target,
    load_run,
    model_hashes,
    play,
    save_run,
    standing_joints,
    valid,
)

Verdict = Literal["PASS", "INVALID", "NOT_FIXED", "REGRESSION"]
EXIT_ERROR = 1
EXIT_CODES: dict[str, int] = {"PASS": 0, "NOT_FIXED": 2, "INVALID": 3, "REGRESSION": 4}
EXIT_REFUSED = 5
ROUNDS = 8
OVER = 0.01  # m; each round is solved this far past the judged margin
NEAR_M = 0.06  # clearance: only samples whose measured gap is below this
KNOWN_GAP_SLACK_M = 0.005  # a case 4 stretch may be this much deeper than its case 1 stretch
CASE_NAMES = {
    "1": "original/default",
    "2": "original/dex3",
    "3": "fixed/dex3",
    "4": "fixed/default",
}
VIDEO_W, VIDEO_H, VIDEO_FPS = 960, 720, 50
PASS_COVERS = (
    "Counted: both hands (palm, wrist yaw link, all finger links) against the body, the head, the "
    "legs, the other hand and the other arm, in hold, play, return and settle.\n\n"
    "Not counted: hand against hip or pelvis in the idle stance (decided by the user); hand against "
    "its own arm; the fingers of one hand against each other; hand against the floor (the distance "
    "is reported only); the start-up before the session; the pause and the emergency return; "
    "playback speeds other than 1.0."
)


class RefusedError(ValueError):
    """A gate, a margin or an input that this run must not start with."""


def clearance(
    run: Mapping[str, NDArray[Any]],
    cmd_wall: NDArray[np.float64],
    states: tuple[NDArray[np.float64], NDArray[np.float64]],
    robot: DanceRobot,
    dex3: DanceRobot,
    *,
    lag: float = 0.0,
) -> dict[str, Any]:
    """Both the simulated default-hand run and the measured joints (`states`: time, 29 body joints)
    are put on the Dex3 closed-fist geometry (kinematics only). Per hand kind: the largest of
    `smallest simulated gap within +-PATH_WINDOW_S of a measured sample - the gap at the measured
    joints`, over the samples whose gap is below NEAR_M. The sample measured at time t is compared
    at the simulated time t - `lag` (the lag_s of fidelity.json), as the fidelity gate does. A
    positive value means that the simulation shows more clearance than the real joints had.
    `clearance_overestimate_m` is the largest over the kinds (0 at least)."""
    t_s, q_s = np.asarray(states[0], np.float64), np.asarray(states[1], np.float64)
    if not (np.isfinite(t_s).all() and np.isfinite(q_s).all() and np.isfinite(cmd_wall).all()):
        raise ValueError("clearance: the measured states and the command times must be finite")
    if not math.isfinite(lag):
        raise ValueError(f"clearance: the lag must be finite, got {lag}")
    play_ticks = np.flatnonzero(np.asarray(run["phase"])[: len(cmd_wall)] == "play")
    if len(play_ticks) == 0:
        raise ValueError("the run has no play tick")
    steps = np.arange(4 * play_ticks[0], 4 * play_ticks[-1] + 4)
    t200 = np.interp(steps / 4.0, np.arange(len(cmd_wall)), cmd_wall)
    origin = t200[0]  # epoch stamps lose precision in sums: work from the origin
    t200 = t200 - origin
    cursor200 = (
        np.interp(steps / 4.0, play_ticks.astype(float), np.asarray(run["cursor"])[play_ticks])
        / 50.0
    )

    def virtual(q: NDArray[np.float64]) -> NDArray[np.float64]:
        out = np.tile(dex3.d.qpos.copy(), (len(q), 1))
        out[:, dex3.qadr] = q
        for side, adr in dex3.finger_qadr.items():
            out[:, adr] = hand_target(dex3.profile, side)
        return out

    tau = t_s - lag - origin
    inside = (tau >= PATH_WINDOW_S) & (tau <= t200[-1] - PATH_WINDOW_S)
    tau, q_m = tau[inside], q_s[inside]
    span = t200[-1] - 2 * PATH_WINDOW_S
    if (
        len(tau) < 2
        or tau[0] > PATH_WINDOW_S + LONGEST_GAP_MAX_S
        or tau[-1] < t200[-1] - PATH_WINDOW_S - LONGEST_GAP_MAX_S
        or np.diff(tau).max() > LONGEST_GAP_MAX_S
    ):
        raise ValueError(
            f"clearance: the measured samples do not overlap the play span (cover {len(tau)} "
            f"samples in {span:.2f} s; edges and gaps must be within {LONGEST_GAP_MAX_S} s)"
        )
    both = (
        gaps(dex3, virtual(np.asarray(run["qpos200"])[steps][:, robot.qadr])),
        gaps(dex3, virtual(q_m)),
    )
    hand_cols = [k for k, kind in enumerate(KINDS) if kind in HAND_KINDS]
    for what, g in zip(("simulated", "measured"), both, strict=True):
        if g.uncertified is not None and g.uncertified[:, hand_cols].any():
            raise RefusedError(f"clearance: a {what} hand distance that nothing certified")
    g_sim, g_mea = both[0].dist, both[1].dist
    lo = np.searchsorted(t200, tau - PATH_WINDOW_S, "left")
    hi = np.searchsorted(t200, tau + PATH_WINDOW_S, "right")
    same = np.clip(np.searchsorted(t200, tau), 0, len(t200) - 1)
    out: dict[str, Any] = {"near_m": NEAR_M, "samples": len(tau), "lag_s": lag, "kinds": {}}
    worst = 0.0
    for k, kind in enumerate(KINDS):
        if kind not in HAND_KINDS:
            continue
        window_min = np.array([g_sim[a:b, k].min() for a, b in zip(lo, hi, strict=True)])
        over = window_min - g_mea[:, k]
        sel = g_mea[:, k] < NEAR_M
        if not sel.any():
            out["kinds"][kind] = {"n": 0}
            continue
        if (window_min[sel] >= DIST_MAX).any():  # a capped distance is only a lower bound
            raise ValueError(
                f"clearance: saturated window for {kind}: the simulated gap is beyond {DIST_MAX} m "
                "where the measured gap is below the near limit"
            )
        i = int(np.flatnonzero(sel)[np.argmax(over[sel])])
        out["kinds"][kind] = {
            "n": int(sel.sum()),
            "over_max_mm": round(1000 * float(over[i]), 2),
            "at_dance_s": round(float(cursor200[same[i]]), 2),
            "sim_window_min_mm": round(1000 * float(window_min[i]), 2),
            "measured_mm": round(1000 * float(g_mea[i, k]), 2),
            "over_p99_mm": round(1000 * float(np.percentile(over[sel], 99)), 2),
            "over_p50_mm": round(1000 * float(np.percentile(over[sel], 50)), 2),
            "under_max_mm": round(1000 * float(-over[sel].min()), 2),
        }
        worst = max(worst, float(over[i]))
    if not any(k["n"] for k in out["kinds"].values()):
        raise ValueError(f"clearance: no qualifying measurement (a hand gap below {NEAR_M} m)")
    out["clearance_overestimate_m"] = round(worst, 5)
    return out


def smallest_margin(clr: Mapping[str, Any]) -> float:
    """The smallest margin (m) a run may use: the measured clearance overestimate plus 10 mm."""
    over = clr.get("clearance_overestimate_m")
    if isinstance(over, bool) or not isinstance(over, (int, float)) or not 0 <= over < DIST_MAX:
        raise RefusedError(
            f"the clearance overestimate must be a number from 0 to {DIST_MAX} m, got {over!r}"
        )
    return float(max(MARGIN_FLOOR_M, over + 0.01))


def _counted(found: list[Stretch] | None) -> list[Stretch]:
    """The stretches that count (none when they were not measured: an invalid run)."""
    return [s for s in found or [] if s.kind in HAND_KINDS and not s.idle]


ARM_KINDS = ("left_hand-right_hand", "left_hand-right_arm", "right_hand-left_arm")


def _overlap(a: Stretch, b: Stretch) -> bool:
    """Same phase and, in play, overlapping source frames (outside play: the same phase)."""
    if a.phase != b.phase:
        return False
    if a.phase == "play":
        return a.frame0 <= b.frame1 and b.frame0 <= a.frame1
    return True


def _same_time(a: Stretch, b: Stretch) -> bool:
    """Same phase and overlapping source frames (play) or physics steps (any other phase)."""
    if a.phase != b.phase:
        return False
    if a.phase == "play":
        return a.frame0 <= b.frame1 and b.frame0 <= a.frame1
    return a.step0 <= b.step1 and b.step0 <= a.step1


def _same_place(a: Stretch, b: Stretch) -> bool:
    """Same kind, same two bodies, and source frames that overlap (outside play: the same phase)."""
    return a.kind == b.kind and a.bodies == b.bodies and _overlap(a, b)


def accepted_by(s4: Stretch, case1: list[Stretch]) -> tuple[str, Stretch] | None:
    """The rule that accepts a case 4 stretch, with the case 1 stretch it was matched to, or None.
    "same place": case 1 has it and it is not worse (5 mm slack). "arm pair" (accepted by a person
    on 2026-12-17): an arm-to-arm stretch that case 1 has as ANY arm-to-arm kind in the same phase
    with overlapping source frames (play) or physics steps (other phases),
    not deeper (no slack) and not a real contact where case 1 had none."""
    for s1 in case1:
        if (
            _same_place(s4, s1)
            and not (s4.real_contact and not s1.real_contact)
            and s4.min_gap_m >= s1.min_gap_m - KNOWN_GAP_SLACK_M
        ):
            return "same place", s1
    if s4.kind in ARM_KINDS:
        for s1 in case1:
            if (
                s1.kind in ARM_KINDS
                and _same_time(s4, s1)
                and not (s4.real_contact and not s1.real_contact)
                and s4.min_gap_m >= s1.min_gap_m
            ):
                return "arm pair", s1
    return None


def known(s4: Stretch, case1: list[Stretch]) -> bool:
    """A case 4 stretch that case 1 already has, and that is not worse (see `accepted_by`)."""
    return accepted_by(s4, case1) is not None


def arm_pair_accepted(cases: Mapping[str, Mapping[str, Any]]) -> list[dict[str, Any]]:
    """The counted case 4 stretches that only the arm-pair rule accepts, with their case 1 match."""
    out: list[dict[str, Any]] = []
    if "1" not in cases or "4" not in cases:  # an invalid case 1 or 2 skips cases 3 and 4
        return out
    for s4 in _counted(cases["4"]["stretches"]):
        got = accepted_by(s4, cases["1"]["stretches"] or [])
        if got is not None and got[0] == "arm pair":
            out.append({"case4": s4, "case1": got[1]})
    return out


def verdict(cases: Mapping[str, Mapping[str, Any]], fix: Mapping[str, Any]) -> Verdict:
    """INVALID, then NOT_FIXED, then REGRESSION, else PASS. Idle-stance hip stretches never count."""
    if not all(c["valid"] for c in cases.values()) or fix.get("invalid_round"):
        return "INVALID"
    if (
        _counted(cases["3"]["stretches"])
        or not fix["fixed"]
        or float(fix.get("max_change_rad", 0.0)) > MAX_CHANGE + 1e-9
    ):
        return "NOT_FIXED"
    case1 = cases["1"]["stretches"]
    if any(not known(s, case1) for s in _counted(cases["4"]["stretches"])):
        return "REGRESSION"
    return "PASS"


def video_time(run: Mapping[str, NDArray[Any]], fps: float, frame: int) -> float | None:
    """The time (s) in the video of `run` at the first tick whose source frame reaches `frame`
    (the video has one picture per 50 Hz tick, the hold included); None if it never does."""
    at = np.flatnonzero(np.asarray(run["cursor"], np.float64) * fps / 50 >= frame - 1e-9)
    return float(at[0]) / VIDEO_FPS if len(at) else None


def not_measured(run: Mapping[str, NDArray[Any]]) -> str | None:
    """Why the stretches of this run were not measured (None: the run is valid)."""
    if valid(run):
        return None
    reasons = []
    if fell(run):
        reasons.append("the robot fell")
    if int(run["warnings"]) != 0:
        reasons.append(f"{int(run['warnings'])} MuJoCo warnings")
    if float(run["finger_err_free_max"]) > FINGER_FREE_ERR_MAX:
        reasons.append("free finger error above the limit")
    if enter_mismatched(run):
        reasons.append("the start blend began from joints the robot did not stand in")
    return "; ".join(reasons) or "numbers that are not finite"


def kind_min_gaps(g: Gaps, run: Mapping[str, NDArray[Any]]) -> dict[str, float]:
    """The smallest gap per hand kind over the whole run (hand-hip: outside the idle stance)."""
    busy = _step_labels(run, len(g.dist)) != "idle"
    return {
        kind: float(g.dist[busy if kind in HIP_KINDS else slice(None), k].min())
        for k, kind in enumerate(KINDS)
        if kind in HAND_KINDS
    }


def _hand_side(name: str) -> str | None:
    """ "left" or "right" for the wrist link and the finger links of that hand, else None."""
    for side in ("left", "right"):
        if _is_hand(name, side):
            return side
    return None


def _shown(a: str, b: str) -> bool:
    """A contact is labelled when a hand takes part and the two bodies are not of the same hand."""
    sa, sb = _hand_side(a), _hand_side(b)
    return (sa is not None or sb is not None) and sa != sb


def _marks_and_lines(
    run: Mapping[str, NDArray[Any]], found: list[Stretch]
) -> tuple[NDArray[np.bool_], list[list[str]]]:
    """Per 50 Hz tick: whether the (left, right) hand is in a hand stretch at the margin, and the text
    lines (phase, dance time, the real contacts of the tick's four steps)."""
    n = len(run["phase"])
    marks = np.zeros((n, 2), bool)
    for s in _counted(found):
        first, second = s.kind.split("-")
        sides = {first.split("_")[0]} | ({"right"} if second == "right_hand" else set())
        for i, side in enumerate(("left", "right")):
            if side in sides:
                marks[s.step0 // 4 : s.step1 // 4 + 1, i] = True
    lines: list[list[str]] = []
    for t in range(n):
        cursor = float(run["cursor"][t])
        text = f"phase {run['phase'][t]}" + (
            f"   dance time {cursor / 50:5.2f} s" if cursor == cursor else ""
        )
        pairs = sorted(
            {
                (a.replace("_link", ""), b.replace("_link", ""))
                for step in run["contacts200"][4 * t : 4 * t + 4]
                for a, b in json.loads(str(step))
                if _shown(a, b)
            }
        )
        more = [f"+{len(pairs) - 3} more contacts (see contacts.json)"] if len(pairs) > 3 else []
        lines.append([text] + [f"CONTACT: {a} - {b}" for a, b in pairs[:3]] + more)
    return marks, lines


def render(
    robot: DanceRobot,
    qpos: NDArray[np.float64],
    out: Path,
    marks: NDArray[np.bool_],
    lines: list[list[str]] | None = None,
) -> None:
    """An mp4 of the poses `qpos` [T, nq] at 50 fps (offscreen: needs MUJOCO_GL=egl). The hand
    geoms of a side turn red on the ticks where `marks` [T, 2] (left, right) is true; `lines[t]` is
    drawn as text."""
    m = robot.m
    m.vis.global_.offwidth, m.vis.global_.offheight = VIDEO_W, VIDEO_H
    base_geom, base_site = m.geom_rgba.copy(), m.site_rgba.copy()
    m.site_rgba[:, 3] = 0  # the scene's marker sites
    data, cam = mujoco.MjData(m), mujoco.MjvCamera()
    cam.distance, cam.azimuth, cam.elevation = 2.0, 155, -8
    hand_geoms = [
        [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) in robot.hand_bodies[side]]
        for side in ("left", "right")
    ]
    raw = out.with_suffix(".raw.mp4")
    writer = cv2.VideoWriter(
        str(raw), cv2.VideoWriter.fourcc(*"mp4v"), VIDEO_FPS, (VIDEO_W, VIDEO_H)
    )
    if not writer.isOpened():
        raise RuntimeError(f"cannot write {raw}")
    try:
        with mujoco.Renderer(m, VIDEO_H, VIDEO_W) as renderer:
            for t in range(len(qpos)):
                m.geom_rgba[:] = base_geom
                for i, geoms in enumerate(hand_geoms):
                    if marks[t, i]:
                        m.geom_rgba[geoms] = (1.0, 0.1, 0.1, 1.0)
                data.qpos[:] = qpos[t]
                mujoco.mj_forward(m, data)
                cam.lookat[:] = (data.qpos[0], data.qpos[1], 0.85)
                renderer.update_scene(data, cam)
                img = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)
                for i, text in enumerate(lines[t] if lines else []):
                    colour = (60, 60, 255) if text.startswith("CONTACT") else (255, 255, 255)
                    at = (14, 30 + 28 * i)
                    cv2.putText(
                        img, text, at, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA
                    )
                    cv2.putText(
                        img, text, at, cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2, cv2.LINE_AA
                    )
                writer.write(img)
    finally:
        writer.release()
        m.geom_rgba[:], m.site_rgba[:] = base_geom, base_site
    if shutil.which("ffmpeg"):  # OpenCV writes MPEG-4 part 2; browsers want H.264
        subprocess.run(
            [
                "ffmpeg",
                "-y",
                "-loglevel",
                "error",
                "-i",
                str(raw),
                "-c:v",
                "libx264",
                "-pix_fmt",
                "yuv420p",
                "-crf",
                "23",
                str(out),
            ],
            check=True,
        )
        raw.unlink()
    else:
        raw.replace(out)


def run_case(
    motion: Path,
    profile: Profile,
    out: Path,
    *,
    margin: float,
    model_dir: Path,
    video: bool = True,
    play: Callable[..., dict[str, NDArray[Any]]] = play,
    window_delay: int = 1,
) -> dict[str, Any]:
    """Plays `motion` on `profile`; writes run.npz, contacts.json and (video) video.mp4 to `out`.
    Returns the summary numbers, the stretch list at `margin`, and (underscore keys, for the
    callers in this module) the run, its gaps and the robot."""
    out.mkdir(parents=True, exist_ok=True)
    # the player blends into the start pose from the joints the robot stands in
    stand = standing_joints(profile, model_dir=model_dir)
    c: Commanded = commanded(motion, window_delay=window_delay, enter_joints=stand)
    run = play(profile, c, model_dir=model_dir)
    save_run(out / "run.npz", run)
    robot = DanceRobot(profile)
    g: Gaps | None = None
    found: list[Stretch] | None = None  # None: not measured, the run is not valid
    kind_min: dict[str, float] | None = None
    why = not_measured(run)
    if (
        why is None
    ):  # the stretches of an invalid run mean nothing, and a bad cursor cannot be framed
        g = gaps(robot, run["qpos200"])
        found = stretches(g, run, robot, margin=margin)
        why = unmeasured(g, run, robot, found)  # the case is invalid, never excused by its numbers
        if why is None:
            kind_min = kind_min_gaps(g, run)
        else:
            found = None
    info = summary(run, found)
    info["valid"] = info["valid"] and why is None
    write_contacts(out / "contacts.json", found, info)
    if video:
        marks, lines = _marks_and_lines(run, found or [])
        render(robot, run["qpos"], out / "video.mp4", marks, lines)
    return {
        **info,
        # the smallest gap over the hand kinds on the steps the stretches are cut from, whether or
        # not a stretch exists; the smallest gap of the stretches alone is `min_stretch_gap_m`
        "min_stretch_gap_m": info["min_gap_m"],
        "min_gap_m": None if kind_min is None else min(kind_min.values(), default=None),
        "stretches": found,
        "not_measured": why,
        "fps": float(run["fps"]),
        "kind_min_gap_m": kind_min,
        "_run": run,
        "_gaps": g,
        "_robot": robot,
    }


def fix_until_clear(
    src: Path,
    candidate: Path,
    out: Path,
    case2: dict[str, Any],
    *,
    margin: float,
    model_dir: Path,
    rounds: int = ROUNDS,
    over: float = OVER,
    play: Callable[..., dict[str, NDArray[Any]]] = play,
    window_delay: int = 1,
    pull_back: bool = False,
) -> dict[str, Any]:
    """Round 0 fixes `src` on the case 2 run, round k the file of round k-1 on its run; every round
    is solved at `margin + over` and judged at `margin`, against the original `src` (`origin`).
    An interval whose best change keeps every limit but ends between the two is taken
    (`accept_margin` = `margin`) and listed in the round's `below_aim` with the gap the fixer
    predicts; only the round's physics run decides whether the round is clear. Without `pull_back`
    a round keeps the earlier rounds' change at frames that are clear in the run.
    Each round's file `out/rounds/r<k>.npz` is played on the Dex3 profile of case 2. Stops when
    the judged run has no hand stretch (`fixed`), after `rounds` rounds, when a round changes
    nothing, or when a round's run is not valid (`invalid_round`: never a clear round, even with
    no stretch left). `candidate` is the last round's file."""
    solve = margin + over
    robot: DanceRobot = case2["_robot"]
    profile = robot.profile
    with np.load(src) as z:
        q_origin = z["q"].astype(np.float64)
        q_current = z["q"]
    run = case2["_run"]
    stretch_list = stretches(case2["_gaps"], run, robot, margin=solve)
    current = src
    last: dict[str, Any] | None = None
    per_round: list[dict[str, Any]] = []
    fixed = False
    invalid_round = False
    res = None
    for k in range(rounds):
        res = fix_motion(
            current,
            run,
            stretch_list,
            robot,
            margin=solve,
            origin=src,
            accept_margin=margin,
            pull_back=pull_back,
        )
        dst = out / "rounds" / f"r{k}.npz"
        dst.parent.mkdir(parents=True, exist_ok=True)
        write_fixed(src, dst, res.q, {"margin": margin, "solve_margin": solve, "round": k})
        with np.load(dst) as z:
            q_new = z["q"]
        unchanged = np.array_equal(q_new, q_current)
        last = run_case(
            dst,
            profile,
            out / "rounds" / f"r{k}",
            margin=margin,
            model_dir=model_dir,
            video=False,
            play=play,
            window_delay=window_delay,
        )
        left = _counted(last["stretches"])
        per_round.append(
            {
                "round": k,
                "stretches": None if last["stretches"] is None else len(left),
                "real_contacts": None
                if last["stretches"] is None
                else sum(s.real_contact for s in left),
                "min_gap_m": last["min_gap_m"],
                "not_measured": last["not_measured"],
                "max_change_rad": res.max_change_rad,
                "changed_frames": res.changed_frames,
                "valid": bool(last["valid"]),
                "not_fixed": [
                    {"kind": s.kind, "phase": s.phase, "frames": [s.frame0, s.frame1], "why": why}
                    for s, why in res.not_fixed
                ],
                "below_aim": [
                    {"frames": [first, last_frame], "gap_m": gap}
                    for first, last_frame, gap in res.below_aim
                ],
            }
        )
        current, q_current = dst, q_new
        if not last["valid"]:  # never a clear round, even with no stretch left
            invalid_round = True
            break
        if not left:
            fixed = True
            break
        if unchanged:
            break
        run = last["_run"]
        stretch_list = stretches(last["_gaps"], run, robot, margin=solve)
    assert res is not None and last is not None
    shutil.copyfile(current, candidate)
    total = np.abs(res.q[:, ARM_COLS] - q_origin[:, ARM_COLS])
    frame = int(np.unravel_index(np.argmax(total), total.shape)[0]) if total.max() > 0 else 0
    return {
        "fixed": fixed,
        "invalid_round": invalid_round,
        "rounds": len(per_round),
        "margin": margin,
        "solve_margin": solve,
        "per_round": per_round,
        "changed_frames": res.changed_frames,
        "n_frames": len(q_origin),
        "max_change_rad": res.max_change_rad,
        "max_change_joint": res.max_change_joint,
        "max_change_frame": frame,
        "fps": float(case2["fps"]),
        "review": res.review,
        "peak_speed_before": res.peak_speed_before,
        "peak_speed_after": res.peak_speed_after,
        "not_fixed": per_round[-1]["not_fixed"],
        "below_aim": per_round[-1]["below_aim"],
        "touches_start_or_end": res.touches_start_or_end,
        "source_range": res.source_range,
    }


def _read_gate(path: Path, what: str) -> tuple[dict[str, Any], str]:
    """The result file as a dict and the SHA-256 of the very bytes that were parsed."""
    try:
        data = path.read_bytes()
    except OSError as e:
        raise RefusedError(f"the {what} result {path} cannot be read: {e}") from e
    try:
        doc = json.loads(data)
    except ValueError as e:
        raise RefusedError(f"the {what} result {path} is not valid JSON: {e}") from e
    if not isinstance(doc, dict):
        raise RefusedError(f"the {what} result {path} is not a JSON object")
    return doc, hashlib.sha256(data).hexdigest()


ACCEPTANCE = re.compile(r"\S.*, \d{4}-\d{2}-\d{2}")  # "<who>, YYYY-MM-DD"


def _passed_or_accepted(fid: Mapping[str, Any]) -> bool:
    """`passed` is true, or the user's acceptance is a string "<who>, YYYY-MM-DD"."""
    accepted = fid.get("accepted")
    return fid.get("passed") is True or (
        isinstance(accepted, str) and ACCEPTANCE.fullmatch(accepted) is not None
    )


def _check_setup(
    doc: Mapping[str, Any], what: str, profiles: tuple[Profile, ...], model_dir: Path
) -> None:
    for p in profiles:
        if doc.get("knobs") != common_knobs(p):
            raise RefusedError(f"the {what} result was made with other knobs than this run's {p}")
    if doc.get("hashes") != model_hashes(model_dir):
        raise RefusedError(f"the {what} result was made with other model files (hashes differ)")


def _fidelity_lag(fid: Mapping[str, Any]) -> float:
    """The lag (s) between the simulated and the measured joints that the fidelity result found."""
    lag = fid.get("lag_s")
    if isinstance(lag, bool) or not isinstance(lag, (int, float)) or not math.isfinite(lag):
        raise RefusedError(f"the fidelity result has no usable lag_s, got {lag!r}")
    return float(lag)


def check_clearance_lag(clr: Mapping[str, Any], fid: Mapping[str, Any]) -> None:
    """The clearance was measured at the lag of the fidelity result. A clearance result without a
    lag_s (an earlier one) is accepted only when that lag is 0."""
    lag = _fidelity_lag(fid)
    if "lag_s" not in clr:
        if lag != 0.0:
            raise RefusedError(f"the clearance result has no lag_s, the fidelity result's is {lag}")
    elif clr["lag_s"] != lag:
        raise RefusedError(
            f"the clearance result was made with the lag {clr['lag_s']!r}, the fidelity result's is {lag}"
        )


def check_clearance_evidence(clr: Mapping[str, Any]) -> None:
    """The clearance result is a measurement: it has samples, it was made with the near limit of
    this tool, and its overall maximum is not below the largest per-kind value."""
    samples = clr.get("samples")
    if isinstance(samples, bool) or not isinstance(samples, int) or samples <= 0:
        raise RefusedError(f"the clearance result has {samples!r} samples, it needs at least 1")
    if clr.get("near_m") != NEAR_M:
        raise RefusedError(
            f"the clearance result was made with the near limit {clr.get('near_m')!r}, not {NEAR_M}"
        )
    kinds = clr.get("kinds")
    if not isinstance(kinds, Mapping):
        raise RefusedError("the clearance result has no per-kind values")
    if not kinds:
        raise RefusedError("the clearance result has no kind")
    per_kind = []
    for kind, v in kinds.items():
        if not isinstance(v, Mapping) or not v.get("n"):
            continue  # a kind without samples has no maximum
        x = v.get("over_max_mm")
        if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x):
            raise RefusedError(f"the clearance result has no finite over_max_mm for {kind}: {x!r}")
        per_kind.append(x)
    if not per_kind:
        raise RefusedError("the clearance result has no kind with samples")
    overall = 1000 * float(clr["clearance_overestimate_m"])
    if not math.isfinite(overall) or overall < max(per_kind) - 0.011:  # both are rounded to 0.01 mm
        raise RefusedError(
            f"the clearance result's overall maximum {overall:.2f} mm is below its largest "
            f"per-kind value {max(per_kind):.2f} mm"
        )


def check_clearance_inputs(
    run: Mapping[str, NDArray[Any]], fid: Mapping[str, Any], model_dir: Path
) -> None:
    """The saved default-hand run behind clearance.json must be the run that fidelity.json passed:
    its knobs and hashes are the fidelity result's and this run's, and it is valid."""
    if not _passed_or_accepted(fid):
        raise RefusedError("the fidelity result has not passed and the user has not accepted it")
    _check_setup(fid, "fidelity", (DEFAULT_HAND,), model_dir)
    if not valid(run):
        raise RefusedError("the saved run is not valid (fell, warning or non-finite numbers)")
    here = {"knobs": common_knobs(DEFAULT_HAND), "hashes": model_hashes(model_dir)}
    for key in ("knobs", "hashes"):
        if json.loads(str(run[key])) != here[key]:
            raise RefusedError(f"the saved run's {key} differ from this setup (an old run?)")
    if json.loads(str(run["profile"])).get("hand") != "default":
        raise RefusedError("the saved run is not a default-hand run")


def check_record_hashes(fid: Mapping[str, Any], cmd: Path, state: Path) -> None:
    """The command and state records read now are the ones fidelity.json was made from."""
    recorded = fid.get("inputs")
    for p in (cmd, state):
        if not isinstance(recorded, Mapping) or recorded.get(p.name) != _sha256(p):
            raise RefusedError(f"{p.name} is not the record the fidelity result was made from")


def check_saved_run(run: Mapping[str, NDArray[Any]], c: Commanded) -> None:
    """The saved run played the whole command record (`record_span`) and then the handback: a
    truncated or different run is refused."""
    n = len(c.phase)
    if len(run["phase"]) != n + HANDBACK_TICKS or len(run["qpos200"]) != 4 * (n + HANDBACK_TICKS):
        raise RefusedError(
            f"the saved run has {len(run['phase'])} ticks, the record needs {n + HANDBACK_TICKS} "
            "(truncated? wrong length)"
        )
    if not np.array_equal(
        np.asarray(run["phase"][:n]).astype(str), np.asarray(c.phase).astype(str)
    ):
        raise RefusedError("the saved run's phase sequence is not the record's")
    if not np.array_equal(
        np.asarray(run["cursor"][:n], float), np.asarray(c.cursor, float), equal_nan=True
    ):
        raise RefusedError("the saved run's cursor is not the record's")
    if not np.allclose(run["cmd_joints"][:n], c.joints, rtol=0, atol=1e-9):
        raise RefusedError("the saved run's commanded joints are not the record's")


def _plain(x: Any) -> Any:
    """JSON-ready: dataclasses, numpy values, paths; keys that start with an underscore dropped."""
    if dataclasses.is_dataclass(x) and not isinstance(x, type):
        return _plain(dataclasses.asdict(x))
    if isinstance(x, Mapping):
        return {str(k): _plain(v) for k, v in x.items() if not str(k).startswith("_")}
    if isinstance(x, (list, tuple)):
        return [_plain(v) for v in x]
    if isinstance(x, np.ndarray):
        return _plain(x.tolist())
    if isinstance(x, np.generic):
        return x.item()
    if isinstance(x, Path):
        return str(x)
    return x


def _now() -> str:
    return datetime.datetime.now().astimezone().isoformat(timespec="seconds")


def _write_verdict(
    out: Path, name: str, verdict_: str, *, atomic: bool = False, **extra: Any
) -> None:
    """verdict.json; `atomic`: through a temporary file and os.replace, so that the old verdict
    stays whole when the write fails."""
    doc = {"verdict": verdict_, "dance": name, "time": _now(), **extra}
    text = json.dumps(_plain(doc), indent=2) + "\n"
    if not atomic:
        (out / "verdict.json").write_text(text)
        return
    tmp = out / ".verdict.json.tmp"
    try:
        tmp.write_text(text)
        os.replace(tmp, out / "verdict.json")
    except BaseException:
        with contextlib.suppress(OSError):
            tmp.unlink(missing_ok=True)
        raise


def check_candidate(snapshot: Path, cand: Path) -> None:
    """The stored candidate is the snapshot with a change of the arm columns 22-35 of `q` only:
    every other array equal (but `meta`), every value finite, the change at most MAX_CHANGE and
    CHANGE_VEL_CAP (the fixer's own tolerance). RuntimeError otherwise."""
    with np.load(snapshot, allow_pickle=False) as a, np.load(cand, allow_pickle=False) as b:
        old, new = {k: a[k] for k in a.files}, {k: b[k] for k in b.files}
    for name, arr in old.items():
        if arr.dtype.kind in "fc" and not np.isfinite(arr).all():
            raise RuntimeError(f"the source snapshot has values that are not finite in {name!r}")
    if old.keys() != new.keys():
        raise RuntimeError("the candidate has other arrays than its source snapshot")
    for key in old.keys() - {"q", "meta"}:
        if old[key].dtype != new[key].dtype or old[key].tobytes() != new[key].tobytes():
            raise RuntimeError(f"the candidate differs from its source snapshot in {key!r}")
    q0, q1 = old["q"], new["q"]
    if q0.shape != q1.shape or q0.dtype != q1.dtype:
        raise RuntimeError("the candidate's q has another shape or type than the snapshot's")
    if not np.isfinite(q1).all():
        raise RuntimeError("the candidate has values that are not finite")
    if q0[:, :22].tobytes() != q1[:, :22].tobytes():
        raise RuntimeError("the candidate differs from its source snapshot outside the arm columns")
    change = q1[:, ARM_COLS].astype(np.float64) - q0[:, ARM_COLS].astype(np.float64)
    if np.abs(change).max() > MAX_CHANGE + 1e-9:
        raise RuntimeError(f"the candidate changes an arm joint by more than {MAX_CHANGE} rad")
    fps = float(old["fps"])
    if fps <= 0:
        raise RuntimeError(f"the source snapshot has fps {fps}")
    if len(change) > 1:
        steps = np.abs(np.diff(change, axis=0)).max() * fps
        central = np.abs(np.gradient(change, 1 / fps, axis=0)).max()
        if max(steps, central) > CHANGE_VEL_CAP + 1e-9:
            raise RuntimeError(f"the candidate's change speed is above {CHANGE_VEL_CAP} rad/s")


def _refuse_motion_inside(motion: Path, out: Path) -> None:
    """The motion file must not lie in the output directory: the runner writes there."""
    if motion.resolve().is_relative_to(out.resolve()):
        raise RefusedError(f"{motion} lies inside the output directory {out}")


def _refuse_other_dance(out: Path, name: str) -> None:
    """One dance per output directory: a verdict or a motion file of another dance is refused,
    before anything in the directory is changed."""
    try:
        other = json.loads((out / "verdict.json").read_text()).get("dance")
    except (OSError, ValueError, AttributeError):
        other = None
    if isinstance(other, str) and other != name:
        raise RefusedError(f"{out} holds the verdict of the dance {other!r}, not {name!r}")
    own = {f"{name}_dex3{tail}.npz" for tail in ("", ".candidate", ".previous")}
    for p in out.glob("*_dex3*.npz"):
        if p.name not in own:
            raise RefusedError(f"{out} holds {p.name}, a file of another dance than {name!r}")


def check_dance(
    motion: Path,
    out: Path,
    *,
    fidelity: Path,
    clearance: Path,
    margin: float | None,
    model_dir: Path | None,
    profiles: tuple[Profile, Profile] = (DEFAULT_HAND, DEX3),
    window_delay: int = 1,
    video: bool = True,
    play: Callable[..., dict[str, NDArray[Any]]] = play,
    compare: bool = False,
    pull_back: bool = False,
) -> dict[str, Any]:
    """The four cases, the fix and the verdict for one dance; see the module docstring.

    One runner per output directory: an exclusive lock on `out/.lock` is taken first and held to
    the end; a runner that cannot get it, and a directory that holds another dance, are refused
    (`RefusedError`) with nothing touched, and no verdict.json is written. Then, before anything
    else is read or resolved (`model_dir` None means $GEAR_SONIC_MODEL_DIR), whatever an earlier run
    approved is retired: a final file goes to `<name>_dex3.previous.npz`, the candidate and the old
    reports are removed, and verdict.json says RUNNING. A refusal (no passed or accepted fidelity
    result, a fidelity or clearance result made with other knobs, model files or each other, a
    malformed gate value, a margin that is too small or too big, profiles that are not (default
    hand, Dex3 fist)) writes verdict "REFUSED"; any other exception writes "ERROR"; both leave no
    final file. The fixed file is `<name>_dex3.candidate.npz` until the verdict is PASS: the PASS
    verdict.json (with the dance, the file name and its SHA-256) and the reports are written first,
    and the rename to `<name>_dex3.npz` is the last step, after the candidate's SHA-256 is checked
    to be that of the file whose replays were judged. `compare` adds two case 2 runs on the
    original motion: the open hand, and window delay 2. `pull_back`: see `fix_until_clear`; it and
    the accept margin (the judged margin) are recorded in both JSON files."""
    name = motion.stem
    out.mkdir(parents=True, exist_ok=True)
    with (out / ".lock").open("w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as e:
            raise RefusedError(
                f"another runner holds the lock of {out}; nothing was touched"
            ) from e
        _refuse_other_dance(out, name)
        _refuse_motion_inside(motion, out)
        final, cand = out / f"{name}_dex3.npz", out / f"{name}_dex3.candidate.npz"
        reports = (out / "report.md", out / "report.json")
        # the old verdict goes first: a PASS must not outlive the retirement of its file; if this
        # write fails the run stops and nothing else has been touched
        _write_verdict(out, name, "RUNNING", atomic=True)
        known: dict[str, Any] = {"margin": None, "accept_margin": None, "pull_back": pull_back}
        try:
            if final.exists():
                final.replace(out / f"{name}_dex3.previous.npz")
            cand.unlink(missing_ok=True)
            for r in reports:
                r.unlink(missing_ok=True)
            if model_dir is None:
                model_dir = Path(os.environ["GEAR_SONIC_MODEL_DIR"])
            return _check_dance(
                motion,
                out,
                fidelity,
                clearance,
                margin,
                model_dir,
                profiles,
                window_delay,
                video,
                play,
                compare,
                pull_back,
                known,
            )
        except RefusedError as e:
            with contextlib.suppress(OSError):
                _write_verdict(out, name, "REFUSED", reason=str(e), **known)
            raise
        except Exception as e:
            reason = f"{type(e).__name__}: {e}"
            # the ERROR verdict first: it does not depend on any cleanup; every cleanup step has
            # its own try for any exception (the ERROR write can raise more than OSError), a
            # failure is printed (a broken stderr does not stop the next steps),
            # and the original exception is the one raised
            steps: list[Callable[[], Any]] = [
                lambda: _write_verdict(out, name, "ERROR", reason=reason, **known),
                lambda: final.unlink(missing_ok=True),
                *[lambda r=r: r.unlink(missing_ok=True) for r in reports],  # type: ignore[misc]
            ]
            for step in steps:
                try:
                    step()
                except Exception as cleanup:
                    with contextlib.suppress(OSError, ValueError):
                        print(f"cleanup failed: {cleanup}", file=sys.stderr)
            raise


def _check_dance(
    motion: Path,
    out: Path,
    fidelity: Path,
    clearance: Path,
    margin: float | None,
    model_dir: Path,
    profiles: tuple[Profile, Profile],
    window_delay: int,
    video: bool,
    play: Callable[..., dict[str, NDArray[Any]]],
    compare: bool,
    pull_back: bool,
    known: dict[str, Any],
) -> dict[str, Any]:
    """`known` is filled with the margin and the accept margin as soon as they are settled, so a
    REFUSED or ERROR verdict from here on carries them."""
    first, second = profiles
    if first.hand != "default" or second.hand != "dex3" or second.hand_pose != "fist":
        raise RefusedError(
            "the profiles must be (default hand, Dex3 closed fist); got "
            f"({first.hand}/{first.hand_pose}, {second.hand}/{second.hand_pose})"
        )
    fid, fid_sha = _read_gate(fidelity, "fidelity")
    if not _passed_or_accepted(fid):
        raise RefusedError("the fidelity result has not passed and the user has not accepted it")
    _check_setup(fid, "fidelity", profiles, model_dir)
    clr, _ = _read_gate(clearance, "clearance")
    _check_setup(clr, "clearance", profiles, model_dir)
    if clr.get("fidelity_sha256") != fid_sha:
        raise RefusedError(
            "the clearance result was made with another fidelity.json than the one given"
        )
    lowest = smallest_margin(clr)
    check_clearance_evidence(clr)
    check_clearance_lag(clr, fid)
    if margin is None:
        margin = lowest
    elif not (isinstance(margin, (int, float)) and math.isfinite(margin) and margin > 0):
        raise RefusedError(f"margin must be a finite number above 0, got {margin!r}")
    elif margin < lowest - 1e-9:
        raise RefusedError(f"margin {margin} is below the smallest allowed margin {lowest:.4f}")
    if margin + OVER > DIST_MAX - 1e-6:  # floating point: 0.09 + 0.01 is just below 0.1
        raise RefusedError(
            f"margin {margin} plus the solve margin {OVER} must stay below the distance range "
            f"{DIST_MAX} m"
        )
    known["margin"] = known["accept_margin"] = margin

    name = motion.stem
    final, cand = out / f"{name}_dex3.npz", out / f"{name}_dex3.candidate.npz"
    # the motion file is read once, under the lock: every case, round and write uses this copy
    snapshot = out / "source.npz"
    source = motion.read_bytes()
    tmp = out / ".source.npz.tmp"  # os.replace puts a file where a link at that path was
    tmp.write_bytes(source)
    os.replace(tmp, snapshot)
    source_sha = hashlib.sha256(source).hexdigest()

    def case(n: str, path: Path, profile: Profile, **kw: Any) -> dict[str, Any]:
        return run_case(
            path,
            profile,
            out / kw.pop("sub", f"case{n}"),
            margin=margin,
            model_dir=model_dir,
            play=play,
            window_delay=kw.pop("window_delay", window_delay),
            video=kw.pop("video", video),
        )

    approved: str | None = None
    cases = {"1": case("1", snapshot, first), "2": case("2", snapshot, second)}
    fix: dict[str, Any] = {
        "fixed": False,
        "invalid_round": False,
        "rounds": 0,
        "per_round": [],
        "not_fixed": [],
        "below_aim": [],
        "review": [],
    }
    if all(c["valid"] for c in cases.values()):  # a fall makes the stretches meaningless
        fix = fix_until_clear(
            snapshot,
            cand,
            out,
            cases["2"],
            margin=margin,
            model_dir=model_dir,
            play=play,
            window_delay=window_delay,
            pull_back=pull_back,
        )
        approved = _sha256(cand)  # the file whose replays are judged below
        cases["3"] = case("3", cand, second)
        cases["4"] = case("4", cand, first)
        fix["review_video_s"] = [  # where the review list is in the video of case 3
            video_time(cases["3"]["_run"], float(cases["3"]["fps"]), frame)
            for _, frame, _ in fix["review"]
        ]
    comparisons: dict[str, dict[str, Any]] = {}
    if approved is not None and _sha256(cand) != approved:
        raise RuntimeError("the candidate file changed while it was judged")
    if compare:
        opened = dataclasses.replace(second, hand_pose="open")
        comparisons = {
            "open": case("2", snapshot, opened, sub="case2-open", video=False),
            "delay2": case("2", snapshot, second, sub="case2-delay2", video=False, window_delay=2),
        }
    result_verdict = verdict(cases, fix)
    videos = {n: str(out / f"case{n}" / "video.mp4") for n in cases} if video else {}
    played = fid.get("played")
    result: dict[str, Any] = {
        "dance": name,
        "verdict": result_verdict,
        "time": _now(),
        "source_sha256": source_sha,
        "margin": margin,
        "accept_margin": margin,
        "pull_back": pull_back,
        "smallest_margin": lowest,
        "fidelity_min_margin_m": fid.get("min_margin_m"),
        "clearance_overestimate_m": clr["clearance_overestimate_m"],
        "fidelity": {
            "cmd": played.get("cmd") if isinstance(played, Mapping) else None,
            **{
                k: fid.get(k)
                for k in (
                    "passed",
                    "accepted",
                    "fingertip_path_rms_m",
                    "fingertip_path_p99_m",
                    "fingertip_path_max_m",
                )
            },
        },
        "window_delay": window_delay,
        "profiles": [dataclasses.asdict(p) for p in profiles],
        "knobs": common_knobs(second),
        "hashes": model_hashes(model_dir),
        "cases": {n: _plain(c) | {"stretches": c["stretches"]} for n, c in cases.items()},
        "arm_pair_accepted": arm_pair_accepted(cases),
        "fix": fix,
        "comparisons": {
            n: _plain(c) | {"stretches": c["stretches"]} for n, c in comparisons.items()
        },
        "videos": videos,
        "candidate": str(final if result_verdict == "PASS" else cand),
    }
    if result_verdict == "PASS":  # before any PASS is written
        if approved is None or _sha256(cand) != approved:
            raise RuntimeError("the candidate file changed while it was judged")
        check_candidate(snapshot, cand)
    text = report(name, result)  # everything that can raise happens before the final rename
    keys = (
        "source_sha256",
        "margin",
        "accept_margin",
        "pull_back",
        "window_delay",
        "profiles",
        "knobs",
        "hashes",
    )
    bound: dict[str, Any] = (
        {"file": final.name, "sha256": approved} if result_verdict == "PASS" else {}
    )
    _write_verdict(out, name, result_verdict, **{k: result[k] for k in keys}, **bound)
    (out / "report.json").write_text(json.dumps(_plain(result), indent=2) + "\n")
    (out / "report.md").write_text(text)
    if result_verdict == "PASS":
        if _sha256(snapshot) != source_sha:
            raise RuntimeError("the source snapshot changed while the dance was judged")
        if _sha256(cand) != approved:  # last, directly before the rename
            raise RuntimeError("the candidate file changed while it was judged")
        cand.replace(final)
    return result


def _frames(s: Stretch) -> str:
    return f"{s.frame0}-{s.frame1}" if s.phase == "play" else "-"


def _mm(x: float | None) -> str:
    return "none" if x is None else f"{1000 * x:.1f}"


def _video_s(times: list[float | None] | None, i: int) -> str:
    """The video time of review entry i, or why there is none."""
    if times is None or i >= len(times):
        return "a time that is not recorded"
    return f"{times[i]:.2f} s" if times[i] is not None else "no time (the frame is never reached)"


def _when(s: Stretch, fps: float) -> str:
    if s.phase == "play":
        return f"{s.frame0 / fps:.2f}-{s.frame1 / fps:.2f} s"
    return s.phase


def _row(s: Stretch, fps: float) -> str:
    return f"| {s.kind} | {_bodies(s)} | {_when(s, fps)} | {_mm(s.min_gap_m)} | {'yes' if s.real_contact else 'no'} |"


def _bodies(s: Stretch) -> str:
    return " / ".join(x.replace("_link", "") for x in s.bodies)


def _compare(
    title: str, fps: float, a: list[Stretch], b: list[Stretch], name_a: str, name_b: str
) -> list[str]:
    rows = [
        f"## {title}",
        "",
        f"| kind | bodies | time {name_a} | time {name_b} | gap {name_a} (mm) | gap {name_b} (mm) | where |",
        "|---|---|---|---|---|---|---|",
    ]
    a, b = _counted(a), _counted(b)
    used: set[int] = set()
    for s in a:
        match = next((i for i, o in enumerate(b) if i not in used and _same_place(s, o)), None)
        if match is not None:
            used.add(match)
        o = b[match] if match is not None else None
        rows.append(
            f"| {s.kind} | {_bodies(s)} | {_when(s, fps)} | {_when(o, fps) if o else '-'} | "
            f"{_mm(s.min_gap_m)} | {_mm(o.min_gap_m) if o else '-'} | "
            f"{'both' if o else f'only in {name_a}'} |"
        )
    for i, o in enumerate(b):
        if i not in used:
            rows.append(
                f"| {o.kind} | {_bodies(o)} | - | {_when(o, fps)} | - | {_mm(o.min_gap_m)} | "
                f"only in {name_b} |"
            )
    if len(rows) == 4:
        rows.append("| none | | | | | | |")
    return [*rows, ""]


def _pair(d: Any) -> str:
    """left/right values of a fidelity measure in mm."""
    try:
        return f"{1000 * float(d['left']):.1f}/{1000 * float(d['right']):.1f}"
    except (TypeError, KeyError, ValueError):
        return "n/a"


def _fidelity_line(fid: Mapping[str, Any]) -> str:
    verdict_ = (
        "PASS" if fid.get("passed") is True else f"accepted by the user ({fid.get('accepted')})"
    )
    return (
        f"fidelity gate ({fid.get('cmd') or 'robot 224 record'}): fingertip path error "
        f"rms {_pair(fid.get('fingertip_path_rms_m'))} mm, p99 {_pair(fid.get('fingertip_path_p99_m'))} mm, "
        f"max {_pair(fid.get('fingertip_path_max_m'))} mm (left/right) -> {verdict_}"
    )


def _min_margin(x: Any) -> str:
    ok = isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)
    return f"{x:.3f} m" if ok else "not recorded"


def report(dance: str, result: Mapping[str, Any]) -> str:
    """report.md of one dance."""
    cases, fix = result["cases"], result["fix"]
    fps = float(cases["2"]["fps"])
    out = [
        f"# {dance}: {result['verdict']}",
        "",
        f"verdict: {result['verdict']}",
        f"margin: {result['margin']:.3f} m (smallest allowed {result['smallest_margin']:.3f} m = "
        f"max({MARGIN_FLOOR_M}, clearance overestimate {1000 * float(result['clearance_overestimate_m']):.1f} mm + 10 mm); "
        f"fidelity min_margin_m {_min_margin(result['fidelity_min_margin_m'])}, for information only)",
        f"window delay: {result['window_delay']}",
    ]
    if result.get("profiles"):
        out.append(
            "profiles: "
            + "; ".join(
                f"{p['hand']} hand"
                + (f", {p['hand_pose']}, {p['hand_mass_kg']} kg" if p["hand"] == "dex3" else "")
                for p in result["profiles"]
            )
        )
    if result.get("fidelity"):
        out.append(_fidelity_line(result["fidelity"]))
    out += [
        "",
        f"| {dance} | hand stretches | smallest gap (mm) | real contact | fell | max torque-limit |",
        "|---|---|---|---|---|---|",
    ]
    for n, c in cases.items():
        if c["stretches"] is None:
            nm = f"not measured ({c['not_measured']})"
            out.append(
                f"| {n} {CASE_NAMES[n]} | {nm} | {nm} | {nm} | "
                f"{'yes' if c['fell'] else 'no'} | {c['max_sat']:.2f} |"
            )
            continue
        out.append(
            f"| {n} {CASE_NAMES[n]} | {c['hand_stretches']} | {_mm(c['min_gap_m'])} | "
            f"{'yes' if c['real_contact'] else 'no'} | {'yes' if c['fell'] else 'no'} | {c['max_sat']:.2f} |"
        )
    if "n_frames" in fix:
        out += [
            "",
            f"frames changed: {fix['changed_frames']} of {fix['n_frames']}   largest joint change: "
            f"{fix['max_change_rad']:.2f} rad ({fix['max_change_joint'] or 'none'}) at "
            f"{fix['max_change_frame'] / float(fix['fps']):.2f} s (frame {fix['max_change_frame']})",
        ]
    out += [
        "",
        f"## Fix rounds (solved at margin + {1000 * (fix.get('solve_margin', result['margin']) - result['margin']):.0f} mm, judged at the margin)",
        "",
        "| round | stretches left | real contacts | smallest gap (mm) | largest total change (rad) |",
        "|---|---|---|---|---|",
    ]
    for r in fix["per_round"]:
        if r["stretches"] is None:
            nm = f"not measured ({r.get('not_measured')})"
            out.append(f"| {r['round']} | {nm} | {nm} | {nm} | {r['max_change_rad']:.3f} |")
        else:
            out.append(
                f"| {r['round']} | {r['stretches']} | {r['real_contacts']} | "
                f"{_mm(r['min_gap_m'])} | {r['max_change_rad']:.3f} |"
            )
    out += ["", f"fixed: {'yes' if fix['fixed'] else 'no'} after {fix['rounds']} rounds", ""]
    if fix["not_fixed"]:
        out += ["Not fixed in the last round:", ""]
        out += [
            f"- {x['kind']} {x['phase']} frames {x['frames'][0]}-{x['frames'][1]}: {x['why']}"
            for x in fix["not_fixed"]
        ]
        out.append("")
    if "below_aim" not in fix:  # a report.json of an earlier version
        out.append("Intervals taken below the solve aim in the last round: not recorded")
    elif fix["below_aim"]:
        aim = fix["solve_margin"]
        out += [
            f"The solve aimed at margin + {1000 * (aim - result['margin']):.0f} mm "
            f"({1000 * aim:.1f} mm); in the last round these intervals were taken between the "
            f"judged margin ({1000 * result['margin']:.1f} mm) and that aim (the gap is the "
            "fixer's prediction, not the physics run):",
            "",
        ]
        out += [
            f"- frames {x['frames'][0]}-{x['frames'][1]}: {_mm(x['gap_m'])} mm"
            for x in fix["below_aim"]
        ]
    else:
        out.append("Intervals taken below the solve aim in the last round: none")
    out.append("")
    out += [
        "## Smallest gap per hand kind (mm; hand-hip outside the idle stance)",
        "",
        "| kind | " + " | ".join(f"{n} {CASE_NAMES[n]}" for n in cases) + " |",
        "|---|" + "---|" * len(cases),
    ]
    for kind in HAND_KINDS:
        out.append(
            f"| {kind} | "
            + " | ".join(
                "not measured"
                if c["kind_min_gap_m"] is None
                else _mm(c["kind_min_gap_m"].get(kind))
                for c in cases.values()
            )
            + " |"
        )
    out += [
        "",
        "## Case 4 stretches accepted by the arm-pair rule",
        "",
        "This rule was accepted by a person on 2026-12-17: an arm-to-arm stretch of case 4 is "
        "known when case 1 has an arm-to-arm stretch of any kind in the same phase, with "
        "overlapping source frames (play) or physics steps (other phases), not deeper and not a "
        "real contact where case 1 had none. Steps are 200 Hz physics steps.",
        "",
    ]
    pairs = (
        result["arm_pair_accepted"] if "arm_pair_accepted" in result else arm_pair_accepted(cases)
    )
    if pairs:
        out += [
            "| phase | case 4 kind | case 4 bodies | case 4 steps | case 4 frames | case 4 gap (mm) "
            "| case 1 kind | case 1 bodies | case 1 steps | case 1 frames | case 1 gap (mm) |",
            "|---|---|---|---|---|---|---|---|---|---|---|",
        ]
        for p in pairs:
            a, b = p["case4"], p["case1"]
            out.append(
                f"| {a.phase} | {a.kind} | {a.bodies[0]} / {a.bodies[1]} | {a.step0}-{a.step1} | "
                f"{_frames(a)} | {_mm(a.min_gap_m)} | {b.kind} | {b.bodies[0]} / {b.bodies[1]} | "
                f"{b.step0}-{b.step1} | {_frames(b)} | {_mm(b.min_gap_m)} |"
            )
    else:
        out.append("none")
    out += ["", "## Stretches below the margin", ""]
    for n, c in cases.items():
        found: list[Stretch] | None = c["stretches"]
        if found is None:
            out += [f"### {n} {CASE_NAMES[n]}: not measured ({c['not_measured']})", ""]
            continue
        hand = _counted(found)
        out += [
            f"### {n} {CASE_NAMES[n]}: {len(hand)} hand stretches, {sum(s.idle for s in found)} idle-stance hip stretches (not counted)",
            "",
        ]
        idle = [s for s in found if s.idle]
        if hand or idle:
            out += [
                "| kind | bodies | time | smallest gap (mm) | real contact |",
                "|---|---|---|---|---|",
            ]
            out += [_row(s, fps) for s in hand]
            out += [_row(s, fps).replace("| idle |", "| idle (not counted) |") for s in idle]
            out.append("")
    if fix.get("peak_speed_before"):
        out += [
            "## Arm peak speeds (rad/s), original and fixed",
            "",
            "| joint | original | fixed |",
            "|---|---|---|",
        ]
        out += [
            f"| {j} | {v:.2f} | {fix['peak_speed_after'][j]:.2f} |"
            for j, v in fix["peak_speed_before"].items()
        ]
        out.append("")
    out += ["## Look at the video", ""]
    review = fix.get("review", [])
    in_video = fix.get("review_video_s")
    out += [
        f"- look at the video of case 3 at {_video_s(in_video, i)}: {joint} changed {change:.2f} rad, "
        f"at {frame / float(fix['fps']):.2f} s of the dance (frame {frame})"
        for i, (joint, frame, change) in enumerate(review)
    ] or ["- no joint changed by more than 0.3 rad"]
    out.append("")
    cmp = result.get("comparisons") or {}
    for key, c in cmp.items():
        if not c.get("valid", True) or not cases["2"].get("valid", True):
            title = {
                "open": "Hand stretches: fist against open hand",
                "delay2": "Hand stretches: window delay 1 against 2",
            }[key]
            out += [
                f"## {title} (case 2, original motion)",
                "",
                "INVALID: a run of this comparison fell or had a solver warning, so it says "
                "nothing about stretches. The four-case verdict above is not affected.",
                "",
            ]
    cmp = {k: c for k, c in cmp.items() if c.get("valid", True) and cases["2"].get("valid", True)}
    if "open" in cmp:
        out += _compare(
            "Hand stretches: fist against open hand (case 2, original motion)",
            fps,
            cases["2"]["stretches"],
            cmp["open"]["stretches"],
            "fist",
            "open",
        )
    if "delay2" in cmp:
        out += _compare(
            "Hand stretches: window delay 1 against 2 (case 2, original motion)",
            fps,
            cases["2"]["stretches"],
            cmp["delay2"]["stretches"],
            "delay 1",
            "delay 2",
        )
    out += [
        "## What a PASS covers",
        "",
        PASS_COVERS,
        "",
        "## What this does not show",
        "",
        "A fixed motion is checked at playback speed 1.0 only: at half speed the arms follow the "
        "reference more closely and the paths differ by up to 15 cm. The simulation is not the "
        "robot: see README.md.",
        "",
    ]
    return "\n".join(out)


def _clearance_main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(prog="sonic_dance_check clearance", description=clearance.__doc__)
    ap.add_argument("--cmd", type=Path, default=KIT_LOGS / "badhit_test_cmd.npz")
    ap.add_argument("--state", type=Path, default=KIT_LOGS / "badhit_test_state.msgpack")
    ap.add_argument("--run", type=Path, default=RUN_DIR / "default_hand_run.npz")
    ap.add_argument("--fidelity", type=Path, default=DOCS_DIR / "fidelity.json")
    ap.add_argument("--out", type=Path, default=DOCS_DIR / "clearance.json")
    args = ap.parse_args(argv)
    model_dir = Path(os.environ["GEAR_SONIC_MODEL_DIR"])
    try:
        fid, fid_sha = _read_gate(args.fidelity, "fidelity")
        lag = _fidelity_lag(fid)
        records = {p.name: _sha256(p) for p in (args.cmd, args.state, args.run)}  # before use
        run = load_run(args.run)
        check_clearance_inputs(run, fid, model_dir)
        check_record_hashes(fid, args.cmd, args.state)
        c, wall, _ = record_span(args.cmd, fps=motion_fps(args.cmd))
        check_saved_run(run, c)
        res = clearance(
            run,
            wall,
            load_states(args.state),
            DanceRobot(DEFAULT_HAND),
            DanceRobot(DEX3),
            lag=lag,
        )
        if records != {p.name: _sha256(p) for p in (args.cmd, args.state, args.run)}:
            raise RefusedError("an evidence file changed while the clearance was computed")
    except ValueError as e:  # a refusal, or evidence that cannot calibrate
        print(f"refused: {e}", file=sys.stderr)
        return EXIT_REFUSED
    doc = {
        **res,
        "knobs": fid["knobs"],
        "hashes": fid["hashes"],
        "fidelity_sha256": fid_sha,
        "inputs": records,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(doc, indent=2) + "\n")
    print(json.dumps({k: v for k, v in doc.items() if k not in ("hashes", "kinds")}, indent=2))
    return 0


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if argv[:1] == ["clearance"]:
        return _clearance_main(argv[1:])
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--motion", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--fidelity", type=Path, default=DOCS_DIR / "fidelity.json")
    ap.add_argument("--clearance", type=Path, default=DOCS_DIR / "clearance.json")
    ap.add_argument("--margin", type=float, default=None)
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument(
        "--compare",
        action="store_true",
        help="also run case 2 with the open hand and with window delay 2",
    )
    ap.add_argument(
        "--pull-back",
        action="store_true",
        help="each fix round gives frames that are clear back to the original motion "
        "(the earlier behaviour; default: they keep the earlier rounds' change)",
    )
    args = ap.parse_args(argv)
    try:
        result = check_dance(
            args.motion,
            args.out,
            fidelity=args.fidelity,
            clearance=args.clearance,
            margin=args.margin,
            model_dir=None,  # $GEAR_SONIC_MODEL_DIR, read after the output lifecycle has started
            video=not args.no_video,
            play=play,
            compare=args.compare,
            pull_back=args.pull_back,
        )
    except RefusedError as e:
        print(f"refused: {e}", file=sys.stderr)
        return EXIT_REFUSED
    except Exception:  # verdict.json says ERROR; no final file was left
        traceback.print_exc()
        return EXIT_ERROR
    print(
        f"{result['dance']}: {result['verdict']} (margin {result['margin']:.3f} m); "
        f"report {args.out / 'report.md'}"
    )
    return EXIT_CODES[result["verdict"]]


if __name__ == "__main__":
    raise SystemExit(main())
