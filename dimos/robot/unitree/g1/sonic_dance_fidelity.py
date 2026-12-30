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

"""Fidelity gate: how well the offline default-hand simulation follows a robot-224 record.

The recorded command sequence is played on the default-hand robot. The simulated body joints are
compared with the measured ones over the play phase: the wrist poses, and the fingertips that a
Dex3 hand (open pose) would have on those arms ("virtual fingertips").
"""

from __future__ import annotations

import argparse
from collections.abc import Mapping
import json
import math
import os
from pathlib import Path
from typing import Any

import msgpack  # type: ignore[import-untyped]
import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.robot.unitree.g1.sonic_arm_reference import MOTOR_NAMES
from dimos.robot.unitree.g1.sonic_dance_sim import (
    DEFAULT_HAND,
    DEX3_OPEN,
    Commanded,
    DanceRobot,
    _sha256,
    commanded_from_sequence,
    common_knobs,
    fell,
    hand_target,
    model_hashes,
    play,
    save_run,
)
from dimos.robot.unitree.g1.sonic_motion_core import RATE

# first values, to be fixed by the user after the first numbers
FINGERTIP_PATH_RMS_M = 0.015
FIRST_FINGERTIP_MAX_M = 0.03  # the first gate limit (same-time maximum); kept as a recorded fact
PATH_WINDOW_S = 0.04  # a measured sample is compared with the simulated path this far either way
PATH_STEP_S = 0.0005  # the offsets at which the simulated path is read around a sample
PATH_OVER_M = (0.03, 0.04, 0.05)  # counted: hand-samples with a path error above these
POST_PLAY_TICKS = 50  # ticks of the `end` hold that follow the last play tick
COVERAGE_MIN = 0.95
LONGEST_GAP_MAX_S = 0.2
# measured on robot 222 (Dex3, 2026-12-17): the simulation shows up to 28.4 mm more gap than the robot
MARGIN_FLOOR_M = 0.05

MATCH_S = 0.03  # a tick has a state sample when one lies this close to its (lagged) time
LAGS_S = np.arange(-20, 21) * 0.01
_SIDES = ("left", "right")
_TIP_LINKS = ("thumb_2", "middle_1", "index_1")
_ARM = slice(15, 29)  # motor indices of both arms
_ARM_WAIST = slice(12, 29)


def load_states(path: Path) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """(t [M], body_q [M, 29]) of the robot's state records, by time; empty records are dropped."""
    rec = msgpack.unpackb(path.read_bytes(), raw=False, strict_map_key=False)
    rows = [(float(t), d["body_q"]) for t, d in rec if d is not None]
    if any(len(r[1]) != 29 for r in rows):
        raise ValueError(f"{path.name}: every body_q must have 29 values")
    t = np.array([r[0] for r in rows])
    q = np.array([r[1] for r in rows], np.float64)
    order = np.argsort(t, kind="stable")
    return t[order], q[order]


def record_span(
    cmd_npz: Path, *, fps: float
) -> tuple[Commanded, NDArray[np.float64], tuple[int, int]]:
    """The commanded ticks from the first `hold` tick to POST_PLAY_TICKS after the last `play` tick
    of a command log (the rest is the held end pose and the return): the Commanded, the wall time
    of each tick, and the played tick range (first, end exclusive)."""
    with np.load(cmd_npz, allow_pickle=False) as z:
        state = z["state"]
        rows = {k: len(z[k]) for k in ("wall", "state", "cursor", "joint_mj", "quat")}
        if len(set(rows.values())) != 1:
            raise ValueError(f"{cmd_npz.name}: the per-tick arrays differ in rows: {rows}")
        holds, plays = np.flatnonzero(state == "hold"), np.flatnonzero(state == "play")
        if len(holds) == 0 or len(plays) == 0:
            raise ValueError(
                f"{cmd_npz.name} needs hold and play ticks (hold {len(holds)}, play {len(plays)})"
            )
        first = int(holds[0])
        end = min(int(plays[-1]) + 1 + POST_PLAY_TICKS, len(state))
        s = slice(first, end)
        c = commanded_from_sequence(
            z["joint_mj"][s], z["quat"][s], state[s], z["cursor"][s], fps=fps, source=cmd_npz.name
        )
        return c, np.asarray(z["wall"][s], np.float64), (first, end)


def _checked_fps(fps: float, where: str) -> float:
    if not (math.isfinite(fps) and fps > 0):
        raise ValueError(
            f"the frame rate from {where} must be finite and > 0, got {fps}: pass --fps"
        )
    return float(fps)


def motion_fps(cmd_npz: Path) -> float:
    """The frame rate of the motion file that the command log names (its `npz` field, as the
    kit's `motion/<name>.npz`), found in the kit next to the log or in the repo's test data."""
    with np.load(cmd_npz, allow_pickle=False) as z:
        name = str(z["npz"]) if "npz" in z.files else ""
    candidates = [cmd_npz.resolve().parent.parent / name, MOTION_TEST_DATA / Path(name).name]
    for path in candidates if name else []:
        if path.is_file():
            with np.load(path) as m:
                if "fps" not in m.files:
                    raise ValueError(f"{path} has no fps: pass --fps")
                return _checked_fps(float(m["fps"]), str(path))
    raise ValueError(f"cannot find the motion named in {cmd_npz.name} ({name!r}): pass --fps")


def resolve_fps(cmd_npz: Path, fps: float | None) -> float:
    """--fps if given (the motion file is then not read), else the frame rate of the logged motion."""
    return _checked_fps(fps, "--fps") if fps is not None else motion_fps(cmd_npz)


def _fk(
    robot: DanceRobot,
    q: NDArray[np.float64],
    bodies: list[int],
    fingers: Mapping[str, NDArray[np.float64]] | None = None,
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Position [T, B, 3] and rotation [T, B, 3, 3] of the bodies in the torso frame; root fixed.
    `fingers` sets the Dex3 finger joints of a side, so the hand is held in that pose."""
    m, d = robot.m, mujoco.MjData(robot.m)
    for side, target in (fingers or {}).items():
        d.qpos[robot.finger_qadr[side]] = target
    pos = np.empty((len(q), len(bodies), 3))
    rot = np.empty((len(q), len(bodies), 3, 3))
    for t, row in enumerate(q):
        d.qpos[robot.qadr] = row
        mujoco.mj_kinematics(m, d)  # type: ignore[attr-defined]
        r_t, p_t = d.xmat[robot.torso].reshape(3, 3), d.xpos[robot.torso]
        for i, b in enumerate(bodies):
            pos[t, i] = r_t.T @ (d.xpos[b] - p_t)
            rot[t, i] = r_t.T @ d.xmat[b].reshape(3, 3)
    return pos, rot


def wrist_poses(
    robot: DanceRobot, q: NDArray[np.float64]
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """[T, 29] -> positions [T, 2, 3] and rotations [T, 2, 3, 3] of the last wrist links (left,
    right) in the torso_link frame."""
    return _fk(robot, q, [robot.body_names.index(f"{s}_wrist_yaw_link") for s in _SIDES])


def _far_end(m: mujoco.MjModel, body: int) -> NDArray[np.float64]:
    """The vertex of the body's collision meshes that is farthest from the body origin, in the body
    frame. mesh_vert is in the mesh frame: it is moved by geom_pos and geom_quat first."""
    best: NDArray[np.float64] | None = None
    for g in range(m.ngeom):
        if m.geom_bodyid[g] != body or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        if not (m.geom_contype[g] or m.geom_conaffinity[g]):
            continue
        adr, num = m.mesh_vertadr[m.geom_dataid[g]], m.mesh_vertnum[m.geom_dataid[g]]
        r = np.zeros(9)
        mujoco.mju_quat2Mat(r, m.geom_quat[g])  # type: ignore[attr-defined]
        v = m.geom_pos[g] + m.mesh_vert[adr : adr + num] @ r.reshape(3, 3).T
        far = v[np.argmax(np.linalg.norm(v, axis=1))]
        if best is None or np.linalg.norm(far) > np.linalg.norm(best):
            best = far
    if best is None:
        raise ValueError(f"body {m.body(body).name!r} has no collision mesh")
    return best


def fingertips(dex3: DanceRobot, q: NDArray[np.float64]) -> NDArray[np.float64]:
    """[T, 29] -> [T, 2, 3, 3] (side, thumb_2 / middle_1 / index_1, xyz) in the torso frame: the
    far ends of the three finger links, fingers in the open pose (the longest reach)."""
    names = [f"{s}_hand_{link}_link" for s in _SIDES for link in _TIP_LINKS]
    bodies = [dex3.body_names.index(n) for n in names]
    open_pose = {s: hand_target(DEX3_OPEN, s) for s in _SIDES}
    pos, rot = _fk(dex3, q, bodies, open_pose)
    tips = np.array([_far_end(dex3.m, b) for b in bodies])
    tip = pos + np.einsum("tbij,bj->tbi", rot, tips)
    return np.asarray(tip.reshape(len(q), 2, 3, 3), np.float64)


def _nearest(t_s: NDArray[np.float64], t: NDArray[np.float64]) -> tuple[NDArray[Any], NDArray[Any]]:
    """Index of the state sample nearest to each t, and whether it lies within MATCH_S."""
    i = np.clip(np.searchsorted(t_s, t), 1, len(t_s) - 1)
    i -= np.abs(t_s[i - 1] - t) < np.abs(t_s[i] - t)
    return i, np.abs(t_s[i] - t) <= MATCH_S


def _rot_deg(a: NDArray[np.float64], b: NDArray[np.float64]) -> NDArray[np.float64]:
    """The angle of a^T b, from atan2 so that small angles keep their precision."""
    r = np.einsum("...ji,...jk->...ik", a, b)
    sin = 0.5 * np.linalg.norm(
        np.stack(
            [r[..., 2, 1] - r[..., 1, 2], r[..., 0, 2] - r[..., 2, 0], r[..., 1, 0] - r[..., 0, 1]],
            -1,
        ),
        axis=-1,
    )
    cos = 0.5 * (np.trace(r, axis1=-2, axis2=-1) - 1)
    return np.asarray(np.degrees(np.arctan2(sin, cos)), np.float64)


def _sim_steps(
    cmd_wall: NDArray[np.float64], play_idx: NDArray[Any]
) -> tuple[NDArray[np.int_], NDArray[np.float64], float, float]:
    """The physics steps (200 Hz record rows) to read the simulated path from, their wall times,
    and the play span (first step of the first play tick, last step of the last). Step 4t + k is
    tick t + k/4; the last tick's four steps are spaced by a quarter of the last tick interval.
    The steps reach PATH_WINDOW_S beyond both ends of the play where the run has them (the hold
    before, the end hold after), plus one more step on each side so that the interpolation at the
    edge of the window has both neighbours. Where the run itself ends inside the margin, the last
    step is used for the rest of the window (np.interp repeats its end values)."""
    n = len(cmd_wall)
    if n < 2:
        raise ValueError("need at least 2 command ticks")
    if (np.diff(cmd_wall) < 0).any():
        raise ValueError("the command clock goes backwards")
    ticks = np.append(cmd_wall, cmd_wall[-1] + (cmd_wall[-1] - cmd_wall[-2]))
    t_all = np.interp(np.arange(4 * n) / 4.0, np.arange(n + 1), ticks)
    start, end = t_all[4 * int(play_idx[0])], t_all[4 * int(play_idx[-1]) + 3]
    inside = np.flatnonzero((t_all >= start - PATH_WINDOW_S) & (t_all <= end + PATH_WINDOW_S))
    keep = np.arange(max(int(inside[0]) - 1, 0), min(int(inside[-1]) + 1, 4 * n - 1) + 1)
    return keep, t_all[keep], float(start), float(end)


def _path_error(
    run: Mapping[str, NDArray[Any]],
    cmd_wall: NDArray[np.float64],
    play_idx: NDArray[Any],
    robot: DanceRobot,
    dex3: DanceRobot,
    t_s: NDArray[np.float64],
    q_s: NDArray[np.float64],
    lag: float,
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """For each measured sample in the play span: the smallest, over the simulated 200 Hz fingertip
    path within PATH_WINDOW_S of the sample's time, of the worst-fingertip distance. Returns
    [M, 2] (left, right) and the sample times on the simulated clock."""
    steps, t200, start, end = _sim_steps(cmd_wall, play_idx)
    origin = start  # epoch stamps (1.7e9 s) lose precision in sums: work from the origin
    t200 = t200 - origin
    tip200 = fingertips(dex3, run["qpos200"][steps][:, robot.qadr]).reshape(len(steps), 18)
    tau = t_s - lag - origin  # the measured sample at t_s belongs to the simulation at t_s - lag
    inside = (tau >= 0) & (tau <= end - origin)
    if not inside.any():
        raise ValueError("no state sample inside the play span")
    tau = tau[inside]
    meas = fingertips(dex3, q_s[inside]).reshape(-1, 2, 3, 3)
    best = np.full((len(tau), 2), np.inf)
    # explicit offsets, both ends included, from each sample's own time: the window is exact
    n_off = 2 * round(PATH_WINDOW_S / PATH_STEP_S) + 1
    for off in np.linspace(-PATH_WINDOW_S, PATH_WINDOW_S, n_off):
        near = np.stack([np.interp(tau + off, t200, tip200[:, k]) for k in range(18)], 1)
        dist = np.linalg.norm(near.reshape(-1, 2, 3, 3) - meas, axis=3).max(axis=2)
        best = np.minimum(best, dist)
    return best, tau + origin


def fidelity(
    run: Mapping[str, NDArray[Any]],
    cmd_wall: NDArray[np.float64],
    states: tuple[NDArray[np.float64], NDArray[np.float64]],
    robot: DanceRobot,
    dex3: DanceRobot,
) -> dict[str, Any]:
    """Simulation (`run` of the commanded ticks, wall time `cmd_wall`) against measured `states`,
    over the play phase. Measured samples are matched by nearest time, never interpolated."""
    if len(states[0]) < 2:
        raise ValueError("no state samples (need at least 2)")
    if len(states[0]) != len(states[1]):
        raise ValueError(
            f"state times and joints differ in rows: {len(states[0])} and {len(states[1])}"
        )
    if np.ndim(states[1]) != 2 or np.shape(states[1])[1] != 29:
        raise ValueError(f"state joints must have 29 columns, got shape {np.shape(states[1])}")
    order = np.argsort(states[0], kind="stable")
    t_s, q_s = states[0][order], states[1][order]
    n = len(cmd_wall)
    for name in ("phase", "q", "cursor"):
        if len(run[name]) < n:
            raise ValueError(f"run[{name!r}] has {len(run[name])} rows, shorter than {n} ticks")
    if len(run["qpos200"]) < 4 * n:
        raise ValueError(
            f"the 200 Hz record has {len(run['qpos200'])} rows, shorter than 4 x {n} ticks"
        )
    play_idx = np.flatnonzero(run["phase"][:n] == "play")
    if len(play_idx) == 0:
        raise ValueError("the run has no play ticks")
    if (run["phase"] == "play").sum() != len(play_idx):
        raise ValueError(f"the run has play ticks beyond the {n} command wall times")
    steps = _sim_steps(cmd_wall, play_idx)[0] if np.isfinite(cmd_wall).all() else slice(0)
    for name, x in (
        ("state times", t_s),
        ("state joints", q_s),
        ("command wall times", cmd_wall),
        ("simulated joints", run["q"][play_idx]),
        ("cursor of the play ticks", run["cursor"][play_idx]),
        ("simulated 200 Hz record", run["qpos200"][steps]),
    ):
        if not np.isfinite(x).all():
            raise ValueError(f"{name} must be finite")
    wall, q_sim, cursor = cmd_wall[play_idx], run["q"][play_idx], run["cursor"][play_idx]

    def arm_rms(lag: float) -> float:
        i, ok = _nearest(t_s, wall + lag)
        if not ok.any():
            return float("inf")  # a lag that matches nothing is never the best
        return float(np.sqrt(np.mean((q_sim[ok][:, _ARM] - q_s[i[ok]][:, _ARM]) ** 2)))

    # ties (e.g. still arms) go to the smallest |lag|
    lag = float(min(LAGS_S, key=lambda x: (round(arm_rms(float(x)), 12), abs(x))))
    if not np.isfinite(arm_rms(lag)):
        raise ValueError(
            f"no valid alignment: no state sample within {MATCH_S} s of a tick at any lag"
        )
    i, ok = _nearest(t_s, wall + lag)
    coverage = float(ok.mean())
    inside = t_s[(t_s >= wall[0] + lag) & (t_s <= wall[-1] + lag)]
    longest_gap = float(np.diff(np.concatenate([[wall[0] + lag], inside, [wall[-1] + lag]])).max())

    q_a, q_b, time_s = q_sim[ok], q_s[i[ok]], cursor[ok] / RATE
    diff = q_a[:, _ARM_WAIST] - q_b[:, _ARM_WAIST]
    p_a, r_a = wrist_poses(robot, q_a)
    p_b, r_b = wrist_poses(robot, q_b)
    wrist_pos = np.linalg.norm(p_a - p_b, axis=2)  # [T, 2]
    wrist_rot = _rot_deg(r_a, r_b)
    tip_err = np.linalg.norm(fingertips(dex3, q_a) - fingertips(dex3, q_b), axis=3)  # [T, 2, 3]
    hand_to_hand = np.linalg.norm((p_a[:, 0] - p_a[:, 1]) - (p_b[:, 0] - p_b[:, 1]), axis=1)

    def per_side(f: Any, x: NDArray[np.float64]) -> dict[str, float]:
        return {s: float(f(x[:, k])) for k, s in enumerate(_SIDES)}

    def rms(x: NDArray[np.float64]) -> float:
        return float(np.sqrt(np.mean(x**2)))

    tip_worst = tip_err.max(axis=2)  # [T, 2]
    path, path_t = _path_error(run, cmd_wall, play_idx, robot, dex3, t_s, q_s, lag)
    path_s = np.interp(path_t, wall, cursor) / RATE
    path_rms = {s: rms(path[:, k]) for k, s in enumerate(_SIDES)}
    warnings = int(run["warnings"])
    did_fall = fell(run)
    out: dict[str, Any] = {
        "lag_s": lag,
        "coverage": coverage,
        "longest_gap_s": longest_gap,
        "wrist_pos_max_m": per_side(np.max, wrist_pos),
        "wrist_pos_rms_m": per_side(rms, wrist_pos),
        "wrist_rot_max_deg": per_side(np.max, wrist_rot),
        "wrist_rot_rms_deg": per_side(rms, wrist_rot),
        "fingertip_max_m": per_side(np.max, tip_worst),
        "fingertip_rms_m": {s: rms(tip_err[:, k]) for k, s in enumerate(_SIDES)},
        "fingertip_max_at_s": {
            s: float(time_s[np.argmax(tip_worst[:, k])]) for k, s in enumerate(_SIDES)
        },
        "fingertip_path_max_m": per_side(np.max, path),
        "fingertip_path_p99_m": per_side(lambda x: np.percentile(x, 99), path),
        "fingertip_path_rms_m": path_rms,
        "fingertip_path_max_at_s": {
            s: float(path_s[np.argmax(path[:, k])]) for k, s in enumerate(_SIDES)
        },
        "fingertip_path_over_m": {f"{lim:.2f}": int((path > lim).sum()) for lim in PATH_OVER_M},
        "fingertip_path_samples": int(path.size),
        "hand_to_hand_max_m": float(hand_to_hand.max()),
        "warnings": warnings,
        "joint_rms_rad": {MOTOR_NAMES[12 + k]: rms(diff[:, k]) for k in range(diff.shape[1])},
        "joint_max_rad": {
            MOTOR_NAMES[12 + k]: float(np.abs(diff[:, k]).max()) for k in range(diff.shape[1])
        },
        "fell": did_fall,
    }
    out["passed"] = bool(
        coverage >= COVERAGE_MIN
        and longest_gap <= LONGEST_GAP_MAX_S
        and all(np.isfinite(v) and v <= FINGERTIP_PATH_RMS_M for v in path_rms.values())
        and not did_fall
        and warnings == 0
    )
    out["first_limit_failed"] = bool(max(out["fingertip_max_m"].values()) > FIRST_FINGERTIP_MAX_M)
    out["accepted"] = None  # the user's acceptance is written by hand
    return out


def min_margin(fid: Mapping[str, Any]) -> float:
    """The contact margin (m) the simulation's fidelity asks for."""
    if not all(math.isfinite(v) for v in fid["fingertip_path_p99_m"].values()):
        raise ValueError("fingertip_path_p99_m must be finite")
    return float(max(MARGIN_FLOOR_M, max(fid["fingertip_path_p99_m"].values()) + 0.01))


MOTION_TEST_DATA = Path(__file__).parent / "test_data/motion_player"
KIT_LOGS = Path("/mnt/data/jihun/g1-dance-kit/logs-224")
RUN_DIR = Path("/mnt/data/jihun/g1-dex3-dance-check/fidelity")
DOCS_DIR = Path(__file__).resolve().parents[4] / "docs/artifacts/g1_dex3_dance_check_20261216"
_UNSEEN = "the tracking error of a Dex3 robot (its hands add mass and finger contacts)"


def _markdown(fid: Mapping[str, Any], info: Mapping[str, Any]) -> str:
    def row(name: str, key: str, unit: str, scale: float = 1.0) -> str:
        v = fid[key]
        return f"| {name} | {v['left'] * scale:.2f} | {v['right'] * scale:.2f} | {unit} |"

    def at(name: str, key: str) -> str:
        v = fid[key]
        return f"| {name} | {v['left']:.2f} | {v['right']:.2f} | s of the motion |"

    same = [
        row("fingertip max", "fingertip_max_m", "mm", 1000),
        row("fingertip rms", "fingertip_rms_m", "mm", 1000),
        at("fingertip max at", "fingertip_max_at_s"),
        row("wrist position max", "wrist_pos_max_m", "mm", 1000),
        row("wrist position rms", "wrist_pos_rms_m", "mm", 1000),
        row("wrist rotation max", "wrist_rot_max_deg", "deg"),
        row("wrist rotation rms", "wrist_rot_rms_deg", "deg"),
    ]
    path = [
        row("path error rms", "fingertip_path_rms_m", "mm", 1000),
        row("path error p99", "fingertip_path_p99_m", "mm", 1000),
        row("path error max", "fingertip_path_max_m", "mm", 1000),
        at("path error max at", "fingertip_path_max_at_s"),
    ]
    over = fid["fingertip_path_over_m"]
    counts = "\n".join(
        f"| above {float(k) * 100:.0f} cm | {n} of {fid['fingertip_path_samples']} |"
        for k, n in over.items()
    )
    joints = "\n".join(
        f"| {k} | {v:.4f} | {fid['joint_max_rad'][k]:.4f} |"
        for k, v in fid["joint_rms_rad"].items()
    )
    first = fid["fingertip_max_m"]
    measured = f"left {first['left'] * 1000:.1f} mm, right {first['right'] * 1000:.1f} mm"
    limit = f"same-time fingertip maximum <= {FIRST_FINGERTIP_MAX_M * 1000:.0f} mm"
    changed = (
        "The gate is the path error (set by the controller on 2026-12-16). Reason: the same-time "
        "maximum mixes time alignment into a distance, and contact depends on the path. The user "
        f"has not accepted the limits yet (`accepted` = {fid['accepted']})."
    )
    if fid["first_limit_failed"]:
        opening = f"**The first limit FAILED.** It was: {limit}. Measured: {measured}.\n{changed}"
    else:
        opening = f"The first limit held. It was: {limit}. Measured: {measured}.\n{changed}"
    return f"""# Fidelity gate: simulation against the robot-224 record

{opening}

Gate on the path error: **{"passed" if fid["passed"] else "FAILED"}**. Limits: fingertip path rms at
most {FINGERTIP_PATH_RMS_M * 1000:.0f} mm per hand, coverage at least {COVERAGE_MIN}, longest gap at most
{LONGEST_GAP_MAX_S} s, no fall, no MuJoCo warning. `min_margin` = {min_margin(fid):.3f} m
(path p99 plus 10 mm, at least {MARGIN_FLOOR_M * 1000:.0f} mm). The margin of a run is checked against the floor that its clearance.json gives.

The command log `{info["cmd"]}` was played on the default-hand robot, ticks {info["first_tick"]} to
{info["end_tick"] - 1} ({info["n_ticks"]} ticks: hold, play, and {POST_PLAY_TICKS} ticks of the end hold).
The comparison covers the play phase only. Virtual fingertips: the far ends of `thumb_2`,
`middle_1`, `index_1` of a Dex3 hand in the open pose, on the simulated and on the measured arm joints.

## Same-time numbers

| measure | left | right | unit |
|---|---|---|---|
{chr(10).join(same)}

## Path error

Each measured sample (50 Hz) against the simulated 200 Hz fingertip path within {PATH_WINDOW_S * 1000:.0f} ms
of its time: the smallest worst-fingertip distance.

| measure | left | right | unit |
|---|---|---|---|
{chr(10).join(path)}

| pooled hand-samples | count |
|---|---|
{counts}

| measure | value |
|---|---|
| hand to hand max | {fid["hand_to_hand_max_m"] * 1000:.2f} mm |
| lag | {fid["lag_s"]:.2f} s |
| coverage | {fid["coverage"]:.4f} |
| longest gap | {fid["longest_gap_s"]:.4f} s |
| fell | {fid["fell"]} |
| MuJoCo warnings | {fid["warnings"]} |

## Arm and waist joints (simulation minus measurement)

| joint | rms (rad) | max (rad) |
|---|---|---|
{joints}

## What this gate does not show

It does not show {_UNSEEN}: the simulation here has the default (rubber) hand, like the
robot that made the record.
"""


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cmd", type=Path, default=KIT_LOGS / "badhit_test_cmd.npz")
    ap.add_argument("--state", type=Path, default=KIT_LOGS / "badhit_test_state.msgpack")
    ap.add_argument(
        "--fps", type=float, default=None, help="frame rate of the motion file (default: read it)"
    )
    ap.add_argument("--run-dir", type=Path, default=RUN_DIR)
    ap.add_argument("--docs-dir", type=Path, default=DOCS_DIR)
    args = ap.parse_args(argv)
    model_dir = Path(os.environ["GEAR_SONIC_MODEL_DIR"])

    fps = resolve_fps(args.cmd, args.fps)
    c, wall, (first, end) = record_span(args.cmd, fps=fps)
    run = play(DEFAULT_HAND, c, model_dir=model_dir)
    args.run_dir.mkdir(parents=True, exist_ok=True)
    save_run(args.run_dir / "default_hand_run.npz", run)
    fid = fidelity(
        run, wall, load_states(args.state), DanceRobot(DEFAULT_HAND), DanceRobot(DEX3_OPEN)
    )
    info = {
        "cmd": args.cmd.name,
        "first_tick": first,
        "end_tick": end,
        "n_ticks": end - first,
        "fps": fps,
    }
    doc = {
        **fid,
        "min_margin_m": min_margin(fid),
        "played": info,
        "limits": {
            "fingertip_path_rms_m": FINGERTIP_PATH_RMS_M,
            "path_window_s": PATH_WINDOW_S,
            "first_fingertip_max_m": FIRST_FINGERTIP_MAX_M,
            "coverage_min": COVERAGE_MIN,
            "longest_gap_max_s": LONGEST_GAP_MAX_S,
            "margin_floor_m": MARGIN_FLOOR_M,
        },
        "profile": json.loads(str(run["profile"])),
        "knobs": common_knobs(DEFAULT_HAND),
        "hashes": model_hashes(model_dir),
        "inputs": {p.name: _sha256(p) for p in (args.cmd, args.state)},
    }
    args.docs_dir.mkdir(parents=True, exist_ok=True)
    (args.docs_dir / "fidelity.json").write_text(json.dumps(doc, indent=2) + "\n")
    (args.docs_dir / "fidelity.md").write_text(_markdown(fid, info))
    print(json.dumps({k: doc[k] for k in doc if k not in ("hashes", "joint_max_rad")}, indent=2))
    return 0 if fid["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
