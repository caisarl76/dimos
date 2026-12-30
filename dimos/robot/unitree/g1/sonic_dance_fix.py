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

"""Fix of a dance motion: the smallest arm-joint change that keeps the hand clear of the margin.

For every source frame in or near a hand stretch the change is the smallest correction (least
squares on the accumulated correction, clearances as one-sided linear constraints) that puts every
simulated pose of the frame `margin` away from what it came close to. The change blends to zero with
a smoothstep ramp, and the result is checked against the joint range, the change size and speed, and
the distances at every physics step (the same measurement as `gaps`), with the change interpolated
the way the motion player does it: source frames to 50 Hz rows, then between rows at the fractional
cursor. Only arm columns of `q` ever change.

With `origin` (the unfixed motion) the size and speed limits and the pull-back cost are measured
against the origin instead of the file the run played, so that closed-loop rounds do not add up
past the limits. Two options are for those rounds. `pull_back=False`: the smallest change is the
smallest change of this round (against the file the run played), so a frame that is clear in the
run keeps what the earlier rounds gave it; the limits stay measured against the origin.
`accept_margin`: an interval whose best candidate keeps every limit and is at least that far away
is taken although it does not reach the margin it was solved for.
"""

from __future__ import annotations

from collections.abc import Mapping
import dataclasses
import hashlib
import json
import math
from pathlib import Path
import tempfile
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray
from scipy.optimize import lsq_linear, minimize, nnls

from dimos.robot.unitree.g1.sonic_arm_reference import MOTOR_NAMES
from dimos.robot.unitree.g1.sonic_dance_contacts import (
    DIST_MAX,
    HAND_KINDS,
    KINDS,
    Stretch,
    _step_cursor,
    _step_labels,
    gaps,
    nearest_frame,
)
from dimos.robot.unitree.g1.sonic_dance_sim import DanceRobot
from dimos.robot.unitree.g1.sonic_motion_core import load_motion

BLEND_S = 0.3
CHANGE_VEL_CAP = 2.0  # rad/s
MAX_CHANGE = 0.6  # rad
REVIEW_CHANGE = 0.3  # rad
STEP_MAX = 0.05  # rad per iteration
ITERS = 30
CARRY = 0.8  # the next frame starts from this share of the previous frame's change
SLACK = 0.002  # m; the solve aims this far past the margin
GUARD = 0.01  # m; poses this close above the aim still constrain the solve
REFINE = (
    6  # rounds of: measure every step the change touches, solve again the frames that are close
)
TOL = 3e-4  # rad; an iteration that moves less than this is done
HOLD_GUARD = 0.04  # m; hold/settle poses this close to the margin are solved with frame 0
HOLD_POSES = 3  # the closest steps of each of the hold and the settle phase

ARM_MOTORS = slice(15, 29)  # motor order; columns 22-35 of q [N, 36]
ARM_COLS = slice(22, 36)
ARM_NAMES = MOTOR_NAMES[ARM_MOTORS]
_N_KINDS = len(HAND_KINDS)
_HAND_COLS = [KINDS.index(k) for k in HAND_KINDS]


@dataclasses.dataclass(frozen=True)
class FixResult:
    q: NDArray[np.float64]  # [N, 36], arm columns in the source's dtype (stored as float64)
    changed_frames: int  # frames whose arm differs from the origin
    max_change_rad: float  # against the origin
    max_change_joint: str
    review: list[tuple[str, int, float]]  # (joint, frame, change) of joints above REVIEW_CHANGE
    peak_speed_before: dict[str, float]  # arm joints of the origin, rad/s
    peak_speed_after: dict[str, float]
    not_fixed: list[tuple[Stretch, str]]
    touches_start_or_end: bool  # the result differs from the origin at frame 0 or the last frame
    intervals: list[tuple[int, int]]  # the joined intervals (first, last source frame), all of them
    source_range: list[
        tuple[str, int, float]
    ]  # (joint, frame, value) of origin frames out of range
    # (first, last source frame, smallest hand distance m) of the intervals taken below the margin;
    # the distance is the smaller of that with the interval's own change and that with all changes
    below_aim: list[tuple[int, int, float]] = dataclasses.field(default_factory=list)


def write_fixed(src: Path, dst: Path, q: NDArray[Any], note: dict[str, Any]) -> None:
    """The motion file `src` with the arm columns 22-35 of `q` in place of its own; `meta`, if it
    has one, gets `note` (and the sha256 of `src`) under "fix". ValueError if the shape differs or
    any other column of `q` differs from the source in a single byte."""
    with np.load(src, allow_pickle=False) as z:
        arrays = {k: z[k] for k in z.files}
    old = arrays["q"]
    new = np.asarray(q)
    if new.shape != old.shape:
        raise ValueError(f"q has shape {new.shape}, the source has {old.shape}")
    new = new.astype(old.dtype)
    if new[:, :22].tobytes() != old[:, :22].tobytes():
        raise ValueError("q differs from the source outside the arm columns 22-35")
    out = old.copy()
    out[:, ARM_COLS] = new[:, ARM_COLS]
    arrays["q"] = out
    if "meta" in arrays:
        meta = json.loads(str(arrays["meta"]))
        meta["fix"] = {"source_sha256": hashlib.sha256(src.read_bytes()).hexdigest(), **note}
        arrays["meta"] = np.array(json.dumps(meta))
    np.savez(dst, **arrays)


class _Measure:
    """The distances of the hand kinds: `gaps` of the contacts module, cut to HAND_KINDS, so that
    "clear" here is "clear" in the contact check (one measurement, no second pair selection)."""

    def __init__(self, robot: DanceRobot) -> None:
        self.robot = robot

    def __call__(
        self, qpos: NDArray[Any]
    ) -> tuple[NDArray[np.float64], NDArray[np.int_], NDArray[np.float64]]:
        """dist [P, K], bodies [P, K, 2] (-1 when farther than DIST_MAX), points [P, K, 6]."""
        g = gaps(self.robot, qpos)
        return g.dist[:, _HAND_COLS], g.bodies[:, _HAND_COLS], g.points[:, _HAND_COLS]


class _Interp:
    """The support of the player's two-stage interpolation: the player resamples the source joints
    to 50 Hz rows (`load_motion`), then interpolates between two rows at the fractional cursor. A
    probe motion whose joint is the frame number gives, through the player's own `load_motion`, the
    source position of every row; a cursor then reaches at most four source frames."""

    def __init__(self, n_frames: int, fps: float) -> None:
        self.n_frames = n_frames
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "probe.npz"
            q = np.zeros((n_frames, 36), np.float32)
            q[:, 3] = 1.0  # a unit quaternion
            q[:, 7] = np.arange(n_frames)
            np.savez(path, q=q, fps=np.array(fps))
            x = load_motion(path).joints[:, 0]
        self.i0 = np.minimum(np.floor(x + 1e-9).astype(int), n_frames - 1)
        self.a = np.clip(x - self.i0, 0.0, 1.0)

    def support(self, cursor: NDArray[Any]) -> tuple[NDArray[np.int_], NDArray[np.float64]]:
        """(frames [S, 4], weights [S, 4]) of each 50 Hz row cursor."""
        n50 = len(self.i0)
        c = np.clip(np.asarray(cursor, np.float64), 0.0, n50 - 1.0)
        k0 = np.floor(c).astype(int)
        k1 = np.minimum(k0 + 1, n50 - 1)
        w = c - k0
        top = self.n_frames - 1
        idx = np.stack(
            [
                self.i0[k0],
                np.minimum(self.i0[k0] + 1, top),
                self.i0[k1],
                np.minimum(self.i0[k1] + 1, top),
            ],
            axis=1,
        )
        wt = np.stack(
            [
                (1 - w) * (1 - self.a[k0]),
                (1 - w) * self.a[k0],
                w * (1 - self.a[k1]),
                w * self.a[k1],
            ],
            axis=1,
        )
        return idx, wt


@dataclasses.dataclass
class _Group:
    """A joined interval of source frames and what it fixes."""

    first: int
    last: int
    blend: int  # frames of the ramp on each side
    stretches: list[Stretch]
    hold: list[tuple[int, int]]  # step ranges of hold/settle stretches, fixed by the frame-0 change
    extra: list[int]  # the step of each of them with the smallest gap (an extra pose for frame 0)
    dq: NDArray[np.float64] | None = None  # [last - first + 1, 14], against the file the run played
    unresolved: bool = False
    at_range: bool = False  # a joint stopped at its range
    at_max: bool = False  # a joint stopped at MAX_CHANGE from the origin
    best_gap: float = math.inf  # the smallest hand distance of the best candidate, m
    reached: float = math.inf  # the smallest hand distance `failure` measured, m
    chq: NDArray[np.float64] | None = None  # the stored change that was evaluated, [N, 14]

    def key(self) -> tuple[int, int, tuple[int, ...]]:
        return (self.first, self.last, tuple(self.extra))


def _smoothstep(x: NDArray[np.float64]) -> NDArray[np.float64]:
    return np.asarray(x * x * (3 - 2 * x))


def _min_norm(a: NDArray[np.float64], c: NDArray[np.float64]) -> NDArray[np.float64]:
    """The y of smallest norm with a @ y >= c (damped), through the dual: a non-negative least
    squares problem."""
    g = a @ a.T + 1e-4 * np.eye(len(c))
    r = np.linalg.cholesky(g).T  # g = r.T @ r
    lam, _ = nnls(r, np.linalg.solve(r.T, c), maxiter=50 * len(c))
    return np.asarray(a.T @ lam)


def _min_norm_box(
    a: NDArray[np.float64], c: NDArray[np.float64], lo: NDArray[np.float64], hi: NDArray[np.float64]
) -> NDArray[np.float64]:
    """The y of smallest norm with a @ y >= c and lo <= y <= hi. The free solution (no box) is used
    when it fits the box; else a quadratic program over the box (SLSQP) that can both hold and
    release bounds. If the box leaves no solution, the bounded least-squares fit of a @ y = c over
    the coordinates that may move (lo < hi; the others stay at their one value). A solver that
    gives up is passed over, never raised: the caller measures whatever comes back."""
    try:
        y = _min_norm(a, c)
        fits = bool((y >= lo).all() and (y <= hi).all())
    except (RuntimeError, np.linalg.LinAlgError):  # nnls ran out of iterations; no factorisation
        y, fits = np.zeros(len(lo)), False
    if fits:
        return y
    res = minimize(
        lambda v: 0.5 * float(v @ v),
        np.clip(y, lo, hi),
        jac=lambda v: v,
        bounds=list(zip(lo, hi, strict=True)),
        constraints=[{"type": "ineq", "fun": lambda v: a @ v - c, "jac": lambda v: a}],
        method="SLSQP",
        options={"ftol": 1e-12, "maxiter": 200},
    )
    if res.success and (a @ res.x - c).min() >= -1e-7:
        return np.asarray(np.clip(res.x, lo, hi))
    free = hi > lo  # lsq_linear refuses equal bounds
    out = lo.copy()
    n = int(free.sum())
    if n:
        fit = lsq_linear(
            np.vstack([a[:, free], 1e-3 * np.eye(n)]),
            np.concatenate([c - a[:, ~free] @ lo[~free], np.zeros(n)]),
            bounds=(lo[free], hi[free]),
        )
        out[free] = fit.x
    return out


def _require_finite(what: str, q: NDArray[Any], fps: float) -> None:
    """A NaN makes every comparison against a limit false, so a file with one would pass them all."""
    if not (math.isfinite(fps) and fps > 0):
        raise ValueError(f"the {what} fps must be finite and > 0, got {fps}")
    if not np.isfinite(q).all():
        raise ValueError(f"the {what} q must be finite")


class _Fixer:
    def __init__(
        self,
        src: Path,
        run: Mapping[str, NDArray[Any]],
        robot: DanceRobot,
        margin: float,
        origin: Path | None = None,
        accept: float | None = None,
        pull_back: bool = True,
    ) -> None:
        with np.load(src, allow_pickle=False) as z:
            stored = z["q"]
            self.fps = float(z["fps"])
        _require_finite("source", stored, self.fps)
        self.dtype = stored.dtype
        self.q = np.asarray(stored, np.float64)
        if origin is None:
            self.q_origin = self.q
        else:
            with np.load(origin, allow_pickle=False) as z:
                o, o_fps = z["q"], float(z["fps"])
            _require_finite("origin", o, o_fps)
            if o.shape != stored.shape or o.dtype != stored.dtype:
                raise ValueError(
                    f"origin q {o.shape} {o.dtype} differs from {stored.shape} {stored.dtype}"
                )
            if o_fps != self.fps:  # load_motion's row count depends on the exact value
                raise ValueError(f"origin has {o_fps} fps, the source has {self.fps}")
            if o[:, :22].tobytes() != stored[:, :22].tobytes():
                raise ValueError("origin differs from the source outside the arm columns 22-35")
            self.q_origin = np.asarray(o, np.float64)
        self.prior = self.q[:, ARM_COLS] - self.q_origin[:, ARM_COLS]  # the source's change so far
        if not math.isclose(self.fps, float(run["fps"])):
            raise ValueError(f"the run played {float(run['fps'])} fps, the source has {self.fps}")
        self.robot, self.margin = robot, margin
        self.aim = margin + SLACK
        # the solve aims at the margin; a stored change is taken from `accept` on
        self.accept = margin if accept is None else accept
        self.pull_back = pull_back
        self.qpos200 = np.asarray(run["qpos200"])
        n = len(self.qpos200)
        self.n_frames = len(self.q)
        self.label = _step_labels(run, n)
        self.row = _step_cursor(run["cursor"], n)  # the 50 Hz motion row of each step
        self.sf = self.row * self.fps / 50  # the (nearest) source frame of each step
        play = self.label == "play"
        self.frame_of = np.full(n, -1)
        self.frame_of[play] = np.clip(nearest_frame(self.sf[play]), 0, self.n_frames - 1)
        self.steps_of: dict[int, NDArray[np.int_]] = {}
        for f in np.unique(self.frame_of[play]):
            self.steps_of[int(f)] = np.flatnonzero(self.frame_of == f)
        self._sup: tuple[NDArray[np.int_], NDArray[np.float64]] | None = None
        self.measure = _Measure(robot)
        self.mingap = np.full(n, np.nan)  # smallest hand distance of a step, filled when needed
        self.qadr = robot.qadr[ARM_MOTORS]
        self.vadr = robot.vadr[ARM_MOTORS]
        jid = robot.m.dof_jntid[self.vadr]
        self.jr = np.where(
            robot.m.jnt_limited[jid][:, None].astype(bool),
            robot.m.jnt_range[jid],
            np.array([-np.inf, np.inf]),
        )
        # bounds that stay inside the range after rounding to the source's dtype
        lo, hi = self.jr[:, 0], self.jr[:, 1]
        lo_q, hi_q = lo.astype(self.dtype), hi.astype(self.dtype)
        up, down = np.array(np.inf, self.dtype), np.array(-np.inf, self.dtype)
        self.jr_q = np.stack(
            [
                np.where(lo_q.astype(np.float64) < lo, np.nextafter(lo_q, up), lo_q),
                np.where(hi_q.astype(np.float64) > hi, np.nextafter(hi_q, down), hi_q),
            ],
            axis=1,
        ).astype(np.float64)
        self.jac_data = mujoco.MjData(robot.m)
        self.nb = math.ceil(BLEND_S * self.fps)

    def support(self) -> tuple[NDArray[np.int_], NDArray[np.float64]]:
        """(frames [S, 4], weights [S, 4]) of every physics step: the player's two-stage
        interpolation in play, the first frame in hold and settle, no weight elsewhere. Built on
        first use."""
        if self._sup is None:
            n = len(self.qpos200)
            idx = np.zeros((n, 4), int)
            wt = np.zeros((n, 4))
            play = self.label == "play"
            if play.any():
                idx[play], wt[play] = _Interp(self.n_frames, self.fps).support(self.row[play])
            held = np.isin(self.label, ("hold", "settle"))
            wt[held, 0] = 1.0  # at frame 0
            self._sup = (idx, wt)
        return self._sup

    def apply(self, steps: NDArray[np.int_], ch: NDArray[np.float64]) -> NDArray[np.float64]:
        """[S, 14]: the per-frame change `ch` [N, 14] as the player gives it at the steps."""
        idx, wt = self.support()
        return np.asarray((wt[steps][:, :, None] * ch[idx[steps]]).sum(axis=1))

    def dense(self, steps: NDArray[np.int_], c0: int, c1: int) -> NDArray[np.float64]:
        """[S, c1 - c0 + 1]: the weight of the frames c0..c1 at the steps."""
        idx, wt = self.support()
        ix, w = idx[steps], wt[steps]
        out = np.zeros((len(steps), c1 - c0 + 1))
        for j in range(4):
            m = (ix[:, j] >= c0) & (ix[:, j] <= c1) & (w[:, j] > 0)
            np.add.at(out, (np.flatnonzero(m), ix[m, j] - c0), w[m, j])
        return out

    def touched(self, ch: NDArray[np.float64]) -> NDArray[np.int_]:
        """The physics steps whose interpolation reaches a frame where `ch` is not zero."""
        idx, wt = self.support()
        changed = np.abs(ch).max(axis=1) > 0
        return np.flatnonzero(((wt > 0) & changed[idx]).any(axis=1))

    def check_steps(self, g: _Group, ch: NDArray[np.float64]) -> NDArray[np.int_]:
        """The steps to measure for the change `ch` of the group: every step it touches, and
        every step of the stretches the group has to clear (whatever the change does)."""
        own = [np.arange(s.step0, s.step1 + 1) for s in g.stretches]
        return np.unique(np.concatenate([self.touched(ch), *own]).astype(int))

    def _fill(self, steps: NDArray[np.int_]) -> None:
        todo = steps[np.isnan(self.mingap[steps])]
        if len(todo):
            self.mingap[todo] = self.measure(self.qpos200[todo])[0].min(axis=1)

    def _rows(
        self,
        q: NDArray[np.float64],
        dist: NDArray[np.float64],
        bodies: NDArray[np.int_],
        points: NDArray[np.float64],
        weight: NDArray[np.float64],
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """One row per pose and kind within GUARD of the aim: a [14] (the distance's slope against
        the frame's change, weighted) and the distance."""
        m, d = self.robot.m, self.jac_data
        a_rows, g_rows = [], []
        jh, jo = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        for p in range(len(q)):
            todo = [
                k for k in range(_N_KINDS) if bodies[p, k, 0] >= 0 and dist[p, k] < self.aim + GUARD
            ]
            if not todo:
                continue
            d.qpos[:] = q[p]
            mujoco.mj_kinematics(m, d)  # type: ignore[attr-defined]
            mujoco.mj_comPos(m, d)  # type: ignore[attr-defined]
            for k in todo:
                body_h, body_o = bodies[p, k]
                p_h, p_o = points[p, k, :3], points[p, k, 3:]
                n = p_h - p_o
                if np.linalg.norm(n) < 1e-9:  # touching points: use the body centres
                    n = d.xpos[body_h] - d.xpos[body_o]
                if np.linalg.norm(n) < 1e-9:
                    continue
                n = n / np.linalg.norm(n) * (-1.0 if dist[p, k] < 0 else 1.0)
                mujoco.mj_jac(m, d, jh, None, p_h, body_h)  # type: ignore[attr-defined]
                mujoco.mj_jac(m, d, jo, None, p_o, body_o)  # type: ignore[attr-defined]
                a_rows.append(weight[p] * (n @ (jh - jo)[:, self.vadr]))
                g_rows.append(dist[p, k])
        return np.array(a_rows).reshape(-1, 14), np.array(g_rows)

    def _bounds(
        self, base: NDArray[np.float64], prior: NDArray[np.float64]
    ) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.bool_], NDArray[np.bool_]]:
        """(lo, hi, lo_is_max, hi_is_max) of dq at a frame: inside the joint range (after rounding)
        and inside MAX_CHANGE of the origin. A source that is already outside is never forced in."""
        lo_r, hi_r = self.jr_q[:, 0] - base, self.jr_q[:, 1] - base
        cap = MAX_CHANGE - 1e-6  # float32 rounding of the stored joints stays inside the limit
        lo_m, hi_m = -cap - prior, cap - prior
        lo = np.minimum(np.maximum(lo_r, lo_m), 0.0)
        hi = np.maximum(np.minimum(hi_r, hi_m), 0.0)
        return lo, hi, lo_m > lo_r, hi_m < hi_r

    def _solve_frame(
        self,
        poses: NDArray[np.float64],
        base: NDArray[np.float64],
        prior: NDArray[np.float64],
        start: NDArray[np.float64],
        offset: NDArray[np.float64],
        weight: NDArray[np.float64],
    ) -> tuple[NDArray[np.float64], bool, bool, bool]:
        """(dq [14] against the file the run played, every pose clear, a joint stopped at its
        range, a joint stopped at MAX_CHANGE). Pose p carries the change offset[p] + weight[p] * dq
        (the rest is the neighbour frames' share). Each iteration finds the y = dq + prior of
        smallest norm with every near pose's linearised distance at the aim or above, and steps
        toward it by at most STEP_MAX per joint; a step that made the closest pose worse halves the
        next ones. The result is the clear iterate with the smallest change, else the one with the
        largest clearance. Without `pull_back` the norm is that of dq alone (y = dq); the bounds
        are about the origin in both cases."""
        lo, hi, lo_max, hi_max = self._bounds(base, prior)
        pull = prior if self.pull_back else np.zeros(14)  # what the smallest change counts in
        dq = np.clip(start, lo, hi)
        best_ok: tuple[float, NDArray[np.float64]] | None = None
        best_any = (-math.inf, dq.copy())
        damp, prev = 1.0, -math.inf
        for it in range(ITERS + 1):
            q = poses.copy()
            q[:, self.qadr] += offset + weight[:, None] * dq
            dist, bodies, points = self.measure(q)
            dmin = float(dist.min())
            if dmin >= self.margin + SLACK / 2:
                cost = float(np.linalg.norm(dq + pull))
                if best_ok is None or cost < best_ok[0]:
                    best_ok = (cost, dq.copy())
            if dmin > best_any[0]:
                best_any = (dmin, dq.copy())
            if dmin < prev - 1e-6:
                damp = max(damp * 0.5, 1 / 16)
            prev = dmin
            a, g = self._rows(q, dist, bodies, points, weight)
            target = np.zeros(14)
            if len(g):
                target = _min_norm_box(a, self.aim - g + a @ (dq + pull), lo + pull, hi + pull)
            step = np.clip(np.clip(target - pull, lo, hi) - dq, -STEP_MAX, STEP_MAX) * damp
            if np.abs(step).max() < TOL or it == ITERS:
                break
            dq = dq + step
        out = best_ok[1] if best_ok is not None else best_any[1]
        low, high = out <= lo + 1e-9, out >= hi - 1e-9
        at_range = bool(np.any((low & ~lo_max) | (high & ~hi_max)))
        at_max = bool(np.any((low & lo_max) | (high & hi_max)))
        return out, best_ok is not None, at_range, at_max

    def _envelope(self, dq: NDArray[np.float64], first: int) -> NDArray[np.float64]:
        """The change that follows `dq` but whose total against the origin (prior + change) steps
        at most 0.9 * CHANGE_VEL_CAP / fps per frame: per joint, the positive minus the negative
        envelope of the total (each falls off with that slope), so the change starts early enough
        to be there when the hand needs it. Kept inside the joint range and MAX_CHANGE."""
        n = len(dq)
        prior = self.prior[first : first + n]
        total = prior + dq
        lim = np.full(14, 0.9 * CHANGE_VEL_CAP / self.fps)
        lim[(total.min(axis=0) < 0) & (total.max(axis=0) > 0)] /= 2  # the two envelopes add up
        pos, neg = np.maximum(total, 0), np.maximum(-total, 0)
        for e in (pos, neg):
            for i in range(1, n):
                e[i] = np.maximum(e[i], e[i - 1] - lim)
            for i in range(n - 2, -1, -1):
                e[i] = np.maximum(e[i], e[i + 1] - lim)
        out = pos - neg - prior
        base = self.q[first : first + n, ARM_COLS]
        lo, hi, _, _ = self._bounds(base, prior)
        return np.asarray(np.clip(out, lo, hi))

    def _pose_ids(self, f: int, extra: list[int]) -> list[int]:
        """The physics steps frame f is solved for: the one nearest to f, the one with the smallest
        gap and every one below the margin in its span; for frame 0 also the hold poses of the
        stretches and the closest hold and settle steps (a frame-0 change moves them too)."""
        ids = list(extra) if f == 0 else []
        if f == 0:
            for phase in ("hold", "settle"):
                held = np.flatnonzero(self.label == phase)
                if len(held):
                    self._fill(held)
                    near = held[np.argsort(self.mingap[held])[:HOLD_POSES]]
                    ids += near[self.mingap[near] < self.margin + HOLD_GUARD].tolist()
        steps = self.steps_of.get(f)
        if steps is not None:
            self._fill(steps)
            near = steps[np.argmin(np.abs(self.sf[steps] - f))]
            worst = steps[np.argmin(self.mingap[steps])]
            ids += [int(near), int(worst)]
            ids += steps[self.mingap[steps] < self.margin].tolist()
        return sorted(set(ids))

    def _ramp(self, g: _Group, dq: NDArray[np.float64]) -> int:
        """The ramp length: the shortest (at least BLEND_S, long enough for the edge change at
        1.5 * edge / CHANGE_VEL_CAP) whose total against the origin stays within the speed cap."""
        edge = float(max(np.abs(dq[0]).max(), np.abs(dq[-1]).max()))
        b0: int = math.ceil(max(BLEND_S, 1.5 * edge / CHANGE_VEL_CAP) * self.fps)
        for b in range(b0, 3 * b0 + 1):
            g.dq, g.blend = dq, b
            total = self.prior + self.change_of(g)
            w = np.zeros(self.n_frames, bool)
            w[max(g.first - b - 1, 0) : min(g.last + b + 1, self.n_frames - 1) + 1] = True
            if self._speed(total, w) <= CHANGE_VEL_CAP:
                return b
        return b0

    def _speed(self, total: NDArray[np.float64], frames: NDArray[np.bool_]) -> float:
        """The largest change speed, rad/s, of the total at the `frames` (a mask): the central
        difference at each frame, and the difference between every pair of neighbours of which
        one is a frame (so both edges of a window are covered)."""
        diff = np.abs(np.diff(total, axis=0)) * self.fps
        pair = frames[:-1] | frames[1:]
        peak = float(diff[pair].max()) if pair.any() else 0.0
        central = np.abs(np.gradient(total, 1 / self.fps, axis=0)[frames])
        return max(peak, float(central.max()) if len(central) else 0.0)

    def _active(self, dq: NDArray[np.float64], first: int) -> tuple[bool, bool]:
        """(a joint of `dq` is at its range, a joint is at MAX_CHANGE): the limits of this change."""
        n = len(dq)
        lo, hi, lo_max, hi_max = self._bounds(
            self.q[first : first + n, ARM_COLS], self.prior[first : first + n]
        )
        moved = np.abs(dq) > 1e-9
        low, high = moved & (dq <= lo + 1e-9), moved & (dq >= hi - 1e-9)
        return bool(np.any((low & ~lo_max) | (high & ~hi_max))), bool(
            np.any((low & lo_max) | (high & hi_max))
        )

    def _weights(self, steps: NDArray[np.int_], g: _Group, b: int) -> NDArray[np.float64]:
        """[S, n]: the weight of each group frame's dq at the steps, with the ramps (b frames on
        each side) folded into the first and last frame."""
        n = g.last - g.first + 1
        c0, c1 = max(g.first - b, 0), min(g.last + b, self.n_frames - 1)
        m = self.dense(steps, c0, c1)
        w = m[:, g.first - c0 : g.last - c0 + 1].copy()
        ramp = 1 - _smoothstep(np.arange(1, b + 1) / b)
        kl = min(b, g.first)  # the ramp frames that exist on the left
        if kl:
            w[:, 0] += m[:, g.first - c0 - np.arange(1, kl + 1)] @ ramp[:kl]
        kr = min(b, self.n_frames - 1 - g.last)
        if kr:
            w[:, n - 1] += m[:, g.last - c0 + np.arange(1, kr + 1)] @ ramp[:kr]
        return w

    def solve(self, g: _Group) -> None:
        """Frame by frame (each from CARRY of the previous change); then, up to REFINE times: the
        rate-enveloped change is stored (rounded to the source's dtype) and measured at every step
        it touches and every step of the group's stretches, with the range, size and speed checks;
        the steps that are too close become poses of the frame that carries most of their weight,
        and those frames are solved again from the measured change. The best stored candidate
        (checks passed first, then the most clearance) is kept, so a later round cannot throw away
        a clear one."""
        for lo, hi in g.hold:
            self._fill(np.arange(lo, hi + 1))
        n = g.last - g.first + 1
        ids = [self._pose_ids(f, g.extra) for f in range(g.first, g.last + 1)]
        steps = np.concatenate(ids).astype(int)
        owner = np.repeat(np.arange(n), [len(i) for i in ids])
        dq = np.zeros((n, 14))
        b = self.nb
        w = self._weights(steps, g, b)
        has = w.max(axis=1) > 0
        owner[has] = w[has].argmax(axis=1)
        todo = list(range(n))
        best: tuple[bool, float, NDArray[np.float64], int, NDArray[np.float64], bool, bool] | None
        best = None
        for rnd in range(REFINE + 1):
            for i in todo:
                mine = np.flatnonzero(owner == i)
                if not len(mine):
                    continue
                f = g.first + i
                offset = w[mine] @ dq - w[mine, i : i + 1] * dq[i]
                start = CARRY * dq[i - 1] if (rnd == 0 and i) else dq[i]
                dq[i], _, _, _ = self._solve_frame(
                    self.qpos200[steps[mine]],
                    self.q[f, ARM_COLS],
                    self.prior[f],
                    start,
                    offset,
                    w[mine, i],
                )
            env = self._envelope(dq, g.first)
            b = self._ramp(g, env)
            g.dq, g.blend = env, b
            chq = self.quantized(self.change_of(g))
            checks = self._limits(chq) is None
            check = self.check_steps(g, chq)
            q = self.qpos200[check].copy()
            q[:, self.qadr] += self.apply(check, chq)
            dist = self.measure(q)[0].min(axis=1)
            dmin = float(dist.min())
            if best is None or (checks, dmin) > (best[0], best[1]):
                best = (checks, dmin, env.copy(), b, chq, *self._active(env, g.first))
            if checks and dmin >= self.margin:
                break
            dq = env
            bad = check[dist < self.margin]
            steps = np.concatenate([steps, bad[~np.isin(bad, steps)]])
            owner = np.concatenate([owner, np.zeros(len(steps) - len(owner), int)])
            w = self._weights(steps, g, b)
            has = w.max(axis=1) > 0
            owner[has] = w[has].argmax(axis=1)  # from the weights now, ramps included
            todo = sorted(set(owner[np.isin(steps, bad)].tolist()))
        assert best is not None
        checks, g.best_gap, g.dq, g.blend, g.chq, g.at_range, g.at_max = best
        g.unresolved = not (checks and g.best_gap >= self.margin)

    def change_of(self, g: _Group) -> NDArray[np.float64]:
        """[N, 14]: the group's dq with a smoothstep ramp to zero on both sides."""
        assert g.dq is not None
        ch = np.zeros((self.n_frames, 14))
        ch[g.first : g.last + 1] = g.dq
        w = 1 - _smoothstep(np.arange(1, g.blend + 1) / g.blend)
        for k in range(1, g.blend + 1):
            if g.first - k >= 0:
                ch[g.first - k] = g.dq[0] * w[k - 1]
            if g.last + k < self.n_frames:
                ch[g.last + k] = g.dq[-1] * w[k - 1]
        return ch

    def quantized(self, ch: NDArray[np.float64]) -> NDArray[np.float64]:
        """The change as it is stored: the arm columns rounded to the source's dtype."""
        base = self.q[:, ARM_COLS]
        return np.asarray((base + ch).astype(self.dtype).astype(np.float64) - base)

    def _limits(self, chq: NDArray[np.float64]) -> str | None:
        """Why the stored change `chq` breaks the joint range, the size or the speed limit, or None.
        Checked from the first to the last frame the change reaches (frames between them that it
        leaves alone too) and one more on each side; size and speed are about the total against
        the origin."""
        nz = np.flatnonzero(np.abs(chq).max(axis=1) > 0)
        if not len(nz):
            return None
        w = np.zeros(len(chq), bool)
        w[max(nz[0] - 1, 0) : nz[-1] + 2] = True
        base = self.q[w, ARM_COLS]
        new = base + chq[w]
        out_new = np.maximum(self.jr[:, 0] - new, new - self.jr[:, 1]).clip(min=0)
        out_old = np.maximum(self.jr[:, 0] - base, base - self.jr[:, 1]).clip(min=0)
        if (out_new > out_old).any():
            return "joint range"
        total = self.prior + chq  # against the origin
        if np.abs(total[w]).max() > MAX_CHANGE + 1e-9:
            return "change above 0.6 rad"
        if self._speed(total, w) > CHANGE_VEL_CAP + 1e-9:
            return "change speed"
        return None

    def check_source(self) -> None:
        """Refuse a source that is already outside a limit against the origin. The checks of a
        change look at what that change moves; a file that this module wrote always passes."""

        def outside(q: NDArray[np.float64]) -> Any:
            arm = q[:, ARM_COLS]
            return np.maximum(self.jr[:, 0] - arm, arm - self.jr[:, 1]).clip(min=0)

        further = outside(self.q) - outside(self.q_origin)
        step = np.abs(np.diff(self.prior, axis=0, prepend=self.prior[:1])) * self.fps
        for what, value, limit in (
            ("is further outside the joint range than", further, 0.0),
            (f"is more than {MAX_CHANGE} rad from", np.abs(self.prior), MAX_CHANGE),
            ("is above the change speed limit against", step, CHANGE_VEL_CAP),
        ):
            f, j = np.unravel_index(int(np.argmax(value)), value.shape)
            if value[f, j] > limit + 1e-9:
                raise ValueError(f"source: {ARM_NAMES[j]} at frame {f} {what} the origin")

    def smallest_gap(self, steps: NDArray[np.int_], chq: NDArray[np.float64]) -> float:
        """The smallest hand distance (m) at the physics steps with the stored change `chq`."""
        qpos = self.qpos200[steps].copy()
        qpos[:, self.qadr] += self.apply(steps, chq)
        return float(gaps(self.robot, qpos).dist[:, _HAND_COLS].min())

    def failure(self, g: _Group, chq: NDArray[np.float64]) -> str | None:
        """Why the stored change `chq` of the group is not good, or None: the limits, then the
        distance at every step the change touches and every step of the group's stretches
        (`g.reached`), which must be `accept` or more."""
        why = self._limits(chq)
        if why is not None:
            return why
        g.reached = self.smallest_gap(self.check_steps(g, chq), chq)
        if g.reached < self.accept:
            if g.at_max:
                return "change above 0.6 rad"
            return "joint range" if g.at_range else "margin"
        return None

    def share_a_step(self, p: _Group, g: _Group) -> bool:
        """Whether one physics step takes weight from a frame reached by `p` and from one reached
        by `g` (`p` before `g`): the player's resampling spreads a step over frames that are not
        neighbours in the source. A ramp reaches `blend - 1` frames: at its last frame it is zero."""
        idx, wt = self.support()
        lo = np.where(wt > 0, idx, self.n_frames).min(axis=1)
        hi = np.where(wt > 0, idx, -1).max(axis=1)
        p_end = min(p.last + p.blend - 1, self.n_frames - 1)
        g_start = max(g.first - g.blend + 1, 0)
        return bool(np.any((lo <= p_end) & (hi >= g_start)))


def _merge(gs: list[_Group], fx: _Fixer | None) -> list[_Group]:
    """Join the groups whose ramps overlap in source frames or, with `fx`, whose changes reach a
    common physics step (the changes of two groups must never add up at a step that was checked
    with one of them only)."""
    out: list[_Group] = []
    for g in sorted(gs, key=lambda g: g.first):
        p = out[-1] if out else None
        if p is not None and (
            p.last + p.blend >= g.first - g.blend or (fx is not None and fx.share_a_step(p, g))
        ):
            out[-1] = _Group(
                p.first,
                max(p.last, g.last),
                min(p.blend, g.blend),
                p.stretches + g.stretches,
                p.hold + g.hold,
                p.extra + g.extra,
            )
        else:
            out.append(g)
    return out


def _speeds(q: NDArray[np.float64], fps: float) -> dict[str, float]:
    peak = np.abs(np.gradient(q[:, ARM_COLS], 1 / fps, axis=0)).max(axis=0)
    return {name: float(v) for name, v in zip(ARM_NAMES, peak, strict=True)}


def fix_motion(
    src: Path,
    run: Mapping[str, NDArray[Any]],
    found: list[Stretch],
    robot: DanceRobot,
    *,
    margin: float,
    origin: Path | None = None,
    accept_margin: float | None = None,
    pull_back: bool = True,
) -> FixResult:
    """The smallest arm change of `src` that clears the hand stretches `found` (floor and diagnosis
    kinds and the idle stance are ignored; a return-phase stretch is reported, not fixed). `src` is
    the file that `run` played; the change is added to it. A joined interval that fails a check is
    left as it is in `src` and its stretches go to `not_fixed` with the reason.

    `origin` (the unfixed motion: same shape, dtype and fps, and bytewise the same outside the arm
    columns) is for closed-loop rounds: the size and speed limits, the review list, the change
    numbers and the pull-back cost are then measured against it instead of `src`. A `src` that is
    already outside a limit against the origin is refused (ValueError).

    `accept_margin` (at most `margin`; None is `margin`): the solve still aims at `margin`, but an
    interval is taken when its best stored change keeps every limit and leaves `accept_margin` or
    more at every step it is checked on, alone and summed with the changes taken before it. Those
    that end below `margin` are listed in `below_aim` with the smallest distance they leave.

    `pull_back=False`: the change of this call (against `src`) is the one kept small, so the
    earlier rounds' change stays at frames that are clear in `run`; with `pull_back` (the default)
    it is the total against the origin, which gives such a frame back to the origin. The joint
    range, the size limit and the speed limit are measured against the origin either way. Without
    an origin the two are the same."""
    if not (math.isfinite(margin) and 0 < margin < DIST_MAX):
        raise ValueError(f"margin must be finite and in (0, {DIST_MAX}) m, got {margin}")
    if accept_margin is not None and not 0 < accept_margin <= margin:  # false for nan too
        raise ValueError(
            f"accept_margin must be finite and in (0, margin = {margin}] m, got {accept_margin}"
        )
    fx = _Fixer(src, run, robot, margin, origin, accept_margin, pull_back)
    if origin is not None:
        fx.check_source()
    not_fixed: list[tuple[Stretch, str]] = []
    below_aim: list[tuple[int, int, float]] = []
    items: list[_Group] = []
    for s in found:
        if s.kind not in HAND_KINDS or s.idle:
            continue
        if s.phase == "play":
            f0, f1 = int(fx.frame_of[s.step0]), int(fx.frame_of[s.step1])
            items.append(_Group(f0, f1, fx.nb, [s], [], []))
        elif s.phase in ("hold", "settle"):
            steps = np.arange(s.step0, s.step1 + 1)
            fx._fill(steps)
            items.append(
                _Group(
                    0,
                    0,
                    fx.nb,
                    [s],
                    [(s.step0, s.step1)],
                    [int(steps[np.argmin(fx.mingap[steps])])],
                )
            )
        else:
            not_fixed.append((s, "return phase"))
    groups_ = _merge(items, fx) if items else []
    solved: dict[tuple[int, int, tuple[int, ...]], _Group] = {}
    while True:
        for g in groups_:
            done = solved.get(g.key())
            if done is None:
                fx.solve(g)
                solved[g.key()] = g
            else:
                g.dq, g.blend, g.chq = done.dq, done.blend, done.chq
                g.unresolved, g.at_range, g.at_max = done.unresolved, done.at_range, done.at_max
        merged = _merge(groups_, fx)
        if len(merged) == len(groups_):
            break
        groups_ = merged
    step_total = np.zeros((fx.n_frames, 14))
    touching = np.zeros(len(fx.qpos200), int)  # how many accepted changes touch each step
    accepted: list[_Group] = []
    for g in groups_:
        assert g.chq is not None  # every solve leaves the stored change it evaluated
        chq = g.chq
        why = fx.failure(g, chq)
        if why is None:
            steps = fx.check_steps(g, chq)
            both = steps[touching[steps] > 0]
            # a step two accepted changes reach: look at the sum
            if len(both) and fx.smallest_gap(both, step_total + chq) < fx.accept:
                why = "margin"
        if why is None:
            step_total += chq
            touching[fx.touched(chq)] += 1
            accepted.append(g)
        else:
            not_fixed += [(s, why) for s in g.stretches]
    for g in accepted:  # only now: a later change can take distance from an earlier interval
        assert g.chq is not None
        steps = fx.check_steps(g, g.chq)
        shared = steps[touching[steps] > np.isin(steps, fx.touched(g.chq))]  # another one's too
        reached = min(g.reached, fx.smallest_gap(shared, step_total)) if len(shared) else g.reached
        if reached < margin:
            below_aim.append((g.first, g.last, reached))
    q_new = fx.q.copy()
    q_new[:, ARM_COLS] += step_total
    against = q_new[:, ARM_COLS] - fx.q_origin[:, ARM_COLS]
    mag = np.abs(against)
    j = int(mag.max(axis=0).argmax())
    out_of_range = [
        (ARM_NAMES[j_], int(f), float(fx.q_origin[f, 22 + j_]))
        for f, j_ in zip(
            *np.nonzero(
                (fx.q_origin[:, ARM_COLS] < fx.jr[:, 0]) | (fx.q_origin[:, ARM_COLS] > fx.jr[:, 1])
            ),
            strict=True,
        )
    ]
    return FixResult(
        q=q_new,
        changed_frames=int((mag.max(axis=1) > 1e-12).sum()),
        max_change_rad=float(mag.max()),
        max_change_joint=ARM_NAMES[j] if mag.max() > 0 else "",
        review=[
            (ARM_NAMES[i], int(mag[:, i].argmax()), float(mag[:, i].max()))
            for i in range(14)
            if mag[:, i].max() > REVIEW_CHANGE
        ],
        peak_speed_before=_speeds(fx.q_origin, fx.fps),
        peak_speed_after=_speeds(q_new, fx.fps),
        not_fixed=not_fixed,
        touches_start_or_end=bool(mag[0].max() > 1e-12 or mag[-1].max() > 1e-12),
        intervals=[(g.first, g.last) for g in groups_],
        source_range=out_of_range,
        below_aim=below_aim,
    )
