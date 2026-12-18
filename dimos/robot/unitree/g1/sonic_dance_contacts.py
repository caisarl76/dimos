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

"""Contact check of a recorded dance run: where a hand comes closer than a margin.

The distances are measured at every 200 Hz physics step from the recorded poses (`qpos200`), so a
contact shorter than one 50 Hz tick is found. The stretches of steps below the margin are cut at
every phase change; the policy's idle stance is named phase "idle" and its known hand-on-hip
contact is reported apart (see `Stretch.idle`).
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
import dataclasses
import json
import math
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray
from scipy.spatial import ConvexHull

from dimos.robot.unitree.g1.sonic_dance_sim import DanceRobot, fell, valid

HIP_KINDS = ("left_hand-hip", "right_hand-hip")
HAND_KINDS = (
    "left_hand-body",
    "right_hand-body",
    "left_hand-right_hand",
    "left_hand-right_arm",
    "right_hand-left_arm",
    *HIP_KINDS,
)
FLOOR_KINDS = ("left_hand-floor", "right_hand-floor")
DIAG_KINDS = ("left_forearm-body", "right_forearm-body")
KINDS = HAND_KINDS + FLOOR_KINDS + DIAG_KINDS

DIST_MAX = 0.1  # m; a farther distance is stored as this
SPHERE_SKIP = 0.15  # m; geom pairs whose bounding spheres are farther apart are not measured
STEP_HZ = 200
IDLE_CARRY_S = 0.5  # the start of the hold: the arms still come out of the idle stance
HIP_BODIES = frozenset(
    ["pelvis"]
    + [f"{side}_hip_{j}_link" for side in ("left", "right") for j in ("pitch", "roll", "yaw")]
)

_ARM_LINKS = (
    "shoulder_pitch",
    "shoulder_roll",
    "shoulder_yaw",
    "elbow",
    "wrist_roll",
    "wrist_pitch",
)
_FOREARM_LINKS = _ARM_LINKS[3:]
_BODY_PARTS = ("pelvis", "waist_yaw_link", "waist_roll_link", "torso_link")


def _is_hand(name: str, side: str) -> bool:
    return name == f"{side}_wrist_yaw_link" or name.startswith(f"{side}_hand_")


def _member(name: str, group: str) -> bool:
    """Whether the body called `name` is in the group (a group name of `groups`, floor excepted)."""
    if group == "hip":
        return name in HIP_BODIES
    if group == "body":
        return name in _BODY_PARTS or any(f"_{part}_" in name for part in ("hip", "knee", "ankle"))
    if group == "body_other":
        return _member(name, "body") and name not in HIP_BODIES
    side, _, part = group.partition("_")
    if part == "hand":
        return _is_hand(name, side)
    links = _ARM_LINKS if part == "arm" else _FOREARM_LINKS
    return name in {f"{side}_{link}_link" for link in links}


_GROUP_NAMES = (
    "left_hand",
    "right_hand",
    "body",
    "hip",
    "body_other",
    "left_arm",
    "right_arm",
    "left_forearm",
    "right_forearm",
)
# the two groups of every kind, in the order of the names of `Stretch.bodies`; "left_hand-body" is
# the hand against the body without the hip links (those are the kind "left_hand-hip"), and the
# forearm diagnosis uses the whole body
_KIND_GROUPS = {kind: tuple(kind.split("-")) for kind in KINDS}
for _side in ("left", "right"):
    _KIND_GROUPS[f"{_side}_hand-body"] = (f"{_side}_hand", "body_other")
    _KIND_GROUPS[f"{_side}_forearm-body"] = (f"{_side}_forearm", "body")


def groups(robot: DanceRobot) -> dict[str, list[int]]:
    """Colliding geom ids per group: both hands, the body (pelvis, waist, torso, legs), its part
    `hip` (pelvis and hip links) and `body_other` (the rest), both arms (shoulder links to the wrist
    pitch link), both forearms (elbow link to the wrist pitch link) and the floor."""
    m = robot.m
    out: dict[str, list[int]] = {g: [] for g in _GROUP_NAMES}
    for geom in range(m.ngeom):
        if geom == robot.floor or not (m.geom_contype[geom] or m.geom_conaffinity[geom]):
            continue
        name = robot.body_names[m.geom_bodyid[geom]]
        for g in _GROUP_NAMES:
            if _member(name, g):
                out[g].append(geom)
    out["floor"] = [int(robot.floor)]
    return out


@dataclasses.dataclass(frozen=True)
class Gaps:
    """Per physics step and kind: the smallest distance (`DIST_MAX` when farther), the body ids
    (first and second group of the kind; -1 when farther) and the two nearest points (world)."""

    dist: NDArray[np.float64]  # [S, len(KINDS)]
    bodies: NDArray[np.int_]  # [S, len(KINDS), 2]
    points: NDArray[np.float64]  # [S, len(KINDS), 6]
    # [S, len(KINDS)]: the stored distance is a 0.0 that nothing certified (MuJoCo's result was not
    # finite, or doubtful and the hull solver did not prove it); None: every step is certified
    uncertified: NDArray[np.bool_] | None = None


HULL_ITERATIONS = 500
HULL_TOLERANCE = 1e-5  # m; the Frank-Wolfe loop stops when upper and lower bound are this close
SEPARATED = 1e-4  # m; the Frank-Wolfe loop stops early when the upper bound is below this
CERTIFIED = 1e-5  # m; a certified lower bound above this proves the hulls separated
INCONSISTENT = 1e-3  # m; |nearest points| and |distance| of the native solver may differ this much

_Support = Callable[[NDArray[np.float64]], NDArray[np.float64]]


def _frank_wolfe(
    sup_a: _Support, sup_b: _Support
) -> tuple[float, float, NDArray[np.float64], NDArray[np.float64]]:
    """Distance of two convex sets given by their support functions: Frank-Wolfe on the Minkowski
    difference. Returns the upper bound |pa - pb|, the best certified lower bound (the support of
    the difference along the current direction) and the nearest points pa, pb."""
    pa = sup_a(np.array([1.0, 0.0, 0.0]))
    pb = sup_b(np.array([-1.0, 0.0, 0.0]))
    lower = -math.inf
    x = pa - pb
    norm = math.sqrt(x @ x)
    for _ in range(HULL_ITERATIONS):
        if norm <= SEPARATED:  # touching: nothing to prove
            break
        n = x / norm
        sa, sb = sup_a(-n), sup_b(n)
        s = sa - sb
        lower = max(lower, float(s @ n))
        if norm - lower < HULL_TOLERANCE:
            break
        e = x - s
        t = min(max(float(x @ e) / float(e @ e), 0.0), 1.0)
        pa, pb = pa + t * (sa - pa), pb + t * (sb - pb)
        x = pa - pb
        norm = math.sqrt(x @ x)
    return norm, lower, pa, pb


def _vertex_support(v: NDArray[np.float64]) -> _Support:
    return lambda u: v[np.argmax(v @ u)]  # type: ignore[no-any-return]


def _hull_distance(
    a: NDArray[np.float64], b: NDArray[np.float64]
) -> tuple[float, float, NDArray[np.float64], NDArray[np.float64]]:
    """Upper bound, certified lower bound and nearest points of the distance of the convex hulls of
    two vertex sets a [n, 3] and b [m, 3] (world frame); independent of MuJoCo's solvers."""
    return _frank_wolfe(_vertex_support(a), _vertex_support(b))


def _geom_support(
    m: mujoco.MjModel,
    d: mujoco.MjData,
    g: int,
    hulls: dict[int, NDArray[np.float64]] | None = None,
) -> _Support:
    """The support function of a geom in the world frame (mesh, box and cylinder). `hulls` caches
    the hull vertices of the meshes (a mesh has up to 23k vertices, its hull a few hundred)."""
    kind = m.geom_type[g]
    rot, pos = d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g]
    if kind == mujoco.mjtGeom.mjGEOM_MESH:  # the convex hull's vertices are among the vertices
        mesh = int(m.geom_dataid[g])
        adr, num = m.mesh_vertadr[mesh], m.mesh_vertnum[mesh]
        vert = m.mesh_vert[adr : adr + num].astype(np.float64)
        if hulls is not None:
            if mesh not in hulls:
                hulls[mesh] = vert[ConvexHull(vert).vertices]
            vert = hulls[mesh]
        return _vertex_support(vert @ rot.T + pos)
    if kind == mujoco.mjtGeom.mjGEOM_BOX:
        corners = np.array(np.meshgrid(*[[-h, h] for h in m.geom_size[g]])).reshape(3, -1).T
        return _vertex_support(corners @ rot.T + pos)
    if kind == mujoco.mjtGeom.mjGEOM_CYLINDER:
        radius, half = m.geom_size[g][:2]

        def cylinder(u: NDArray[np.float64]) -> NDArray[np.float64]:
            local = rot.T @ u
            radial = np.hypot(local[0], local[1])
            side = radius * local[:2] / radial if radial > 0 else np.zeros(2)
            return np.asarray(rot @ np.array([*side, np.copysign(half, local[2])]) + pos)

        return cylinder
    body = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g])  # type: ignore[attr-defined]
    raise NotImplementedError(f"no hull check for geom {g} of mjtGeom type {kind} (body {body})")


def _geom_hull_distance(
    m: mujoco.MjModel,
    d: mujoco.MjData,
    a: int,
    b: int,
    hulls: dict[int, NDArray[np.float64]] | None = None,
) -> tuple[float, float, NDArray[np.float64], NDArray[np.float64]]:
    """`_hull_distance` of two geoms at the pose of `d` (after mj_kinematics)."""
    return _frank_wolfe(_geom_support(m, d, a, hulls), _geom_support(m, d, b, hulls))


def gaps(robot: DanceRobot, qpos200: NDArray[Any]) -> Gaps:
    """The distances of every kind at every physics step. Geoms of one body are never paired, and a
    pair whose bounding spheres are farther than SPHERE_SKIP apart, or farther than the smallest
    distance of its kind found so far, is not measured.

    The distance is MuJoCo's own (`mj_geomDistance`, native solver, exact for separated pairs) with
    one guard: that solver returns exactly 0 for some separated mesh pairs (about 2 %, nearest
    points up to 87 mm apart; libccd is no better, it is up to 22 mm too small on 30 % of the
    pairs). So a result of 0 or less, or one whose nearest points do not match its distance, is
    checked with an independent hull solver (`_hull_distance`): if that proves the geoms separated,
    its certified lower bound replaces the result. The stored distance of a checked pair is that
    lower bound, so it can be below the true distance by the unconverged remainder of the loop
    (seen: 0.7 mm, 4.071 against 4.753 mm); a gap below about 0.01 mm is not certified and stays 0."""
    m = robot.m
    d = mujoco.MjData(m)  # the robot's own data stays as it is
    grp = groups(robot)
    kind_of, a_of, b_of = [], [], []
    for k, kind in enumerate(KINDS):
        ga, gb = _KIND_GROUPS[kind]
        for a in grp[ga]:
            for b in grp[gb]:
                if m.geom_bodyid[a] != m.geom_bodyid[b]:
                    kind_of.append(k)
                    a_of.append(a)
                    b_of.append(b)
    kind_a, ga_a, gb_a = np.array(kind_of), np.array(a_of), np.array(b_of)
    to_floor = gb_a == robot.floor  # a plane has no bounding sphere: use the signed distance
    rsum = m.geom_rbound[ga_a] + m.geom_rbound[gb_a]
    n = len(qpos200)
    dist = np.full((n, len(KINDS)), DIST_MAX)
    bodies = np.full((n, len(KINDS), 2), -1, dtype=np.int_)
    points = np.zeros((n, len(KINDS), 6))
    uncertified = np.zeros((n, len(KINDS)), dtype=np.bool_)
    fromto = np.zeros(6)
    hulls: dict[int, NDArray[np.float64]] = {}
    for s in range(n):
        d.qpos[:] = qpos200[s]
        mujoco.mj_kinematics(m, d)  # type: ignore[attr-defined]
        xa, xb = d.geom_xpos[ga_a], d.geom_xpos[gb_a]
        gap = np.linalg.norm(xa - xb, axis=1) - rsum
        normal = d.geom_xmat[robot.floor].reshape(3, 3)[:, 2]
        gap[to_floor] = ((xa - xb) @ normal - m.geom_rbound[ga_a])[to_floor]
        near = np.flatnonzero(gap < SPHERE_SKIP)
        for i in near[np.argsort(gap[near])]:  # the sphere gap is a lower bound of the distance
            k = kind_a[i]
            if gap[i] >= dist[s, k]:
                continue
            dd = mujoco.mj_geomDistance(  # type: ignore[attr-defined]
                m, d, ga_a[i], gb_a[i], DIST_MAX, fromto
            )
            value_ok = math.isfinite(dd)
            points_ok = bool(np.isfinite(fromto).all())
            suspect = (
                not (value_ok and points_ok)
                or dd <= 0
                or (
                    dd < DIST_MAX
                    and abs(np.linalg.norm(fromto[:3] - fromto[3:]) - abs(dd)) > INCONSISTENT
                )
            )
            unproven = False
            if suspect and not to_floor[i]:
                _, lower, pa, pb = _geom_hull_distance(m, d, ga_a[i], gb_a[i], hulls)
                if lower > CERTIFIED:
                    dd, fromto[:3], fromto[3:] = lower, pa, pb
                elif not value_ok or dd > 0:  # nothing backs this result up: a contact, not proven
                    dd, unproven = 0.0, True
                # a finite result <= 0 that is not certified is an ordinary contact
            elif not value_ok:  # a plane pair has no hull to ask
                dd, unproven = 0.0, True
            if not np.isfinite(fromto).all():  # the fixer takes its direction from the points
                fromto[:] = 0.0
            if dd < dist[s, k]:
                dist[s, k] = dd
                bodies[s, k] = (m.geom_bodyid[ga_a[i]], m.geom_bodyid[gb_a[i]])
                points[s, k] = fromto
                uncertified[s, k] = unproven
    return Gaps(dist, bodies, points, uncertified)


@dataclasses.dataclass(frozen=True)
class Stretch:
    """One run of physics steps (200 Hz, `step0` to `step1` inclusive) below the margin."""

    kind: str
    step0: int
    step1: int
    phase: str  # "idle" for the idle stance; else the phase of the run
    frame0: int  # source frames from the cursor and the file's fps; -1 outside play
    frame1: int
    bodies: tuple[str, str]  # at the smallest gap, in the order of the kind's name
    min_gap_m: float
    real_contact: bool  # the physics step itself reported a contact of the two groups
    idle: bool  # a hand-hip stretch in the idle stance (the policy's own, known contact)


def nearest_frame(x: Any) -> NDArray[np.float64]:
    """The source frame nearest to the position x (a half frame goes up), as floats."""
    return np.floor(np.asarray(x, np.float64) + 0.5)


def _step_labels(run: Mapping[str, NDArray[Any]], n: int) -> NDArray[np.str_]:
    """The phase of every physics step, with "idle" for the planner phase and the first
    IDLE_CARRY_S of the hold."""
    ph = np.repeat(np.asarray(run["phase"]).astype(str), 4)[:n]
    hold = ph == "hold"
    idle = (ph == "planner") | (hold & (np.cumsum(hold) <= round(IDLE_CARRY_S * STEP_HZ)))
    return np.where(idle, "idle", ph)


def _step_cursor(cursor: NDArray[Any], n: int) -> NDArray[np.float64]:
    """The 50 Hz motion row at each physics step: the tick's cursor plus k/4 of the step to the
    next tick; a tick whose next tick has no cursor (the last play tick) stays at its cursor, so
    no step is placed past the last row."""
    c = np.asarray(cursor, np.float64)
    nxt = np.append(c[1:], np.nan)
    slope = np.where(np.isfinite(nxt), nxt - c, 0.0)
    steps = np.arange(n)
    return np.asarray(c[steps // 4] + (steps % 4) / 4 * slope[steps // 4])


def _real_contact(run: Mapping[str, NDArray[Any]], kind: str, s0: int, s1: int) -> bool:
    ga, gb = _KIND_GROUPS[kind]
    if gb == "floor":
        return False  # the record leaves the floor pairs out
    for s in range(s0, s1 + 1):
        text = str(run["contacts200"][s])
        if text == "[]":
            continue
        for a, b in json.loads(text):
            if (_member(a, ga) and _member(b, gb)) or (_member(b, ga) and _member(a, gb)):
                return True
    return False


def stretches(
    g: Gaps,
    run: Mapping[str, NDArray[Any]],
    robot: DanceRobot,
    *,
    margin: float = 0.03,
    join_s: float = 0.1,
) -> list[Stretch]:
    """Every run of steps below `margin`, all kinds (callers filter by kind). A run is cut at every
    phase change and joined over a clear time shorter than `join_s` only inside one phase.

    The motion row of a physics step is the tick's cursor interpolated over the tick's four steps;
    the source frame is row * fps / 50."""
    if margin >= DIST_MAX:
        raise ValueError(
            f"margin {margin} must be below DIST_MAX {DIST_MAX}: farther gaps are not measured"
        )
    n = len(g.dist)
    label = _step_labels(run, n)
    cursor = _step_cursor(run["cursor"], n)
    fps = float(run["fps"])
    dist, bodies = g.dist, g.bodies
    out: list[Stretch] = []
    for k, kind in enumerate(KINDS):
        idx = np.flatnonzero(dist[:, k] < margin)
        runs: list[list[int]] = []
        for i in idx.tolist():
            if runs and i == runs[-1][1] + 1 and label[i] == label[i - 1]:
                runs[-1][1] = i
            elif (
                runs
                and (i - runs[-1][1] - 1) / STEP_HZ < join_s  # the clear time between the runs
                and (label[runs[-1][1] : i + 1] == label[i]).all()
            ):
                runs[-1][1] = i  # the gap lies in one phase
            else:
                runs.append([i, i])
        for s0, s1 in runs:
            at = s0 + int(np.argmin(dist[s0 : s1 + 1, k]))
            names = (robot.body_names[bodies[at, k, 0]], robot.body_names[bodies[at, k, 1]])
            phase = str(label[at])
            frames = [
                int(nearest_frame(float(cursor[s]) * fps / 50)) if phase == "play" else -1
                for s in (s0, s1)
            ]
            out.append(
                Stretch(
                    kind=kind,
                    step0=s0,
                    step1=s1,
                    phase=phase,
                    frame0=frames[0],
                    frame1=frames[1],
                    bodies=names,
                    min_gap_m=float(dist[at, k]),
                    real_contact=_real_contact(run, kind, s0, s1),
                    idle=phase == "idle" and kind in HIP_KINDS,
                )
            )
    return out


def unmeasured(
    g: Gaps, run: Mapping[str, NDArray[Any]], robot: DanceRobot, found: list[Stretch]
) -> str | None:
    """Why the run cannot be judged by its stretches, or None. Two things make it so, both for the
    counted hand kinds outside the idle-stance hip exception: a stored distance that nothing
    certified (`Gaps.uncertified`), and a contact the physics recorded at a step that no stretch of
    that kind covers (the distance check missed it)."""
    label = _step_labels(run, len(g.dist))
    for k, kind in enumerate(KINDS):
        if kind not in HAND_KINDS:
            continue
        counted = ~((label == "idle") if kind in HIP_KINDS else np.zeros(len(label), np.bool_))
        if g.uncertified is not None:
            bad = np.flatnonzero(g.uncertified[:, k] & counted)
            if len(bad):
                names = [robot.body_names[b] for b in g.bodies[bad[0], k]]
                return f"a distance that nothing certified: {' / '.join(names)}, step {bad[0]}"
    covered = {
        k: [(s.step0, s.step1) for s in found if s.kind == kind] for k, kind in enumerate(KINDS)
    }
    for step, text in enumerate(run["contacts200"]):
        if str(text) == "[]":
            continue
        for a, b in json.loads(str(text)):
            for k, kind in enumerate(KINDS):
                ga, gb = _KIND_GROUPS[kind]
                if (
                    kind in HAND_KINDS
                    and gb != "floor"
                    and not (kind in HIP_KINDS and label[step] == "idle")
                    and ((_member(a, ga) and _member(b, gb)) or (_member(b, ga) and _member(a, gb)))
                    and not any(s0 <= step <= s1 for s0, s1 in covered[k])
                ):
                    return f"the distance check missed a recorded contact: {a} / {b}, step {step}"
    return None


def _inner_hand(a: str, b: str) -> bool:
    return any(_is_hand(a, side) and _is_hand(b, side) for side in ("left", "right"))


def summary(run: Mapping[str, NDArray[Any]], found: list[Stretch] | None) -> dict[str, Any]:
    """The verdict numbers. `hand_stretches` leaves out the idle-stance contact (`idle_stretches`).
    `min_gap_m` is over the counted hand stretches (None when there is none), `real_contact` False.
    `found` None (an invalid run, whose stretches were not measured): every number that comes
    from the stretches or the contacts is None."""
    if found is None:
        counted: list[Stretch] = []
        inner: int | None = None
    else:
        counted = [s for s in found if s.kind in HAND_KINDS and not s.idle]
        inner = 0
        for text in run["contacts200"]:
            if str(text) != "[]" and any(_inner_hand(a, b) for a, b in json.loads(str(text))):
                inner += 1
    measured = found is not None

    def count(n: int) -> int | None:
        return n if measured else None

    return {
        "valid": valid(run),
        "fell": fell(run),
        "hand_stretches": count(len(counted)),
        "idle_stretches": count(sum(s.idle for s in found or [])),
        "finger_err_max": float(run["finger_err_max"]),
        "finger_err_free_max": float(run["finger_err_free_max"]),
        "finger_speed_max": float(run["finger_speed_max"]),
        "floor_stretches": count(sum(s.kind in FLOOR_KINDS for s in found or [])),
        "diag_stretches": count(sum(s.kind in DIAG_KINDS for s in found or [])),
        "min_gap_m": min((s.min_gap_m for s in counted), default=None),
        "real_contact": any(s.real_contact for s in counted) if measured else None,
        "max_sat": float(np.max(run["sat"])),
        "inner_hand_contacts": inner,
    }


def write_contacts(path: Path, found: list[Stretch] | None, info: dict[str, Any]) -> None:
    """contacts.json: the summary numbers `info` and every stretch (null: not measured)."""
    listed = None if found is None else [dataclasses.asdict(s) for s in found]
    path.write_text(json.dumps({"info": info, "stretches": listed}, indent=2) + "\n")
