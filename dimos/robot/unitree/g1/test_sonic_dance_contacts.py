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

"""Contact check on made-up poses and made-up gap arrays (kinematic, no physics run)."""

from __future__ import annotations

import dataclasses
import json
import os
from pathlib import Path
from types import SimpleNamespace
from typing import Any, cast

import mujoco
import numpy as np
from numpy.typing import NDArray
import pytest

from dimos.robot.unitree.g1.sonic_dance_check import verdict
import dimos.robot.unitree.g1.sonic_dance_contacts as sdc
from dimos.robot.unitree.g1.sonic_dance_contacts import (
    DIAG_KINDS,
    DIST_MAX,
    FLOOR_KINDS,
    HAND_KINDS,
    HIP_BODIES,
    HIP_KINDS,
    KINDS,
    Gaps,
    gaps,
    groups,
    nearest_frame,
    stretches,
    summary,
    unmeasured,
    write_contacts,
)
from dimos.robot.unitree.g1.sonic_dance_sim import (
    DEFAULT_HAND,
    DEX3,
    DanceRobot,
    commanded,
    load_run,
)

needs_scenes = pytest.mark.skipif(
    not Path(os.environ.get("GEAR_SONIC_SCENE", "/nonexistent")).is_file()
    or not Path(os.environ.get("GEAR_SONIC_SCENE_29DOF", "/nonexistent")).is_file(),
    reason="GEAR_SONIC_SCENE and GEAR_SONIC_SCENE_29DOF must point at the scene files",
)

NAMES = [
    "world",
    "pelvis",
    "right_hip_pitch_link",
    "torso_link",
    "left_wrist_yaw_link",
    "right_wrist_yaw_link",
    "right_shoulder_yaw_link",
    "left_hand_thumb_2_link",
    "left_elbow_link",
    "right_elbow_link",
    "left_hip_roll_link",
    "left_knee_link",
]
ID = {n: i for i, n in enumerate(NAMES)}
FAKE = cast("DanceRobot", SimpleNamespace(body_names=NAMES))  # stretches() reads only body_names


@pytest.fixture(scope="module")
def robot() -> DanceRobot:
    return DanceRobot(DEFAULT_HAND)


STEPS = 800
# searched once: the right shoulder pitch (motor 22) at -1.0, the roll (motor 23) at 1.2 and the elbow
# (motor 25) at 2.6 rad put the right hand into the torso (-30 mm) and 46 mm from the hip links; at
# 2.2 rad it is 22 mm from the torso and farther than 0.1 m from the hips
PITCH, ROLL, ELBOW_IN, ELBOW_NEAR = -1.0, 1.2, 2.6, 2.2


def pose(robot: DanceRobot, elbow: float) -> NDArray[np.float64]:
    """The standing pose for elbow 0, else the right arm raised to the searched pose."""
    q = np.array(robot.m.qpos0)
    if elbow:
        q[robot.qadr[22]], q[robot.qadr[23]], q[robot.qadr[25]] = PITCH, ROLL, elbow
    return q


def made_up(robot: DanceRobot, weight: NDArray[np.float64]) -> NDArray[np.float64]:
    """[STEPS, nq]: the standing pose; the right arm blends into the body by `weight` [STEPS]."""
    stand, dip = pose(robot, 0.0), pose(robot, ELBOW_IN)
    return stand[None] + weight[:, None] * (dip - stand)[None]


def smooth(s0: int = 320, s1: int = 480) -> NDArray[np.float64]:
    s = np.arange(STEPS)
    return np.where((s >= s0) & (s <= s1), np.sin(np.pi * (s - s0) / (s1 - s0)) ** 2, 0.0)


def kinematic_run(
    phases: list[tuple[str, int]], *, fps: float = 30.0, **extra: Any
) -> dict[str, NDArray[Any]]:
    """A run dict for `stretches` and `summary`: phases as (name, ticks); cursor = tick index."""
    phase = np.concatenate([[n] * k for n, k in phases]).astype(str)
    n = len(phase)
    run: dict[str, NDArray[Any]] = {
        "phase": phase,
        "cursor": np.where(phase == "play", np.arange(n, dtype=np.float64), np.nan),
        "contacts200": np.array(["[]"] * (4 * n), dtype="<U200"),
        "fps": np.array(fps),
        "tilt_deg": np.zeros(n),
        "pelvis_z": np.full(n, 0.79),
        "sat": np.zeros((n, 29)),
        "warnings": np.array(0),
        "finger_err_max": np.array(0.0),
        "finger_err_free_max": np.array(0.0),
        "finger_speed_max": np.array(0.0),
    }
    run.update({k: np.asarray(v) for k, v in extra.items()})
    return run


def play_run(ticks: int = 200, **kw: Any) -> dict[str, NDArray[Any]]:
    return kinematic_run([("play", ticks)], **kw)


@needs_scenes
def test_made_up_contact_is_one_stretch(robot: DanceRobot) -> None:
    g = gaps(robot, made_up(robot, smooth()))
    assert g.dist[400, KINDS.index("right_hand-body")] < 0
    found = [s for s in stretches(g, play_run(), robot) if s.kind == "right_hand-body"]
    assert len(found) == 1 and found[0].step0 < 400 < found[0].step1
    assert found[0].min_gap_m < 0 and found[0].bodies[0].startswith("right_")


@needs_scenes
def test_contact_shorter_than_one_tick_is_found(robot: DanceRobot) -> None:
    w = np.zeros(STEPS)
    w[401:403] = 1.0  # not at 400 or 404, the 50 Hz samples
    g = gaps(robot, made_up(robot, w))
    found = [s for s in stretches(g, play_run(), robot) if s.kind == "right_hand-body"]
    assert len(found) == 1 and (found[0].step0, found[0].step1) == (401, 402)


@needs_scenes
def test_no_hand_stretch_at_the_standing_pose(robot: DanceRobot) -> None:
    still = np.tile(pose(robot, 0.0), (STEPS, 1))
    g = gaps(robot, still)
    assert [s for s in stretches(g, play_run(), robot) if s.kind in HAND_KINDS] == []


@needs_scenes
def test_margin_follows_the_distance_of_a_resting_hand(robot: DanceRobot) -> None:
    near = np.tile(pose(robot, ELBOW_NEAR), (8, 1))
    g = gaps(robot, near)
    g0 = float(g.dist[0, KINDS.index("right_hand-body")])
    assert 0.0 < g0 < 0.1

    def kinds(m: float) -> list[Any]:
        return only(stretches(g, play_run(2), robot, margin=m), "right_hand-body")

    assert kinds(g0 - 0.005) == []
    assert len(kinds(g0 + 0.005)) == 1


@needs_scenes
def test_prefilter_loses_no_distance(robot: DanceRobot) -> None:
    q = made_up(robot, smooth())[::40]
    g = gaps(robot, q)
    d = mujoco.MjData(robot.m)
    grp = groups(robot)
    for s in range(0, len(q), 5):
        d.qpos[:] = q[s]
        mujoco.mj_kinematics(robot.m, d)  # type: ignore[attr-defined]
        fromto = np.zeros(6)
        best = min(
            (
                mujoco.mj_geomDistance(robot.m, d, a, b, 0.1, fromto)  # type: ignore[attr-defined]
                for a in grp["right_hand"]
                for b in grp["body_other"]
            ),
            default=0.1,
        )
        assert g.dist[s, KINDS.index("right_hand-body")] == pytest.approx(min(best, 0.1), abs=1e-3)


# the default-hand robot at steps 702 and 2516 of bad_hit_default.npz (full precision: the false zero depends on the last digits): the
# native solver of MuJoCo 3.10 returns 0 for the left wrist against the left hip roll link at 702
# (true gap 70 mm); libccd gives -2.6 mm at 2516 for the left wrist against the left hip yaw link
# (true gap 19.5 mm)
QPOS_702 = np.array(
    [-0.006434315461451482, -0.011855712233264298, 0.7605898278564065, 0.9993046067819651, 0.0019141120206456934, -0.009464999815488043, 0.03601461950385389, -0.26436997152970787, 0.003843100054484344, -0.014509386451791216, 0.6193272701623926, -0.33588926537879377, -0.013736325729606412, -0.2635875214521923, -0.05074195133751117, -0.070939780988812, 0.6272257821133234, -0.34359613315331466, 0.011828757017982042, -0.0253874241715346, 0.009912960061343136, 0.0038206045923036883, 0.22085207229043874, 0.22388488972852416, -0.09764550864270444, 0.6134597839627912, -0.05421655774252078, -0.018805153588185745, 0.07318598875196039, 0.17515474863588695, -0.20722433892144385, 0.10430736247677143, 0.7006462118136242, 0.08600718591688347, -0.012974092793443755, -0.06109983068985177]
)  # fmt: skip
QPOS_2516 = np.array(
    [-9.615506262627814e-05, -0.016574258969658372, 0.7398321930740233, 0.9805555113564477, 0.01036656058134298, 0.04157314120481673, 0.19150743458302524, -0.5083856117445053, -0.11860424694174808, -0.09342856932967908, 0.7586304015781685, -0.3238281671548822, 0.006924275171346441, -0.37938262640197623, -0.16508369893844743, -0.1554701851445359, 0.8285741828012779, -0.513241522999777, 0.037053908092548084, -0.026449256738210386, -0.12583795155266414, -0.023637959804090544, 0.08843873978508701, 0.21865616330284943, -0.3824722791695288, 0.6003166902250663, 0.04923695765494643, 0.14166448324483888, 0.020211353604068047, -0.34294227238774944, -1.1489118596443935, -0.340718663129434, -0.4941342624161021, 0.24351095486988217, -0.06079047973908256, -0.022920641524664994]
)  # fmt: skip


# full-precision poses of the Dex3 robot from the saved runs (kinematics only, so the fist and the
# open hand runs share one robot): step 4878 and 5178 of bad_hit_dex3.npz, 773 of bad_hit_dex3_open.npz
DEX3_4878 = np.array(
    [0.0035406779174007755, -0.014867773443416431, 0.7208487280836814, 0.9828720850754193, -0.002979242790563917, 0.007235913912187797, 0.1841228666997869, -0.5270748571750739, -0.07810458443956428, -0.09361599617013444, 0.9441634489893453, -0.4270966898363019, 0.0028900912209471824, -0.36982075439863993, -0.13374204649276325, -0.1516069580071792, 0.9378660217063058, -0.5687196055949372, 0.04096581547443113, 0.007986991710884881, 0.0009416424626536529, 0.1396912312771456, 0.264790961953188, 0.2991354297922961, -0.5461754062566503, 1.0776563136303274, -0.12614441789303496, 0.004932052759667702, 0.2704320855664909, 0.0010066345041919078, 0.014977740233691137, 1.7453549159073412, -1.5530531653644088, -1.7453605759264021, -1.552931249005911, -1.7453614504988049, -0.07505995803535555, -1.4409730497720863, 0.4181408458377972, -0.697574569377594, 0.03570197862002391, -0.23527188948087796, -0.15808884401112722, 0.0009608961973230702, -0.0025228235008955104, -1.7452002615149744, 1.5598127032677873, 1.7452196980531838, 1.5608879880010862, 1.7452256634553784]
)  # fmt: skip
DEX3_5178 = np.array(
    [0.023702631798790588, -0.016891998601836117, 0.7266288209490541, 0.9827448173988332, -0.005133697400310983, 0.01206939875254692, 0.18450094482275037, -0.4858880251486307, -0.09336040059035335, -0.15074635041721662, 0.9137107649970844, -0.4458647465507521, -0.008622452690795061, -0.3291445394779606, -0.09820711511095621, -0.1443835743084996, 0.8843145091812604, -0.571582822563314, 0.026119630889384685, 0.07541531581554603, 0.016275005783996748, -0.07145708062744172, 0.4009174481742946, 0.4123560065746232, -0.5673289049770673, 0.8459816174173759, 0.3648400562581995, 0.04768391535037207, 0.16999856328895677, 0.0009075138891708048, 0.015403187071063465, 1.7453483115014086, -1.5525437196728569, -1.7453527672879054, -1.5524393070970945, -1.7453525595006563, -0.0010306682323753947, -1.1333020288818134, 0.9901926326887109, -0.4325187980954502, -0.12965137321403228, -0.22410958783409357, -0.29144086742987807, 0.0009485560197953725, -0.0019370719478160065, -1.745346137971915, 1.560987706838757, 1.7453460751538175, 1.561842994789645, 1.7453465781961766]
)  # fmt: skip
DEX3_OPEN_773 = np.array(
    [0.002023943936322545, -0.005209743550874222, 0.7559539134177233, 0.9998807723950692, 0.005107650177004751, 0.0037500748492259833, -0.014081542633373374, -0.30968053026777387, 0.007260124128773255, -0.005420496142520066, 0.6575433052597879, -0.35488522241751436, -0.018894904199667203, -0.30240349606762695, -0.041462415442373855, -0.045247900255360816, 0.6793139958589134, -0.3846497918274108, 0.007958247737558048, -0.03501338072258699, 0.03930191654672881, 0.0361496518470746, 0.18136345629261452, 0.25167075178807147, -0.3166486071020847, 0.8252552132480427, -0.28018514019434393, -0.0034872786862759947, 0.1357741571210761, 0.03784500215152047, -0.7160147509409944, 0.0009321630479072952, -0.39189315592357404, -4.604471428178479e-06, -0.39230560307047824, -6.401236977987446e-06, 0.14440574903967549, -0.24750129339705595, 0.243182320538359, 0.9454521646958511, 0.47455185367828, -0.027517691445508464, -0.08200927922271173, 0.1322140113232905, 0.7249288762935634, 0.0003078477038532407, 0.3924059163073205, -5.461420142943223e-06, 0.39291775971614484, -5.015868169114024e-06]
)  # fmt: skip


def reference_gap(robot: DanceRobot, q: NDArray[np.float64], kind: str) -> float:
    """The smallest distance of a kind from the independent hull solver, over every geom pair."""
    d = mujoco.MjData(robot.m)
    d.qpos[:] = q
    mujoco.mj_kinematics(robot.m, d)  # type: ignore[attr-defined]
    grp = groups(robot)
    ga, gb = sdc._KIND_GROUPS[kind]
    best = 1.0
    for a in grp[ga]:
        for b in grp[gb]:
            if robot.m.geom_bodyid[a] != robot.m.geom_bodyid[b]:
                best = min(best, sdc._geom_hull_distance(robot.m, d, a, b)[0])
    return best


@needs_scenes
def test_native_false_zero_is_caught(robot: DanceRobot) -> None:
    g = gaps(robot, QPOS_702[None])
    k = KINDS.index("left_hand-hip")
    ref = reference_gap(robot, QPOS_702, "left_hand-hip")
    assert 0.05 < ref < 0.07
    assert g.dist[0, k] == pytest.approx(ref, abs=1e-3)  # not 0
    assert robot.body_names[g.bodies[0, k, 1]] == "left_hip_roll_link"


@needs_scenes
def test_native_distance_is_kept_where_libccd_is_wrong(robot: DanceRobot) -> None:
    g = gaps(robot, QPOS_2516[None])
    k = KINDS.index("left_hand-hip")
    assert g.dist[0, k] == pytest.approx(reference_gap(robot, QPOS_2516, "left_hand-hip"), abs=1e-3)
    assert 0.018 < g.dist[0, k] < 0.021  # libccd: -0.0026


@needs_scenes
def test_gaps_agree_with_the_hull_solver_on_real_poses(robot: DanceRobot) -> None:
    root = Path(os.environ.get("G1_DANCE_DATA", "/nonexistent"))  # holds g1-dex3-dance-check/
    path = root / "g1-dex3-dance-check/_task2/bad_hit_default.npz"
    if not path.is_file():
        pytest.skip(f"{path} is missing")
    q = load_run(path)["qpos200"][300:8000:500]
    g = gaps(robot, q)
    checked = 0
    for s, qs in enumerate(q):
        for kind in HAND_KINDS:
            ref = reference_gap(robot, qs, kind)
            if 0.002 < ref < 0.09:  # separated: both solvers are exact
                checked += 1
                assert g.dist[s, KINDS.index(kind)] == pytest.approx(ref, abs=1e-3), (s, kind)
    assert checked > 10


@needs_scenes
def test_overlap_stays_at_or_below_zero(robot: DanceRobot) -> None:
    g = gaps(robot, made_up(robot, smooth()))
    assert g.dist[400, KINDS.index("right_hand-body")] < 0  # a real overlap is not made positive


def test_hull_distance_of_two_boxes() -> None:
    cube = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)], np.float64)
    upper, lower, pa, pb = sdc._hull_distance(cube, cube + np.array([3.0, 0.2, 0.0]))
    assert upper == pytest.approx(2.0, abs=1e-4) and lower == pytest.approx(2.0, abs=1e-4)
    assert pa[0] == pytest.approx(1.0, abs=1e-4) and pb[0] == pytest.approx(3.0, abs=1e-4)
    upper, lower, _, _ = sdc._hull_distance(cube, cube + np.array([0.5, 0.2, 0.0]))  # overlapping
    assert lower <= 1e-4


FINGERS = ("thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1")
HIPS = {"pelvis"} | {
    f"{s}_hip_{j}_link" for s in ("left", "right") for j in ("pitch", "roll", "yaw")
}


@needs_scenes
@pytest.mark.parametrize("profile", [DEFAULT_HAND, DEX3], ids=["default", "dex3"])
def test_groups_are_exactly_the_colliding_geoms_of_their_bodies(profile: Any) -> None:
    r = DanceRobot(profile)
    m = r.m
    grp = groups(r)
    colliding = [
        g for g in range(m.ngeom) if (m.geom_contype[g] or m.geom_conaffinity[g]) and g != r.floor
    ]

    def of(names: set[str]) -> list[int]:
        return [g for g in colliding if r.body_names[m.geom_bodyid[g]] in names]

    legs = {
        f"{s}_{j}_link" for s in ("left", "right") for j in ("knee", "ankle_pitch", "ankle_roll")
    }
    body = HIPS | legs | {"torso_link"}  # the waist links have no collision geom
    want = {"body": body, "hip": HIPS, "body_other": body - HIPS}
    for side in ("left", "right"):
        hand = {f"{side}_wrist_yaw_link"}
        if profile.hand == "dex3":
            hand |= {f"{side}_hand_{f}_link" for f in FINGERS}
        want[f"{side}_hand"] = hand
        links = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll")
        arm = {f"{side}_{x}_link" for x in links} | {f"{side}_wrist_pitch_link"}
        want[f"{side}_arm"] = arm
        want[f"{side}_forearm"] = {
            f"{side}_{x}_link" for x in ("elbow", "wrist_roll", "wrist_pitch")
        }
    assert set(grp) == set(want) | {"floor"}
    for name, bodies in want.items():
        assert sorted(grp[name]) == sorted(of(bodies)), name
        assert grp[name], name
    assert grp["floor"] == [r.floor]


@pytest.fixture(scope="module")
def dex3() -> DanceRobot:
    return DanceRobot(DEX3)


@needs_scenes
def test_a_proximal_dex3_finger_link_can_be_the_nearest_geom(dex3: DanceRobot) -> None:
    g = gaps(dex3, pose(dex3, 2.4)[None])  # the fingers at their zero pose reach the hip first
    k = KINDS.index("right_hand-hip")
    assert g.dist[0, k] < DIST_MAX
    assert [dex3.body_names[b] for b in g.bodies[0, k]] == [
        "right_hand_middle_0_link",
        "left_hip_pitch_link",
    ]


@needs_scenes
@pytest.mark.parametrize(
    ("q", "gap", "hand_link"),
    [
        (DEX3_4878, 0.020120, "left_hand_thumb_2_link"),
        (DEX3_5178, 0.022685, "left_hand_index_1_link"),
    ],
    ids=["thumb_2-at-4878", "index_1-at-5178"],
)
def test_a_distal_dex3_finger_link_is_the_nearest_geom_and_a_false_negative_is_caught(
    dex3: DanceRobot, q: NDArray[np.float64], gap: float, hand_link: str
) -> None:
    # the native solver says -67 mm (4878) and -22.687 mm (5178, nearest points 38 mm apart) for
    # another pair or this one; the guard must give the true positive gap
    g = gaps(dex3, q[None])
    k = KINDS.index("left_hand-hip")
    assert [dex3.body_names[b] for b in g.bodies[0, k]] == [hand_link, "left_hip_pitch_link"]
    assert g.dist[0, k] == pytest.approx(gap, abs=5e-4)


@needs_scenes
def test_an_unconverged_certificate_still_replaces_a_false_zero(dex3: DanceRobot) -> None:
    # the true gap is 0.102 mm; Frank-Wolfe stops at its cap with lower 0.07 mm, upper 0.51 mm
    g = gaps(dex3, DEX3_OPEN_773[None])
    k = KINDS.index("left_hand-hip")
    assert 0.0 < g.dist[0, k] < 1e-3
    p = g.points[0, k]
    assert abs(np.linalg.norm(p[:3] - p[3:]) - g.dist[0, k]) < sdc.INCONSISTENT
    assert [dex3.body_names[b] for b in g.bodies[0, k]] == [
        "left_hand_thumb_2_link",
        "left_hip_roll_link",
    ]


@needs_scenes
def test_a_positive_result_with_mismatching_points_is_checked(
    robot: DanceRobot, monkeypatch: pytest.MonkeyPatch
) -> None:
    q = np.tile(pose(robot, ELBOW_NEAR), (2, 1))
    want = gaps(robot, q)
    real = mujoco.mj_geomDistance  # type: ignore[attr-defined]

    def half(m: Any, d: Any, a: int, b: int, dmax: float, fromto: Any) -> float:
        dd = float(real(m, d, a, b, dmax, fromto))
        return dd / 2 if 0.004 < dd < dmax else dd  # positive, but the points say 2 * dd

    monkeypatch.setattr(mujoco, "mj_geomDistance", half)
    got = gaps(robot, q)
    close = want.dist < 0.09
    assert close.any()
    assert got.dist[close] == pytest.approx(want.dist[close], abs=1e-3)


@needs_scenes
def test_a_negative_result_with_matching_points_is_checked(
    robot: DanceRobot, monkeypatch: pytest.MonkeyPatch
) -> None:
    q = np.tile(pose(robot, ELBOW_NEAR), (2, 1))
    want = gaps(robot, q)
    real = mujoco.mj_geomDistance  # type: ignore[attr-defined]

    def flipped(m: Any, d: Any, a: int, b: int, dmax: float, fromto: Any) -> float:
        dd = float(real(m, d, a, b, dmax, fromto))
        return -dd if 0.0 < dd < dmax else dd  # the points still say |dd|: only the sign is wrong

    monkeypatch.setattr(mujoco, "mj_geomDistance", flipped)
    got = gaps(robot, q)
    k = KINDS.index("right_hand-body")
    assert want.dist[0, k] == pytest.approx(0.0221, abs=1e-3)
    assert got.dist[0, k] == pytest.approx(want.dist[0, k], abs=1e-3)
    assert got.dist[0, k] > 0


def blank(ticks: int) -> Gaps:
    s = 4 * ticks
    return Gaps(
        dist=np.full((s, len(KINDS)), 0.1),
        bodies=np.full((s, len(KINDS), 2), -1),
        points=np.zeros((s, len(KINDS), 6)),
    )


def dip(g: Gaps, kind: str, s0: int, s1: int, a: str, b: str, d: float = 0.01) -> None:
    """A gap of d between bodies a and b at steps s0..s1 (inclusive)."""
    k = KINDS.index(kind)
    g.dist[s0 : s1 + 1, k] = d
    g.bodies[s0 : s1 + 1, k] = (ID[a], ID[b])


def only(found: list[Any], kind: str) -> list[Any]:
    return [s for s in found if s.kind == kind]


def test_runs_closer_than_join_s_are_one_stretch() -> None:
    g, run = blank(100), play_run(100)
    dip(g, "right_hand-body", 100, 110, "right_wrist_yaw_link", "torso_link")
    dip(g, "right_hand-body", 123, 130, "right_wrist_yaw_link", "torso_link")  # 12 steps apart
    assert len(stretches(g, run, FAKE)) == 1
    g = blank(100)
    dip(g, "right_hand-body", 100, 110, "right_wrist_yaw_link", "torso_link")
    dip(g, "right_hand-body", 151, 160, "right_wrist_yaw_link", "torso_link")  # 40 steps apart
    assert len(stretches(g, run, FAKE)) == 2


@pytest.mark.parametrize(
    ("clear", "join_s", "joined"),
    [(19, 0.1, True), (20, 0.1, False), (20, 0.1025, True), (19, 0.097, True), (20, 0.097, False)],
)
def test_join_compares_times_without_rounding(clear: int, join_s: float, joined: bool) -> None:
    g, run = blank(100), play_run(100)
    dip(g, "right_hand-body", 100, 110, "right_wrist_yaw_link", "torso_link")
    dip(g, "right_hand-body", 111 + clear, 130 + clear, "right_wrist_yaw_link", "torso_link")
    assert len(stretches(g, run, FAKE, join_s=join_s)) == (1 if joined else 2)


def test_margin_must_stay_inside_the_measured_range() -> None:
    g, run = blank(100), play_run(100)
    with pytest.raises(ValueError, match="margin"):
        stretches(g, run, FAKE, margin=0.1)
    assert stretches(g, run, FAKE, margin=0.099) == []


def test_the_last_play_tick_does_not_run_past_the_last_row() -> None:
    path = Path(__file__).parent / "test_data/motion_player/wave_x3.npz"
    if not path.is_file():
        pytest.skip(f"{path} is missing")
    c = commanded(path)
    ticks = len(c.phase)
    last_play = int(np.flatnonzero(c.phase == "play")[-1])
    run = kinematic_run(
        [(str(p), 1) for p in c.phase], fps=c.fps, cursor=np.asarray(c.cursor, np.float64)
    )
    g = blank(ticks)
    dip(
        g, "right_hand-body", 4 * last_play, 4 * last_play + 3, "right_wrist_yaw_link", "torso_link"
    )
    (s,) = stretches(g, run, FAKE)
    assert s.phase == "play"
    assert s.frame1 <= round(float(np.nanmax(c.cursor)) * c.fps / 50)


@pytest.mark.parametrize("fps", [30.0, 50.0])
def test_frames_use_the_file_fps(fps: float) -> None:
    g, run = blank(100), play_run(100, fps=fps)
    dip(g, "right_hand-body", 203, 251, "right_wrist_yaw_link", "torso_link")
    (s,) = stretches(g, run, FAKE)
    assert s.phase == "play"
    assert s.frame0 == round(203 / 200 * fps) and s.frame1 == round(251 / 200 * fps)


def test_a_half_frame_goes_up_in_both_directions() -> None:
    # step 202 is tick 50.5; round() would take the even frame 50, the fixer takes 51
    g, run = blank(100), play_run(100, fps=50.0)
    dip(g, "right_hand-body", 202, 202, "right_wrist_yaw_link", "torso_link")
    dip(g, "right_hand-body", 206, 206, "right_wrist_yaw_link", "torso_link")  # tick 51.5: 52
    (s,) = stretches(g, run, FAKE)
    assert (s.frame0, s.frame1) == (51, 52)
    assert list(nearest_frame([0.5, 1.5, 2.5, 3.4999, -0.5])) == [1, 2, 3, 3, 0]


def test_stretch_in_hold_counts_and_has_its_phase() -> None:
    g, run = blank(200), kinematic_run([("hold", 100), ("play", 100)])
    dip(g, "right_hand-body", 300, 330, "right_wrist_yaw_link", "torso_link")  # past the carry
    (s,) = stretches(g, run, FAKE)
    assert s.phase == "hold" and s.frame0 == -1 and s.frame1 == -1 and not s.idle
    assert summary(run, [s])["hand_stretches"] == 1


def test_idle_stance_contact_is_reported_but_not_counted() -> None:
    run = kinematic_run([("hold", 100), ("play", 100), ("planner", 50)])
    g = blank(250)
    dip(g, "right_hand-hip", 0, 60, "right_wrist_yaw_link", "right_hip_pitch_link")
    dip(g, "right_hand-hip", 800, 999, "right_wrist_yaw_link", "pelvis")
    found = stretches(g, run, FAKE)
    assert [(s.phase, s.idle) for s in found] == [("idle", True), ("idle", True)]
    out = summary(run, found)
    assert out["hand_stretches"] == 0 and out["idle_stretches"] == 2
    g = blank(250)
    dip(g, "right_hand-hip", 0, 160, "right_wrist_yaw_link", "right_hip_pitch_link")
    found = stretches(g, run, FAKE)
    assert [(s.phase, s.idle, s.step0, s.step1) for s in found] == [
        ("idle", True, 0, 99),
        ("hold", False, 100, 160),
    ]
    out = summary(run, found)
    assert out["hand_stretches"] == 1 and out["idle_stretches"] == 1


def test_a_new_contact_in_the_idle_window_is_counted() -> None:
    run = kinematic_run([("hold", 100), ("play", 100), ("planner", 50)])
    g = blank(250)
    dip(g, "left_hand-right_hand", 10, 40, "left_wrist_yaw_link", "right_wrist_yaw_link")
    dip(g, "right_hand-body", 800, 999, "right_wrist_yaw_link", "torso_link")
    found = stretches(g, run, FAKE)
    assert [(s.phase, s.idle) for s in found] == [("idle", False), ("idle", False)]
    assert summary(run, found)["hand_stretches"] == 2
    # idle is for the hand-hip kinds only, whatever bodies the stretch names
    g = blank(250)
    dip(g, "left_hand-right_hand", 10, 40, "left_wrist_yaw_link", "pelvis")
    assert not stretches(g, run, FAKE)[0].idle
    assert "pelvis" in HIP_BODIES and set(HIP_KINDS) <= set(HAND_KINDS)


def test_a_torso_contact_after_a_hip_contact_in_the_idle_window_is_counted() -> None:
    run = kinematic_run([("hold", 100), ("play", 100)])
    g = blank(200)
    dip(g, "right_hand-hip", 0, 30, "right_wrist_yaw_link", "right_hip_pitch_link")
    dip(g, "right_hand-body", 40, 70, "right_wrist_yaw_link", "torso_link")  # 0.05 s later
    found = stretches(g, run, FAKE)
    assert [(s.kind, s.phase, s.idle) for s in found] == [
        ("right_hand-body", "idle", False),
        ("right_hand-hip", "idle", True),
    ]
    assert summary(run, found)["hand_stretches"] == 1


def test_a_hip_stretch_outside_the_idle_window_is_counted() -> None:
    run = play_run(100)
    g = blank(100)
    dip(g, "left_hand-hip", 100, 140, "left_wrist_yaw_link", "left_hip_roll_link")
    (s,) = stretches(g, run, FAKE)
    assert s.phase == "play" and not s.idle and summary(run, [s])["hand_stretches"] == 1


def test_a_stretch_over_a_phase_change_is_split() -> None:
    run = kinematic_run([("hold", 200), ("play", 100)])
    g = blank(300)
    dip(g, "right_hand-body", 760, 840, "right_wrist_yaw_link", "torso_link")  # 0.2 s each side
    a, b = stretches(g, run, FAKE)
    assert (a.phase, b.phase) == ("hold", "play") and a.step1 + 1 == b.step0 == 800


def test_real_contact_comes_from_the_run_record() -> None:
    g = blank(100)
    dip(g, "right_hand-body", 100, 110, "right_wrist_yaw_link", "torso_link")
    run = play_run(100)
    assert stretches(g, run, FAKE)[0].real_contact is False
    run["contacts200"][105] = json.dumps([["torso_link", "right_wrist_yaw_link"]])
    assert stretches(g, run, FAKE)[0].real_contact is True
    run["contacts200"][105] = json.dumps([["torso_link", "left_wrist_yaw_link"]])  # another hand
    right = only(stretches(g, run, FAKE), "right_hand-body")
    assert [s.real_contact for s in right] == [False]  # the other hand has its own stretch


def test_forearm_stretch_is_a_diagnosis_only() -> None:
    g, run = blank(100), play_run(100)
    dip(g, "left_forearm-body", 100, 110, "left_elbow_link", "torso_link")
    found = stretches(g, run, FAKE)
    out = summary(run, found)
    assert out["diag_stretches"] == 1 and out["hand_stretches"] == 0
    assert "left_forearm-body" in DIAG_KINDS


def test_floor_stretch_is_counted_apart() -> None:
    g, run = blank(100), play_run(100)
    dip(g, "left_hand-floor", 100, 110, "left_wrist_yaw_link", "world")
    out = summary(run, stretches(g, run, FAKE))
    assert out["floor_stretches"] == 1 and out["hand_stretches"] == 0
    assert "left_hand-floor" in FLOOR_KINDS


def test_summary_numbers() -> None:
    g, run = blank(100), play_run(100, finger_err_max=np.array(0.3))
    dip(g, "right_hand-body", 100, 110, "right_wrist_yaw_link", "torso_link", d=0.012)
    dip(
        g,
        "left_hand-right_hand",
        300,
        310,
        "left_hand_thumb_2_link",
        "right_wrist_yaw_link",
        d=-0.004,
    )
    run["sat"][5, 3] = 0.75
    run["contacts200"][305] = json.dumps(
        [
            ["left_hand_thumb_2_link", "left_wrist_yaw_link"],
            ["left_wrist_yaw_link", "left_elbow_link"],
        ]
    )
    run["contacts200"][306] = json.dumps([["left_hand_thumb_2_link", "right_wrist_yaw_link"]])
    out = summary(run, stretches(g, run, FAKE))
    assert out["valid"] is True and out["fell"] is False and out["hand_stretches"] == 2
    assert out["min_gap_m"] == pytest.approx(-0.004) and out["real_contact"] is True
    assert out["max_sat"] == pytest.approx(0.75) and out["finger_err_max"] == pytest.approx(0.3)
    assert out["inner_hand_contacts"] == 1  # the thumb link against its own wrist link, one step
    assert summary(run, [])["min_gap_m"] is None


def test_invalid_runs() -> None:
    fallen = play_run(tilt_deg=np.full(200, 30.0))
    assert summary(fallen, [])["valid"] is False and summary(fallen, [])["fell"] is True
    assert summary(play_run(warnings=np.array(2)), [])["valid"] is False


def test_write_contacts(tmp_path: Path) -> None:
    g, run = blank(100), play_run(100)
    dip(g, "right_hand-body", 100, 110, "right_wrist_yaw_link", "torso_link")
    found = stretches(g, run, FAKE)
    path = tmp_path / "contacts.json"
    write_contacts(path, found, summary(run, found))
    data = json.loads(path.read_text())
    assert data["info"]["hand_stretches"] == 1
    assert data["stretches"][0]["bodies"] == ["right_wrist_yaw_link", "torso_link"]
    assert data["stretches"][0]["kind"] == "right_hand-body"


def uncertified(
    *_: Any, **__: Any
) -> tuple[float, float, NDArray[np.float64], NDArray[np.float64]]:
    """A hull solver that proves nothing: the lower bound is -inf."""
    return 0.0, -np.inf, np.zeros(3), np.zeros(3)


@needs_scenes
def test_a_non_finite_result_that_the_hull_solver_certifies_is_replaced(
    robot: DanceRobot, monkeypatch: pytest.MonkeyPatch
) -> None:
    q = np.tile(pose(robot, ELBOW_NEAR), (2, 1))
    want = gaps(robot, q)
    real = mujoco.mj_geomDistance  # type: ignore[attr-defined]

    def not_a_number(m: Any, d: Any, a: int, b: int, dmax: float, fromto: Any) -> float:
        dd = float(real(m, d, a, b, dmax, fromto))
        if 0.0 < dd < dmax:
            fromto[:] = np.nan
            return float("nan")
        return dd

    monkeypatch.setattr(mujoco, "mj_geomDistance", not_a_number)
    close = want.dist < 0.09
    assert close.any()
    assert gaps(robot, q).dist[close] == pytest.approx(want.dist[close], abs=1e-3)


@needs_scenes
def test_a_non_finite_result_that_nothing_certifies_is_a_contact(
    robot: DanceRobot, monkeypatch: pytest.MonkeyPatch
) -> None:
    q = np.tile(pose(robot, ELBOW_NEAR), (2, 1))
    k = KINDS.index("right_hand-body")
    assert gaps(robot, q).dist[0, k] == pytest.approx(0.0221, abs=1e-3)
    real = mujoco.mj_geomDistance  # type: ignore[attr-defined]

    def not_a_number(m: Any, d: Any, a: int, b: int, dmax: float, fromto: Any) -> float:
        dd = float(real(m, d, a, b, dmax, fromto))
        if 0.0 < dd < dmax:
            fromto[:] = np.nan
            return float("nan")
        return dd

    monkeypatch.setattr(mujoco, "mj_geomDistance", not_a_number)
    monkeypatch.setattr(sdc, "_geom_hull_distance", uncertified)
    got = gaps(robot, q)
    assert got.dist[0, k] == 0.0  # not DIST_MAX
    assert got.uncertified is not None and got.uncertified[0, k]  # and it says so
    assert np.isfinite(got.points).all()  # the fixer takes its direction from these


@needs_scenes
def test_a_positive_result_with_mismatching_points_that_nothing_certifies_is_a_contact(
    robot: DanceRobot, monkeypatch: pytest.MonkeyPatch
) -> None:
    q = np.tile(pose(robot, ELBOW_NEAR), (2, 1))
    real = mujoco.mj_geomDistance  # type: ignore[attr-defined]

    def half(m: Any, d: Any, a: int, b: int, dmax: float, fromto: Any) -> float:
        dd = float(real(m, d, a, b, dmax, fromto))
        return dd / 2 if 0.004 < dd < dmax else dd  # positive, but the points say 2 * dd

    monkeypatch.setattr(mujoco, "mj_geomDistance", half)
    monkeypatch.setattr(sdc, "_geom_hull_distance", uncertified)
    k = KINDS.index("right_hand-body")
    got = gaps(robot, q)
    assert got.dist[0, k] == 0.0 and got.uncertified is not None and got.uncertified[0, k]


@needs_scenes
def test_a_finite_result_with_non_finite_points_keeps_its_sign_and_is_certified_by_nothing_else(
    robot: DanceRobot, monkeypatch: pytest.MonkeyPatch
) -> None:
    q = np.tile(pose(robot, ELBOW_NEAR), (2, 1))
    real = mujoco.mj_geomDistance  # type: ignore[attr-defined]

    def no_points(m: Any, d: Any, a: int, b: int, dmax: float, fromto: Any) -> float:
        dd = float(real(m, d, a, b, dmax, fromto))
        if 0.0 < dd < dmax:
            fromto[:] = np.nan
            return -dd  # a finite negative result
        return dd

    monkeypatch.setattr(mujoco, "mj_geomDistance", no_points)
    monkeypatch.setattr(sdc, "_geom_hull_distance", uncertified)
    k = KINDS.index("right_hand-body")
    got = gaps(robot, q)
    assert got.dist[0, k] < -0.01  # kept (a negative value), not made 0.0
    assert got.uncertified is not None and not got.uncertified[0, k]  # an ordinary contact
    assert np.isfinite(got.points).all()


@needs_scenes
def test_a_result_below_zero_that_nothing_certifies_stays_as_it_is(
    robot: DanceRobot, monkeypatch: pytest.MonkeyPatch
) -> None:
    q = np.tile(pose(robot, ELBOW_NEAR), (2, 1))
    real = mujoco.mj_geomDistance  # type: ignore[attr-defined]

    def flipped(m: Any, d: Any, a: int, b: int, dmax: float, fromto: Any) -> float:
        dd = float(real(m, d, a, b, dmax, fromto))
        return -dd if 0.0 < dd < dmax else dd

    monkeypatch.setattr(mujoco, "mj_geomDistance", flipped)
    monkeypatch.setattr(sdc, "_geom_hull_distance", uncertified)
    k = KINDS.index("right_hand-body")
    got = gaps(robot, q)
    assert got.dist[0, k] < 0  # as the solver said: not made 0, not made positive
    assert got.uncertified is not None and not got.uncertified[0, k]


def with_contact(run: dict[str, NDArray[Any]], step: int, *pairs: tuple[str, str]) -> None:
    run["contacts200"][step] = json.dumps([list(p) for p in pairs])


def judge(g: Gaps, run: dict[str, NDArray[Any]]) -> dict[str, Any]:
    """What `run_case` makes of one case: its stretches and whether it can be judged at all."""
    found = stretches(g, run, FAKE)
    why = unmeasured(g, run, FAKE, found)
    return {"valid": why is None, "stretches": None if why else found, "why": why}


FIXED = {"fixed": True, "max_change_rad": 0.1}
TORSO = ("right_wrist_yaw_link", "torso_link")


def test_stretches_come_from_the_distances_only() -> None:
    g, run = blank(100), play_run(100)
    with_contact(run, 105, TORSO[::-1])  # a recorded contact does not make a stretch
    assert stretches(g, run, FAKE) == []


def test_a_recorded_contact_that_no_stretch_covers_makes_the_case_invalid() -> None:
    g, run = blank(100), play_run(100)
    with_contact(run, 105, TORSO[::-1])
    got = judge(g, run)
    assert not got["valid"] and got["stretches"] is None
    assert got["why"] == (
        "the distance check missed a recorded contact: torso_link / right_wrist_yaw_link, step 105"
    )


def test_a_recorded_contact_inside_a_stretch_or_its_join_is_covered() -> None:
    g, run = blank(100), play_run(100)
    dip(g, "right_hand-body", 100, 100, *TORSO, d=0.012)
    dip(g, "right_hand-body", 110, 110, *TORSO, d=0.012)  # 9 clear steps: one stretch
    with_contact(run, 105, TORSO[::-1])
    got = judge(g, run)
    assert got["valid"] and [(s.step0, s.step1) for s in got["stretches"]] == [(100, 110)]
    assert got["stretches"][0].min_gap_m == 0.012  # the measured gap, not the contact


def test_a_recorded_contact_of_a_kind_that_is_not_counted_is_no_reason() -> None:
    g, run = blank(100), play_run(100)
    with_contact(run, 105, ("left_elbow_link", "torso_link"), ("right_elbow_link", "torso_link"))
    assert judge(g, run)["valid"]  # forearm against the body is a diagnosis, not a hand kind


def test_the_idle_stance_hip_exception_holds_for_a_recorded_contact() -> None:
    run = kinematic_run([("hold", 100), ("play", 100)])
    g = blank(200)
    with_contact(run, 10, ("right_wrist_yaw_link", "pelvis"))  # hand against hip, first 0.5 s
    assert judge(g, run)["valid"]
    with_contact(run, 10, TORSO)  # any other kind counts there
    assert not judge(g, run)["valid"]
    run = kinematic_run([("hold", 100), ("play", 100)])
    with_contact(run, 450, ("right_wrist_yaw_link", "pelvis"))  # in play the hip counts
    assert "right_wrist_yaw_link / pelvis, step 450" in judge(g, run)["why"]


def test_a_recorded_contact_between_the_hands_counts() -> None:
    g, run = blank(100), play_run(100)
    with_contact(run, 105, ("right_wrist_yaw_link", "left_wrist_yaw_link"))
    assert not judge(g, run)["valid"]


def verdict_of(case1: dict[str, Any], case4: dict[str, Any]) -> str:
    ok = {"valid": True, "stretches": []}
    return str(verdict({"1": case1, "2": ok, "3": ok, "4": case4}, FIXED))


def test_a_doubtful_case_1_cannot_excuse_case_4() -> None:
    # (a) case 1: 12 mm at steps 100 and 110 and a recorded contact at 105; case 4 touches at 100-110
    g1, run1 = blank(100), play_run(100)
    dip(g1, "right_hand-body", 100, 100, *TORSO, d=0.012)
    dip(g1, "right_hand-body", 110, 110, *TORSO, d=0.012)
    with_contact(run1, 105, TORSO[::-1])
    g4, run4 = blank(100), play_run(100)
    dip(g4, "right_hand-body", 100, 110, *TORSO, d=0.0)
    with_contact(run4, 105, TORSO[::-1])
    assert verdict_of(judge(g1, run1), judge(g4, run4)) == "REGRESSION"
    # the same case 1 with a hole in its stretches is invalid, not an excuse
    g1b, run1b = blank(100), play_run(100)
    dip(g1b, "right_hand-body", 100, 100, *TORSO, d=0.012)
    dip(g1b, "right_hand-body", 150, 150, *TORSO, d=0.012)
    with_contact(run1b, 125, TORSO[::-1])
    assert verdict_of(judge(g1b, run1b), judge(g4, run4)) == "INVALID"


def test_two_stretches_are_not_merged_by_a_recorded_contact_between_them() -> None:
    # (b) case 4: torso at 100, knee at 130, a recorded torso contact at 115
    g, run = blank(100), play_run(100)
    dip(g, "right_hand-body", 100, 100, *TORSO, d=0.0)
    dip(g, "right_hand-body", 130, 130, "right_wrist_yaw_link", "left_knee_link", d=0.0)
    with_contact(run, 115, TORSO[::-1])
    got = judge(g, run)
    assert len(stretches(g, run, FAKE)) == 2  # not one stretch with the torso's name
    assert not got["valid"] and "step 115" in got["why"]
    ok = {"valid": True, "stretches": []}
    assert verdict_of(ok, got) != "PASS"


def test_an_uncertified_distance_makes_the_case_invalid() -> None:
    # (c) a 0.0 that nothing certified in case 1
    g, run = blank(100), play_run(100)
    k = KINDS.index("right_hand-body")
    g = dataclasses.replace(g, uncertified=np.zeros(g.dist.shape, np.bool_))
    assert g.uncertified is not None
    g.dist[300, k], g.uncertified[300, k] = 0.0, True
    g.bodies[300, k] = (ID["right_wrist_yaw_link"], ID["torso_link"])
    got = judge(g, run)
    assert not got["valid"] and got["why"].endswith("right_wrist_yaw_link / torso_link, step 300")
    assert verdict_of(got, {"valid": True, "stretches": []}) == "INVALID"


def test_an_uncertified_distance_in_the_idle_stance_hip_exception_is_no_reason() -> None:
    run = kinematic_run([("hold", 100), ("play", 100)])
    g = dataclasses.replace(blank(200), uncertified=np.zeros((800, len(KINDS)), np.bool_))
    assert g.uncertified is not None
    g.uncertified[10, KINDS.index("right_hand-hip")] = True
    assert judge(g, run)["valid"]
    g.uncertified[10, KINDS.index("right_hand-body")] = True
    assert not judge(g, run)["valid"]
