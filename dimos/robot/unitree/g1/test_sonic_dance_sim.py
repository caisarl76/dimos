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

from collections.abc import Iterator
import contextlib
import copy
import dataclasses
import os
from pathlib import Path
import tempfile
from typing import Any
import xml.etree.ElementTree as ET

import msgpack  # type: ignore[import-untyped]
import mujoco
import numpy as np
from numpy.typing import NDArray
import pytest

from dimos.robot.unitree.g1 import sonic_dance_sim
from dimos.robot.unitree.g1.imported_gestures import HAND_DEFAULT
from dimos.robot.unitree.g1.sonic_arm_reference import SonicEncoder
from dimos.robot.unitree.g1.sonic_dance_sim import (
    BARE_WRIST_KG,
    DEFAULT_HAND,
    DEX3,
    DEX3_OPEN,
    DEX3_URDF_KG,
    ENTER_MISMATCH_MAX,
    FALL_PELVIS_Z,
    FALL_TILT_DEG,
    FINGER_FREE_ERR_MAX,
    FINGER_GRACE_STEPS,
    Commanded,
    DanceRobot,
    Profile,
    anchors,
    apply_delta_heading,
    build_model,
    commanded,
    commanded_from_record,
    commanded_from_sequence,
    commanded_from_windows,
    common_knobs,
    encoder_input,
    fell,
    free_finger_error,
    hand_target,
    load_run,
    model_hashes,
    play,
    save_run,
    standing_joints,
    valid,
)
from dimos.robot.unitree.g1.sonic_motion_core import MotionPlayer, MotionSession, load_motion
from dimos.robot.unitree.g1.sonic_motion_player import L_OPEN, R_OPEN, SonicMotionPlayerConfig
from dimos.robot.unitree.g1.sonic_sim_peer import KP

_SCENE = os.environ.get("GEAR_SONIC_SCENE", "")
_SCENE29 = os.environ.get("GEAR_SONIC_SCENE_29DOF", "")
needs_scene = pytest.mark.skipif(
    not (Path(_SCENE).is_file() and Path(_SCENE29).is_file()),
    reason="GEAR_SONIC_SCENE and GEAR_SONIC_SCENE_29DOF must point at existing files",
)
URDF = Path(_SCENE).parent / "g1_29dof_with_hand.urdf"
_MODEL = os.environ.get("GEAR_SONIC_MODEL_DIR", "")
MODEL_DIR = Path(_MODEL)
needs_models = pytest.mark.skipif(
    not all(
        (MODEL_DIR / f).is_file()
        for f in (
            "sonic_v1_1/model_encoder.onnx",
            "sonic_v1_1/model_decoder.onnx",
            "planner_sonic.onnx",
        )
    ),
    reason="GEAR_SONIC_MODEL_DIR must point at the GEAR-SONIC snapshot (encoder, decoder, planner)",
)
needs_urdf = pytest.mark.skipif(not URDF.is_file(), reason=f"{URDF} is missing")
DATA = Path(__file__).parent / "test_data/motion_player"
# the 224 record: G1_DANCE_DATA is the root that holds g1-dance-kit/
KIT = Path(os.environ.get("G1_DANCE_DATA", "/nonexistent")) / "g1-dance-kit"
needs_kit = pytest.mark.skipif(
    not all(
        (KIT / "logs-224" / f).is_file()
        for f in ("badhit_test_cmd.npz", "badhit_test_state.msgpack")
    ),
    reason="G1_DANCE_DATA must hold g1-dance-kit/logs-224 with the 224 command and state record",
)


def parse_urdf_hand_masses(path: Path) -> dict[str, float]:
    return {
        link.get("name", ""): float(mass.get("value", 0))
        for link in ET.parse(path).getroot().iter("link")
        if (mass := link.find("inertial/mass")) is not None
    }


@needs_scene
def test_dex3_hand_mass_is_set_value() -> None:
    r = DanceRobot(DEX3)
    for side in ("left", "right"):
        mass = sum(r.m.body_mass[b] for b in r.hand_bodies[side])
        assert mass == pytest.approx(BARE_WRIST_KG + 0.71, abs=1e-6)


@needs_scene
@needs_urdf
def test_unscaled_dex3_links_equal_the_urdf() -> None:
    r = DanceRobot(Profile("dex3"))
    urdf = parse_urdf_hand_masses(URDF)
    for side in ("left", "right"):
        for link in DEX3_URDF_KG:
            if link != "palm":
                b = r.body_names.index(f"{side}_hand_{link}_link")
                assert r.m.body_mass[b] == pytest.approx(urdf[f"{side}_hand_{link}_link"], abs=1e-7)
        wrist = r.body_names.index(f"{side}_wrist_yaw_link")
        assert r.m.body_mass[wrist] == pytest.approx(
            urdf[f"{side}_wrist_yaw_link"] + urdf[f"{side}_hand_palm_link"], abs=1e-6
        )
    assert sum(DEX3_URDF_KG.values()) == pytest.approx(0.69654599, abs=1e-8)


@needs_scene
def test_every_dex3_link_collides_and_the_palm_is_its_mesh() -> None:
    r = DanceRobot(DEX3)
    for side in ("left", "right"):
        assert len(r.hand_bodies[side]) == 8
        for b in r.hand_bodies[side]:
            geoms = [g for g in range(r.m.ngeom) if r.m.geom_bodyid[g] == b]
            assert any(r.m.geom_contype[g] for g in geoms), r.body_names[b]
        palm = mujoco.mj_name2id(r.m, mujoco.mjtObj.mjOBJ_MESH, f"{side}_hand_palm_link")
        wrist = r.hand_bodies[side][0]
        assert any(
            r.m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
            and r.m.geom_dataid[g] == palm
            and r.m.geom_contype[g]
            for g in range(r.m.ngeom)
            if r.m.geom_bodyid[g] == wrist
        )


@needs_scene
def test_default_variant_is_the_same_robot_without_dex3() -> None:
    a, b = DanceRobot(DEFAULT_HAND), DanceRobot(Profile("dex3"))
    assert a.m.nu == 29 and a.m.body_mass.sum() == pytest.approx(35.1121, abs=1e-3)

    def non_hand(r: DanceRobot) -> set[str]:
        hand = {x for s in ("left", "right") for x in r.hand_bodies[s]}
        return {str(n) for i, n in enumerate(r.body_names) if i not in hand}

    assert non_hand(a) == non_hand(b) and len(non_hand(b)) >= 28  # no body lost on either side
    for name in sorted(non_hand(b)):
        i, j = b.body_names.index(name), a.body_names.index(name)
        for field in (
            "body_mass",
            "body_inertia",
            "body_ipos",
            "body_iquat",
            "body_pos",
            "body_quat",
        ):
            assert np.allclose(getattr(a.m, field)[j], getattr(b.m, field)[i], atol=1e-9), (
                name,
                field,
            )
    for k in range(29):  # the 29 body joints
        for field in ("dof_damping", "dof_armature", "dof_frictionloss"):
            assert getattr(a.m, field)[a.vadr[k]] == getattr(b.m, field)[b.vadr[k]]
        ja, jb = a.m.dof_jntid[a.vadr[k]], b.m.dof_jntid[b.vadr[k]]
        assert np.array_equal(a.m.jnt_range[ja], b.m.jnt_range[jb])
    assert np.array_equal(a.tau_lo, b.tau_lo) and np.array_equal(a.tau_hi, b.tau_hi)
    for fa, fb in zip(a.feet, b.feet, strict=True):  # same ankle_roll geoms in both variants
        ga = [g for g in range(a.m.ngeom) if a.m.geom_bodyid[g] == fa]
        gb = [g for g in range(b.m.ngeom) if b.m.geom_bodyid[g] == fb]
        assert len(ga) == len(gb) > 0
        for x, y in zip(ga, gb, strict=True):
            for field in ("geom_type", "geom_size", "geom_pos", "geom_quat", "geom_friction"):
                assert np.array_equal(getattr(a.m, field)[x], getattr(b.m, field)[y]), field


@needs_scene
def test_torque_limits_are_active_and_torque_is_not_zero() -> None:
    for p in (DEFAULT_HAND, DEX3):
        r = DanceRobot(p)
        assert (r.tau_hi > 0).all() and (r.tau_lo < 0).all()
        target = r.state()[0].copy()
        target[18] += 0.1  # left elbow
        r.step(target, n=1, band=True)
        assert abs(r.d.ctrl[r.act[18]]) > 1e-3


@needs_scene
def test_fingers_hold_open_pose() -> None:
    r = DanceRobot(DEX3_OPEN)
    target = r.state()[0].copy()
    for _ in range(100):  # 2 s
        r.step(target, n=4, band=True)
    for side, open_pose in (("left", L_OPEN), ("right", R_OPEN)):
        q = r.d.qpos[r.finger_qadr[side]]
        assert np.abs(q - open_pose).max() < 0.05, (side, q)
    for side, open_pose in (("left", L_OPEN), ("right", R_OPEN)):
        for k, adr in enumerate(r.finger_qadr[side]):
            j = int(np.flatnonzero(r.m.jnt_qposadr == adr)[0])
            lo, hi = r.m.jnt_range[j]
            assert lo <= open_pose[k] <= hi, (side, k)
    assert sum(w.number for w in r.d.warning) == 0


def test_profile_typos_are_refused() -> None:
    with pytest.raises(ValueError, match="hand_pose"):
        Profile("dex3", hand_pose="fists")  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="hand"):
        Profile("dex33")  # type: ignore[arg-type]


@needs_scene
def test_a_scene_without_the_floor_geom_is_refused(monkeypatch: pytest.MonkeyPatch) -> None:
    scene = Path(_SCENE).resolve()
    real_scene_file = sonic_dance_sim._scene_file

    @contextlib.contextmanager
    def renamed(profile: Profile) -> Iterator[Path]:
        text = scene.read_text().replace('name="floor"', 'name="ground"')
        text = text.replace('<include file="', f'<include file="{scene.parent}/')
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "scene.xml"
            path.write_text(
                text.replace("<statistic", f'<compiler meshdir="{scene.parent}/meshes"/><statistic')
            )
            yield path

    monkeypatch.setattr(sonic_dance_sim, "_scene_file", renamed)
    with pytest.raises(ValueError, match="floor"):
        DanceRobot(DEX3)
    monkeypatch.setattr(sonic_dance_sim, "_scene_file", real_scene_file)
    DanceRobot(DEX3)


def test_dex3_is_a_fist_and_dex3_open_differs_only_in_the_pose() -> None:
    assert DEX3.hand_pose == "fist" and DEX3_OPEN.hand_pose == "open"
    assert dataclasses.replace(DEX3_OPEN, hand_pose="fist") == DEX3
    assert "hand_pose" not in common_knobs(DEX3)
    assert common_knobs(DEX3) == common_knobs(DEX3_OPEN)
    assert np.array_equal(hand_target(DEX3, "left"), np.array(HAND_DEFAULT["left"]))
    assert np.array_equal(hand_target(DEX3, "right"), np.array(HAND_DEFAULT["right"]))
    assert np.array_equal(hand_target(DEX3_OPEN, "left"), L_OPEN)
    assert np.array_equal(hand_target(DEX3_OPEN, "right"), R_OPEN)


@needs_scene
def test_default_hand_cannot_hold_a_fist() -> None:
    bad = Profile("default", hand_pose="fist")
    with pytest.raises(ValueError, match="hand_pose"):
        DanceRobot(bad)
    with pytest.raises(ValueError, match="hand_pose"):
        build_model(bad)


@needs_scene
def test_fist_pose_is_inside_the_finger_joint_ranges() -> None:
    r = DanceRobot(DEX3)
    for side in ("left", "right"):
        for v, adr in zip(hand_target(DEX3, side), r.finger_qadr[side], strict=True):
            j = int(np.flatnonzero(r.m.jnt_qposadr == adr)[0])
            lo, hi = r.m.jnt_range[j]
            # the deploy's 1.75 is 100 deg rounded; the model stops at 1.74533 (0.005 rad less)
            assert lo - 0.01 <= v <= hi + 0.01, (side, adr, v, lo, hi)


@needs_scene
def test_fingers_come_to_rest_closer_to_the_fist_than_to_open() -> None:
    r = DanceRobot(DEX3)
    target = r.state()[0].copy()
    for _ in range(150):  # 3 s
        r.step(target, n=4, band=True)
    assert sum(w.number for w in r.d.warning) == 0
    for side in ("left", "right"):
        q = r.d.qpos[r.finger_qadr[side]]
        dq = r.d.qvel[r._finger_vadr[side]]
        fist, opn = hand_target(DEX3, side), hand_target(DEX3_OPEN, side)
        print(side, np.round(q, 3), "fist", fist, "max err", np.abs(q - fist).max())
        assert np.abs(dq).max() < 0.5, (side, dq)
        assert (np.abs(q - fist) <= np.abs(q - opn)).all(), (side, q)  # thumb_0: both 0.0


@needs_scene
def test_mass_override_gain_scale_and_trace() -> None:
    r = DanceRobot(
        dataclasses.replace(DEFAULT_HAND, mass_overrides={"torso_link": 9.0}, kp_scale=0.5)
    )
    assert r.m.body_mass[r.torso] == 9.0 and r.kp == pytest.approx(KP * 0.5)
    r.trace = []
    r.step(r.state()[0], n=4, band=True)
    assert len(r.trace) == 4 and r.trace[0][0].shape == (r.m.nq,)


@needs_scene
def test_trace_pose_and_contacts_are_one_instant() -> None:
    r = DanceRobot(DEX3)
    target = r.state()[0].copy()
    r.trace = []
    qpos_after = []
    for _ in range(100):
        r.step(target, n=1)
        qpos_after.append(r.d.qpos.copy())
    assert len(r.trace) == 100
    for k in (0, 50, 99):
        qpos, pairs = r.trace[k]
        assert pairs or k == 0  # the start pose hangs just above the floor: entry 0 has no contact
        d2 = mujoco.MjData(r.m)
        d2.qpos[:] = qpos
        mujoco.mj_forward(r.m, d2)
        fresh = {
            tuple(sorted((int(r.m.geom_bodyid[c.geom1]), int(r.m.geom_bodyid[c.geom2]))))
            for c in d2.contact[: d2.ncon]
        }
        assert fresh == {tuple(sorted(p)) for p in pairs}, k
    for k in range(99):
        assert np.array_equal(r.trace[k + 1][0], qpos_after[k])


@needs_scene
def test_unknown_body_and_bad_masses_fail() -> None:
    ref = DanceRobot(DEFAULT_HAND)
    before = ref.m.body_mass.copy()
    with pytest.raises(ValueError, match="torsoo_link"):
        DanceRobot(Profile("default", mass_overrides={"torsoo_link": 9.0}))
    with pytest.raises(ValueError, match="torsoo_link"):
        build_model(Profile("default", mass_overrides={"torsoo_link": 9.0}))
    assert np.array_equal(ref.m.body_mass, before)
    for bad in (0.0, float("nan"), -1.0):
        with pytest.raises(ValueError, match="torso_link"):
            DanceRobot(Profile("default", mass_overrides={"torso_link": bad}))
    for bad in (0.0, float("inf")):
        with pytest.raises(ValueError, match="hand_mass_kg"):
            DanceRobot(Profile("dex3", hand_mass_kg=bad))


@needs_scene
def test_state_is_kinematically_current_after_construction() -> None:
    for p in (DEFAULT_HAND, DEX3):
        r = DanceRobot(p)
        assert r.d.xpos[r.pelvis][2] == pytest.approx(r.d.qpos[2], abs=1e-9)
        assert r.d.xpos[r.pelvis][2] > 0.7


@needs_scene
def test_first_band_force_is_not_a_spike() -> None:
    r = DanceRobot(DEX3)
    r.step(r.state()[0].copy(), n=1, band=True)
    assert abs(r.d.qvel[2]) < 0.5


@needs_scene
def test_band_uses_the_pose_of_this_instant() -> None:
    r = DanceRobot(DEFAULT_HAND)
    target = r.state()[0].copy()
    for _ in range(20):
        r.step(target, n=1, band=True)
    d_now = copy.copy(r.d)  # refresh a copy: r.d itself keeps the stale pose of the last mj_step
    mujoco.mj_kinematics(r.m, d_now)  # type: ignore[attr-defined]
    d_live, r.d = r.d, d_now
    expected = r.band_wrench()
    r.d = d_live
    seen: list[np.ndarray] = []  # type: ignore[type-arg]
    orig = r.band_wrench

    def record() -> np.ndarray:  # type: ignore[type-arg]
        seen.append(orig())
        return seen[-1]

    r.band_wrench = record
    r.step(target, n=1, band=True)
    assert np.allclose(seen[0], expected, atol=1e-9)


@needs_scene
def test_build_model_equals_robot_model() -> None:
    for p in (DEFAULT_HAND, DEX3):
        a, b = build_model(p), DanceRobot(p).m
        for field in (
            "body_mass",
            "body_inertia",
            "body_ipos",
            "body_iquat",
            "body_subtreemass",
            "dof_M0",
            "qpos0",
        ):
            assert np.array_equal(getattr(a, field), getattr(b, field)), (p.hand, field)
        assert (a.nu, a.nq, a.opt.timestep) == (b.nu, b.nq, b.opt.timestep)


ONE = np.array([1.0, 0, 0, 0])


def quat_from_euler(roll: float, pitch: float, yaw: float) -> NDArray[np.float64]:
    cr, sr, cp, sp, cy, sy = (
        np.cos(roll / 2),
        np.sin(roll / 2),
        np.cos(pitch / 2),
        np.sin(pitch / 2),
        np.cos(yaw / 2),
        np.sin(yaw / 2),
    )
    return np.array(
        [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ]
    )


def test_anchor_identity() -> None:
    a = anchors(ONE, ONE, np.tile(ONE, (10, 1)))
    assert a.reshape(10, 6) == pytest.approx(np.tile([1, 0, 0, 1, 0, 0], (10, 1)))


def test_anchor_removes_shared_yaw() -> None:
    z90 = np.array([np.cos(np.pi / 4), 0, 0, np.sin(np.pi / 4)])
    a = anchors(z90, apply_delta_heading(z90, ONE), np.tile(ONE, (10, 1)))
    assert a.reshape(10, 6)[0] == pytest.approx([1, 0, 0, 1, 0, 0], abs=1e-9)


def test_anchor_ignores_base_roll_and_pitch() -> None:
    tilted = quat_from_euler(roll=0.2, pitch=-0.3, yaw=0.0)
    assert anchors(tilted, ONE, np.tile(ONE, (10, 1))) == pytest.approx(
        anchors(ONE, ONE, np.tile(ONE, (10, 1))), abs=1e-9
    )


def test_anchor_keeps_reference_roll_and_pitch() -> None:
    p = np.array([np.cos(0.15), 0, np.sin(0.15), 0])  # pitch 0.3 rad about y
    a = anchors(ONE, ONE, np.tile(p, (10, 1)))
    assert a.reshape(10, 6)[0, 4] == pytest.approx(-np.sin(0.3))


def _walk(
    n: int = 200,
) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.str_], NDArray[np.float64]]:
    rng = np.random.default_rng(0)
    j = np.cumsum(rng.normal(size=(n, 29)) * 0.01, axis=0)
    q = np.tile(ONE, (n, 1))
    return j, q, np.array(["play"] * n), np.arange(n, dtype=np.float64)


def test_rows_are_the_sequence_and_its_central_difference() -> None:
    j, q, phase, cursor = _walk()
    c = commanded_from_sequence(j, q, phase, cursor, fps=30.0, source="t")
    assert np.array_equal(c.rows_j[100, 3], j[115]) and np.array_equal(c.rows_j[199, 9], j[199])
    assert c.rows_v[100, 0] == pytest.approx((j[101] - j[99]) * 25)
    assert c.window_delay == 0


def test_window_too_short_is_refused() -> None:
    n = 5
    win_j = np.zeros((n, 61, 29))
    win_q = np.tile(ONE, (n, 61, 1))
    phase, cursor = np.array(["play"] * n), np.arange(n, dtype=np.float64)
    kw = {"fps": 30.0, "source": "t", "last_row": 4.0}
    with pytest.raises(ValueError):
        commanded_from_windows(win_j[:, :47], win_q[:, :47], phase, cursor, **kw)  # type: ignore[arg-type]
    commanded_from_windows(win_j[:, :48], win_q[:, :48], phase, cursor, **kw)  # type: ignore[arg-type]


@needs_models
@needs_kit
def test_tokens_of_the_224_record_are_reproduced() -> None:  # no physics
    cmd = KIT / "logs-224/badhit_test_cmd.npz"
    c = commanded_from_record(cmd, fps=30.0)
    wall = np.load(cmd, allow_pickle=False)["wall"]
    with open(KIT / "logs-224/badhit_test_state.msgpack", "rb") as fh:
        u = msgpack.Unpacker(fh, raw=False, max_buffer_size=0)
        recs = [u.unpack() for _ in range(u.read_array_header())]
    play_ticks = np.flatnonzero(c.phase == "play")
    lo, hi = int(play_ticks[0]), int(play_ticks[-1]) - 45
    t_lo, t_hi = wall[play_ticks[0]], wall[play_ticks[-1]]
    enc = SonicEncoder(MODEL_DIR / "sonic_v1_1/model_encoder.onnx")
    matched: list[int] = []
    worst = 0.0
    for t_rec, m in recs:
        if not m or not (t_lo <= t_rec <= t_hi):
            continue
        tgt = np.asarray(m["body_q_target"])
        d = np.abs(c.joints[lo : hi + 1] - tgt).max(axis=1)
        i = int(d.argmin())
        if d[i] > 1e-5:
            continue
        i += lo
        delta = apply_delta_heading(np.asarray(m["init_base_quat"]), c.quat[0])
        x = encoder_input(c, i, np.asarray(m["base_quat"]), delta)
        tok = enc.encode_rows(x[None])[0]
        err = float(np.abs(tok - np.asarray(m["token_state"])).max())
        assert np.isfinite(tok).all() and err < 1e-4, (i, err)  # max() would skip a NaN
        worst = max(worst, err)
        matched.append(i)
    print(
        f"matched records {len(matched)}, different play ticks {len(set(matched))}, worst {worst:.3g}"
    )
    assert len(set(matched)) == 1655  # different command ticks, not records


def _steady(c: Commanded) -> NDArray[np.int_]:
    """Play ticks more than 60 after the first and more than 45 before the last. In the last 45
    ticks the windows stop at the motion's final frame, while a sequence goes on into the return
    blend, so the two differ there by design."""
    play_ticks = np.flatnonzero(c.phase == "play")
    return np.arange(play_ticks[0] + 61, play_ticks[-1] - 45)


@pytest.mark.parametrize("name", ["bad_hit", "catch_long", "wave_x3"])
def test_windows_and_sequence_agree_in_steady_play(name: str) -> None:
    c = commanded(DATA / f"{name}.npz")
    s = commanded_from_sequence(c.joints, c.quat, c.phase, c.cursor, fps=c.fps, source="t")
    steady = _steady(c)
    assert np.abs(c.rows_j[steady] - s.rows_j[steady]).max() < 1e-9
    assert np.abs(c.rows_v[steady] - s.rows_v[steady]).max() < 1e-6


def _session_windows(name: str) -> tuple[list[str], list[NDArray[np.float64]]]:
    m = load_motion(DATA / f"{name}.npz")
    sess = MotionSession(MotionPlayer(m, speed=1.0, ramp_s=0.3, return_s=2.0, look=60))
    phases: list[str] = []
    wins: list[NDArray[np.float64]] = []
    for k in range(100000):
        t = sess.advance(k)
        if t.pose is None:
            break
        phases.append(sess.phase)
        wins.append(t.pose[0])
    return phases, wins


@pytest.mark.parametrize("name", ["bad_hit", "catch_long", "wave_x3"])
def test_future_frames_do_not_know_a_phase_change(name: str) -> None:
    c = commanded(DATA / f"{name}.npz")
    first_play = int(np.flatnonzero(c.session_phase == "play")[0])
    # at the session's first play tick the ten frames still come from the last hold window
    assert np.abs(c.rows_j[first_play] - c.rows_j[first_play - 1]).max() < 1e-9
    assert np.abs(c.rows_v[first_play]).max() < 1e-9
    # at the first tick after play, the frames are rows 1 + 5k of the last play window
    phases, wins = _session_windows(name)
    assert phases == c.session_phase.tolist()
    first_after = first_play + int(np.sum(c.session_phase == "play"))
    assert c.session_phase[first_after] != "play"
    assert np.array_equal(c.rows_j[first_after], wins[first_after - 1][1 + 5 * np.arange(10)])


@needs_kit
def test_dimos_sequence_and_the_224_record_sample_the_same_motion() -> None:
    a = commanded(DATA / "bad_hit.npz")
    b = commanded_from_record(KIT / "logs-224/badhit_test_cmd.npz", fps=30.0)
    pa = np.flatnonzero(a.phase == "play")
    pb = np.flatnonzero(b.phase == "play")[600:650]
    for k in range(29):
        got = np.interp(b.cursor[pb], a.cursor[pa], a.joints[pa, k])
        assert np.abs(got - b.joints[pb, k]).max() < 1e-3


@pytest.mark.parametrize("name", ["bad_hit", "catch_long", "wave_x3"])
def test_window_delay_is_a_parameter(name: str) -> None:
    one, two = commanded(DATA / f"{name}.npz"), commanded(DATA / f"{name}.npz", window_delay=2)
    assert one.window_delay == 1 and two.window_delay == 2
    steady = _steady(one)
    assert np.abs(one.rows_j[steady] - two.rows_j[steady]).max() < 1e-9
    assert np.abs(one.rows_v[steady] - two.rows_v[steady]).max() < 1e-6
    _, wins = _session_windows(name)
    k = np.arange(10)
    first = int(np.flatnonzero(one.session_phase == "play")[0])
    for t in range(first + 1, first + 21):  # the windows differ after the hold-to-play change
        assert np.array_equal(one.rows_j[t], wins[t - 1][1 + 5 * k]), t
        assert np.array_equal(two.rows_j[t], wins[t - 2][2 + 5 * k]), t
    assert (
        max(np.abs(one.rows_j[t] - two.rows_j[t]).max() for t in range(first + 1, first + 21)) > 0
    )


def _player_windows(
    motion: Path, enter: NDArray[np.float64] | None
) -> tuple[list[str], NDArray[np.float64]]:
    """The phases and pose windows of the player's own MotionPlayer and MotionSession, built as
    the player builds them with its default config."""
    cfg = SonicMotionPlayerConfig()
    player = MotionPlayer(
        load_motion(motion),
        speed=cfg.speed,
        ramp_s=cfg.ramp_s,
        return_s=cfg.return_s,
        look=cfg.look,
    )
    sess = MotionSession(
        player,
        hold_s=cfg.hold_s,
        settle_s=cfg.settle_s,
        freeze_return_s=cfg.freeze_return_s,
        enter_joints=enter if cfg.enter_blend else None,
    )
    phases: list[str] = []
    wins: list[NDArray[np.float64]] = []
    for k in range(100000):
        t = sess.advance(k)
        if t.pose is None:
            break
        phases.append(sess.phase)
        wins.append(t.pose[0])
    return phases, np.array(wins)


def _commanded_windows(
    monkeypatch: pytest.MonkeyPatch, motion: Path, **kw: object
) -> tuple[Commanded, list[str], NDArray[np.float64]]:
    """commanded(motion, **kw) and the phases and windows it built its frames from."""
    seen: dict[str, NDArray[Any]] = {}
    real = sonic_dance_sim.commanded_from_windows

    def spy(
        win_j: NDArray[np.float64],
        win_q: NDArray[np.float64],
        phase: NDArray[np.str_],
        cursor: NDArray[np.float64],
        **k: object,
    ) -> Commanded:
        seen.update(j=win_j, phase=phase)
        return real(win_j, win_q, phase, cursor, **k)  # type: ignore[arg-type]

    monkeypatch.setattr(sonic_dance_sim, "commanded_from_windows", spy)
    c = commanded(motion, **kw)  # type: ignore[arg-type]
    return c, seen["phase"].tolist(), seen["j"]


@pytest.mark.parametrize("name", ["bad_hit", "catch_long", "wave_x3"])
def test_the_hold_blends_from_the_given_joints_as_the_player_does(
    monkeypatch: pytest.MonkeyPatch, name: str
) -> None:
    motion = DATA / f"{name}.npz"
    stand = load_motion(motion).joints[0] + np.linspace(-0.3, 0.3, 29)
    c, phases, wins = _commanded_windows(monkeypatch, motion, enter_joints=stand)
    ref_phases, ref = _player_windows(motion, stand)
    hold = np.array(phases) == "hold"
    assert phases == ref_phases and hold.sum() > 50
    assert np.array_equal(wins[hold], ref[hold]) and np.array_equal(wins, ref)
    assert not np.array_equal(wins[hold], _player_windows(motion, None)[1][hold])  # a real blend
    assert c.enter_joints is not None and np.array_equal(c.enter_joints, stand)


@pytest.mark.parametrize("name", ["bad_hit", "catch_long", "wave_x3"])
def test_without_joints_the_windows_are_those_without_a_blend(
    monkeypatch: pytest.MonkeyPatch, name: str
) -> None:
    motion = DATA / f"{name}.npz"
    c, phases, wins = _commanded_windows(monkeypatch, motion)
    ref_phases, ref = _player_windows(motion, None)
    assert phases == ref_phases and wins.tobytes() == ref.tobytes()
    assert c.enter_joints is None


def test_valid_needs_the_entered_joints_to_be_the_standing_ones() -> None:
    assert ENTER_MISMATCH_MAX == 0.05
    run: dict[str, NDArray[np.generic]] = {
        "phase": np.array(["hold", "play", "planner"]),
        "cursor": np.array([np.nan, 0.0, np.nan]),
        "pelvis_z": np.full(3, 0.78),
        "tilt_deg": np.zeros(3),
        "warnings": np.array(0),
        "finger_err_free_max": np.array(0.0),
    }
    assert valid(run)  # a run without a blend (an old run, the 224 record) has no such key
    for ok in (0.0, 0.049, 0.05):
        run["enter_mismatch_rad"] = np.array(ok)
        assert valid(run), ok
    for bad in (0.051, 0.5, np.nan):
        run["enter_mismatch_rad"] = np.array(bad)
        assert not valid(run), bad


def test_commanded_bad_hit_phases() -> None:
    c = commanded(DATA / "bad_hit.npz")
    phases = list(dict.fromkeys(c.phase.tolist()))  # MotionSession's own names
    assert phases[:2] == ["hold", "play"]
    assert (c.phase == "hold").sum() == 100 + c.window_delay and c.fps == 30.0
    assert (c.session_phase == "hold").sum() == 100
    assert np.nanmax(c.cursor) == 1693.0  # 1694 rows at 50 Hz: the last row


@pytest.mark.parametrize("delay", [1, 2])
@pytest.mark.parametrize("name", ["bad_hit", "catch_long", "wave_x3"])
def test_phase_and_cursor_describe_the_supplied_frame(name: str, delay: int) -> None:
    c = commanded(DATA / f"{name}.npz", window_delay=delay)
    joints = load_motion(DATA / f"{name}.npz").joints
    last_row = len(joints) - 1.0
    play_ticks = np.flatnonzero(c.phase == "play")
    cur = c.cursor[play_ticks]
    assert np.isfinite(cur).all()
    k0 = np.minimum(np.floor(cur).astype(int), len(joints) - 1)
    k1 = np.minimum(k0 + 1, len(joints) - 1)
    ref = (1 - (cur - k0))[:, None] * joints[k0] + (cur - k0)[:, None] * joints[k1]
    err = float(np.abs(c.joints[play_ticks] - ref).max())
    print(f"{name} delay {delay}: max |joints - motion(cursor)| = {err:.3g}")
    assert err < 1e-9
    assert np.nanmax(c.cursor) == last_row and c.cursor[play_ticks[-1]] == last_row
    assert np.isnan(c.cursor[c.phase != "play"]).all()
    first = int(np.flatnonzero(c.session_phase == "play")[0])
    assert (c.phase[first : first + delay] == "hold").all()
    assert c.phase[first + delay] == "play"


@needs_kit
def test_record_cursor_is_nan_outside_play() -> None:
    c = commanded_from_record(KIT / "logs-224/badhit_test_cmd.npz", fps=30.0)
    play_ticks = c.phase == "play"
    assert play_ticks.any() and (~play_ticks).any()
    assert np.isfinite(c.cursor[play_ticks]).all() and np.isnan(c.cursor[~play_ticks]).all()


def test_wave_x3_is_50_fps() -> None:
    assert commanded(DATA / "wave_x3.npz").fps == 50.0


@needs_scene
def test_override_of_a_massless_body_is_refused() -> None:
    with pytest.raises(ValueError, match="world"):
        DanceRobot(dataclasses.replace(DEFAULT_HAND, mass_overrides={"world": 1.0}))


@needs_scene
def test_relative_scene_paths_work(monkeypatch: pytest.MonkeyPatch) -> None:
    a, b = Path(_SCENE).resolve(), Path(_SCENE29).resolve()
    common = Path(os.path.commonpath([a, b]))
    monkeypatch.chdir(common)
    monkeypatch.setenv("GEAR_SONIC_SCENE", os.path.relpath(a, common))
    monkeypatch.setenv("GEAR_SONIC_SCENE_29DOF", os.path.relpath(b, common))
    assert DanceRobot(DEFAULT_HAND).m.nu == 29


@needs_scene
@needs_models
def test_model_hashes_cover_the_included_robot_model() -> None:
    h = model_hashes(MODEL_DIR)
    assert {
        "scene_43dof.xml",
        "g1_29dof_with_hand.xml",
        "g1_29dof.xml",
        "model_encoder.onnx",
        "model_decoder.onnx",
        "planner_sonic.onnx",
    } <= set(h)
    assert all(len(v) == 64 for v in h.values())


def test_valid_accepts_nan_cursor_outside_play(tmp_path: Path) -> None:
    n = 4
    run: dict[str, NDArray[np.generic]] = {
        "t": np.arange(n),
        "phase": np.array(["hold", "play", "play", "planner"]),
        "cursor": np.array([np.nan, 0.0, 1.0, np.nan]),
        "q": np.zeros((n, 29)),
        "pelvis_z": np.full(n, 0.78),
        "tilt_deg": np.zeros(n),
        "warnings": np.array(0),
        "finger_err_max": np.array(0.36),
        "finger_err_free_max": np.array(0.19),
    }
    assert valid(run) and not fell(run)
    save_run(tmp_path / "r.npz", run)
    back = load_run(tmp_path / "r.npz")
    assert valid(back) and np.array_equal(back["q"], run["q"])
    run["q"] = run["q"].copy()
    run["q"][1, 2] = np.nan
    assert not valid(run)
    run["q"][1, 2] = 0.0
    run["finger_err_free_max"] = np.array(0.6)
    assert not valid(run)


def test_valid_needs_a_finite_cursor_in_play() -> None:
    n = 4
    run: dict[str, NDArray[np.generic]] = {
        "phase": np.array(["hold", "play", "play", "planner"]),
        "cursor": np.array([np.nan, 0.0, 1.0, np.nan]),
        "pelvis_z": np.full(n, 0.78),
        "tilt_deg": np.zeros(n),
        "warnings": np.array(0),
        "finger_err_free_max": np.array(0.0),
    }
    assert valid(run)
    for bad in (np.nan, np.inf):
        run["cursor"] = np.array([np.nan, 0.0, bad, np.nan])
        assert not valid(run)
    for bad in (0.0, np.inf):  # a number outside play is as wrong as a gap inside it
        run["cursor"] = np.array([bad, 0.0, 1.0, np.nan])
        assert not valid(run)


def _fell_run(tilt: float, z: float) -> dict[str, NDArray[np.float64]]:
    return {"pelvis_z": np.array([0.78, z]), "tilt_deg": np.array([0.0, tilt])}


def test_fell_limits_at_the_edges() -> None:
    assert FALL_TILT_DEG == 20.0 and FALL_PELVIS_Z == 0.55
    assert not fell(_fell_run(19.9, 0.78)) and fell(_fell_run(20.0, 0.78))
    assert not fell(_fell_run(0.0, 0.56)) and fell(_fell_run(0.0, 0.55))


def test_a_non_finite_value_counts_as_a_fall_and_cannot_hide_one() -> None:
    masked_tilt = {"pelvis_z": np.full(3, 0.78), "tilt_deg": np.array([0.0, 25.0, np.nan])}
    masked_z = {"pelvis_z": np.array([0.78, 0.4, np.nan]), "tilt_deg": np.zeros(3)}
    assert fell(masked_tilt) and fell(masked_z)
    for key in ("tilt_deg", "pelvis_z"):
        run = _fell_run(0.0, 0.78)
        run[key] = np.array([np.nan, np.inf])
        assert fell(run)


def test_free_finger_error_has_a_grace_after_contact() -> None:
    assert FINGER_FREE_ERR_MAX == 0.5 and FINGER_GRACE_STEPS == 40
    contact = np.zeros(100, bool)
    contact[10:13] = True
    err = np.full(100, 0.05)
    err[11] = err[30] = 0.4
    assert free_finger_error(err, contact) == pytest.approx(0.05)
    err[30], err[60] = 0.05, 0.4
    assert free_finger_error(err, contact) == pytest.approx(0.4)


def _fingers(
    thumb_err: float, index_err: float, at: int
) -> tuple[NDArray[np.float64], NDArray[np.bool_]]:
    """[100, 3] error and contact of (thumb, middle, index): the thumb touches at steps 10-12."""
    err = np.full((100, 3), 0.05)
    err[at, 0], err[at, 2] = thumb_err, index_err
    contact = np.zeros((100, 3), bool)
    contact[10:13, 0] = True
    return err, contact


def test_free_finger_error_is_per_finger() -> None:
    err, contact = _fingers(0.05, 0.6, at=11)  # the index is 0.6 off while the thumb touches
    assert free_finger_error(err, contact) == pytest.approx(0.6)
    err, contact = _fingers(0.6, 0.05, at=11)  # the touching thumb is the one that is 0.6 off
    assert free_finger_error(err, contact) == pytest.approx(0.05) and err.max() == 0.6
    err, contact = _fingers(0.6, 0.05, at=60)  # more than 40 steps after its last contact
    assert free_finger_error(err, contact) == pytest.approx(0.6)


@needs_scene
def test_finger_speed_is_kept_at_every_physics_step() -> None:
    for profile in (DEFAULT_HAND, DEX3):
        r = DanceRobot(profile)
        assert r.finger_speed_max == 0.0
        ref = DanceRobot(profile)  # the same run, one physics step at a time
        target = r.state()[0].copy()
        every_step = tick_only = 0.0
        r.step(target, n=1, band=True)  # one step off the tick grid: the peak falls between ticks
        ref.step(target, n=1, band=True)
        for i in range(20):
            target[18] = 0.6 * (i % 2)  # a moving left-elbow target
            r.step(target, n=4, band=True)
            for k in range(4):
                if ref.finger_qadr:
                    speed = max(
                        float(np.abs(ref.d.qvel[v]).max()) for v in ref._finger_vadr.values()
                    )
                    every_step = max(every_step, speed)
                    tick_only = max(tick_only, speed if k == 0 else 0.0)
                ref.step(target, n=1, band=True)
        assert r.finger_speed_max == every_step
        if profile.hand == "dex3":
            assert r.finger_speed_max > tick_only  # a 50 Hz sample would miss the peak
        else:
            assert r.finger_speed_max == 0.0


@needs_scene
@needs_models
@pytest.mark.parametrize(
    "profile", [DEFAULT_HAND, DEX3, DEX3_OPEN], ids=["default", "dex3", "dex3_open"]
)
def test_bad_hit_plays_without_fall_and_is_deterministic(
    profile: Profile, tmp_path: Path
) -> None:  # S1
    c = commanded(DATA / "bad_hit.npz")
    a, b = play(profile, c, model_dir=MODEL_DIR), play(profile, c, model_dir=MODEL_DIR)
    assert valid(a) and np.array_equal(a["qpos200"], b["qpos200"])
    assert len(a["qpos200"]) == 4 * len(a["t"])
    qadr = DanceRobot(profile).qadr
    assert np.array_equal(a["qpos"], a["qpos200"][::4])  # the state before the tick's four steps
    assert np.array_equal(a["pelvis_z"], a["qpos"][:, 2])
    robot = DanceRobot(profile)  # the contacts MuJoCo finds for each recorded pose
    d = mujoco.MjData(robot.m)
    for t, qpos in enumerate(a["qpos"]):
        d.qpos[:] = qpos
        mujoco.mj_forward(robot.m, d)
        floor = sum(1 for x in d.contact[: d.ncon] if robot.floor in (x.geom1, x.geom2))
        assert a["floor_contacts"][t] == floor, t
    assert np.array_equal(a["q"], a["qpos"][:, qadr])
    assert a["phase"].tolist()[-1] == a["session_phase"].tolist()[-1] == "planner"
    save_run(tmp_path / "r.npz", a)
    assert valid(load_run(tmp_path / "r.npz"))


@needs_scene
@needs_models
def test_a_run_enters_from_the_joints_the_robot_stands_in(tmp_path: Path) -> None:
    with np.load(DATA / "bad_hit.npz") as z:  # a short motion: the first 40 frames of bad_hit
        np.savez(tmp_path / "short.npz", **{k: z[k][:40] if z[k].ndim else z[k] for k in z.files})
    stand = standing_joints(DEX3, model_dir=MODEL_DIR)
    c = commanded(tmp_path / "short.npz", enter_joints=stand)
    run = play(DEX3, c, model_dir=MODEL_DIR)
    assert np.array_equal(run["enter_joints"], stand)
    assert float(run["enter_mismatch_rad"]) < ENTER_MISMATCH_MAX and valid(run)
