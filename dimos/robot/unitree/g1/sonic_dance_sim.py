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

"""Offline MuJoCo G1 for dance playback: the default-hand and the Dex3-hand robot variants.

Both variants come from scene_43dof.xml (GEAR_SONIC_SCENE). The default-hand variant is the same
robot without the Dex3 fingers: finger bodies, actuators and sensors removed, and the wrist link
carries the rubber hand mesh and the mass of the 29-DoF model (GEAR_SONIC_SCENE_29DOF).
"""

from __future__ import annotations

from collections.abc import Callable, Iterator, Mapping
import contextlib
import dataclasses
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
from typing import Any, Literal
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.robot.unitree.g1.imported_gestures import HAND_DEFAULT
from dimos.robot.unitree.g1.sonic_arm_reference import ISAAC_FROM_MOTOR, SonicEncoder
from dimos.robot.unitree.g1.sonic_motion_core import MotionPlayer, MotionSession, load_motion
from dimos.robot.unitree.g1.sonic_motion_player import L_OPEN, R_OPEN, SonicMotionPlayerConfig
from dimos.robot.unitree.g1.sonic_sim_peer import (
    KD,
    KP,
    Decoder,
    IdlePlanner,
    Robot,
    gravity,
    startup_on_floor,
)

# Dex3 link masses of g1_29dof_with_hand.urdf (same for both sides).
DEX3_URDF_KG = {
    "palm": 0.37283854,
    "thumb_0": 0.08623657,
    "thumb_1": 0.05885070,
    "thumb_2": 0.02030626,
    "middle_0": 0.05885070,
    "middle_1": 0.02030626,
    "index_0": 0.05885070,
    "index_1": 0.02030626,
}
BARE_WRIST_KG = 0.08457647
_FINGERS = [k for k in DEX3_URDF_KG if k != "palm"]  # the native dex3_hands.hpp joint order
_SIDES = ("left", "right")
# the fingers of one hand, as indices into _FINGERS (joints and links go together)
_FINGER_GROUPS = {"thumb": (0, 1, 2), "middle": (3, 4), "index": (5, 6)}
_OPEN = {"left": L_OPEN.astype(np.float64), "right": R_OPEN.astype(np.float64)}
# the deploy's default hand, same 7-joint order as _FINGERS (HAND_ORDER of imported_gestures)
_FIST = {side: np.array(HAND_DEFAULT[side], np.float64) for side in _SIDES}


@dataclasses.dataclass(frozen=True)
class Profile:
    hand: Literal["default", "dex3"]
    hand_mass_kg: float | None = None
    finger_kp: float = 1.5
    finger_kd: float = 0.1
    mass_overrides: Mapping[str, float] = dataclasses.field(default_factory=dict)
    kp_scale: float = 1.0
    kd_scale: float = 1.0
    hand_pose: Literal["open", "fist"] = "open"  # the pose the Dex3 fingers hold the whole run

    def __post_init__(self) -> None:
        if self.hand not in ("default", "dex3"):
            raise ValueError(f"hand must be 'default' or 'dex3', got {self.hand!r}")
        if self.hand_pose not in ("open", "fist"):
            raise ValueError(f"hand_pose must be 'open' or 'fist', got {self.hand_pose!r}")


DEFAULT_HAND = Profile("default")
DEX3 = Profile("dex3", hand_mass_kg=0.71, hand_pose="fist")
DEX3_OPEN = dataclasses.replace(DEX3, hand_pose="open")


def hand_target(profile: Profile, side: str) -> NDArray[np.float64]:
    """The finger joint target [7] of one side, in _FINGERS order."""
    return _FIST[side] if profile.hand_pose == "fist" else _OPEN[side]


def _env_path(name: str) -> Path:
    value = os.environ.get(name)
    if not value or not Path(value).is_file():
        raise ValueError(f"{name} must point at an existing file, got {value!r}")
    return Path(value).resolve()


@contextlib.contextmanager
def _scene_file(profile: Profile) -> Iterator[Path]:
    """The scene path to load; the default variant is written to a temporary XML first."""
    scene = _env_path("GEAR_SONIC_SCENE")
    if profile.hand == "dex3":
        yield scene
        return
    ref_path = _env_path("GEAR_SONIC_SCENE_29DOF")
    ref_spec = mujoco.MjSpec.from_file(str(ref_path))
    mesh_dir = ref_path.parent / ref_spec.meshdir
    ref = ref_spec.compile()
    spec = mujoco.MjSpec.from_file(str(scene))
    spec.meshdir = str(scene.parent / spec.meshdir)  # absolute: the XML is written elsewhere
    for a in list(spec.actuators):
        if "_hand_" in a.name:
            spec.delete(a)
    for s in list(spec.sensors):
        if "_hand_" in s.name:
            spec.delete(s)
    for b in list(spec.bodies):
        if "_hand_" in b.name and b.name.endswith("_0_link"):
            spec.delete(b)  # takes the finger's child link with it
    for side in _SIDES:
        wrist = spec.body(f"{side}_wrist_yaw_link")
        for g in list(wrist.geoms):
            if "palm" in (g.meshname or ""):
                spec.delete(g)
        spec.add_mesh(name=f"{side}_rubber_hand", file=str(mesh_dir / f"{side}_rubber_hand.STL"))
        wrist.add_geom(
            type=mujoco.mjtGeom.mjGEOM_MESH,
            meshname=f"{side}_rubber_hand",
            pos=[0.0415, 0.003 if side == "left" else -0.003, 0],
        )
        r = _body(ref, f"{side}_wrist_yaw_link")
        wrist.mass = float(ref.body_mass[r])
        wrist.ipos = ref.body_ipos[r]
        wrist.iquat = ref.body_iquat[r]
        wrist.inertia = ref.body_inertia[r]
        wrist.explicitinertial = True
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "g1_default_hand.xml"
        path.write_text(spec.to_xml())
        yield path


def _body(m: mujoco.MjModel, name: str) -> int:
    b = int(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name))
    if b < 0:  # a negative id would silently index the last body
        raise ValueError(f"unknown body {name!r}")
    return b


def _joint(m: mujoco.MjModel, name: str) -> int:
    j = int(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name))
    if j < 0:
        raise ValueError(f"unknown joint {name!r}")
    return j


def _check_mass(field: str, kg: float) -> None:
    if not (math.isfinite(kg) and kg > 0):
        raise ValueError(f"{field} must be finite and > 0, got {kg}")


def _scale_body(m: mujoco.MjModel, b: int, mass: float) -> None:
    m.body_inertia[b] *= mass / m.body_mass[b]
    m.body_mass[b] = mass


def _edit_masses(m: mujoco.MjModel, profile: Profile) -> None:
    """Applies the profile's masses (all names and values are checked before any edit).

    The link that joins the wrist and the palm gets its inertia scaled by the ratio of the total
    masses; its centre of mass and principal axes are kept.
    """
    if profile.hand == "default" and profile.hand_pose == "fist":
        raise ValueError("hand_pose 'fist' needs the dex3 hand: the default hand has no fingers")
    if profile.hand_mass_kg is not None:
        _check_mass("hand_mass_kg", profile.hand_mass_kg)
    for name, kg in profile.mass_overrides.items():
        b = _body(m, name)
        if not m.body_mass[b] > 0:  # scaling its inertia would divide by zero
            raise ValueError(f"mass_overrides[{name!r}]: the body has no mass in the model")
        _check_mass(f"mass_overrides[{name!r}]", kg)
    if profile.hand == "dex3":
        s = (
            1.0
            if profile.hand_mass_kg is None
            else profile.hand_mass_kg / sum(DEX3_URDF_KG.values())
        )
        for side in _SIDES:
            for link in _FINGERS:
                b = _body(m, f"{side}_hand_{link}_link")
                _scale_body(m, b, m.body_mass[b] * s)
            wrist = _body(m, f"{side}_wrist_yaw_link")
            _scale_body(m, wrist, BARE_WRIST_KG + DEX3_URDF_KG["palm"] * s)
    for name, kg in profile.mass_overrides.items():
        _scale_body(m, _body(m, name), kg)


def build_model(profile: Profile) -> mujoco.MjModel:
    with _scene_file(profile) as path:
        m = mujoco.MjModel.from_xml_path(str(path))
    m.opt.timestep = 0.005
    _edit_masses(m, profile)
    mujoco.mj_setConst(m, mujoco.MjData(m))  # type: ignore[attr-defined]
    return m


class DanceRobot(Robot):
    """Robot with a hand variant, per-joint torque limits, a Dex3 finger PD and a physics trace."""

    def __init__(self, profile: Profile) -> None:
        with _scene_file(profile) as path:
            super().__init__(path)
        for name, i in (
            ("floor", self.floor),
            ("pelvis", self.pelvis),
            ("torso_link", self.torso),
            ("left_ankle_roll_link", self.feet[0]),
            ("right_ankle_roll_link", self.feet[1]),
        ):
            if i < 0:  # the inherited lookup leaves -1, which would silently index the last element
                raise ValueError(f"the scene has no {name!r}")
        self.profile = profile
        _edit_masses(self.m, profile)
        mujoco.mj_setConst(self.m, self.d)  # type: ignore[attr-defined]
        mujoco.mj_resetData(self.m, self.d)  # type: ignore[attr-defined]
        mujoco.mj_forward(self.m, self.d)  # xpos / xmat belong to the start pose
        self.kp = KP * profile.kp_scale
        self.kd = KD * profile.kd_scale
        self.tau_lo, self.tau_hi = (np.zeros(29), np.zeros(29))
        for k in range(29):
            a, j = self.act[k], self.m.dof_jntid[self.vadr[k]]
            if self.m.actuator_ctrllimited[a]:
                lo, hi = self.m.actuator_ctrlrange[a]
            elif self.m.jnt_actfrclimited[j]:
                lo, hi = self.m.jnt_actfrcrange[j]
            else:
                raise ValueError(
                    f"joint {k} has neither an actuator control range nor a force range"
                )
            self.tau_lo[k], self.tau_hi[k] = lo, hi
        self.hand_bodies: dict[str, list[int]] = {
            side: [_body(self.m, f"{side}_wrist_yaw_link")]
            + (
                [_body(self.m, f"{side}_hand_{f}_link") for f in _FINGERS]
                if profile.hand == "dex3"
                else []
            )
            for side in _SIDES
        }
        self.finger_qadr: dict[str, NDArray[np.int_]] = {}
        self._finger_vadr: dict[str, NDArray[np.int_]] = {}
        self._finger_act: dict[str, NDArray[np.int_]] = {}
        if profile.hand == "dex3":
            act_of = {int(self.m.actuator_trnid[a, 0]): a for a in range(self.m.nu)}
            for side in _SIDES:
                jid = [_joint(self.m, f"{side}_hand_{f}_joint") for f in _FINGERS]
                self.finger_qadr[side] = np.array([self.m.jnt_qposadr[j] for j in jid])
                self._finger_vadr[side] = np.array([self.m.jnt_dofadr[j] for j in jid])
                self._finger_act[side] = np.array([act_of[j] for j in jid])
        self.trace: list[tuple[NDArray[np.float64], list[tuple[int, int]]]] | None = None
        self.floor_counts: list[int] = []  # floor contacts found by each traced physics step
        self.finger_speed_max = (
            0.0  # largest finger |qvel| at any physics step since reset by the caller
        )

    def step(
        self, target_motor: NDArray[np.float64], n: int = 4, band: bool = False
    ) -> NDArray[np.float64]:
        """As Robot.step, with the profile's gains, the per-joint torque limits, a finger PD to the
        profile's hand pose on Dex3, and one trace entry per physics step (qpos before mj_step and the
        body-id pairs that this mj_step found in contact; `floor_counts` has the floor contacts)."""
        sat = np.zeros(29)
        p = self.profile
        for _ in range(n):
            if band:
                # the band reads the pose of this instant
                mujoco.mj_kinematics(self.m, self.d)  # type: ignore[attr-defined]
            self.d.xfrc_applied[self.pelvis] = self.band_wrench() if band else 0
            q, dq = self.d.qpos[self.qadr], self.d.qvel[self.vadr]
            tau = self.kp * (target_motor - q) - self.kd * dq
            sat += (tau <= self.tau_lo) | (tau >= self.tau_hi)
            self.d.ctrl[self.act] = np.clip(tau, self.tau_lo, self.tau_hi)
            for side, act in self._finger_act.items():
                fq = self.d.qpos[self.finger_qadr[side]]
                fdq = self.d.qvel[self._finger_vadr[side]]
                self.finger_speed_max = max(self.finger_speed_max, float(np.abs(fdq).max()))
                ft = p.finger_kp * (hand_target(p, side) - fq) - p.finger_kd * fdq
                lo, hi = self.m.actuator_ctrlrange[act].T
                self.d.ctrl[act] = np.clip(ft, lo, hi)
            qpos = self.d.qpos.copy() if self.trace is not None else None
            self._mujoco.mj_step(self.m, self.d)
            if self.trace is not None and qpos is not None:
                c = self.d.contact[: self.d.ncon]
                bodies = np.sort(
                    np.stack([self.m.geom_bodyid[c.geom1], self.m.geom_bodyid[c.geom2]], axis=1)
                )
                pairs = sorted({(int(a), int(b)) for a, b in bodies})
                self.trace.append((qpos, pairs))
                self.floor_counts.append(self.floor_contacts())
        return sat / n


_HAND_FIELDS = {"hand", "hand_mass_kg", "finger_kp", "finger_kd", "hand_pose"}


def common_knobs(profile: Profile) -> dict[str, Any]:
    """Every profile field that is not about the hand."""
    return {
        f.name: dict(v) if isinstance(v := getattr(profile, f.name), Mapping) else v
        for f in dataclasses.fields(profile)
        if f.name not in _HAND_FIELDS
    }


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def model_hashes(model_dir: Path) -> dict[str, str]:
    """sha256 by file name of the scenes, every file they include, and the ONNX models."""
    out: dict[str, str] = {}
    todo = [_env_path("GEAR_SONIC_SCENE"), _env_path("GEAR_SONIC_SCENE_29DOF")]
    while todo:
        path = todo.pop()
        if path.name in out:
            continue
        out[path.name] = _sha256(path)
        for inc in ET.parse(path).getroot().iter("include"):
            todo.append(path.parent / inc.get("file", ""))
    for rel in ("sonic_v1_1/model_encoder.onnx", "sonic_v1_1/model_decoder.onnx"):
        out[Path(rel).name] = _sha256(model_dir / rel)
    out["planner_sonic.onnx"] = _sha256(model_dir / "planner_sonic.onnx")
    return out


@dataclasses.dataclass(frozen=True)
class Commanded:
    """What the controller is told each 50 Hz tick: ten reference frames, 5 rows apart."""

    joints: NDArray[np.float64]  # [T, 29] motor order
    quat: NDArray[np.float64]  # [T, 4] wxyz
    rows_j: NDArray[np.float64]  # [T, 10, 29]
    rows_v: NDArray[np.float64]  # [T, 10, 29]
    rows_q: NDArray[np.float64]  # [T, 10, 4]
    phase: NDArray[np.str_]  # [T] the phase of the frame supplied at the tick (delayed)
    session_phase: NDArray[np.str_]  # [T] the session's own phase at the tick
    cursor: NDArray[np.float64]  # [T] 50 Hz motion row of the supplied frame; NaN outside play
    fps: float  # frame rate of the source motion file, not the 50 Hz tick rate
    source: str
    window_delay: int  # 0 for a sequence source
    # [29] motor order: the hold's blend into the start pose starts here; None: no blend
    enter_joints: NDArray[np.float64] | None = None


def commanded_from_windows(
    win_j: NDArray[Any],
    win_q: NDArray[Any],
    phase: NDArray[Any],
    cursor: NDArray[Any],
    *,
    fps: float,
    source: str,
    last_row: float,
    window_delay: int = 1,
) -> Commanded:
    """win_j [T, W, 29], win_q [T, W, 4]: the window made at each tick; `phase` and `cursor` are
    the session's at that tick (cursor NaN outside play); `last_row` is the motion's last row.
    The controller reads the window of `window_delay` ticks ago, so a phase change reaches the
    supplied frames late: `phase` and `cursor` are those of the frame really supplied."""
    if window_delay < 1:
        raise ValueError(f"window_delay must be >= 1, got {window_delay}")
    n, w = win_j.shape[:2]
    if w < window_delay + 47:  # the last row is window_delay + 45 and needs the next one
        raise ValueError(f"windows of {w} rows are too short for window_delay {window_delay}")
    vel = np.gradient(win_j, 1 / 50, axis=1)
    src = np.maximum(np.arange(n) - window_delay, 0)
    rows = (np.arange(n) - src)[:, None] + 5 * np.arange(10)[None]  # [T, 10]
    rj = win_j[src[:, None], rows]
    rq = win_q[src[:, None], rows]
    session_phase = np.asarray(phase)
    session_cursor = np.asarray(cursor, np.float64)
    shown = session_phase[src]
    # the window of the session's own play tick, else it ran into the clamp at the motion's end
    shown_cursor = np.where(session_phase == "play", session_cursor, last_row)
    return Commanded(
        joints=rj[:, 0],
        quat=rq[:, 0],
        rows_j=rj,
        rows_v=vel[src[:, None], rows],
        rows_q=rq,
        phase=shown,
        session_phase=session_phase,
        cursor=np.where(shown == "play", shown_cursor, np.nan),
        fps=fps,
        source=source,
        window_delay=window_delay,
    )


def commanded_from_sequence(
    joints: NDArray[Any],
    quat: NDArray[Any],
    phase: NDArray[Any],
    cursor: NDArray[Any],
    *,
    fps: float,
    source: str,
) -> Commanded:
    """For a source that has no windows: the frames are the sequence itself, ahead of the tick."""
    j, q = np.asarray(joints, np.float64), np.asarray(quat, np.float64)
    idx = np.minimum(np.arange(len(j))[:, None] + 5 * np.arange(10)[None], len(j) - 1)
    return Commanded(
        joints=j,
        quat=q,
        rows_j=j[idx],
        rows_v=np.gradient(j, 1 / 50, axis=0)[idx],
        rows_q=q[idx],
        phase=np.asarray(phase),
        session_phase=np.asarray(phase),
        cursor=np.where(np.asarray(phase) == "play", np.asarray(cursor, np.float64), np.nan),
        fps=fps,
        source=source,
        window_delay=0,
    )


def commanded(
    motion: Path, *, window_delay: int = 1, enter_joints: NDArray[np.float64] | None = None
) -> Commanded:
    """The session's pose windows for one motion, offline, with the player's default settings.
    `enter_joints` [29, motor order]: the joints the robot stands in when the session starts; with
    enter_blend on, the hold blends from them into the start pose as the player does."""
    cfg = SonicMotionPlayerConfig()
    m = load_motion(motion)
    player = MotionPlayer(
        m, speed=cfg.speed, ramp_s=cfg.ramp_s, return_s=cfg.return_s, look=cfg.look
    )
    enter = enter_joints if cfg.enter_blend else None
    session = MotionSession(
        player,
        hold_s=cfg.hold_s,
        settle_s=cfg.settle_s,
        freeze_return_s=cfg.freeze_return_s,
        enter_joints=enter,
    )
    wj, wq, phase, cursor = [], [], [], []
    for tick in range(10**6):
        before = player.cursor
        t = session.advance(tick)
        if t.pose is None:  # the handback
            break
        wj.append(t.pose[0])
        wq.append(t.pose[1])
        phase.append(session.phase)
        cursor.append(before if session.phase == "play" else np.nan)
    else:
        raise RuntimeError(f"{motion} never reached the handback")
    with np.load(motion) as z:
        fps = float(z["fps"])
    c = commanded_from_windows(
        np.array(wj),
        np.array(wq),
        np.array(phase),
        np.array(cursor),
        fps=fps,
        source=motion.name,
        last_row=len(m.joints) - 1.0,
        window_delay=window_delay,
    )
    if enter is None:
        return c
    return dataclasses.replace(c, enter_joints=np.array(enter, np.float64))


def commanded_from_record(cmd_npz: Path, *, fps: float) -> Commanded:
    """The command log of the 224 robot's run (joint_mj, quat, state, cursor per 50 Hz tick);
    `fps` is the frame rate of the motion file that was played."""
    with np.load(cmd_npz, allow_pickle=False) as z:
        return commanded_from_sequence(
            z["joint_mj"], z["quat"], z["state"], z["cursor"], fps=fps, source=cmd_npz.name
        )


def _qmul(a: NDArray[Any], b: NDArray[Any]) -> NDArray[np.float64]:
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ]
    )


def _conj(q: NDArray[Any]) -> NDArray[np.float64]:
    return np.asarray(np.asarray(q, np.float64) * np.array([1, -1, -1, -1.0]), np.float64)


def heading(q: NDArray[Any]) -> NDArray[np.float64]:
    """The yaw-only quaternion of q."""
    w, x, y, z = q
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])


def apply_delta_heading(init_base: NDArray[Any], init_ref: NDArray[Any]) -> NDArray[np.float64]:
    """The yaw that turns the reference's first heading into the robot's first heading."""
    return _qmul(heading(init_base), _conj(heading(init_ref)))


def _matrix(q: NDArray[Any]) -> NDArray[np.float64]:
    w, x, y, z = q / np.linalg.norm(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def anchors(base: NDArray[Any], delta: NDArray[Any], rows_q: NDArray[Any]) -> NDArray[np.float64]:
    """[10, 4] reference quats -> [60]: per row, the first two columns of the rotation
    conj(heading(base)) * delta * q, row-major. Only the base's yaw is used."""
    left = _conj(heading(base))
    return np.concatenate(
        [_matrix(_qmul(left, _qmul(delta, q)))[:, :2].reshape(-1) for q in rows_q]
    )


def encoder_input(
    c: Commanded, t: int, base: NDArray[Any], delta: NDArray[Any]
) -> NDArray[np.float32]:
    """The [1751] encoder input of tick t; the joint blocks are in Isaac order."""
    x = np.zeros(1751, np.float32)
    x[4:294] = c.rows_j[t][:, ISAAC_FROM_MOTOR].reshape(-1)
    x[294:584] = c.rows_v[t][:, ISAAC_FROM_MOTOR].reshape(-1)
    x[584:644] = anchors(base, delta, c.rows_q[t])
    return x


FALL_PELVIS_Z = 0.55  # m; a standing pelvis is at about 0.79 m
FALL_TILT_DEG = 20.0
# rad; an instability guard, not a pose tolerance: free fingers swing up to about 0.2 rad in a fast
# hit with the real gains
FINGER_FREE_ERR_MAX = 0.5
FINGER_GRACE_STEPS = 40  # 0.2 s of physics after a finger contact
# rad; the entered joints against the robot's joints at the first hold tick. The physics is
# deterministic, so a run that starts as the standing pose was read differs by 0; more means a
# stale or wrong standing pose, and the hold's blend was not the one the robot would make.
ENTER_MISMATCH_MAX = 0.05


def fell(run: Mapping[str, NDArray[Any]]) -> bool:
    """A non-finite tilt or height counts as a fall: a NaN must not hide one."""
    tilt, z = np.asarray(run["tilt_deg"]), np.asarray(run["pelvis_z"])
    if not (np.isfinite(tilt).all() and np.isfinite(z).all()):
        return True
    return bool(np.max(tilt) >= FALL_TILT_DEG or np.min(z) <= FALL_PELVIS_Z)


def free_finger_error(
    err: NDArray[np.float64], contact: NDArray[np.bool_], grace: int = FINGER_GRACE_STEPS
) -> float:
    """Largest err over the steps (axis 0) with no contact of the same finger (same column) in that
    step or in the `grace` steps before."""
    done = np.cumsum(contact, axis=0)
    before = np.zeros_like(done)
    before[grace + 1 :] = done[: -(grace + 1)]
    return float(err[(done - before) == 0].max(initial=0.0))


def enter_mismatched(run: Mapping[str, NDArray[Any]]) -> bool:
    """The run entered its start pose from joints the robot did not stand in (a run without a
    blend has no `enter_mismatch_rad`)."""
    return "enter_mismatch_rad" in run and not (
        float(run["enter_mismatch_rad"]) <= ENTER_MISMATCH_MAX  # also a NaN
    )


def valid(run: Mapping[str, NDArray[Any]]) -> bool:
    """Not fell, no MuJoCo warnings, free fingers within the instability guard, the blend entered
    from the joints the robot stood in, all numbers finite (the cursor is finite in play and NaN
    outside it)."""
    if (
        fell(run)
        or int(run["warnings"]) != 0
        or float(run["finger_err_free_max"]) > FINGER_FREE_ERR_MAX
        or enter_mismatched(run)
    ):
        return False
    in_play = run["phase"] == "play"
    if not (np.isfinite(run["cursor"][in_play]).all() and np.isnan(run["cursor"][~in_play]).all()):
        return False
    return all(
        np.isfinite(v).all() for k, v in run.items() if k != "cursor" and v.dtype.kind in "fc"
    )


def save_run(path: Path, run: Mapping[str, NDArray[Any]]) -> None:
    np.savez(path, **run)  # type: ignore[arg-type]


def load_run(path: Path) -> dict[str, NDArray[Any]]:
    with np.load(path, allow_pickle=False) as z:
        return {k: z[k] for k in z.files}


HANDBACK_TICKS = 100  # 2 s on the planner idle token


def _stand(
    profile: Profile, model_dir: Path
) -> tuple[
    DanceRobot,
    Decoder,
    SonicEncoder,
    Callable[[NDArray[Any]], tuple[NDArray[np.float64], NDArray[np.float64]]],
]:
    """A robot standing under SONIC's planner after the startup, and the parts that drive it."""
    robot = DanceRobot(profile)
    dec = Decoder(model_dir / "sonic_v1_1/model_decoder.onnx")
    encoder = SonicEncoder(model_dir / "sonic_v1_1/model_encoder.onnx")
    idle = IdlePlanner(model_dir / "planner_sonic.onnx")

    def idle_of(q: NDArray[Any]) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        joints, anchor = idle.final(q.astype(np.float32))
        return joints, encoder.encode(joints[None], anchor)[0]

    startup_on_floor(robot, dec, lambda q: idle_of(q)[1])
    return robot, dec, encoder, idle_of


def standing_joints(profile: Profile, *, model_dir: Path) -> NDArray[np.float64]:
    """The joints [29, motor order] the robot of `profile` stands in when play() starts the
    session: what the player reads as body_q before it builds its session."""
    return _stand(profile, model_dir)[0].state()[0]


def play(profile: Profile, c: Commanded, *, model_dir: Path) -> dict[str, NDArray[Any]]:
    """Plays the commanded sequence in physics: stand up, run the encoder and decoder at 50 Hz with
    four physics steps each, then 2 s of planner idle (the handback). Deterministic: no sleep, no
    random numbers, one ONNX thread.

    Per tick: `q`, `dq`, `qpos`, `pelvis_z`, `tilt_deg` are the state before the tick's four steps;
    `sat` is from the tick's steps; `floor_contacts` is what its first step found, i.e. for `qpos`. The finger errors are measured at 200 Hz
    from the trace, per finger (thumb, middle, index): `finger_err_free_max` leaves out the steps
    where that finger's own links touched something in that step or in the 40 steps before.
    With `c.enter_joints`: `enter_joints` and `enter_mismatch_rad`, the largest difference to the
    joints the robot has at the first hold tick."""
    robot, dec, encoder, idle_of = _stand(profile, model_dir)
    robot.trace = []
    init_base = robot.state()[2]
    delta = apply_delta_heading(init_base, c.quat[0])
    n = len(c.phase)
    keys = (
        "phase",
        "session_phase",
        "cursor",
        "cmd_joints",
        "q",
        "dq",
        "qpos",
        "pelvis_z",
        "tilt_deg",
        "sat",
    )
    rec: dict[str, list[Any]] = {k: [] for k in keys}
    robot.finger_speed_max = 0.0  # from pose mode on
    handback: tuple[NDArray[np.float64], NDArray[np.float64]] | None = None
    for t in range(n + HANDBACK_TICKS):
        q, dq, quat, gyro = robot.state()
        if t < n:
            token = encoder.encode_rows(encoder_input(c, t, quat, delta)[None])[0]
            phase, cursor, cmd = str(c.phase[t]), c.cursor[t], c.joints[t]
            session_phase = str(c.session_phase[t])
        else:
            handback = handback or idle_of(q)
            token, phase, cursor, cmd = handback[1], "planner", np.nan, handback[0]
            session_phase = phase
        qpos = robot.d.qpos.copy()  # before the tick's steps
        sat = robot.step(dec(token, q, dq, quat, gyro))
        for k, v in zip(
            rec,
            (
                phase,
                session_phase,
                cursor,
                cmd,
                q,
                dq,
                qpos,
                float(qpos[2]),
                float(np.degrees(np.arccos(np.clip(-gravity(quat)[2], -1, 1)))),
                sat,
            ),
            strict=True,
        ):
            rec[k].append(v)
    assert robot.trace is not None and len(robot.trace) == 4 * (n + HANDBACK_TICKS)
    floor_body = int(robot.m.geom_bodyid[robot.floor])
    contacts = [
        json.dumps(
            [
                [robot.body_names[a], robot.body_names[b]]
                for a, b in pairs
                if floor_body not in (a, b)
            ]
        )
        for _, pairs in robot.trace
    ]
    run: dict[str, NDArray[Any]] = {k: np.asarray(v) for k, v in rec.items()}
    run["floor_contacts"] = np.array(robot.floor_counts[::4])
    run["t"] = np.arange(n + HANDBACK_TICKS)
    run["qpos200"] = np.array([qpos for qpos, _ in robot.trace])
    run["contacts200"] = np.array(contacts)
    run["fps"] = np.array(c.fps)
    run["window_delay"] = np.array(c.window_delay)
    if c.enter_joints is not None:
        run["enter_joints"] = np.asarray(c.enter_joints, np.float64)
        run["enter_mismatch_rad"] = np.array(float(np.abs(run["q"][0] - c.enter_joints).max()))
    err_all = err_free = 0.0  # at 200 Hz, from the trace; the default profile has no fingers
    for side, qadr in robot.finger_qadr.items():
        joint_err = np.abs(run["qpos200"][:, qadr] - hand_target(profile, side))  # [steps, 7]
        bodies = [
            {robot.body_names.index(f"{side}_hand_{_FINGERS[i]}_link") for i in idx}
            for idx in _FINGER_GROUPS.values()
        ]
        err = np.stack([joint_err[:, list(idx)].max(axis=1) for idx in _FINGER_GROUPS.values()], 1)
        touch = np.array(
            [[any(a in b or c in b for a, c in p) for b in bodies] for _, p in robot.trace]
        )
        err_all = max(err_all, float(err.max()))
        err_free = max(err_free, free_finger_error(err, touch))
    run["finger_err_max"] = np.array(err_all)
    run["finger_err_free_max"] = np.array(err_free)
    run["finger_speed_max"] = np.array(robot.finger_speed_max)
    run["warnings"] = np.array(sum(int(w.number) for w in robot.d.warning))
    run["profile"] = np.array(json.dumps(dataclasses.asdict(profile)))
    run["knobs"] = np.array(json.dumps(common_knobs(profile)))
    run["hashes"] = np.array(json.dumps(model_hashes(model_dir)))
    return run
