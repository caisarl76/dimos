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

"""D2-B physics: the SONIC v1.1 encoder, decoder and a floor-standing MuJoCo G1 behind the
controller stand-in (offline; no robot).

The stand-in (controller_standin --obs-endpoint) keeps the release's input path and frame step and
PUSHes, each 50 Hz tick, what the deploy's encoder gathers: 10 future frames at step 5 of joint
positions, velocities and body quaternions. This process encodes them as the deploy's g1 mode does
(encoder_mode 0, motion_anchor_orientation_heading_10frame_step5: each frame's root rotation with
the motion's start heading aligned to the robot's, relative to the robot's heading now), decodes
with the robot's 10-tick history, and steps the physics (200 Hz, 4 substeps). Planner mode and
standby use the planner model's idle token for the pose the robot has when the planner takes over
(the real planner moves; this one holds its idle frame). It publishes g1_debug feedback with the
simulated joints (body_q, motor order), base_quat, planner_reference_active and body_q_target (the frame it follows), and logs per tick.
SIGUSR1 pushes the pelvis sideways (--push-n newtons along +y for --push-s seconds): a measured
pose away from the reference, for the takeover's deviation case. --no-hand-collision turns off the
Dex3 hand links' collisions (a diagnostic, review R13). Per tick it also logs the policy's motor
targets, each foot's floor contact, and contact pairs between the two arms' chains (wrist and hand
links) and between an arm and the body.

    physics_peer.py --obs-bind tcp://127.0.0.1:P --feedback tcp://127.0.0.1:F --model-dir M \\
        --scene scene_43dof.xml --log physics.npz
"""

import argparse
from pathlib import Path
import signal
import time
from typing import Any

import msgpack  # type: ignore[import-untyped]
import numpy as np
from numpy.typing import NDArray
import onnxruntime as ort  # type: ignore[import-untyped]
import zmq

from dimos.robot.unitree.g1.sonic_arm_reference import ISAAC_FROM_MOTOR, SonicEncoder
from dimos.robot.unitree.g1.sonic_sim_peer import (
    MOTOR_FROM_ISAAC,
    Decoder,
    IdlePlanner,
    Robot,
    gravity,
    startup_on_floor,
)

N_OBS = 627


def qmul(a: NDArray[Any], b: NDArray[Any]) -> NDArray[np.float64]:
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


def heading(q: NDArray[Any]) -> NDArray[np.float64]:
    """The yaw-only part of a (w, x, y, z) quaternion."""
    w, x, y, z = q / np.linalg.norm(q)
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.array([np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)])


def conj(q: NDArray[Any]) -> NDArray[np.float64]:
    return np.array([q[0], -q[1], -q[2], -q[3]])


def rot6(q: NDArray[Any]) -> NDArray[np.float64]:
    """First two rotation-matrix columns, row-major (the deploy's motion_anchor_ori_b)."""
    w, x, y, z = q / np.linalg.norm(q)
    m = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z)],
            [2 * (x * z - w * y), 2 * (y * z + w * x)],
        ]
    )
    return m.reshape(-1)


def main() -> None:
    a = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    a.add_argument("--obs-bind", required=True)
    a.add_argument("--feedback", required=True)
    a.add_argument("--model-dir", type=Path, required=True)
    a.add_argument("--scene", type=Path, required=True)
    a.add_argument("--log", type=Path, required=True)
    a.add_argument("--push-n", type=float, default=60.0)
    a.add_argument("--push-s", type=float, default=0.2)
    a.add_argument("--no-hand-collision", action="store_true")
    a.add_argument(
        "--cuda", action="store_true", help="run the policy on the GPU (two robots on one host)"
    )
    args = a.parse_args()

    encoder = SonicEncoder(args.model_dir / "sonic_v1_1/model_encoder.onnx")
    robot, dec = Robot(args.scene), Decoder(args.model_dir / "sonic_v1_1/model_decoder.onnx")
    if args.cuda:  # same models (the classes above checked them); no silent CPU fallback
        ort.preload_dlls()
        for owner, name, model in ((encoder, "_session", "encoder"), (dec, "s", "decoder")):
            path = args.model_dir / f"sonic_v1_1/model_{model}.onnx"
            session = ort.InferenceSession(str(path), providers=["CUDAExecutionProvider"])
            if session.get_providers()[0] != "CUDAExecutionProvider":
                raise RuntimeError("no CUDA for the policy")
            session.disable_fallback()  # a CUDA error later fails the run, not a silent CPU retry
            setattr(owner, name, session)
    m = robot.m
    names = [str(n) for n in robot.body_names]
    side = {b: n.split("_")[0] for b, n in enumerate(names) if n.startswith(("left_", "right_"))}
    arm = {
        b
        for b, n in enumerate(names)
        if any(k in n for k in ("shoulder", "elbow", "wrist", "hand"))
    }
    hand = {b for b, n in enumerate(names) if "_hand_" in n}
    if args.no_hand_collision:
        for g in range(m.ngeom):
            if m.geom_bodyid[g] in hand:
                m.geom_contype[g] = m.geom_conaffinity[g] = 0
    foot_geoms = [{g for g in range(m.ngeom) if m.geom_bodyid[g] == f} for f in robot.feet]

    def contact_log() -> tuple[list[bool], int, int]:
        """Each foot on the floor; arm-arm contact pairs; arm-body (not arm, not floor) pairs."""
        d = robot.d
        feet = [False, False]
        arm_arm = arm_body = 0
        for c in d.contact[: d.ncon]:
            g1, g2 = int(c.geom1), int(c.geom2)
            for k in (0, 1):
                if robot.floor in (g1, g2) and (g1 in foot_geoms[k] or g2 in foot_geoms[k]):
                    feet[k] = True
            a, b = int(m.geom_bodyid[g1]), int(m.geom_bodyid[g2])
            if a in arm and b in arm and side.get(a) != side.get(b):
                arm_arm += 1
            elif (a in arm) != (b in arm) and robot.floor not in (g1, g2):
                arm_body += 1
        return feet, arm_arm, arm_body

    planner = IdlePlanner(args.model_dir / "planner_sonic.onnx")

    def planner_token_of(q: NDArray[Any]) -> NDArray[np.float64]:
        joints, anchor = planner.final(q.astype(np.float32))
        return encoder.encode(joints[None], anchor)[0]

    token, info = startup_on_floor(robot, dec, planner_token_of)
    planner_token = token

    ctx = zmq.Context()
    pull, pub = ctx.socket(zmq.PULL), ctx.socket(zmq.PUB)
    for s in (pull, pub):
        s.setsockopt(zmq.LINGER, 0)
    pull.bind(args.obs_bind)
    pub.bind(args.feedback)
    print(f"ready {info}", flush=True)

    stop: list[bool] = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(True))
    push = [0]  # ticks of push left
    signal.signal(signal.SIGUSR1, lambda *_: push.__setitem__(0, round(args.push_s * 50)))
    force = np.array([0.0, args.push_n, 0.0, 0.0, 0.0, 0.0])
    robot.band_wrench = lambda: force
    log: dict[str, list[Any]] = {
        k: []
        for k in (
            *("t", "flag", "motion", "frame", "held", "q", "dq", "ref_q", "pelvis_z", "tilt"),
            *(
                "contacts",
                "feet_xy_yaw",
                "pelvis_xy",
                "sat",
                "tick_ms",
                "backlog",
                "push",
                "bq0",
                "jp0",
                "target",
                "foot_contact",
                "arm_arm",
                "arm_body",
            ),
        )
    }
    x = np.zeros((1, 1751), np.float32)
    init_base = init_ref = None
    pending_reinit = False
    was_motion = False
    index = 0
    try:
        while not stop:
            if not pull.poll(500):
                continue
            o = np.frombuffer(pull.recv(), "<f8")
            started = time.monotonic()
            backlog = 0
            while pull.poll(0):  # behind real time: count it, still step every tick in order
                backlog += 1
                break
            flag, play, frame, steps, held, reinit, motion = o[:7]
            jp, jv = o[7:297].reshape(10, 29), o[297:587].reshape(10, 29)
            bq = o[587:627].reshape(10, 4)
            q, dq, quat, gyro = robot.state()
            pending_reinit |= bool(reinit)
            # The merged sequence's first tick can be all zeros (nothing decoded into it yet): no
            # motion for the encoder; the heading re-init waits for the first real row.
            valid = bool(motion and not flag and np.linalg.norm(bq) > 0.5 * np.sqrt(10))
            if valid:
                if pending_reinit or init_base is None:  # UpdateHeadingState
                    pending_reinit = False
                    init_base, init_ref = quat.copy(), bq[0].copy()
                if frame == 0:
                    init_ref = bq[0].copy()
                apply = qmul(heading(init_base), conj(heading(init_ref)))
                left = conj(heading(quat))
                x[0, 4:294] = jp.reshape(-1)
                x[0, 294:584] = jv.reshape(-1)
                x[0, 584:644] = np.concatenate([rot6(qmul(left, qmul(apply, b))) for b in bq])
                token = np.asarray(encoder._session.run(None, {"obs_dict": x})[0][0], np.float64)
                was_motion = True
            else:
                if was_motion:  # the planner starts from the pose the robot has now
                    planner_token = planner_token_of(q)
                    was_motion = False
                token = planner_token
            pushing = push[0] > 0
            push[0] -= pushing
            target = dec(token, q, dq, quat, gyro)
            sat = robot.step(target, band=pushing)
            q2, dq2, quat2, _ = robot.state()
            index += 1
            fb: dict[str, Any] = {
                "index": index,
                "planner_reference_active": [int(flag)],
                "body_q": q2.tolist(),
                "base_quat": quat2.tolist(),
            }
            if valid:  # the frame the encoder follows, as the deploy's body_q_target (motor order)
                followed = np.empty(29)
                followed[ISAAC_FROM_MOTOR] = jp[0]
                fb["body_q_target"] = followed.tolist()
            pub.send(b"g1_debug" + msgpack.packb(fb))
            body = robot.body_log()
            log["t"].append(started)
            log["flag"].append(int(flag))
            log["motion"].append(valid)
            log["frame"].append(int(frame))
            log["held"].append(bool(held))
            log["q"].append(q2)
            log["dq"].append(dq2)
            log["ref_q"].append(jp[0][MOTOR_FROM_ISAAC] if valid else np.full(29, np.nan))
            log["pelvis_z"].append(float(robot.d.xpos[robot.pelvis, 2]))
            log["tilt"].append(float(np.degrees(np.arccos(np.clip(-gravity(quat2)[2], -1, 1)))))
            log["contacts"].append(robot.floor_contacts())
            log["feet_xy_yaw"].append(body["feet_xy_yaw"])
            log["pelvis_xy"].append(body["pelvis_xy"])
            log["sat"].append(float(sat.max()))
            log["tick_ms"].append((time.monotonic() - started) * 1000)
            log["backlog"].append(backlog)
            log["push"].append(pushing)
            log["bq0"].append(bq[0].copy())
            log["jp0"].append(jp[0].copy())
            log["target"].append(target)
            feet_c, arm_arm, arm_body = contact_log()
            log["foot_contact"].append(feet_c)
            log["arm_arm"].append(arm_arm)
            log["arm_body"].append(arm_body)
    finally:
        np.savez(args.log, **{k: np.asarray(v) for k, v in log.items()})
        print(f"wrote {args.log}", flush=True)
        pull.close()
        pub.close()
        ctx.term()


if __name__ == "__main__":
    main()
