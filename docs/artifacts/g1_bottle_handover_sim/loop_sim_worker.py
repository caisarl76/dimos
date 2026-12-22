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

# Ported from VoLoAgent docs/artifacts/g1_handover_20261026_autonomous_loop_sim/loop_sim_worker.py at d3abce5 (Apache-2.0).
# ruff: noqa
# fmt: off
"""Headless MuJoCo scene for the autonomous handover loop: box, bottle, scripted person and the rendered head camera.

SIMULATION FIXTURE ONLY; controller communication stays on loopback. Copied from g1_handover_20261021_s10_loop_sim
(itself from g1_handover_20261019_loop_sim). Changes for the 2026-10-26 autonomous loop run:
- The box restore brings the case back EMPTY (the bottle stays with the person); the person places each bottle.
- `take-bottle-N` also takes a bottle the closed hand holds (the person takes it from the hand), and removes a
  bottle standing on the case or dropped/fallen anywhere (the person clears the case).
- `no-grasp-N`: the bottle of placement N never attaches (the scripted leftover-bottle trial).
- --deadline-s defaults to 1800 s.
Changes for the DimOS port (2026-12-18, g1_bottle_handover_sim):
- geometry.py and scene.py are copied beside this file; grounded_startup.py and scene_fixture.py are still read from
  ENPIRE_RUNTIME (pinned in env.md).
- `remove-case-N`: the person takes any bottle and the case goes AWAY_M away; `remove-case-N.json` acknowledges it.
- physics.bin.gz: one fixed-size record per physics step (layout in physics-format.json): sim time, monotonic time,
  step, the 14 arm joints, the 14 Dex3 joints (native order, left then right), pelvis height, the robot bodies in
  contact with the case (bit mask over body ids) and ncon. Flushed every 0.2 s (gzip sync flush).
Copied unchanged otherwise:
- Head camera: the scene's d435_head camera (the fitted D435 mount and intrinsics, added by run_s10_loop.py),
  rendered offscreen at 640 x 480 and ~30 Hz, published as ego_view on --camera-port for the native loop.
- Bottle height: --bottle-half-height-m (the measured 15.5 cm PET body; the cap is a visual geom).
- The case is moved away when the scene loads, not at the grounded startup: it reaches the floor, unlike the
  acceptance desk, so the hanging robot's legs would swing against it.
- Box: the scene's 'desk' geoms (top at --box-height-m). They stay 3 m away during
  grounded startup and the start pre-pose. Each `box-restore-N` request brings them
  back only if the conservative arm-to-box gap is positive; box-restore-N.json
  records the result.
- Bottle grasp: a standing bottle is a fixed prop without contacts, because the
  replayed reach sweeps the hand sideways through it (the simulated pelvis turns
  more than the recorded one). It attaches to the right palm when the right hand
  closes within ATTACH_RADIUS_M of it. Opening the hand palm-up (wrist roll > PALM_UP_RAD)
  leaves it resting on the palm. Opening otherwise drops it to physics, with contacts.
- Person: `take-bottle-N` removes a palm-resting bottle; `place-bottle-N` stands a
  new bottle on the box. A bottle stands at --bottle-forward-m/--bottle-left-m in
  the robot's current pelvis heading frame (where the open-loop replay closes the
  hand), and at least at --bottle-min-x-m so it stays on the box.
- bottle-state.json is the oracle's ground truth (20 Hz). ground-truth.jsonl keeps
  the full state. box_contacts lists robot bodies in MuJoCo contact with the box;
  the shared `clearance` distance reads 0.0 falsely for some mesh/box pairs.
"""
import argparse
import gzip
import json
from pathlib import Path
import signal
import struct
import sys
import time

import mujoco
import numpy as np

from gear_sonic.data.robot_model.instantiation.g1 import instantiate_g1_robot_model
from gear_sonic.scripts.run_sim_loop import SimWrapper
from gear_sonic.utils.mujoco_sim.configs import SimLoopConfig

from geometry import closest_bounds_gap  # noqa: E402
from scene import closest_clearance  # noqa: E402

ENPIRE_RUNTIME = "/home/jihun/work/.enpire-runtime/g1-bottle-sim-20261006"
sys.path.insert(0, ENPIRE_RUNTIME)
from grounded_startup import apply_grounded_startup  # noqa: E402
from scene_fixture import configure_hand_order  # noqa: E402

DESK = ["desk_top", *(f"desk_leg_{i}" for i in range(4))]
AWAY_M = 3.0
ATTACH_RADIUS_M = 0.10
PALM_UP_RAD = 1.2
PARKED = (AWAY_M, 1.0, 0.11)  # Where the person keeps a taken bottle.
WRIST_ROLL = 26  # Motor index of right_wrist_roll_joint.
ARM_JOINTS = [f"{side}_{part}_joint" for side in ("left", "right") for part in (
    "shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")]
HAND_JOINTS = [f"{side}_hand_{part}_joint" for side in ("left", "right") for part in (
    "thumb_0", "thumb_1", "thumb_2", "index_0", "index_1", "middle_0", "middle_1")]
PHYSICS_FLUSH_S = 0.2
# right_hand_palm_link is a fixed URDF frame (right_hand_palm_joint), not a MuJoCo body.
PALM_OFFSET = np.array([0.0415, -0.003, 0.0])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--box-height-m", type=float, required=True)
    parser.add_argument("--bottle-forward-m", type=float, required=True)
    parser.add_argument("--bottle-left-m", type=float, required=True)
    parser.add_argument("--bottle-min-x-m", type=float, required=True)
    parser.add_argument("--bottle-half-height-m", type=float, default=0.10)
    parser.add_argument("--camera-port", type=int, default=11555)
    parser.add_argument("--dds-domain", type=int, default=0)
    parser.add_argument("--deadline-s", type=float, default=1800.0)
    args = parser.parse_args()
    out = args.output
    config = SimLoopConfig(interface="sim", enable_onscreen=False, enable_offscreen=False,
                           enable_real_device=False, data_collection=False)
    wbc = config.load_wbc_yaml()
    assert wbc["INTERFACE"] == "lo" and wbc["DOMAIN_ID"] == 0
    wbc["DOMAIN_ID"] = args.dds_domain  # Isolates this sim from others on lo; the deploy gets the same --dds-domain.
    wbc["ROBOT_SCENE"], wbc["ENV_NAME"] = str(args.scene), config.env_name
    sim = SimWrapper(instantiate_g1_robot_model(), config.env_name, wbc, onscreen=False, offscreen=False).sim
    env = sim.sim_env
    model, data = env.mj_model, env.mj_data
    mapping = configure_hand_order(env)
    env.camera_configs = {"ego_view": {"height": 480, "width": 640, "mjcf_name": "d435_head"}}
    env.init_renderers()  # The sim loop renders every IMAGE_DT (~30 Hz) into the publisher's shared memory.
    env.start_image_publish_subprocess(camera_port=args.camera_port)
    joint = model.joint("task_bottle_free")
    qadr, vadr = joint.qposadr[0], joint.dofadr[0]
    palm = model.body("right_wrist_yaw_link").id
    bottle_z = args.box_height_m + args.bottle_half_height_m + 0.001
    desk_geoms = {model.geom(name).id for name in DESK}
    bottle_geoms = [g for g in range(model.ngeom) if model.geom_bodyid[g] == model.jnt_bodyid[joint.id]]
    contacts = {g: (int(model.geom_contype[g]), int(model.geom_conaffinity[g])) for g in bottle_geoms}
    state = dict(automatic_resets=0, startup_resets=0, physics_steps=0)
    fixture = dict(box_away=False, bottle="on_box", rel=None, attach_distance_m=None, taken=0, placed=0,
                   grasps=0, restore_requests=0, remove_requests=0, events=[])
    applying_startup, sample_at = False, 0.0
    original_step, original_reset = env.sim_step, env.reset
    deadline = time.monotonic() + args.deadline_s

    def event(name, **fields):
        fixture["events"].append(dict(sim_time=float(data.time), event=name, **fields))

    def stop(*_):
        sim._running = False

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    def reset():
        state["startup_resets" if applying_startup else "automatic_resets"] += 1
        return original_reset()

    def set_bottle(position, quat=(1.0, 0.0, 0.0, 0.0)):
        data.qpos[qadr:qadr + 3], data.qpos[qadr + 3:qadr + 7] = position, quat
        data.qvel[vadr:vadr + 6] = 0

    def bottle_contacts(enabled):
        for g, (contype, conaffinity) in contacts.items():
            model.geom_contype[g], model.geom_conaffinity[g] = (contype, conaffinity) if enabled else (0, 0)

    def stand_bottle():
        w, x, y, z = data.qpos[3:7]
        yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        c, s = np.cos(yaw), np.sin(yaw)
        forward, left = args.bottle_forward_m, args.bottle_left_m
        fixture["home"] = np.array([max(data.qpos[0] + c * forward - s * left, args.bottle_min_x_m),
                                    data.qpos[1] + s * forward + c * left, bottle_z])
        set_bottle(fixture["home"])

    def shift_desk(dx):
        for name in DESK:
            model.geom_pos[model.geom(name).id][0] += dx

    def palm_pose():
        rotation = data.xmat[palm].reshape(3, 3).copy()
        return data.xpos[palm] + rotation @ PALM_OFFSET, rotation

    def closure():
        return float(np.abs(env.obs["right_hand_q"]).mean())

    def requests(prefix, count):
        return (out / f"{prefix}-{count + 1}").exists()

    def fixture_step():
        bottle = fixture["bottle"]
        position = data.qpos[qadr:qadr + 3].copy()
        if requests("remove-case", fixture["remove_requests"]):  # 2026-12-18: the person takes the case away
            fixture["remove_requests"] += 1
            was_away = fixture["box_away"]
            if not was_away:
                shift_desk(AWAY_M)
                fixture["box_away"] = True
            if bottle != "taken":  # the person takes the bottle too, wherever it is
                fixture["bottle"] = "taken"
                set_bottle(PARKED)
                bottle_contacts(False)
            (out / f"remove-case-{fixture['remove_requests']}.json").write_text(json.dumps(dict(
                removed=not was_away, already_away=was_away, sim_time=float(data.time), bottle_before=bottle),
                indent=2) + "\n")
            event("case_removed", removed=not was_away, bottle_before=bottle)
            return
        if fixture["box_away"]:
            if requests("box-restore", fixture["restore_requests"]):
                fixture["restore_requests"] += 1
                shift_desk(-AWAY_M)
                stand_bottle()
                mujoco.mj_forward(model, data)
                gap = closest_bounds_gap(model, data, ["desk_top"])
                restored = gap["gap_m"] > 0
                if not restored:  # Never drop the box into the arm.
                    shift_desk(AWAY_M)
                fixture["bottle"] = "taken"  # 2026-10-26: the case comes back empty; the person places bottles.
                set_bottle(PARKED)
                fixture["box_away"] = not restored
                (out / f"box-restore-{fixture['restore_requests']}.json").write_text(json.dumps(dict(
                    restored=restored, sim_time=float(data.time), box_gap=gap), indent=2) + "\n")
                event("box_restore", restored=restored, gap_m=gap["gap_m"], bottle=fixture["home"].tolist())
            return
        if bottle == "on_box":
            set_bottle(fixture["home"])
        elif bottle == "taken":
            set_bottle(PARKED)  # Contact-free, so it would otherwise fall forever.
        if bottle in ("in_hand", "on_palm"):
            origin, rotation = palm_pose()
            rel_position, rel_rotation = fixture["rel"]
            quat = np.zeros(4)
            mujoco.mju_mat2Quat(quat, (rotation @ rel_rotation).ravel())
            set_bottle(origin + rotation @ rel_position, quat)
        if bottle == "on_box" and closure() > 0.3 and not (out / f"no-grasp-{fixture['placed']}").exists():
            origin, rotation = palm_pose()
            distance = float(np.linalg.norm(position - origin))
            if distance < ATTACH_RADIUS_M:
                bottle_rotation = np.zeros(9)
                mujoco.mju_quat2Mat(bottle_rotation, data.qpos[qadr + 3:qadr + 7])
                fixture.update(bottle="in_hand", attach_distance_m=distance,
                               rel=(rotation.T @ (position - origin), rotation.T @ bottle_rotation.reshape(3, 3)))
                fixture["grasps"] += 1
                event("grasp", palm_bottle_distance_m=distance)
        elif bottle == "in_hand" and closure() < 0.2:
            roll = float(env.obs["body_q"][WRIST_ROLL])
            if roll > PALM_UP_RAD:
                fixture["bottle"] = "on_palm"
                event("release_palm_up", wrist_roll_rad=roll)
            else:
                fixture["bottle"] = "dropped"
                bottle_contacts(True)
                event("release_not_palm_up", wrist_roll_rad=roll)
        elif bottle != "taken" and requests("take-bottle", fixture["taken"]):
            fixture["taken"] += 1
            event("person_took_bottle", cycle=fixture["taken"], source=bottle, position=position.tolist())
            fixture["bottle"] = "taken"
            set_bottle(PARKED)
            bottle_contacts(False)
        elif bottle == "taken" and requests("place-bottle", fixture["placed"]):
            fixture["placed"] += 1
            fixture["bottle"] = "on_box"
            stand_bottle()
            bottle_contacts(False)
            event("person_placed_bottle", cycle=fixture["placed"], position=fixture["home"].tolist())
        elif bottle == "dropped" and position[2] < args.box_height_m - 0.05:
            fixture["bottle"] = "fallen"
            event("bottle_fell", position=position.tolist())

    def startup(sim_):
        receipt = apply_grounded_startup(sim_)
        bottle_contacts(False)
        set_bottle((AWAY_M, 0.0, bottle_z))
        mujoco.mj_forward(model, data)
        return dict(receipt, box_moved_away_m=AWAY_M)

    # The case reaches the floor: away from the start, or the hanging robot's legs swing against it before the
    # grounded startup and SONIC keeps the swung heading (plumbing-01: 18 deg, then repeated falls).
    shift_desk(AWAY_M)
    set_bottle((AWAY_M, 0.0, bottle_z))
    mujoco.mj_forward(model, data)
    fixture["box_away"] = True
    env.reset = reset
    arm_adr = np.array([model.joint(name).qposadr[0] for name in ARM_JOINTS])
    hand_adr = np.array([model.joint(name).qposadr[0] for name in HAND_JOINTS])
    words = (model.nbody + 63) // 64
    desk_mask = np.zeros(model.ngeom, bool)
    desk_mask[list(desk_geoms)] = True
    record = struct.Struct(f"<ddI14f14ff{words}QH")
    (out / "physics-format.json").write_text(json.dumps(dict(
        struct=record.format, size=record.size, fields=["sim_time", "monotonic", "physics_step", "arm_q[14]",
        "hand_q[14]", "pelvis_z", f"case_contact_bodies[{words} x uint64 bit mask, bit = body id]", "ncon"],
        arm_joints=ARM_JOINTS, hand_joints=HAND_JOINTS, bodies=[model.body(i).name for i in range(model.nbody)],
        sim_dt=float(model.opt.timestep)), indent=2) + "\n")
    physics_flush_at = 0.0

    def physics_record(physics, now):
        nonlocal physics_flush_at
        mask = [0] * words
        geoms = data.contact.geom[:data.ncon]
        if len(geoms):
            desk = desk_mask[geoms]
            one = desk[:, 0] != desk[:, 1]
            for body in model.geom_bodyid[np.where(desk[:, 0], geoms[:, 1], geoms[:, 0])[one]]:
                mask[body >> 6] |= 1 << (int(body) & 63)
        physics.write(record.pack(float(data.time), now, state["physics_steps"], *data.qpos[arm_adr],
                                  *data.qpos[hand_adr], float(data.qpos[2]), *mask, min(data.ncon, 65535)))
        if now >= physics_flush_at:
            physics_flush_at = now + PHYSICS_FLUSH_S
            physics.flush()

    with (out / "ground-truth.jsonl").open("x") as stream, gzip.open(out / "physics.bin.gz", "xb") as physics:
        def step():
            nonlocal applying_startup, sample_at
            if (out / "startup-request").exists() and state["startup_resets"] == 0:
                applying_startup = True
                try:
                    receipt = startup(sim)
                finally:
                    applying_startup = False
                (out / "startup-receipt.json").write_text(json.dumps(receipt, indent=2) + "\n")
            original_step()
            state["physics_steps"] += 1
            if (out / "startup-receipt.json").exists():
                fixture_step()
            now = time.monotonic()
            physics_record(physics, now)
            if now >= sample_at:
                sample_at = now + 0.05
                origin, _ = palm_pose()
                truth = dict(sim_time=float(data.time), received_monotonic=now, bottle=fixture["bottle"],
                             box_away=fixture["box_away"], bottle_position=data.qpos[qadr:qadr + 3].tolist(),
                             palm_position=origin.tolist(), right_hand_closure=closure(),
                             right_wrist_roll=float(env.obs["body_q"][WRIST_ROLL]),
                             grasps=fixture["grasps"], taken=fixture["taken"], placed=fixture["placed"],
                             attach_distance_m=fixture["attach_distance_m"])
                temporary = out / "bottle-state.json.tmp"
                temporary.write_text(json.dumps(truth))
                temporary.replace(out / "bottle-state.json")
                foot_contacts, box_contacts = [], []
                for contact in data.contact[:data.ncon]:
                    ids = [int(model.geom_bodyid[g]) for g in (contact.geom1, contact.geom2)]
                    names = [model.body(i).name or "" for i in ids]
                    if 0 in ids and any("ankle" in n or "foot" in n for n in names):
                        foot_contacts.append(names)
                    box = [g in desk_geoms for g in (contact.geom1, contact.geom2)]
                    if any(box) and not all(box):
                        box_contacts.append(names[box.index(False)])
                clearance = closest_clearance(model, data, [*DESK, "person_proxy_geom"])
                stream.write(json.dumps(dict(truth, qpos=data.qpos.tolist(), body_q=env.obs["body_q"].tolist(),
                    right_hand_q=env.obs["right_hand_q"].tolist(), band_enabled=bool(env.elastic_band.enable),
                    foot_floor_contacts=foot_contacts, box_contacts=sorted(set(box_contacts)), clearance=clearance, **state), allow_nan=False) + "\n")
                stream.flush()
            if now >= deadline or (out / "stop-simulator").exists():
                stop()
        env.sim_step = step
        (out / "simulator-ready.json").write_text(json.dumps(dict(interface="lo", domain_id=args.dds_domain,
            hand_mapping=mapping, headless=True, mujoco_version=mujoco.__version__,
            camera=dict(name="d435_head", key="ego_view", port=args.camera_port, image_dt=env.image_dt)), indent=2) + "\n")
        try:
            sim.start()
        finally:
            sim.close()
            (out / "simulator-result.json").write_text(json.dumps(dict(state, fixture_events=fixture["events"]),
                                                                  indent=2) + "\n")


if __name__ == "__main__":
    main()
