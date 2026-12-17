# G1 Dex3 Dance Check Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Play a G1 dance in MuJoCo physics with the SONIC policy for a default-hand robot and a Dex3 robot, report hand contacts, fix them by a small arm change, and give four results and one verdict per dance.

**Architecture:** One offline process: commanded sequence → SONIC encoder (input built as the native controller builds it) → SONIC decoder → PD → MuJoCo. Both robots are one physics model with the hands exchanged. Playback records the joint state and the contacts at 200 Hz; the contact check and the fix work on that record with `mj_geomDistance`. A profile holds every number the real robot decides.

**Tech Stack:** Python, NumPy, MuJoCo 3.10 (`MjSpec`, `mj_geomDistance`, `mj_jac`, `mj_setConst`), onnxruntime (CPU), OpenCV (`cv2.VideoWriter`) for mp4, pytest.

**Spec:** `docs/superpowers/specs/2026-12-16-g1-dex3-dance-check-design.md` (revised 2026-12-16 after review, section 11)

## Global Constraints

- Worktree `/home/jihun/work/dimos-g1-dex3-dance-check`, branch `jihun/feat/g1-dex3-dance-check`, base fork main `e2880e23de`.
- Python: no new `.venv` (on 2026-12-16 `/home` had 4.1 GB free; a dimos environment is about 12 GB). Use `PY=/home/jihun/work/dimos-g1-sonic-navigation-20261013/.venv/bin/python` read-only, always from the worktree root as `$PY -m pytest …` / `$PY -m mypy …` / `$PY -m dimos…` so that this worktree's `dimos` is imported (check once: `$PY -c "import dimos; print(dimos.__file__)"`). Never `uv sync`, `uv pip install` or `pip install` into that environment. Where this plan says `uv run X`, run `$PY -m X`.
- **No commits, no push.** Each task ends with "stage and report" (`git add` the task's files). The user commits.
- **Reviews are done with Codex** (user decision of 2026-12-16; before that the user's other session reviewed): after each task the controller runs the checks, sends the diff to Codex through the `codex:codex-rescue` agent (read-only), checks each finding against the code before acting on it, has the implementer fix the confirmed ones, and reports to the user. Implementers never dispatch reviewers.
- No change to `sonic_motion_player.py`, `sonic_motion_core.py`, `sonic_sim_peer.py`, the kit, the controller or the fleet code. Two allowed edits: `SonicEncoder.encode_rows` in `sonic_arm_reference.py` (Task 2), and the `hand_pose` option of the motion player (Task 7; user decision of 2026-12-16: the Dex3 robot dances with closed fists).
- No hardware, no SSH to a robot, no network. All runs are offline on the workstation.
- Before a physics run, check `ps` for `g1_deploy_onnx_ref` and other sims. Do not run two physics runs at once.
- The fix never touches root pose, legs, waist, `fps`, `feet_level`, `hand`, or the frame count. Arm joints only: motor indices 15-21 (left) and 22-28 (right); in `q [N, 36]` these are columns 22-28 and 29-35.
- The frame rate comes from each file's `fps` (30 for `bad_hit` and `catch_long`, 50 for `wave_x3`). No constant 30 anywhere.
- Rates: encoder and decoder 50 Hz; physics, PD, contact record and distance check 200 Hz; video and report 50 Hz.
- Dex3 hand pose in the dance: a fist, `HAND_DEFAULT` of `imported_gestures.py` (left `(0, 0, 1.75, -1.57, -1.75, -1.57, -1.75)`, right `(0, 0, -1.75, 1.57, 1.75, 1.57, 1.75)`; the deploy's default hand, already used on hardware by the gesture player). The open pose `L_OPEN` / `R_OPEN` stays for a comparison run.
- Hand contact in the policy's idle stance is ignored (user decision of 2026-12-16): it is listed in the report and is never part of a verdict or a fix.
- Numbers: Dex3 hand mass 0.71 kg. Margin at least 0.03 m (user decision of 2026-12-16: a wider gap than the first 0.02 m; 0.03 is the controller's number and a knob, `--margin`). Blend at least 0.3 s. Speed of the change at most 2.0 rad/s. Change of one joint at most 0.6 rad. At most 5 fix rounds, +0.01 m fix margin per round, each round from the original motion. Fall = tilt ≥ 20 deg or pelvis height ≤ 0.55 m.
- Run outputs go to `/mnt/data/jihun/g1-dex3-dance-check/<dance>/<case>/`, never into the repo. The repo gets code, tests, the run script and reports (md, json).
- Code style: imports at the top, type annotations, mypy strict, license header, test files named `test_*.py`.
- Paths (environment variables; tests skip when unset or missing, as in `test_sonic_arm_sim_e2e.py`):
  - `GEAR_SONIC_MODEL_DIR=~/.cache/huggingface/hub/models--nvidia--GEAR-SONIC/snapshots/9c0ff22b4ffec27c5392e8e284eb2f2df7a5b4e2` (use `sonic_v1_1/` and `planner_sonic.onnx`)
  - `GEAR_SONIC_SCENE=/home/jihun/work/GR00T-WholeBodyControl-upstream-087f9ac/gear_sonic/data/robot_model/model_data/g1/scene_43dof.xml` (the one physics model; `g1_29dof_with_hand.urdf` is in the same directory)
  - `GEAR_SONIC_SCENE_29DOF=/home/jihun/work/GR00T-WholeBodyControl-inspire-ftp-pc2-real/gear_sonic/data/robots/g1/g1_29dof.xml` (only the source of the rubber hand mesh and of the last wrist link's mass, centre of mass and inertia; it is never simulated)
  - Kit: `/mnt/data/jihun/g1-dance-kit` (`motion/bad_hit.npz`, `motion/catch_long.npz`, `test-kit/motion/wave_x3.npz`, `logs-224/`)

## Facts checked on 2026-12-16

Native controller source: `/mnt/data/jihun/dimos_dev_offload/build/sonic-grasp-runtime/source/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref`.

- The robots run `sonic_v1_1/observation_config.yaml`: encoder mode `g1` uses `motion_anchor_orientation_heading_10frame_step5` (`src/g1_deploy_onnx_ref.cpp:1762`, orientation mode 1). The snapshot's top-level `observation_config.yaml` is a different configuration; do not use it.
- Encoder input, 1751 floats: `[0:4]` mode (zeros), `[4:294]` joint positions of 10 frames, `[294:584]` joint velocities of 10 frames, `[584:644]` anchors of 10 frames; the rest is zero. Joints in IsaacLab order. The 10 frames are the current frame and every 5th frame after it, clamped to the last frame.
- Anchor of one frame: `R = matrix(conj(heading(base_quat)) * (delta * ref_quat))`, written `[R00, R01, R10, R11, R20, R21]`. `heading(q)` keeps only the yaw of `q`. `base_quat` is the measured IMU quaternion of this tick. `delta = heading(init_base_quat) * conj(heading(init_ref_quat))`; `init_base_quat` is the measured quaternion when pose mode starts, `init_ref_quat` the first reference root quaternion.
- Reproduction on the 224 record (`badhit_test_cmd.npz` + `badhit_test_state.msgpack`): for each state record, the command tick is the one whose `joint_mj` equals the record's `body_q_target` (max abs difference < 1e-5); future rows are `joint_mj[i + 5k]`; velocities are `np.gradient(joint_mj, 1 / 50, axis=0)` over the whole sequence; `base_quat` and `init_base_quat` from the same record; `init_ref_quat = quat[0]`. Result: the encoder output equals the recorded `token_state` exactly for 2011 of 2011 matched records. These are 1655 different play ticks (the play ticks with 45 play ticks after them); the rest are records outside play that repeat the first play pose. With the full base quaternion in place of its heading: 35 of 2011.
- Window handling of the controller (`include/input_interface/streamed_motion_merger.hpp`): a new window replaces all frames from its first `frame_index` on; frames before it are kept. The player numbers window `t` as `t … t + 60`. In the 224 record the played frame (`body_q_target`) is the index of the newest sent window for all 1690 play records checked. Checked: the frames the controller uses have central-difference velocities, so the current frame is not row 0 or the last row of a window. **Not checked: how many windows the controller is behind.** In steady play "window `t - 1`, rows `1 + 5k`" and "window `t - 2`, rows `2 + 5k`" give the same frames, and both reproduce the 224 tokens, also near the phase changes of that record. They differ after a phase change of the dimos player (reviewer's measurement: up to 0.7045 rad in the future joints right after the first play tick of `wave_x3`). So the delay is a named assumption, `window_delay = 1`, a parameter, and its effect on the contact result is measured in Task 6.
- Real windows against a rebuild from the commanded sequence (reviewer's measurement on `MotionSession.advance()`): largest joint difference just before hold → play 0.00062 / 0.00001 / 0.6694 rad and just before play → return 0.1000 / 0.0276 / 0.0011 rad for `bad_hit` / `catch_long` / `wave_x3`. So a normal run must keep the real windows.
- `bad_hit`: the last play cursor of `MotionSession` is 1692.0 (the motion has 1694 rows at 50 Hz).
- Repo test fixtures `dimos/robot/unitree/g1/test_data/motion_player/{bad_hit,catch_long,wave_x3}.npz` are the same files as the kit's (sha256 equal). Tests use these; they are real files in this worktree (copied from another checkout; LFS pointers otherwise).
- State record layout: one msgpack array of `[wall_time, dict]`; the dict has `body_q`, `body_dq`, `base_quat`, `init_base_quat`, `body_q_target`, `token_state`, `last_action`, `motor_torque`, `planner_reference_active` (`[0.0]` in pose mode) and more.
- `cmd.npz` `state` values: `hold` (365 ticks), `play` (1700), `ret` (101), `end` (2386).
- The 29-DoF model must not be simulated with `Robot.step()`: it has no actuator control range (`actuator_ctrlrange` is `[0, 0]`, torque limits are on the joints), so every torque would be clipped to 0. It also has joint damping 0, armature 0, friction loss 0 and four spheres per foot, against 0.05, 0.01, 0.1-0.2 and one box in the 43-DoF model.
- A default-hand variant built from the 43-DoF scene with `MjSpec` compiles: delete the `_hand_` actuators and sensors, delete the three `*_hand_*_0_link` bodies per hand, delete the palm geoms of each last wrist link, add the `{side}_rubber_hand.STL` mesh geom at `pos = [0.0415, ±0.003, 0]`, set the last wrist link's `mass`, `ipos`, `iquat`, `inertia` from the loaded 29-DoF model with `explicitinertial = True`. Result: 29 actuators, total mass 35.1121 kg (equal to the 29-DoF model), 43-DoF joint parameters and control ranges kept.
- URDF Dex3 masses per hand (kg): palm 0.37283854, thumb_0 0.08623657, thumb_1 0.05885070, thumb_2 0.02030626, middle_0 0.05885070, middle_1 0.02030626, index_0 0.05885070, index_1 0.02030626; total 0.69654599. Bare last wrist link 0.08457647. `thumb_1_link` collides as a box; all other Dex3 links collide as meshes.
- Dex3 finger command gains: `kp = 1.5`, `kd = 0.1` (`include/dex3_hands.hpp:308`). Confirm the 7-joint order against `R_OPEN` in that header.
- `SonicMotionPlayerConfig` defaults: `hold_s = 2.0`, `look = 60`, `speed = 1.0`, `ramp_s = 0.3`, `return_s = 2.0`.

## Review Focus

1. A run that is not a valid measurement (the robot fell, a solver warning, free fingers far from the open pose): a reader expects `INVALID`, not "0 stretches". (Task 4, Task 6 tests.)
2. A contact that lasts less than one 50 Hz tick: it must be found. (Task 4 test.)
3. The fix pushes the hand out of one contact and into another, or two close stretches whose blends overlap: every hand pair is a limit, overlapping stretches are solved as one, and the final blended result is checked again. (Task 5 tests.)
4. A fix that cannot reach the margin, or needs a change above 0.6 rad: `NOT_FIXED`, non-zero exit, and no file named `<name>_dex3.npz`. (Task 5, Task 6 tests.)
5. The 224 state record has gaps and its clock is not the tick clock: the fidelity measure aligns by time, searches one fixed lag, and reports lag, coverage and the longest gap. (Task 3 test.)

---

### Task 1: Profile and the two robot variants

**Files:**
- Create: `dimos/robot/unitree/g1/sonic_dance_sim.py`
- Test: `dimos/robot/unitree/g1/test_sonic_dance_sim.py`

**Interfaces:**
- Consumes: `Robot`, `KP`, `KD` from `sonic_sim_peer.py`; `R_OPEN`, `L_OPEN` from `sonic_motion_player.py`.
- Produces:
  - `@dataclass(frozen=True) class Profile`: `hand: Literal["default", "dex3"]`, `hand_mass_kg: float | None = None`, `finger_kp: float = 1.5`, `finger_kd: float = 0.1`, `mass_overrides: Mapping[str, float]` (default empty), `kp_scale: float = 1.0`, `kd_scale: float = 1.0`.
  - `DEFAULT_HAND = Profile("default")`, `DEX3 = Profile("dex3", hand_mass_kg=0.71, hand_pose="fist")`, `DEX3_OPEN = dataclasses.replace(DEX3, hand_pose="open")`. `Profile.hand_pose: Literal["open", "fist"] = "open"` (added 2026-12-16): the finger PD holds `L_OPEN` / `R_OPEN` or `HAND_DEFAULT` for the whole run, the start-up and the handback included (the player option of Task 7 sends the same pose in its planner idle message). `hand_pose` is a hand field: it is not in `common_knobs`. The finger error numbers are measured against the profile's pose. With a fist the fingers rest on the palm and on each other, so `finger_err_free_max` covers few steps; `warnings`, the finite check and `finger_speed_max` are then the signs of an unstable hand.
  - `DEX3_URDF_KG: dict[str, float]` (the eight link masses above, keys without side), `BARE_WRIST_KG = 0.08457647`.
  - `build_model(profile: Profile) -> mujoco.MjModel` (reads the two scene variables; `ValueError` naming the variable when unset or missing).
  - `class DanceRobot(Robot)`: `__init__(self, profile: Profile)`; attributes `profile`, `kp`, `kd`, `tau_lo`, `tau_hi` (`[29]`, the active torque limit per joint: the actuator control range when `actuator_ctrllimited`, else the joint's `jnt_actfrcrange` when `jnt_actfrclimited`; `ValueError` if a joint has neither), `hand_bodies: dict[str, list[int]]` (keys `"left"`, `"right"`: the last wrist link and, on Dex3, the seven finger links), `finger_qadr: dict[str, NDArray]` (Dex3 only), `trace: list[tuple[NDArray, list[tuple[int, int]]]] | None` (when a list, every physics step appends one entry for one instant: the `qpos` **before** `mj_step` and the body-id pairs of the contacts that this `mj_step` found. `mj_step` detects contacts at the state it starts from and then integrates, so `qpos` read after the call belongs to the next instant. Do not call `mj_forward` on the robot's own data to get them; that would change the run).
  - `DanceRobot.step(target_motor, n=4, band=False)`: as the parent, with `kp`, `kd`, `tau_lo`, `tau_hi`, a finger PD to the open pose in every physics step on Dex3, and the trace.

- [ ] **Step 1: Environment.** Set `PY` (Global Constraints) and check the import path. Run `$PY -m pytest dimos/robot/unitree/g1/test_sonic_motion_core.py -q`. Expected: all pass.

- [ ] **Step 2: Write the failing tests** (skip when a scene path is missing):

```python
def test_dex3_hand_mass_is_set_value():
    r = DanceRobot(DEX3)
    for side in ("left", "right"):
        assert sum(r.m.body_mass[b] for b in r.hand_bodies[side]) == pytest.approx(BARE_WRIST_KG + 0.71, abs=1e-6)

def test_unscaled_dex3_links_equal_the_urdf():
    r = DanceRobot(Profile("dex3"))
    urdf = parse_urdf_hand_masses(URDF)   # test helper, xml.etree: {link name: kg}, both hands
    for side in ("left", "right"):
        for link, kg in DEX3_URDF_KG.items():
            if link != "palm":
                b = r.body_names.index(f"{side}_hand_{link}_link")
                assert r.m.body_mass[b] == pytest.approx(urdf[f"{side}_hand_{link}_link"], abs=1e-7)
        wrist = r.body_names.index(f"{side}_wrist_yaw_link")
        assert r.m.body_mass[wrist] == pytest.approx(urdf[f"{side}_wrist_yaw_link"] + urdf[f"{side}_hand_palm_link"], abs=1e-6)
    assert sum(DEX3_URDF_KG.values()) == pytest.approx(0.69654599, abs=1e-8)

def test_every_dex3_link_collides_and_the_palm_is_its_mesh():
    r = DanceRobot(DEX3)
    for side in ("left", "right"):
        assert len(r.hand_bodies[side]) == 8
        for b in r.hand_bodies[side]:
            assert any(r.m.geom_contype[g] for g in range(r.m.ngeom) if r.m.geom_bodyid[g] == b), r.body_names[b]
        # a colliding geom of the last wrist link uses mesh "{side}_hand_palm_link"

def test_default_variant_is_the_same_robot_without_dex3():
    a, b = DanceRobot(DEFAULT_HAND), DanceRobot(Profile("dex3"))
    assert a.m.nu == 29 and a.m.body_mass.sum() == pytest.approx(35.1121, abs=1e-3)
    non_hand = lambda r: {n for i, n in enumerate(r.body_names) if i not in {x for s in ("left", "right") for x in r.hand_bodies[s]}}
    assert non_hand(a) == non_hand(b) and len(non_hand(b)) >= 28    # no body lost on either side
    for name in sorted(non_hand(b)):
        i, j = b.body_names.index(name), a.body_names.index(name)
        for field in ("body_mass", "body_inertia", "body_ipos", "body_iquat", "body_pos", "body_quat"):
            assert np.allclose(getattr(a.m, field)[j], getattr(b.m, field)[i], atol=1e-9), (name, field)
    for k in range(29):                               # the 29 body joints
        for field in ("dof_damping", "dof_armature", "dof_frictionloss"):
            assert getattr(a.m, field)[a.vadr[k]] == getattr(b.m, field)[b.vadr[k]]
        ja, jb = a.m.dof_jntid[a.vadr[k]], b.m.dof_jntid[b.vadr[k]]
        assert np.array_equal(a.m.jnt_range[ja], b.m.jnt_range[jb])
    assert np.array_equal(a.tau_lo, b.tau_lo) and np.array_equal(a.tau_hi, b.tau_hi)
    # the geoms of both ankle_roll links: same types, sizes, positions and friction

def test_torque_limits_are_active_and_torque_is_not_zero():
    for p in (DEFAULT_HAND, DEX3):
        r = DanceRobot(p)
        assert (r.tau_hi > 0).all() and (r.tau_lo < 0).all()
        target = r.state()[0].copy(); target[18] += 0.1      # left elbow
        r.step(target, n=1, band=True)
        assert abs(r.d.ctrl[r.act[18]]) > 1e-3

def test_fingers_hold_open_pose():
    # DEX3, 2 s at the start pose with the band on: every finger joint within 0.05 rad of
    # L_OPEN / R_OPEN; the open pose is inside the finger joint ranges; no MuJoCo warning

def test_mass_override_gain_scale_and_trace():
    r = DanceRobot(dataclasses.replace(DEFAULT_HAND, mass_overrides={"torso_link": 9.0}, kp_scale=0.5))
    assert r.m.body_mass[r.torso] == 9.0 and r.kp == pytest.approx(KP * 0.5)
    r.trace = []; r.step(r.state()[0], n=4, band=True)
    assert len(r.trace) == 4 and r.trace[0][0].shape == (r.m.nq,)

def test_trace_pose_and_contacts_are_one_instant():
    # DEX3 standing on the floor, 100 physics steps with the trace on (the feet touch the floor,
    # so every entry has contacts). For entries 0, 50 and 99: put the entry's qpos into a fresh
    # MjData of the same model, mj_forward, and the set of body-id pairs in contact there
    # equals the entry's pairs.
    # Also: trace[k + 1][0] equals the robot's qpos right after physics step k (the next instant).
```

- [ ] **Step 3: Run** `uv run pytest dimos/robot/unitree/g1/test_sonic_dance_sim.py -q`. Expected: FAIL (module missing).

- [ ] **Step 4: Implement.** `build_model`: the default variant by the `MjSpec` recipe in "Facts"; then set `opt.timestep = 0.005`. Mass edits on the compiled model: Dex3 factor `s = hand_mass_kg / 0.69654599`; finger links `body_mass *= s`, `body_inertia *= s`; last wrist link new mass `BARE_WRIST_KG + 0.37283854 * s`, inertia scaled by new mass / old mass; `mass_overrides` set `body_mass` and scale that body's inertia by the same ratio; then `mujoco.mj_setConst(m, d)`. `Robot.__init__` loads from a path. To reuse it without copying its body: the Dex3 variant passes the scene path; the default variant sets an absolute `meshdir` on the `MjSpec`, writes `spec.to_xml()` to a temporary file and passes that path. The mass edits and `mj_setConst` come after `super().__init__`, followed by `mj_resetData`. If the XML round trip changes the model (the equality test fails), set the parent's attributes from the compiled model in `DanceRobot.__init__` and say so in the report. Nothing changes in `sonic_sim_peer.py`.

- [ ] **Step 5: Run the tests.** Expected: PASS. `uv run mypy dimos/robot/unitree/g1/sonic_dance_sim.py`. Expected: no errors.

- [ ] **Step 6: Stage and report.** `git add` the two files. Do not commit.

---

### Task 2: Commanded sequence, encoder input, playback (stage S1)

**Files:**
- Modify: `dimos/robot/unitree/g1/sonic_dance_sim.py`, `dimos/robot/unitree/g1/sonic_arm_reference.py` (`SonicEncoder` only)
- Test: `dimos/robot/unitree/g1/test_sonic_dance_sim.py`

**Interfaces:**
- Consumes: Task 1; `load_motion`, `MotionPlayer`, `MotionSession` (`sonic_motion_core.py`; built as `sonic_motion_player.py:976` does, ticks advanced as at `:1090`); `SonicMotionPlayerConfig` (defaults only); `Decoder`, `IdlePlanner`, `startup_on_floor`, `gravity` (`sonic_sim_peer.py`); `ISAAC_FROM_MOTOR`, `SonicEncoder` (`sonic_arm_reference.py`).
- Produces:
  - `SonicEncoder.encode_rows(self, x: NDArray[np.float32]) -> NDArray[np.float64]` (`[N, 1751]` → `[N, 64]`); `encode` calls it. No behaviour change.
  - `@dataclass(frozen=True) class Commanded`: `joints [T, 29]`, `quat [T, 4]` (motor order, wxyz), `rows_j [T, 10, 29]`, `rows_v [T, 10, 29]`, `rows_q [T, 10, 4]`, `phase [T]` (str) and `cursor [T]` (50 Hz motion row; NaN outside play) of the reference frame that is supplied at the tick, `session_phase [T]` (the player's state at the tick), `fps: float` (frame rate of the motion file, not the 50 Hz tick rate), `source: str`. With `window_delay = d` the frame of tick `t` comes from window `w = max(t - d, 0)`: `phase[t] = session_phase[w]`; `cursor[t]` is the session cursor of tick `t` while the session still plays, and the motion's last row after that (the window clamps there). So the last motion row is a play frame with a cursor, not a return frame.
  - `commanded_from_windows(win_j: NDArray, win_q: NDArray, phase, cursor, *, fps: float, source: str, window_delay: int = 1) -> Commanded` (`win_j [T, W, 29]`, `win_q [T, W, 4]`; `window_delay >= 1`; `W >= window_delay + 47`, else `ValueError`: the last row used is `window_delay + 45` and its central difference needs the next row): at tick `t` the window is `w = max(t - window_delay, 0)` and the rows are `(t - w) + 5k`; `rows_v` are the same rows of `np.gradient(win_j[w], 1 / 50, axis=0)`. `joints = rows_j[:, 0]`, `quat = rows_q[:, 0]`. `Commanded` gets a field `window_delay: int` (0 for a sequence source).
  - `commanded_from_sequence(joints, quat, phase, cursor, *, fps: float, source: str) -> Commanded`: for a source that has no windows. `rows_j[t, k] = joints[min(t + 5k, T - 1)]`, `rows_q` the same from `quat`, `rows_v` the same from `np.gradient(joints, 1 / 50, axis=0)`.
  - `commanded(motion: Path, *, window_delay: int = 1) -> Commanded`: `MotionSession` offline with the config defaults (hold 2.0 s, then Play, to the end, the return and the settle; stops at the handback); keeps every tick's window and calls `commanded_from_windows`.
  - `common_knobs(profile: Profile) -> dict[str, Any]`: every `Profile` field that is not about the hand (`kp_scale`, `kd_scale`, `mass_overrides`, and any field a later calibration adds); `model_hashes(model_dir: Path) -> dict[str, str]`: sha256, keyed by file name, of `GEAR_SONIC_SCENE`, every file it names in an `<include file=…>` (the robot model `g1_29dof_with_hand.xml`; the scene file alone does not hold the dynamics), `GEAR_SONIC_SCENE_29DOF`, `sonic_v1_1/model_encoder.onnx`, `sonic_v1_1/model_decoder.onnx` and `planner_sonic.onnx`. Mesh files are not hashed.
  - Two small fixes from the Task 1 re-review, in the Task 1 code: `_env_path` returns `Path(value).resolve()` (the default-hand XML is written to another directory, so a relative path lost its meshes); a `mass_overrides` entry for a body whose model mass is not > 0 (for example `world`) is refused with `ValueError` in the check that runs before any edit (scaling its inertia divided by zero).
  - `commanded_from_record(cmd_npz: Path, *, fps: float) -> Commanded`: `joint_mj`, `quat`, `state`, `cursor` of the 224 record through `commanded_from_sequence`; `fps` is the frame rate of the motion file that was played (30 for `bad_hit`); the record itself is at 50 Hz.
  - `heading(q) -> NDArray`, `apply_delta_heading(init_base, init_ref) -> NDArray`, `anchors(base, delta, rows_q) -> NDArray` (`[10, 4]` → `[60]`), `encoder_input(c: Commanded, t: int, base: NDArray, delta: NDArray) -> NDArray[np.float32]` (`[1751]`).
  - `play(profile: Profile, c: Commanded, *, model_dir: Path) -> dict[str, NDArray[Any]]`. Per tick (`[T]`): `t`, `phase`, `cursor`, `cmd_joints`, `q`, `dq`, `qpos`, `pelvis_z`, `tilt_deg`, `sat` (`[T, 29]`), `floor_contacts`. Per physics step (`[4T]`): `qpos200`, `contacts200` (JSON string of sorted unique non-floor `[body, body]` name pairs). Scalars: `fps`, `window_delay`, `finger_err_max` (all physics steps), `finger_err_free_max` (per finger: thumb, middle, index; a finger's error counts only at physics steps where none of its own links had a contact in this step or the 40 steps, 0.2 s, before it), `finger_speed_max` (largest finger joint speed over all physics steps; all three are 0 on the default profile and are measured from the first pose-mode tick on). Per-tick arrays are the state before the tick's four physics steps: `qpos[t] == qpos200[4 t]`. `warnings` (sum of `d.warning[:].number`), `profile` (JSON string), `knobs` and `hashes` (JSON strings of `common_knobs` and `model_hashes`).
  - `fell(run) -> bool`; `valid(run) -> bool` (not fell, `warnings == 0`, `finger_err_free_max <= FINGER_FREE_ERR_MAX = 0.5`, all numeric arrays finite; `cursor` is the one exception: it is NaN outside play and must be finite on every play tick). The finger numbers are results, not a pose tolerance: measured on `bad_hit` with the real finger gains, a finger is pushed up to 0.23 rad in a contact, is up to 0.36 rad off just after one, and swings up to 0.19 rad with no contact; 0.5 rad only guards against an unstable hand model. `fell`: tilt ≥ 20 deg or pelvis height ≤ 0.55 m; `save_run(path, run)`, `load_run(path)` (`np.savez`, no pickle).

- [ ] **Step 1: Write the failing tests.** `DATA = Path(__file__).parent / "test_data/motion_player"` (repo fixtures); `KIT` is used only for `logs-224`.

```python
ONE = np.array([1.0, 0, 0, 0])

def test_anchor_identity():
    assert anchors(ONE, ONE, np.tile(ONE, (10, 1))).reshape(10, 6) == pytest.approx(np.tile([1, 0, 0, 1, 0, 0], (10, 1)))

def test_anchor_removes_shared_yaw():
    z90 = np.array([np.cos(np.pi / 4), 0, 0, np.sin(np.pi / 4)])
    a = anchors(z90, apply_delta_heading(z90, ONE), np.tile(ONE, (10, 1)))
    assert a.reshape(10, 6)[0] == pytest.approx([1, 0, 0, 1, 0, 0], abs=1e-9)

def test_anchor_ignores_base_roll_and_pitch():
    tilted = quat_from_euler(roll=0.2, pitch=-0.3, yaw=0.0)      # test helper
    assert anchors(tilted, ONE, np.tile(ONE, (10, 1))) == pytest.approx(anchors(ONE, ONE, np.tile(ONE, (10, 1))), abs=1e-9)

def test_anchor_keeps_reference_roll_and_pitch():
    p = np.array([np.cos(0.15), 0, np.sin(0.15), 0])            # pitch 0.3 rad about y
    assert anchors(ONE, ONE, np.tile(p, (10, 1))).reshape(10, 6)[0, 4] == pytest.approx(-np.sin(0.3))

def test_rows_are_the_sequence_and_its_central_difference():
    c = commanded_from_sequence(J, Q, phase, cursor, fps=30.0, source="t")   # J [200, 29] random walk
    assert np.array_equal(c.rows_j[100, 3], J[115]) and np.array_equal(c.rows_j[199, 9], J[199])
    assert c.rows_v[100, 0] == pytest.approx((J[101] - J[99]) * 25)

def test_tokens_of_the_224_record_are_reproduced():   # needs logs-224 and the encoder; no physics
    # the recipe in "Facts", limited in time: only state records whose wall time lies between
    # the first and the last play tick; each is matched to the play tick (with 45 play ticks
    # after it) whose joint_mj equals its body_q_target; encode encoder_input(c, i, base_quat, delta)
    assert unique_matched_play_ticks >= 1600      # different command ticks, not records
    assert max_abs_error < 1e-4                   # every matched record
    # the test prints both counts: matched records and different play ticks

@pytest.mark.parametrize("name", ["bad_hit", "catch_long", "wave_x3"])
def test_windows_and_sequence_agree_in_steady_play(name):
    c = commanded(DATA / f"{name}.npz")
    s = commanded_from_sequence(c.joints, c.quat, c.phase, c.cursor, fps=c.fps, source="t")
    steady = ticks of phase "play" that are more than 60 ticks after the first and before the last play tick
    assert np.abs(c.rows_j[steady] - s.rows_j[steady]).max() < 1e-9
    assert np.abs(c.rows_v[steady] - s.rows_v[steady]).max() < 1e-6

@pytest.mark.parametrize("name", ["bad_hit", "catch_long", "wave_x3"])
def test_future_frames_do_not_know_a_phase_change(name):
    c = commanded(DATA / f"{name}.npz")
    first_play = int(np.flatnonzero(c.phase == "play")[0])
    # at the first play tick the ten frames still come from the last hold window: all the hold pose
    assert np.abs(c.rows_j[first_play] - c.rows_j[first_play - 1]).max() < 1e-9
    assert np.abs(c.rows_v[first_play]).max() < 1e-9
    # at the first tick after play, the frames come from the last play window: none of them is
    # a return-blend pose; they equal that window's rows 1 + 5k (rebuild them in the test from
    # MotionSession directly)

def test_dimos_sequence_and_the_224_record_sample_the_same_motion():
    a, b = commanded(DATA / "bad_hit.npz"), commanded_from_record(KIT / "logs-224/badhit_test_cmd.npz")
    # 50 record ticks in steady play: a.joints interpolated at b's cursor equals b.joints within 1e-3 rad

@pytest.mark.parametrize("name", ["bad_hit", "catch_long", "wave_x3"])
def test_window_delay_is_a_parameter(name):
    one, two = commanded(DATA / f"{name}.npz"), commanded(DATA / f"{name}.npz", window_delay=2)
    assert one.window_delay == 1 and two.window_delay == 2
    # steady play (as in the test above): rows_j and rows_v of the two are equal within 1e-9 / 1e-6
    # at tick 5 both read window 4 / window 3: rebuild rows (1 + 5k) of window 4 and (2 + 5k) of window 3 in the test

def test_window_too_short_is_refused():
    with pytest.raises(ValueError): commanded_from_windows(win_j[:, :47], win_q[:, :47], phase, cursor, fps=30.0, source="t")
    commanded_from_windows(win_j[:, :48], win_q[:, :48], phase, cursor, fps=30.0, source="t")   # 48 rows are enough for delay 1

def test_commanded_bad_hit_phases():
    c = commanded(DATA / "bad_hit.npz")
    phases = list(dict.fromkeys(c.phase.tolist()))   # MotionSession's own names; if a natural end
    assert phases[:2] == ["hold", "play"]            # passes through other names, use the real ones
    assert (c.phase == "hold").sum() == 100 and c.fps == 30.0
    assert np.nanmax(c.cursor) == pytest.approx(1692.0, abs=0.5)   # 1694 rows at 50 Hz

def test_wave_x3_is_50_fps():
    assert commanded(DATA / "wave_x3.npz").fps == 50.0

def test_override_of_a_massless_body_is_refused():
    with pytest.raises(ValueError, match="world"): DanceRobot(dataclasses.replace(DEFAULT_HAND, mass_overrides={"world": 1.0}))

def test_relative_scene_paths_work(monkeypatch):
    # GEAR_SONIC_SCENE and GEAR_SONIC_SCENE_29DOF given relative to the current directory
    # (monkeypatch.chdir to a common parent, os.path.relpath) -> DanceRobot(DEFAULT_HAND) builds, nu == 29

def test_model_hashes_cover_the_included_robot_model():
    h = model_hashes(MODEL_DIR)
    assert {"scene_43dof.xml", "g1_29dof_with_hand.xml", "g1_29dof.xml", "model_encoder.onnx", "model_decoder.onnx", "planner_sonic.onnx"} <= set(h)
    assert all(len(v) == 64 for v in h.values())

def test_valid_accepts_nan_cursor_outside_play():
    # a run dict with cursor NaN in hold and finite everywhere else is valid; a NaN in "q" is not

@pytest.mark.slow
@pytest.mark.parametrize("profile", [DEFAULT_HAND, DEX3])
def test_bad_hit_plays_without_fall_and_is_deterministic(profile):   # S1; needs models
    c = commanded(DATA / "bad_hit.npz")
    a, b = play(profile, c, model_dir=MODEL_DIR), play(profile, c, model_dir=MODEL_DIR)
    assert valid(a) and np.array_equal(a["qpos200"], b["qpos200"])
    assert len(a["qpos200"]) == 4 * len(a["t"])
```

- [ ] **Step 2: Run them.** Expected: FAIL (names missing).

- [ ] **Step 3: Implement `encode_rows`, the quaternion helpers, the three `commanded*` functions, `encoder_input`.** Run the fast tests. `test_tokens_of_the_224_record_are_reproduced` must pass before any physics work: it proves the encoder input alone.

- [ ] **Step 4: Implement `play`.**
  1. `DanceRobot(profile)`, `Decoder`, `SonicEncoder`, `IdlePlanner` (all from `model_dir / "sonic_v1_1"` and `model_dir / "planner_sonic.onnx"`); `startup_on_floor`.
  2. Pose mode starts at tick 0: `init_base = measured quat`, `delta = apply_delta_heading(init_base, c.quat[0])`; `robot.trace = []`.
  3. Per tick `t`: read state; `token = encoder.encode_rows(encoder_input(c, t, quat, delta)[None])[0]`; `robot.step(dec(token, q, dq, quat, gyro))`; record.
  4. After the last tick: 2 s on the planner idle token (the handback), phase `"planner"`.
  No wall-clock sleep, no random numbers.

- [ ] **Step 5: Run the slow tests.** Expected: PASS. If the robot falls: the token test already clears the encoder input, so look at the decoder state order, then the torque limits, then report. Do not tune gains here.

- [ ] **Step 6: mypy, stage and report.** Report: the token test's two counts (matched records, different play ticks) and its largest error. Per profile: wall time of one `play` of `bad_hit`, pelvis height range, largest tilt, arm tracking RMS (14 arm joints, play phase, commanded against measured), torque-limit fraction per joint (the 29 values, play phase), `finger_err_max`, `finger_speed_max`, warnings, and whether the two runs were bit-equal.

---

### Task 3: Fidelity gate against the 224 record (stage S2)

**Files:**
- Create: `dimos/robot/unitree/g1/sonic_dance_fidelity.py`
- Test: `dimos/robot/unitree/g1/test_sonic_dance_fidelity.py`
- Create: `docs/artifacts/g1_dex3_dance_check_20261216/fidelity.md`, `fidelity.json`

**Interfaces:**
- Consumes: `play`, `commanded_from_record`, `DanceRobot`, `DEFAULT_HAND`, `Profile` (Tasks 1-2).
- Produces:
  - `load_states(path: Path) -> tuple[NDArray, NDArray]` (`t [M]`, `body_q [M, 29]`; entries whose dict is `None` are dropped).
  - `wrist_poses(robot: DanceRobot, q: NDArray) -> tuple[NDArray, NDArray]` (`[T, 29]` → positions `[T, 2, 3]` and rotation matrices `[T, 2, 3, 3]` of the last wrist links in the `torso_link` frame; root fixed).
  - `fingertips(dex3: DanceRobot, q: NDArray) -> NDArray` (`[T, 2, 3, 3]`: per hand the far ends of the `thumb_2`, `middle_1`, `index_1` links in the torso frame, fingers in the open pose (`DEX3_OPEN`: the longest reach, so the margin from it is the larger one); the far end of a link is the vertex of its collision mesh farthest from the link origin, found once: `mesh_vert` is in the mesh frame, so each vertex is first moved into the link frame with the geom's `geom_pos` and `geom_quat`; `dex3` is `DanceRobot(Profile("dex3"))`).
  - `fidelity(run, cmd_wall: NDArray, states: tuple[NDArray, NDArray], robot: DanceRobot, dex3: DanceRobot) -> dict[str, Any]` with `lag_s`, `coverage`, `longest_gap_s`, `wrist_pos_max_m`, `wrist_pos_rms_m`, `wrist_rot_max_deg`, `wrist_rot_rms_deg`, `fingertip_max_m`, `fingertip_rms_m` (each per hand), `fingertip_max_at_s` (per hand, motion time of the largest error), `hand_to_hand_max_m`, `warnings`, `joint_rms_rad`, `joint_max_rad` (arms and waist, per joint), `fell`, `passed`, `accepted` (always `None` here; the user's acceptance is written by hand).
  - Limits (first values, to be fixed by the user after the first numbers): `FINGERTIP_MAX_M = 0.03`, `FINGERTIP_RMS_M = 0.015`, `COVERAGE_MIN = 0.95`, `LONGEST_GAP_MAX_S = 0.2`; also no fall and `warnings == 0`.
  - `min_margin(fid: Mapping[str, Any]) -> float`: `max(MARGIN_FLOOR_M, max(fingertip_path_p99_m.values()) + 0.01)` with `MARGIN_FLOOR_M = 0.03` (changed after the first numbers, 2026-12-16: the same-time maximum failed the first limit, 0.0865 m against 0.03; the gate now uses the path error — for each measured sample the smallest fingertip distance to the simulated 200 Hz path within `PATH_WINDOW_S = 0.04` — with `FINGERTIP_PATH_RMS_M = 0.015`; the same-time numbers stay in the report; first numbers: path rms 0.012, p99 0.033, max 0.056 m, so `min_margin` = 0.043 and Task 6 runs with `--margin 0.05`).

- [ ] **Step 1: Write the failing tests** (synthetic; need the scenes only):

```python
def test_identical_trajectories_have_zero_error():
    # states == run["q"] at cmd_wall -> all errors 0, lag_s == 0, coverage == 1.0, passed

def test_known_joint_offset_is_measured():
    # +0.1 rad on left_elbow in the states -> left wrist_pos_max_m within 1 mm of the FK difference; right hand 0

def test_wrist_rotation_shows_in_the_fingertips():
    # +10 deg on left_wrist_yaw only -> left wrist_pos_max_m < 0.002, wrist_rot_max_deg == approx(10, abs=0.1),
    # left fingertip_max_m > 0.015, and passed follows the fingertip limit

def test_hand_to_hand_error():
    # +0.05 rad on both shoulder_roll joints, opposite signs -> hand_to_hand_max_m > either wrist_pos_max_m

def test_lag_is_found_and_reported():
    # states delayed by 0.06 s -> lag_s == approx(0.06, abs=0.02)

def test_gaps_are_counted_not_interpolated_over():
    # remove 0.5 s of states in play -> coverage == approx(1 - 25 / n_play, abs=0.01), longest_gap_s == approx(0.5, abs=0.04)
    # coverage below 0.95 -> passed is False

def test_fall_fails_the_gate():
    # tilt_deg 25 at one tick -> passed is False, fell is True

def test_one_long_gap_fails_even_with_enough_coverage():
    # 0.5 s of states removed in a 34 s play: coverage > 0.95 but longest_gap_s > 0.2 -> passed is False

def test_fingertip_points_are_the_far_ends():
    # each fingertip point is 0.03 to 0.07 m from its link origin, and no collision vertex of that link is farther

def test_min_margin():
    assert min_margin({"fingertip_max_m": {"left": 0.024, "right": 0.019}}) == pytest.approx(0.034)
    assert min_margin({"fingertip_max_m": {"left": 0.004, "right": 0.002}}) == 0.03
```

- [ ] **Step 2: Run.** Expected: FAIL.

- [ ] **Step 3: Implement.** Compare over the `play` phase only. A tick has a state sample when one lies within 0.03 s of its wall time (after the lag). Lag: one fixed value in ±0.2 s, step 0.01 s, with the smallest arm joint RMS.

- [ ] **Step 4: Run the tests.** Expected: PASS.

- [ ] **Step 5: Run the gate.** `play(DEFAULT_HAND, commanded_from_record(...))`, then `fidelity(...)`. Write `fidelity.json` (all numbers, the profile, `knobs` = `common_knobs(profile)`, `hashes` = `model_hashes(model_dir)`, input file hashes) and `fidelity.md` (the measures as a table, per-joint RMS for the arm joints, and one line on what this gate does not show: the tracking error of a Dex3 robot).

- [ ] **Step 6: Report the numbers; stop only on a fail.** Pass or fail, the numbers per hand, the time of the largest error, the lag, the coverage and the longest gap, the worst joint. If the gate passes with the first limits, the work goes on to Task 4 (user instruction of 2026-12-16: make the fixed motion); the user can still change the limits later, and Task 6 then runs again. If it fails: stop, change nothing in the profile, and report.

- [ ] **Step 7: Stage and report.**

---

### Task 4: Contact check (stage S3, code)

**Files:**
- Create: `dimos/robot/unitree/g1/sonic_dance_contacts.py`
- Test: `dimos/robot/unitree/g1/test_sonic_dance_contacts.py`

**Interfaces:**
- Consumes: `DanceRobot`, `fell`, `valid` (Tasks 1-2), a run dict.
- Produces:
  - `HAND_KINDS = ("left_hand-body", "right_hand-body", "left_hand-right_hand", "left_hand-right_arm", "right_hand-left_arm")`, `FLOOR_KINDS = ("left_hand-floor", "right_hand-floor")`, `DIAG_KINDS = ("left_forearm-body", "right_forearm-body")`, `KINDS = HAND_KINDS + FLOOR_KINDS + DIAG_KINDS`.
  - `groups(robot: DanceRobot) -> dict[str, list[int]]`: colliding geom ids per group: `left_hand`, `right_hand`, `body` (pelvis, waist links, torso, head, legs), `left_arm`, `right_arm` (shoulder links to the wrist pitch link), `left_forearm`, `right_forearm` (elbow link to the wrist pitch link), `floor`.
  - `@dataclass(frozen=True) class Gaps`: `dist [S, 9]` (smallest distance per kind; `0.1` when farther), `bodies [S, 9, 2]` (body ids), `points [S, 9, 6]` (nearest points, world frame). `S` is the number of physics steps.
  - `gaps(robot: DanceRobot, qpos200: NDArray) -> Gaps` (`mj_forward` per step, `mj_geomDistance` with `distmax = 0.1`).
  - `@dataclass(frozen=True) class Stretch`: `kind`, `step0`, `step1` (200 Hz, inclusive), `phase` (at the smallest gap), `frame0`, `frame1` (source frames from the cursor and the file's fps; `-1` outside play), `bodies: tuple[str, str]`, `min_gap_m`, `real_contact`.
  - `stretches(g: Gaps, run, robot: DanceRobot, *, margin: float = 0.03, join_s: float = 0.1) -> list[Stretch]` (all kinds; callers filter by kind). A run of steps below the margin is cut at every phase change, so each `Stretch` lies in one phase; runs are joined over a gap only inside one phase. Two parts of a run are the policy's idle stance or the way out of it, and get the phase name `"idle"` before the cutting: every step of phase `"planner"`, and the first `IDLE_CARRY_S = 0.5` s of the hold (measured: the arm error falls from 0.65 rad to about 0.13 rad in 0.5 s). `Stretch` has a field `idle: bool`: true only for the known idle contact, that is a stretch in phase `"idle"` whose kind is `left_hand-body` or `right_hand-body` and whose other body is in `HIP_BODIES` (the pelvis and the six hip links). Measured on `bad_hit`: in the idle stance both robots rest the hand on the hip (default hand: last wrist link; Dex3: `thumb_2`); no motion file can change that. Every other hand stretch in phase `"idle"` (hand to hand, hand to the other arm, hand to another body part) is counted like any other stretch.
  - `summary(run, found: list[Stretch]) -> dict[str, Any]`: `valid`, `fell`, `hand_stretches` (count over `HAND_KINDS` with `idle` false, every phase), `idle_stretches` (count with `idle` true; reported, not fixed; Task 6 compares them between the original and the fixed motion), `finger_err_max`, `finger_err_free_max`, `finger_speed_max` (from the run), `floor_stretches`, `diag_stretches`, `min_gap_m`, `real_contact`, `max_sat`, `inner_hand_contacts` (count of steps with a contact between two links of one hand).
  - `write_contacts(path: Path, found: list[Stretch], info: dict[str, Any])` → `contacts.json`.

- [ ] **Step 1: Write the failing tests.** `made_up(robot)` is a test helper: 800 physics steps at the standing pose, where the right arm moves smoothly into the body between steps 320 and 480 and back (search the shoulder-roll / elbow target once and assert that the smallest `right_hand-body` distance at step 400 is below 0). A kinematic "run" dict is built from it (`qpos200` = the poses, `cursor` = tick index).

```python
def test_made_up_contact_is_one_stretch():
    found = [s for s in stretches(g, run, robot) if s.kind == "right_hand-body"]
    assert len(found) == 1 and found[0].step0 < 400 < found[0].step1
    assert found[0].min_gap_m < 0 and found[0].bodies[0].startswith("right_")

def test_contact_shorter_than_one_tick_is_found():
    # the dip exists at steps 401 and 402 only (not at 400 or 404, the 50 Hz samples) -> one stretch

def test_no_hand_stretch_at_the_standing_pose():
    assert [s for s in stretches(g_still, run_still, robot) if s.kind in HAND_KINDS] == []

def test_runs_closer_than_join_s_are_one_stretch():
    # two dips 12 steps apart -> one stretch; 40 steps apart -> two

def test_margin_changes_the_result():
    # a hand that stays 0.03 m from the hip: no stretch at margin 0.02, one at 0.04

def test_frames_use_the_file_fps():
    # cursor = tick index: fps 30 -> frame0 == round(step0 / 200 * 30); fps 50 -> round(step0 / 200 * 50)

def test_stretch_in_hold_counts_and_has_its_phase():
    # the dip lies in the hold phase -> phase == "hold", frame0 == -1, summary["hand_stretches"] == 1

def test_idle_stance_contact_is_reported_but_not_counted():
    # a run where the right hand is inside the margin of the right hip from step 0 to step 60 of the hold
    # and in the whole "planner" phase, and nowhere else -> 2 stretches, phase "idle", idle True;
    # summary: hand_stretches 0, idle_stretches 2
    # the same dip from step 0 to step 160 of the hold -> an idle stretch (steps 0-99) and a "hold" stretch (100-160); hand_stretches 1

def test_a_new_contact_in_the_idle_window_is_counted():
    # left hand inside the margin of the right hand at steps 10-40 of the hold -> phase "idle", idle False, hand_stretches 1
    # right hand inside the margin of the torso in the "planner" phase -> idle False, hand_stretches 1

def test_a_stretch_over_a_phase_change_is_split():
    # one dip from the last 0.2 s of hold into the first 0.2 s of play -> two stretches, phases "hold" and "play",
    # step1 of the first + 1 == step0 of the second

def test_real_contact_comes_from_the_run_record():
    # run["contacts200"] names the pair during the stretch -> real_contact is True

def test_forearm_stretch_is_a_diagnosis_only():
    # a forearm-body dip -> summary["diag_stretches"] == 1 and summary["hand_stretches"] == 0

def test_invalid_runs():
    assert summary(fallen_run, [])["valid"] is False
    assert summary(run_with_warning, [])["valid"] is False
```

- [ ] **Step 2: Run.** Expected: FAIL.
- [ ] **Step 3: Implement.** Geoms of one body, a hand against its own arm, and a forearm against its own shoulder links are never paired. Skip a geom pair when the distance of the two bodies' bounding spheres is above 0.15 m.
- [ ] **Step 4: Run.** Expected: PASS. Time `gaps` on a real 34 s run (about 8000 steps) and report it.
- [ ] **Step 5: mypy, stage and report.**

---

### Task 5: Fix (stage S4, code)

**Files:**
- Create: `dimos/robot/unitree/g1/sonic_dance_fix.py`
- Test: `dimos/robot/unitree/g1/test_sonic_dance_fix.py`

**Interfaces:**
- Consumes: `DanceRobot`, `gaps`, `Stretch`, `HAND_KINDS` (Tasks 1, 4), the Dex3 run dict of the **original** motion.
- Produces:
  - `BLEND_S = 0.3`, `CHANGE_VEL_CAP = 2.0` (rad/s), `MAX_CHANGE = 0.6` (rad), `REVIEW_CHANGE = 0.3` (rad), `STEP_MAX = 0.05` (rad per iteration), `ITERS = 50`, `CARRY = 0.8`.
  - `@dataclass(frozen=True) class FixResult`: `q [N, 36]`, `changed_frames: int`, `max_change_rad: float`, `max_change_joint: str`, `review: list[tuple[str, int, float]]` (joint, frame, change for every joint whose largest change is above `REVIEW_CHANGE`), `peak_speed_before: dict[str, float]`, `peak_speed_after: dict[str, float]` (arm joints, rad/s), `not_fixed: list[tuple[Stretch, str]]` (the stretch and the reason: `"margin"`, `"joint range"`, `"change above 0.6 rad"`, `"change speed"`, `"return phase"`), `touches_start_or_end: bool`.
  - `fix_motion(src: Path, run, found: list[Stretch], robot: DanceRobot, *, margin: float) -> FixResult`. Always starts from `src` (no state between rounds). Floor and diagnosis kinds are ignored.
  - `write_fixed(src: Path, dst: Path, q: NDArray, note: dict[str, Any]) -> None`: same keys as `src`; only `q` differs; `meta`, if `src` has it, gets `note` (source sha256, margin, profile) added. `ValueError` if any column of `q` outside 22-35, or the shape, differs from `src`.

- [ ] **Step 1: Write the failing tests.** Helpers: `gaps_of(q)` gives the kinematic hand distances of a motion's frames (root and legs from the file); motions are made at 30 fps and at 50 fps.

```python
def test_made_up_contact_is_gone_after_the_fix():
    res = fix_motion(src, run, found, robot, margin=0.02)
    assert res.not_fixed == []
    assert gaps_of(res.q)[:, hand_kind_columns].min() >= 0.02 - 1e-4

def test_only_arm_columns_change(tmp_path):
    write_fixed(src, dst, res.q, {})
    a, b = np.load(src), np.load(dst)
    assert sorted(a.files) == sorted(b.files) and np.array_equal(a["q"][:, :22], b["q"][:, :22])
    for k in ("fps", "feet_level", "hand"):
        assert a[k].tobytes() == b[k].tobytes()

def test_write_fixed_refuses_a_leg_change(tmp_path):
    bad = res.q.copy(); bad[5, 10] += 0.01
    with pytest.raises(ValueError): write_fixed(src, dst, bad, {})

@pytest.mark.parametrize("fps", [30.0, 50.0])
def test_change_blends_to_zero_outside_the_stretch(fps):
    # frames more than the used blend (>= 0.3 s * fps frames) outside every stretch are bit-identical to src
    # the speed of the change (np.gradient(change, 1 / fps)) is <= CHANGE_VEL_CAP everywhere

def test_change_returns_to_zero_when_the_contact_is_over():
    # a long stretch where the hand is inside the margin only in its first third:
    # in the last third the change is below 20 % of its peak

def test_two_close_stretches_are_solved_as_one():
    # two stretches 0.2 s apart (blends overlap): the result meets the joint range, the margin and
    # the speed limit in every frame between them, and not_fixed is empty

def test_file_without_feet_level_or_with_meta(tmp_path):
    # both variants round-trip: key sets equal; meta carries the note

def test_start_pose_stretch_is_fixed_at_frame_zero():
    res = fix_motion(src0, run0, found_hold, robot, margin=0.02)   # found_hold: phase "hold"
    assert res.touches_start_or_end and not np.array_equal(res.q[0, 22:], np.load(src0)["q"][0, 22:])

def test_contact_only_in_hold_is_fixed_with_the_hold_pose():
    # made-up run: in hold the hand is inside the margin (the simulated hold pose sags toward the
    # body), while every play pose, the first one included, is clear
    res = fix_motion(src0, run_hold, found_hold, robot, margin=0.02)
    assert res.not_fixed == [] and res.touches_start_or_end
    # every physics step of the hold stretch, with the frame-0 change applied, is >= margin

def test_return_phase_stretch_is_reported_not_fixed():
    assert [why for _, why in fix_motion(src, run, found_ret, robot, margin=0.02).not_fixed] == ["return phase"]

def test_fix_does_not_push_into_another_contact():
    # made-up pose: right hand between the hip and the left hand, both gaps below the margin
    # after the fix both kinds are >= margin, or the stretch is in not_fixed

def test_impossible_margin_is_reported_not_fixed():
    res = fix_motion(src, run, found, robot, margin=1.0)
    assert res.not_fixed and res.not_fixed[0][1] in ("margin", "change above 0.6 rad")

def test_contact_between_two_frames_is_fixed():
    # 30 fps motion; in the run the hand is inside the margin only at physics steps that lie
    # between source frames f and f + 1 (not at the step nearest to either frame)
    res = fix_motion(src, run, found, robot, margin=0.02)
    assert res.changed_frames > 0 and res.not_fixed == []
    # the kinematic check at every physics step of the span (run pose + interpolated change) is >= margin

def test_neighbour_frame_step_is_limited():
    # np.abs(np.diff(change, axis=0)).max() * fps <= CHANGE_VEL_CAP, for a 30 fps and a 50 fps motion

def test_a_longer_blend_that_reaches_the_next_stretch_joins_them():
    # two stretches 0.5 s apart with an edge change big enough for a 0.4 s blend: solved as one interval

def test_changes_above_review_level_are_listed():
    # a fix with a 0.4 rad elbow change -> ("right_elbow", frame, approx 0.4) is in res.review; a 0.2 rad fix -> review == []

def test_peak_speeds_are_reported():
    assert set(res.peak_speed_before) == set(res.peak_speed_after) and len(res.peak_speed_after) == 14
```

- [ ] **Step 2: Run.** Expected: FAIL.

- [ ] **Step 3: Implement `fix_motion`.** The signature and tests do not fix the method, so this is it:

```text
intervals: per hand stretch the frame range [frame0, frame1]; hold/settle stretches -> [0, 0],
           and the physics step of that stretch with the smallest gap is kept as an extra pose
           for frame 0 (the hold pose in the run, not a play pose);
           return-phase stretches -> not_fixed "return phase".
join intervals whose ranges, widened by the blend frames on both sides, overlap.
for each joined interval, for each source frame f in it, in order:
    span = the play physics steps whose cursor maps to source frames in [f - 0.5, f + 0.5)
    poses = { the step of span nearest to f } + { the step of span with the smallest HAND_KINDS gap }
            + (for f == 0) { the extra poses of hold/settle stretches }
            # the simulated poses run["qpos200"][step], tracking error included
    dq = CARRY * (dq of frame f - 1)               # zero at the interval's first frame; 14 arm joints
    repeat up to ITERS:
        rows = []
        for each pose in poses:
            set the model to the pose; apply dq to the arm joints; mj_forward
            for every kind in HAND_KINDS: gap, nearest points p_hand, p_other, their bodies
            one row per kind with gap < margin:
                n = unit(p_hand - p_other), sign flipped when gap < 0
                J = jacp(body_hand, p_hand) - jacp(body_other, p_other), arm dof columns only   # [3, 14]
                a = n @ J ; b = margin - gap
        no rows -> done
        step = A.T @ solve(A @ A.T + 1e-4 * I, b)        # damped least squares
        dq += clip(step, -STEP_MAX, STEP_MAX); clip so that (motion joint + dq) stays in the joint range
    change[f] = dq
blend: per joined interval, extend change with a smoothstep ramp to zero before its first and
       after its last frame; ramp length = max(BLEND_S, 1.5 * max|edge dq| / CHANGE_VEL_CAP);
       clipped at the motion's ends -> touches_start_or_end.
       if a ramp longer than BLEND_S now overlaps another interval: join them and solve again
       (repeat until the set of intervals does not change).
q_new[:, 22:36] = q_src[:, 22:36] + change
final checks on q_new, over every joined interval and its ramps:
  - per frame: joint range; |change| <= MAX_CHANGE;
    np.gradient(change, 1 / fps) and np.diff(change) * fps both <= CHANGE_VEL_CAP;
  - per physics step of the span (run["qpos200"][step] + change interpolated linearly at the
    step's cursor): every HAND_KINDS gap >= margin; for a hold/settle stretch: every physics
    step of that stretch with the frame-0 change.
A failed check puts the interval's stretches in not_fixed with the reason.
```

- [ ] **Step 4: Run.** Expected: PASS.
- [ ] **Step 5: mypy, stage and report.**

---

> **Amendment 3 to Tasks 5 and 6 (2026-12-17, after the diagnosis of the `catch_long` NOT_FIXED result; it overrides the
> text of Task 5 and of Amendment 1 where they differ).** Diagnosis (scripts `exp-diag_*.py` in the plan workspace, data
> in `/mnt/data/jihun/g1-dex3-dance-check/_diag/`): the two stretches that stay in `catch_long` are not a limit of the
> choreography. (1) The five stretches of frames 115-170 join into one interval; its best candidate keeps every limit
> and reaches 38.9 mm, 1.1 mm short of the 40 mm solve margin, so the whole interval is dropped with "margin" and the
> two real stretches (8.1 mm, 27.1 mm) get no change; from round 2 on nothing in that window changes. (2) In a closed-loop
> round the solver minimises the TOTAL change against the original, so it gives back the previous round's change at
> frames that are clear in the previous run, down to the aim; the physics does not follow that prediction (predicted
> 40.3 mm, physics 8.1 mm). Two rules, both needed (A alone oscillates, B alone stalls; A+B ended clear in replays:
> 3 rounds from round 0, smallest gap 36.1 mm, largest change 0.385 rad left elbow at frame 130):
> - **A, accept floor.** `fix_motion(..., accept_margin: float | None = None)`: an interval whose best candidate keeps
>   every limit and whose measured clearance is at least `accept_margin` is taken although it is below `margin` (the
>   solve margin). `FixResult.below_aim` lists such intervals (frames, reached gap). `None` = the old behaviour.
>   `fix_until_clear` passes the judged margin as `accept_margin`.
> - **B, no pull-back.** `fix_motion(..., pull_back: bool = True)`: with `pull_back=False` and an `origin`, the solver
>   minimises this round's change (against `src`), not the total against the origin. MAX_CHANGE, CHANGE_VEL_CAP and the
>   joint range stay measured against the origin, in every check. `fix_until_clear(..., pull_back=False)` is the loop's
>   default; the CLI flag `--pull-back` restores the old behaviour (a knob, recorded in report.json and verdict.json).
> Not done, on purpose: CHANGE_VEL_CAP, MAX_CHANGE, `over`, REFINE and the judged margin stay as they are.
> The report shows the `below_aim` intervals of the last round. The three dances are run again into a NEW output
> directory (`OUT=/mnt/data/jihun/g1-dex3-dance-check/check2`), so that the files approved on 2026-12-17
> (`check/wave_x3/wave_x3_dex3.npz` f538e3a0…, `check/bad_hit/bad_hit_dex3.npz` d6f15697…) and their verdicts stay.

### Task 6: Runner, verdict, report, video, the three dances (stages S3-S5 results)

> **Amendment 1 (2026-12-16, after the first fix-and-replay runs; it overrides the text below where they differ).**
>
> Measured on `bad_hit`, Dex3 fist, judged at 0.03 m: the policy under-tracks a change of the motion (a fix aimed at 30-40 mm of clearance gives 12-30 mm in the physics replay), so one fix from the original never reaches the margin: open loop from the original, aim 0.03 then 0.04, ends at 14 stretches (no real contact, smallest gap 7.4 mm). A closed loop converges: 26 → 14 → 7 → 2 → 1 → 1 stretches, no real contact after round 0, smallest gap 26.1 mm after round 4, total change against the original 0.50 rad (experiment `exp-fix_closed.py` in the plan workspace).
>
> 1. **`fix_until_clear` is a closed loop.** Signature: `fix_until_clear(src: Path, candidate: Path, out: Path, case2: dict[str, Any], *, margin: float, model_dir: Path, rounds: int = 8, over: float = 0.01, play: Callable = play) -> dict[str, Any]`. Round 0: `fix_motion(src, case 2 run, stretches of the case 2 run at margin + over, robot, margin=margin + over, origin=src)`. Round k ≥ 1: `fix_motion(<file of round k-1>, <run of round k-1>, <its stretches at margin + over>, robot, margin=margin + over, origin=src)`. After every round: write the file (`out/rounds/r<k>.npz`), play it on `DEX3`, save the run, judge with `margin` (hand kinds, `idle` false). Stop with `fixed = True` when the judged run has no such stretch; stop with `fixed = False` after `rounds` rounds, or when a round changes nothing (its q equals its src). A round's `not_fixed` does not end the loop (a later round can clear it); the last round's `not_fixed` is reported. The `candidate` is the last round's file. Returns `fixed`, `rounds` (number played), per round: stretches left, real contacts, smallest gap, `max_change_rad` against the original, `not_fixed`; and the last `FixResult` numbers (they are against the original because of `origin=src`). `MAX_CHANGE`, the change-speed cap and the review list are enforced by `fix_motion(..., origin=src)`; the runner does not re-implement them.
>    Tests replace `test_rounds_start_from_the_original_with_a_bigger_margin`: `test_each_round_fixes_the_previous_file_on_the_previous_run` (the stand-in `play` records what it was given; round 1's `src` is round 0's file, `origin` is always the original, the solve margin is `margin + over` in every round) and `test_a_round_without_progress_ends_the_loop` (`fixed` False, `rounds` < 8).
> 2. **The smallest allowed margin comes from the clearance measurement, not from `fidelity.json`'s `min_margin_m`.** The review of Task 3 showed that the path-error p99 does not bound the error; what bounds it is how much more clearance the simulation shows than the measured joints of 224 had, on the closed-fist geometry: 16.0 mm on `bad_hit` (experiment `exp-clearance.py` in the plan workspace; an independent calculation by the reviewer gave 16.8 mm). Port that script as `clearance(run: Mapping, cmd_wall: NDArray, states: tuple[NDArray, NDArray], robot: DanceRobot, dex3: DanceRobot, *, near: float = 0.06) -> dict[str, Any]` in `sonic_dance_check.py` (per hand kind: the largest of `min over ±PATH_WINDOW_S of the simulated gap − the gap at the measured joints`, over measured samples whose gap is below `near`; plus the overall maximum `clearance_overestimate_m`), with a CLI sub-command that writes `docs/artifacts/g1_dex3_dance_check_20261216/clearance.json` (inputs' sha256 and the model hashes included). `smallest_margin(clearance) = max(MARGIN_FLOOR_M, clearance_overestimate_m + 0.01)` (0.03 today). `check_dance` takes `clearance: Path` next to `fidelity: Path`; the margin default is `smallest_margin`; a given margin below it is refused (exit code 5); `fidelity.json`'s `min_margin_m` is printed in the report for information only. The fidelity file is still required with `passed` true (or `accepted`) and matching knobs and hashes. Tests replace the two margin tests: `test_margin_default_comes_from_the_clearance_result` (overestimate 0.024 → 0.034; 0.004 → 0.03) and `test_a_margin_below_the_clearance_minimum_is_refused`; add `test_clearance_of_a_known_offset` (a synthetic run and state record that differ by a known arm offset next to a body: the overestimate equals the geometric gap difference within 1 mm, and it is 0 for identical joints).
> 3. **Report additions.** A table per round (round, stretches left at the margin, real contacts, smallest gap, largest total change), the smallest gap per hand kind of case 3, and one line that a fixed motion is checked at playback speed 1.0 only (at half speed the arms follow the reference more closely and the paths differ by up to 15 cm).
> 4. **`run.sh`** runs each dance with the default margin (0.03). After the three dances it runs `bad_hit` once more with `--margin 0.05 --out <dir>/bad_hit_m50` for comparison (the user asked for a wider margin; this shows what it costs in change of the dance and whether it converges). Its verdict does not replace the 0.03 result.
> 5. **Video.** `render` follows `exp-render_runs.py` of the plan workspace (phase and dance time as text, hand geoms red while a hand stretch at the margin is active, real contacts named). Reuse its approach; do not import from the workspace.

**Files:**
- Create: `dimos/robot/unitree/g1/sonic_dance_check.py` (CLI), `dimos/robot/unitree/g1/test_sonic_dance_check.py`
- Create: `docs/artifacts/g1_dex3_dance_check_20261216/run.sh`, `README.md`, and per dance `<dance>/report.md`, `<dance>/report.json`

**Interfaces:**
- Consumes: everything above.
- Produces:
  - `run_case(motion: Path, profile: Profile, out: Path, *, margin: float, model_dir: Path, video: bool = True, play: Callable = play) -> dict[str, Any]`: writes `run.npz`, `contacts.json`, `video.mp4`; returns `summary` plus the stretch list.
  - `fix_until_clear(src: Path, candidate: Path, out: Path, case2: dict[str, Any], *, margin: float, model_dir: Path, rounds: int = 5, play: Callable = play) -> dict[str, Any]`: round `k` calls `fix_motion(src, case 2 run, case 2 stretches, margin=margin + 0.01 * k)`, writes `candidate`, plays it on `DEX3`, checks with `margin`; stops when case 3 has no hand stretch and `not_fixed` is empty. Returns `fixed`, `rounds`, `fix_margins`, the last `FixResult` numbers and the case 3 summary.
  - `verdict(cases: dict[str, dict[str, Any]], fix: dict[str, Any]) -> Literal["PASS", "INVALID", "NOT_FIXED", "REGRESSION"]`, checked in this order: any case not valid → `INVALID`; case 3 has a hand stretch with `idle` false (any phase), or `fix["fixed"]` is False → `NOT_FIXED`; case 4 has a hand stretch with `idle` false that is not `known` from case 1 → `REGRESSION`; else `PASS`. Stretches with `idle` true never change a verdict (user decision); the report lists them per case.
  - `known(s4: Stretch, case1: list[Stretch]) -> bool`: true only when case 1 has a stretch with the same `kind` and the same two `bodies`, whose source frames overlap `s4`'s (outside play: the same `phase`), and `s4` is not worse: not (`s4.real_contact` and not that stretch's `real_contact`), and `s4.min_gap_m >= that stretch's min_gap_m - 0.005`.
  - `check_dance(motion: Path, out: Path, *, fidelity: Path, margin: float | None, model_dir: Path, profiles: tuple[Profile, Profile] = (DEFAULT_HAND, DEX3), window_delay: int = 1, video: bool = True, play: Callable = play) -> dict[str, Any]`: refuses (`ValueError`) unless `fidelity` exists with `passed` true or a non-empty `accepted`, and unless the fidelity file's `knobs` equal `common_knobs` of both profiles and its `hashes` equal `model_hashes(model_dir)` (a gain calibrated in S2 must be the gain of every later run); first, a file `<name>_dex3.npz` left in `out` by an earlier run is renamed to `<name>_dex3.previous.npz` and an old candidate is removed, so that after a failed run no file has the final name; writes `verdict.json` (verdict, time, margin, window_delay, knobs, hashes) at the end of every run; margin default `min_margin(fidelity)`; a given `margin` below `min_margin(fidelity)` is refused (`ValueError`); runs case 1, case 2, the fix, case 3, case 4; the file is `<name>_dex3.candidate.npz` until the verdict is `PASS`, then it is renamed to `<name>_dex3.npz`.
  - `render(robot: DanceRobot, qpos: NDArray, out: Path, marks: NDArray) -> None` (`mujoco.Renderer`, `MUJOCO_GL=egl`, 50 fps, `cv2.VideoWriter`; hand geoms turn red on ticks where `marks` is true).
  - `report(dance: str, result: dict[str, Any]) -> str` in the layout of spec section 7, plus the verdict line, the margin used, the largest joint change, the arm peak speeds before and after, and a "look at the video" list: every joint change above 0.3 rad with its time in the dance.
  - CLI: `python -m dimos.robot.unitree.g1.sonic_dance_check --motion <npz> --out <dir> --fidelity <fidelity.json> [--margin M] [--no-video]`. Exit codes: 0 `PASS`, 2 `NOT_FIXED`, 3 `INVALID`, 4 `REGRESSION`, 5 fidelity result missing or not passed, or `--margin` below the smallest allowed margin.

- [ ] **Step 1: Write the failing tests** (a kinematic stand-in is passed as `play=`, so no SONIC model is needed):

```python
def test_report_layout():
    text = report("bad_hit", result)
    assert "1 original/default" in text and "4 fixed/default" in text
    assert "verdict: PASS" in text and "margin:" in text and "frames changed:" in text

@pytest.mark.parametrize("case, expected", [
    ("all clear", "PASS"),
    ("case 2 fell", "INVALID"),
    ("case 3 has a warning", "INVALID"),
    ("case 3 keeps a play stretch", "NOT_FIXED"),
    ("case 3 has a stretch in ret only", "NOT_FIXED"),
    ("fix reports change above 0.6 rad", "NOT_FIXED"),
    ("case 4 has a hand stretch, case 1 none", "REGRESSION"),
    ("case 4 and case 1 have the same hold stretch", "PASS"),
    ("cases 1-4 all have the same idle hip stretch, nothing else", "PASS"),
    ("case 3 idle hip stretch 8 mm deeper than case 2's, nothing else", "PASS"),
    ("case 4 has an idle hip stretch, case 1 has none, nothing else", "PASS"),
    ("case 3 has a hand-to-hand stretch in the idle window", "NOT_FIXED"),
    ("same kind and phase, but case 1 thigh at 3 s and case 4 head at 25 s", "REGRESSION"),
    ("same kind, bodies and frames, case 4 gap 8 mm smaller", "REGRESSION"),
    ("same kind, bodies and frames, case 4 has a real contact and case 1 has none", "REGRESSION"),
    ("same kind, bodies and frames, case 4 gap 3 mm smaller", "PASS"),
])
def test_verdict(case, expected): ...

def test_pass_renames_the_candidate(tmp_path):
    # PASS -> x_dex3.npz exists, x_dex3.candidate.npz does not

@pytest.mark.parametrize("bad", ["NOT_FIXED", "INVALID", "REGRESSION"])
def test_no_final_file_without_pass(tmp_path, bad):
    # x_dex3.npz does not exist; the candidate file does

def test_rounds_start_from_the_original_with_a_bigger_margin(tmp_path):
    out = fix_until_clear(src, cand, tmp_path, case2, margin=1.0, model_dir=MD, play=kinematic_play)
    assert out["fixed"] is False and out["rounds"] == 5
    assert out["fix_margins"] == pytest.approx([1.0, 1.01, 1.02, 1.03, 1.04])

def test_an_old_pass_file_does_not_survive_a_failed_rerun(tmp_path):
    # run 1 PASS -> x_dex3.npz; run 2 in the same out dir ends NOT_FIXED ->
    # x_dex3.npz does not exist, x_dex3.previous.npz does, verdict.json says NOT_FIXED

def test_fidelity_must_match_this_run(tmp_path):
    # fidelity knobs {"kp_scale": 0.9, ...} with profiles at kp_scale 1.0 -> ValueError, exit code 5
    # fidelity hashes with another encoder sha256 -> ValueError, exit code 5
    # matching knobs and hashes -> runs

def test_fidelity_is_required(tmp_path):
    # missing file, passed False without accepted -> ValueError; CLI exit code 5
    # passed False with accepted "user, 2026-12-17" -> runs

def test_exit_codes(tmp_path):
    # PASS 0, NOT_FIXED 2, INVALID 3, REGRESSION 4

def test_margin_default_comes_from_the_fidelity_result():
    # fingertip_max_m {"left": 0.024, "right": 0.019} -> margin 0.034; {"left": 0.004, ...} -> 0.03

def test_a_margin_below_the_fidelity_minimum_is_refused(tmp_path):
    # fidelity gives 0.034; --margin 0.02 -> ValueError, CLI exit code 5; --margin 0.05 runs

def test_report_lists_changes_above_review_level():
    # a fix with review == [("right_elbow", 412, 0.41)] -> the report has a "look at the video" line with right_elbow and its time
```

- [ ] **Step 2: Run.** Expected: FAIL.
- [ ] **Step 3: Implement** the runner, the verdict, the report and the renderer.
- [ ] **Step 4: Run the tests.** Expected: PASS.

- [ ] **Step 5: Run the three dances** with `run.sh` (one after the other: `bad_hit`, `catch_long`, `wave_x3`). Cases 2 and 3 use `DEX3` (fist). Then two comparison runs per dance, original motion: `<dance>/case2-open/` with `DEX3_OPEN` (the report gets a "fist against open hand" table: hand stretches of each, so the user sees what the fist changes), and the delay check: one more case 2 run (Dex3, fist) with `window_delay=2`, into `<dance>/case2-delay2/`; the report gets a "window delay 1 against 2" table: hand stretches of each (kind, bodies, time, smallest gap) and which of them appear in only one of the two. A stretch that depends on the delay is named in the README as an open risk for the user. Copy `report.md` and `report.json` into the artifact directory; videos, `run.npz` and motion files stay under `/mnt/data/jihun/g1-dex3-dance-check/`.

- [ ] **Step 6: Check the results before reporting.** Per dance: the four videos open and show the whole dance; two of the case 2 stretches are visible in the video at the reported times; a `PASS` file loads with `load_motion`; `sha256sum --check` of the kit's `SHA256SUMS` still passes (the kit is untouched).

- [ ] **Step 7: Full checks.** `uv run pytest dimos/robot/unitree/g1 -q -k "sonic_dance or sonic_motion or sonic_arm"`, `uv run mypy dimos/robot/unitree/g1/sonic_dance_*.py`, `pre-commit run --files <the new files>`, `pytest dimos/robot/test_all_blueprints_generation.py` (expected: `all_blueprints.py` unchanged).

- [ ] **Step 8: Stage and report (stage S6 handoff).** `README.md` lists, per dance: the verdict, the report, the four video paths, the margin, the profile numbers, and what the simulation does not show (spec section 5.4, last paragraph; spec section 8, S8 entry conditions). Then wait for the user's go or no-go. Hardware (S7 on 224, S8 on 222) is not part of this plan.

---

> **Amendment 2 (2026-12-17, user decision after the first three-dance run; it overrides the REGRESSION text above where they differ).**
> The first run ended REGRESSION for `bad_hit` because of one event: at 17.3 s on the default hand, case 1 has a real
> contact left hand / right hand (-8.0 mm, frames 519-521) and case 4 has a real contact left hand / right forearm
> (-2.9 mm, frame 520) while its hand / hand gap is 3.6 mm. The user accepted this fixed motion: the same event of the
> same two arms, at the same time, and not deeper.
> Rule added to `known(s4, case1)`: a case 4 stretch whose kind is one of the arm-to-arm kinds
> (`left_hand-right_hand`, `left_hand-right_arm`, `right_hand-left_arm`) is also known when case 1 has a stretch of ANY
> arm-to-arm kind in the same phase whose source frames overlap it (the test `_same_place` uses), with
> `not (s4.real_contact and not s1.real_contact)` and `s4.min_gap_m >= s1.min_gap_m` (no slack: the cross-pair rule
> never accepts a deeper gap). Hand-to-body and hand-to-hip kinds keep the old rule only.
> The report lists every case 4 stretch accepted by this rule in its own table (both link pairs, frames, both gaps)
> under a line that says a person accepted this rule on 2026-12-17; `report.json` carries the same list.
> `run.sh` takes optional dance names (`run.sh bad_hit` runs only that dance and no 0.05 comparison).
> After the review of 2026-12-17: outside `play` (hold, ret, settle, idle have no source frames) the arm-pair rule needs
> overlapping physics-step intervals (`step0..step1`), not only the same phase; the report's arm-pair table has the
> phase and both step intervals in every row. `run.sh` accepts only `bad_hit`, `catch_long`, `wave_x3` as names and
> refuses anything else with exit code 2 before it removes or runs anything.

### Task 7: Fist option in the motion player (needed before the 222 hardware run, not before S6)

**Files:**
- Modify: `dimos/robot/unitree/g1/sonic_motion_player.py`
- Test: `dimos/robot/unitree/g1/test_sonic_motion_player.py` (the existing test file of the player)

**Interfaces:**
- Consumes: `HAND_DEFAULT` (`imported_gestures.py`), `L_OPEN`, `R_OPEN`.
- Produces: `SonicMotionPlayerConfig.hand_pose: Literal["open", "fist"] = "open"`. With `"fist"` every hand vector the player sends (the pose windows, the emergency window, the planner idle message) is `HAND_DEFAULT["left"]` / `HAND_DEFAULT["right"]`. With `"open"` the bytes on the wire are the same as today.

- [ ] **Step 1: Write the failing tests.** Default config: one pose window and the planner idle message are byte-equal to today's (golden bytes taken before the change). `hand_pose="fist"`: decoding the pose window and the idle message gives `left_hand_joints == HAND_DEFAULT["left"]`, `right_hand_joints == HAND_DEFAULT["right"]`, and every other field is equal to the open-pose message. An unknown value is refused by the config.
- [ ] **Step 2: Run.** Expected: FAIL.
- [ ] **Step 3: Implement.** One place chooses the two hand vectors from the config; `_pose_window` and the idle message use it.
- [ ] **Step 4: Run the player's tests and the fleet tests that build the player.** Expected: PASS, no golden-byte change for `"open"`.
- [ ] **Step 5: Stage and report.** The report says how to set the option for 222 (`--sonicmotionplayer.hand-pose fist` or the fleet's per-robot config) and that 224 keeps `"open"` (no Dex3 there).
