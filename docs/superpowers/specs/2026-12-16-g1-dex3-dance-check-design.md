# G1 dance on Dex3 robots: physics contact check and motion fix

Date: 2026-12-16. Issue: caisarl76/dimos #51. Base: fork main `e2880e23de`.
Branch `jihun/feat/g1-dex3-dance-check`, worktree `/home/jihun/work/dimos-g1-dex3-dance-check`.

Terms used here:

- **Default hand**: the rubber hand of robot 224.
- **Dex3**: the Unitree Dex3-1 three-finger hand of robot 222.
- **Stretch**: a run of ticks in a row where a hand is closer to another part than the margin.
- **Margin**: the smallest allowed gap between a hand and another part.
- **Tick**: one 50 Hz control step (0.02 s).

## 1. Intent

The dances `bad_hit`, `catch_long` and `wave_x3` were made and tested on robot 224 (default
hands). Robot 222 has Dex3 hands. They are bigger and heavier, so a hand can hit the body or the
other hand. We want to find these places in simulation and fix the motion before a Dex3 robot
plays it.

A replay of joint angles alone is not enough. A heavier hand changes how well the arm follows the
motion, so the real hand path differs from the commanded path. The simulation must use the real
Dex3 mass, the body mass and the joint stiffness, with the SONIC policy in the loop.

## 2. Goals, non-goals, anti-goals

Goals:

1. Play a dance in MuJoCo physics with the SONIC policy, for a default-hand robot and for a Dex3
   robot.
2. Show that the simulation agrees with the 224 hardware record before we trust it for Dex3.
3. Report hand-body and hand-hand stretches for each dance.
4. Fix the stretches by a small change of the arm joints. Write the result as a new motion file.
5. Give the user four simulation results per dance to look at (section 7).

Non-goals:

- No change to the kit layout, the controller or the fleet code. One change to the motion player:
  an option for the hand pose (below).
- No finger motion inside a dance. The Dex3 robot holds one hand pose for the whole dance: a fist
  (user decision, 2026-12-16). The pose is the deploy's default hand (`HAND_DEFAULT` in
  `imported_gestures.py`), which the gesture player already uses on hardware. The simulation
  holds the fist for the whole run. The player gets an option `hand_pose` (`open` as today, or
  `fist`) that sets the hand values in every message it sends; 222 uses `fist`, 224 has no Dex3
  and keeps `open`. One extra run per dance with the open hand shows what the fist changes.
- No test of the ZMQ path or of real-time behaviour. The 224 hardware runs covered that.
- No hardware run in this work. Hardware steps are separate and need the user's go-ahead.
- No upstream PR.

Anti-goals (these make the work a failure even if the code runs):

- A simulation "pass" that was never compared with the 224 record.
- A fix that touches the legs, the root pose, the timing or `feet_level`.
- A report that says "fixed" when a stretch is still there. A fix that does not converge must be
  reported as not fixed.

## 3. Constraints and facts found

- Motion file: `motion/<name>.npz` with `q [N, 36]` (root position 3, root quaternion 4, 29
  joints), `fps` (30 or 50, per file), `feet_level [N]`, `hand [N, 7]` (not used by the player), sometimes `meta`.
- `sonic_sim_peer.py` has `Robot` (MuJoCo, 200 Hz physics, PD torques), `Decoder` (SONIC v1.1
  decoder, 50 Hz) and `startup_on_floor`. Its `KP`, `KD`, `SCALE` and `DEFAULT` come from the
  deploy's `policy_parameters.hpp`. It takes tokens only, it has no finger control, and
  `self_contacts()` leaves the hand links out.
- `SonicEncoder.encode()` (`sonic_arm_reference.py`) turns 50 Hz poses into tokens. It uses one
  constant root anchor. That is right for arm gestures. A dance turns and tilts the root.
- Encoder input of the controller, SONIC v1.1 (`sonic_v1_1/observation_config.yaml`, mode `g1`;
  `g1_deploy_onnx_ref.cpp:624`, orientation mode 1): joint positions and velocities of the
  current frame and every 5th frame after it (10 frames), and per frame the anchor
  `matrix(conj(heading(base_quat)) * (delta * ref_quat))`. Only the yaw of the measured base is
  used; the roll and pitch of the reference stay in. Checked on the 224 record on 2026-12-16:
  with this formula and velocities as the central difference of the commanded sequence, the
  recorded `token_state` is reproduced exactly: 2011 of 2011 matched state records, which are
  1655 different play ticks plus repeats of the first play pose that also occur in the hold
  (the formula with the full base quaternion reproduces 35).
- How the controller takes pose windows (`streamed_motion_merger.hpp`): a new window replaces
  every frame from its first index on; older frames before that index are kept. In the 224
  record the played frame is always the index of the newest sent window, and the recorded
  tokens need central-difference velocities. So the current frame is a row inside a window, not
  its first row. How many windows the controller is behind is not settled by the record:
  "window `t - 1`, row 1" and "window `t - 2`, row 2" reproduce the same tokens. The simulation
  assumes one window (`window_delay = 1`), as a parameter. The snapshot's top-level `observation_config.yaml` is
  another configuration (full base quaternion) and is not the one the robots run.
- `sonic_motion_core.py` has `load_motion` (the file's fps to 50 Hz) and `MotionPlayer` / `MotionSession`
  (start ramp, return blend). They run without any I/O.
- Dex3 model: Unitree's G1 with Dex3-1 description, `g1_29dof_with_hand.urdf`, and the MJCF made
  from it, gear_sonic `g1_29dof_with_hand.xml` (through `scene_43dof.xml`). In the URDF, per
  hand: bare last wrist link 0.085 kg, palm 0.373 kg, seven finger links 0.324 kg. So the model's
  Dex3 is 0.69654599 kg. Supplier spec tables give 710 g (one listing gives 650 g for another
  variant). The MJCF joins the palm to the last wrist link (0.457 kg). The palm and every finger
  link have a collision shape, in the URDF and in the MJCF. Most are meshes; `thumb_1_link` of
  each hand collides as a 20 x 30 x 20 mm box (its mesh is visual only). MuJoCo collides the
  convex hull of each mesh, so a concave part counts as slightly bigger than it is (the safe
  side). The finger actuators are plain torque motors. `scene_43dof.xml` warns that the hand
  model "is not stable for simulation"; the finger checks in 5.2 cover that.
- Default-hand model `g1_29dof.xml`: the last wrist link with the rubber hand is 0.255 kg. So a
  Dex3 robot carries about 0.53 kg more per hand than a default-hand robot. This model differs
  from the 43-DoF model in more than the hands: joint damping 0 against 0.05, armature 0 against
  0.01, friction loss 0 against 0.1-0.2, four spheres per foot sole against one box, and no
  actuator control range (its torque limits are on the joints).
- Motion files differ: `bad_hit` and `catch_long` are 30 fps; `wave_x3` is 50 fps, 787 frames.
  Arm joint speeds in the files reach about 20 rad/s (`bad_hit`, `catch_long`).
- 224 record of `bad_hit` (old kit player): `/mnt/data/jihun/g1-dance-kit/logs-224/`
  `badhit_test_cmd.npz` (`joint_mj [4552, 29]`, `quat`, `state`, `cursor`, `wall`) and
  `badhit_test_state.msgpack` (14361 measured states).
- SONIC models: `~/.cache/huggingface/hub/models--nvidia--GEAR-SONIC/snapshots/9c0ff22b.../`.
- MuJoCo 3.10 (`MjSpec` and `mj_geomDistance` are available).
- Known from the fleet work (not in scope, but it blocks the 222 hardware step): the guarded
  controller installed on 222 drops the player's v1 pose windows.

## 4. Approaches

Playback engine:

- **A1, offline script (chosen).** One process: motion, encoder, decoder, PD, MuJoCo. No ZMQ, no
  real time. The result is the same on every run and it is faster than real time. The fix loop
  needs many replays, so this matters.
- A2, extend `sonic_sim_peer` to take pose windows and run the real dance stack. Real time (34 s
  per run), and the result changes with host load.
- A3, the native C++ controller with MuJoCo. Same controller as the robot, but it needs a runtime
  rebuild, runs in real time and is noisy. It is the fallback if A1 fails the fidelity gate.

Fix method:

- **B1, smallest arm joint change (chosen).** In each stretch, move only the arm joints so that
  the gap is at least the margin. Blend in and out smoothly. Check again in physics.
- B2, blend toward a safe arm pose. Simpler, but the dance looks more different.

The user chose A1 + B1 on 2026-12-16, and the fidelity basis "spec values, checked against the
224 record".

## 5. Design

### 5.1 Robot profile

One small frozen dataclass. It is the place for every number that the real robot decides.

| Field | Default hand (224) | Dex3 (222) |
|---|---|---|
| `hand` | `"default"` | `"dex3"` |
| `hand_mass_kg` | model value | 0.71 (spec; the user's choice, 2026-12-16). The palm and finger masses and inertias are scaled by the same factor (0.71 / 0.69654599, about 1.0193) so the Dex3 total is this value. The bare wrist part keeps its mass. |
| `finger_kp`, `finger_kd` | none | from the Dex3 command the deploy sends (builder reads the source) |
| `mass_overrides` | `{}` | `{}` (body name to kg, for a later measured value) |
| `kp_scale`, `kd_scale` | 1.0 | 1.0 |

On the link that joins the wrist and the palm, the inertia is scaled by the ratio of the total
masses; its centre of mass and principal axes are kept (an approximation; the change is 1.9 %).

The body joint gains stay the deploy's values (`KP`, `KD` from `sonic_sim_peer`). The scales are
calibration knobs only. They change only if the fidelity gate needs it, and the report then says
so.

Models: both profiles are built from one physics model, the gear_sonic 43-DoF scene, so that a
difference between two cases comes from the hands only. The Dex3 profile uses it as it is. The
default profile is the same model with each hand replaced: the finger bodies and the palm shapes
are removed, the rubber hand shape of `g1_29dof.xml` is put on the last wrist link, and that
link gets the mass, centre of mass and inertia it has in `g1_29dof.xml`. Tests check that the
two profiles agree in everything that is not a hand: body mass, inertia and centre of mass,
joint damping, armature and friction loss, joint position and torque limits, the foot sole
shapes and friction. The torque limit used for the PD clip and for the saturation count is the
model's active limit for that joint (control range or joint force range), and a test checks
that a small target change makes a non-zero torque.

Which joint damping, armature and friction loss are right is not known from the model files.
The fidelity gate (5.4) decides: if it needs other values, they become profile fields and apply
to both profiles.

### 5.2 Playback (`play`)

Input: a profile and a commanded sequence at 50 Hz (`joints [T, 29]` motor order, `quat [T, 4]`).

The commanded sequence comes from one of two sources:

- For a normal run: `MotionSession` / `MotionPlayer` run offline on the motion file with the
  player's default settings. The sequence then has the hold, the start ramp, the dance, the
  return and the settle, as on the robot.
- For the fidelity gate: the sequence recorded on 224 (`badhit_test_cmd.npz`).

Loop, per tick: build the encoder input for this tick from the commanded sequence, as the deploy
does from a pose window (future frames, velocities, root anchor); encode to a token; decode with
the measured state; apply the PD targets for 4 physics steps. On the Dex3 profile, a PD loop
holds the fingers at the open pose in every physics step. The start is `startup_on_floor`.

The encoder input must match the controller, not the arm-gesture shortcut (section 3 gives the
formula). One function builds the encoder input from the ten future frames; the two sources
give it different frames, because they hold different data:

- A normal run keeps the windows that `MotionSession` really makes. At tick `t` the frames are
  rows 1, 6, ..., 46 of window `t - 1`, with the window's own velocities (the `window_delay`
  assumption of section 3; with a delay of 2 the frames right after a phase change differ, by
  up to 0.70 rad for `wave_x3`). The results include one run per dance with a delay of 2, to
  show whether any contact depends on this assumption. So just before a phase
  change (hold to play, play to return) the future frames do not know the change, as on the
  robot. (Measured on the real windows: a sequence-based rebuild is off by up to 0.67 rad there
  for `wave_x3`, 0.10 rad for `bad_hit`.)
- The 224 record holds only the commanded sequence, so its frames are rows of that sequence and
  the velocities are its central difference. In steady play both sources give the same input;
  a test checks that.

A test rebuilds the tokens of the 224 record and compares them with the recorded `token_state`;
this check needs no physics, so a later physics problem cannot be an encoder problem. Tests on
all three dances check the input around both phase changes.

On the Dex3 profile the run also records, over the whole dance: the largest finger joint error
(over all steps, and per finger over the steps where that finger has had no contact for 0.2 s),
the largest finger speed, MuJoCo solver warnings, and contacts inside one hand (a diagnosis
only; they are not fixed). A run with a warning, or with a free finger more than 0.5 rad off, is
invalid. The fingers are simulated with the real gains and are soft: in the first `bad_hit` run
a contact or a fast move puts a fingertip up to about 3 cm away from its open-pose place. The
contact check uses the simulated finger pose, not the open pose. The 0.5 rad limit finds a
broken simulation; it says nothing about how well the real fingers hold their pose.

The phase and the cursor of a tick describe the reference frame that the controller really gets
at that tick (one window late), so the last frame of the motion is a play frame.

Physics runs at 200 Hz. The joint state and the contacts are recorded at every physics step,
because an arm joint at 20 rad/s moves 0.4 rad in one 50 Hz tick and a short contact can fall
between two ticks.

Output per run (`run.npz`): time, the player's phase and motion cursor (so a tick maps to a
source frame), commanded joints, measured joints and velocities, pelvis height,
tilt, torque-limit fraction per joint, floor contacts, and the distances of 5.3.

Playback is deterministic: two runs with the same inputs give the same `run.npz` arrays.

### 5.3 Contact check

The hand shapes are the Dex3 URDF's collision meshes: the palm and all seven finger links of each
hand, with the fingers in the open pose.

Groups of bodies: left hand (last wrist link with the palm, and the finger links), right hand,
body (pelvis, torso, head, legs), left arm, right arm (the rest of each arm).

At every physics step (200 Hz), with `mj_geomDistance` on the recorded state:

- hand to body, hand to other hand, hand to other arm: smallest distance and the two body names;
- a hand to the floor: reported apart;
- real MuJoCo contacts between these groups.

A stretch is a run of physics steps where a distance is below `margin`. Runs less than 0.1 s apart are
joined. `contacts.json` lists per stretch: start and end time, source frame range, the two
bodies, the smallest distance, and whether a real contact happened.

`margin` default: 0.02 m. After the fidelity gate it is set to at least the largest virtual
fingertip error found there (5.4) plus 0.01 m.

Forearm-to-body distances (elbow and wrist links against the body, no hand) are listed too, as a
diagnosis. They are not fixed and do not change the verdict. The 224 runs already covered them.

Stretches in every phase count for the verdict (hold, play, return, settle), not only in play.

### 5.4 Fidelity gate

Run the default profile with the 224 commanded sequence. Compare with the 224 measured states,
aligned by the recorded tick and wall time, over the play phase.

Measures, from forward kinematics on the measured joints of the simulation and of the robot, in
the torso frame:

- wrist position: the last wrist link. Largest and RMS difference, per hand;
- wrist rotation: the angle between the two wrist orientations. Largest and RMS, per hand;
- virtual fingertip position: both joint sets are put on the Dex3 model with open fingers, and
  the far ends of the last finger links are compared (per link, the point of its collision
  shape farthest from the link origin, about 5 cm out; not the link origin). A wrist rotation error shows here as a position
  error (10 deg at 0.2 m is 3.5 cm). Largest and RMS, per hand;
- hand to hand: the difference of the vector from the left wrist to the right wrist;
- arm and waist joints: RMS and largest difference;
- coverage: the share of play ticks that have a robot sample, and the longest run without one;
- the simulated robot does not fall (tilt below 20 deg, pelvis height above 0.55 m).

Proposed pass limits (my call; the user confirms them when the first numbers are there): largest
virtual fingertip difference 0.03 m, RMS 0.015 m, coverage at least 95 %, longest run without a
sample at most 0.2 s, no fall, no solver warning. The first report also gives the errors per
hand, the time of the largest error and the lag; the limits are fixed after that.

If the gate fails: first find the cause (anchor, timing offset, gains). Tune only the profile
knobs and report each change. If it still fails, stop and report. Then the choice is A3. The work
does not go on to Dex3 results with a failed gate.

Limit of this gate: it shows how well the simulation follows a default-hand robot. No hardware
record exists for a dancing Dex3 robot, so the extra tracking error from the heavier hand is not
measured by anything here. The Dex3 result is a prediction. The margin is sized from the
default-hand error and does not guarantee the Dex3 error. The 222 hardware step is the final
check.

### 5.5 Fix (`fix`)

Input: the original motion file, the Dex3 `run.npz` and `contacts.json`.

For each stretch, on the source frames (at the file's fps):

1. Take the simulated arm joints at these frames (they include the tracking error).
2. Find a small change `dq` of the arm joints so that every hand distance (all hand pairs, not
   only the pair of the stretch) is at least `margin`. One source frame covers several physics
   steps (6 to 7 at 30 fps). The limits are taken at the step nearest to the frame and at the
   step with the smallest hand distance in the frame's span, so a contact that lies between two
   frames still moves the arm. Iterate with the distance gradient
   (nearest points from `mj_geomDistance`, Jacobians from `mj_jac`), damped least squares. Each
   frame starts from a reduced copy of the previous frame's change, so the change returns
   toward the original when the contact is over. This is a small change, not a proven smallest
   one; for a hand-hand stretch both arms move, not always by the same amount.
3. Stretches whose frames (blend included) overlap are joined first and solved as one.
4. Extend `dq` with a smooth blend to zero before and after the stretch: 0.3 s, or longer when
   needed to keep the speed of the change at or below 2.0 rad/s.
5. Add `dq` to the original motion's arm joints. This assumes the tracking error stays the same
   for a small change. The physics replay checks that.

Checks on the final blended result; a stretch that fails one is reported as not fixed: joint
position limits; every hand distance at least the margin, at every physics step of the changed
span (kinematic check on the simulated pose plus the change, interpolated between frames); the
speed of the change at most 2.0 rad/s, by the central difference and by the step between two
neighbouring frames; the change of any joint at most 0.6 rad. A blend that had to grow past
0.3 s can reach a neighbouring stretch; the joining is done again until nothing changes.

0.6 rad and 2.0 rad/s are first values, accepted in review on 2026-12-16. They manage the
quality of the fix; they are not checked safety limits for the robot. The report marks every
joint change above 0.3 rad, and a person looks at those places in the video.

Then play the fixed motion in physics on the Dex3 profile and check again. If a stretch is left,
compute the fix again from the original motion with the fix margin raised by 0.01 m (rounds do
not add up). At most 5 rounds. After that the stretch is reported as not fixed.

A stretch never crosses a phase change; it is cut there. The policy's idle stance is not part of
the dance: the 2 s after the handback and the first 0.5 s of the hold (the arms still move from
the idle stance to the hold pose) are named `idle`. Hand stretches there are reported but are
not fixed. (First run of `bad_hit`: in the idle stance both robots rest the hand on the hip; a
motion file cannot change that.) This exception is narrow: it covers only a hand near the pelvis
or a hip link in that time. A hand near the other hand, the other arm or another body part in
that time is counted as usual. The idle hip stretches are listed per case and never change a
verdict (user decision, 2026-12-16: contact in the idle stance can be ignored). A stretch in the hold or settle phase
is a stretch of the start pose and is fixed at frame 0, with the simulated hold pose of that
stretch among the limits. A
stretch in the return phase lies on the blend between the end pose and the start pose, which is
not in the file; it is reported as not fixed and needs a person's decision.

One verdict per dance:

| Verdict | When |
|---|---|
| `INVALID` | a case fell, a solver warning, or free fingers more than 0.5 rad from the open pose (a guard against an unstable hand model; a finger that a contact pushes away, or that swings in a fast move, is a result and is reported) |
| `NOT_FIXED` | case 3 has a hand stretch, or a check above failed |
| `REGRESSION` | case 4 has a hand stretch that is new or worse against case 1. A case 4 stretch is known only if case 1 has a stretch of the same kind and the same two bodies whose source frames overlap (or, outside play, in the same phase), and case 4 has no new real contact and its smallest gap is not more than 5 mm below case 1's |
| `PASS` | none of the above |

The runner refuses to start without a passed (or user-accepted) fidelity result, refuses a
margin given by hand that is below the smallest margin the fidelity result allows, and refuses
a fidelity result made with other model files or other profile gains than this run. A final file
from an earlier run is renamed before a new run starts, so a failed run never leaves a file
with the final name. The file gets
its final name `<name>_dex3.npz` only on `PASS`; before that it is a candidate file.

Output file: same keys as the original. Root pose, leg and waist joints, `fps`, `feet_level` and
`hand` are byte-identical to the original. `meta`, if present, gets a note with the source file
hash, the margin and the profile.

### 5.6 Files

The builder decides the exact layout. Suggested, to keep it small:

- `dimos/robot/unitree/g1/sonic_dance_check.py`: profile, playback, contact check, fidelity
  measures, CLI.
- `dimos/robot/unitree/g1/sonic_dance_fix.py`: the fix.
- `dimos/robot/unitree/g1/test_sonic_dance_check.py`, `test_sonic_dance_fix.py`.
- `docs/artifacts/g1_dex3_dance_check_20261216/`: a run script and the reports (md, json).

Run outputs (`run.npz`, mp4, fixed motion files) go to
`/mnt/data/jihun/g1-dex3-dance-check/<dance>/<case>/`, not into the repo. The fixed file is named
`<name>_dex3.npz`. The player lists motions by file name, so it needs no change, and both robots
can play the file. The copy into a robot's kit is part of the hardware steps.

## 6. Tests

- A made-up motion with a known hand-body contact: the check reports the stretch with the right
  frames; after the fix it is gone.
- The fix leaves root, legs, waist, `fps`, `feet_level` and `hand` byte-identical.
- The Dex3 profile's hand mass is the set value; the non-hand body masses match between the two
  models.
- Every Dex3 link (palm and seven finger links per hand) has a collision geom in the loaded
  model, and the Dex3 link masses of the MJCF equal those of `g1_29dof_with_hand.urdf`.
- Two playbacks with the same inputs give the same arrays.
- Tests that need the SONIC models or the scenes skip when the paths are not set (same pattern as
  `test_sonic_arm_sim_e2e.py`: `GEAR_SONIC_MODEL_DIR`, `GEAR_SONIC_SCENE`).

## 7. Results the user looks at

Per dance, four cases:

| Case | Motion | Hand | Purpose |
|---|---|---|---|
| 1 | original | default | fidelity gate (for `bad_hit`) and baseline |
| 2 | original | Dex3 | find the stretches |
| 3 | fixed | Dex3 | no stretch left |
| 4 | fixed | default | check before the 224 hardware run |

Each case has `video.mp4` (offscreen render, stretches marked in colour), `contacts.json` and
`run.npz`. Each dance has `report.md`:

```
bad_hit            stretches  min gap   real contact  fell  max torque-limit
1 original/default     0      0.041 m       no         no        0.12
2 original/dex3        3     -0.006 m       yes        no        0.31
3 fixed/dex3           0      0.022 m       no         no        0.29
4 fixed/default        0      0.048 m       no         no        0.12
frames changed: 212 of 1017   largest joint change: 0.19 rad (left_elbow)
fidelity gate (bad_hit): hand error max 0.021 m, RMS 0.009 m -> PASS
```

(The numbers above are made up to show the layout.)

## 8. Stages and pass conditions

| Stage | Work | Pass when |
|---|---|---|
| S1 | Profile, models, playback of `bad_hit` on the default profile | The robot finishes the dance and does not fall. Deterministic. |
| S2 | Fidelity gate against the 224 record | Limits of 5.4 hold, or the user accepts the reported numbers. |
| S3 | Contact check; case 1 and case 2 for the three dances | Reports and videos exist. The made-up motion test passes. |
| S4 | Fix; case 3 | No stretch on Dex3, no fall, checks of 5.5 hold, byte-identical parts hold. |
| S5 | Case 4 | No new stretch against case 1, no fall. Verdict `PASS`. |
| S6 | The user looks at the four results per dance | The user's go or no-go. |
| S7 | Fixed motion on 224 (hardware) | Separate step, the user's go-ahead. |
| S8 | Fixed motion on 222 (hardware) | Separate work. Controller setup, decided by the user on 2026-12-16: the demo has no navigation stack, so 222 gets a new deploy folder for the dance (the stock controller, as on 224; the navigation install with its guard is not used and not changed). Entry conditions: the player's `hand_pose` option is built and set to `fist` for 222; the new deploy folder exists on 222 with the Dex3 hands enabled in the stock controller; on that setup the player's command, planner idle and pose window messages are checked once before a dance (they are accepted on 224's stock controller; 222's copy is checked, not assumed); the person at 222 knows that this setup has no guard, as on 224 (if the player dies in a dance the controller holds its last frame); the user's hardware go-ahead. A passed simulation shows none of these. |

S1 to S5 are this work. Nothing is committed without the user's word.

## 9. Left to the builder

- The video overlay and the exact CLI.
- How distance checks at 200 Hz are kept fast (which pairs are skipped by a bounding test).

Settled since the first draft (see the plan): the encoder input, the finger gains (kp 1.5,
kd 0.1), the 224 record layout, the source of the rubber hand shape.

## 10. Open items for the user

- Dex3 mass: 0.71 kg, decided by the user on 2026-12-16. A weight measured on 222's hand would
  replace it (one profile field).
- The pass limits of 5.4 are proposals until the first numbers exist.
- The largest allowed joint change (0.6 rad) and the speed limit of the change (2.0 rad/s) are
  proposals.

- Result of the half-speed experiment (2026-12-16, `bad_hit`, Dex3 fist): the contacts are in the
  geometry of the motion. The reference joints alone, on the Dex3 fist shape, pass up to 3.2 cm
  into the body; a light hand (0.17 kg) changes almost nothing; at half speed the robot follows
  the reference more closely and touches more (12 places against 6). So the path must be
  changed; a bigger margin alone does not explain or remove the contacts. The wrist path
  changes with speed by up to 15 cm, so a fixed motion is checked for speed 1.0 only and must be
  played at that speed.
- 222 hardware setup: a new deploy folder with the stock controller (user decision). Making that
  folder on 222 is hardware-stage work (SSH) and waits for the user's go-ahead.

## 11. Review record

2026-12-16, review by the user's other session. Checked here against the source, the models and
the 224 record before the change, and all found true: the anchor uses the yaw of the base only;
the 29-DoF model has no actuator control range; the two models differ in joint damping, armature,
friction loss and foot shapes; `thumb_1_link` collides as a box; `wave_x3` is 50 fps; the URDF
hand mass is 0.69654599 kg; the player's hold is 2.0 s. The design and the plan were changed for
all of them.

2026-12-16, second review (Task 1 start approved). Changed for it: the normal run keeps the
player's real windows (phase changes); the token count is stated as 1655 different play ticks;
the fix takes the worst physics step of each frame's span; the regression rule compares bodies,
frames, real contact and gap; fingertip points are the far ends of the finger shapes; the trace
stores the pose and the contacts of one instant.

2026-12-16, review of Task 1 (approved after fixes). Code: unknown body or joint names and bad
masses are refused; the band and the start state use the pose of the same instant; the 29-DoF
mesh folder is read from that model. Plan: the window delay is an assumption and a parameter,
with a delay-2 run per dance; hold and settle contacts use the hold pose; a stale final file and
a fidelity result from another setup are refused.

2026-12-16, first physics runs (Task 2). Two rulings by the controller, for the reviewer to
check: the finger error is a result, and only free fingers more than 0.5 rad off make a run
invalid (the first rule, 0.1 rad, made every Dex3 run invalid, because contacts and fast moves
push the soft fingers 0.2 to 0.36 rad); hand contact in the idle stance is reported as `idle`
and not counted.

2026-12-16, review of Task 2 (S1 passed; approved after fixes). Code: tick records are the state
before the tick's steps; the free-finger measure is per finger and the speed is at 200 Hz; phase
and cursor follow the supplied frame; a non-finite play cursor is invalid. The 0.5 rad guard and
the fall limits are accepted. The idle exception was too wide and is now only the known
hand-hip contact, with a comparison against the original motion.

2026-12-16, user decisions after the status report: (1) contact in the idle stance is ignored,
so the comparison of idle stretches is dropped again and they are only listed; (2) the Dex3
robot dances with fists: the profile gets a hand pose, cases 2 and 3 use the fist, an open-hand
run is kept as a comparison, and the player gets a `hand_pose` option (plan Task 7), which is an
entry condition of the 222 hardware run.
