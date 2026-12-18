# G1 Dex3 dance check (2026-12-16)

Offline MuJoCo playback of the dances `bad_hit`, `catch_long` and `wave_x3` through the SONIC
policy, on the default hand (robot 224) and on the Dex3 closed fist (robot 222), with a closed-loop
arm fix and a verdict per dance. Run with `run.sh` (for a new run read "A new run" first).

Status (2026-12-17): the files used on robot 222 are the 0.05 m versions of "Current results". The
user accepted all three. Run data (run.npz, videos, motion files) is not in git; it is under
`/mnt/data/jihun/g1-dex3-dance-check/` (`check2_m50/`, `half_m50/`, `check2/`; `check/` is the
earlier run).

## Files

- `fidelity.json`, `fidelity.md`: simulation against the robot-224 record (gate).
- `clearance.json`: how much more clearance the simulation shows than the measured joints of 224
  had (16.0 mm on `bad_hit`); the smallest allowed margin is `max(0.05, overestimate + 0.01)` = 0.05 m.
  The floor was 0.03 m until robot 222 was measured (below); the 0.03 m results here are older.
- `run.sh`: the three dances at the smallest allowed margin (0.05 m); with dance
  names as arguments (`run.sh bad_hit`) only those dances (`bad_hit`, `catch_long`, `wave_x3`; any
  other name is refused with exit code 2 before anything is removed or run).
- `<dance>/report.md`, `<dance>/report.json`: the result of one dance.

## The fix loop and its knobs

Each round changes the arm joints on the physics run of the round before, plays the result on the
Dex3 fist and judges that run. At most 8 rounds. A round is clear only when its physics run has no
hand stretch under the margin.

| knob | value | meaning |
|---|---|---|
| margin (`--margin`) | 0.05 m | the judged margin; a smaller value is refused |
| solve margin | margin + 0.01 m | the distance the fixer aims at |
| accept margin | = margin (fixed) | an interval is also taken when its best change keeps every limit but ends between the margin and the aim; report.md lists those of the last round, report.json those of every round (`below_aim`) |
| pull-back (`--pull-back`) | off | off: a frame that is clear keeps the change of the earlier rounds. On: each round gives such frames back to the original motion (the earlier fixer) |

The limits of the change (0.6 rad, 2.0 rad/s, joint range) are always measured against the original
motion. `accept_margin` and `pull_back` are in report.json and verdict.json.

## A new run

`run.sh` needs `OUT` and `ART` (no defaults; missing or empty: exit code 2 and nothing is done). A
run into the directories of the results below would move the approved motion files away and replace
the reports, so give every run its own, fresh two directories (`mktemp -d` makes them).
`ART` needs the two gate files first:

    cd <worktree root> &&
    OLD=docs/artifacts/g1_dex3_dance_check_20261216 &&
    export ART=$(mktemp -d "$OLD/run-XXXXXX") OUT=$(mktemp -d /mnt/data/jihun/g1-dex3-dance-check/run-XXXXXX) &&
    cp "$OLD/fidelity.json" "$OLD/clearance.json" "$ART/" &&
    bash "$OLD/run.sh"

## What a PASS covers

Counted: both hands (palm, wrist yaw link, all finger links) against the body, the head, the legs,
the other hand and the other arm, in hold, play, return and settle.

Not counted: hand against hip or pelvis in the idle stance (decided by the user); hand against its
own arm; the fingers of one hand against each other; hand against the floor (the distance is
reported only); the start-up before the session; the pause and the emergency return; playback
speeds other than 1.0. A case is INVALID (never judged by its numbers, so it cannot excuse another)
when a recorded contact of a counted kind lies in no stretch, or when a counted hand distance is a
0.0 that nothing certified. The player refuses a motion whose name holds `_dex3` (in any case)
unless the hand pose is `fist` and the speed 1.0, and it does not list the runner's
`.candidate.npz` and `.previous.npz` files.

From the start-blend change on (PR #55 review), the check includes the start blend: each case reads
the joints its robot stands in after the start-up and the hold blends from them into the start
pose, as the player does (`enter_blend`). A run whose entered joints differ by more than 0.05 rad
from the joints of its first hold tick is invalid. The saved results (`check`, `check2`,
`check2_m50`, `half_m50`) were made before this change, without the blend. For bad_hit, catch_long
and wave_x3 the hand gaps along the blend path from the recorded standing pose of robot 222 only
grow (the hands move away from the hips).

## The state of one output directory (`verdict.json`)

One output directory holds one dance and one runner at a time (a lock on `.lock`). The lock is
advisory: it protects cooperating runners of this tool. A writer that ignores it can replace a file;
the consumer's hash comparison below catches that.

Two kinds of refusal (exit 5). Before the lifecycle (the lock is held, or the directory holds
another dance): nothing is changed and verdict.json is not written. After the retirement of old
state (a gate, the margin or the profiles): verdict REFUSED is recorded.

The table is the state after a normal completion. `verdict.json` has "verdict", "dance" (an old one
without "dance" is matched by file names), "time", and for PASS also "file" and "sha256".

| verdict | exit code | files in the directory |
|---|---|---|
| RUNNING | none (a runner works, or died) | no final file, no reports |
| PASS | 0 | `<name>_dex3.npz` (its SHA-256 is in verdict.json), report.md, report.json |
| NOT_FIXED | 2 | reports; no final file; the candidate is `<name>_dex3.candidate.npz` |
| INVALID | 3 | reports; no final file |
| REGRESSION | 4 | reports; no final file |
| REFUSED | 5 | no final file (an earlier one is now `<name>_dex3.previous.npz`), no reports |
| ERROR | 1 | no final file, no reports; "reason" holds the exception |

An interrupted run can leave a PASS verdict.json with missing reports or no final file. That is not
an approval. Exit code 1 is any error that is not a refusal. A consumer must require ALL of: verdict
PASS, a "sha256" in verdict.json, and the SHA-256 of `<name>_dex3.npz` equal to it. A PASS without
"sha256", or a file with the final name without these, is not approved.

`run.sh` removes nothing in an output directory: the runner retires old state under its lock. It
copies the two reports to `<dance>/` only when the runner exited 0, 2, 3 or 4, its verdict.json
(parsed as JSON; top-level "verdict" and "dance"; for PASS the named file and its SHA-256) agrees
with the exit code, and both reports exist. Exit code 5 or 1 means no result: nothing is copied. A
copy that fails leaves no report.

## Current results (fixer of amendment 3)

"Counted (real)" as in the table of the earlier run below. No case fell; all cases are valid.

| run | dance | verdict | counted (real) case 1 / 2 / 3 / 4 | case 3 smallest gap | largest change |
|---|---|---|---|---|---|
| `check2` 0.03 m | bad_hit | PASS (arm-pair rule) | 25 (1) / 26 (6) / 0 / 3 (2) | 30.3 mm | 0.182 rad |
| | catch_long | PASS | 25 (6) / 34 (14) / 0 / 3 (0) | 36.1 mm | 0.385 rad |
| | wave_x3 | PASS | 4 (1) / 5 (4) / 0 / 0 | 40.5 mm | 0.247 rad |
| **`check2_m50` 0.05 m, used on 222** | bad_hit | PASS | 30 (1) / 38 (6) / 0 / 4 (0) | 50.2 mm | 0.248 rad |
| | catch_long | REGRESSION, accepted by the user | 40 (6) / 53 (14) / 0 / 5 (0) | 55.8 mm | 0.384 rad |
| | wave_x3 | PASS | 6 (1) / 5 (4) / 0 / 0 | 51.5 mm | 0.244 rad |
| `half_m50` 0.05 m, half speed | bad_hit_half | PASS | 16 (0) / 30 (0) / 0 / 9 (0) | 50.5 mm | 0.211 rad |
| | catch_long_half | PASS | 22 (0) / 30 (0) / 0 / 8 (0) | 51.6 mm | 0.218 rad |
| | wave_x3_half | PASS | 0 / 0 / 0 / 0 | 61.0 mm | 0.027 rad |

- catch_long at 0.05 m: REGRESSION because the default hand gets five new gaps of 42-47 mm (no
  contact). The user accepted it on 2026-12-17. The file is the candidate of that run, SHA-256
  `9d9d54cffb56d81213fabbc0c91aea5afceaa600af78bd57656603d4007c8d7c`.
- Half speed: the source is the 0.05 m file with half the fps, so the player runs it at speed 1.0.
  The changes are against that source. Played slowly WITHOUT a new fix (case 2), the 0.05 m files
  come as close as 14.4 mm (bad_hit) and 1.3 mm (catch_long): a file is valid only at the speed it
  was checked at.

## Robot 222, measured (2026-12-17)

The user ran the 0.05 m files on 222 with closed fists, at half speed and at speed 1.0. All six runs
finished and returned to the planner. For five of them (all but wave_x3_half) the controller's
feedback (joints and fingers, 50 Hz) was recorded and put on the Dex3 model:

| dance | smallest real gap | smallest in the simulation | simulation larger by at most |
|---|---|---|---|
| wave_x3 | 50.1 mm (right hand, hip, 8.8 s) | 51.5 mm | 13.1 mm |
| bad_hit | 31.1 mm (right hand, torso, 5.6 s) | 50.2 mm | 23.5 mm |
| catch_long | 32.3 mm (right hand, torso, 11.0 s) | 55.8 mm | 28.4 mm |
| bad_hit_half | 42.3 mm (left hand, hip) | 50.5 mm | 22.4 mm |
| catch_long_half | 35.6 mm (left hand, hip) | 51.6 mm | 21.8 mm |

No contact. In the 24 stretches where the original motions touch in the simulation (case 2, real
contact), the fixed motions had at least 50 mm on the robot. The simulation overestimates the gap
more with the Dex3 hand (28.4 mm) than with the default hand (16.0 mm, `clearance.json`), so the
smallest allowed margin is now 0.05 m (`MARGIN_FLOOR_M`; it was 0.03 m). The values come from joint
angles: no flex and no play in the joints. Playback with the song was not tested here.

## The earlier run (before amendment 3)

Margin 0.030 m (= max(0.03, clearance overestimate 16.0 mm + 10 mm)); profiles: default hand
(robot 224) and Dex3 closed fist, 0.71 kg (robot 222), finger kp 1.5 / kd 0.1, window delay 1.
"Counted" = hand stretches under the margin, idle stance excluded; "real" = of those, with real
contact (gap below zero). Videos: `<out>/<dance>/case1..4/video.mp4`, with
`<out>` = `/mnt/data/jihun/g1-dex3-dance-check/check`; the 0.05 m run has no video.

| dance | verdict | rounds | counted (real) case 1 / 2 / 3 / 4 | case 3 smallest gap | largest change | report | wall |
|---|---|---|---|---|---|---|---|
| bad_hit | PASS (arm-pair rule, see below) | 3 | 25 (1) / 26 (6) / 0 / 3 (1) | 34.5 mm (no stretch) | 0.182 rad right_elbow, frame 412 (13.73 s) | [bad_hit/report.md](/docs/artifacts/g1_dex3_dance_check_20261216/bad_hit/report.md) | 9.8 min |
| catch_long | NOT_FIXED | 8 | 25 (6) / 34 (14) / 2 (0) / 4 (1) | 8.1 mm | 0.221 rad left_shoulder_roll, frame 877 | [catch_long/report.md](/docs/artifacts/g1_dex3_dance_check_20261216/catch_long/report.md) | 17.3 min |
| wave_x3 | PASS | 2 | 4 (1) / 5 (4) / 0 / 0 | 35.1 mm (no stretch) | 0.242 rad right_shoulder_roll, frame 201 | [wave_x3/report.md](/docs/artifacts/g1_dex3_dance_check_20261216/wave_x3/report.md) | 8.1 min |
| bad_hit at 0.05 m (comparison) | NOT_FIXED | 8 | 30 (1) / 38 (6) / 6 (0) / 7 (0) | 3.9 mm | 0.290 rad left_shoulder_roll, frame 626 | [bad_hit_m50/report.md](/docs/artifacts/g1_dex3_dance_check_20261216/bad_hit_m50/report.md) | 12.2 min |

The catch_long, wave_x3 and 0.05 m reports were made before the arm-pair rule existed (their
verdicts do not change with it: NOT_FIXED comes before the rule, wave_x3 has no case 4 stretch).
No case fell, no solver warning, all cases valid, in every run (tilt at most 11.7 deg, pelvis height
at least 0.66 m for bad_hit and catch_long, 0.75 m for wave_x3). No change reached the 0.3 rad
review mark in any run.

- bad_hit: the fix converged (4, 2, 0 stretches left) and case 3 is clear. The first run (2026-12-17,
  9:08) ended REGRESSION because of one event at 17.3 s: case 4 (fixed motion, default hand) has a
  real contact left_wrist_yaw / right_wrist_pitch (`left_hand-right_arm`, -2.9 mm, frame 520), and
  case 1 had a real contact left_wrist_yaw / right_wrist_yaw (`left_hand-right_hand`, -8.0 mm,
  frames 519-521) and that arm pair at 3.5 mm. On 2026-12-17 the user accepted this fixed motion
  and the rule `known()` got an arm-pair addition (amendment 2): an arm-to-arm case 4 stretch is
  also known when case 1 has an arm-to-arm stretch of any kind at the same time, not deeper (no
  slack) and not a real contact where case 1 had none. `bad_hit` was run again with the
  new rule: PASS, same fixed motion (SHA-256 of the motion bytes unchanged, below). Its report lists
  the stretch the rule accepted. The accepted motion `bad_hit/bad_hit_dex3.npz` under the output
  directory, 176935 bytes, SHA-256 `d6f156977793d698875a815d0bf24dd802286b7f1175e531632433c8ddf270cf`
  (equals `sha256` in its verdict.json). It is not in git.
- catch_long: after round 1 two stretches stay for seven rounds (`left_hand-right_hand` at 4.40 s
  and 4.97 s, 27.1 mm and 8.1 mm in case 3, reason "margin"; the fixer's list of the last round is
  in report.json, `fix.not_fixed`, six entries). Case 3 has no real contact.
- wave_x3: PASS. Approved motion `wave_x3/wave_x3_dex3.npz` under the output directory, 137145
  bytes, SHA-256 `f538e3a0fe67eaa786b786fa93d8ba0cced2c2fad062a934dae7e88ec1a27169` (equals
  `sha256` in its verdict.json). It is not in git.
- bad_hit at 0.05 m: NOT_FIXED after 8 rounds (6 stretches left, smallest gap 3.9 mm). A bigger
  margin did not make the earlier fixer converge on this dance (the present one does).

Comparisons on the original motion (case 2): window delay 2 gives the same stretches as delay 1 in
all three dances (no stretch appears in only one of them, so no delay-dependent stretch was found);
the open hand shows 26 / 41 stretches that the fist does not have and the fist 16 / 26 that the open
hand does not have (bad_hit / catch_long); wave_x3 has none in only one. The tables are in each
report.

## What the simulation does not show

- It shows how well the simulation follows a default-hand robot (fidelity gate, `fidelity.json`).
  The gate reads `clearance.json` (default hand); the Dex3 measurement above is only in the floor.
- The simulated fingers hold a closed fist with a PD controller; cables are not modelled.
- Robot 222 needs the controller in `~/GR00T-WholeBodyControl-sonic-telemetry-20261001`: the one in
  `~/GR00T-WholeBodyControl` does not send `planner_reference_active`, and the player then refuses.
- A passed simulation does not show the S8 entry conditions for robot 222: the player's `hand_pose`
  option built and set to `fist`; the new deploy folder on 222 with the Dex3 hands enabled in the
  stock controller; the player's command, planner idle and pose window messages checked once on that
  setup; the person at 222 knowing that this setup has no guard (if the player dies in a dance the
  controller holds its last frame); and the user's hardware go-ahead.
- Open risk: a stretch that depends on the window delay would be named here. None was found (delay 2
  gives the same stretch lists).
