# wave_x3: PASS

verdict: PASS
margin: 0.030 m (smallest allowed 0.030 m = max(0.03, clearance overestimate 16.0 mm + 10 mm); fidelity min_margin_m 0.043 m, for information only)
window delay: 1
profiles: default hand; dex3 hand, fist, 0.71 kg
fidelity gate (badhit_test_cmd.npz): fingertip path error rms 11.3/10.9 mm, p99 33.0/32.1 mm, max 56.3/43.8 mm (left/right) -> PASS

| wave_x3 | hand stretches | smallest gap (mm) | real contact | fell | max torque-limit |
|---|---|---|---|---|---|
| 1 original/default | 4 | -0.6 | yes | no | 0.00 |
| 2 original/dex3 | 5 | -1.9 | yes | no | 0.00 |
| 3 fixed/dex3 | 0 | 40.5 | no | no | 0.00 |
| 4 fixed/default | 0 | 53.8 | no | no | 0.00 |

frames changed: 786 of 787   largest joint change: 0.25 rad (right_shoulder_roll) at 8.82 s (frame 441)

## Fix rounds (solved at margin + 10 mm, judged at the margin)

| round | stretches left | real contacts | smallest gap (mm) | largest total change (rad) |
|---|---|---|---|---|
| 0 | 12 | 0 | 20.0 | 0.166 |
| 1 | 0 | 0 | 40.5 | 0.247 |

fixed: yes after 2 rounds

Intervals taken below the solve aim in the last round: none

## Smallest gap per hand kind (mm; hand-hip outside the idle stance)

| kind | 1 original/default | 2 original/dex3 | 3 fixed/dex3 | 4 fixed/default |
|---|---|---|---|---|
| left_hand-body | 100.0 | 100.0 | 100.0 | 100.0 |
| right_hand-body | 100.0 | 100.0 | 100.0 | 100.0 |
| left_hand-right_hand | 100.0 | 100.0 | 100.0 | 100.0 |
| left_hand-right_arm | 100.0 | 100.0 | 100.0 | 100.0 |
| right_hand-left_arm | 100.0 | 100.0 | 100.0 | 100.0 |
| left_hand-hip | 3.2 | -1.9 | 40.6 | 68.4 |
| right_hand-hip | -0.6 | -1.7 | 40.5 | 53.8 |

## Case 4 stretches accepted by the arm-pair rule

This rule was accepted by a person on 2026-12-17: an arm-to-arm stretch of case 4 is known when case 1 has an arm-to-arm stretch of any kind in the same phase, with overlapping source frames (play) or physics steps (other phases), not deeper and not a real contact where case 1 had none. Steps are 200 Hz physics steps.

none

## Stretches below the margin

### 1 original/default: 4 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-hip | left_wrist_yaw / left_hip_roll | 4.72-5.48 s | 17.3 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 9.44-10.22 s | 17.1 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 14.18-15.24 s | 3.2 | no |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 0.56-15.20 s | -0.6 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.1 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.8 | yes |

### 2 original/dex3: 5 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 0.44-1.36 s | 6.7 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 4.56-6.08 s | -1.9 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 9.30-10.84 s | -1.4 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 14.04-15.40 s | -1.5 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | 0.36-15.40 s | -1.7 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_hand_index_1 / right_hip_roll | idle (not counted) | -0.4 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -2.7 | yes |

### 3 fixed/dex3: 0 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_hand_index_1 / right_hip_roll | idle (not counted) | -0.4 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -2.8 | yes |

### 4 fixed/default: 0 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.1 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.9 | yes |

## Arm peak speeds (rad/s), original and fixed

| joint | original | fixed |
|---|---|---|
| left_shoulder_pitch | 5.76 | 5.76 |
| left_shoulder_roll | 3.82 | 3.82 |
| left_shoulder_yaw | 5.60 | 5.60 |
| left_elbow | 4.13 | 4.13 |
| left_wrist_roll | 5.71 | 5.71 |
| left_wrist_pitch | 1.31 | 1.31 |
| left_wrist_yaw | 3.77 | 3.77 |
| right_shoulder_pitch | 0.60 | 1.51 |
| right_shoulder_roll | 0.44 | 1.73 |
| right_shoulder_yaw | 1.36 | 1.41 |
| right_elbow | 0.84 | 1.76 |
| right_wrist_roll | 0.87 | 1.02 |
| right_wrist_pitch | 0.30 | 0.75 |
| right_wrist_yaw | 0.61 | 0.62 |

## Look at the video

- no joint changed by more than 0.3 rad

## Hand stretches: fist against open hand (case 2, original motion)

| kind | bodies | time fist | time open | gap fist (mm) | gap open (mm) | where |
|---|---|---|---|---|---|---|
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 0.44-1.36 s | 0.36-1.42 s | 6.7 | -0.3 | both |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 4.56-6.08 s | 4.50-6.16 s | -1.9 | -2.4 | both |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 9.30-10.84 s | 9.24-10.90 s | -1.4 | -1.8 | both |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 14.04-15.40 s | 13.98-15.50 s | -1.5 | -1.8 | both |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | 0.36-15.40 s | 0.30-15.52 s | -1.7 | -0.8 | both |

## Hand stretches: window delay 1 against 2 (case 2, original motion)

| kind | bodies | time delay 1 | time delay 2 | gap delay 1 (mm) | gap delay 2 (mm) | where |
|---|---|---|---|---|---|---|
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 0.44-1.36 s | 0.44-1.36 s | 6.7 | 6.8 | both |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 4.56-6.08 s | 4.56-6.08 s | -1.9 | -1.7 | both |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 9.30-10.84 s | 9.30-10.84 s | -1.4 | -1.4 | both |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 14.04-15.40 s | 14.04-15.40 s | -1.5 | -1.5 | both |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | 0.36-15.40 s | 0.36-15.40 s | -1.7 | -1.8 | both |

## What this does not show

A fixed motion is checked at playback speed 1.0 only: at half speed the arms follow the reference more closely and the paths differ by up to 15 cm. The simulation is not the robot: see README.md.
