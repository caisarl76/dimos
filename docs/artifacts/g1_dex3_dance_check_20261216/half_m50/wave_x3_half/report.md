# wave_x3_half: PASS

verdict: PASS
margin: 0.050 m (smallest allowed 0.030 m = max(0.03, clearance overestimate 16.0 mm + 10 mm); fidelity min_margin_m 0.043 m, for information only)
window delay: 1
profiles: default hand; dex3 hand, fist, 0.71 kg
fidelity gate (badhit_test_cmd.npz): fingertip path error rms 11.3/10.9 mm, p99 33.0/32.1 mm, max 56.3/43.8 mm (left/right) -> PASS

| wave_x3_half | hand stretches | smallest gap (mm) | real contact | fell | max torque-limit |
|---|---|---|---|---|---|
| 1 original/default | 0 | 75.3 | no | no | 0.00 |
| 2 original/dex3 | 0 | 55.1 | no | no | 0.00 |
| 3 fixed/dex3 | 0 | 61.0 | no | no | 0.00 |
| 4 fixed/default | 0 | 75.3 | no | no | 0.00 |

frames changed: 123 of 787   largest joint change: 0.03 rad (right_shoulder_roll) at 17.60 s (frame 440)

## Fix rounds (solved at margin + 10 mm, judged at the margin)

| round | stretches left | real contacts | smallest gap (mm) | largest total change (rad) |
|---|---|---|---|---|
| 0 | 0 | 0 | 61.0 | 0.027 |

fixed: yes after 1 rounds

Intervals taken below the solve aim in the last round: none

## Smallest gap per hand kind (mm; hand-hip outside the idle stance)

| kind | 1 original/default | 2 original/dex3 | 3 fixed/dex3 | 4 fixed/default |
|---|---|---|---|---|
| left_hand-body | 100.0 | 100.0 | 100.0 | 100.0 |
| right_hand-body | 100.0 | 100.0 | 100.0 | 100.0 |
| left_hand-right_hand | 100.0 | 100.0 | 100.0 | 100.0 |
| left_hand-right_arm | 100.0 | 100.0 | 100.0 | 100.0 |
| right_hand-left_arm | 100.0 | 100.0 | 100.0 | 100.0 |
| left_hand-hip | 75.3 | 60.9 | 61.0 | 75.3 |
| right_hand-hip | 78.1 | 55.1 | 61.0 | 78.1 |

## Case 4 stretches accepted by the arm-pair rule

This rule was accepted by a person on 2026-12-17: an arm-to-arm stretch of case 4 is known when case 1 has an arm-to-arm stretch of any kind in the same phase, with overlapping source frames (play) or physics steps (other phases), not deeper and not a real contact where case 1 had none. Steps are 200 Hz physics steps.

none

## Stretches below the margin

### 1 original/default: 0 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.1 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.7 | yes |

### 2 original/dex3: 0 hand stretches, 5 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -0.5 | yes |
| right_hand-hip | right_hand_middle_1 / right_hip_roll | idle (not counted) | 47.7 | no |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -2.2 | yes |

### 3 fixed/dex3: 0 hand stretches, 5 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -0.5 | yes |
| right_hand-hip | right_hand_middle_1 / right_hip_roll | idle (not counted) | 47.7 | no |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -2.2 | yes |

### 4 fixed/default: 0 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.1 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.7 | yes |

## Arm peak speeds (rad/s), original and fixed

| joint | original | fixed |
|---|---|---|
| left_shoulder_pitch | 2.88 | 2.88 |
| left_shoulder_roll | 1.91 | 1.91 |
| left_shoulder_yaw | 2.80 | 2.80 |
| left_elbow | 1.96 | 1.96 |
| left_wrist_roll | 2.85 | 2.85 |
| left_wrist_pitch | 0.65 | 0.65 |
| left_wrist_yaw | 1.89 | 1.89 |
| right_shoulder_pitch | 1.02 | 1.02 |
| right_shoulder_roll | 0.85 | 0.85 |
| right_shoulder_yaw | 0.80 | 0.80 |
| right_elbow | 0.89 | 0.90 |
| right_wrist_roll | 0.56 | 0.56 |
| right_wrist_pitch | 0.65 | 0.65 |
| right_wrist_yaw | 0.30 | 0.30 |

## Look at the video

- no joint changed by more than 0.3 rad

## What this does not show

A fixed motion is checked at playback speed 1.0 only: at half speed the arms follow the reference more closely and the paths differ by up to 15 cm. The simulation is not the robot: see README.md.
