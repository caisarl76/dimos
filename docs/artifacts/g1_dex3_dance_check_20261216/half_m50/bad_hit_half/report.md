# bad_hit_half: PASS

verdict: PASS
margin: 0.050 m (smallest allowed 0.030 m = max(0.03, clearance overestimate 16.0 mm + 10 mm); fidelity min_margin_m 0.043 m, for information only)
window delay: 1
profiles: default hand; dex3 hand, fist, 0.71 kg
fidelity gate (badhit_test_cmd.npz): fingertip path error rms 11.3/10.9 mm, p99 33.0/32.1 mm, max 56.3/43.8 mm (left/right) -> PASS

| bad_hit_half | hand stretches | smallest gap (mm) | real contact | fell | max torque-limit |
|---|---|---|---|---|---|
| 1 original/default | 16 | 9.7 | no | no | 0.00 |
| 2 original/dex3 | 30 | 14.4 | no | no | 0.00 |
| 3 fixed/dex3 | 0 | 50.5 | no | no | 0.00 |
| 4 fixed/default | 9 | 33.3 | no | no | 0.00 |

frames changed: 391 of 1017   largest joint change: 0.21 rad (left_elbow) at 17.93 s (frame 269)

## Fix rounds (solved at margin + 10 mm, judged at the margin)

| round | stretches left | real contacts | smallest gap (mm) | largest total change (rad) |
|---|---|---|---|---|
| 0 | 3 | 0 | 39.7 | 0.201 |
| 1 | 1 | 0 | 45.5 | 0.211 |
| 2 | 0 | 0 | 50.5 | 0.211 |

fixed: yes after 3 rounds

The solve aimed at margin + 10 mm (60.0 mm); in the last round these intervals were taken between the judged margin (50.0 mm) and that aim (the gap is the fixer's prediction, not the physics run):

- frames 164-185: 57.9 mm

## Smallest gap per hand kind (mm; hand-hip outside the idle stance)

| kind | 1 original/default | 2 original/dex3 | 3 fixed/dex3 | 4 fixed/default |
|---|---|---|---|---|
| left_hand-body | 38.5 | 19.6 | 59.5 | 56.8 |
| right_hand-body | 9.7 | 15.8 | 59.9 | 43.9 |
| left_hand-right_hand | 19.9 | 19.0 | 50.5 | 33.3 |
| left_hand-right_arm | 48.6 | 65.2 | 79.2 | 44.8 |
| right_hand-left_arm | 45.2 | 38.1 | 61.1 | 68.0 |
| left_hand-hip | 33.5 | 14.4 | 57.6 | 63.0 |
| right_hand-hip | 59.5 | 28.2 | 56.7 | 71.1 |

## Case 4 stretches accepted by the arm-pair rule

This rule was accepted by a person on 2026-12-17: an arm-to-arm stretch of case 4 is known when case 1 has an arm-to-arm stretch of any kind in the same phase, with overlapping source frames (play) or physics steps (other phases), not deeper and not a real contact where case 1 had none. Steps are 200 Hz physics steps.

none

## Stretches below the margin

### 1 original/default: 16 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-body | left_wrist_yaw / torso | 17.87-18.00 s | 38.5 | no |
| right_hand-body | right_wrist_yaw / torso | 11.27-11.73 s | 12.5 | no |
| right_hand-body | right_wrist_yaw / torso | 17.00-17.07 s | 46.4 | no |
| right_hand-body | right_wrist_yaw / torso | 24.80-25.00 s | 41.8 | no |
| right_hand-body | right_wrist_yaw / torso | 35.33-35.87 s | 9.7 | no |
| right_hand-body | right_wrist_yaw / torso | 39.60-39.67 s | 39.9 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 12.07-12.13 s | 28.6 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 15.13-15.20 s | 19.9 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 19.07-19.07 s | 47.4 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 34.20-34.20 s | 47.2 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 41.27-41.33 s | 40.6 | no |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 12.07-12.13 s | 48.6 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 11.27-11.40 s | 45.2 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 10.93-10.93 s | 38.8 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 12.80-12.93 s | 33.5 | no |
| left_hand-hip | left_wrist_yaw / left_hip_yaw | 39.73-39.80 s | 43.3 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -1.0 | yes |

### 2 original/dex3: 30 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-body | left_hand_index_1 / torso | 17.87-18.07 s | 19.6 | no |
| left_hand-body | left_hand_index_1 / torso | 38.73-39.07 s | 41.7 | no |
| right_hand-body | right_hand_index_1 / torso | 11.33-11.67 s | 24.0 | no |
| right_hand-body | right_hand_thumb_2 / torso | 16.47-16.53 s | 48.9 | no |
| right_hand-body | right_hand_thumb_1 / torso | 24.80-25.00 s | 31.7 | no |
| right_hand-body | right_hand_index_0 / torso | 35.53-35.87 s | 15.8 | no |
| right_hand-body | right_hand_thumb_1 / torso | 39.60-39.73 s | 27.2 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 11.33-11.47 s | 43.8 | no |
| left_hand-right_hand | left_hand_index_0 / right_hand_thumb_2 | 15.13-15.27 s | 22.8 | no |
| left_hand-right_hand | left_hand_index_0 / right_hand_thumb_2 | 41.27-41.33 s | 19.0 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 11.27-11.47 s | 38.1 | no |
| right_hand-left_arm | right_hand_thumb_2 / left_shoulder_yaw | 35.33-35.40 s | 41.3 | no |
| left_hand-hip | left_hand_index_0 / left_hip_roll | 5.53-5.60 s | 48.7 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 10.80-11.00 s | 25.7 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 11.93-12.07 s | 23.0 | no |
| left_hand-hip | left_hand_index_1 / left_hip_roll | 12.73-13.00 s | 18.3 | no |
| left_hand-hip | left_hand_index_0 / left_hip_yaw | 13.73-13.80 s | 36.0 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 16.53-16.67 s | 44.8 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 20.60-20.73 s | 43.1 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 22.27-22.27 s | 49.9 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 26.93-27.07 s | 46.7 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 27.87-28.00 s | 30.2 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 35.87-36.20 s | 27.8 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_yaw | 39.67-39.87 s | 14.4 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 59.60-59.87 s | 45.5 | no |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | 10.73-10.80 s | 41.7 | no |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | 12.27-12.27 s | 48.9 | no |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 36.33-36.53 s | 28.2 | no |
| right_hand-hip | right_hand_middle_1 / right_hip_roll | 39.53-39.67 s | 32.5 | no |
| right_hand-hip | right_hand_index_0 / left_hip_roll | 56.40-56.67 s | 45.2 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -0.5 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -2.0 | yes |

### 3 fixed/dex3: 0 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -0.5 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -1.9 | yes |

### 4 fixed/default: 9 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| right_hand-body | right_wrist_yaw / torso | 11.27-11.33 s | 47.1 | no |
| right_hand-body | right_wrist_yaw / torso | 11.53-11.67 s | 43.9 | no |
| right_hand-body | right_wrist_yaw / torso | 35.27-35.33 s | 44.1 | no |
| right_hand-body | right_wrist_yaw / torso | 35.80-35.80 s | 49.7 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 12.07-12.13 s | 33.3 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 15.20-15.20 s | 48.1 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 19.07-19.07 s | 49.8 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 34.20-34.20 s | 46.4 | no |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 12.07-12.13 s | 44.8 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.1 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -1.2 | yes |

## Arm peak speeds (rad/s), original and fixed

| joint | original | fixed |
|---|---|---|
| left_shoulder_pitch | 9.15 | 9.15 |
| left_shoulder_roll | 2.80 | 2.80 |
| left_shoulder_yaw | 7.47 | 7.47 |
| left_elbow | 8.47 | 8.47 |
| left_wrist_roll | 4.53 | 4.53 |
| left_wrist_pitch | 2.39 | 2.39 |
| left_wrist_yaw | 5.85 | 5.87 |
| right_shoulder_pitch | 9.70 | 9.70 |
| right_shoulder_roll | 3.35 | 3.92 |
| right_shoulder_yaw | 8.42 | 8.36 |
| right_elbow | 8.91 | 8.93 |
| right_wrist_roll | 4.91 | 4.91 |
| right_wrist_pitch | 4.75 | 4.77 |
| right_wrist_yaw | 6.30 | 6.30 |

## Look at the video

- no joint changed by more than 0.3 rad

## What this does not show

A fixed motion is checked at playback speed 1.0 only: at half speed the arms follow the reference more closely and the paths differ by up to 15 cm. The simulation is not the robot: see README.md.
