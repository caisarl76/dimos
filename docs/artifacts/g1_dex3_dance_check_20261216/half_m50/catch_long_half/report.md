# catch_long_half: PASS

verdict: PASS
margin: 0.050 m (smallest allowed 0.030 m = max(0.03, clearance overestimate 16.0 mm + 10 mm); fidelity min_margin_m 0.043 m, for information only)
window delay: 1
profiles: default hand; dex3 hand, fist, 0.71 kg
fidelity gate (badhit_test_cmd.npz): fingertip path error rms 11.3/10.9 mm, p99 33.0/32.1 mm, max 56.3/43.8 mm (left/right) -> PASS

| catch_long_half | hand stretches | smallest gap (mm) | real contact | fell | max torque-limit |
|---|---|---|---|---|---|
| 1 original/default | 22 | 13.5 | no | no | 0.00 |
| 2 original/dex3 | 30 | 1.3 | no | no | 0.00 |
| 3 fixed/dex3 | 0 | 51.6 | no | no | 0.00 |
| 4 fixed/default | 8 | 36.0 | no | no | 0.00 |

frames changed: 396 of 1016   largest joint change: 0.22 rad (right_elbow) at 36.07 s (frame 541)

## Fix rounds (solved at margin + 10 mm, judged at the margin)

| round | stretches left | real contacts | smallest gap (mm) | largest total change (rad) |
|---|---|---|---|---|
| 0 | 0 | 0 | 51.6 | 0.218 |

fixed: yes after 1 rounds

Not fixed in the last round:

- left_hand-hip ret frames -1--1: return phase

Intervals taken below the solve aim in the last round: none

## Smallest gap per hand kind (mm; hand-hip outside the idle stance)

| kind | 1 original/default | 2 original/dex3 | 3 fixed/dex3 | 4 fixed/default |
|---|---|---|---|---|
| left_hand-body | 16.9 | 21.6 | 59.7 | 41.0 |
| right_hand-body | 13.5 | 1.3 | 53.9 | 43.4 |
| left_hand-right_hand | 26.1 | 7.7 | 52.3 | 43.4 |
| left_hand-right_arm | 52.9 | 51.9 | 67.3 | 63.7 |
| right_hand-left_arm | 37.3 | 50.7 | 56.4 | 36.0 |
| left_hand-hip | 50.2 | 32.5 | 51.6 | 67.0 |
| right_hand-hip | 57.6 | 34.2 | 56.5 | 72.4 |

## Case 4 stretches accepted by the arm-pair rule

This rule was accepted by a person on 2026-12-17: an arm-to-arm stretch of case 4 is known when case 1 has an arm-to-arm stretch of any kind in the same phase, with overlapping source frames (play) or physics steps (other phases), not deeper and not a real contact where case 1 had none. Steps are 200 Hz physics steps.

| phase | case 4 kind | case 4 bodies | case 4 steps | case 4 frames | case 4 gap (mm) | case 1 kind | case 1 bodies | case 1 steps | case 1 frames | case 1 gap (mm) |
|---|---|---|---|---|---|---|---|---|---|---|
| play | left_hand-right_hand | left_wrist_yaw_link / right_wrist_yaw_link | 3207-3219 | 208-209 | 47.8 | right_hand-left_arm | right_wrist_yaw_link / left_wrist_pitch_link | 3200-3252 | 208-212 | 37.3 |

## Stretches below the margin

### 1 original/default: 22 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-body | left_wrist_yaw / torso | 23.67-23.80 s | 40.9 | no |
| left_hand-body | left_wrist_yaw / torso | 36.73-37.00 s | 16.9 | no |
| left_hand-body | left_wrist_yaw / torso | 39.33-39.53 s | 40.2 | no |
| left_hand-body | left_wrist_yaw / torso | 41.80-42.07 s | 33.5 | no |
| right_hand-body | right_wrist_yaw / torso | 7.40-7.53 s | 49.1 | no |
| right_hand-body | right_wrist_yaw / torso | 9.13-9.53 s | 43.2 | no |
| right_hand-body | right_wrist_yaw / torso | 10.87-11.67 s | 43.6 | no |
| right_hand-body | right_wrist_yaw / torso | 11.93-12.13 s | 47.3 | no |
| right_hand-body | right_wrist_yaw / torso | 13.73-13.80 s | 49.7 | no |
| right_hand-body | right_wrist_yaw / torso | 21.87-22.27 s | 43.0 | no |
| right_hand-body | right_wrist_yaw / torso | 27.00-27.47 s | 38.8 | no |
| right_hand-body | right_wrist_yaw / torso | 35.93-36.27 s | 13.5 | no |
| right_hand-body | right_wrist_yaw / torso | 38.67-38.80 s | 42.4 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 7.67-7.73 s | 48.4 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 8.93-9.00 s | 46.2 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 10.53-10.67 s | 43.9 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 11.13-11.40 s | 26.1 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 19.00-19.13 s | 40.0 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 24.00-24.00 s | 49.6 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 28.40-28.60 s | 31.3 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 11.33-11.40 s | 48.3 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 13.87-14.13 s | 37.3 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.1 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -1.5 | yes |

### 2 original/dex3: 30 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-body | left_wrist_yaw / torso | 23.60-23.80 s | 40.1 | no |
| left_hand-body | left_hand_index_1 / torso | 36.73-37.00 s | 21.6 | no |
| left_hand-body | left_hand_index_0 / torso | 41.87-42.00 s | 41.8 | no |
| right_hand-body | right_hand_index_1 / torso | 13.73-13.87 s | 43.4 | no |
| right_hand-body | right_wrist_yaw / torso | 21.87-22.00 s | 44.8 | no |
| right_hand-body | right_hand_index_1 / torso | 22.13-22.27 s | 32.7 | no |
| right_hand-body | right_hand_index_1 / torso | 27.27-27.33 s | 48.9 | no |
| right_hand-body | right_hand_index_0 / torso | 35.87-36.27 s | 1.3 | no |
| right_hand-body | right_hand_thumb_2 / torso | 37.67-37.80 s | 48.4 | no |
| right_hand-body | right_hand_thumb_2 / torso | 38.47-38.80 s | 30.9 | no |
| right_hand-body | right_hand_index_1 / torso | 40.40-40.47 s | 49.7 | no |
| right_hand-body | right_hand_thumb_2 / torso | 42.73-43.07 s | 35.3 | no |
| right_hand-body | right_hand_thumb_2 / torso | 44.47-44.53 s | 40.7 | no |
| right_hand-body | right_hand_thumb_2 / torso | 45.47-45.60 s | 39.0 | no |
| left_hand-right_hand | left_hand_index_1 / right_hand_middle_0 | 11.13-11.40 s | 28.4 | no |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_index_0 | 15.00-15.47 s | 23.9 | no |
| left_hand-right_hand | left_hand_index_0 / right_hand_thumb_2 | 19.00-19.13 s | 20.6 | no |
| left_hand-right_hand | left_wrist_yaw / right_hand_middle_0 | 25.00-25.07 s | 40.2 | no |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_index_0 | 28.47-28.60 s | 7.7 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 18.60-18.67 s | 48.3 | no |
| left_hand-hip | left_hand_thumb_2 / pelvis | 23.67-23.87 s | 32.5 | no |
| left_hand-hip | left_hand_middle_0 / left_hip_yaw | 24.47-24.73 s | 35.2 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 28.13-28.20 s | 46.8 | no |
| left_hand-hip | left_hand_middle_0 / left_hip_yaw | 48.33-48.67 s | 44.5 | no |
| left_hand-hip | left_wrist_yaw / left_hip_pitch | 51.53-51.73 s | 42.0 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 56.80-56.87 s | 45.0 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 57.00-57.07 s | 46.7 | no |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 24.47-24.53 s | 46.5 | no |
| right_hand-hip | right_hand_middle_1 / right_hip_yaw | 28.13-28.33 s | 35.2 | no |
| right_hand-hip | right_hand_middle_1 / right_hip_roll | 41.80-42.00 s | 34.2 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.3 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -0.5 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -3.3 | yes |

### 3 fixed/dex3: 0 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -0.5 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -3.3 | yes |

### 4 fixed/default: 8 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-body | left_wrist_yaw / torso | 39.40-39.47 s | 41.0 | no |
| left_hand-body | left_wrist_yaw / torso | 41.93-42.00 s | 48.1 | no |
| right_hand-body | right_wrist_yaw / torso | 9.33-9.40 s | 48.6 | no |
| right_hand-body | right_wrist_yaw / torso | 10.87-11.67 s | 43.4 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 7.67-7.73 s | 49.3 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 8.93-9.00 s | 43.4 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 13.87-13.93 s | 47.8 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 13.87-14.13 s | 36.0 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.3 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.8 | yes |

## Arm peak speeds (rad/s), original and fixed

| joint | original | fixed |
|---|---|---|
| left_shoulder_pitch | 8.95 | 8.92 |
| left_shoulder_roll | 2.77 | 2.74 |
| left_shoulder_yaw | 8.00 | 8.00 |
| left_elbow | 9.23 | 9.23 |
| left_wrist_roll | 4.43 | 4.44 |
| left_wrist_pitch | 1.89 | 1.82 |
| left_wrist_yaw | 4.21 | 4.21 |
| right_shoulder_pitch | 10.37 | 10.32 |
| right_shoulder_roll | 2.51 | 2.51 |
| right_shoulder_yaw | 7.19 | 7.33 |
| right_elbow | 9.06 | 8.91 |
| right_wrist_roll | 4.46 | 4.46 |
| right_wrist_pitch | 1.98 | 1.98 |
| right_wrist_yaw | 3.80 | 3.87 |

## Look at the video

- no joint changed by more than 0.3 rad

## What this does not show

A fixed motion is checked at playback speed 1.0 only: at half speed the arms follow the reference more closely and the paths differ by up to 15 cm. The simulation is not the robot: see README.md.
