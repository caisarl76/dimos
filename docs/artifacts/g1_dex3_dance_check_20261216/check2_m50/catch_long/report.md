# catch_long: REGRESSION

verdict: REGRESSION
margin: 0.050 m (smallest allowed 0.030 m = max(0.03, clearance overestimate 16.0 mm + 10 mm); fidelity min_margin_m 0.043 m, for information only)
window delay: 1
profiles: default hand; dex3 hand, fist, 0.71 kg
fidelity gate (badhit_test_cmd.npz): fingertip path error rms 11.3/10.9 mm, p99 33.0/32.1 mm, max 56.3/43.8 mm (left/right) -> PASS

| catch_long | hand stretches | smallest gap (mm) | real contact | fell | max torque-limit |
|---|---|---|---|---|---|
| 1 original/default | 40 | -4.8 | yes | no | 0.00 |
| 2 original/dex3 | 53 | -4.3 | yes | no | 0.25 |
| 3 fixed/dex3 | 0 | 55.8 | no | no | 0.00 |
| 4 fixed/default | 5 | 42.2 | no | no | 0.00 |

frames changed: 792 of 1016   largest joint change: 0.38 rad (left_elbow) at 6.90 s (frame 207)

## Fix rounds (solved at margin + 10 mm, judged at the margin)

| round | stretches left | real contacts | smallest gap (mm) | largest total change (rad) |
|---|---|---|---|---|
| 0 | 15 | 1 | -1.9 | 0.326 |
| 1 | 5 | 0 | 45.1 | 0.346 |
| 2 | 1 | 0 | 49.5 | 0.376 |
| 3 | 0 | 0 | 55.8 | 0.384 |

fixed: yes after 4 rounds

Intervals taken below the solve aim in the last round: none

## Smallest gap per hand kind (mm; hand-hip outside the idle stance)

| kind | 1 original/default | 2 original/dex3 | 3 fixed/dex3 | 4 fixed/default |
|---|---|---|---|---|
| left_hand-body | -4.8 | -4.3 | 59.7 | 55.0 |
| right_hand-body | -1.0 | -0.6 | 60.7 | 43.6 |
| left_hand-right_hand | -2.8 | -3.9 | 58.0 | 42.2 |
| left_hand-right_arm | -1.5 | 34.6 | 60.9 | 59.7 |
| right_hand-left_arm | 24.1 | 4.5 | 65.0 | 42.2 |
| left_hand-hip | 5.1 | -0.6 | 55.8 | 65.3 |
| right_hand-hip | 8.0 | -0.7 | 59.4 | 68.4 |

## Case 4 stretches accepted by the arm-pair rule

This rule was accepted by a person on 2026-12-17: an arm-to-arm stretch of case 4 is known when case 1 has an arm-to-arm stretch of any kind in the same phase, with overlapping source frames (play) or physics steps (other phases), not deeper and not a real contact where case 1 had none. Steps are 200 Hz physics steps.

none

## Stretches below the margin

### 1 original/default: 40 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-body | left_wrist_yaw / torso | 6.80-7.10 s | -4.8 | yes |
| left_hand-body | left_wrist_yaw / torso | 20.93-21.00 s | 38.8 | no |
| left_hand-body | left_wrist_yaw / torso | 28.07-28.13 s | 46.4 | no |
| right_hand-body | right_wrist_yaw / torso | 3.80-3.93 s | 38.4 | no |
| right_hand-body | right_wrist_yaw / torso | 5.27-6.53 s | 11.7 | no |
| right_hand-body | right_wrist_yaw / torso | 13.00-13.13 s | 37.9 | no |
| right_hand-body | right_wrist_yaw / torso | 26.87-28.20 s | -1.0 | yes |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 3.70-5.07 s | -2.8 | yes |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 5.30-5.57 s | 44.0 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 8.20-8.40 s | 28.9 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 9.33-9.50 s | -2.6 | yes |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 11.07-12.10 s | -2.7 | yes |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 12.33-12.50 s | 3.8 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 17.83-17.83 s | 49.4 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 18.23-18.27 s | 20.4 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 23.77-24.03 s | 9.2 | no |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 11.13-11.90 s | -1.5 | yes |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 12.40-12.47 s | 41.3 | no |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 23.73-24.03 s | 31.9 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 3.93-4.37 s | 28.1 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 5.30-5.43 s | 47.9 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 8.23-8.40 s | 27.5 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 11.17-11.17 s | 49.8 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 18.23-18.27 s | 38.8 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 23.73-24.03 s | 24.1 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 1.53-3.00 s | 9.5 | no |
| left_hand-hip | left_wrist_yaw / left_hip_yaw | 12.17-12.20 s | 48.2 | no |
| left_hand-hip | left_wrist_yaw / left_hip_pitch | 13.50-14.00 s | 7.3 | no |
| left_hand-hip | left_wrist_yaw / left_hip_yaw | 24.33-24.60 s | 28.0 | no |
| left_hand-hip | left_wrist_yaw / left_hip_yaw | 24.83-24.97 s | 39.1 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 28.57-29.50 s | 5.1 | no |
| right_hand-hip | right_wrist_yaw / right_hip_yaw | 1.47-3.23 s | 8.0 | no |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 9.37-9.50 s | 47.2 | no |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 9.73-10.07 s | 31.6 | no |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 12.93-13.00 s | 24.7 | no |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 16.20-16.37 s | 41.2 | no |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 16.60-17.00 s | 15.7 | no |
| right_hand-hip | right_wrist_yaw / right_hip_yaw | 24.37-24.73 s | 19.2 | no |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 26.67-26.90 s | 18.5 | no |
| right_hand-hip | right_wrist_yaw / pelvis | 27.43-28.13 s | 22.0 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.1 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -1.3 | yes |

### 2 original/dex3: 53 hand stretches, 5 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-body | left_hand_index_0 / torso | 6.83-7.10 s | -4.3 | yes |
| left_hand-body | left_hand_index_1 / torso | 20.93-21.00 s | 45.1 | no |
| left_hand-body | left_hand_thumb_2 / torso | 23.57-23.77 s | 32.2 | no |
| left_hand-body | left_hand_index_1 / torso | 26.50-26.57 s | 43.9 | no |
| left_hand-body | left_hand_thumb_2 / torso | 27.13-28.17 s | 21.2 | no |
| right_hand-body | right_hand_index_1 / torso | 3.83-3.97 s | 40.1 | no |
| right_hand-body | right_hand_index_0 / torso | 5.37-6.57 s | 29.2 | no |
| right_hand-body | right_hand_thumb_1 / torso | 13.00-13.17 s | 1.1 | no |
| right_hand-body | right_hand_thumb_2 / torso | 23.53-23.77 s | 24.5 | no |
| right_hand-body | right_hand_index_1 / torso | 26.87-28.23 s | -0.6 | yes |
| left_hand-right_hand | left_hand_index_1 / right_hand_middle_0 | 3.70-5.10 s | -2.9 | yes |
| left_hand-right_hand | left_hand_index_1 / right_wrist_yaw | 5.33-5.57 s | 38.0 | no |
| left_hand-right_hand | left_hand_thumb_1 / right_hand_index_0 | 7.50-7.93 s | 29.4 | no |
| left_hand-right_hand | left_wrist_yaw / right_hand_index_0 | 8.20-8.37 s | 27.9 | no |
| left_hand-right_hand | left_hand_index_0 / right_hand_thumb_2 | 9.33-9.50 s | -3.9 | yes |
| left_hand-right_hand | left_hand_index_1 / right_hand_thumb_2 | 11.03-12.07 s | -2.6 | yes |
| left_hand-right_hand | left_hand_index_0 / right_hand_thumb_2 | 12.33-12.50 s | -2.5 | yes |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_index_0 | 17.83-17.87 s | 36.1 | no |
| left_hand-right_hand | left_hand_thumb_1 / right_hand_index_0 | 18.23-18.27 s | -3.7 | yes |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_thumb_2 | 18.63-18.67 s | 40.9 | no |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_index_0 | 19.50-19.53 s | 47.4 | no |
| left_hand-right_hand | left_hand_middle_0 / right_hand_thumb_2 | 19.90-19.93 s | 36.5 | no |
| left_hand-right_hand | left_hand_index_0 / right_hand_thumb_2 | 21.20-21.20 s | 49.3 | no |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_thumb_2 | 21.63-21.67 s | 6.1 | no |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_thumb_2 | 23.63-24.10 s | -1.6 | yes |
| left_hand-right_arm | left_hand_thumb_1 / right_wrist_pitch | 11.07-11.47 s | 34.6 | no |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 11.70-11.87 s | 40.9 | no |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 23.73-24.07 s | 37.1 | no |
| right_hand-left_arm | right_hand_middle_0 / left_wrist_pitch | 3.77-4.33 s | 6.9 | no |
| right_hand-left_arm | right_hand_index_0 / left_wrist_pitch | 7.57-7.83 s | 36.2 | no |
| right_hand-left_arm | right_hand_index_0 / left_wrist_pitch | 8.20-8.40 s | 27.7 | no |
| right_hand-left_arm | right_hand_thumb_2 / left_wrist_pitch | 18.23-18.27 s | 25.7 | no |
| right_hand-left_arm | right_hand_thumb_2 / left_wrist_pitch | 21.63-21.67 s | 42.9 | no |
| right_hand-left_arm | right_hand_thumb_1 / left_wrist_pitch | 23.73-24.07 s | 4.5 | no |
| left_hand-hip | left_hand_middle_1 / left_hip_roll | 1.33-3.03 s | -0.6 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 9.37-9.43 s | 46.2 | no |
| left_hand-hip | left_hand_middle_1 / left_hip_yaw | 12.03-12.27 s | 30.9 | no |
| left_hand-hip | left_hand_index_1 / left_hip_pitch | 13.43-14.10 s | -0.5 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 14.80-14.93 s | 27.8 | no |
| left_hand-hip | left_hand_middle_0 / left_hip_yaw | 24.20-24.70 s | 19.8 | no |
| left_hand-hip | left_hand_middle_1 / left_hip_yaw | 24.83-24.97 s | 23.7 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 28.43-29.53 s | -0.5 | yes |
| right_hand-hip | right_hand_middle_0 / right_hip_roll | 1.30-3.27 s | -0.5 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 9.33-10.10 s | 20.3 | no |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 12.07-12.27 s | 14.6 | no |
| right_hand-hip | right_hand_middle_0 / right_hip_roll | 12.87-13.03 s | 1.4 | no |
| right_hand-hip | right_hand_thumb_2 / right_hip_yaw | 14.07-14.10 s | 44.0 | no |
| right_hand-hip | right_hand_index_1 / right_hip_roll | 16.13-17.03 s | -0.7 | yes |
| right_hand-hip | right_hand_thumb_2 / pelvis | 17.50-17.60 s | 46.6 | no |
| right_hand-hip | right_hand_middle_1 / right_hip_roll | 20.73-20.73 s | 49.9 | no |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 24.27-24.93 s | -0.3 | yes |
| right_hand-hip | right_hand_thumb_1 / right_hip_pitch | 26.30-26.40 s | 47.3 | no |
| right_hand-hip | right_hand_thumb_2 / pelvis | 26.53-28.20 s | 0.3 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_hand_index_1 / right_hip_roll | idle (not counted) | -0.4 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | 35.6 | no |
| right_hand-hip | right_hand_index_1 / right_hip_roll | idle (not counted) | -2.4 | yes |

### 3 fixed/dex3: 0 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -0.5 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -2.7 | yes |

### 4 fixed/default: 5 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| right_hand-body | right_wrist_yaw / torso | 5.33-5.63 s | 43.6 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 3.90-3.93 s | 47.2 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 4.43-4.50 s | 42.2 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 7.00-7.03 s | 43.9 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 7.00-7.03 s | 42.2 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.1 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -1.2 | yes |

## Arm peak speeds (rad/s), original and fixed

| joint | original | fixed |
|---|---|---|
| left_shoulder_pitch | 18.01 | 17.90 |
| left_shoulder_roll | 5.60 | 5.55 |
| left_shoulder_yaw | 15.99 | 15.99 |
| left_elbow | 18.40 | 18.46 |
| left_wrist_roll | 8.82 | 8.87 |
| left_wrist_pitch | 3.58 | 3.79 |
| left_wrist_yaw | 8.41 | 8.41 |
| right_shoulder_pitch | 20.71 | 20.75 |
| right_shoulder_roll | 5.05 | 5.03 |
| right_shoulder_yaw | 14.25 | 14.39 |
| right_elbow | 17.85 | 18.12 |
| right_wrist_roll | 8.93 | 8.93 |
| right_wrist_pitch | 3.89 | 3.97 |
| right_wrist_yaw | 7.06 | 7.60 |

## Look at the video

- look at the video at 29.23 s: left_shoulder_roll changed 0.32 rad (frame 877)
- look at the video at 6.90 s: left_elbow changed 0.38 rad (frame 207)
- look at the video at 13.03 s: right_shoulder_yaw changed 0.31 rad (frame 391)

## What this does not show

A fixed motion is checked at playback speed 1.0 only: at half speed the arms follow the reference more closely and the paths differ by up to 15 cm. The simulation is not the robot: see README.md.
