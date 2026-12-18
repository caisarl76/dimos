# bad_hit: PASS

verdict: PASS
margin: 0.030 m (smallest allowed 0.030 m = max(0.03, clearance overestimate 16.0 mm + 10 mm); fidelity min_margin_m 0.043 m, for information only)
window delay: 1
profiles: default hand; dex3 hand, fist, 0.71 kg
fidelity gate (badhit_test_cmd.npz): fingertip path error rms 11.3/10.9 mm, p99 33.0/32.1 mm, max 56.3/43.8 mm (left/right) -> PASS

| bad_hit | hand stretches | smallest gap (mm) | real contact | fell | max torque-limit |
|---|---|---|---|---|---|
| 1 original/default | 25 | -8.0 | yes | no | 0.50 |
| 2 original/dex3 | 26 | -2.2 | yes | no | 1.00 |
| 3 fixed/dex3 | 0 | 30.3 | no | no | 1.00 |
| 4 fixed/default | 3 | -7.8 | yes | no | 0.25 |

frames changed: 579 of 1017   largest joint change: 0.18 rad (right_elbow) at 13.73 s (frame 412)

## Fix rounds (solved at margin + 10 mm, judged at the margin)

| round | stretches left | real contacts | smallest gap (mm) | largest total change (rad) |
|---|---|---|---|---|
| 0 | 4 | 0 | 20.0 | 0.182 |
| 1 | 0 | 0 | 30.3 | 0.182 |

fixed: yes after 2 rounds

Intervals taken below the solve aim in the last round: none

## Smallest gap per hand kind (mm; hand-hip outside the idle stance)

| kind | 1 original/default | 2 original/dex3 | 3 fixed/dex3 | 4 fixed/default |
|---|---|---|---|---|
| left_hand-body | 62.3 | 57.2 | 55.7 | 62.2 |
| right_hand-body | 13.7 | -2.2 | 34.4 | 34.1 |
| left_hand-right_hand | -8.0 | 1.7 | 30.7 | -0.9 |
| left_hand-right_arm | 3.5 | 11.5 | 35.6 | -7.8 |
| right_hand-left_arm | 12.7 | 4.8 | 41.8 | 41.5 |
| left_hand-hip | 9.6 | -1.5 | 34.6 | 39.3 |
| right_hand-hip | 13.2 | -1.6 | 30.3 | 48.6 |

## Case 4 stretches accepted by the arm-pair rule

This rule was accepted by a person on 2026-12-17: an arm-to-arm stretch of case 4 is known when case 1 has an arm-to-arm stretch of any kind in the same phase, with overlapping source frames (play) or physics steps (other phases), not deeper and not a real contact where case 1 had none. Steps are 200 Hz physics steps.

| phase | case 4 kind | case 4 bodies | case 4 steps | case 4 frames | case 4 gap (mm) | case 1 kind | case 1 bodies | case 1 steps | case 1 frames | case 1 gap (mm) |
|---|---|---|---|---|---|---|---|---|---|---|
| play | left_hand-right_arm | left_wrist_yaw_link / right_wrist_pitch_link | 3892-3898 | 520-520 | -7.8 | left_hand-right_hand | left_wrist_yaw_link / right_wrist_yaw_link | 3889-3902 | 519-521 | -8.0 |

## Stretches below the margin

### 1 original/default: 25 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| right_hand-body | right_wrist_yaw / torso | 13.47-13.90 s | 13.7 | no |
| right_hand-body | right_wrist_yaw / torso | 17.60-17.63 s | 26.0 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 5.57-5.73 s | 7.9 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 6.00-6.03 s | 21.1 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 7.47-7.50 s | 2.9 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 14.83-14.93 s | 14.3 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 17.10-17.10 s | 28.9 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 17.30-17.37 s | -8.0 | yes |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 5.90-5.93 s | 29.2 | no |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 17.30-17.37 s | 3.5 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 5.63-5.90 s | 12.7 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 1.90-1.90 s | 29.9 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 10.13-10.23 s | 17.0 | no |
| left_hand-hip | left_wrist_yaw / left_hip_yaw | 10.37-10.53 s | 17.9 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 18.10-18.13 s | 26.8 | no |
| left_hand-hip | left_wrist_yaw / left_hip_pitch | 22.57-22.83 s | 21.6 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 23.17-23.23 s | 29.1 | no |
| left_hand-hip | left_wrist_yaw / left_hip_pitch | 23.33-23.73 s | 25.6 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 23.90-24.00 s | 28.9 | no |
| left_hand-hip | left_wrist_yaw / left_hip_pitch | 24.13-27.53 s | 9.6 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 28.47-28.50 s | 22.3 | no |
| left_hand-hip | left_wrist_yaw / left_hip_yaw | 29.97-30.07 s | 22.8 | no |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 1.50-1.90 s | 13.2 | no |
| right_hand-hip | right_wrist_yaw / right_hip_pitch | 2.10-2.37 s | 20.2 | no |
| right_hand-hip | right_wrist_yaw / right_hip_yaw | 18.53-18.60 s | 28.8 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -1.0 | yes |

### 2 original/dex3: 26 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| right_hand-body | right_hand_index_1 / torso | 13.40-13.90 s | -2.2 | yes |
| left_hand-right_hand | left_hand_index_1 / right_hand_middle_0 | 5.57-5.63 s | 1.7 | no |
| left_hand-right_hand | left_wrist_yaw / right_hand_thumb_2 | 5.93-6.00 s | 19.1 | no |
| left_hand-right_hand | left_hand_index_0 / right_hand_index_0 | 7.50-7.50 s | 26.2 | no |
| left_hand-right_hand | left_hand_index_0 / right_hand_thumb_2 | 14.63-14.70 s | 23.8 | no |
| left_hand-right_hand | left_hand_index_1 / right_hand_middle_1 | 14.87-14.97 s | 7.9 | no |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_index_0 | 17.10-17.13 s | 4.4 | no |
| left_hand-right_hand | left_hand_index_0 / right_wrist_yaw | 17.33-17.33 s | 18.5 | no |
| left_hand-right_arm | left_hand_index_1 / right_wrist_pitch | 14.90-14.93 s | 27.3 | no |
| left_hand-right_arm | left_hand_index_0 / right_wrist_pitch | 17.33-17.33 s | 11.5 | no |
| right_hand-left_arm | right_hand_thumb_2 / left_elbow | 5.57-5.97 s | 4.8 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 1.43-2.70 s | -0.6 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_pitch | 9.90-10.60 s | -1.4 | yes |
| left_hand-hip | left_hand_index_0 / left_hip_roll | 18.10-18.17 s | 20.6 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 20.83-20.87 s | 25.0 | no |
| left_hand-hip | left_hand_index_1 / left_hip_pitch | 21.40-21.60 s | 10.6 | no |
| left_hand-hip | left_hand_index_1 / left_hip_pitch | 22.17-25.50 s | 4.7 | no |
| left_hand-hip | left_hand_index_1 / left_hip_pitch | 25.73-27.57 s | 12.5 | no |
| left_hand-hip | left_hand_index_1 / left_hip_roll | 28.43-28.53 s | 19.7 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 29.83-30.33 s | -1.5 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | 1.33-2.37 s | -1.6 | yes |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 18.30-18.70 s | 15.0 | no |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 19.07-19.23 s | 19.7 | no |
| right_hand-hip | right_hand_thumb_2 / pelvis | 25.87-27.57 s | -0.2 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_pitch | 30.57-30.87 s | 4.9 | no |
| right_hand-hip | right_hand_thumb_2 / right_hip_pitch | 31.80-32.50 s | 8.1 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_hand_index_1 / right_hip_roll | idle (not counted) | -0.4 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -2.5 | yes |

### 3 fixed/dex3: 0 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_hand_index_1 / right_hip_roll | idle (not counted) | -0.4 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -2.5 | yes |

### 4 fixed/default: 3 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 7.47-7.50 s | 16.4 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 17.30-17.33 s | -0.9 | yes |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 17.33-17.33 s | -7.8 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.1 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -1.1 | yes |

## Arm peak speeds (rad/s), original and fixed

| joint | original | fixed |
|---|---|---|
| left_shoulder_pitch | 18.30 | 18.30 |
| left_shoulder_roll | 5.11 | 5.31 |
| left_shoulder_yaw | 14.94 | 14.94 |
| left_elbow | 16.94 | 16.94 |
| left_wrist_roll | 9.07 | 9.07 |
| left_wrist_pitch | 4.79 | 4.79 |
| left_wrist_yaw | 11.66 | 11.68 |
| right_shoulder_pitch | 19.39 | 19.39 |
| right_shoulder_roll | 6.69 | 6.69 |
| right_shoulder_yaw | 16.83 | 16.83 |
| right_elbow | 17.69 | 17.69 |
| right_wrist_roll | 9.83 | 9.83 |
| right_wrist_pitch | 9.45 | 9.45 |
| right_wrist_yaw | 12.61 | 12.61 |

## Look at the video

- no joint changed by more than 0.3 rad

## Hand stretches: fist against open hand (case 2, original motion)

| kind | bodies | time fist | time open | gap fist (mm) | gap open (mm) | where |
|---|---|---|---|---|---|---|
| right_hand-body | right_hand_index_1 / torso | 13.40-13.90 s | - | -2.2 | - | only in fist |
| left_hand-right_hand | left_hand_index_1 / right_hand_middle_0 | 5.57-5.63 s | - | 1.7 | - | only in fist |
| left_hand-right_hand | left_wrist_yaw / right_hand_thumb_2 | 5.93-6.00 s | 5.93-5.97 s | 19.1 | 23.2 | both |
| left_hand-right_hand | left_hand_index_0 / right_hand_index_0 | 7.50-7.50 s | - | 26.2 | - | only in fist |
| left_hand-right_hand | left_hand_index_0 / right_hand_thumb_2 | 14.63-14.70 s | - | 23.8 | - | only in fist |
| left_hand-right_hand | left_hand_index_1 / right_hand_middle_1 | 14.87-14.97 s | - | 7.9 | - | only in fist |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_index_0 | 17.10-17.13 s | - | 4.4 | - | only in fist |
| left_hand-right_hand | left_hand_index_0 / right_wrist_yaw | 17.33-17.33 s | - | 18.5 | - | only in fist |
| left_hand-right_arm | left_hand_index_1 / right_wrist_pitch | 14.90-14.93 s | - | 27.3 | - | only in fist |
| left_hand-right_arm | left_hand_index_0 / right_wrist_pitch | 17.33-17.33 s | - | 11.5 | - | only in fist |
| right_hand-left_arm | right_hand_thumb_2 / left_elbow | 5.57-5.97 s | 5.60-5.97 s | 4.8 | -1.1 | both |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 1.43-2.70 s | 1.37-2.70 s | -0.6 | -0.5 | both |
| left_hand-hip | left_hand_thumb_2 / left_hip_pitch | 9.90-10.60 s | 9.90-10.60 s | -1.4 | -1.2 | both |
| left_hand-hip | left_hand_index_0 / left_hip_roll | 18.10-18.17 s | - | 20.6 | - | only in fist |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 20.83-20.87 s | 20.83-20.90 s | 25.0 | 7.2 | both |
| left_hand-hip | left_hand_index_1 / left_hip_pitch | 21.40-21.60 s | - | 10.6 | - | only in fist |
| left_hand-hip | left_hand_index_1 / left_hip_pitch | 22.17-25.50 s | - | 4.7 | - | only in fist |
| left_hand-hip | left_hand_index_1 / left_hip_pitch | 25.73-27.57 s | - | 12.5 | - | only in fist |
| left_hand-hip | left_hand_index_1 / left_hip_roll | 28.43-28.53 s | - | 19.7 | - | only in fist |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 29.83-30.33 s | 29.80-30.40 s | -1.5 | -2.6 | both |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | 1.33-2.37 s | 1.33-2.70 s | -1.6 | -1.2 | both |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 18.30-18.70 s | - | 15.0 | - | only in fist |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 19.07-19.23 s | - | 19.7 | - | only in fist |
| right_hand-hip | right_hand_thumb_2 / pelvis | 25.87-27.57 s | 26.07-27.67 s | -0.2 | 14.3 | both |
| right_hand-hip | right_hand_thumb_2 / right_hip_pitch | 30.57-30.87 s | 30.50-30.90 s | 4.9 | -0.8 | both |
| right_hand-hip | right_hand_thumb_2 / right_hip_pitch | 31.80-32.50 s | 31.57-32.57 s | 8.1 | -0.5 | both |
| right_hand-body | right_hand_thumb_2 / torso | - | 12.43-12.50 s | - | 14.8 | only in open |
| right_hand-body | right_hand_thumb_2 / torso | - | 13.43-13.87 s | - | -0.2 | only in open |
| left_hand-right_hand | left_wrist_yaw / right_hand_middle_1 | - | 5.53-5.60 s | - | 24.9 | only in open |
| left_hand-right_hand | left_hand_index_1 / right_hand_index_1 | - | 7.47-7.50 s | - | 8.0 | only in open |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_index_0 | - | 13.17-13.20 s | - | 22.6 | only in open |
| left_hand-right_hand | left_wrist_yaw / right_hand_thumb_2 | - | 14.70-14.73 s | - | 24.6 | only in open |
| left_hand-right_hand | left_wrist_yaw / right_hand_thumb_2 | - | 14.87-14.97 s | - | 8.0 | only in open |
| left_hand-right_hand | left_hand_index_0 / right_hand_middle_1 | - | 17.10-17.13 s | - | -16.3 | only in open |
| left_hand-right_hand | left_hand_index_0 / right_hand_thumb_2 | - | 17.33-17.40 s | - | -9.1 | only in open |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | - | 14.90-14.90 s | - | 29.4 | only in open |
| right_hand-left_arm | right_hand_thumb_2 / left_wrist_pitch | - | 14.87-14.97 s | - | 16.3 | only in open |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | - | 5.40-5.43 s | - | 17.4 | only in open |
| left_hand-hip | left_hand_thumb_2 / left_hip_pitch | - | 18.03-18.13 s | - | 27.6 | only in open |
| left_hand-hip | left_hand_thumb_2 / left_hip_pitch | - | 21.43-21.60 s | - | 15.6 | only in open |
| left_hand-hip | left_hand_thumb_2 / left_hip_pitch | - | 22.17-22.33 s | - | 18.9 | only in open |
| left_hand-hip | left_hand_thumb_2 / left_hip_pitch | - | 22.50-23.30 s | - | 23.8 | only in open |
| left_hand-hip | left_wrist_yaw / left_hip_pitch | - | 24.33-24.40 s | - | 28.5 | only in open |
| left_hand-hip | left_wrist_yaw / left_hip_pitch | - | 24.57-25.47 s | - | 23.3 | only in open |
| left_hand-hip | left_wrist_yaw / left_hip_pitch | - | 25.83-26.33 s | - | 27.4 | only in open |
| left_hand-hip | left_wrist_yaw / left_hip_roll | - | 26.80-26.87 s | - | 29.8 | only in open |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | - | 31.67-32.17 s | - | 21.5 | only in open |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | - | 5.33-5.40 s | - | 13.3 | only in open |
| right_hand-hip | right_hand_thumb_2 / right_hip_pitch | - | 6.13-6.33 s | - | 4.1 | only in open |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | - | 7.87-7.90 s | - | 15.7 | only in open |
| right_hand-hip | right_hand_middle_1 / right_hip_yaw | - | 18.40-18.63 s | - | 27.2 | only in open |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | - | 19.70-19.77 s | - | 21.8 | only in open |

## Hand stretches: window delay 1 against 2 (case 2, original motion)

| kind | bodies | time delay 1 | time delay 2 | gap delay 1 (mm) | gap delay 2 (mm) | where |
|---|---|---|---|---|---|---|
| right_hand-body | right_hand_index_1 / torso | 13.40-13.90 s | 13.40-13.90 s | -2.2 | -2.2 | both |
| left_hand-right_hand | left_hand_index_1 / right_hand_middle_0 | 5.57-5.63 s | 5.57-5.63 s | 1.7 | 1.7 | both |
| left_hand-right_hand | left_wrist_yaw / right_hand_thumb_2 | 5.93-6.00 s | 5.93-6.00 s | 19.1 | 19.1 | both |
| left_hand-right_hand | left_hand_index_0 / right_hand_index_0 | 7.50-7.50 s | 7.50-7.50 s | 26.2 | 26.2 | both |
| left_hand-right_hand | left_hand_index_0 / right_hand_thumb_2 | 14.63-14.70 s | 14.63-14.70 s | 23.8 | 23.8 | both |
| left_hand-right_hand | left_hand_index_1 / right_hand_middle_1 | 14.87-14.97 s | 14.87-14.97 s | 7.9 | 7.9 | both |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_index_0 | 17.10-17.13 s | 17.10-17.13 s | 4.4 | 4.4 | both |
| left_hand-right_hand | left_hand_index_0 / right_wrist_yaw | 17.33-17.33 s | 17.33-17.33 s | 18.5 | 18.5 | both |
| left_hand-right_arm | left_hand_index_1 / right_wrist_pitch | 14.90-14.93 s | 14.90-14.93 s | 27.3 | 27.3 | both |
| left_hand-right_arm | left_hand_index_0 / right_wrist_pitch | 17.33-17.33 s | 17.33-17.33 s | 11.5 | 11.5 | both |
| right_hand-left_arm | right_hand_thumb_2 / left_elbow | 5.57-5.97 s | 5.57-5.97 s | 4.8 | 4.8 | both |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 1.43-2.70 s | 1.43-2.70 s | -0.6 | -0.6 | both |
| left_hand-hip | left_hand_thumb_2 / left_hip_pitch | 9.90-10.60 s | 9.90-10.60 s | -1.4 | -1.4 | both |
| left_hand-hip | left_hand_index_0 / left_hip_roll | 18.10-18.17 s | 18.10-18.17 s | 20.6 | 20.6 | both |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 20.83-20.87 s | 20.83-20.87 s | 25.0 | 25.0 | both |
| left_hand-hip | left_hand_index_1 / left_hip_pitch | 21.40-21.60 s | 21.40-21.60 s | 10.6 | 10.6 | both |
| left_hand-hip | left_hand_index_1 / left_hip_pitch | 22.17-25.50 s | 22.17-25.50 s | 4.7 | 4.7 | both |
| left_hand-hip | left_hand_index_1 / left_hip_pitch | 25.73-27.57 s | 25.73-27.57 s | 12.5 | 12.5 | both |
| left_hand-hip | left_hand_index_1 / left_hip_roll | 28.43-28.53 s | 28.43-28.53 s | 19.7 | 19.7 | both |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 29.83-30.33 s | 29.83-30.33 s | -1.5 | -1.5 | both |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | 1.33-2.37 s | 1.33-2.37 s | -1.6 | -1.6 | both |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 18.30-18.70 s | 18.30-18.70 s | 15.0 | 15.0 | both |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 19.07-19.23 s | 19.07-19.23 s | 19.7 | 19.7 | both |
| right_hand-hip | right_hand_thumb_2 / pelvis | 25.87-27.57 s | 25.87-27.57 s | -0.2 | -0.2 | both |
| right_hand-hip | right_hand_thumb_2 / right_hip_pitch | 30.57-30.87 s | 30.57-30.87 s | 4.9 | 4.9 | both |
| right_hand-hip | right_hand_thumb_2 / right_hip_pitch | 31.80-32.50 s | 31.80-32.50 s | 8.1 | 8.1 | both |

## What this does not show

A fixed motion is checked at playback speed 1.0 only: at half speed the arms follow the reference more closely and the paths differ by up to 15 cm. The simulation is not the robot: see README.md.
