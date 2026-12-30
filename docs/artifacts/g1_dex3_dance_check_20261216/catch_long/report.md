# catch_long: NOT_FIXED

verdict: NOT_FIXED
margin: 0.030 m (smallest allowed 0.030 m = max(0.03, clearance overestimate 16.0 mm + 10 mm); fidelity min_margin_m 0.043 m, for information only)
window delay: 1
profiles: default hand; dex3 hand, fist, 0.71 kg
fidelity gate (badhit_test_cmd.npz): fingertip path error rms 11.3/10.9 mm, p99 33.0/32.1 mm, max 56.3/43.8 mm (left/right) -> PASS

| catch_long | hand stretches | smallest gap (mm) | real contact | fell | max torque-limit |
|---|---|---|---|---|---|
| 1 original/default | 25 | -4.8 | yes | no | 0.00 |
| 2 original/dex3 | 34 | -4.3 | yes | no | 0.25 |
| 3 fixed/dex3 | 2 | 8.1 | no | no | 0.00 |
| 4 fixed/default | 4 | -0.0 | yes | no | 0.00 |

frames changed: 611 of 1016   largest joint change: 0.22 rad (left_shoulder_roll) at 29.23 s (frame 877)

## Fix rounds (solved at margin + 10 mm, judged at the margin)

| round | stretches left | real contacts | smallest gap (mm) | largest total change (rad) |
|---|---|---|---|---|
| 0 | 14 | 2 | -6.0 | 0.221 |
| 1 | 2 | 0 | 8.1 | 0.221 |
| 2 | 2 | 0 | 8.1 | 0.221 |
| 3 | 2 | 0 | 8.1 | 0.221 |
| 4 | 2 | 0 | 8.1 | 0.221 |
| 5 | 2 | 0 | 8.1 | 0.221 |
| 6 | 2 | 0 | 8.1 | 0.221 |
| 7 | 2 | 0 | 8.1 | 0.221 |

fixed: no after 8 rounds

Not fixed in the last round:

- right_hand-body play frames 115-120: margin
- left_hand-right_hand play frames 131-134: margin
- left_hand-right_hand play frames 147-151: margin
- left_hand-right_hand play frames 162-163: margin
- right_hand-body play frames 168-170: margin
- left_hand-right_hand play frames 713-716: margin

## Smallest gap per hand kind (mm; hand-hip outside the idle stance)

| kind | 1 original/default | 2 original/dex3 | 3 fixed/dex3 | 4 fixed/default |
|---|---|---|---|---|
| left_hand-body | -4.8 | -4.3 | 41.7 | 39.4 |
| right_hand-body | -1.0 | -0.6 | 33.6 | 16.3 |
| left_hand-right_hand | -2.8 | -3.9 | 8.1 | -0.0 |
| left_hand-right_arm | -1.5 | 34.6 | 43.1 | 28.9 |
| right_hand-left_arm | 24.1 | 4.5 | 40.1 | 38.9 |
| left_hand-hip | 5.1 | -0.6 | 40.2 | 36.3 |
| right_hand-hip | 8.0 | -0.7 | 40.5 | 50.9 |

## Stretches below the margin

### 1 original/default: 25 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-body | left_wrist_yaw / torso | 6.83-7.03 s | -4.8 | yes |
| right_hand-body | right_wrist_yaw / torso | 5.37-5.73 s | 11.7 | no |
| right_hand-body | right_wrist_yaw / torso | 6.13-6.30 s | 27.2 | no |
| right_hand-body | right_wrist_yaw / torso | 26.90-28.13 s | -1.0 | yes |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 3.73-5.03 s | -2.8 | yes |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 8.30-8.33 s | 28.9 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 9.33-9.50 s | -2.6 | yes |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 11.10-12.03 s | -2.7 | yes |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 12.33-12.50 s | 3.8 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 18.23-18.27 s | 20.4 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 23.80-23.97 s | 9.2 | no |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 11.47-11.87 s | -1.5 | yes |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 4.10-4.20 s | 28.1 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 8.30-8.33 s | 27.5 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 23.87-23.97 s | 24.1 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 1.80-2.93 s | 9.5 | no |
| left_hand-hip | left_wrist_yaw / left_hip_pitch | 13.53-13.97 s | 7.3 | no |
| left_hand-hip | left_wrist_yaw / left_hip_yaw | 24.47-24.53 s | 28.0 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 28.73-29.47 s | 5.1 | no |
| right_hand-hip | right_wrist_yaw / right_hip_yaw | 1.60-2.67 s | 8.0 | no |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 12.93-12.97 s | 24.7 | no |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 16.70-16.93 s | 15.7 | no |
| right_hand-hip | right_wrist_yaw / right_hip_yaw | 24.47-24.63 s | 19.2 | no |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 26.77-26.87 s | 18.5 | no |
| right_hand-hip | right_wrist_yaw / pelvis | 27.53-27.77 s | 22.0 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.1 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -1.3 | yes |

### 2 original/dex3: 34 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-body | left_hand_index_0 / torso | 6.87-7.03 s | -4.3 | yes |
| left_hand-body | left_hand_thumb_2 / torso | 27.27-27.73 s | 21.2 | no |
| left_hand-body | left_hand_thumb_2 / torso | 27.93-28.13 s | 27.5 | no |
| right_hand-body | right_hand_index_0 / torso | 6.20-6.33 s | 29.2 | no |
| right_hand-body | right_hand_thumb_1 / torso | 13.00-13.13 s | 1.1 | no |
| right_hand-body | right_hand_thumb_2 / torso | 23.60-23.70 s | 24.5 | no |
| right_hand-body | right_hand_index_1 / torso | 26.90-28.20 s | -0.6 | yes |
| left_hand-right_hand | left_hand_index_1 / right_hand_middle_0 | 3.73-5.07 s | -2.9 | yes |
| left_hand-right_hand | left_hand_thumb_1 / right_hand_index_0 | 7.57-7.60 s | 29.4 | no |
| left_hand-right_hand | left_wrist_yaw / right_hand_index_0 | 8.23-8.30 s | 27.9 | no |
| left_hand-right_hand | left_hand_index_0 / right_hand_thumb_2 | 9.37-9.50 s | -3.9 | yes |
| left_hand-right_hand | left_hand_index_1 / right_hand_thumb_2 | 11.03-12.00 s | -2.6 | yes |
| left_hand-right_hand | left_hand_index_0 / right_hand_thumb_2 | 12.37-12.50 s | -2.5 | yes |
| left_hand-right_hand | left_hand_thumb_1 / right_hand_index_0 | 18.23-18.27 s | -3.7 | yes |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_thumb_2 | 21.63-21.67 s | 6.1 | no |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_thumb_2 | 23.67-24.07 s | -1.6 | yes |
| right_hand-left_arm | right_hand_middle_0 / left_wrist_pitch | 3.93-4.13 s | 6.9 | no |
| right_hand-left_arm | right_hand_index_0 / left_wrist_pitch | 8.23-8.30 s | 27.7 | no |
| right_hand-left_arm | right_hand_thumb_2 / left_wrist_pitch | 18.23-18.23 s | 25.7 | no |
| right_hand-left_arm | right_hand_thumb_1 / left_wrist_pitch | 23.87-24.00 s | 4.5 | no |
| left_hand-hip | left_hand_middle_1 / left_hip_roll | 1.53-3.00 s | -0.6 | yes |
| left_hand-hip | left_hand_index_1 / left_hip_pitch | 13.60-14.07 s | -0.5 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 14.87-14.90 s | 27.8 | no |
| left_hand-hip | left_hand_middle_0 / left_hip_yaw | 24.40-24.57 s | 19.8 | no |
| left_hand-hip | left_hand_middle_1 / left_hip_yaw | 24.87-24.93 s | 23.7 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 28.57-29.50 s | -0.5 | yes |
| right_hand-hip | right_hand_middle_0 / right_hip_roll | 1.43-3.23 s | -0.5 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 9.77-10.07 s | 20.3 | no |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 12.10-12.23 s | 14.6 | no |
| right_hand-hip | right_hand_middle_0 / right_hip_roll | 12.90-13.00 s | 1.4 | no |
| right_hand-hip | right_hand_index_1 / right_hip_roll | 16.20-17.03 s | -0.7 | yes |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 24.43-24.90 s | -0.3 | yes |
| right_hand-hip | right_hand_index_0 / right_hip_roll | 26.70-26.93 s | 15.5 | no |
| right_hand-hip | right_hand_thumb_2 / pelvis | 27.40-28.20 s | 0.3 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_hand_index_1 / right_hip_roll | idle (not counted) | -0.4 | yes |
| right_hand-hip | right_hand_index_1 / right_hip_roll | idle (not counted) | -2.4 | yes |

### 3 fixed/dex3: 2 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-right_hand | left_wrist_yaw / right_hand_thumb_2 | 4.40-4.47 s | 27.1 | no |
| left_hand-right_hand | left_wrist_yaw / right_hand_middle_0 | 4.97-5.03 s | 8.1 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_hand_index_1 / right_hip_roll | idle (not counted) | -0.4 | yes |
| right_hand-hip | right_hand_index_1 / right_hip_roll | idle (not counted) | -2.3 | yes |

### 4 fixed/default: 4 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| right_hand-body | right_wrist_yaw / torso | 5.37-5.70 s | 16.3 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 4.97-5.07 s | -0.0 | yes |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 11.27-11.37 s | 22.7 | no |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 11.30-11.33 s | 28.9 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.1 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -1.4 | yes |

## Arm peak speeds (rad/s), original and fixed

| joint | original | fixed |
|---|---|---|
| left_shoulder_pitch | 18.01 | 18.01 |
| left_shoulder_roll | 5.60 | 5.53 |
| left_shoulder_yaw | 15.99 | 15.99 |
| left_elbow | 18.40 | 18.40 |
| left_wrist_roll | 8.82 | 8.83 |
| left_wrist_pitch | 3.58 | 3.61 |
| left_wrist_yaw | 8.41 | 8.41 |
| right_shoulder_pitch | 20.71 | 20.69 |
| right_shoulder_roll | 5.05 | 5.02 |
| right_shoulder_yaw | 14.25 | 14.34 |
| right_elbow | 17.85 | 17.98 |
| right_wrist_roll | 8.93 | 8.93 |
| right_wrist_pitch | 3.89 | 3.89 |
| right_wrist_yaw | 7.06 | 7.03 |

## Look at the video

- no joint changed by more than 0.3 rad

## Hand stretches: fist against open hand (case 2, original motion)

| kind | bodies | time fist | time open | gap fist (mm) | gap open (mm) | where |
|---|---|---|---|---|---|---|
| left_hand-body | left_hand_index_0 / torso | 6.87-7.03 s | 6.87-7.07 s | -4.3 | -2.9 | both |
| left_hand-body | left_hand_thumb_2 / torso | 27.27-27.73 s | 27.27-27.77 s | 21.2 | 18.3 | both |
| left_hand-body | left_hand_thumb_2 / torso | 27.93-28.13 s | - | 27.5 | - | only in fist |
| right_hand-body | right_hand_index_0 / torso | 6.20-6.33 s | - | 29.2 | - | only in fist |
| right_hand-body | right_hand_thumb_1 / torso | 13.00-13.13 s | - | 1.1 | - | only in fist |
| right_hand-body | right_hand_thumb_2 / torso | 23.60-23.70 s | 23.60-23.77 s | 24.5 | 20.6 | both |
| right_hand-body | right_hand_index_1 / torso | 26.90-28.20 s | - | -0.6 | - | only in fist |
| left_hand-right_hand | left_hand_index_1 / right_hand_middle_0 | 3.73-5.07 s | - | -2.9 | - | only in fist |
| left_hand-right_hand | left_hand_thumb_1 / right_hand_index_0 | 7.57-7.60 s | - | 29.4 | - | only in fist |
| left_hand-right_hand | left_wrist_yaw / right_hand_index_0 | 8.23-8.30 s | - | 27.9 | - | only in fist |
| left_hand-right_hand | left_hand_index_0 / right_hand_thumb_2 | 9.37-9.50 s | - | -3.9 | - | only in fist |
| left_hand-right_hand | left_hand_index_1 / right_hand_thumb_2 | 11.03-12.00 s | - | -2.6 | - | only in fist |
| left_hand-right_hand | left_hand_index_0 / right_hand_thumb_2 | 12.37-12.50 s | - | -2.5 | - | only in fist |
| left_hand-right_hand | left_hand_thumb_1 / right_hand_index_0 | 18.23-18.27 s | - | -3.7 | - | only in fist |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_thumb_2 | 21.63-21.67 s | 21.63-21.70 s | 6.1 | -10.5 | both |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_thumb_2 | 23.67-24.07 s | 23.57-24.17 s | -1.6 | -2.5 | both |
| right_hand-left_arm | right_hand_middle_0 / left_wrist_pitch | 3.93-4.13 s | - | 6.9 | - | only in fist |
| right_hand-left_arm | right_hand_index_0 / left_wrist_pitch | 8.23-8.30 s | - | 27.7 | - | only in fist |
| right_hand-left_arm | right_hand_thumb_2 / left_wrist_pitch | 18.23-18.23 s | - | 25.7 | - | only in fist |
| right_hand-left_arm | right_hand_thumb_1 / left_wrist_pitch | 23.87-24.00 s | - | 4.5 | - | only in fist |
| left_hand-hip | left_hand_middle_1 / left_hip_roll | 1.53-3.00 s | - | -0.6 | - | only in fist |
| left_hand-hip | left_hand_index_1 / left_hip_pitch | 13.60-14.07 s | - | -0.5 | - | only in fist |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 14.87-14.90 s | 14.77-14.93 s | 27.8 | 4.3 | both |
| left_hand-hip | left_hand_middle_0 / left_hip_yaw | 24.40-24.57 s | - | 19.8 | - | only in fist |
| left_hand-hip | left_hand_middle_1 / left_hip_yaw | 24.87-24.93 s | - | 23.7 | - | only in fist |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 28.57-29.50 s | 28.43-29.57 s | -0.5 | -1.1 | both |
| right_hand-hip | right_hand_middle_0 / right_hip_roll | 1.43-3.23 s | - | -0.5 | - | only in fist |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 9.77-10.07 s | - | 20.3 | - | only in fist |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 12.10-12.23 s | - | 14.6 | - | only in fist |
| right_hand-hip | right_hand_middle_0 / right_hip_roll | 12.90-13.00 s | - | 1.4 | - | only in fist |
| right_hand-hip | right_hand_index_1 / right_hip_roll | 16.20-17.03 s | - | -0.7 | - | only in fist |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 24.43-24.90 s | 24.50-24.67 s | -0.3 | 20.1 | both |
| right_hand-hip | right_hand_index_0 / right_hip_roll | 26.70-26.93 s | - | 15.5 | - | only in fist |
| right_hand-hip | right_hand_thumb_2 / pelvis | 27.40-28.20 s | - | 0.3 | - | only in fist |
| left_hand-body | left_hand_thumb_2 / torso | - | 23.67-23.67 s | - | 29.8 | only in open |
| right_hand-body | right_hand_thumb_2 / torso | - | 12.97-13.20 s | - | -3.8 | only in open |
| right_hand-body | right_hand_thumb_2 / torso | - | 17.33-17.53 s | - | 24.3 | only in open |
| right_hand-body | right_wrist_yaw / torso | - | 26.97-28.13 s | - | 5.4 | only in open |
| left_hand-right_hand | left_wrist_yaw / right_hand_middle_1 | - | 3.77-5.67 s | - | -4.3 | only in open |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_index_1 | - | 7.07-7.10 s | - | 24.7 | only in open |
| left_hand-right_hand | left_hand_thumb_2 / right_wrist_yaw | - | 7.53-7.83 s | - | 7.1 | only in open |
| left_hand-right_hand | left_hand_index_1 / right_hand_middle_1 | - | 9.37-9.50 s | - | -1.5 | only in open |
| left_hand-right_hand | left_hand_index_1 / right_wrist_yaw | - | 11.03-11.93 s | - | -2.1 | only in open |
| left_hand-right_hand | left_hand_index_1 / right_hand_middle_0 | - | 12.37-12.47 s | - | 13.7 | only in open |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_thumb_2 | - | 17.87-17.87 s | - | 21.6 | only in open |
| left_hand-right_hand | left_hand_thumb_2 / right_wrist_yaw | - | 18.23-18.27 s | - | 6.8 | only in open |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_thumb_2 | - | 18.63-18.67 s | - | 25.8 | only in open |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_thumb_2 | - | 19.50-19.50 s | - | 19.4 | only in open |
| left_hand-right_hand | left_hand_thumb_1 / right_hand_thumb_2 | - | 19.90-19.90 s | - | 24.6 | only in open |
| left_hand-right_arm | left_hand_index_0 / right_wrist_pitch | - | 4.83-4.93 s | - | 24.3 | only in open |
| left_hand-right_arm | left_hand_thumb_2 / right_wrist_pitch | - | 11.07-11.73 s | - | -3.3 | only in open |
| left_hand-right_arm | left_hand_thumb_2 / right_wrist_pitch | - | 21.63-21.67 s | - | 25.3 | only in open |
| right_hand-left_arm | right_hand_middle_1 / left_wrist_pitch | - | 5.23-5.60 s | - | 0.9 | only in open |
| right_hand-left_arm | right_hand_thumb_2 / left_wrist_pitch | - | 11.07-11.87 s | - | -0.4 | only in open |
| right_hand-left_arm | right_hand_thumb_2 / left_wrist_pitch | - | 12.40-12.47 s | - | 24.2 | only in open |
| right_hand-left_arm | right_hand_thumb_2 / left_wrist_pitch | - | 23.83-24.10 s | - | -1.7 | only in open |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | - | 1.53-2.97 s | - | 5.7 | only in open |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | - | 9.33-9.40 s | - | 25.9 | only in open |
| left_hand-hip | left_hand_thumb_2 / pelvis | - | 11.90-12.00 s | - | 16.1 | only in open |
| left_hand-hip | left_wrist_yaw / left_hip_yaw | - | 12.13-12.20 s | - | 28.1 | only in open |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | - | 12.60-12.70 s | - | 8.3 | only in open |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | - | 13.40-13.43 s | - | 24.7 | only in open |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | - | 13.67-14.10 s | - | 1.8 | only in open |
| left_hand-hip | left_hand_middle_1 / left_hip_yaw | - | 24.30-24.60 s | - | 7.4 | only in open |
| left_hand-hip | left_hand_thumb_2 / left_hip_pitch | - | 25.37-25.40 s | - | 28.6 | only in open |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | - | 25.73-25.80 s | - | 26.4 | only in open |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | - | 1.47-3.27 s | - | -0.8 | only in open |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | - | 9.80-10.10 s | - | 18.1 | only in open |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | - | 12.83-13.00 s | - | 16.8 | only in open |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | - | 14.03-14.10 s | - | 23.8 | only in open |
| right_hand-hip | right_hand_thumb_2 / right_hip_pitch | - | 16.40-17.07 s | - | -0.5 | only in open |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | - | 20.70-20.83 s | - | 28.7 | only in open |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | - | 24.80-25.00 s | - | 2.8 | only in open |
| right_hand-hip | right_hand_thumb_2 / right_hip_pitch | - | 26.20-26.63 s | - | -1.6 | only in open |
| right_hand-hip | right_hand_index_1 / pelvis | - | 27.57-27.77 s | - | 21.2 | only in open |

## Hand stretches: window delay 1 against 2 (case 2, original motion)

| kind | bodies | time delay 1 | time delay 2 | gap delay 1 (mm) | gap delay 2 (mm) | where |
|---|---|---|---|---|---|---|
| left_hand-body | left_hand_index_0 / torso | 6.87-7.03 s | 6.87-7.03 s | -4.3 | -4.3 | both |
| left_hand-body | left_hand_thumb_2 / torso | 27.27-27.73 s | 27.27-27.73 s | 21.2 | 21.2 | both |
| left_hand-body | left_hand_thumb_2 / torso | 27.93-28.13 s | 27.93-28.13 s | 27.5 | 27.5 | both |
| right_hand-body | right_hand_index_0 / torso | 6.20-6.33 s | 6.20-6.33 s | 29.2 | 29.2 | both |
| right_hand-body | right_hand_thumb_1 / torso | 13.00-13.13 s | 13.00-13.13 s | 1.1 | 1.1 | both |
| right_hand-body | right_hand_thumb_2 / torso | 23.60-23.70 s | 23.60-23.70 s | 24.5 | 24.5 | both |
| right_hand-body | right_hand_index_1 / torso | 26.90-28.20 s | 26.90-28.20 s | -0.6 | -0.6 | both |
| left_hand-right_hand | left_hand_index_1 / right_hand_middle_0 | 3.73-5.07 s | 3.73-5.07 s | -2.9 | -2.9 | both |
| left_hand-right_hand | left_hand_thumb_1 / right_hand_index_0 | 7.57-7.60 s | 7.57-7.60 s | 29.4 | 29.4 | both |
| left_hand-right_hand | left_wrist_yaw / right_hand_index_0 | 8.23-8.30 s | 8.23-8.30 s | 27.9 | 27.9 | both |
| left_hand-right_hand | left_hand_index_0 / right_hand_thumb_2 | 9.37-9.50 s | 9.37-9.50 s | -3.9 | -3.9 | both |
| left_hand-right_hand | left_hand_index_1 / right_hand_thumb_2 | 11.03-12.00 s | 11.03-12.00 s | -2.6 | -2.6 | both |
| left_hand-right_hand | left_hand_index_0 / right_hand_thumb_2 | 12.37-12.50 s | 12.37-12.50 s | -2.5 | -2.5 | both |
| left_hand-right_hand | left_hand_thumb_1 / right_hand_index_0 | 18.23-18.27 s | 18.23-18.27 s | -3.7 | -3.7 | both |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_thumb_2 | 21.63-21.67 s | 21.63-21.67 s | 6.1 | 6.1 | both |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_thumb_2 | 23.67-24.07 s | 23.67-24.07 s | -1.6 | -1.6 | both |
| right_hand-left_arm | right_hand_middle_0 / left_wrist_pitch | 3.93-4.13 s | 3.93-4.13 s | 6.9 | 6.9 | both |
| right_hand-left_arm | right_hand_index_0 / left_wrist_pitch | 8.23-8.30 s | 8.23-8.30 s | 27.7 | 27.7 | both |
| right_hand-left_arm | right_hand_thumb_2 / left_wrist_pitch | 18.23-18.23 s | 18.23-18.23 s | 25.7 | 25.7 | both |
| right_hand-left_arm | right_hand_thumb_1 / left_wrist_pitch | 23.87-24.00 s | 23.87-24.00 s | 4.5 | 4.5 | both |
| left_hand-hip | left_hand_middle_1 / left_hip_roll | 1.53-3.00 s | 1.53-3.00 s | -0.6 | -0.6 | both |
| left_hand-hip | left_hand_index_1 / left_hip_pitch | 13.60-14.07 s | 13.60-14.07 s | -0.5 | -0.5 | both |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 14.87-14.90 s | 14.87-14.90 s | 27.8 | 27.8 | both |
| left_hand-hip | left_hand_middle_0 / left_hip_yaw | 24.40-24.57 s | 24.40-24.57 s | 19.8 | 19.8 | both |
| left_hand-hip | left_hand_middle_1 / left_hip_yaw | 24.87-24.93 s | 24.87-24.93 s | 23.7 | 23.7 | both |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 28.57-29.50 s | 28.57-29.50 s | -0.5 | -0.5 | both |
| right_hand-hip | right_hand_middle_0 / right_hip_roll | 1.43-3.23 s | 1.43-3.23 s | -0.5 | -0.5 | both |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 9.77-10.07 s | 9.77-10.07 s | 20.3 | 20.3 | both |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 12.10-12.23 s | 12.10-12.23 s | 14.6 | 14.6 | both |
| right_hand-hip | right_hand_middle_0 / right_hip_roll | 12.90-13.00 s | 12.90-13.00 s | 1.4 | 1.4 | both |
| right_hand-hip | right_hand_index_1 / right_hip_roll | 16.20-17.03 s | 16.20-17.03 s | -0.7 | -0.7 | both |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 24.43-24.90 s | 24.43-24.90 s | -0.3 | -0.3 | both |
| right_hand-hip | right_hand_index_0 / right_hip_roll | 26.70-26.93 s | 26.70-26.93 s | 15.5 | 15.5 | both |
| right_hand-hip | right_hand_thumb_2 / pelvis | 27.40-28.20 s | 27.40-28.20 s | 0.3 | 0.3 | both |

## What this does not show

A fixed motion is checked at playback speed 1.0 only: at half speed the arms follow the reference more closely and the paths differ by up to 15 cm. The simulation is not the robot: see README.md.
