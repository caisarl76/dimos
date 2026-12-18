# bad_hit: NOT_FIXED

verdict: NOT_FIXED
margin: 0.050 m (smallest allowed 0.030 m = max(0.03, clearance overestimate 16.0 mm + 10 mm); fidelity min_margin_m 0.043 m, for information only)
window delay: 1
profiles: default hand; dex3 hand, fist, 0.71 kg
fidelity gate (badhit_test_cmd.npz): fingertip path error rms 11.3/10.9 mm, p99 33.0/32.1 mm, max 56.3/43.8 mm (left/right) -> PASS

| bad_hit | hand stretches | smallest gap (mm) | real contact | fell | max torque-limit |
|---|---|---|---|---|---|
| 1 original/default | 30 | -8.0 | yes | no | 0.50 |
| 2 original/dex3 | 38 | -2.2 | yes | no | 1.00 |
| 3 fixed/dex3 | 6 | 3.9 | no | no | 1.00 |
| 4 fixed/default | 7 | 2.9 | no | no | 0.00 |

frames changed: 716 of 1017   largest joint change: 0.29 rad (left_shoulder_roll) at 20.87 s (frame 626)

## Fix rounds (solved at margin + 10 mm, judged at the margin)

| round | stretches left | real contacts | smallest gap (mm) | largest total change (rad) |
|---|---|---|---|---|
| 0 | 12 | 0 | 3.1 | 0.248 |
| 1 | 8 | 0 | 3.7 | 0.248 |
| 2 | 6 | 0 | 3.8 | 0.248 |
| 3 | 6 | 0 | 3.8 | 0.248 |
| 4 | 6 | 0 | 3.9 | 0.273 |
| 5 | 6 | 0 | 3.9 | 0.283 |
| 6 | 6 | 0 | 3.9 | 0.290 |
| 7 | 6 | 0 | 3.9 | 0.290 |

fixed: no after 8 rounds

Not fixed in the last round:

- right_hand-hip play frames 160-162: margin
- left_hand-hip play frames 163-163: margin
- left_hand-right_hand play frames 166-181: margin
- right_hand-left_arm play frames 167-180: margin
- left_hand-right_arm play frames 168-169: margin
- left_hand-right_arm play frames 175-178: margin
- right_hand-hip play frames 185-189: margin
- left_hand-hip play frames 205-206: margin
- left_hand-right_hand play frames 224-228: margin
- right_hand-hip play frames 236-237: margin
- left_hand-hip play frames 241-242: margin

## Smallest gap per hand kind (mm; hand-hip outside the idle stance)

| kind | 1 original/default | 2 original/dex3 | 3 fixed/dex3 | 4 fixed/default |
|---|---|---|---|---|
| left_hand-body | 62.3 | 57.2 | 60.8 | 63.9 |
| right_hand-body | 13.7 | -2.2 | 61.7 | 49.6 |
| left_hand-right_hand | -8.0 | 1.7 | 3.9 | 2.9 |
| left_hand-right_arm | 3.5 | 11.5 | 42.6 | 18.0 |
| right_hand-left_arm | 12.7 | 4.8 | 6.0 | 12.6 |
| left_hand-hip | 9.6 | -1.5 | 53.5 | 55.1 |
| right_hand-hip | 13.2 | -1.6 | 34.5 | 62.9 |

## Stretches below the margin

### 1 original/default: 30 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| right_hand-body | right_wrist_yaw / torso | 8.93-9.07 s | 34.3 | no |
| right_hand-body | right_wrist_yaw / torso | 13.40-13.90 s | 13.7 | no |
| right_hand-body | right_wrist_yaw / torso | 17.57-17.87 s | 26.0 | no |
| right_hand-body | right_wrist_yaw / torso | 26.73-27.40 s | 36.5 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 5.57-6.07 s | 7.9 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 7.47-7.60 s | 2.9 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 14.70-14.93 s | 14.3 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 17.10-17.10 s | 28.9 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 17.30-17.37 s | -8.0 | yes |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 5.87-6.03 s | 29.2 | no |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 14.70-14.93 s | 32.8 | no |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 17.30-17.37 s | 3.5 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 5.57-5.97 s | 12.7 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 14.87-14.90 s | 46.8 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 1.43-2.00 s | 29.9 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 2.40-2.63 s | 39.0 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 9.87-10.57 s | 17.0 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 10.73-11.10 s | 37.3 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 18.03-18.17 s | 26.8 | no |
| left_hand-hip | left_wrist_yaw / left_hip_pitch | 21.33-21.60 s | 35.3 | no |
| left_hand-hip | left_wrist_yaw / left_hip_pitch | 22.17-27.60 s | 9.6 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | 28.33-28.53 s | 22.3 | no |
| left_hand-hip | left_wrist_yaw / left_hip_yaw | 29.93-30.13 s | 22.8 | no |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 1.37-2.70 s | 13.2 | no |
| right_hand-hip | right_wrist_yaw / right_hip_yaw | 18.33-18.70 s | 28.8 | no |
| right_hand-hip | right_wrist_yaw / right_hip_yaw | 19.03-19.30 s | 38.0 | no |
| right_hand-hip | right_wrist_yaw / pelvis | 26.33-27.47 s | 34.4 | no |
| right_hand-hip | right_wrist_yaw / right_hip_pitch | 30.63-30.77 s | 46.5 | no |
| right_hand-hip | right_wrist_yaw / right_hip_pitch | 32.03-32.10 s | 49.0 | no |
| right_hand-hip | right_wrist_yaw / right_hip_roll | 32.37-32.43 s | 49.1 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -1.0 | yes |

### 2 original/dex3: 38 hand stretches, 5 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| right_hand-body | right_hand_index_0 / torso | 8.93-9.03 s | 42.4 | no |
| right_hand-body | right_hand_index_1 / torso | 13.40-13.90 s | -2.2 | yes |
| right_hand-body | right_hand_index_1 / torso | 17.53-17.63 s | 31.4 | no |
| right_hand-body | right_hand_thumb_2 / torso | 23.70-23.77 s | 48.0 | no |
| right_hand-body | right_hand_index_1 / torso | 23.97-24.40 s | 40.4 | no |
| right_hand-body | right_hand_index_1 / torso | 25.10-27.53 s | 33.3 | no |
| left_hand-right_hand | left_hand_index_1 / right_hand_middle_0 | 5.53-6.03 s | 1.7 | no |
| left_hand-right_hand | left_hand_index_0 / right_hand_index_0 | 7.47-7.60 s | 26.2 | no |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_middle_0 | 13.23-13.23 s | 37.5 | no |
| left_hand-right_hand | left_hand_index_1 / right_hand_middle_1 | 14.63-15.00 s | 7.9 | no |
| left_hand-right_hand | left_hand_thumb_2 / right_hand_index_0 | 17.10-17.13 s | 4.4 | no |
| left_hand-right_hand | left_hand_index_0 / right_wrist_yaw | 17.30-17.33 s | 18.5 | no |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 5.87-5.93 s | 42.8 | no |
| left_hand-right_arm | left_hand_index_1 / right_wrist_pitch | 14.70-14.73 s | 46.9 | no |
| left_hand-right_arm | left_hand_index_1 / right_wrist_pitch | 14.83-14.97 s | 27.3 | no |
| left_hand-right_arm | left_hand_index_0 / right_wrist_pitch | 17.33-17.37 s | 11.5 | no |
| right_hand-left_arm | right_hand_thumb_2 / left_elbow | 5.57-6.00 s | 4.8 | no |
| right_hand-left_arm | right_hand_thumb_2 / left_wrist_pitch | 13.20-13.23 s | 43.4 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 14.87-14.93 s | 41.3 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 1.30-2.73 s | -0.6 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_pitch | 9.87-11.13 s | -1.4 | yes |
| left_hand-hip | left_hand_index_0 / left_hip_roll | 18.00-18.20 s | 20.6 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 20.83-20.93 s | 25.0 | no |
| left_hand-hip | left_hand_index_1 / left_hip_pitch | 21.23-21.67 s | 10.6 | no |
| left_hand-hip | left_hand_index_1 / left_hip_pitch | 22.10-27.67 s | 4.7 | no |
| left_hand-hip | left_hand_index_1 / left_hip_roll | 28.37-28.57 s | 19.7 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 29.80-30.40 s | -1.5 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 31.33-31.40 s | 48.9 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | 31.57-32.40 s | 35.6 | no |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | 1.23-2.77 s | -1.6 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | 5.37-5.40 s | 34.1 | no |
| right_hand-hip | right_hand_thumb_1 / right_hip_roll | 6.17-6.30 s | 43.0 | no |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 18.23-18.73 s | 15.0 | no |
| right_hand-hip | right_hand_middle_0 / right_hip_yaw | 19.00-19.40 s | 19.7 | no |
| right_hand-hip | right_hand_middle_1 / right_hip_yaw | 19.63-19.80 s | 31.4 | no |
| right_hand-hip | right_hand_thumb_2 / pelvis | 25.53-27.63 s | -0.2 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_pitch | 30.53-30.93 s | 4.9 | no |
| right_hand-hip | right_hand_thumb_2 / right_hip_pitch | 31.53-32.67 s | 8.1 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_hand_index_1 / right_hip_roll | idle (not counted) | -0.4 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | 35.6 | no |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -2.5 | yes |

### 3 fixed/dex3: 6 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-right_hand | left_hand_index_1 / right_hand_middle_0 | 5.53-6.03 s | 3.9 | no |
| left_hand-right_hand | left_hand_index_0 / right_hand_index_0 | 7.47-7.60 s | 26.0 | no |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 5.87-5.93 s | 42.6 | no |
| right_hand-left_arm | right_hand_thumb_2 / left_elbow | 5.57-6.00 s | 6.0 | no |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | 5.37-5.40 s | 34.5 | no |
| right_hand-hip | right_hand_thumb_1 / right_hip_roll | 6.17-6.30 s | 43.4 | no |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -0.5 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -2.1 | yes |

### 4 fixed/default: 7 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| right_hand-body | right_wrist_yaw / torso | 17.83-17.87 s | 49.6 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 5.57-6.07 s | 7.3 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 7.47-7.60 s | 2.9 | no |
| left_hand-right_hand | left_wrist_yaw / right_wrist_yaw | 17.33-17.33 s | 26.3 | no |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 5.87-6.03 s | 29.0 | no |
| left_hand-right_arm | left_wrist_yaw / right_wrist_pitch | 17.33-17.37 s | 18.0 | no |
| right_hand-left_arm | right_wrist_yaw / left_wrist_pitch | 5.57-5.97 s | 12.6 | no |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.1 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -1.3 | yes |

## Arm peak speeds (rad/s), original and fixed

| joint | original | fixed |
|---|---|---|
| left_shoulder_pitch | 18.30 | 18.30 |
| left_shoulder_roll | 5.11 | 5.62 |
| left_shoulder_yaw | 14.94 | 14.94 |
| left_elbow | 16.94 | 16.94 |
| left_wrist_roll | 9.07 | 9.07 |
| left_wrist_pitch | 4.79 | 4.79 |
| left_wrist_yaw | 11.66 | 11.66 |
| right_shoulder_pitch | 19.39 | 19.39 |
| right_shoulder_roll | 6.69 | 6.69 |
| right_shoulder_yaw | 16.83 | 16.86 |
| right_elbow | 17.69 | 17.69 |
| right_wrist_roll | 9.83 | 9.82 |
| right_wrist_pitch | 9.45 | 9.45 |
| right_wrist_yaw | 12.61 | 12.61 |

## Look at the video

- no joint changed by more than 0.3 rad

## What this does not show

A fixed motion is checked at playback speed 1.0 only: at half speed the arms follow the reference more closely and the paths differ by up to 15 cm. The simulation is not the robot: see README.md.
