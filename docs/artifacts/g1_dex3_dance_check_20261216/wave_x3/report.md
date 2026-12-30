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
| 3 fixed/dex3 | 0 | 35.1 | no | no | 0.00 |
| 4 fixed/default | 0 | 53.0 | no | no | 0.00 |

frames changed: 786 of 787   largest joint change: 0.24 rad (right_shoulder_roll) at 4.02 s (frame 201)

## Fix rounds (solved at margin + 10 mm, judged at the margin)

| round | stretches left | real contacts | smallest gap (mm) | largest total change (rad) |
|---|---|---|---|---|
| 0 | 12 | 0 | 20.0 | 0.166 |
| 1 | 0 | 0 | 35.1 | 0.242 |

fixed: yes after 2 rounds

## Smallest gap per hand kind (mm; hand-hip outside the idle stance)

| kind | 1 original/default | 2 original/dex3 | 3 fixed/dex3 | 4 fixed/default |
|---|---|---|---|---|
| left_hand-body | 100.0 | 100.0 | 100.0 | 100.0 |
| right_hand-body | 100.0 | 100.0 | 100.0 | 100.0 |
| left_hand-right_hand | 100.0 | 100.0 | 100.0 | 100.0 |
| left_hand-right_arm | 100.0 | 100.0 | 100.0 | 100.0 |
| right_hand-left_arm | 100.0 | 100.0 | 100.0 | 100.0 |
| left_hand-hip | 3.2 | -1.9 | 43.7 | 68.4 |
| right_hand-hip | -0.6 | -1.7 | 35.1 | 53.0 |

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
| left_hand-hip | left_hand_thumb_2 / left_hip_roll | idle (not counted) | -0.4 | yes |
| right_hand-hip | right_hand_index_1 / right_hip_roll | idle (not counted) | -0.4 | yes |
| right_hand-hip | right_hand_thumb_2 / right_hip_roll | idle (not counted) | -1.5 | yes |

### 4 fixed/default: 0 hand stretches, 4 idle-stance hip stretches (not counted)

| kind | bodies | time | smallest gap (mm) | real contact |
|---|---|---|---|---|
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.0 | yes |
| left_hand-hip | left_wrist_yaw / left_hip_roll | idle (not counted) | -0.1 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -0.2 | yes |
| right_hand-hip | right_wrist_yaw / right_hip_roll | idle (not counted) | -1.0 | yes |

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
| right_shoulder_pitch | 0.60 | 1.90 |
| right_shoulder_roll | 0.44 | 1.97 |
| right_shoulder_yaw | 1.36 | 1.41 |
| right_elbow | 0.84 | 1.60 |
| right_wrist_roll | 0.87 | 0.87 |
| right_wrist_pitch | 0.30 | 0.92 |
| right_wrist_yaw | 0.61 | 0.65 |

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
