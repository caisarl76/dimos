# Fidelity gate: simulation against the robot-224 record

**The first limit FAILED.** It was: same-time fingertip maximum <= 30 mm. Measured: left 86.5 mm, right 54.0 mm.
The gate is the path error (set by the controller on 2026-12-16). Reason: the same-time maximum mixes time alignment into a distance, and contact depends on the path. The user has not accepted the limits yet (`accepted` = None).

Gate on the path error: **passed**. Limits: fingertip path rms at
most 15 mm per hand, coverage at least 0.95, longest gap at most
0.2 s, no fall, no MuJoCo warning. `min_margin` = 0.043 m
(path p99 plus 10 mm, at least 30 mm). The margin of a run is checked against the floor that its clearance.json gives.

The command log `badhit_test_cmd.npz` was played on the default-hand robot, ticks 0 to
2062 (2063 ticks: hold, play, and 50 ticks of the end hold).
The comparison covers the play phase only. Virtual fingertips: the far ends of `thumb_2`,
`middle_1`, `index_1` of a Dex3 hand in the open pose, on the simulated and on the measured arm joints.

## Same-time numbers

| measure | left | right | unit |
|---|---|---|---|
| fingertip max | 86.55 | 54.01 | mm |
| fingertip rms | 14.38 | 12.89 | mm |
| fingertip max at | 17.38 | 6.78 | s of the motion |
| wrist position max | 33.98 | 28.37 | mm |
| wrist position rms | 8.77 | 8.72 | mm |
| wrist rotation max | 15.20 | 8.77 | deg |
| wrist rotation rms | 2.65 | 2.79 | deg |

## Path error

Each measured sample (50 Hz) against the simulated 200 Hz fingertip path within 40 ms
of its time: the smallest worst-fingertip distance.

| measure | left | right | unit |
|---|---|---|---|
| path error rms | 11.31 | 10.94 | mm |
| path error p99 | 33.02 | 32.14 | mm |
| path error max | 56.33 | 43.84 | mm |
| path error max at | 8.10 | 7.88 | s of the motion |

| pooled hand-samples | count |
|---|---|
| above 3 cm | 55 of 3400 |
| above 4 cm | 11 of 3400 |
| above 5 cm | 2 of 3400 |

| measure | value |
|---|---|
| hand to hand max | 51.27 mm |
| lag | 0.00 s |
| coverage | 1.0000 |
| longest gap | 0.0204 s |
| fell | False |
| MuJoCo warnings | 0 |

## Arm and waist joints (simulation minus measurement)

| joint | rms (rad) | max (rad) |
|---|---|---|
| waist_yaw | 0.0114 | 0.0535 |
| waist_roll | 0.0099 | 0.0475 |
| waist_pitch | 0.0167 | 0.0766 |
| left_shoulder_pitch | 0.0229 | 0.1144 |
| left_shoulder_roll | 0.0202 | 0.0833 |
| left_shoulder_yaw | 0.0269 | 0.1357 |
| left_elbow | 0.0215 | 0.1089 |
| left_wrist_roll | 0.0217 | 0.0948 |
| left_wrist_pitch | 0.0155 | 0.0994 |
| left_wrist_yaw | 0.0163 | 0.0713 |
| right_shoulder_pitch | 0.0259 | 0.1530 |
| right_shoulder_roll | 0.0360 | 0.1092 |
| right_shoulder_yaw | 0.0302 | 0.1345 |
| right_elbow | 0.0265 | 0.1079 |
| right_wrist_roll | 0.0252 | 0.0865 |
| right_wrist_pitch | 0.0178 | 0.0814 |
| right_wrist_yaw | 0.0167 | 0.0738 |

## What this gate does not show

It does not show the tracking error of a Dex3 robot (its hands add mass and finger contacts): the simulation here has the default (rubber) hand, like the
robot that made the record.
