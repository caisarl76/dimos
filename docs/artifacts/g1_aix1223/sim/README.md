# Event two-robot sync: offline process sim (event sync plan Task 5)

`run-event-sync.sh <scratch> <out> [cases]` builds the controller stand-in from each robot's deploy
source, every run (`out/standins.txt` names the sources): 224 a9d20b2, read from the GR00T repo with
`git archive`; 222 the controller it dances with, sonic-telemetry-20261001 (a read-only source copy
in `/mnt/data/jihun/g1-aix1223/sonic-telemetry-20261001-src`, GR00T 7f14429 plus telemetry
output; `SRC_222=e182107` builds the bottle deploy instead). 224 plays `bad_hit` (b2f795506d45),
222 its robot-checked `bad_hit_dex3` (48d3a49e14a7) with closed fists. It then runs `event_cases.py` in a user + network namespace with only lo. Each robot is
a stand-in plus an Executor process with the event endpoint (`event_executor.py`); the coordinator
(`EventFleet`) runs in the case process (in a child process for `coordinator_kill`). Both robots
share the host clock, so the true start skew is known; a robot clock offset is injected with the
Executor's `clock_offset_s` test switch (probe and prepare).

Results 2026-12-17, after the Part A review fixes R17-R21 and R23-R24 (`out/results.json`, all
11 pass; the 12-16 run after R17-R21 also passed all 11). Stop times are measured from the fault
for all robots at once (one poller per robot, review R18). The whole-window clock check (R24)
refused nothing in the jitter cases; the heavy-delay case is refused by the estimate.

| case | result |
|---|---|
| start_x10 | 10/10 both confirmed; true skew max 0.8 ms, all "target" |
| clock_refuse (224 +200 ms, no correction) | estimate 200.7 ms: refused, nothing moved |
| clock_corrected_netem (+200 / -100 ms, corrected, 5±3 ms each way) | clock estimate 15.8 ms (30/30 samples each); both confirmed |
| clock_refuse_heavy_delay (20±10 ms each way) | clock estimate 63.2 ms > 50 ms: refused, nothing moved |
| local_stop (222's local key stop) | 224 stopping after 65 ms; both confirmed |
| prepare_fail (222 kit without the motion) | refused, nothing moved |
| commit_fail (222 drops the commit) | cancelled, nothing moved |
| coordinator_kill (SIGKILL) | both stopping by the lease 0.950 s after the kill; both confirmed |
| wifi_cut_222 (1.5 s DROP) | 224 stopping after 0.78 s; 222 ended `fleet_lost`; both confirmed |
| executor_kill_222 (SIGKILL) | 224 stopping after 0.77 s; 222 `unknown`, 224 confirmed |
| deploy_kill_222 (stand-in SIGKILL) | 222 stopping 0.50 s (`feedback_lost`, `failed`), 224 0.60 s (confirmed); next start refused (review R19: 224's stop is in the pass rule) |

The first runs (before the fixes) are not kept: a 3 s lead was too short for the 2 s hold plus the
1 s prepare limit, and the stop times were measured one robot after the other.

Not shown: real robots, real Wi-Fi (the netem cases use loopback with delay), music timing on the
speaker, the show loop (plan Part B), applied (controller-side) start skew.

Results 2026-12-18 on the final code (fork main 7f827d1a15 merged: PR #55; the release of 12-17;
the play check; 222 on sonic-telemetry-20261001 with fists and the robot-checked Dex3 motions): all
15 pass (`out/results.json`, builds in `out/standins.txt`). pose_input_lost_222 (222's pose input
fails 1 s into the play; the stand-in fakes the feedback of it): 222 leaves by the play check
(`reference_not_followed`) 1.09 s after the fault, 224 stopping 0.10 s later; both confirmed. The
play check stopped no other run, in these cases or in the MuJoCo wave. True start
skew at most 0.2 ms over 10 starts; local stop: 224 stopping after 64 ms; coordinator SIGKILL: both
stopping by the lease 0.96 s after; Wi-Fi cut and executor kill of 222: 224 stopping after 0.78 s;
deploy kill of 222: 222 0.50 s, 224 0.57 s; release lost, 222 not ready at its hold and a
coordinator stall before the release: neither robot plays.

`show_224` (2026-12-18) runs 224 as at the show: the real blueprint with its MCP server and the real
show console (`sonic_show.py --sync`) on a terminal of its own; 222 as in the other cases. Order: the
show, `w`, the dance from the workstation, `p` at 224, `s`. A start during the show's line or dance is
refused; `s`, `e` and a walk key during the two-robot dance start nothing then or later; `p` stops
both robots; the show goes on only with `s`. Then the console is killed during its line: a new
console is accepted only after the line's end, and without a console no dance starts.

# Two robots wave together in MuJoCo (2026-12-17)

`run-wave.sh` runs `wave_cases.py`: two floor-standing MuJoCo G1s (`physics_peer.py`, from the #48
D2-B work, plus `--cuda`), each behind its own robot's deploy input code (224 a9d20b2, 222 e182107)
and its own motion Executor, started by `EventFleet` from the hardware test's approved table: 224
`wave_x3`, 222 `wave_x3_dex3`, no music. 224's clock is 0.2 s ahead and corrected. Results in
`out/wave-results.json`; `render_wave.py` makes a side-by-side video.

| case | result |
|---|---|
| full | 4 of 4 runs: both completed and confirmed; start skew at most 0.9 ms; the simulated arms move 2 ms apart (18 ms, one control tick, in an earlier run) |
| stop_222 (222's local stop after 4 s of play) | from the request: 222 stopping after 0.02 s, 224 after 0.07 s; both confirmed |
| stop_all (workstation) | both stopping after 0.03 s; both confirmed |

No fall (tilt at most 5.9 deg), no deploy stopped itself, both end in the planner. The run exits
nonzero when a case fails. The checks were tried on changed logs: they refuse a still robot, a
0.2 s pause, and measure a robot made 100 ms late as 100 ms later; a bad table leaves no process.

**Start jump, reproduced:** the first pose reference is up to 0.74 rad from the joints the planner
holds, and the right elbow reaches 10.1 rad/s in the first 0.02 s (the wave itself peaks at 5.0).
This code has no start blend (PR #52 has it). The sim's planner holds its idle pose; the real
planner's pose, and so the size of the jump, may differ.

Rerun 2026-12-18 with the start blend, the release, 222's stand-in from sonic-telemetry-20261001,
222's robot-checked `wave_x3_dex3` (8d39090e8889) with fists, and the table pinning the hands (224
open, 222 fist): full, stop_222 and stop_all pass. Start skew at most 4.4 ms, arms 4 ms apart;
stop_222: 222 stopping after 0.01 s, 224 after 0.09 s; stop_all 0.015 s each. No fall (tilt at most
5.9 deg). Arm speed in the first second of the play at most 1.2 rad/s: the blend removed the jump
above.

Not shown:

- Hand contact. The fingers hang loose in this model; 222's motion passed the Dex3 dance check (#51)
  with closed fists only, which this player now sends (`hand_pose=fist`).
- Wi-Fi (one host clock, loopback), real motors and hardware timing.
- The handover to the planner in real time: the sim computes the planner's pose inside the tick
  there, a pause of 70-120 ms (`handover_gap_ms`); the deploy does it in its own thread.

The policy runs on the GPU (about 4 ms a tick). On the CPU two robots took about 20 ms, the whole
50 Hz budget; those first runs were invalid and are not kept.
