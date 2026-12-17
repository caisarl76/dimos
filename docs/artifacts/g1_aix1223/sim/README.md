# Event two-robot sync: offline process sim (event sync plan Task 5)

`run-event-sync.sh <scratch> <out> [cases]` builds the controller stand-in from each robot's deploy
source (222: e182107 with `--harness-planner-hold`; 224: a9d20b2), read from the GR00T repo with
`git archive`, then runs `event_cases.py` in a user + network namespace with only lo. Each robot is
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
