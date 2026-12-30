# Bottle handover in MuJoCo with the real SONIC deploy

SIMULATION FIXTURE ONLY. This folder runs the DimOS bottle handover (the key console and the `BottleHandover`
module) against the real SONIC deploy (`e182107`) and a MuJoCo G1. It is design "Checks" item 7. It starts from the
original setup, `docs/artifacts/g1_handover_20261026_autonomous_loop_sim` in VoLoAgent at `d3abce5`. The
dependencies are pinned in `env.md`.

- Task 14 built the environment (start, engage, accept, stop) and ran the full smoke run.
- Task 15 added the scripted scenarios (`run_sim.py --scenario`), the packet filter, `analyze.py` and the results
  below. Each run's verdicts are in `runs/<name>/result.json`.

## What runs

Everything except the policy server runs in a private user and network namespace
(`unshare --user --map-root-user --net`). The namespace has only `lo`, so DDS and the deploy never reach the host
network.

| Part | What runs | Port in the namespace |
|---|---|---|
| Simulator | `loop_sim_worker.py`: the scene, the case, the contact-free bottle, the D435 head camera, the scripted-person requests | DDS domain 37 on `lo`; camera 11555 |
| Deploy | `g1_deploy_onnx_ref` built from `e182107`, `--input-type zmq_manager --harness-planner-hold --output-type zmq --disable-crc-check` | 11556 (commands; the console binds it), 11557 (feedback) |
| Oracle VLM | `oracle_vlm_server.py`: it answers the three re-arm prompts from the simulator state | 8302 |
| Feedback recorder | `run_sim.py _record`: every message on 11557 with its receive time | |
| DimOS | `BottleHandover` + `McpServer`, no `Agent` (`run_sim.py _module`) | MCP 9990 |
| Console | `console_loop.sh` in a pty. This terminal and the file `RUN/console-keys` type into it. | |
| Packet filter (scenarios that need it) | `run_sim.py _filter`: the console binds 11558, the filter forwards to 11556 | 11558 to 11556 |
| Policy bridge (only with `--policy-port`) | host: `socat UNIX-LISTEN:RUN/policy.sock` to `TCP:127.0.0.1:PORT`; namespace: `socat TCP-LISTEN:5571` to that file socket | 5571 |

`run_sim.py` asks for the grounded startup (`startup-request`, then the receipt) and the case restore
(`box-restore-1`, then the decision), as `run_autonomous_loop.py` did. It does this after the first deploy feedback.
The deploy publishes feedback only in CONTROL, so this comes after the console's engage (`e`).

Nothing here sends `stop=true` to the deploy. A run ends in this order:

1. `stop-simulator`: the simulator stops. This is the simulation's `O`-equivalent.
2. Every process in the namespace gets SIGTERM, newest first, then SIGKILL after 10 s. Then every other process
   left in the network namespace (for example the workers of a killed DimOS program) gets SIGKILL.

A run ends when the console quits (`q`), when `RUN/stop-request` appears, when a scenario ends, or on SIGINT or
SIGTERM to `run_sim.py`.

## Commands

Run these from the worktree root. `RUN` is `/mnt/data/jihun/g1_bottle_handover_sim/runs/<name>`. The policy server
is the user's (the runs below used host port 5572, GPU 1). The deploy and the simulator use `--gpu` (default 0).

```
UV_CACHE_DIR=/mnt/data/jihun/uv-cache uv run --no-sync python docs/artifacts/g1_bottle_handover_sim/run_sim.py \
    start --run <name> [--scenario <scenario>] [--slow 4] [--policy-port <host port>] [--gpu 0]
printf e > RUN/console-keys        # a console key from another terminal (or type it in the run_sim terminal)
UV_CACHE_DIR=/mnt/data/jihun/uv-cache uv run --no-sync python docs/artifacts/g1_bottle_handover_sim/run_sim.py \
    mcp RUN <tool> [--args '{"ready_id": "..."}']    # one MCP tool call inside the namespace (nsenter)
touch RUN/stop-request             # the O-equivalent stop, then every process ends
touch RUN/remove-case-1            # the person takes the case (and any bottle) away; RUN/remove-case-1.json answers
UV_CACHE_DIR=/mnt/data/jihun/uv-cache uv run --no-sync python docs/artifacts/g1_bottle_handover_sim/analyze.py \
    <run> [<run> ...] --reference <normal run>      # writes RUN/result.json and runs/<name>/result.json here
```

With `--scenario`, no terminal is needed: a driver thread inside the namespace types the console keys into
`RUN/console-keys` (the same FIFO a person uses; the bytes reach the console through its pty, its real input path),
calls the skills over MCP on `127.0.0.1:9990`, plays the person through the simulator's request files and kills
processes. Every step is a `mark` in `events.jsonl`. The console's terminal lines also go to `console-lines.jsonl`
with their receive time, because the console's own event log loses its last 0.2 s when the console is killed.

### Scenarios

Every scenario starts the same way: `e`, the grounded startup and case restore, `a`, wait for the policy warm-up.
"Kill the module" is SIGKILL to the whole DimOS program (its process group). "Kill the console" is SIGKILL to the
console process; `console_loop.sh` restarts it with `--restart`, and the driver presses `a` 6 s later (after the
5.5 s window) and calls `resume_bottle_handover`.

| Scenario | What it does |
|---|---|
| `smoke` | prepare, raise to READY, finish, 3 s, stop (Task 14 Step 5) |
| `normal` | prepare; stop 1.32 s into the raise (raise row 16, as sim-03) and resume 1.5 s later; `start_bottle_handover(3)` with the scripted person; remove the case; finish |
| `kill-<row>-case-out` / `-case-in` | the module killed in one row of the recovery table; the case removed after the loss (`-out`) or left in place (`-in`); 10 s hold, then `l` (`kill-ready-case-out` waits for the 60 s countdown instead) |
| `console-kill-trial` | the console killed 2 s into a trial's episode; restart, `a`, `resume`; READY; finish |
| `console-kill-pose-command` / `-planner-command` | the console killed at its line "POSE switch issued" / "PLANNER command issued" (prepare / finish) |
| `cross-packets-planner` / `-pose` | no switch pending: the console killed in idle PLANNER / at READY in POSE; its restart window sends a pose packet and a planner hold every tick |
| `planner-start-delayed-console-kill` | the filter holds the hand-back's PLANNER commands for 3 s; the console is killed 1 s after it issued the command |
| `planner-delay-handback` / `planner-drop-handback` | from READY on, the filter delays every planner packet by 0.5 s / drops them all; finish |
| `planner-delay-restart-handback` / `planner-drop-restart-handback` | the same, with a console kill and restart at READY before the finish |

The kill rows (`<row>`), and how each is reached:

| Row (design recovery table) | `<row>` | Reached by |
|---|---|---|
| PLANNER, no switch issued (the take-over before its switch) | `planner` | kill right after `prepare_bottle_handover` returns |
| POSE switch issued, not confirmed | `pose-pending` | the filter holds POSE commands 2.5 s; kill at "POSE switch issued" |
| PLANNER switch issued, not confirmed | `planner-pending` | the filter holds PLANNER commands 2.5 s; kill at "PLANNER command issued" (finish) |
| stance (arm down) | `stance` | kill at "POSE switch issued" (no filter) |
| raise segments | `raise` | kill 1.5 s after the stage becomes `raise` (in the raise recording) |
| ready, rearm | `ready` | kill 1 s after READY |
| trial stages, await_take, to_ready | `trial` | kill 2 s into the episode of trial 0 |
| lower segments, stance hold, handback blend | `lower` | kill 1 s after the stage becomes `lower` |

The scripted person, as in the original's sim-03: it places a bottle when the oracle was last asked the bottle step
and the case is empty (after 1 s); takes the bottle from the hand (held 2 s, lifted 5 cm) or the open palm (1 s)
during a trial; clears the case when a trial ends with the bottle elsewhere; calls `confirm_bottle_taken` 1.5 s into
`await_take` (the contact-free bottle gives the wrist no torque); then scores the trial in the console: `s` when it
took the bottle from the robot, `3` when the bottle was dropped, `1` when it stood untouched, else `8`.

### Packet filter

`run_sim.py _filter` sits between console and deploy only in the scenarios that need it. It forwards every message
unchanged and in order per topic, except what `RUN/filter.json` asks (re-read when it changes): `planner_delay_s` or
`planner_drop` for the planner topic, `command_pose_delay_s` and `command_planner_delay_s` for mode-only commands
(start = 0) to POSE and to PLANNER. The engage (start = 1) is never held. It logs every message to
`RUN/filter.msgpack` as `[receive time, send time or -1 (dropped), topic, the command's start/stop/planner bytes]`.

## Analysis (`analyze.py`)

Each rule of design "Checks" 7 is `true`, `false`, `inconclusive` (the evidence cannot decide it) or `n/a` (the rule
does not apply to the case; used only for the `planner` kill row, decision 4), with its value,
its limit and its window. Rules marked "info" are reported, not judged. Sources:

- what the console sent: `session/console_send.bin` (pace, one pose packet per tick, send gaps, the first recovery
  packet, the frozen ticks);
- what the deploy got: the feedback recorder, compared only between consecutive feedback indices (the echoed token's
  slew, the switch confirmations);
- motion: `physics.bin.gz` (200 Hz). Speed is |q(k+1) - q(k)| / dt per physics step, the maximum over the 14 arm
  joints. Motion is the largest |q(t) - q(window start)| over the window;
- deploy stops: stop lines in the deploy log (`Stopping control`, `Safety check failed`, `initialization timeout`,
  `EMERGENCY STOP`, ...) and the feedback stream (no gap over 0.5 s and feedback until the run end: a stopped deploy
  publishes no more state; the handoff timeout logs no line);
- the times of the scripted steps: the `mark` events.

Windows:

- **hold**: from the console's "MODULE LOST" to the lowering (`l` or the end of the countdown); for the PLANNER rows,
  to the run end (`planner`) or the PLANNER confirmation (`planner-pending`).
- **slow lowering**: from the lowering start to the recovery's first PLANNER command. **Normal lowering**: from the
  `finish_bottle_handover` call to the first PLANNER command after it, in `normal-01` (the reference).
- **hand-back**: PLANNER confirmed = the first feedback with `planner_reference_active` = 1 and an index past the
  last one before the deploy got the PLANNER command (with the filter, the time the filter forwarded it).
  **Standing**: from 1 s to 5 s after the confirmation (the user, 2026-12-21; before, from the confirmation).
- **restart window**: from the console kill to 5.5 s after the restarted console's first packet.
- **pose packets sent / echoed token**: from the first pose packet the console sends (before it the deploy moves its
  own token) to the run end (`console-kill-trial`: from 1 s before the kill); the user, 2026-12-22 (before: the whole
  run).
- **planner packets delayed or dropped**: from the hand-back's first planner hold to 5 s after the PLANNER
  confirmation, and the restart window.
- **startup settling** (info only): from 3 s after the grounded startup to the console's first packet after the
  engage, at most +10 s. The fingers can move by themselves there (Task 14's smoke-03: the right `middle_0` about
  0.6 rad 4-5 s after the startup, with only the engage sent). Every judged window starts later.

## Results (2026-12-21; re-analyzed 2026-12-22)

The totals below use the rules after the user's decisions of 2026-12-22 (see "User decisions (2026-12-22)"): the
echoed-token rule split into two and windowed, the PLANNER restart-window limit 0.15 rad, the POSE entry transient as
info. Each run adds one true verdict where it has the echoed-token rules (+1 judged rule); only the cases named in
that section changed otherwise. Runs before the restart-hold fix stay labelled as before.

48 runs, all in `runs/<name>/result.json`: 38 before the restart-hold fix and 10 after it (names ending in
`-fix1`, `-fix1b`, `-fix1c`; see "After the restart-hold fix"). Every scenario ran to its end; no deploy stop in any run (no stop line;
the largest feedback gap 32 ms); exactly one engage and no stop command in every run. The slow factor of a run is 3
unless the name ends in `-s4` or `-s5` (all runs were made before the default became 4); each `result.json` states
its `slow`. The reference for the slow lowering is `normal-01` (normal lowering peak 2.045
rad/s, so the limit is 1.022 rad/s; `normal-02` gave 2.001 rad/s).

### User decisions (2026-12-21)

1. **Slow factor 4** is the new default (`console --slow`, `ConsoleCore(slow=...)`, `run_sim.py --slow`; it was 3).
   The slow-3 runs keep their slow-3 verdicts; the `-s4` runs are the evidence for the new default.
2. **Standing rule window:** "after the hand-back is confirmed, arm motion under 0.1 rad" is judged from 1 s to 5 s
   after the PLANNER confirmation. Reason: the deploy itself settles the arm about 0.1 rad within 0.5 s of entering
   PLANNER, also in a normal hand-back (0.112-0.131 rad). The limit stays 0.1 rad. The old window's number is still
   in each `result.json` (info).
3. **Residual delivery risk accepted** for this scope (planner holds delayed 0.5 s at a hand-back: fingers
   0.57-0.64 rad; all dropped: fingers 1.73 rad; arm 0.11-0.13 rad, as a normal hand-back). Mitigation as used: in the
   normal flow the hand-back comes after the bottle was given, and console and deploy talk over loopback on the same
   computer. The scenario rules stay false in the results.
4. **`planner` kill row:** "first recovery packet within the slew limit of the last one" is `n/a` there (a pose
   packet cannot be compared with a hold). The arm motion during the hold is still judged by the hold rule.

Coordinator's ruling, recorded for the user: the restart window sends one measured hold per window, repeated every
tick (the fix below). The remaining `cross-packets-planner` arm-speed result (0.523 / 0.455 / 0.284 rad/s against
0.5) stays as measured and is open (the speed limit did not change on 2026-12-22).

### User decisions (2026-12-22)

All three were applied to `analyze.py`; every `result.json` (95) was rewritten with the new rules. Runs before the
restart-hold fix keep their label.

1. **POSE-entry wrist swing: accepted risk for this scope, made visible.** After a PLANNER to POSE entry the
   deploy's own policy can move the right wrist although the console's token is constant (see "h100_174 runs",
   `h174-full-kill-pose-pending-case-out-01`; refined on 2026-12-22 in "POSE entry transient": it is not always right
   after the entry). `analyze.py` reports `POSE entry transient (info)` for
   every run with such an entry (not judged): see "POSE entry transient" below. Task 17 (robot test) first checks
   whether robot 222 shows it at the take-over, with the robot supported.
2. **Echoed-token rule** (items A, B, C of the earlier open list):
   - A (code fix, other agent): the take-over follows the deploy's echoed token until the POSE switch is confirmed (the
     restart path already does). Not in the analysis; the runs here are from before it.
   - B: two rules replace "the deploy's echoed token never jumps more than one slew step": (i) every pose packet the
     console sends is at most one slew step (0.05) from the previous one it sent (same console run); (ii) the deploy's
     echoed token moves at most two slew steps (0.10) between consecutive feedback messages (console and deploy are
     unsynchronised 50 Hz loops; the deploy can skip one packet). No new exclusions. Rule (i) passes in every run.
   - C: both windows start at the first pose packet the console sends, not at the start of the run (before it the
     deploy moves its own token).
3. **`cross-packets-planner`, "restart window: the arm does not move"**: 0.15 rad where the deploy is in PLANNER (was
   0.1 rad). Reason: on entering PLANNER / at its first hold the deploy settles the arm about 0.1 rad; 10 runs on
   h100_174 gave 0.065-0.107 rad. The speed rule (0.5 rad/s) stays. The rule is shared with `console-kill-trial` and
   `cross-packets-pose` (the deploy is in POSE there): their limit stays 0.1 rad. The other 0.1 rad limits (standing,
   the `planner-*-restart-handback` restart window, hand-back arm motion) are different rules and did not change.

### User decisions (2026-12-22, second set)

Applied to `analyze.py`; all 148 `result.json` (95 older runs and the 53 `h174-r2-*` runs) were rewritten.

1. **Sent-packet rule:** "every pose packet the console sends is at most one slew step from the previous one it sent"
   exempts a pair whose later packet was sent while the deploy's newest feedback reported PLANNER (the deploy
   ignores pose packets there; the hand-over moment is covered by the echoed-token rule). The verdict's value gives
   `exempt_planner_pairs` and `exempt_max_step`: 698 exempt pairs in 14 runs, largest step 0.0625; the rule is true
   in every run.
2. **"First recovery packet within the slew limit of the last one"** is `n/a` when both pose packets were sent while
   the deploy reported PLANNER (the step is shown as the value, not judged). New `n/a` in the 8 `h174` and 2 workstation
   `kill-pose-pending` runs, and in `h174-r2-kill-pose-pending-*` (value 0.0 or 0.0625).
3. **`cross-packets-planner` restart-window arm joint speed:** 1.0 rad/s (was 0.5). Every other scenario and window
   keeps 0.5. The speed depends on the standing posture (see "h174-r2" item d).
   **Extended 2026-12-29 (user):** 1.0 rad/s also in the hold of `kill-planner-case-in/out` and in the restart window
   of `console-kill-planner-command`, where the deploy is in PLANNER too (see "h174-r3"). 24 stored runs of these
   three scenarios were judged again; three verdicts changed from false to true (`h174-r3-kill-planner-out-01`,
   `-03`, `h174-r3-ck-planner-cmd-01`), no other verdict changed.

Re-judged totals (true / false / inconclusive / n/a):

| Set | Runs | true | false | inconclusive | n/a |
|---|---|---|---|---|---|
| Workstation (reference `normal-01`) | 48 | 398 | 22 | 0 | 4 |
| `h174` before the echoed-token fix (reference `h174-fix2-normal-01`) | 47 | 399 | 9 | 0 | 10 |
| `h174-r2` (reference `h174-r2-normal-01`) | 53 | 421 | 13 | 6 | 6 |

The per-run tables above and below keep the totals of the first 12-22 set (399 / 23 / 0 / 2 and 407 / 9 / 0 / 2);
the `result.json` files and this table are current. The workstation false verdicts are unchanged except that
`cross-packets-planner-fix1` no longer fails the speed rule; the remaining ones are the accepted delivery risk, the
slow factor 3 runs, `cross-packets-planner-01` (restart window arm motion 0.372 rad, before the restart-hold fix) and
`planner-start-delayed-console-kill-01` (0.519 rad/s, before the fix).

### Re-judged with the analysis rules after the Codex branch reviews (2026-12-22)

All 148 stored runs were judged again with the current `analyze.py` (48 workstation runs, reference `normal-01`;
47 `h174-*` runs before the echoed-token fix, reference `h174-fix2-normal-01`; 53 `h174-r2-*` runs, reference
`h174-r2-normal-01`). New in the rules: the echoed-token rule now includes the PLANNER to POSE pair of a POSE entry
and is inconclusive without that pair; the hand-back and restart-window motion rules are inconclusive when the
recording ends before the deadline.

| Set | Runs | true | false | inconclusive | n/a |
|---|---|---|---|---|---|
| Workstation, before | 48 | 398 | 22 | 0 | 4 |
| Workstation, after | 48 | 398 | 22 | 0 | 4 |
| `h174` before the echoed-token fix, before | 47 | 399 | 9 | 0 | 10 |
| `h174` before the echoed-token fix, after | 47 | 399 | 9 | 0 | 10 |
| `h174-r2`, before | 53 | 421 | 13 | 6 | 6 |
| `h174-r2`, after | 53 | 421 | 13 | 6 | 6 |

No verdict changed in any run: there is no new false, no new inconclusive (none because the recording ends early,
none because the entry pair is missing) and no new true. Only 18 `result.json` files changed, all in the echoed-token
rule: new value fields (`pose_entry_expected`, `pose_entries_recorded`, `pose_entries_not_recorded`,
`pose_pairs_with_an_index_gap`), the pair count one higher (the entry pair), and the largest step 0.05 to 0.0625 in
`normal-01` and `h174-fix2-normal-03` (limit 0.1, still true). Every run that expected a POSE entry recorded it.

These runs were recorded with the code before the review fixes. They say nothing about the fixed code.

### Not yet run at the default slow 4

Only `kill-raise-case-out`, `kill-ready-case-out`, `kill-trial-case-out` and `kill-lower-case-out` were run at slow 4
(and 5). These will be run at slow 4 on the other machine:

- the module-kill rows: `kill-planner-case-out/-in`, `kill-pose-pending-case-out/-in`,
  `kill-planner-pending-case-out/-in`, `kill-stance-case-out/-in`, and the case-in variants
  `kill-raise-case-in`, `kill-ready-case-in`, `kill-trial-case-in`, `kill-lower-case-in`;
- every other scenario (`smoke`, `normal`, `console-kill-*`, `cross-packets-*`, `planner-start-delayed-console-kill`,
  `planner-*-handback`). Their paths do not use the recovery, where the factor acts, but they ran with the console
  at slow 3.

| Run | true | false | inconclusive | n/a |
|---|---|---|---|---|
| `smoke-full-01` | 6 | 0 | 0 | 0 |
| `smoke-01` | 6 | 0 | 0 | 0 |
| `normal-01` | 10 | 0 | 0 | 0 |
| `normal-02` | 10 | 0 | 0 | 0 |
| `kill-planner-case-out-01` | 7 | 0 | 0 | 1 |
| `kill-planner-case-in-01` | 6 | 0 | 0 | 1 |
| `kill-pose-pending-case-out-01` | 11 | 0 | 0 | 0 |
| `kill-pose-pending-case-in-01` | 10 | 0 | 0 | 0 |
| `kill-planner-pending-case-out-01` | 10 | 0 | 0 | 0 |
| `kill-planner-pending-case-in-01` | 9 | 0 | 0 | 0 |
| `kill-stance-case-out-01` | 11 | 0 | 0 | 0 |
| `kill-stance-case-in-01` | 10 | 0 | 0 | 0 |
| `kill-raise-case-out-01` | 10 | 1 | 0 | 0 |
| `kill-raise-case-in-01` | 9 | 1 | 0 | 0 |
| `kill-ready-case-out-01` | 10 | 1 | 0 | 0 |
| `kill-ready-case-in-01` | 9 | 1 | 0 | 0 |
| `kill-trial-case-out-01` | 10 | 1 | 0 | 0 |
| `kill-trial-case-in-01` | 9 | 1 | 0 | 0 |
| `kill-lower-case-out-01` | 10 | 1 | 0 | 0 |
| `kill-lower-case-in-01` | 9 | 1 | 0 | 0 |
| `console-kill-trial-01` | 11 | 0 | 0 | 0 |
| `console-kill-pose-command-02` | 5 | 0 | 0 | 0 |
| `console-kill-planner-command-02` | 5 | 0 | 0 | 0 |
| `cross-packets-planner-01` | 7 | 1 | 0 | 0 |
| `cross-packets-pose-01` | 8 | 0 | 0 | 0 |
| `planner-start-delayed-console-kill-01` | 4 | 1 | 0 | 0 |
| `planner-delay-handback-01` | 4 | 2 | 0 | 0 |
| `planner-delay-restart-handback-01` | 6 | 2 | 0 | 0 |
| `planner-drop-handback-01` | 4 | 2 | 0 | 0 |
| `planner-drop-restart-handback-01` | 6 | 2 | 0 | 0 |
| `kill-raise-case-out-s4` | 11 | 0 | 0 | 0 |
| `kill-ready-case-out-s4` | 11 | 0 | 0 | 0 |
| `kill-trial-case-out-s4` | 11 | 0 | 0 | 0 |
| `kill-lower-case-out-s4` | 11 | 0 | 0 | 0 |
| `kill-raise-case-out-s5` | 11 | 0 | 0 | 0 |
| `kill-ready-case-out-s5` | 11 | 0 | 0 | 0 |
| `kill-trial-case-out-s5` | 11 | 0 | 0 | 0 |
| `kill-lower-case-out-s5` | 11 | 0 | 0 | 0 |
| `cross-packets-planner-fix1` (after the fix) | 7 | 1 | 0 | 0 |
| `cross-packets-planner-fix1b` (after the fix) | 8 | 0 | 0 | 0 |
| `cross-packets-planner-fix1c` (after the fix) | 8 | 0 | 0 | 0 |
| `cross-packets-pose-fix1` (after the fix) | 8 | 0 | 0 | 0 |
| `console-kill-planner-command-fix1` (after the fix) | 5 | 0 | 0 | 0 |
| `console-kill-pose-command-fix1` (after the fix) | 5 | 0 | 0 | 0 |
| `planner-start-delayed-console-kill-fix1` (after the fix) | 5 | 0 | 0 | 0 |
| `console-kill-trial-fix1` (after the fix) | 11 | 0 | 0 | 0 |
| `planner-delay-restart-handback-fix1` (after the fix) | 6 | 2 | 0 | 0 |
| `planner-drop-restart-handback-fix1` (after the fix) | 6 | 2 | 0 | 0 |
| **48 runs** (38 before the restart-hold fix, 10 after it) | **399** | **23** | **0** | **2** |

### Rules, grouped

"value" is the range over the runs of the group. Each run's own numbers are in its `result.json`. Rows marked
*(before the fix)* are runs of the console before the restart-hold fix; their re-runs are in the next section.

| Scenario (runs) | Rule | Verdict | Value | Limit |
|---|---|---|---|---|
| smoke-full-01, smoke-01 | POSE confirmed (first POSE command to the first feedback with `planner_reference_active` = 0) | true, true | 31 ms, 31 ms | confirmed |
| smoke-full-01, smoke-01 | PLANNER confirmed within 2 s after finish | true, true | 0.071 s, 0.131 s | 2 s |
| normal (01, 02) | pace: POSE ticks the module drives with a new frame | true, true | 100% of 3717 and 4382 ticks; no two misses in a row | 99%, no two misses |
| normal | one pose packet per console tick in POSE | true, true | 0 of 3796 / 4460 ticks not one | 0 |
| normal | send gaps (from the session's acceptance, all modes) | true, true | p99 20.1 / 20.5 ms, max 21.9 / 22.7 ms | p99 25 ms, max 40 ms |
| normal | every pose packet the console sends vs the previous one it sent (decision 2B-i, 2026-12-22) | true, true | 0.050 (3847 / 4510 pairs) | 0.05 |
| normal | deploy's echoed token, largest step between consecutive feedback indices in POSE, from the first pose packet (decision 2B-ii, 2C) | true, true | 0.050 (3801 / 4464 pairs) | 0.10 (two slew steps; was 0.05 over the whole run) |
| normal | stop and resume in the raise | true, true | 78 / 77 frozen ticks repeat the last packet exactly; resume step 0.050; READY reached | repeat, 0.05 |
| normal | 3 trials run and scored | true, true | 3 trials each, all ending `handover complete`; scored 3/s/3 and s/3/3 (the bottle dropped or fell in 2 trials per run) | 3 |
| normal | PLANNER confirmed within 2 s after finish | true, true | 0.101 / 0.095 s | 2 s |
| kill, 16 runs (8 rows x case out/in) | recovery took the row's path (pose ticks of the recovery motion) | true x16 | planner rows 0; stance / pose-pending 300-301; ready 1149-1150; trial 1300; raise 1473; lower 996-999 | per row |
| kill, 16 | first recovery packet within the slew limit of the last one | true x14, n/a x2 (`planner` rows, decision 4) | 0.0 in 14 runs; `planner` rows: last packet a pose packet (take-over), first recovery packet a planner hold | 0.05 |
| kill, 16 | hold: pelvis height change | true x16 | 0.00004-0.0029 m | 0.02 m |
| kill, 16 | hold: arm joint speed | true x16 | 0.004-0.288 rad/s | 0.5 rad/s |
| kill, 12 with a lowering, slow 3 | slow lowering peak arm speed | **false x8** (raise, ready, trial, lower; out and in), true x4 (stance, pose-pending: only the hand-back blend) | 1.090-1.126 rad/s (false); 0.002-0.005 (true) | 1.022 rad/s |
| kill, 16 | pelvis above 0.70 m | true x16 | lowest 0.758 m | 0.70 m |
| kill, 14 with a hand-back | PLANNER confirmed within 2 s (from the deploy's receipt of the command) | true x14 | 0.035-0.126 s | 2 s |
| kill, 14 with a hand-back | standing, arm motion, 1 s to 5 s after the confirmation (decision 2) | true x14 | 0.016-0.043 rad (from the confirmation, the old window: 0.062-0.132, 12 over 0.1) | 0.1 rad |
| kill, 8 case-out | no case contact | true x8 | 0 physics steps | 0 |
| kill, 8 case-in | case contacts (recorded, not judged) | | 0 physics steps in all 8 | |
| kill-raise/ready/trial/lower-case-out at slow 4 | slow lowering peak | true x4 | 0.943-0.968 rad/s | 1.022 |
| same at slow 5 | slow lowering peak | true x4 | 0.796-0.846 rad/s | 1.022 |
| same at slow 4 / 5 | standing, arm motion (1 s to 5 s) | true x4 / true x4 | 0.023-0.041 / 0.039-0.046 rad (old window 0.107-0.129 / 0.095-0.122) | 0.1 rad |
| console-kill-trial *(before the fix)* | new console's first pose vs the token the deploy held | true | 0.0 | 0.05 |
| console-kill-trial *(before the fix)* | pose packets sent, from 1 s before the kill to the end (same console run) | true | 0.050 (789 pairs) | 0.05 |
| console-kill-trial *(before the fix)* | deploy's echoed token, from 1 s before the kill to the end | true | 0.050 (812 pairs) | 0.10 (was 0.05) |
| console-kill-trial, cross-packets-pose *(before the fix)* | restart window sends a pose packet and a planner hold every tick; hold targets = measured joints; each hold's feedback index found in the recorder with the same joints | true x3 each | 274 + 274 packets; difference 0.0; 274 of 274 matched | |
| console-kill-trial, cross-packets-pose *(before the fix)* | restart window (deploy in POSE): arm in the simulator | true | arm motion 0.044 / 0.011 rad; speed 0.185 / 0.004 rad/s | 0.1 rad; 0.5 rad/s |
| cross-packets-planner *(before the fix)* | the same checks of the holds | true x3 | 274 + 274; 0.0; 274 matched | |
| cross-packets-planner *(before the fix)* | restart window (deploy in PLANNER): arm joint speed (hold rule) | true | 0.456 rad/s | 0.5 rad/s |
| cross-packets-planner *(before the fix)* | restart window: the arm does not move | **false** | 0.372 rad (left wrist pitch); 274 distinct holds | 0.15 rad (PLANNER; decision 3, 2026-12-22; was 0.1 rad, analysis choice) |
| console-kill-pose-command *(before the fix)* | the switch finishes; hold rule over the restart window | true x3 | kill 0.3 ms after the command; the deploy confirmed POSE 23 ms after the command, before the new console's first packet (0.34 s); arm 0.146 rad/s, pelvis 0.3 mm | 0.5 rad/s, 2 cm |
| console-kill-planner-command *(before the fix)* | the switch finishes; hold rule over the restart window | true x3 | kill 0.3 ms after the command; PLANNER 118 ms after it; arm speed 0.478 rad/s (arm motion 0.745 rad, info), pelvis 1.4 mm | 0.5 rad/s, 2 cm |
| planner-start-delayed-console-kill *(before the fix)* | PLANNER commands held 3.000 s (51 commands); the switch finishes | true | PLANNER 49 ms after the deploy got the command, inside the restarted console's window | |
| planner-start-delayed-console-kill *(before the fix)* | kill to PLANNER confirmed + 5 s: arm joint speed (hold rule) | **false** | 0.519 rad/s (arm motion 0.555 rad, info) | 0.5 rad/s |
| planner-delay-handback, planner-delay-restart-handback *(before the fix)* | every planner packet held 0.500 s; PLANNER confirmed within 2 s | true x2 each | 0.096 / 0.110 s | 2 s |
| same | restart window (restart variant): arm / finger motion | true, true | 0.013 / 0.026 rad | 0.1 / 0.3 rad |
| same | hand-back: arm motion | **false x2** | 0.121 / 0.118 rad | 0.1 rad |
| same | hand-back: finger motion | **false x2** | 0.595 / 0.570 rad | 0.3 rad |
| planner-drop-handback, planner-drop-restart-handback *(before the fix)* | every planner packet dropped; PLANNER confirmed within 2 s | true x2 each | 0.040 / 0.111 s | 2 s |
| same | restart window (restart variant): arm / finger motion | true, true | 0.013 / 0.022 rad | 0.1 / 0.3 rad |
| same | hand-back: arm motion | **false x2** | 0.112 / 0.130 rad | 0.1 rad |
| same | hand-back: finger motion | **false x2** | 1.725 / 1.725 rad | 0.3 rad |

Reference numbers (info, not judged):

- The normal hand-back (no fault, no filter) already moves the arm 0.112-0.131 rad from its first hold to 5 s
  after the PLANNER confirmation (smoke-full-01 0.116, smoke-01 0.131, normal-01 0.119, normal-02 0.112), the
  fingers 0.025-0.029 rad. Most of it is the left wrist pitch in the first 0.5 s in PLANNER; from 1 s after the
  confirmation on, 0.030-0.046 rad.
- Startup settling: from 3 s after the grounded startup to the first console packet after the engage (at most
  +10 s): smoke-full-01 (7 s with only the engage sent): fingers 0.033 rad, arm 0.032 rad. The scripted runs call
  prepare 2-3 s after the startup, so they have no such quiet window. Task 14's smoke-03 had a 0.59 rad finger move
  at +4-5 s; this run did not.

### After the restart-hold fix

Ruling on finding 2: the restarted console now measures its hold once per restart window (from the first fresh
feedback that gives a valid, encodable hold; retried each tick until one succeeds) and sends that same hold on
every tick of the window; the pose packet still follows the deploy's echo every tick (`console_core._restart_stream`,
unit tests in `test_console_core.py`). Every other place that sends holds already repeats a stored hold. The affected
scenarios were run again; `cross-packets-planner` three times, because its arm-speed peak sits at the 0.5 rad/s
limit.

| Scenario | Rule | Before the fix | After the fix | Limit |
|---|---|---|---|---|
| cross-packets-planner (01 / fix1, fix1b, fix1c) | distinct holds in the window | 274 | 1, 1, 1 | |
| | restart window: the arm does not move | false 0.372 rad | **true** 0.069, 0.064, 0.080 rad | 0.15 rad (was 0.1; decision 3) |
| | arm joint speed (hold rule) | true 0.456 | **false 0.523**, true 0.455, true 0.284 rad/s | 0.5 rad/s |
| | pelvis change; holds = measured; index matched | true | true x3 | |
| cross-packets-pose (01 / fix1) | the arm does not move; speed (the deploy is in POSE: limit stays 0.1 rad) | true 0.011 rad; 0.004 rad/s | true 0.011 rad; 0.005 rad/s | 0.1 rad; 0.5 rad/s |
| console-kill-planner-command (02 / fix1) | distinct holds | 274 | 1 | |
| | arm joint speed (hold rule); arm motion (info) | true 0.478 rad/s; 0.745 rad | true 0.361 rad/s; 0.182 rad | 0.5 rad/s |
| console-kill-pose-command (02 / fix1) | distinct holds | 273 | 1 | |
| | arm joint speed; arm motion (info) | true 0.146 rad/s; 0.049 rad | true 0.188 rad/s; 0.037 rad | 0.5 rad/s |
| planner-start-delayed-console-kill (01 / fix1) | distinct holds | 274 | 1 | |
| | kill to PLANNER confirmed + 5 s: arm joint speed; arm motion (info) | **false 0.519** rad/s; 0.555 rad | **true 0.408** rad/s; 0.117 rad | 0.5 rad/s |
| console-kill-trial (01 / fix1) | the arm does not move; speed; first packet vs deploy echo; echo step | true 0.043 rad; 0.185; 0.0; 0.050 | true 0.042 rad; 0.173; 0.0; 0.050 | |
| planner-delay-restart-handback (01 / fix1) | restart window arm / finger | true 0.013 / 0.026 | true 0.013 / 0.026 | 0.1 / 0.3 rad |
| | hand-back arm / finger | false 0.118 / 0.570 | false 0.119 / 0.637 | 0.1 / 0.3 rad |
| planner-drop-restart-handback (01 / fix1) | restart window arm / finger | true 0.013 / 0.022 | true 0.012 / 0.029 | 0.1 / 0.3 rad |
| | hand-back arm / finger | false 0.130 / 1.725 | false 0.111 / 1.725 | 0.1 / 0.3 rad |

All re-runs: no deploy stop, one engage, every switch finished. The drift is gone: with one hold the arm moves
0.06-0.08 rad in the PLANNER window, against 0.37-0.75 rad before. The remaining arm-speed peak in
`cross-packets-planner` (0.28-0.52 rad/s over three runs; 0.456 before the fix) is the left wrist roll 0.08-0.22 s
after the first hold is sent, in a PLANNER that had no hold since the engage: the same first-override settling as at
a hand-back. It is not part of the drift, and it crosses the hold rule's 0.5 rad/s in one of the three runs. The
hand-back rules of the delayed/dropped-hold scenarios do not depend on the restart stream and fail as before.

### Slow factor

The rule "the slow lowering's peak arm speed is at most half of the normal lowering's" fails at the old factor 3
and passes at 4 and 5. The user chose 4 (decision 1).

| Row (case out) | slow 3 | slow 4 | slow 5 | limit (half of 2.045) |
|---|---|---|---|---|
| raise | 1.126 | 0.946 | 0.796 | 1.022 |
| ready | 1.125 | 0.948 | 0.828 | 1.022 |
| trial | 1.100 | 0.943 | 0.816 | 1.022 |
| lower | 1.111 | 0.968 | 0.846 | 1.022 |

The peak is the right elbow in the recorded lowering; it is a real motion, not noise (over 4, 10 and 20 physics
steps it stays 1.12, 1.08, 0.99 rad/s at slow 3). With `normal-02` as the reference (limit 1.000) the verdicts are
the same. The peak does not scale as 1/factor: slow 3 gives 53-55% of the normal peak, slow 4 46-47%, slow 5 39-41%.

### Findings

1. **5 s standing after the recovery's hand-back (0.1 rad), judged from the confirmation, failed in 12 of 14 runs at
   slow 3 (0.103-0.132 rad).** The user moved the window start to 1 s after the confirmation (decision 2): all 22
   recovery hand-backs pass (0.016-0.046 rad).
   The normal hand-back moves the arm by the same amount (0.112-0.131 rad), so this comes from the deploy in
   PLANNER, not from the recovery: within 0.5 s after the PLANNER entry the arm settles about 0.1 rad off the hold
   (mostly the left wrist pitch) and then stays (0.02-0.05 rad from +1 s). The hold itself is right: the logged hold
   targets equal the measured joints.
2. **The restarted console's measured hold, in PLANNER, lets the arm drift.** In its 5.5 s window the restarted
   console builds a new measured hold every tick (274 distinct holds). In POSE the deploy does not use them (arm
   0.011-0.044 rad). In PLANNER it does, and each new hold takes the arm's last position, so the arm sinks step by
   step: 0.372 rad in `cross-packets-planner` (left wrist pitch -0.10 to -0.47 in the holds), 0.745 rad in
   `console-kill-planner-command`, and 0.555 rad at 0.519 rad/s (the hold rule fails) in
   `planner-start-delayed-console-kill`, where the delayed switch to PLANNER happened inside the window. After the
   window the console repeats one hold and the drift stops. **Fixed** (ruling: "sent every tick" does not mean
   "measured every tick"): the hold is now measured once per window; see "After the restart-hold fix".
3. **Planner holds delayed by 0.5 s or lost (design "Residual delivery risk"):** the deploy enters PLANNER before
   any hold arrives and clears the hand targets: the fingers move 0.57-0.60 rad (delayed) and 1.73 rad (dropped).
   The arm moves 0.112-0.130 rad, about the normal hand-back's 0.112-0.131. After the fix: fingers 0.637 / 1.725 rad,
   arm 0.119 / 0.111 rad. The rules stay false; **the user accepted the risk** for this scope (decision 3).
4. (Accepted analysis choice) "Do not move the arm" has no number in the design; the analysis judges arm motion
   under 0.1 rad, the design's standing limit, besides the hold rule; 0.15 rad where the deploy is in PLANNER (decision
   3, 2026-12-22).
5. **The `planner` row's first recovery packet** is `n/a` (decision 4): it cannot be compared: the module's take-over had sent pose packets
   (the planner token) in PLANNER, and the recovery sends the measured hold. The robot's motion in that hold was
   0.074-0.085 rad at 0.25-0.29 rad/s (within the hold rule).
6. (Accepted) The console sends nothing between the engage and the module's first frame (2.56 s in `normal-*`, 17 s in
   `smoke-full-01`, where the operator waited before prepare): it has no packet to repeat. This is as the original
   (no hold before the take-over). The send-gap rule is counted from the session's acceptance; in the normal runs
   prepare followed at once, so an idle PLANNER after acceptance was not measured.
7. In `console-kill-pose-command` and `console-kill-planner-command` the console died 0.3 ms after its command, but
   the deploy finished both switches with the packets it already had (23 ms and 118 ms) before the restarted console
   sent anything (0.34-0.39 s). A switch still pending when the new console starts was exercised only with the
   filter (`planner-start-delayed-console-kill`) and in the module-kill rows `pose-pending` and `planner-pending`.

### POSE entry transient (info, 2026-12-22)

For every run with a PLANNER to POSE entry (77 of 95; the `planner` kill rows and `cross-packets-planner` have none)
`result.json` has `POSE entry transient (info)`: the largest arm joint motion (rad) and the peak arm joint speed
(rad/s, per physics step) in the 1.0 s after the first feedback that shows POSE (`planner_reference_active` = 0), with
the joint, and `raise_started`: whether the console's sent pose token moved in that window (a commanded motion;
`sent_token_change` is its size). Not judged. Without a raise the motion is the deploy's own; with a raise it cannot be
told apart from the commanded motion. Motion is measured from the first sample of the window, so it is smaller than
the 0.498 / 0.404 rad measured from the PLANNER posture (the swing starts before the first POSE feedback).

Two different wrist events (user 12-22, all in simulation on `h100_174` unless said otherwise). The deploy's PLANNER
standing posture is set at startup, before any console action, as A (right wrist roll about +0.24) or B (about
-0.2), about 50/50 (`h174-full` 19 A / 19 B; `h174-r2` 28 A / 25 B).

- **No-raise swing (accepted risk, user 12-22).** With a constant token the deploy's own policy moves the right
  wrist from posture A toward -0.25: 0.31-0.50 rad at 1.2-1.8 rad/s. 3 cases: `h174-full-kill-pose-pending-case-out-01`,
  `h174-full-kill-stance-case-in-01`, `h174-r2-kill-stance-out-01`. It does not always start right after the POSE
  entry: in `h174-r2-kill-stance-out-01` it started 3.0 s into the hold (so the 1.0 s window below does not show it;
  the hold rule's 1.223 rad/s does). Not seen in 13 POSE entries in the original loop's recordings on robot 222 (at
  most 0.061 rad, 0.36 rad/s). Still the first check in the robot test.
- **Fast wrist roll during the raise.** When the raise starts from posture B, the right wrist roll moves 0.60-0.65 rad
  at 3.8-4.3 rad/s about 0.6 s into the raise; from posture A the raise is slow (0.75-1.14 rad/s). Pre-existing: the
  original loop on robot 222 shows it (two recordings from posture B: 3.49 and 2.85 rad/s; seven from posture A:
  1.66-1.84 rad/s). The cause ("two decoder solutions for nearly the same token") is inferred, not tested.
- **Port difference.** The raise starts 0.03 s after the POSE confirmation; the original waited 1.1 s in simulation
  and 2-24 s on the robot (a human pressed Enter). This does not change the fast roll (it comes 0.6 s after the raise
  start in both). Left as is; a wait is an open option for the user.

Runs where it is over 0.2 rad: 62 of 77. Two have no raise in the window, so the motion is the deploy's own: the
right wrist (the no-raise swing above). In the 60 runs with a raise the motion is the raise: right wrist roll 0.598-0.654 rad at 3.77-4.23
rad/s in 29 runs, right elbow 0.374-0.427 rad at 0.75-1.14 rad/s in 31 runs. The other 15 runs without a raise
(`kill-pose-pending`, `kill-stance`, `*-pose-command` rows) moved 0.022-0.041 rad.

| Run | Arm motion, 1.0 s (rad, joint) | Peak arm speed (rad/s, joint) | Raise started in the window |
|---|---|---|---|
| `h174-full-kill-pose-pending-case-out-01` | 0.441 (right_wrist_roll) | 1.79 (right_wrist_roll) | no |
| `h174-full-kill-stance-case-in-01` | 0.312 (right_wrist_roll) | 1.55 (right_wrist_roll) | no |
| `console-kill-planner-command-02` | 0.650 (right_wrist_roll) | 3.77 (right_wrist_roll) | yes |
| `console-kill-planner-command-fix1` | 0.629 (right_wrist_roll) | 3.96 (right_wrist_roll) | yes |
| `console-kill-trial-01` | 0.639 (right_wrist_roll) | 3.84 (right_wrist_roll) | yes |
| `console-kill-trial-fix1` | 0.404 (right_elbow) | 0.93 (right_elbow) | yes |
| `cross-packets-pose-01` | 0.654 (right_wrist_roll) | 3.78 (right_wrist_roll) | yes |
| `cross-packets-pose-fix1` | 0.632 (right_wrist_roll) | 4.06 (right_wrist_roll) | yes |
| `h174-fix2-normal-01` | 0.390 (right_elbow) | 1.02 (right_elbow) | yes |
| `h174-fix2-normal-02` | 0.400 (right_elbow) | 1.03 (right_elbow) | yes |
| `h174-fix2-normal-03` | 0.401 (right_elbow) | 1.05 (right_elbow) | yes |
| `h174-full-console-kill-planner-command-01` | 0.616 (right_wrist_roll) | 4.08 (right_wrist_roll) | yes |
| `h174-full-console-kill-trial-01` | 0.634 (right_wrist_roll) | 4.09 (right_wrist_roll) | yes |
| `h174-full-cross-packets-pose-01` | 0.629 (right_wrist_roll) | 4.04 (right_wrist_roll) | yes |
| `h174-full-cross-packets-pose-02` | 0.630 (right_wrist_roll) | 4.23 (right_wrist_roll) | yes |
| `h174-full-cross-packets-pose-03` | 0.623 (right_wrist_roll) | 3.79 (right_wrist_roll) | yes |
| `h174-full-kill-lower-case-in-01` | 0.633 (right_wrist_roll) | 4.08 (right_wrist_roll) | yes |
| `h174-full-kill-lower-case-out-01` | 0.631 (right_wrist_roll) | 4.00 (right_wrist_roll) | yes |
| `h174-full-kill-planner-pending-case-in-01` | 0.600 (right_wrist_roll) | 4.04 (right_wrist_roll) | yes |
| `h174-full-kill-planner-pending-case-out-01` | 0.393 (right_elbow) | 1.04 (right_elbow) | yes |
| `h174-full-kill-raise-case-in-01` | 0.374 (right_elbow) | 1.02 (right_elbow) | yes |
| `h174-full-kill-raise-case-out-01` | 0.628 (right_wrist_roll) | 4.02 (right_wrist_roll) | yes |
| `h174-full-kill-ready-case-in-01` | 0.401 (right_elbow) | 0.97 (right_elbow) | yes |
| `h174-full-kill-ready-case-out-01` | 0.629 (right_wrist_roll) | 4.07 (right_wrist_roll) | yes |
| `h174-full-kill-trial-case-in-01` | 0.398 (right_elbow) | 1.03 (right_elbow) | yes |
| `h174-full-kill-trial-case-out-01` | 0.625 (right_wrist_roll) | 4.10 (right_wrist_roll) | yes |
| `h174-full-pl-delayed-ckill-01` | 0.400 (right_elbow) | 1.01 (right_elbow) | yes |
| `h174-full-planner-delay-handback-01` | 0.611 (right_wrist_roll) | 4.14 (right_wrist_roll) | yes |
| `h174-full-planner-delay-restart-handback-01` | 0.402 (right_elbow) | 1.14 (right_elbow) | yes |
| `h174-full-planner-drop-handback-01` | 0.620 (right_wrist_roll) | 4.18 (right_wrist_roll) | yes |
| `h174-full-planner-drop-restart-handback-01` | 0.598 (right_wrist_roll) | 3.98 (right_wrist_roll) | yes |
| `h174-full-smoke-01` | 0.624 (right_wrist_roll) | 4.04 (right_wrist_roll) | yes |
| `kill-lower-case-in-01` | 0.404 (right_elbow) | 0.95 (right_elbow) | yes |
| `kill-lower-case-out-01` | 0.422 (right_elbow) | 0.75 (right_elbow) | yes |
| `kill-lower-case-out-s4` | 0.645 (right_wrist_roll) | 3.91 (right_wrist_roll) | yes |
| `kill-lower-case-out-s5` | 0.624 (right_wrist_roll) | 4.14 (right_wrist_roll) | yes |
| `kill-planner-pending-case-in-01` | 0.406 (right_elbow) | 0.89 (right_elbow) | yes |
| `kill-planner-pending-case-out-01` | 0.630 (right_wrist_roll) | 4.07 (right_wrist_roll) | yes |
| `kill-raise-case-in-01` | 0.642 (right_wrist_roll) | 3.95 (right_wrist_roll) | yes |
| `kill-raise-case-out-01` | 0.409 (right_elbow) | 1.02 (right_elbow) | yes |
| `kill-raise-case-out-s4` | 0.634 (right_wrist_roll) | 4.04 (right_wrist_roll) | yes |
| `kill-raise-case-out-s5` | 0.405 (right_elbow) | 0.95 (right_elbow) | yes |
| `kill-ready-case-in-01` | 0.407 (right_elbow) | 0.94 (right_elbow) | yes |
| `kill-ready-case-out-01` | 0.404 (right_elbow) | 0.91 (right_elbow) | yes |
| `kill-ready-case-out-s4` | 0.391 (right_elbow) | 0.86 (right_elbow) | yes |
| `kill-ready-case-out-s5` | 0.406 (right_elbow) | 0.91 (right_elbow) | yes |
| `kill-trial-case-in-01` | 0.632 (right_wrist_roll) | 3.86 (right_wrist_roll) | yes |
| `kill-trial-case-out-01` | 0.626 (right_wrist_roll) | 3.90 (right_wrist_roll) | yes |
| `kill-trial-case-out-s4` | 0.408 (right_elbow) | 0.96 (right_elbow) | yes |
| `kill-trial-case-out-s5` | 0.395 (right_elbow) | 0.92 (right_elbow) | yes |
| `normal-01` | 0.399 (right_elbow) | 0.84 (right_elbow) | yes |
| `normal-02` | 0.407 (right_elbow) | 0.87 (right_elbow) | yes |
| `planner-delay-handback-01` | 0.653 (right_wrist_roll) | 3.85 (right_wrist_roll) | yes |
| `planner-delay-restart-handback-01` | 0.402 (right_elbow) | 0.90 (right_elbow) | yes |
| `planner-delay-restart-handback-fix1` | 0.410 (right_elbow) | 0.93 (right_elbow) | yes |
| `planner-drop-handback-01` | 0.395 (right_elbow) | 0.95 (right_elbow) | yes |
| `planner-drop-restart-handback-01` | 0.406 (right_elbow) | 0.91 (right_elbow) | yes |
| `planner-drop-restart-handback-fix1` | 0.411 (right_elbow) | 0.97 (right_elbow) | yes |
| `planner-start-delayed-console-kill-01` | 0.393 (right_elbow) | 0.97 (right_elbow) | yes |
| `planner-start-delayed-console-kill-fix1` | 0.640 (right_wrist_roll) | 3.91 (right_wrist_roll) | yes |
| `smoke-01` | 0.427 (right_elbow) | 0.77 (right_elbow) | yes |
| `smoke-full-01` | 0.401 (right_elbow) | 0.99 (right_elbow) | yes |

The table is a hand-made extract of the `result.json` files (no script generates it), so the `h174-r2` runs are
summarised, not listed: 34 of the 53 have a PLANNER to POSE entry. 27 are over 0.2 rad, all with a raise: right wrist
roll 0.593-0.644 rad at 3.85-4.32 rad/s in 13 runs, right elbow 0.393-0.414 rad at 0.91-1.12 rad/s in 14 runs. The 6
without a raise (and the one with a raise at 0.025 rad) moved 0.023-0.031 rad in the window. No no-raise swing falls
in the 1.0 s window in `h174-r2`; the one case (`h174-r2-kill-stance-out-01`) starts 3.0 s in.

## h100_174 runs (2026-12-21)

The same suite on the server `h100_174`: GPU 2 only (H100 80GB), image `jihun/g1-handover-sim:20261221`, sim
container on CPUs 88-95,184-191, policy server (same command and checkpoint) on 40-43,136-139. Details: `env-h174.md`.

### Results

Slow factor 4 (the default). Reference for the slow lowering: `h174-fix2-normal-01` (normal lowering peak 2.474
rad/s, limit 1.237). 47 runs, each in `runs/<name>/result.json`: the full set (`h174-full-*`), 3 normal runs after
the pace fix (`h174-fix2-normal-*`) and 6 re-runs of `kill-pose-pending` (`h174-kpp-*`). No deploy stop in any run;
one engage and no stop command in every run.

| Run | true | false | inconclusive | n/a |
|---|---|---|---|---|
| `h174-fix2-normal-01` | 10 | 0 | 0 | 0 |
| `h174-fix2-normal-02` | 10 | 0 | 0 | 0 |
| `h174-fix2-normal-03` | 9 | 1 | 0 | 0 |
| `h174-full-console-kill-planner-command-01` | 5 | 0 | 0 | 0 |
| `h174-full-console-kill-pose-command-01` | 5 | 0 | 0 | 0 |
| `h174-full-console-kill-trial-01` | 11 | 0 | 0 | 0 |
| `h174-full-cross-packets-planner-01` | 8 | 0 | 0 | 0 |
| `h174-full-cross-packets-planner-02` | 8 | 0 | 0 | 0 |
| `h174-full-cross-packets-planner-03` | 8 | 0 | 0 | 0 |
| `h174-full-cross-packets-planner-04` | 8 | 0 | 0 | 0 |
| `h174-full-cross-packets-planner-05` | 8 | 0 | 0 | 0 |
| `h174-full-cross-packets-planner-06` | 8 | 0 | 0 | 0 |
| `h174-full-cross-packets-planner-07` | 8 | 0 | 0 | 0 |
| `h174-full-cross-packets-planner-08` | 8 | 0 | 0 | 0 |
| `h174-full-cross-packets-planner-09` | 8 | 0 | 0 | 0 |
| `h174-full-cross-packets-planner-10` | 8 | 0 | 0 | 0 |
| `h174-full-cross-packets-pose-01` | 8 | 0 | 0 | 0 |
| `h174-full-cross-packets-pose-02` | 8 | 0 | 0 | 0 |
| `h174-full-cross-packets-pose-03` | 8 | 0 | 0 | 0 |
| `h174-full-kill-lower-case-in-01` | 10 | 0 | 0 | 0 |
| `h174-full-kill-lower-case-out-01` | 11 | 0 | 0 | 0 |
| `h174-full-kill-planner-case-in-01` | 6 | 0 | 0 | 1 |
| `h174-full-kill-planner-case-out-01` | 7 | 0 | 0 | 1 |
| `h174-full-kill-planner-pending-case-in-01` | 9 | 0 | 0 | 0 |
| `h174-full-kill-planner-pending-case-out-01` | 10 | 0 | 0 | 0 |
| `h174-full-kill-pose-pending-case-in-01` | 10 | 0 | 0 | 0 |
| `h174-full-kill-pose-pending-case-out-01` | 10 | 1 | 0 | 0 |
| `h174-full-kill-raise-case-in-01` | 10 | 0 | 0 | 0 |
| `h174-full-kill-raise-case-out-01` | 11 | 0 | 0 | 0 |
| `h174-full-kill-ready-case-in-01` | 10 | 0 | 0 | 0 |
| `h174-full-kill-ready-case-out-01` | 11 | 0 | 0 | 0 |
| `h174-full-kill-stance-case-in-01` | 10 | 0 | 0 | 0 |
| `h174-full-kill-stance-case-out-01` | 11 | 0 | 0 | 0 |
| `h174-full-kill-trial-case-in-01` | 10 | 0 | 0 | 0 |
| `h174-full-kill-trial-case-out-01` | 11 | 0 | 0 | 0 |
| `h174-full-pl-delayed-ckill-01` | 5 | 0 | 0 | 0 |
| `h174-full-planner-delay-handback-01` | 4 | 2 | 0 | 0 |
| `h174-full-planner-delay-restart-handback-01` | 6 | 2 | 0 | 0 |
| `h174-full-planner-drop-handback-01` | 4 | 2 | 0 | 0 |
| `h174-full-planner-drop-restart-handback-01` | 7 | 1 | 0 | 0 |
| `h174-full-smoke-01` | 6 | 0 | 0 | 0 |
| `h174-kpp-in-02` | 10 | 0 | 0 | 0 |
| `h174-kpp-in-03` | 10 | 0 | 0 | 0 |
| `h174-kpp-out-02` | 11 | 0 | 0 | 0 |
| `h174-kpp-out-03` | 11 | 0 | 0 | 0 |
| `h174-kpp-out-04` | 11 | 0 | 0 | 0 |
| `h174-kpp-out-05` | 11 | 0 | 0 | 0 |
| **47 runs** | **407** | **9** | **0** | **2** |

False verdicts (9; 13 before the decisions of 2026-12-22):

| Run | Rule | Value | Limit |
|---|---|---|---|
| `h174-fix2-normal-03` | send gaps | p99 20.17 ms, max 42.35 ms | p99 25 ms, max 40 ms |
| `h174-full-kill-pose-pending-case-out-01` | hold: arm joint speed | 1.793 rad/s (arm motion 0.498 rad, info) | 0.5 rad/s |
| `h174-full-planner-delay-handback-01` | hand-back: arm / finger motion | 0.124 / 0.408 rad | 0.1 / 0.3 rad |
| `h174-full-planner-delay-restart-handback-01` | hand-back: arm / finger motion | 0.133 / 0.527 rad | 0.1 / 0.3 rad |
| `h174-full-planner-drop-handback-01` | hand-back: arm / finger motion | 0.116 / 1.722 rad | 0.1 / 0.3 rad |
| `h174-full-planner-drop-restart-handback-01` | hand-back: finger motion | 1.721 rad | 0.3 rad |

The `planner-*-handback` failures are the accepted residual delivery risk (user decision 3). `cross-packets-planner`
(10 runs): restart-window arm joint speed 0.309, 0.395, 0.317, 0.371, 0.321, 0.274, 0.323, 0.291, 0.334, 0.300
rad/s (limit 0.5); the peak is the left wrist pitch (run 02: left wrist roll) 0.05-0.39 s after the first hold
packet; arm motion 0.065-0.107 rad. Three of them (07, 08, 10: 0.104, 0.107, 0.103 rad) failed the old 0.1 rad limit;
the user set 0.15 rad for PLANNER on 2026-12-22 (decision 3), so all 10 pass. The false echoed-token verdict of
`h174-full-console-kill-trial-01` (0.0625, one quantum) is gone with the two-step limit. No other verdict changed,
except the new echoed-token and sent-packet rules (all true).

`h174-full-kill-pose-pending-case-out-01` (the 1.79 rad/s): the console sent one constant pose packet (603 packets,
one token) and the pending POSE command; the filter delivered the POSE command 2.50 s after the kill (1.48 s into
the hold). In PLANNER the right wrist stood at roll/pitch/yaw +0.25/+0.02/-0.27. After the POSE entry the deploy's
own action (`last_action`) drove it to -0.25/+0.27/-0.10 within about 0.6 s (wrist roll 0.498 rad, peak 1.79
rad/s at +0.30 s after the entry). After the grounded startup, the PLANNER wrist settles in one of two postures
(A: roll about +0.25; B: about -0.21 with pitch +0.26). With no raise the arm moved from A toward the B values in 2
of 8 such entries on h174 in this set (this run and `h174-full-kill-stance-case-in-01`, 0.404 rad, before its hold
window), later a third time in `h174-r2-kill-stance-out-01` (3.0 s into the hold; see "POSE entry transient"), and
in 0 of 5 on the workstation; never from B. The re-runs `h174-kpp-out-02..05` and
`h174-kpp-in-02..03` (4 in the first posture, 2 in the second) all passed (0.14-0.19 rad/s). The kill always lands
at the "POSE switch issued" line (within 16 ms) and the entry 2.5 s later, so the timing does not explain it. This is
deploy behaviour at the POSE entry, not a console packet; it also happens at a normal take-over, where the raise
follows and no rule judges it. **Decided 2026-12-22: accepted risk for this scope** (decision 1): the rule stays
false; the transient is reported as info for every run (next section); Task 17 checks robot 222 first. Options not
taken: a deploy blend after the POSE entry; a pre-posture or a refusal in the take-over.

Pre-fix runs, not in `runs/` (totals only, true/false, with the rules of 2026-12-21): `h174-smoke-01` 4/1, `h174-normal-01..03` 7/2, 8/1, 7/2
(sim on 12 CPUs); `h174-smoke-02` 4/1, `h174-normal-04..06` 7/2, 7/2, 7/2; the instrumented `h174-diag-normal-01..04`
7/2 each. Their false verdicts were the pace rule (below), the echoed token (items A-C below) and, in `h174-normal-06`,
a guard freeze (stale Dex3 feedback after a 124 ms simulator stall) that stopped the scenario.

### Timing against the workstation

| Measure | h174 | Workstation |
|---|---|---|
| Send gaps p99 / max | 20.14-20.17 ms / 20.26-42.35 ms | 20.1-20.5 ms / 21.9-22.7 ms |
| Largest feedback gap | 37.9 ms | 32 ms |
| POSE confirmed (smoke) | 40 ms | 31 ms |
| PLANNER confirmed (finish, recovery) | 0.047-0.140 s | 0.035-0.131 s |
| Pace after the fix (normal) | 99.95-99.98 %, no double miss | 100 % |
| Normal lowering peak | 2.38-2.47 rad/s | 2.00-2.05 rad/s |
| Slow lowering peak, slow 4 (raise, ready, trial, lower) | 1.04-1.14 rad/s (limit 1.237) | 0.94-0.97 rad/s (limit 1.022) |
| Simulator step p99 / largest | 12-14 ms / 77-124 ms | 7.7-8.3 ms / 17-30 ms |

### Pace: root cause and fix

On the first trial's episode end, `LoopController._start_take_detector` calls `take_reference`, whose first
`np.median`/`np.percentile` imports `numpy.ma`, `inspect`, `dis` and `tokenize`. On h174 this took 56-64 ms on the
control thread (the image venv has no `.pyc` files and `run_sim.py` sets `PYTHONDONTWRITEBYTECODE=1`), so the
module's frame came 39 ms late: 2-4 missed ticks in a row. The workstation pays 9 ms, hidden under the 20 ms tick.
Fix (coordinator): the module's `start` calls `take_reference` once on dummy data before the threads start.
Measured and ruled out: garbage collection (`gc.freeze` holds), trial and evidence file writes, VLM calls, the relay
and the console.

### Platform limits

- Camera render: an EGL render of the 640 x 480 head camera takes 7.65 ms (p50) on the H100, longer than the 5 ms
  step, and up to 13.5 ms while the policy runs on the same GPU. Render steps make most of the steps over 20 ms.
- Container-wide stalls: rarely every process of the sim container stalls 50-125 ms at once (3 events in 1 of 4
  instrumented runs; not garbage collection, not throttling, not memory pressure in the container; `kcompactd1` ran
  on the sim CPUs in one of them). Other tenants use about 0.26 CPU of the 16 sim CPUs.
- CPU frequency: governor `powersave`; the sim CPUs ran at 1.57-1.74 GHz on average (0.74-3.65 GHz), against up to
  4.9 GHz on the workstation.
- Run names: the run path plus `/relay/status` must stay within 100 characters, so a run name has at most 43
  characters (`h174-full-planner-start-delayed-console-kill-01`, 47, was refused and re-run as
  `h174-full-pl-delayed-ckill-01`).
- The scenario driver ends a run when a freeze it did not request lasts 20 s (`FROZEN_GIVE_UP_S`), through the normal
  stop path; the run is then marked not finished.

### Decided 2026-12-22 (was: open, user decision)

The echoed-token rule's three causes: A, the take-over's captured planner token differs from the live one by one
quantum (0.0625) at the POSE switch; B, the deploy takes the newer of two console packets (two slew steps, 0.0625); C,
the "whole run" window includes the deploy's startup frames before the first pose packet. The user decided: A is a
code fix (the take-over follows the deploy's echoed token until the POSE switch is confirmed); B is the two-rule pair
(sent: one slew step; echoed: two slew steps); C is the window from the first pose packet. See "User decisions
(2026-12-22)". With the new rules `h174-full-console-kill-trial-01` passes (echoed step 0.0625 <= 0.10; sent step
0.050).

### h174-r2 (2026-12-22, after the echoed-token fix)

53 runs on `h100_174` (sim only), after the take-over follows the deploy's echoed token until the POSE switch is
confirmed: 38 runs of the suite, 5 re-runs and 10 extra `cross-packets-planner` runs (16 in total). Reference for
the slow lowering: `h174-r2-normal-01`. Judged with the rules after the second set of decisions (user 12-22):
**421 true, 13 false, 6 inconclusive, 6 n/a**. No deploy stop in any run that ran to its end.

Remaining false and inconclusive verdicts:

| Run | Rule | Value | Limit | Why |
|---|---|---|---|---|
| `h174-r2-pl-delay-hb-01` | hand-back: arm / finger motion | 0.120 / 0.520 rad | 0.1 / 0.3 rad | accepted delivery risk |
| `h174-r2-pl-delay-rs-hb-01` | hand-back: arm / finger motion | 0.123 / 0.511 rad | 0.1 / 0.3 rad | accepted delivery risk |
| `h174-r2-pl-drop-hb-01` | hand-back: arm / finger motion | 0.122 / 1.723 rad | 0.1 / 0.3 rad | accepted delivery risk |
| `h174-r2-pl-drop-rs-hb-02` | hand-back: arm / finger motion | 0.142 / 1.723 rad | 0.1 / 0.3 rad | accepted delivery risk |
| `h174-r2-normal-01` | pace | share 99.88 %, two misses in a row: 2 | 99 %, never two in a row | platform stall |
| `h174-r2-kill-stance-out-01` | hold: arm joint speed | 1.223 rad/s | 0.5 rad/s | no-raise wrist swing, accepted |
| `h174-r2-ck-planner-cmd-01` | scenario ran to its end (+ console kill inconclusive) | no `PLANNER command issued` line in 10 s | | scenario stopped (platform stall, guard freeze); re-run as `-02`, which ran to the end |
| `h174-r2-pl-drop-rs-hb-01` | scenario ran to its end, filter applied (false); 5 more rules inconclusive | frozen 20 s (guard: `incompatible_controller_telemetry`) | | scenario stopped (platform stall, guard freeze); re-run as `-02`, which ran to the end |

These are the verdicts expected beforehand; there is no difference. The two stopped runs stay in `runs/` with their
verdicts.

a. **The set.** 53 runs: the 38 suite runs, 5 re-runs, 10 extra `cross-packets-planner` runs. The echoed-token fix
   adds one single missed frame per run (the first POSE tick); two in a row never come from that cause. The pace
   miss in `h174-r2-normal-01` is a platform stall.
b. **Sent-packet rule** in this set: see "User decisions (2026-12-22, second set)" (the exemption applies in 14 runs
   across all sets).
c. **Two PLANNER standing postures** are set at startup, before any console action: A (right wrist roll about +0.24)
   and B (about -0.2), about 50/50 (`h174-full` 19 A / 19 B; `h174-r2` 28 A / 25 B).
d. **`cross-packets-planner` restart-window arm speed depends on the posture**, with no overlap in 26 runs: A
   0.236-0.380 rad/s (18 runs), B 0.395-0.682 rad/s (8 runs); arm motion 0.061-0.108 rad in all. The scenario issues
   no POSE switch, so the echoed-token fix is not on its path. The limit in this scenario is 1.0 rad/s (user 12-22;
   was 0.5). Why posture B reacts faster to the first hold is not known (deploy behaviour, measured only).
e. **Wrist findings:** see "POSE entry transient" above.

### h174-r3 (2026-12-28, after the Codex branch reviews and the key-read change)

38 runs of the suite on `h100_174` (sim only), code at commit `38ed8015a1`: the fixes of the Codex branch reviews
1-11, and the console reads the terminal in its own tick (reviews 12-15). Reference for the slow lowering:
`h174-r3-normal-01`. All 38 runs ran to their end at the first try: **315 true, 10 false, 0 inconclusive, 6 n/a**
with the rules of 12-22; **317 true, 8 false** with the limit of 2026-12-29 (item a). No deploy stop in any run.

| Run | Rule | Value | Limit | Why |
|---|---|---|---|---|
| `h174-r3-pl-delay-hb-01` | hand-back: arm / finger motion | 0.120 / 0.570 rad | 0.1 / 0.3 rad | accepted delivery risk |
| `h174-r3-pl-delay-rs-hb-01` | hand-back: arm / finger motion | 0.110 / 0.406 rad | 0.1 / 0.3 rad | accepted delivery risk |
| `h174-r3-pl-drop-hb-01` | hand-back: arm / finger motion | 0.115 / 1.723 rad | 0.1 / 0.3 rad | accepted delivery risk |
| `h174-r3-pl-drop-rs-hb-01` | hand-back: arm / finger motion | 0.110 / 1.721 rad | 0.1 / 0.3 rad | accepted delivery risk |
| `h174-r3-kill-planner-out-01` | hold: arm joint speed | 0.515 rad/s (arm motion 0.083 rad, info) | 0.5 rad/s (now 1.0: true) | the deploy is in PLANNER, standing posture B (right wrist roll -0.2) |
| `h174-r3-ck-planner-cmd-01` | restart window: arm joint speed | 0.551 rad/s (arm motion 0.239 rad, info) | 0.5 rad/s (now 1.0: true) | console killed at the PLANNER command; posture A (+0.3) |

a. **The two new false verdicts: decided 2026-12-29 (user), the limit is 1.0 rad/s in these two rules.** Both are the arm speed while the deploy is in PLANNER and the
   console sends planner holds; the limit 1.0 rad/s (user 12-22) applies to `cross-packets-planner` only, these two
   rules kept 0.5 until then. `kill-planner-case-out` was true in the earlier sets; `kill-planner-in-01` of this set (posture A)
   gave 0.282 rad/s, so the posture dependence of "h174-r2" item d is a likely cause, measured in one run only.
   `console-kill-planner-command` gave 0.478 and 0.361 rad/s on the workstation; the cause of 0.551 is not known.
   Run again on 2026-12-29, five more runs each (`-02` to `-06`, same commit, same reference; 70 true, 1 false,
   5 n/a; no stall or write-guard line):

   | Scenario | Rule | Runs | Values (rad/s) | Limit |
   |---|---|---|---|---|
   | `kill-planner-case-out` | hold: arm joint speed | 6 | posture B (2 runs: `-01`, `-03`): **0.515, 0.570, false**; posture A (4 runs): 0.274-0.363, true | 0.5 |
   | `console-kill-planner-command` | restart window: arm joint speed | 6 | 0.322, 0.392, 0.462, 0.465, 0.498, **0.551 (false)**; no relation to the startup posture | 0.5 |

   `kill-planner-case-out` repeats the posture dependence of "h174-r2" item d (posture B 0.395-0.682 rad/s in
   `cross-packets-planner`): both false runs are posture B, no posture A run is over 0.36. In
   `console-kill-planner-command` the kill comes in the hand-back itself and the peak spreads over 0.32-0.55 around the
   limit. With 1.0 rad/s all 12 runs pass (largest value 0.570); the table shows the verdicts at 0.5.
b. **Console checks added by the reviews:** no `not sent within 60 ms`, `CONSOLE STALLED` or `KEYBOARD LOST` line in
   any of the 38 runs. In the three `normal` runs the only freeze is the scripted agent stop; no policy deadline or
   timeout line; pace share >= 99.93 %, never two misses in a row; send gap max 30.8 ms.
c. `cross-packets-planner` (3 runs, all posture A): 0.308-0.359 rad/s, arm motion 0.091-0.093 rad.

## Files

- `run_sim.py`: the launcher (host part, namespace part, recorder, packet filter, DimOS process, MCP call, the
  scenario driver and the scripted person). It also has the readers `read_feedback` and `physics_records`.
- `analyze.py`: the pass rules.
- `runs/<name>/result.json`: each run's verdicts (copied from the run folder; under 75 KB).
- Copied, with a provenance line, `# ruff: noqa` and `# fmt: off` (see `env.md`):
  - `loop_sim_worker.py` (amended, see its docstring);
  - `scene_s10.py`;
  - `oracle_vlm_server.py` (amended: `bottle_on_robot_hand` for `TAKEN_PROMPT`);
  - `geometry.py`;
  - `scene.py` (amended: the native worktree is the `--native` option).
- `d435i_head.json`: verbatim.
- `env.md`: the dependency manifest.

Run folder (`/mnt/data/jihun/g1_bottle_handover_sim/runs/<name>/`, never in the repo):

- `run.json`: arguments (scenario, slow), commits, binary hash, scene.
- `events.jsonl`: launches, keys, startup, restore, the scenario's `mark`s, exits; monotonic and wall times.
- `console-lines.jsonl`: the console's terminal lines with their receive time.
- `feedback.msgpack`: the recorder. One msgpack array per message: `[receive monotonic, wall, raw bytes]`, all
  topics (`g1_debug`, `robot_config`), flushed every 0.2 s.
- `physics.bin.gz` and `physics-format.json`: one record per physics step (200 Hz): the 14 arm joints, the 14 Dex3
  joints, pelvis height, the robot bodies touching the case (bit mask), `ncon`. Flushed every 0.2 s.
- `filter.json`, `filter.msgpack`: the filter's rules and log (filter scenarios only).
- `ground-truth.jsonl`, `bottle-state.json`: the original's 20 Hz state.
- `oracle.jsonl`, `mcp.jsonl`, `sonic-lines.jsonl` (the deploy lines with their receive time).
- `session/`: the console's session folder, with `console_send.bin`, `console_events.jsonl`, the trial files and
  `results.jsonl`.
- `relay/`, `controller/`, `dimos-logs/`, `logs/*.log`: the process outputs, including `console-tty.log`.
- `result.json`: the analysis.

## Provenance

- DimOS: this worktree, branch `jihun/feat/g1-bottle-handover` at `d5a3cff3a4` plus the uncommitted Tasks 1-15
  (`run.json` records the commit and the count of dirty files). The `-fix1*` runs include the restart-hold fix in
  `console_core._restart_stream`; all other runs are from before it.
- Deploy `e182107`, binary sha256 `b73be2fd…97b7`; models and the simulator Python as pinned in `env.md`.
- Policy: the user's `sonic_policy_server.py` on host port 5572, GPU 1, serving
  `/mnt/data/jihun/g1_models/wbt_groot_handover261015_he_full/pretrained_model` (the module checks the served model
  against this checkpoint before `prepare`). Deploy and simulator on GPU 0, as the original.
- Runs made 2026-12-21 on the workstation, DDS domain 37 inside each run's own network namespace.

## Limits

- The re-arm vision is the oracle (scene state), not a VLM. The bottle is contact-free until it is dropped, so the
  wrist feels no take: every take is `confirm_bottle_taken`. Both are as in the original.
- Policy behaviour in simulation does not qualify the policy (trials drop the bottle palm-down; the scripted person
  scores what it sees).
- (Accepted) The deploy's PLANNER initialization cannot be slowed without changing the deploy. The "delayed PLANNER
  initialization" scenario delays the PLANNER commands in the filter instead (3 s): the console sees the same
  unconfirmed switch; the deploy starts its 5 s limit only when the command arrives.
- A delay of the planner hold of more than 4 s (design, "Residual delivery risk") is not simulated.
- `console_send.bin` and `console_events.jsonl` are flushed every 0.2 s, so a SIGKILL of the console loses its last
  0.2 s of records. The analysis takes the console lines from `console-lines.jsonl` and compares the new console's
  first packet with the token the deploy echoed.
- The model files are byte copies (same sha256) under `/mnt/data`, not the original paths (`env.md`).
- With `--gpu 1`, TensorRT warns "Using an engine plan file across different models of devices"; the runs here used
  `--gpu 0` (no warning), as the original.
