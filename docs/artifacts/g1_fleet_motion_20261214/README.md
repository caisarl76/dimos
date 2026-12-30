# Fleet dance: process-level simulation (C4, plan Task 10)

Run on the workstation, 2026-12-15, inside a user and network namespace (loopback only,
multicast route on lo; no robot, no LAN): three `dimos host` daemons (workstation, g1-222,
g1-224, each with its own XDG dirs and TMPDIR), two fake stock deploys
(`demo_sonic_fake_deploy`, receive log in microseconds), and the root
`dimos --simulation mujoco run unitree-g1-sonic-dance-fleet`. The harness
(`dimos/robot/unitree/g1/demo_fleet_dance_sim.py`) acts only as a person and the workstation
would: MCP tools and the executors' local endpoints.

    bash docs/artifacts/g1_fleet_motion_20261214/run-fleet-dance.sh <run-name> [case,...]

The launcher exits 0 only if every case passed (checked: pass 0, unknown case 1, timeout 124).
On its timeout the harness stops its stacks before it exits; no Host, root or temp folder is
left. The harness signals only processes it started: the fleet worker it kills must be named
in this run's log, sit in this stack's workstation Host tree and be younger than the stack
(`select_fleet_pid`, unit-tested in `test_demo_fleet_dance_sim.py`).

Faults are real: process signals (SIGKILL, SIGSTOP/SIGCONT, SIGTERM) and, on robot 222's one
link, an iptables DROP or a tc netem delay. They are not the sim fault switches of the hosted
tests (`_wire`, which fail a call at once). Executor settings are the defaults (hold 2 s,
return 2 s, settle 1 s, speed 1.0); motions are the recorded fixtures `bad_hit`, `catch_long`
and `wave_x3`; the music file is 32 MiB of random bytes (about 3 min of 44.1 kHz stereo).

Results (summaries only; the raw per-case logs are not in the repo):
- `sim-02/results.json`: all eleven cases, launcher exit 1 because of `net_delay_222`, which
  failed on a harness fault: it read the two robots' stop times one after the other, so the
  second robot's time was the moment the harness looked. Its numbers (and `net_cut_222`'s and
  `fleet_worker_kill`'s) are superseded.
- `sim-02-net/results.json`: `net_cut_222`, `net_delay_222`, `fleet_worker_kill` again, both
  robots read in one loop. All PASS, launcher exit 0.

Times are from the fault, on this machine's clocks. "Stop entered" is the first status read
that shows `leaving` (reads every 2 ms); "first planner command" is the fake deploy's receive
time.

| Case | Pass condition | Measured |
|---|---|---|
| `root_kill_play` | SIGKILL of the root in play: stop entered <= 1.2 s; ends `heartbeat_expired`, 5 planner commands, confirmed | bad_hit: stop entered 0.920 s, first planner command 4.259 s. catch_long: 0.916 s, 4.254 s. Both "control returned to SONIC's planner" |
| `root_pause` | SIGSTOP of the root 1.5 s in play: stop entered <= 1.2 s; the ending finishes after SIGCONT; no pose-mode command for 10 s | stop entered 1.017 s, first planner command 4.355 s, 0 pose-mode commands |
| `root_stop_midplay` | SIGTERM of the root (what `dimos stop` sends): 5 planner commands before the executor's own process exits | last planner command 3.761 s; executor process (the one bound to the reference port) exits 3.938 s; whole 222 fragment tree 4.331 s |
| `fleet_worker_kill` | SIGKILL of the SonicMotionFleet worker in a sync run, root alive: both end `fleet_lost`, stop entered <= 1.5 s | 0.962 s / 0.963 s (both leases), both `fleet_lost` |
| `net_cut_222` | iptables DROP on 222's link in a sync run: 222 stop <= 1.2 s, 224 <= 1.5 s, 222 ends confirmed, 224 `stopped_by_request`; a new run starts after repair | 224 0.758 s (fleet link-lost rule), 222 0.937 s (`fleet_lost`, lease; one heartbeat expiry seen as well); planner control returned; next run set up |
| `net_delay_222` | 500 ms each way on 222's link: 222 <= 2.0 s, 224 <= 1.5 s, heartbeat never expires; repair works | 224 0.737 s, 222 1.522 s (`fleet_lost`: the last keepalive arrived late, its lease ran out 1.0 s later); 0 heartbeat expiries. The fleet's stop to 222 did not end it first |
| `sync_start_x10` | 10 sync starts: first play windows of the two deploys <= 10 ms apart; each executor <= 2 ms from T | first play window skew 0.001-2.061 ms; first pose change skew 0.005-0.409 ms; start error 0.69-1.39 ms |
| `stall_100ms` | SIGSTOP 100 ms of 222's executor worker: lag ~0.1 s; out_of_sync seen 0.9-1.6 s after the stall's end; the show goes on | lag 0.089 s; `drift` seen 0.06 s, `out_of_sync` 1.02 s after the stall's end (fleet status polled every 50 ms); both still playing |
| `stall_300ms_x10` | 300 ms stall, 10 random phases: each time both end `stopped_by_request` and the fleet's reason is the drift rule | 10/10; other robot's stop entered 0.347-0.392 s after the stall began; fleet reason "drift 278-302 ms or a robot ran late" |
| `clock_offset` | 15 ms on 224's clock probe: refused with the pair's numbers | "222-224 error 15.4 ms ... limit 10.0 ms. Nothing started." |
| `prepare_cancel_x50` | 50 prepare + Stop All cycles with the 32 MiB music: no private copy left, the 50 Hz idle stream never more than 2 ticks apart, nothing moves | private copies 0 before / 0 after; max idle gap 26.4 / 21.7 ms; `play_motion_all` (prepare incl. music copy and hash on both robots) median 0.065 s, max 0.071 s; 0 pose-mode commands |

"First play window" is the pose window `hold ticks` (100) after the run's first one; the
fixtures still hold the start pose in it, so the first changed pose comes one window later.
Both are reported.

## The lost-link ending (spec 6.7)

With the root gone, a robot in play enters its ordinary stop about 1.0 s after the last
heartbeat, then waits for level feet, returns to the start pose and hands back to the
planner: the first planner command came 4.25-4.36 s after the fault. With only the link cut
or delayed, the robot's own lease stops it (0.94 s cut, 1.52 s with 500 ms delay) and the
fleet stops the other robot at its link-lost time (0.74-0.76 s). These are loopback
observations on this workstation, not hardware results and not upper bounds.

## What this simulation does not show

- Applied start: the fake deploy logs when a message arrives, not when the robot moves.
- Audio: the music helper is a stand-in; audio latency and the music-motion offset are not seen.
- A real network: loopback with an injected DROP or a fixed 500 ms delay; LAN or Wi-Fi jitter,
  partial loss and chrony offsets are not.
- PC2 disk and CPU: the music copy and hash ran on this workstation's disk; the stall cases
  stop one process, they do not load the machine.

## Fleet page shots (C5, plan Task 11)

`run-fleet-dance.sh <name> page_shots` starts one stack and saves the fleet page with headless
Google Chrome inside the same namespace (a throwaway profile under /tmp, removed after each
shot). The shots were taken again after the C5 review fixes (2026-12-16):

- `page/idle.png`: both robots idle, all motions the same on both.
- `page/sync_run.png`: a sync run of wave_x3, music from 224. Both rows show the member, 224's row
  "plays the music", the run line "music from robot 224", drift 0 ms. The selector under it is
  labelled "Next run": it is the next run's setting, not this run's.
- `page/link_cut.png`: robot 222's link cut. 222's row shows its last answer in grey italics,
  "link lost, last answer N s ago" and "engaged: unknown"; 224's row shows how it ended
  ("sync run: ended (stopped_by_request)"); the run line shows "stopping ... robot 222: link_lost".

The fleet state read just after the cut is `page/fleet_state_after_cut.json`; the case result is
`page/results.json`. The browser checks of the buttons are in
`dimos/robot/unitree/g1/test_sonic_fleet_dance_page_browser.py` (`-m web_browser`, Playwright).
