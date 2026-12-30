# G1 fleet motion player: the workstation as host for two or more robots

- Date: 2026-12-14
- Status: draft, revised 2026-12-14 after review round 1 (R1-R8: stop propagation, operator-only
  control, checksums, play conditions, clock probe, fleet loss, ending times, step P0.5). The
  Approved 2026-12-14 after review round 2, with five additions made here: lease meaning and
  one-way link faults (6.7), a locally paused member (6.10), trust of the local endpoint (6.8),
  run-scoped stops (6.2, 6.10), and the three checks of P0.5. No code is written yet.
- Issue: caisarl76/dimos #48. This is "phase 2" of the multi-robot design
  (`2026-12-08-g1-multi-robot-upstream-design.md`, section 7).
- Branch / worktree: `jihun/feat/g1-fleet-motion` at `/home/jihun/work/dimos-g1-fleet-motion`,
  from `19f8cef14e` (`jihun/feat/g1-multi-upstream`). Fork main `e2880e23de` (motion player,
  PR #49 and #50) is merged in step P0.
- Robots: 222 (`pc2_222`, Wi-Fi, Dex3 hands) and 224 (`pc2_1`). 223 is in repair.

Words used here:

- **Executor**: the part of the motion player that runs on a robot's PC2 and sends poses.
- **Tick**: one 50 Hz step of the Executor's transmit loop (20 ms).
- **Sync run**: one motion that two or more robots start at the same time.
- **Lag**: how far a robot's motion is behind the schedule of its sync run.
- **Stock deploy**: the SONIC v1.1 controller process that the dance kit talks to.

## 1. Intent

Today one robot dances, and everything runs on that robot's PC2. We want one `dimos run` on the
workstation to command the dances of two or more G1 robots.

First scene (user, 2026-12-14):

> Two or more G1 robots dance the same whole-body motion to one piece of music. The music comes
> from one named robot. If one robot stops, all stop.

Why: it is the second success scene of the multi-robot work, and the design must let us add
robots later without a new design.

## 2. Goals, non-goals, anti-goals

Goals:

- G1. A dance skill called on the workstation makes the Executor on that robot's PC2 play it. The
  result of the run comes back to the workstation.
- G2. One robot can be commanded alone. All robots can get the same command.
- G3. A sync run: same motion, shared start time, music from one robot.
- G4. Each PC2 stops by itself under its safety conditions, with no help from the workstation.
- G5. A stop path on each PC2 that works when the workstation is gone.
- G6. Motion and music files stay on each PC2. Each PC2 reports what it has, with checksums.
- G7. One fleet page on the workstation. The page and MCP use the same backend logic.
- G8. The single-robot path (`unitree-g1-sonic-dance`, its page, its key console) keeps working
  with no change in behavior.

Non-goals (this design):

- Automatic handoff of port 5556 between navigation, greeter and dance. Only "no two owners at
  once" is in scope (section 6.9). The automatic handoff stays an open item of issue #48.
- An LLM agent blueprint for the fleet dance. MCP tools and the page are enough for the scene.
- Our own clock synchronization. chrony does it; we only check it.
- Catch-up of a late robot during a motion (section 6.6).
- Pause and resume inside a sync run.
- Authentication for `dimos host` (accepted for the company LAN, as in phase 1).
- A collision checker for Dex3 hands. It is a manual check before hardware (section 8).

Anti-goals (failure even if the scene works):

- A1. Any change to 224's 12/23 event setup (`~/dance/kit`, `~/jihun/dimos-dance`,
  `~/jihun/dance-kit`, the event deploy). Fleet work on 224 runs only in its own folder and
  container, and only with the user's go-ahead.
- A2. A regression in the single-robot dance or in the navigation fleet (S4 results).
- A3. A robot that keeps dancing to the end after the workstation is lost.
- A4. Fleet logic that lives only in the page's JavaScript.
- A5. A skill, a page button or an agent that can engage or disengage SONIC control.

## 3. Constraints

- Network: company LAN 192.168.0.x, no VPN, `dimos host` without authentication. 222 is on Wi-Fi.
- One code revision on every Host (`dimos host` rule). The PC2 Host runs in a container
  (`host_start.sh`, single run per Host life), as in phase 1.
- The Executor talks to the stock deploy; navigation talks to the guarded controller. Both use
  `127.0.0.1:5556`. Only one of them can run on a robot at a time.
- The workstation has no simulator of the stock deploy. Software checks use the fake deploy
  (`demo_sonic_fake_deploy.py`) and stand-in Hosts.
- The operator starts the stock deploy and engages control at each robot. The user runs every PC2
  command. No hardware access is used for this design; hardware facts are in the preflight list
  (section 8).
- Commits: none without the user's word (the phase 1 exception for local commits is not assumed
  here).

## 4. Current state (facts, checked in source)

Motion player (fork main `e2880e23de`):

- `SonicMotionPlayer` (`sonic_motion_player.py`, 1441 lines) is one module in its own worker. It
  holds the ZMQ link (PUB bind `tcp://*:5556`, SUB `tcp://localhost:5557`), a 50 Hz transmit
  thread, a receive thread and one supervisor thread per run.
- RPCs: `engage`, `disengage`, `list_motions`, `list_music`, `get_music_volume`,
  `set_music_volume`. Skills: `play_motion` (background, result as a tool update),
  `stop_motion`, `freeze_motion`, `pause_motion`.
- Stops made on PC2 today: feedback older than 0.5 s, the deploy leaving pose mode, pose sends
  failing for 0.5 s, and the safe ending in `stop()` (worker shutdown, 9 s budget).
- The ordinary stop is the kit's sequence: wait for a level-feet stretch (0 s for `bad_hit`, up
  to 1.84 s for `catch_long`), ramp 0.3 s, return 2 s, settle 1 s, planner commands. This
  sequence has the hardware records on 224. The emergency return (no slowdown) has none.
- The cursor advances one step per tick. After a stall the loop drops the missed ticks
  (`_transmit`): the motion is late from then on and never catches up. This is on purpose.
- Music: the supervisor starts `dance_music` (a subprocess) when the state becomes `play`.
- `SonicDancePage` gets the lists by RPC but sends Play through the MCP URL from the browser.
- `sonic_dance_keys.py` (the key console) posts to `http://127.0.0.1:<port>/mcp` on PC2.
- Fork lint fails on main (`urllib3` import in `sonic_dance_keys.py`, DEP003).

Multi-robot branch (`19f8cef14e`):

- `sonic_navigation_fleet.py`: per robot, `.namespace("g1_<id>", share_tf=False)`; the PC2 half
  `.hosted(host="g1-<id>")`; skills local. Robots come from `ROBOT_IPS` and `hosts.json`.
- `McpServer` names a namespaced skill `g1_<id>__<function>`. A skill module must run on the
  McpServer's Host; the fleet validator checks it.
- `dimos/hosted/heartbeat.py`: the root publishes a heartbeat at 10 Hz. `RootHeartbeatGate`
  (expiry 1.0 s on the local monotonic clock, sim-only drop flag) is generic and reusable.
- S4 (two robots in simulation): cases (0) and (a)-(d) pass 5/5. (e), the LLM check, is open
  because of an API error. It does not block this work.
- `jihun/feat/g1-multi-walk-harness` (`4a9c704e02`) adds 7 commits on top: walk harness, fleet
  walk agent, navigation telemetry. None is needed here. They are not taken.
- A trial merge of fork main into `19f8cef14e` overlaps in 4 files: `.gitattributes`,
  `pyproject.toml`, `all_blueprints.py`, `unitree_g1_sonic_navigation_agent.py`.
- `ClockSyncConfigurator` checks against `pool.ntp.org` with a 200 ms limit. It is too coarse
  for this work.

## 5. Approaches

Chosen by the user (2026-12-14, through the review rounds):

- **Way 1, `dimos host`** over way 2 (independent PC2 stacks plus a workstation aggregator).
  Reason: it is the direction chosen on 2026-12-08, and it reuses namespaces, qualified MCP
  names, the heartbeat and the test harness. Way 2 would be a second multi-robot path.
- **A1, per-robot skills** over A2 (one skill container with a `robot` argument). Reason: the
  same pattern as the navigation fleet, already checked in S4.
- **B1, scheduled start** over B2 ("start now" sent to all). Reason: B1 takes the network delay
  out of the start time. B2 keeps the delay difference in the result (222 is on Wi-Fi).

Not built now: a separate coordinator module per sync run. One fleet module holds the fleet
logic. It is split later if it grows.

## 6. Design

### 6.1 Modules

```
Workstation (root `dimos run`, workstation Host)
├── McpServer                      one, shared
├── SonicMotionFleet               fleet logic: play_all, stop_all, status, sync runs
├── SonicFleetDancePage            thin HTTP page; calls SonicMotionFleet only
├── g1_222 / SonicMotionSkills     skills of robot 222
└── g1_224 / SonicMotionSkills     skills of robot 224
        │  RPC, heartbeat (zenoh)
PC2 222 (Host g1-222)              PC2 224 (Host g1-224)
└── g1_222 / SonicMotionExecutor   └── g1_224 / SonicMotionExecutor
      ZMQ 5556/5557, 50 Hz loop          (same)
      music helper, local control
      motion + music files
```

- `SonicMotionExecutor` (PC2): everything the player does today, as RPCs only. No skill.
- `SonicMotionSkills` (workstation, in the robot's namespace): thin skills. Its `_executor`
  Spec resolves inside the namespace to that robot's Executor, across Hosts.
- `SonicMotionFleet` (workstation, no namespace): two separate responsibilities in code.
  - Per-robot control: call one robot's Executor, read its status.
  - Fleet coordination: readiness, the shared start time, partial failure, stop propagation,
    lag watch.
- `SonicFleetDancePage` (workstation): serves the page and a JSON API. It holds no fleet logic.

Single-robot path: `SonicMotionPlayer` stays, with the same class name, skills, texts and
config. It becomes the Executor plus the skill layer in one module (the builder chooses
subclassing or composition). `unitree-g1-sonic-dance`, `SonicDancePage` and the key console are
not changed. Pass condition in P1: the existing test files pass without an edit.

How `SonicMotionFleet` reaches N Executors from outside their namespaces (checked in step
P0.5 on 2026-12-14, `test_fleet_rpc_reach.py`, two stand-in Hosts):

- The way: the fleet module declares a fixed number of optional Spec slots (`_executor_0` to
  `_executor_7`, type `MotionExecutorSpec | None`). The fleet blueprint remaps slot `i` to the
  instance name of robot `i`'s Executor (`g1_<id>/sonicmotionexecutor`) with `.remappings()`,
  and the module's `robot_ids` config gives the slot order. The coordinator injects one
  cross-Host proxy per slot and owns its lifetime. A class per robot count would not work: a
  fragment imports the module class by its path. An unused slot stays `None`.
- Limit: at most 8 robots per fleet module (the slot count; one line to raise).
- Calls go through `proxy.rpc.call_sync(f"{proxy.remote_name}/<method>", (args, kwargs),
  rpc_timeout=...)`, with the returned unsubscribe called at once. The proxy's own call keeps
  one callback entry per call and has no per-call timeout, so it is not used for the poll.
- Measured: each slot reaches its own instance and never the other. While one instance's
  handler sleeps 2 s, a call to the other returns in under 0.3 s (about 1 ms). With one Host's
  fragment stopped, the other still answers and the call to the stopped one fails with
  `TimeoutError` at its timeout. A run stops cleanly and its fragment processes end.
- Measured timeout behavior: a call with a 0.3 s timeout returns after 0.30 s. A second call to
  the same instance while its first handler is still busy returns in about 1 ms, so a stop is
  not held up by a slow status call. The late answer of an abandoned call does not reach a
  later call. So the first values of 6.7 (call timeout 0.3 s, `link_lost_s` 0.8 s, lease 1.0 s)
  stand as written; loopback only, the LAN and Wi-Fi values come from hardware.

### 6.2 Executor interface

Remote RPCs of the Executor that keep today's meaning: `list_motions`, `list_music`,
`get_music_volume`, `set_music_volume`.

`engage` and `disengage` are **not** RPCs of the Executor. An `@rpc` method can be called from
any Host of the run, also when it is no MCP tool, so they are plain methods that only the local
endpoint calls (section 6.8). The single-robot `SonicMotionPlayer` keeps its `engage` and
`disengage` RPCs as today (its launcher and runbook use them); that module is not part of the
fleet blueprint, and the fleet validator refuses it there.

New or changed RPCs (names are the builder's call; the meaning is fixed):

| RPC | Meaning |
|---|---|
| `play(name, music)` | Today's `play_motion` admission and start, without the tool stream. Returns a text and a `play_id` at once. |
| `stop_motion()`, `pause_motion()`, `freeze_motion()` | As today. They act on whatever runs now. Only a direct request of a person uses them (a page or MCP stop, the local keys), and each request is sent once. |
| `stop_run(run_id)` | The ordinary stop, but only if `run_id` is the id of the run that is active now (a sync `run_id` or a `play_id`). Any other id is answered "not current" and changes nothing. Every automatic stop and every retry uses this, so a late stop of an old run cannot stop a new one. |
| `get_motion_status()` | One dict, section 6.3. A plain read: it renews nothing. |
| `sync_keepalive(run_id)` | Renews the fleet contact lease of that sync run and returns the status dict. For any other `run_id`, or after the member is released or detached (6.7, 6.10), it renews nothing and says so. |
| `list_motion_files()` | Per motion: name, frames, duration, SHA-256 of the `.npz`, SHA-256 of the music file or none. For display only; these hashes may come from a cache keyed by file size and mtime. The hashes that gate a sync run come from `sync_prepare` (6.11). |
| `clock_probe()` | `{wall_s, mono_s}`, both read as the first action of the handler (6.6). |
| `sync_prepare(run_id, name, music, start_wall_s)` | Section 6.5. |
| `sync_commit(run_id)` | Section 6.5. |
| `sync_cancel(run_id)` | Section 6.5. |

### 6.3 Status and results

`get_motion_status()` returns, from the Executor's own state:

- `state`: `idle`, `prepared`, `committed`, `hold`, `play`, `pausing`, `paused`, `stopping`,
  `returning`, `settle`, `handback`, `ended`.
- `run_id` (a sync run) or a local play id, `name`, `music`, `motion_time_s`.
- `engaged`, `approved` and the reason when a new engage is needed, `feedback_fresh`,
  `planner_active`, `heartbeat_fresh`, `heartbeat_max_gap_s`, `heartbeat_expiries`.
- `lag_s`, `lag_max_s` (the largest lag since the run's first play tick; no call resets it, so
  one reader cannot hide a value from another), `max_tick_gap_s`, and
  `sampled_wall_s`, the PC2 wall time of this sample (section 6.6).
- `leaving`: empty while a run goes on as planned. It is set when the executor applies a stop,
  freeze or pause that the motion accepted (at the next 50 Hz tick after the request), or when
  a fault is seen, with the reason. A refused request ("already ending" during the motion's own
  ending, "not playing yet" for a pause in the hold) never sets it. It is set before the ending
  starts, not when it finishes (section 6.10). The first reason stays.
- End reason priority (C2 review): a fault seen in the run (deploy left pose mode, feedback
  lost, send failure, error) names the end first; otherwise the first applied stop's reason; a
  later stop, a retry or a later fault does not replace it; with no stop, `completed`.
- `fleet_contact_fresh` (section 6.7).
- The last result: text, and `end_reason`, one of `completed`, `stopped_by_request`,
  `stopped_local`, `heartbeat_expired`, `fleet_lost`, `sync_cancelled`, `feedback_lost`,
  `left_pose_mode`,
  `send_failed`, `error`, `shutdown`. Also `confirmed` (planner return seen or not).

The workstation maps this to what the page shows: command accepted, getting ready, playing,
completed, stopped by a person, stopped by an error, link lost. "Link lost" is the
workstation's own view: the status call failed or timed out.

`SonicMotionSkills.play_motion` keeps the background pattern: it calls `play`, returns at
once, then follows the status and sends the final result as a tool update. "Accepted" and
"played to the end" are therefore two separate reports.

`SonicMotionFleet` polls each Executor's status at 5 Hz, and at 10 Hz for the members of a sync
run (my call: a poll is simpler than a new stream type, and missing answers are the "link
lost" signal: no good answer for `link_lost_s`, 0.8 s, a first value). A robot's own stops never depend on this poll;
stop propagation between robots does (section 6.10).

### 6.4 MCP tools

- Per robot: `g1_<id>__play_motion(name, music)`, `g1_<id>__stop_motion()`,
  `g1_<id>__pause_motion()`, `g1_<id>__motion_status()`.
- Fleet (from `SonicMotionFleet`): `play_motion_all(name, music_robot)`, `stop_motion_all()`,
  `fleet_motion_status()`.
- `freeze_motion` is not exposed in the fleet (it is off for the event too). `engage` and
  `disengage` are never tools.
- `play_motion_all` always makes a sync run. There is no "all, but not synchronized" mode: one
  path is easier to check. A caller that wants unsynchronized plays calls each robot's tool.

### 6.5 Sync run: prepare, commit, cancel

Every sync run has a `run_id` (UUID) made by `SonicMotionFleet`.

Flow:

1. **Checks on the workstation.** Every robot's status is fresh; each is engaged, approved, in
   the planner, with fresh feedback and heartbeat, and idle. The clock probe passes (section
   6.6). Any failure: nothing is sent, the reply names the robot and the reason.
2. **Prepare.** The fleet picks `T = now + lead` (config, default 6.0 s) and calls
   `sync_prepare(run_id, name, music, T)` on every robot at once. The Executor runs today's
   admission, loads the motion and reserves itself. It refuses when `T - hold_s` is less than
   1.0 s away or `T` is more than 30 s away. Nothing is sent to the robot. Its answer carries
   the play conditions of this run, read from what it really loaded:
   - SHA-256 of the motion bytes and of the music bytes (6.11);
   - frames, duration, `speed`, and `hold_s`, `ramp_s`, `return_s`, `settle_s`, `look`;
   - the code revision the Executor runs.
3. **Commit.** Only when every prepare answered OK **and every item of the play conditions is
   equal on all members**, the fleet calls `sync_commit(run_id)` on every robot. Otherwise it
   cancels all and the reply names the robot and the item that differs. The same files with a
   different `speed` are not the same show.
4. **Start.** A committed Executor begins the start-pose hold at `T - hold_s` and sends its
   first play tick at `T` (section 6.6). The music robot starts its music as today, when its
   state becomes `play`.

Rules in the Executor:

- **Fail-safe default.** A prepared Executor that has no commit at `T - hold_s` cancels itself.
  So a robot starts only after a positive "everyone is ready".
- **Idempotent.** The same `sync_prepare` or `sync_commit` again gives the same answer and
  changes nothing. `sync_cancel` of an unknown or ended run answers OK.
- **One run.** A prepare with a new `run_id` is refused while another run is prepared, committed
  or active.
- **Stale commands.** The Executor remembers the last 16 ended or cancelled `run_id`s and
  refuses them. A prepare whose `T` is in the past is refused.
- **Cancel.** `prepared` or `committed` before the hold: the reservation is dropped, the robot
  did not move. In `hold`: back to the planner. In `play`: the ordinary stop.
- **Link loss after commit.** A heartbeat expiry or a fleet contact expiry before the hold
  cancels the run. Later it is section 6.7.

Rules in the fleet:

- Any prepare that fails or does not answer in time (default 1.5 s): `sync_cancel` to all.
- Any commit that fails or does not answer: `sync_cancel` to all, repeated until every robot
  answers or `T` passes. Commits are due well before `T - hold_s`, so in the normal case no
  robot has moved.
- A retry of a failed call uses the same `run_id`. A new attempt by the operator gets a new one.

What cannot be guaranteed: after the commit step, a robot whose cancel never arrives but whose
heartbeat still arrives will start alone. (This is the two-generals limit; no protocol removes
it.) Recovery: the fleet sees a member in `hold` or `play` for a cancelled run and sends it
`stop_motion` until it ends; the page shows an alarm. If the link is lost completely, the
heartbeat rule stops that robot.

**Start guarantee (C3.1).** A member begins its hold only after a keepalive that followed its own commit, and the fleet sends keepalives only after every member's commit succeeded. So no member moves unless the fleet saw every commit succeed. What the protocol cannot rule out: the fleet confirmed, then its cancel was lost less than the lease time (1.0 s) before the hold time; that member begins its hold and stops by the lease within 1.0 s of its last keepalive. Values seen in the default loopback setup are observations, not this guarantee.

### 6.6 Time: start alignment, clock check, lag

Start alignment (Executor): at commit, `T` (wall clock) becomes a local monotonic time once.
The transmit loop moves its tick phase one time, before the hold, so that a tick falls exactly
on `T`. The move keeps every gap between two sends inside 18-40 ms. From then on the hold and
the motion use the tick counter as today.

Clock check (fleet, at step 1 of every sync run), with `clock_probe()`:

- Per probe the workstation reads its wall clock `t0` just before the call and `t1` just after
  the answer. The PC2 reads `wall_s` as the first action of its handler.
- `offset_i = wall_s - (t0 + t1) / 2`, with uncertainty `u_i = (t1 - t0) / 2`. Five probes per
  robot; the one with the smallest `u_i` is used.
- The limit is on pairs of robots, because the show depends on the robots' clocks against each
  other, not against the workstation: for every pair, `|offset_i - offset_j| + u_i + u_j` must
  be at most `max_pair_clock_error_s` (default 0.010 s). The reply shows the numbers.
- 0.010 s is a first experimental value. It uses half of the 20 ms target alone, so the target
  has little room; the first measurements decide the real value. On Wi-Fi `u_i` itself may be
  several ms and can refuse runs.
- This is a check only; chrony does the synchronization (workstation as the time server,
  section 8).

What is still in the error after B1, and how each part is measured:

| Measure | Meaning | How it is measured | Where |
|---|---|---|---|
| Clock offset | Clock difference between PC2s | The clock check above; `chronyc tracking` in the preflight | Every run |
| Start dispatch skew | Difference between robots of the first play send | Each Executor logs the wall and monotonic time of that send, and the error against `T` | Every run. In simulation the fake deploys' receive times are on one clock, so this is exact |
| Applied start skew | Difference of when the robots really start | Per robot: best time shift between commanded joints and the measured `body_q` in the deploy feedback, over the first seconds. Check with one video of both robots (240 fps where possible) | Hardware |
| Playback lag and drift | Lag of each robot against its schedule; drift = largest lag minus smallest lag | Executor, every play window sent: `lag_s = (now - T) - n / 50`, with `n` the play windows sent since `T` (the cursor, its speed ramp included, is a pure function of `n`; `motion_time / speed` would count the start ramp as lag). The status gives `lag_s`, `lag_max_s` and `sampled_wall_s`. The fleet computes drift from the samples of one 10 Hz poll round | Every run |
| Audio-motion offset | Time between the music and the motion | Video with sound of the music robot; tuned with a new config value `music_trim_s` (default 0) | Hardware |

Uncertainty of these measures:

- Lag changes only in steps (at a stall), so a 10 Hz sample loses little; `lag_max_s` makes sure
  no step is missed between two polls. The lag is on each PC2's own clock; the drift between
  robots also holds the clock error of the pair.
- Start dispatch skew on hardware compares two clocks, so it holds the pair's clock error.
- Applied start skew by feedback: its resolution is about one feedback period (the rate of
  `g1_debug` is in the preflight list) plus the pair's clock error. By video: one frame (4.2 ms
  at 240 fps).
- A hardware result is **judged** only when its uncertainty is at most 10 ms and, where both
  methods exist, they agree within 20 ms. Otherwise it is reported as "not judged", not as a
  pass or a fail.
- Simulation has one clock, no controller and no speaker. It proves the protocol and the
  dispatch time only. It says nothing about the applied start or the audio.

Pass limits:

- **The 20 ms target and the 50 ms limit apply to the applied start skew on hardware.** Whether
  20 ms is reachable is found by the measurement; it is a target, not a promise.
- Simulation: start dispatch skew at most 10 ms over 10 sync starts.
- Each Executor: first play send within 2 ms of its own `T`.

Lag policy (the tick rule stays: a late robot never catches up):

| Condition (defaults, config) | Action |
|---|---|
| Drift above 20 ms | The page marks the run "drift"; a log line |
| Drift above 50 ms for 1 s | The page marks the run "out of sync" with an operator alarm; the show goes on |
| One robot's lag above 0.2 s | The fleet stops the whole sync run (ordinary stop on every robot) |

The 0.2 s rule uses `lag_max_s`, reported by the Executor, so it does not depend on the poll
phase.

Reason for "the show goes on" at 50 ms: a late robot is not unsafe, and the ordinary stop is
always one click away. The 0.2 s value is the player's own "transmit thread is stuck" bound.
All three values are tuned after the first measurements; `drift_action` can be set to `stop`.

### 6.7 Root heartbeat in the Executor

`SonicMotionExecutor` gets `require_root_heartbeat` (default off; the fleet blueprint sets it
and the fleet validator refuses a hosted Executor without it) and uses `RootHeartbeatGate`
with the 1.0 s expiry of phase 1. The value is not relaxed for Wi-Fi.

| Executor state at expiry | Action |
|---|---|
| No heartbeat seen yet | `play` and `sync_prepare` are refused (fail closed) |
| `prepared`, `committed` | The run is cancelled; nothing moved |
| `hold` | Back to the planner (as a stop in `hold` today) |
| `play`, `pausing`, `paused` | The ordinary stop: level-feet wait, ramp, return, settle, planner |
| `stopping` and later | Nothing; it is already ending |

Reasons:

- The robot never dances on to the end with no workstation (anti-goal A3).
- The ordinary stop is the only ending with hardware records. The emergency return has none, so
  it is not used for a lost link.
- Cost: after the expiry the robot goes on moving. With ticks running normally the expected
  time to the first planner request is up to about 5.1 s (`catch_long`), so about 6.1 s from
  root loss. This is an expected time, not an upper bound: late ticks make it longer, because
  the ordinary stop is never cut short.
- The user accepted the 5.1 s for an operator's `stop_motion` (2026-12-10). That is **not** an
  approval for the lost-link case. Approving this document approves the software design.
  Running the lost-link stop on a robot needs its own go-ahead, after P3 reports the observed
  times (stop entered, planner request, verdict) in simulation.
- If the planner return is not confirmed, the result says so, `confirmed` is false, and a new
  play needs a new engage at the robot (today's rule).

No resume: a heartbeat that returns starts nothing. A new play needs a new command, and it is
refused while the heartbeat is not fresh. The end reason is `heartbeat_expired`.

Measurement before any tuning: the Executor counts heartbeat gaps (`heartbeat_max_gap_s`,
`heartbeat_expiries`). The 222 hardware step reports them for Wi-Fi.

The PC2 stops of today (feedback loss, deploy left pose mode, send failure, safe ending in
`stop()`) stay as they are. They need no workstation.

What the root heartbeat does not see. The root publishes it from its own thread, so it only
says "the root process is alive and reachable":

| Failure | Root heartbeat at the PC2 | Who acts |
|---|---|---|
| Workstation power off, root process dead | Stops | Executor, heartbeat rule |
| Network lost between workstation and PC2 | Stops | Executor, heartbeat rule |
| `SonicMotionFleet` worker dead or stuck | Goes on | Executor, fleet contact rule (below) |
| The fleet's status poll fails for one robot | Goes on | That robot: fleet contact rule. The fleet: "link lost" after 3 failed polls, stop to the other members (6.10) |
| One RPC path fails (a stop or cancel does not arrive) | Goes on | The fleet repeats the stop; if polls fail too, the fleet contact rule |
| The page or McpServer is dead, the fleet module is alive | Goes on | No automatic stop. The operator uses the other one, the local keys, or `dimos stop` at the root |

Fleet contact rule (sync runs only). For a sync member the fleet's 10 Hz poll is
`sync_keepalive(run_id)`, not the plain status read. From `committed` to the end of the run,
the Executor treats the absence of a keepalive for `fleet_contact_expiry_s` (default 1.0 s, a
first value, not an operating value) exactly as a heartbeat expiry, with end reason
`fleet_lost`. An independent play has no such rule: it needs no coordination, and the root
heartbeat covers the loss of the workstation.

The lease means "the fleet wants this member to go on", not "a request arrived":

- The fleet sends a keepalive to a member only while it wants that member to keep playing. Once
  it has decided that a member must stop (propagation, a lost link in its own view, a stop
  request for the run), it sends that member no more keepalives. It still reads the plain
  status and still sends `stop_run`.
- One-way fault (requests arrive, answers are lost): the fleet gets no good answer for
  `link_lost_s`, marks the link lost and stops the keepalives. The PC2 then gets no renewal and stops itself after
  the expiry, although its receive side works.
- Only the stop call fails, polls work: the fleet has already stopped the keepalives for that
  member, so the member stops by the lease after the expiry. The withheld lease is the second
  stop channel.
- Timing (first values; step P0.5 measures the real RPC timeout behavior and they are corrected
  from it): one keepalive is in flight per robot at a time, with a 0.3 s call timeout. The
  fleet calls a link lost when the last good answer is older than `link_lost_s` = 0.8 s; a
  timer decides this, not the return of a call, because three timeouts in a row would already
  take 0.9 s. Two timeouts in a row (0.6 s) are survived by both sides.
- Five times are kept apart in every fault test and report: the fault, its detection by the
  fleet, the lease expiry on the PC2, the stop entered, the run ended. Expected from the
  fault: detection up to 0.9 s; a member that gets no requests enters its stop up to 1.2 s; a
  member with a one-way fault up to 2.0 s (0.8 s detection + 1.0 s lease + margin); the other
  members' stop applied up to 1.2 s. The run's end comes later by the motion's own ending
  time and has no limit here.

### 6.8 Local control on PC2

In the fleet run the PC2 has no McpServer, so the key console loses its target. My call:

- The Executor itself opens a small HTTP endpoint on `127.0.0.1` only (`local_control_port`,
  default off; the fleet blueprint turns it on). It serves `stop`, `pause`, `engage`,
  `disengage` and `status` by direct method calls inside the Executor process. No RPC, no
  zenoh, no workstation is in this path.
- The key console gets an option to talk to this endpoint. Keys and texts stay the same.
- `/freeze` (C2): the endpoint also serves `freeze_motion` for the key console's `f` and SPACE,
  which stay off unless the console is started with `--enable-freeze` (unchanged from the
  single-robot console). Freeze is not an MCP tool and not on the fleet page in the fleet
  (section 6.4). Serving it locally approves no hardware use: freeze has no hardware record,
  and its use on a robot needs its own go-ahead, as today.
- `engage` and `disengage` exist only here: a person at the robot's terminal (or an operator's
  ssh session to that PC2) gives them. The workstation page, the skills and the fleet module
  cannot (anti-goal A5; user decision of 2026-12-10). This answers the issue's open choice
  "from the workstation per robot, or on each PC2" with "on each PC2".
- A local stop ends the run with `stopped_local`. In a sync run it stops the other robots too
  (section 6.10).
- Trust statement: this design trusts every local process and every logged-in user of the PC2.
  That is accepted for development and for the isolated checks. Before real operation the
  access to each PC2 is reviewed (who can log in, which containers share the host network),
  and any change that makes the endpoint reachable from outside the PC2 brings this section
  back for review.
- What the loopback bind gives and does not give: the PC2 Host container uses host networking,
  so the endpoint is reachable from every process on that PC2 and from every ssh session to
  it, and from no other machine. It keeps the workstation's page, MCP and RPC out. It does not
  prove that a person made the call; who may log in to the PC2 is the control. No token is
  added (my call).
- Checked in P3: the Executor has no `engage` or `disengage` RPC (a call by name from the
  workstation fails), no MCP tool and no page route has them, and the endpoint does not answer
  on the LAN address.

### 6.9 Port 5556: no two owners

- The Executor's bind of port 5556 failing makes the module's start fail with a clear error; it
  never sends without the bind.
- The PC2 Host start script refuses to start when port 5556 is held or when another dimOS
  stack, graph container or Host container runs (the phase 1 rule, section 6.7 there), and the
  Host takes one run per life.
- The fleet dance blueprint and the fleet navigation blueprint are separate. A robot is in one
  of them at a time.
- Automatic handoff (navigation, then dance, then navigation; greeter) is not designed here. It
  stays open in issue #48.

### 6.10 Stop propagation

Independent play: a stop or a failure of one robot changes nothing on the others.

Sync run. Propagation starts when a member is seen to **leave the plan**, not when it has
ended (an ending can take 5 s or more). A member has left the plan when any of these is true:

- its status has `leaving` set (a stop, pause or freeze request was recorded, or an error, a
  feedback loss, a heartbeat or fleet-contact expiry was seen);
- its state is not the one the run expects at that time (for example `pausing`, `paused`,
  `stopping`, or `ended` with a reason other than `completed`);
- its link is lost (no good answer for `link_lost_s`, 0.8 s; section 6.7).

What the fleet then does, by the state of each other member:

| Other member's state | Action |
|---|---|
| `prepared`, `committed` | `sync_cancel`; the robot did not move |
| `hold` | `sync_cancel`; back to the planner |
| `play` | `stop_run(run_id)` (ordinary stop, scoped to this run) |
| `pausing`, `paused`, `stopping` or later | Nothing; a person or a rule already acts on it |

- A stop that starts on the workstation (the page or MCP, for one member or for all) is sent to
  every member at once. It does not wait for a poll.
- Pause: there is no pause in a sync run from the workstation (`g1_<id>__pause_motion` is
  refused for a sync member). A pause from the local keys still works, because it is a safety
  action of the person at the robot. It makes that member leave the plan: the others get the
  ordinary stop. The paused robot stays paused for the local operator; the page shows "paused
  at the robot".
- A member that cannot be reached keeps getting `stop_run(run_id)` until it answers or its run
  is seen ended. It also stops by itself (6.7). Automatic stops and their retries are always
  `stop_run` with the run's id, never the unscoped `stop_motion`.

A locally paused member (detached). Only one thing detaches a member from its sync run: a
pause from the local endpoint that the Executor accepted while the member was in `hold` or
`play`. The Executor then marks the run detached and shows it in the status, and the fleet
contact rule no longer applies to it (the person at the robot has it). A local stop does not
detach: the run just ends, with `stopped_local`. A status read, `engage`, `disengage` and any
refused request change no run state.

| Then this happens | Result |
|---|---|
| Nothing | The robot stays paused, as in the single-robot player today. No timeout. The page shows "paused at the robot" |
| Stop from the page or MCP for that robot, or Stop all | It is an explicit request of a person: `stop_motion` is sent and the paused robot returns to the start pose at once (today's stop from `paused`). An explicit stop always wins over a local pause |
| Root heartbeat expires | The 6.7 rule applies as for any `paused` robot: ordinary stop from the pause |
| Fleet contact is lost | Nothing; the lease rule does not apply to a detached member |
| A second pause from the local keys | It holds the pose (today's `pause_motion` has no resume); still detached |

- The sync run is over when every member has ended or is detached; the fleet then reports each
  member's result and state.
- A detached robot is not idle. It can get no new play, and `play_motion_all` is refused while
  any robot is not idle; the reply names the robot and its state. The other robots can still
  be played one by one.

Two times are measured apart (P4, P7):

- **Propagation delay**: from the moment the first member records its request or fault to the
  moment each other member has applied the stop (its transmit thread took it). With the 10 Hz
  poll the expected value is below 0.3 s; the pass limit in simulation is 0.5 s. For a lost
  link the detection comes first (6.7): the limit is 1.2 s from the fault.
- **Ending time**: from the applied stop to the planner request, per robot. It is the motion's
  own stop time (6.7), not a propagation matter.

`stop_motion_all` sends `stop_motion` to every robot at once and reports per robot.
Workstation lost: every robot ends by its own rules (6.7). No robot needs another robot.

### 6.11 Files and checksums

- Files stay under each PC2's `kit_dir`. Nothing is copied by dimOS.
- A sync run needs the same motion **and** the same music file on every member, with or without
  music in this run, and whichever robot plays it (issue #48: "same motion and music files on
  every PC2, checked by checksum before a run"). A motion with no music file on any member is
  equal ("none" on all) and can run without music.
- The gate uses the bytes that are played, not a cached value:
  - Motion: at `sync_prepare` the Executor reads the `.npz` once, hashes those bytes and loads
    the motion from the same bytes.
  - Music: at `sync_prepare` the Executor reads the `.wav` once, hashes those bytes and writes
    the same bytes to a private file of its own. The music helper plays that copy, so a file
    replaced under `kit_dir` after the prepare, even with the same size and mtime, is not what
    is played. What is not covered: the helper program itself and the speaker path are not
    hashed.
- `list_motion_files()` gives the per-robot list for the page, which marks a motion "same on
  all robots" or "differs". These display hashes may be cached; they gate nothing.

### 6.12 Fleet page

`SonicFleetDancePage` binds an explicit LAN or loopback address, never all interfaces.

```
G1 fleet dance                               [ Stop all ]
---------------------------------------------------------
Robot 222   playing bad_hit  12.4 s   lag 3 ms   link ok
Robot 224   playing bad_hit  12.4 s   lag 1 ms   link ok   music
Sync run: drift 2 ms
---------------------------------------------------------
Motion        222   224   same   Play 222  Play 224  Play all (music: 224 v)
bad_hit       yes   yes   yes    [ ]       [ ]       [ ]
catch_long    yes   yes   no     [ ]       [ ]       (blocked: music differs)
wave_x3       no    yes   -      -         [ ]       -
---------------------------------------------------------
Robot 222: [ Stop ]     Robot 224: [ Stop ]
```

- JSON API: fleet status, play (one robot or all, with the music robot), stop (one or all).
  Each call goes to one `SonicMotionFleet` method; the MCP tools call the same methods.
- No engage, disengage or pause on the page.

### 6.13 Blueprint

- `unitree-g1-sonic-dance-fleet` (name is the builder's call): per robot from `ROBOT_IPS` and
  `hosts.json`, `SonicMotionExecutor` namespaced `g1_<id>` and hosted on `g1-<id>`, and
  `SonicMotionSkills` namespaced and local; plus one `McpServer`, `SonicMotionFleet` and
  `SonicFleetDancePage`. Registered in `all_blueprints.py`.
- `hosts.json` entries may set `kit_dir`, the ports and the music interface per robot.
- A fleet validator, as in phase 1: no skill module on a PC2 Host; every hosted Executor has
  `require_root_heartbeat`; the sim-only heartbeat drop flag is refused outside simulation.

## 7. Steps and pass conditions

A step starts only after the one before it passed. Simulation steps run in one network
namespace with `lo` only, with stand-in Hosts and one fake deploy per robot on its own ports
(never on the workstation's host network).

| Step | Work | Pass condition |
|---|---|---|
| P0 | Base: merge fork main `e2880e23de` into `19f8cef14e` on this branch. Regenerate `all_blueprints.py`. | Motion player tests, G1 SONIC tests and navigation fleet tests pass. The fast suite has no failing id that is not in the two baselines. |
| P0.5 | Small graph (6.1): one workstation module, two modules of one type in namespaces `g1_a` and `g1_b`, each on its own stand-in Host. | (1) Identity: the workstation module calls each instance by its robot and gets that instance's answer, never the other's. (2) Isolation: while one instance answers slowly (a 2 s sleep in its handler), calls to the other still return within 0.3 s; with one stand-in Host stopped, calls to the other still answer and the call to the stopped one fails within a set time. (3) Lifecycle: the way works in a real hosted run (fragments on stand-in Hosts), from build to stop, with no leaked client. The way found is written into this document before P1; if one of the three fails, the module boundaries are reviewed before P1. |
| P1 | Split the Executor from the skill layer (6.1, 6.2, 6.3). | The existing motion player, key console and golden replay test files pass with no edit. `unitree-g1-sonic-dance` lists the same tool names as before. New unit tests: status states and every `end_reason`. |
| P2 | One robot, hosted: `SonicMotionSkills` local, Executor on a stand-in Host, fake deploy. The fleet module reaches the Executor in the way found in P0.5. | `tools/list` on the workstation shows `g1_222__play_motion`. List, play to the end, stop mid-play: the fake deploy sees the same message sequence as in the single-robot loopback test, and the final result text arrives on the workstation as a tool update. The validator refuses a skill module on the stand-in Host. |
| P3 | Heartbeat (6.7), local control (6.8), port rule (6.9). | (a) Root `SIGKILL` in `play`: the stop is entered at most 1.2 s later. Apart from that: the run ends with planner commands and `heartbeat_expired`; the three observed times (stop entered, first planner request, verdict) are reported for `bad_hit` and `catch_long`. (b) Root `SIGSTOP` for 1.5 s in `play`, then `SIGCONT`: the stop is entered at most 1.2 s after `SIGSTOP`; after `SIGCONT` the ending goes on to the planner and no play starts again. (c) Operator-only: a call of `engage` by RPC name from the workstation fails; `tools/list` and the page routes have no engage or disengage; the local endpoint refuses a connection on the LAN address. (d) Workstation side killed: a local `stop` still ends a motion; with the heartbeat check off in a test, the local stop alone ends it. (e) Port 5556 already bound: the Executor start fails; no message is sent. (f) `dimos stop` at the root mid-play: the safe ending completes before the fragment's worker is killed. (g) The single-robot blueprint passes its tests with the heartbeat off. |
| P4 | Two robots: fleet module, sync protocol (6.5), propagation (6.10), checksums (6.11). | (a1) Play on 222 only: 224's fake deploy sees planner idle only. (a2) Independent plays on both; a stop of 222 leaves 224 playing to its end. (b) `play_motion_all`: both play to the end. (c) Prepare fails on one robot: neither fake deploy sees a pose-mode command. (d) Commit dropped for one robot (test switch): the same. (e) A duplicate prepare and commit change nothing; a commit for an old `run_id` is refused. (f) In a sync run one robot gets a local stop: the other's stop is applied at most 0.5 s after the first robot recorded its request (propagation delay, measured apart from the ending time); both end in the planner. (f2) The same with a local pause: the other stops, the paused robot stays paused. (f3) One member's polls are blocked (test switch): from the fault, the others' stop is applied at most 1.2 s later, the blocked member enters its stop at most 1.2 s later, and its end reason is `fleet_lost`. (f4) The fleet worker is killed in a sync run while the root lives: both members end with `fleet_lost`. (f6) One-way fault: one member's answers are dropped while its requests arrive (test switch): the fleet stops its keepalives, that member enters its stop at most 2.0 s after the first dropped answer and ends with `fleet_lost`, and the others get the stop at most 1.2 s after it. (f7) `stop_run` to one member fails while polls work (test switch): after the fleet decides to stop the run, that member still ends, by the lease. (f8) Two lost polls in a row do not end a run; a keepalive that takes longer than its 0.3 s timeout is not followed by a second one in flight. (f9) A detached (locally paused) member: the lease expiry does not move it; Stop all returns it to the start pose; `play_motion_all` is refused and names it. (f10) A `stop_run` with the id of the run before is answered "not current" while a new run plays, and the new run goes on. (f5) Heartbeat expiry of one member while `committed`: no pose-mode command reaches any fake deploy. (g) A different motion hash, a different music hash, a music file missing on one robot, and a different `speed`: each run is refused and the reply names the robot and the item. (g2) The music file is replaced after prepare with the same size and mtime: the bytes the helper gets have the hash of the prepare answer. (h) Cancel that cannot reach a committed robot (test switch): that robot starts, the fleet stops it, and the status shows the alarm. |
| P5 | Time (6.6). | Over 10 sync starts the fake deploys' first play messages differ by at most 10 ms, and each is within 2 ms of `T` in the Executor log. A 100 ms pause of one Executor: its `lag_s` and `lag_max_s` show 0.1 s within one tick, and the run is marked "out of sync" after 1 s. A 300 ms pause: the fleet stops the run, whatever the poll phase (10 repeats). A clock probe with a pair offset injected above the limit refuses the run and shows the numbers. |
| P6 | Fleet page (6.12). | Every page action gives the same result as the matching MCP tool (one test drives the JSON API, one drives MCP). The page shows each status of 6.3, the per-robot lists and the "differs" mark. |
| P7 | Hardware, after the preflight list (section 8). Order: 222 alone, 224 alone, both. | Each robot alone: list, play, stop, heartbeat stop and local stop end standing in the planner; stop latency from key press to applied is reported next to today's 13-58 ms. Both: the first scene. Reported: the five measures of 6.6, heartbeat gaps on 222's Wi-Fi, and the safe ending under `dimos stop` at the root. The applied start skew is at most 50 ms in 5 of 5 judged starts; a start whose measure is "not judged" (6.6) is repeated and listed apart. The lost-link stop on a robot is run only after its own go-ahead (6.7). |

After the design is approved, the detailed task plan is written as
`docs/superpowers/plans/2026-12-14-g1-fleet-motion-player.md`.

## 8. Hardware preflight list (the user runs these; none is done yet)

Clock:

- [ ] chrony is installed and running on the workstation and on each PC2; each PC2 uses the
  workstation as its server. `chronyc tracking` shows an offset below 5 ms on each PC2.
  (On 2026-12-03 pc2_222 was about 990 s behind.)
- [ ] 222 on Wi-Fi: the offset stays below 5 ms over 10 minutes.

Host and container on each PC2:

- [ ] The Host container can bind port 5556 and read `tcp://localhost:5557` (host networking).
- [ ] `kit_dir` is mounted into the container, read-only.
- [ ] The music helper runs inside the container: its unitree_sdk2 libraries (RPATH) and the
  192.168.123.x interface are visible.
- [ ] The image holds the run's revision; `dimos host ls` shows every Host on it.
- [ ] Port 5556 is free: no navigation graph, greeter or event stack is running.

Robot and files:

- [ ] The stock deploy's `g1_debug` message carries `body_q` (needed for the applied start
  measure), and its rate. If there is no `body_q`, the video measure is the only one.
- [ ] 222 has the dance kit (motions, music, music helper). The hashes of the motion and music
  files to play are equal on 222 and 224, and both run the same `speed`.
- [ ] 222 has Dex3 hands: each motion is checked for hand-body contact before 222 plays it.
- [ ] 224: the fleet folder and container are separate from the event setup; file hashes of the
  event folders are equal before and after. Runs on 224 need the user's go-ahead.
- [ ] Speaker volume for the music robot.

## 9. Calls made in this design (not user decisions)

- One fleet module with two separated responsibilities; no coordinator module.
- Status by a poll (5 Hz, 10 Hz in a sync run), not a new stream type. The same poll is the
  fleet contact lease (1.0 s).
- `play_motion_all` is always a sync run.
- The commit step is the "go": without it a prepared robot cancels itself.
- Lead time 6.0 s, prepare timeout 1.5 s, 16 remembered `run_id`s.
- Clock check with `clock_probe()`, limit 10 ms per pair of robots (first experimental value,
  as are the lead time and the lag values); chrony as the only synchronization.
- The 20/50 ms limit applies to the applied start skew.
- Lag policy values (20 ms, 50 ms for 1 s, 0.2 s) and "warn, do not stop" at 50 ms.
- Heartbeat expiry in play runs the ordinary stop, not the emergency return.
- Local control is an endpoint inside the Executor; engage and disengage only there.
- A sync member that leaves the plan stops the group at once, a local pause included; a locally
  paused robot is left to its operator.
- No token on the local endpoint; PC2 login is the control.
- Hardware results outside the uncertainty rule are "not judged".
- No agent blueprint, no `freeze_motion` in the fleet.

## 10. Left to the builder

- Subclassing or composition for `SonicMotionPlayer` and the Executor; RPC and config names.
- How the fleet module holds its Executor handles, within the way found in P0.5.
- The tick phase move (6.6) inside the transmit loop.
- The test switches for P3 to P5 (sim-only, refused by the validator outside simulation).
- Page layout details; the sim harness layout (reuse `fleet_test_support.py` where it fits).

## 11. Risks

- `dimos host` has not run on a Jetson PC2 yet (phase 1 S5 is not done). P7 depends on it.
- The music helper inside the Host container is unchecked (libraries, interface).
- 222's Wi-Fi: heartbeat expiries may end shows. This is the safe side; we measure first.
- Audio latency of the robot speaker is unknown; `music_trim_s` is the tuning value.
- The split of a 1441-line module with careful locking can change timing. P1's unchanged tests
  and the golden replay guard it; hardware re-checks it in P7.
- The fake deploy does not prove the real deploy's behavior at a tick phase move. P7 records
  the tick gaps on hardware.
