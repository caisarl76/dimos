# G1 whole-body motion player skill (dance): design

Date: 2026-12-10. Branch `jihun/feat/g1-motion-player` (from fork main `3832d343fe`).
Worktree `/home/jihun/work/dimos-g1-motion-player`.

## Intent

Give DimOS a skill that plays a recorded whole-body motion (legs included) on a Unitree G1 and
that always ends safely: when the motion ends, or when a stop is requested at any moment, the
robot returns to the motion's start pose (close to an attention stance) and control goes back to
SONIC's planner (standing).

Why: the 2026-12-23 event has robot 224 dance idol dances. A teammate already plays them with a
keyboard program. The user wants this as a DimOS feature ("motion playing / dancing"), so an agent
or an operator command can start a motion and stop it, and the stop is safe.

First motions: `bad_hit` and `catch_long` from the teammate's dance kit.

## What exists today (facts found)

Dance kit: repo `genonai/physical_ai_DimOS`, branch `AIX`, folder `dance_kit/` (commit
`c99fd3f1aa`). Copy on the workstation: `/mnt/data/jihun/g1-dance-kit`. On robot 224 (ssh
`pc2_1`): `~/dance/kit`, music helper already built.

- `dance_player.py` (577 lines): keyboard player. It talks to the stock SONIC v1.1 deploy
  (`gear_sonic_deploy`, `deploy.sh ... --input-type zmq_manager --output-type zmq --zmq-host
  localhost real`). It binds a ZMQ PUB on port 5556 and subscribes to `g1_debug` on port 5557.
- Motion file (`motion/<name>.npz`): `q [N, 36]` = root xyz, root quat wxyz, 29 joints in MuJoCo
  motor order; `fps` (30); `feet_level [N]` bool (both feet on the ground); `hand [N, 7]` (not
  used by the player).
- Every 50 Hz tick the player sends one `pose` message (version 1): a look-ahead window of 61
  frames with `joint_pos`, `joint_vel` (IsaacLab order), `body_quat`, `frame_index`, and fixed
  open-hand joints. No chunks and no length limit. The deploy does the encoding.
- Player states and keys: `off` -k-> `planner` -i-> `hold` (start pose) -p-> `play`.
  - `p` while playing = pause: playback speed ramps to zero (0.3 s) at the next frame where both
    feet are level for long enough. `p` again resumes.
  - `i` while play/pause/end = return: 2 s smoothstep blend of joints and body quat from the
    last sent pose to the start pose, then `hold`.
  - `i` in `hold` = `command(start, planner=True)`: planner standing.
  - In `planner` state it sends a planner message (mode 0, zero movement) every tick.
  - Ctrl-C / SIGTERM runs the same safe sequence (return, settle 1 s, planner).
- Music: `music_helper/build/dance_music <iface> <wav> <offset_s> [volume]` plays a 16 kHz mono
  wav on the robot speaker (unitree_sdk2). The player starts it at the motion position when the
  state becomes `play` and terminates it when the state leaves `play`.
- Hardware record on 224 (`~/dance/kit/logs/*_ev.jsonl`, 2026-12-08 to 12-10): full plays of
  `bad_hit`, `catch_long`, and others; six pause-then-return stops mid-dance (motion time
  9.5–23 s); one return sent before the pause finished (`dance2`, 12.72 s). Every run ended in
  the planner state. The `_cmd.npz` logs hold, per tick, the state, cursor, joints and quat that
  were sent.
- Motion numbers: both about 34 s (1694 rows at 50 Hz). Peak joint speed about 7 rad/s (legs)
  and 20 rad/s (arms). `bad_hit`: feet level 100 %. `catch_long`: 86 %, longest non-level run
  0.30 s. Root moves 0.1–0.4 m and turns up to about ±32°.

The existing DimOS arm skill (`SonicArm`, `SonicExecutionModule`) is a different path: guarded
controller, tokens encoded on the PC, chunks of at most 1000 rows, constant root anchor, token
step limit, 2 rad/s joint speed limit. Playing these dances through it would need all of those
changed and re-verified.

## Goals

1. A DimOS module that reproduces the dance kit's streaming and state logic, with skills
   `play_motion(name, music)` and `stop_motion()`.
2. `stop_motion` at any time during a motion brings the robot to the start pose and then to
   planner standing, with the same sequence the teammate proved on 224.
3. A motion that plays to its end also returns to planner standing without an extra command.
4. `dimos stop` / SIGTERM during a motion runs the same safe ending before the module exits.
5. Music follows the motion as in the kit.
6. A blueprint `unitree-g1-sonic-dance` and a launcher script for PC2.

## Non-goals

- Playing dances through the guarded controller / `SonicArm` path (approach B below).
- Collision checking, joint envelope watch, or speed limits for dance motions. The motions are
  trusted as provided; the teammate tests each one on the robot first.
- Pause/resume as a skill. (The pause logic exists inside the stop sequence.)
- Speed 0.5 playback as a skill option. `speed` stays a config value, default 1.0.
- Running greeter gestures and dances in one blueprint. Both use port 5556; one runs at a time.
- Agent prompt changes, multi-robot sync, new motion generation.
- A MuJoCo test of the stock deploy. The workstation has no stock-deploy simulator.

## Anti-goals

- Any change to `~/dance/kit` or the deploy on robot 224. That is the event setup. The module
  only reads from the kit folder.
- A stop that hands a mid-dance pose straight to the planner. The safe ending is never skipped,
  except when the controller itself is gone.
- Behaviour that differs from the kit's player for the same commands. The kit is the reference.

## Approaches

- **A. Wrap the dance kit's method in a DimOS module (chosen by the user, 2026-12-10).** Port the
  player's logic; talk to the stock deploy the same way. Stop and return already exist and are
  proven on 224. Cost: no guard, no envelope watch; cannot run beside the greeter.
- B. Put dances into the existing `SonicArm` path. Keeps the guard and the watches. Cost: raise
  the 1000-row chunk limit, add per-frame root orientation to the encoder input, lift the token
  step limit and speed limits, then verify all of it in sim and on hardware. Too much risk before
  12-23.
- C. Leave the kit as a keyboard program and have a skill type keys into it. Smallest, but stop
  would depend on a terminal process and gives no result to the caller. Rejected.

## Design

### Module `SonicMotionPlayer` (`dimos/robot/unitree/g1/sonic_motion_player.py`)

One module, one worker. It owns the ZMQ link to the deploy and a 50 Hz transmit thread.

States (module-internal): `planner` (default), `hold`, `play`, `pause`, `ret`, `settle`.
There is no `off` state inside the module; see "Engage" below.

Player core (pure functions/class, no I/O, ported from `dance_player.py`): resampling to 50 Hz
(joint lerp, quat nlerp with sign continuity), `pose_at`, `stop_target` (next level-feet frame),
`future` (61-frame look-ahead window), `step` (cursor and speed ramp), return blend. Keep the
kit's constants as config defaults: `ramp_s=0.3`, `return_s=2.0`, `settle_s=1.0`, `look=60`,
`speed=1.0`.

Messages: port `build_command_message`, `build_planner_message`, `pack_pose_message` (version 1
`pose`) byte-for-byte. They may live in `sonic_reference.py` beside the existing builders.

Transmit thread, every tick: send queued command messages; in `planner` send the planner
message; in every other state send the pose window and advance the player.

### Skills

```
play_motion(name: str, music: bool = True) -> str
stop_motion() -> str
```

Both return at once and report the result later as a tool update, the same way
`perform_gesture` / `stop_arm` do today.

`play_motion`:
1. Refuse if a motion is active, if `name` is not a file in the kit's `motion/` folder (the
   message lists the available names), if deploy feedback is older than 0.5 s, if the module is
   not engaged, or if `music=True` and the wav or the helper is missing.
2. `hold`: stream the start pose and send `command(start=True, planner=False)` three times, as
   the kit's `i` does (0.2 s after the stream starts, 0.1 s apart). The dance starts `hold_s`
   (config, default 2.0 s, minimum 0.5 s) after the start-pose stream began. The module cannot
   observe that the robot reached the pose; the time is the only gate. On 224 the operator waited 1.5–35 s here by hand; 2.0 s is this design's call and
   is a tuning value for the hardware run.
3. `play`: cursor from 0 at `speed`. Music starts when the state becomes `play`.
4. At the end of the motion: `ret` (2 s blend to the start pose) -> `settle` (1 s) ->
   `command(start=True, planner=True)` five times, 0.1 s apart, with the planner stream (the
   kit's sequence) -> `planner`.
5. Result wording depends on confirmation. The stock deploy's `g1_debug` feedback has
   `planner_reference_active`. Checked against 224's logs (2026-12-10): in
   `badfinal_1x` and `badhit_1x_music` the value changed 11 times, to 1 at every switch to the
   planner and to 0 at every switch to pose mode, each within about 0.1 s of the first command
   message (the kit logs its event about 0.4 s later, after its send loop). Only a value of 1
   in a feedback message **received after this run's first planner command was sent** counts;
   a 1 cached from before does not. Seen within 2 s of that command: "... control returned to
   SONIC's planner". Not seen: "... planner return requested, not confirmed". The module never
   claims a return it did not see. Shutdown waits for this verdict (up to the 2 s) before it
   closes the link, so the log always holds one of the two results.
   The stop times in this document end at the first planner request; they are not measured
   times to a standing robot.

`stop_motion`:
- In `play`: set the stop target, ramp to zero, and only when the playback speed is zero start
  `ret` -> `settle` -> planner. (In the kit the state becomes `pause` on the tick the ramp
  starts, while the motion still moves; the return must wait for speed zero.) If the stop
  target is the last frame, the motion reaches `end` instead of `pause`; that also goes to
  `ret`. Result: "stopped at <motion time> s, ...".
- In `hold`: go to planner. In `pause`: `ret` and on. In `ret`/`settle`: already ending; say so.
- With no motion active: "No motion is running."
- Stop target = the kit's rule: the first row from which `ceil(speed * ramp_s * 50 / 2) + 2`
  consecutive rows (10 at speed 1.0) are marked `feet_level`. The wait depends on the motion:
  `bad_hit` 0 s everywhere; `catch_long` up to 1.84 s (from row 1054 at speed 1.0), 1.28 s at
  speed 0.5. Time from the stop request to the planner request = wait + 0.3 s ramp + 2 s return
  + 1 s settle: 3.3 s for `bad_hit`, up to about 5.1 s for `catch_long`. Operator note: after a
  stop request the `catch_long` dance can go on for up to about 1.84 s, and the first planner
  request comes up to about 5.1 s after the stop request (user accepted this, 2026-12-10).
  The module computes the maximum wait of a motion, over every row up to the last, when it
  loads it and uses it for its shutdown timeout and in the
  operator notes. `feet_level` is a mark in the motion file, not a measured foot contact; what
  the feet really do is observed in the hardware run.

Capabilities: `play_motion` holds the `movement` capability like `perform_gesture`.

### Engage (start of native control)

The stock deploy waits for `command(start=True, planner=True)` (the kit's `k`) before it
controls the robot, and the robot moves when it gets it. The skills never send this.
An operator RPC `engage()` (not a skill, same pattern as `check_dex3_finger_order`) sends it and
starts the planner stream, and `disengage()` sends the kit's `k`-off (only from `planner`). The
launcher script exposes them as `engage` / `disengage` commands. Before `engage`, the module
sends nothing and `play_motion` refuses.

### Shutdown

`stop()` (from `dimos stop` or SIGTERM): if a motion is active, run the same sequence as
`stop_motion` (wait for level feet, ramp, return, settle, planner) and block until the planner
command sequence is sent and the confirmation verdict is in (motion's maximum wait + about
4.3 s + up to 2 s; about 8 s for `catch_long`), then stop the music and close the link. It leaves the
deploy engaged in the planner state; it never disengages.

This differs from the kit on purpose: the kit's Ctrl-C / SIGTERM returns at once from full
playback speed, without the pause. The pause-then-return sequence has six hardware records on
224; an immediate return from full speed has none. "Same behaviour as the kit" in this design
means the same output for the `p` and `i` commands, which is what the golden replay checks.

If deploy feedback stops during a motion: log a warning, stop the music, and still run the safe
ending. (The kit only warns.)

If producing a pose fails during a motion (an exception from the sequencer or the encoder): stop
the music and run an emergency return: blend from the last pose that was sent to the start pose
over `return_s` (no slowdown first; this is what the kit's Ctrl-C does), settle, then the
planner handback. Only if that return also fails is the robot handed to the planner from the
dance pose, and the result then says the posture return was skipped.
OPEN DECISION before any run on robot 224: whether that last resort (planner handback from a
dance pose) is acceptable at all. It is not known that the planner recovers balance from such a
pose. Tasks 1-4 keep it for the fake-deploy tests only.
The emergency return starts from the last pose whose send succeeded; that is a commanded pose,
not a measured one, so the result says "slowdown skipped, start-pose return command sent".
There is no hardware record of a return started at full playback speed: the one early return on
224 (`dance2`) was requested during the slowdown, and its speed at that moment is not checked.
After any ending that is not confirmed, `play_motion` is refused until the operator engages
again.

Planner handback counts commands that were sent without error. If sending keeps failing, the
run ends after 3 s with "planner command send failed; return not confirmed".

DimOS kills a worker 10 s after shutdown starts, and that clock covers every module in the
worker. So the module runs in its own worker (`dedicated_worker`), its `stop()` gives up at
9.0 s, and `play_motion` refuses a motion whose analysed worst-case ending (stop wait + ramp +
return + settle + max(3 s send-failure bound, confirmation window)) is 9.0 s or more
(`catch_long` 8.14 s, `bad_hit` 6.3 s).

A pose send that fails is a run error. Consecutive failures are tolerated for 0.5 s (about 25
ticks), then the run goes to the planner handback; a separate deadline from the first error of
the run is never reset by a later success. While sends fail, the dance cursor and the return
blend do not advance, so the first pose after recovery continues from the last pose sent. The
0.5 s is a value for the fake-deploy tests: whether robot 224 tolerates a 0.5 s gap in pose
windows, and the handback from a dance pose that follows it, are OPEN before any run on 224.

Timing rules: the module never sends faster than 50 Hz. After a stall, missed ticks are dropped
and the schedule restarts from now (the kit replays them in a burst; measured here as 142 pose
windows in 0.1 s after a 3 s stall). An ordinary stop (`stop_motion`, or the motion's own end)
is never shortened: it completes the slowdown, return and settle even with slow ticks. Only a
worker shutdown or an error ending has a wall-clock deadline, and a result that was cut says so.

The planner state needs three valid 1 messages in a row (no valid 0 between) both to mean "the
deploy left pose mode during the dance" and to confirm the return; one stray packet does
neither. The value 3 is not based on the real feedback rate: OPEN for robot 224.

Feedback rules: the planner-return confirmation is latched at receive time, only for a 1
received after the first successful planner command and no later than the first attempt +
`confirm_s`. Play starts only after an explicit, fresh 0 received after this run's pose-mode
command. Admission, that check and the in-motion watch all use the time of the last VALID state
message; malformed packets count for diagnostics only.

After any ending with an error, even a confirmed one, `play_motion` is refused until the
operator engages again. If the deploy is still in the planner at the end of the start-pose hold
(the pose-mode commands were lost), the motion is not played.

`play_motion` needs fresh feedback that reports the planner active, not only an earlier
`engage`: after a deploy restart the operator must call `engage` again.

### Music

Start `dance_music` as a subprocess with the offset the kit computes
(`cursor / 50 / speed - ramp_s / 2`), stop it when the state leaves `play`. Volume from config
`music_volume` (default 30). Interface detection as in the kit (the 192.168.123.x interface).
The helper on 224 needs no shell environment: it is linked with an RPATH to the deploy's
unitree_sdk2 libraries (checked with `ldd` / `readelf`), so a DimOS worker can start it
directly. If the helper exits within 0.5 s of its start, log a warning with its output; the
motion plays on.

### Configuration

`kit_dir` (default `~/dance/kit`): `motion/*.npz`, `music/<name>_x<speed>.wav`,
`music_helper/build/dance_music`. The files are not copied into this repo in this version; they
live in the team repo. `reference_port` 5556, `feedback_endpoint` `tcp://localhost:5557` (reuse
existing constants where the code has them), plus the timing values above.

### Blueprint and launcher

- `unitree-g1-sonic-dance` = `SonicMotionPlayer` + `McpServer`. Regenerate `all_blueprints.py`.
- `docker/g1-demo/pc2-dance.sh`: `deploy [ssh-host]` (rsync the checkout, `uv sync`), `run`,
  `engage`, `disengage`, `stop` (calls `stop_motion`, waits for the planner state, then
  `dimos stop`). The operator starts the stock deploy in its own terminal with the teammate's
  command; the script prints it.

## Verification

Small slices, each with a pass condition:

1. **Golden replay (unit).** Source data, already copied from 224 to
   `/mnt/data/jihun/g1-dance-kit/logs-224/`: `badfinal_1x_cmd.npz` + `badfinal_1x_ev.jsonl`
   (motion `bad_final.npz`, speed 1.0: play, pause, return, end), `dance2_cmd.npz` +
   `dance2_ev.jsonl` (motion `bad_v3.npz`, speed 1.0: the return-before-pause case),
   `dance1_*` (`bad_v3.npz`, speed 0.5), and those motion files. A `_cmd.npz` holds state,
   cursor, joints and quat per tick plus wall time; the key presses and their times are in the
   `_ev.jsonl`. Trim these to small fixtures (log segment + the motion file it used) and commit
   them as test data; this is test data, not a runtime asset. Feed the same commands at the
   same ticks to the player core. Pass: joints and quat match the log within 1e-5 on every
   tick, through play, pause, return, and the return-before-pause case.
   The `bad_hit.npz` / `catch_long.npz` on 224 have the same `q`, `feet_level` and `hand` as
   the committed ones (224's copies only add a `meta` field).
2. **Message bytes (unit).** Pass: each ported builder returns the same bytes as the kit's
   `zmq_planner_sender.py` for the same input.
3. **Loopback (unit).** A fake deploy (ZMQ SUB + a `g1_debug` PUB that reports
   `planner_reference_active`). Pass: play to end and three stop cases each end with five
   planner commands followed by planner messages; all three pose-mode commands arrive before
   the first play row; no gap over 40 ms between consecutive pose messages in the fake deploy's
   receive log (the module's send gaps are logged too, to tell where a gap came from); `stop()`
   mid-play ends the same way; with the fake deploy gone the result says "not confirmed".
   Regression cases without a robot: `catch_long` stop at row 1054 (1.84 s wait) and a stop
   whose target is the last frame.
4. **Hardware on 224, operator present, the user starts the deploy.** Order: (a) `bad_hit`, no
   music, full play; (b) `bad_hit`, stop at about 5 s, 15 s, 25 s; (c) `bad_hit` with music;
   (d) `catch_long` full, then a stop inside a non-level stretch; (e) `dimos stop` mid-dance.
   Pass: each run ends standing in the planner, the result message matches what happened, and
   the transmit log shows no tick gap over 40 ms. Report stop-request-to-still time per run.

The 40 ms gap bound is this design's call (two ticks); the deploy's real tolerance is unknown.
Record the measured gaps on 224 and compare with the kit's own `_cmd.npz` wall times.

## Left to the builder

File layout inside the module, thread details, test file names, how fixtures are trimmed, log
field names, launcher script details.

## User decisions (2026-12-10)

- Only a person (the operator) decides SONIC on/off: `engage` / `disengage` are operator RPCs,
  never skills; an agent cannot start or stop control.
- Kit files are read from `kit_dir` on the robot, not copied into the repo; 224's event setup is
  not changed.
- No pause/resume skill; no speed 0.5 skill option.
- No collision check, envelope watch or speed limit for dance motions; the teammate has already
  checked the motions on the real robot.
- Greeter and dance run one at a time (same port).

## Calls made in this design (not user decisions)

- `stop_motion` = the kit's pause-then-return sequence, not an immediate return; the return
  starts only at playback speed zero. (User decision 2026-12-10: keep the kit's wait for a
  level-feet stretch, up to 1.84 s for `catch_long`, rather than an immediate return.)
- `hold_s` default 2.0 s; 40 ms tick-gap bound.
- Feedback loss mid-motion still runs the safe ending.
- Shutdown uses the `stop_motion` sequence, not the kit's immediate return.
- A music helper that dies at start is a warning, not a stop.
- Missing music with `music=True` refuses the play.
- Speed 0.5 stays reachable through config only.
