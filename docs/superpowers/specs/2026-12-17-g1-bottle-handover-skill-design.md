# G1 bottle handover as a DimOS skill: design

Date: 2026-12-17. Branch `jihun/feat/g1-bottle-handover` (from fork main `88225478b0`).
Status: revision 26, after twenty-one Codex reviews and the simulation (see "Review log"). Not approved yet.

Marks: **(user)** = decided by the user on 2026-12-17. **(user 12-21)** = decided by the user on 2026-12-21,
after the simulation. **(user 12-22)** = decided by the user on 2026-12-22, after the simulation re-analysis. **(call)** = a choice of this session that the user has not confirmed. **(controller ruling)** = an implementation choice accepted during the build; not a user decision. Nothing is open for
the user except the confirmation of the calls.

## Intent

The long-term goal **(user)** is one DimOS agent that moves a Unitree G1 with dance, navigation and
manipulation skills. This document covers the first of three projects:

1. **The bottle handover loop as DimOS skills** (this document).
2. One SONIC link that dance, navigation and the handover share.
3. One agent that combines the three.

The handover loop runs today on robot 222 as a chain of VoLoAgent and GR00T-WholeBodyControl
processes. The port is **not** used at the 12/18 rehearsal or the 12/23 event **(user)**.

| Scored session | Result | Native | Runner |
|---|---|---|---|
| r41, r42 (October, 5 positions x 2) | 10/10, 9/10 | `f192d29` | `93c7afd` |
| pr21-1208-r1 (December, 1 position x 10) | 10/10 | `6a92e49` | `d3abce5` |

The reference for the port is the December pair. In October the runner could also confirm a take by
camera plus wrist torque, and it did so in scored trials. The December runner turns that route off.

## Goals

1. A user asks the agent in words. The robot raises its arm, hands over N bottles, and lowers its arm.
2. The robot motion is the same as in the validated loop: same tokens, timing, guards and thresholds.
3. No process of VoLoAgent or GR00T-WholeBodyControl runs, except the SONIC deploy and the camera
   server.
4. The human starts and ends SONIC. No skill can do it **(user)**.
5. A stop key works without the LLM **(user)**.
6. If the DimOS program dies with the arm up, the key console holds the pose and lowers the arm slowly
   by itself 60 s after the last valid message from the program **(user)**.

## Non-goals

- Sharing the SONIC link with the dance player or navigation (project 2).
- Changes to `SonicMotionPlayer`, `SonicExecutionModule`, `SonicServiceModule`, `sonic_policy_client.py`,
  `sonic_feedback.py`, the SONIC deploy, the policy server, the VLM server, the checkpoint or the prompts.
- Automatic success scoring. "handover complete" is a detector report.
- Walking, a second robot (the target is 222 **(user)**), robot voice (the agent's text only **(user)**).

## Anti-goals (a failure even if the demo works)

- The robot moves after a human stop, before a new request or key to go on.
- Any program here sends `stop=true` to the deploy. (Event rule: SONIC ends only with `O` in the
  deploy terminal.)
- A mode switch is requested and the deploy ends in damping because it got no usable packet in 5 s.
- A setting differs from the validated loop and nobody sees it.

## Sources

| What | Where | Commit |
|---|---|---|
| 50 Hz control (5 files, about 1,165 lines) | GR00T-WholeBodyControl `gear_sonic/utils/inference/`: `loop_control.py`, `loop_episode.py`, `loop_motion.py`, `loop_records.py`, `lerobot_sonic_policy.py`, and their tests `gear_sonic/tests/test_loop_*.py` | `6a92e49` |
| Telemetry checks, take-over conditions | `harness_control.py` (`_compatible_feedback`, `_fresh`, `tick`, `_loop_call`) | `6a92e49` |
| Measured planner hold | `standing_reset.py` (the first `command` only), `planner_heading_frame.py`, `utils/teleop/xr_upperbody_bridge.py` (`G1_UPPER_BODY_JOINT_INDICES`, `anchor_frame_planner_heading`, `build_stop_standing_command` with `hand_preset="open"`), `utils/teleop/zmq/zmq_planner_sender.py` (`build_planner_message`) | `6a92e49` |
| Camera snapshot | `observation_snapshot.py`, `camera/sensor_server.py` (`ImageMessageSchema.deserialize`) | `6a92e49` |
| Policy request glue (observation, epochs, `[T,78]` rows, prewarm check) | `run_vla_inference.py` lines 1084-1113, 1250-1299, 1353-1377; `harness_control.validate_native_action` | `6a92e49` |
| Evidence log | VoLoAgent `loop.py` `EvidenceLog` (`trial_NNN_evidence.jsonl`, `evidence/trial_NNN/*.jpg`) | `d3abce5` |
| Host process | `gear_sonic/scripts/run_vla_inference.py` | `6a92e49` |
| Order of steps | VoLoAgent `vlm_orchestrator/harness/g1/loop.py` | `d3abce5` |
| VLM checks, prompts, request | VoLoAgent `rearm_monitor.py`, `monitor.py`, `cli.py` (`_vlm_call`), `vlm/api.py` | `d3abce5` |
| Ready pose, raise and lower paths | `gear_sonic/data/handover/ready_pose_261026_candA.npz` and `.json` (SHA-256 `f5312f385ecbe4ec4679f40d08c9f6d631c691cba89fe398dece542b4ea640ee`); the tests also need `ready_pose_261020_ep76.npz` and `.json` | `6a92e49` |
| Deploy on robot 222 | `--input-type zmq_manager --harness-planner-hold --output-type all` | `e182107` |

Local read-only copies: `/home/jihun/work/VoLoAgent/.worktrees/g1-harness` (`97e5f68` = `d3abce5` plus
runbook text) and `.../g1-harness-native` (`e8f7fce`; it differs from `6a92e49` only in
`standing_reset.py`, `harness_profile.py` and tests: read those with `git show 6a92e49:`). The source
code is Apache-2.0. Ported files keep a line naming the source file and commit.

Checked by this session: the DimOS encoders `encode_token_reference` and `encode_command` give the same
bytes as the native `pack_pose_message` and `build_command_message`.

## Approaches

| | 1. Wrap | 2. Port the core | 3. Port and share the link at once |
|---|---|---|---|
| How | Keep the native harness process; DimOS sends it RPCs | Move control and order into DimOS | As 2, and merge with the dance player now |
| For | Proven motion code untouched; fastest | DimOS alone runs it; dance code untouched | One process for dance and handover at once |
| Against | Another process owns port 5556; project 2 starts over | Must prove the port equals the original | Changes event code; faults hard to find |

**Chosen: 2 (user).** Rejected earlier: extending `SonicServiceModule` (needs `reference_guard`, which
deploy `e182107` does not send). The agent harness is `Agent` + `McpServer` + `@skill` **(user)**.

Who sends to the robot, after the second review:

| | A. The console owns port 5556 all the time | B. The module owns it; the console takes it on a crash |
|---|---|---|
| For | The console knows exactly what was sent and the stop state; no port race; no guessing of the position | Fewer moving parts in the normal run |
| Against | Console dead = nothing sends (the deploy keeps the last token); two processes in the 50 Hz path | Port race, position guessing from tokens (not unique: 80 of 83 raise rows, 65 of 83 lower rows), lost human stop |

**Chosen: A (user).**

## Parts

```text
workstation                         PC2 (robot 222)
                                    DimOS blueprint (one worker per module):
  user's terminal --- text ------->   Agent (LLM) --- McpServer
  policy server :5571 <--- ZMQ ----   BottleHandover module --frames--> relay socket
  VLM server :8301 <------ HTTP ---        |  ^ status                     |
                                           |  └-- 5557 SUB --- deploy      |
                                           └----- 5555 SUB --- camera      |
                                    key console process (tmux): <----------┘
                                       owns 5556 PUB ---> SONIC deploy
                                       5557 SUB <-------- deploy feedback
                                       keys: engage, stop, scores, recovery keys
```

- **One DimOS blueprint on PC2 (call):** `Agent`, `McpServer`, `BottleHandover`. Reason: the Agent
  receives tool updates over a DimOS pub/sub topic, not over MCP HTTP. PC2 needs access to the LLM
  provider.
- **`BottleHandover` module.** The ported control core and the order of steps. It computes one frame
  for each console tick (20 ms) and sends it to the console. It never opens port 5556.
- **Key console** (a separate process, started in tmux on PC2, so a lost SSH link or a dead DimOS run
  does not end it). It binds 5556 for the whole session and is the only sender to the deploy. It
  sends the module's frames to the deploy in lockstep, takes keys, scores trials, and runs the recovery.
- **Relay.** Two local ZMQ sockets between module and console, under a private folder
  `$XDG_RUNTIME_DIR/dimos-g1-handover/` (mode 0700) that the console makes. The console binds both
  and holds a lock file there, so a second console refuses to start. See "Relay messages".
- **Shared plain code** (no DimOS imports), used by both processes: the ported core, the telemetry
  gate, the measured planner hold, the recovery planner, the relay messages.

Reuse and changes in DimOS: `sonic_reference.encode_token_reference` and `encode_command` as they are.
The policy client, the camera decode, the feedback decode and the VLM request are ported from the
original, because the DimOS versions differ (image resize, JSON camera format, dropped fields,
different request). No existing DimOS module changes.

## Relay messages

Three kinds of message go from module to console on one socket: `Hello`, `Control` and `Frame`.
`Status` goes back.

**One frame in flight (lockstep).** Every 20 ms the console publishes a `Status` with a new `tick` and
the last executed `seq` ("executed" = sent to the deploy). The module sends frame `k+1` only after a
status shows `executed_seq = k`. So at most one computed frame is not yet executed, and every frame the
console sends is one the module computed, with its own snapshot. The console sends at most one frame
per tick, in order and unchanged; with no frame waiting it sends the last executed packet again. The
module's controller advances one tick per frame, so its state never runs ahead of the robot by more
than one frame. A frame that arrives while another one waits is ignored: it is not queued and not reported as dropped (controller ruling).

**Controls are not queued behind motion.** A `Control` is read on arrival, before any frame, also while
frozen: `stop_request` (the agent's stop skill), `release` (a freeze id from `resume`, with
`cancel_seq`: the seq of the frame to cancel, or none), `trial_started` (a trial number). `cancel_seq` is set when `resume` aborts a
take-over before its POSE switch, and when `resume` cancels a hand-back frame whose PLANNER command was
not yet issued (see "States", mode switches): the console records every seq up to it as cancelled and reports it as
`dropped_seq` at once, whether the frame has arrived or not; such a frame that arrives later
is dropped. The module sends a cancellation with every release until `dropped_seq` reports it. Otherwise the waiting frame is sent first after a release, so the robot moves at most one slew
step.

**Frame** (module to console): `session`, `seq`, `pose` (token 64 and hands 14, or none),
`planner_hold` (17 upper-body positions, 7 + 7 hands, world yaw, or none), `mode_request` (`pose`,
`planner` or none; applied when the frame is executed; a PLANNER request without a valid
`planner_hold` in the same frame is refused: the console stays in POSE and faults), `freeze` (the reason
when the module froze in this frame, a guard), `snapshot` (loop phase, stage, frozen stage, the label,
index and length of the commander's head segment, planner token, stance hands, trial number, all
**after** this frame).

**Status** (console to module): console run id, `tick`, accepted session, `executed_seq`, the last
executed packet (token and hands, or the hold), engaged, mode (`none`, `planner`, `pose`,
`pending_pose`, `pending_planner`), freeze id, freeze cause (`human`, `guard` or none), recovery active,
fault, and the sessions waiting for acceptance.

**Sockets.** Frames and controls: PUSH (module) to PULL (console), `IMMEDIATE=1` set before connect,
non-blocking send, high-water mark 4. Status: PUB (console) to SUB (module) with conflate. Liveness comes
from deadlines, not from send errors: the module freezes when no status came for 0.5 s; the console
declares the module lost by the rule in "Liveness"; the module ends its session when the accepting console run no longer reports it. If the same console comes back after a status gap, the module reports its freeze as a guard freeze, so even a short console stall needs a `resume`; if a restarted console accepts the run, this freeze is dropped (the restart latch covers it) (controller ruling).

**Liveness.** An accepted module sends a `Control` keepalive every 0.2 s from its control thread, also
while frozen and while it waits for an acknowledgement. Both deadlines (lost after 1 s, lowering 60 s
later) use the receive time of the last valid message of the accepted session. The module is lost when
no valid message came for 1 s **(call)**, or when the console is in POSE, not frozen, not in
recovery, and no new frame came for 1 s while keepalives still come (a stalled module). Time in which the
console itself holds a frame back (a pending switch, the hand-back wait above, a freeze) does not count
as a stall; the message deadline still applies, judged before a tick's messages. If the console did not tick for over 1 s, the countdown starts again at its return; it makes no write over 60 ms after a tick's clock (controller ruling). At loss the
console retires the session: it drops all its later messages (frames, controls, keepalives), and the
deadline stays fixed.

**Unsent messages are kept.** The module's control thread runs on a 20 ms timer, not on status
arrival. A message whose non-blocking send fails is kept and sent again on the next loop, in order. A frame over 60 ms after its decision is dropped: guard freeze (controller ruling).
Retries are harmless: the console ignores a frame whose seq it already executed or dropped, and a
release it already applied (by freeze id).

**Every message carries the console run id and the session.** Messages for another console run or
another session are dropped.

**Dropped frames are acknowledged.** When the console cancels a frame (a release with
`cancel_seq`), the status reports `dropped_seq`; the module may send the next frame after
`executed_seq` or `dropped_seq` equals its last seq.

**Abort of a take-over is decided by the console's state, not by the native `_then`.** The native
controller calls the POSE switch hook, and clears `_then`, when it computes the switch frame, which can
be before the console sends it. So: if the console has not issued the POSE switch when `resume` comes,
the module aborts the take-over itself (commander `hold`, phase `IDLE`, stage none, `_then` none) and
sends the release with `cancel_seq` = its outstanding frame. With no frame outstanding, `cancel_seq` is the last seq it sent, so a restarted console in confirmed PLANNER sees the abort and releases at once (controller ruling).

**Pace (50 Hz).** The console publishes the status right after it sends a packet, so the module has
the rest of the 20 ms to compute the next frame. A tick with no new frame repeats the last packet; it
is counted. Pass, over the ticks in POSE where the module drives (not frozen, not in recovery): at
least 99% carry a new frame, never two misses in a row **(call)**. Over all ticks, frozen ones
included, from the first pose packet the console sends (before it the deploy moves its own token) **(user 12-22)**:
(i) every pose packet the console sends is at most one slew step (0.05) from the previous one it sent, except a pair whose
later packet was sent while the deploy's newest feedback reported PLANNER (the deploy ignores pose packets there; the
hand-over moment is covered by (ii)) **(user 12-22)**; (ii) the
deploy's echoed token moves at most two slew steps (0.10) between consecutive feedback messages, because console
and deploy are unsynchronised 50 Hz loops and the deploy can skip one packet. The take-over follows the deploy's
echoed token until the POSE switch is confirmed (the restart path already does) **(user 12-22)**. How: the
console owns this rule. While the newest fresh feedback reports PLANNER, every pose packet it sends (stance
frames too: the deploy can enter POSE on a buffered one) carries the deploy's echoed token, the
hands stay the frame's (controller ruling, extends user 12-22); once feedback reports POSE the last packet repeats. No usable echo: no pose packet, no switch. The module sends no frame while
the console mode is `pending_pose` and, at the confirmation (also when guard-frozen), rebases its commander on the console's last
packet, then raises.
Two limits remain: the echo is one feedback period old, so a token move in the very tick the deploy enters
POSE can still give one 0.0625 step; and the stance and the hand-back target keep the token captured at the
take-over (every step is slew-limited, so no jump), so the lowering can end one quantum from the live token. In confirmed POSE the console enforces both rules: a frame over 0.05 from its last pose packet is refused (`dropped_seq`, fault, guard freeze; `resume` rebases the module on the console's last packet); a frame or recovery step over 0.10 from the deploy's echoed token waits while the last packet repeats (no stall); a frame that waits over 1 s is refused the same way; the recovery waits with no limit (controller ruling); a recovery motion starts from the last packet sent.

**Sessions (handshake without motion).** A module that is not accepted sends a `Hello` (session, run
start time, its last snapshot or none) once per 0.2 s and computes no frames. The console lists waiting
sessions on screen. The key `a` accepts the newest waiting session; acceptance never clears a freeze.
- A new module run is accepted only when the console is in confirmed PLANNER or not engaged (after a
  dead module, the recovery ends in PLANNER). A restart-loop console that has seen no feedback does not count as "not engaged" (controller ruling).
- The same module run after a console restart is accepted in any mode. The new console sends the
  deploy's current packet (`token_state`, `*_hand_q_target`; mode from `planner_reference_active`) and
  puts it in the status, with no `executed_seq`. The module keeps its commander and its queued path
  (frozen). A frame it cancelled is retired for good, acknowledged or not. Any other outstanding frame
  is discarded too: before the release the module rebases its commander on the deploy's echoed packet
  (`PoseCommander.rebase`: the slew start becomes that packet, the queue is kept) and computes a new
  frame with a new seq. So the first frame after `resume` is at most one slew step from what the deploy
  holds; the console checks it ("Pace"). The restart freeze is cleared only together
  with the first rebased frame: the console applies the release when that frame (and its snapshot) is
  waiting, and sends it in the same tick. When the mode is confirmed PLANNER and the module's
  controller is idle (no loop, or a take-over aborted before its switch), there is no frame to wait
  for: the release is applied at once. Until then a dead module gives no snapshot, and the recovery
  only holds, as for a human freeze (no automatic motion; the key `l` is refused; the operator follows
  the way back for "Console and module dead"). A mode
  request in that frame is skipped when the deploy already reports that mode. For a skipped PLANNER request the frame's hold is not sent either; the console keeps its own hold (controller ruling).
- A new console starts with a start latch and no accepted session. Accepting a new run in confirmed
  PLANNER or not engaged clears the start latch (nothing can move there). Accepting the same run after
  a console restart keeps it as a human freeze, which `resume` clears.
- The console keeps the accepted session, its run id, the freeze id and the session folder in
  `console_state.json` in the relay folder (no switch state). A new console reads it and shows that
  session first. The saved freeze id is only stored; the latch of a restarted console gets a new id, so a `resume` with the old id is refused (controller ruling).
- The session folder belongs to the console (`--session-dir`); the status carries it, and the module
  writes its trial files there. A new session folder needs a new console; quit by the console quit
  rule in "Failures".
- **Console crash, also during a switch (user).** The console runs under a small restart loop in its
  tmux pane: after an abnormal exit it starts again within 1 s, at most 3 times in a row (a run longer
  than 60 s resets the count). A restarted console saves and reads no switch state. From fresh deploy
  feedback alone it sends, every tick, two packets that cannot move the robot: a pose packet equal to
  the deploy's echoed token and this tick's hand targets (`*_hand_q_target`), and the measured hold. The
  hold is measured once per restart window, from the first fresh feedback that gives a valid hold, and that
  same hold goes out on every tick. (A hold measured again on every tick lets an arm in PLANNER sink with its
  own sag: 0.37-0.75 rad in the simulation.) If a POSE switch was pending, the pose packet completes it at the current pose; if a PLANNER switch was
  pending, the planner starts by itself and the hold keeps the arms where they are; with no switch
  pending, the deploy keeps the packet of the other mode buffered and unused (checked in the simulation: in
  POSE the arm moved 0.011-0.044 rad). It does so for 5.5 s from its own start, which covers the whole time a
  switch issued before the crash can still be pending (the deploy's limit is 5 s from the command); in
  that time the keys `a`, `e` and quit are refused. Then it sends only the packet of the mode the feedback
  reports, keeps the human freeze, and waits for the key `a` as above. A failure to build the hold never
  stops the pose packet. Supported outage: the console is back and sending within 4 s of the switch
  command; a later or repeated crash can still end in damping (the robot is supported). A normal quit does not restart. The loop passes `--restart` on each restart. Exit codes 2 (port 5556 in use) and 3 (console lock held) end the loop: a restart cannot fix them. A SIGTERM from outside counts as a crash (controller ruling).
- A module that is not accepted (or in phase `IDLE`) has no loop to freeze; the module then only refuses
  motion skills while the console reports a freeze.

## Operator and agent interface

The human's Enter presses become requests to the agent **(user)**.

| Step | Who | How | Allowed when |
|---|---|---|---|
| Start the deploy | Human | deploy terminal | |
| Start the console | Human | `python -m dimos.robot.unitree.g1.handover.console` in tmux | port 5556 free |
| Start control ("engage", the old first `k`) | Human | console key `e` | see "Engage" |
| Raise the arm | Agent on request | `prepare_bottle_handover()` | engaged, PLANNER confirmed, telemetry good, console alive, policy warm-up answered, served model = configured checkpoint |
| Put the case and the bottle in place | Human | by hand, after the arm is up | |
| Hand over N bottles | Agent on request | `start_bottle_handover(count, ready_id)` | READY with this `ready_id`, no freeze latched |
| "I took it" when the torque detector missed it | Agent on request | `confirm_bottle_taken(trial_id)` | `await_take` of this trial, at least 1 s after it began |
| Stop | Console SPACE, or agent | `stop_bottle_handover()` | always |
| Clear a freeze (human stop or guard) | Agent on request | `resume_bottle_handover(freeze_id)` | freeze `freeze_id` is the newest; a guard freeze also needs its cause gone (fresh telemetry, camera, policy) |
| Remove the case | Human | by hand | |
| Lower the arm, back to the planner | Agent on request, only after the user says the case is gone | `finish_bottle_handover(ready_id)` | READY with this `ready_id`, no freeze latched |
| State | Agent | `bottle_handover_status()` | always |
| Score a trial | Human | console keys | any time |
| End SONIC | Human | `O` in the deploy terminal | |

Raise, start and lower stay three separate requests. The case comes in after the raise and must be gone
before the lowering. The code cannot see the case. The LLM can misread the user and lower too early.
This risk follows from the user's choice that the agent relays the requests. The tool text says to call
`finish` only after the user says the case is gone.

Rules **(call)**:

- **Stale requests.** Each READY gets a new `ready_id`, each freeze a new `freeze_id`, each trial a
  number. Ids are strings that start with the module run id (for example `7f3a-r2`; a trial is `7f3a-t3`, while files and scores keep the plain number 3), so a new run never
  repeats an old id. Exception (controller ruling): the console makes each `freeze_id`, as `<console run>-f<n>`; it never repeats. Tool updates carry them. A request with an old id is refused. This protects against
  a stale tool argument. It cannot protect against a delayed user message that the model answers with
  the newest id; the prompt tells the model to act only on the user's newest message.
- `resume` only clears the stop: after a trial stage the arm goes to READY and stays. More trials need a
  new `start`. (The original also had two gates here.)
- Every skill returns at once. Tool updates go only for events the user must know: arm ready (with
  `ready_id`), trial started, "take the bottle", taken, trial ended with its reason, count done, frozen
  (with `freeze_id`, cause and reason), arm lowered, faults. Only events of ticks with the movement stream open (or closing) become tool updates; others, such as a freeze while idle, are logged (controller ruling). The prompt says that an update never allows a motion,
  and that after an agent restart the model calls `bottle_handover_status` first.
- `count` is the number of trials, not of successes. A trial that a stop or guard ends counts.
  A stop ends the count. A trial counts from its reservation (controller ruling).
- **Movement lock.** `prepare` is a background skill with `uses=[CAP_MOVEMENT]`. Its tool stream stays
  open until the hand-back is confirmed, or until `prepare` fails before the raise, or the module
  stops; then it closes. Repeated and refused calls follow `SonicMotionPlayer.play_motion`. The other
  handover skills declare no `uses`. The lock is advisory: it does not stop skills without `uses` (such
  as `walk_to`) or plain RPCs. The new blueprint has no other motion skill. The console and the module
  state are the real guard.

## Engage

The console sends `command(start=true, stop=false, planner=true)` once on key `e`. It is the only
place that sends `start=true`. All mode switches send `start=false`; the deploy reads the mode without
the start flag.

| Feedback seen by the console | `e` does |
|---|---|
| never, since the console started | sends engage |
| fresh, advancing, `planner_reference_active` = 1 | nothing: "already engaged" |
| fresh, advancing, `planner_reference_active` = 0 (another sender in POSE?) | refuses |
| had it, now none for 3 s (deploy restarted?) | asks for a second `e` within 3 s, then sends |

Engaged is confirmed when fresh, advancing feedback shows `planner_reference_active` = 1 within 5 s.
Before control starts the deploy publishes only its robot config, no `g1_debug` state. Row 4 needs both a second `e` within 3 s and the word `restarted` (before or after it); any deploy feedback cancels the request. A restart-loop console that has seen no feedback, and a retry after an unconfirmed engage, use row 4, not row 1; `e` is refused while an engage waits for its confirmation (controller ruling).

The key `e` is refused while the deploy publishes `g1_debug` state (control has started) and during the 5.5 s after a console restart. Once this console
run has seen the deploy in control, `e` also needs the typed word `restarted` + Enter (the operator
confirms that SONIC was started again), because silence on the feedback port can also be a broken
subscription while the deploy still controls the robot. Before it sends the engage command, the console
retires the accepted session and any pending switch (its repeated mode commands stop), so no retry of
an old switch can arrive together with the engage (the deploy ORs start flags but keeps the newest
mode of one callback cycle).

## States

The states and their order are those of `LoopController` and `LoopRunner`.

```text
NOT_ENGAGED -engage-> PLANNER -prepare-> take_over -> stance -> raise -> READY
READY -start-> rearm (VLM) -> trial -> await_take -> to_ready -> rearm | READY (count done)
READY -finish-> lower -> handback -> PLANNER
```

A freeze is a human stop (SPACE or the stop skill) or a guard freeze (any freeze of `LoopController`,
or a console fault). Both get a `freeze_id`; `resume` works the same for both. Every console fault latches a guard freeze that needs a `resume`, also when the switch confirms a moment later; `resume` does not check the console fault again (controller ruling).

| Frozen in | `resume` does |
|---|---|
| take_over before the POSE switch (about 1 s) | aborts the take-over: back to PLANNER. The next `prepare` reads a new planner token |
| stance after the switch, raise, lower, handback | goes on along the same path from the same frame |
| ready, rearm | stays at READY |
| any trial stage, await_take, to_ready | the trial is closed; 1 s blend to READY |

Kept exactly from the source, each with a test:

- re-arm: two "yes" answers from different frames; "no", a failure or a bad reply starts again. The
  empty step can ask a second prompt. A repeated frame id leaves the count as it is. The "empty case"
  step is skipped for the first trial after a `start`, and after a handover or a hold in which the VLM
  saw the bottle on the robot hand. So the VLM also runs during `await_take`, for this only;
- trial: 1.5 s hold, first chunk, 1 s blend, 50 Hz episode, a new request every 0.4 s, one in flight.
  The first chunk starts at the episode start; a later chunk at its request time;
- chunk anchoring 1.0 s, hand cross-fade 0.3 s, token slew 0.05 per tick, token bound 1.25;
- episode guards, in this order: 30 s cap (end), chunk older than 1.0 s (end), state older than 0.2 s
  (freeze), camera older than 0.5 s (freeze), token echo lost for 0.5 s (freeze), arm faster than
  6.0 rad/s over 3 ticks (end), arm 0.15 rad outside its range (end);
- `HandoverDetector` and `TakeDetector` with all thresholds. Missing torque is reported to the user,
  because the take then needs `confirm_bottle_taken`;
- the camera route for the take stays off;
- policy: one image at the camera's own size, RGB, JPEG quality 90; the server resizes. 10 s timeout.
  The served model must equal the checkpoint; hand order `dataset`;
- camera: the composed camera server's msgpack message, stream `ego_view`; a raw JPEG is turned from
  BGR to RGB, a base64 JPEG is used as decoded. A frame id is the timestamp; a repeated timestamp keeps
  the first receive time, a timestamp that goes back starts a new generation. Frames older than 0.5 s
  are not used;
- VLM request: PIL JPEG quality 85, decode, then quality 90; image first; empty system text;
  temperature 0; no retries; a bounded timeout and a decision expiry as in `monitor.py`.

**Telemetry gate** (both processes): feedback index must advance. A repeated index does not refresh the
age. An index below the highest index of any message (judged before the payload) means the deploy restarted: freeze, fault, all ids and the session become
invalid, and only a new engage goes on. Feedback that stops for 3 s and then comes back with a lower index
is the same case. Newest feedback not older than 0.5 s; measured joints finite; hand-valid flags present
and true (a missing flag is incompatible: see "Changed on purpose"); `harness_planner_hold_enabled` = 1; `planner_reference_active` exactly 0 or 1; text is not a number. It applies in every POSE stage, in the take-over, and
in the recovery. While the feedback is stale the console executes no waiting frame and repeats the last packet (not a stall); a frame that waits over 1 s is refused. After a deploy restart the console sends nothing, not even the old pose packet, until the new engage, and a running recovery ends. The module then starts a new run id and waits for the key `a`, as after a retire (controller ruling).

**Hand-back** (both processes): the token returns to the planner token; then the measured hold is sent:
17 upper-body positions (`body_q_measured_motor` at `G1_UPPER_BODY_JOINT_INDICES`), both measured
hands, facing from the measured heading, turned into the planner's reference frame on every tick. The
deploy clears the old arm and hand targets when it enters PLANNER, so a plain idle packet would leave the
arms without a target. Done when fresh feedback shows `planner_reference_active` = 1 within 2 s;
otherwise a fault (the hold keeps going).

**Mode switches.** The deploy ends in damping if a switch is not done in 5 s, in both directions, for
different reasons: POSE waits for a fresh usable pose packet; PLANNER waits for the planner to start.
The console is the only sender, so it knows when it sent the command. It sends a valid packet on every
tick across the switch (the last pose frame, or the measured hold), also when frozen. For PLANNER, the
measured hold is sent first and the PLANNER command after it (in the next tick), the same order as the
native runner (`run_vla_inference.py` lines 1174-1178). The console sends the mode command
(`start=false`) on every tick from the first one until the switch is confirmed: the deploy switches only
when it receives a command for a different mode and ignores a command for the mode it is already in, so
a lost command is repeated and a repeated one does nothing. Every PLANNER command, also a repeated one,
is sent only in a tick in which the hold agreement below holds; in other ticks only the hold goes out. A frame that carries a mode request is
acknowledged only after the console has sent the mode command. A PLANNER request the console refuses
(the hold is missing, invalid, or over 0.05 rad from the joints measured when it is first sent) is reported as `dropped_seq` with the fault "hand-back refused"; the
console stays in POSE and keeps sending the last pose packet; the module goes to a guard freeze of its
own (the native controller is already `COMPLETED` and cannot freeze), and `resume` with that freeze id
measures a fresh hold and sends a new hand-back frame. The same holds for a freeze (any cause) that
comes while a hand-back frame waits and its PLANNER command is not yet issued: `resume` cancels that frame
(`cancel_seq`) and the module measures a fresh hold and starts the hold-before-command order again, so a
hold measured before the stop is never applied. If PLANNER is commanded, not confirmed, and the hold history is empty, the console starts that order again. **Hold history and agreement.** The deploy may still use an older hold (it keeps a planner message
usable for 1 s after processing, and the delay to processing cannot be observed from outside). The
console keeps a history of every hold it sent in the last 5 s, from any source: hand-back frames,
its own recovery, and the two-packet stream after a restart. Rules:
- The PLANNER command is sent only when the joints measured now (17 upper-body and 14 hand joints)
  are within 0.05 rad **(call)** of the encoded targets of every hold in the history. Then whichever
  hold the deploy uses, the arm target is the current pose.
- While they do not agree, no new hold joins the history: the console sends the newest history hold
  again (so an arm that was pushed and comes back can agree again). With an empty history it sends a
  fresh hold. Before the first hold of a hand-back, holds in the history that came from another source
  (the stream after a restart, an earlier recovery) and do not agree are not sent again: the console
  keeps sending the pose packet until they have left the 5 s history, then starts the hand-back. No agreement in 10 s is a fault: POSE is held and the operator decides. "Another source" includes an earlier hand-back attempt of the same module that was cancelled or faulted (controller ruling).
- The console's own recovery uses the same rules: SPACE between its hold and its PLANNER command makes
  `l` start the hold-before-command order again under the agreement check. A recovery hand-back fault (no agreement in 10 s, or no measurable hold) pauses the recovery; `l` tries again with a new measurement (controller ruling).

**Residual delivery risk (the deploy is not changed).** Two cases cannot be excluded from outside:
a hold processed more than 4 s after it was sent (it would have left the 5 s history), and a PLANNER
start in which no hold arrives at all (the deploy then starts the planner with the upper-body override
off and its default hand targets). The native runner has the same exposure. The simulation runs planner
packets delayed by 0.5 s and all dropped, with limits on arm and finger motion; a delay over 4 s is not
simulated and stays a named risk. Both are written in the runbook. Measured in the simulation at a
hand-back: planner holds delayed by 0.5 s moved the fingers 0.57-0.64 rad; all holds dropped moved them
1.73 rad; the arm moved 0.11-0.13 rad, as in a normal hand-back. The user accepted this risk for this scope
**(user 12-21)**. Mitigation as used: in the normal flow the hand-back comes after the bottle has been given,
and console and deploy talk over loopback on the same computer. The native controller marks
`COMPLETED` when it computes the hand-back switch frame; the module closes the movement stream only
after the console reports confirmed PLANNER, and if a restarted console reports POSE while the
controller is `COMPLETED`, the module sends the hand-back switch frame again.

**Residual risk: wrist at the POSE entry and during the raise (the deploy is not changed; accepted for this scope, user 12-22).**
All numbers are measured in simulation on `h100_174` unless said otherwise. After the grounded startup, before any
console action, the deploy's PLANNER standing posture is one of two: A (right wrist roll about +0.24) or B (about
-0.2), about 50/50 (`h174-full` 19 A / 19 B; `h174-r2` 28 A / 25 B). Two different wrist events follow.
(1) *No-raise swing.* With a constant token and no raise, the deploy's own policy moves the right wrist from
posture A toward -0.25: 0.31-0.50 rad at 1.2-1.8 rad/s, in 3 cases (`h174-full-kill-pose-pending-case-out-01`,
`h174-full-kill-stance-case-in-01`, `h174-r2-kill-stance-out-01`). It does not always start right after the POSE
entry: in `h174-r2-kill-stance-out-01` it started 3.0 s into the hold. It was not seen in 13 POSE entries in the
original loop's recordings on robot 222 (at most 0.061 rad, 0.36 rad/s). Accepted risk (user 12-22): the hold
rule stays false where it happens. Task 17 first checks it.
(2) *Fast wrist roll during the raise.* When the raise starts from posture B, the right wrist roll moves 0.60-0.65
rad at 3.8-4.3 rad/s about 0.6 s into the raise; from posture A the raise is slow (0.75-1.14 rad/s). This is not
new in the port: the original loop on robot 222 shows it (two recordings from posture B: 3.49 and 2.85 rad/s; seven
from posture A: 1.66-1.84 rad/s). The cause (two decoder solutions for nearly the same token) is inferred, not
tested. Port difference: the raise starts 0.03 s after the POSE confirmation; the original waited 1.1 s in the
simulation and 2-24 s on the robot (a human pressed Enter). This does not change the fast roll (it comes 0.6 s
after the raise start in both). Left as is; a wait before the raise is an open option for the user.
The simulation analysis reports the arm motion and peak speed in the 1.0 s after every POSE entry as info (not
judged). Not in this scope: a deploy blend after the POSE entry; a pre-posture in the take-over; a refusal of the
take-over in posture A.
**Restart window and posture (`cross-packets-planner`).** The restart-window arm speed depends on the posture, with
no overlap in 26 runs: A 0.236-0.380 rad/s (18 runs), B 0.395-0.682 rad/s (8 runs); arm motion 0.061-0.108 rad in
all. The scenario issues no POSE switch, so the echoed-token fix is not on its path. The limit in this scenario is
1.0 rad/s (user 12-22; was 0.5). Why posture B reacts faster to the first hold is not known (deploy behaviour,
measured only).

- POSE is confirmed only by feedback received **after** the command, with an index past the last one
  before it, `planner_reference_active` = 0 and `token_state` equal to a sent token. (Before the switch
  the take-over sends the planner token, which the planner already reports, so an echo alone proves
  nothing.) The module holds the stance until the console reports POSE.
- PLANNER is confirmed by feedback after the command with `planner_reference_active` = 1. The measured
  hold is captured and checked before the command; if that fails, the console stays in POSE and faults.
- No confirmation in 2 s **(call)**: fault, keep sending, tell the user.

Changed on purpose:

| Original | Here | Reason |
|---|---|---|
| Enter gates | skills (table above) | (user) |
| Enter between gates is a stop | console SPACE, and a stop skill | (user) |
| `k` is a toggle; the second one sends `stop=true` | engage only starts; no code sends `stop=true` | event rule |
| Mode switches send `start=true` | only engage does | a late switch must not start a fresh deploy |
| One process sends | the console sends what the module computes | (user), A |
| Lease and heartbeat; a runner can reclaim | console status and recovery | (user) |
| `_compatible_feedback` accepts missing hand-valid flags | missing = incompatible | `e182107` sends them |
| `next_trial` counts trial files and pending writes | also counts reservations and verdicts | a crashed trial keeps its number |
| `planner_command_in_reference_frame` needs a valid heading also when the planner is inactive | with `planner_reference_active` = 0 the neutral facing is used without the heading | the deploy clears the heading while the planner initializes |
| `resume` aborts a take-over when `_then` is the POSE switch | the module aborts when the console has not issued the switch | the switch is issued by the console, after the frame is computed |

## Stop

- SPACE latches a human freeze at once: the console stops executing frames and sends the last executed
  packet again. It makes and reports a new `freeze_id`, also over a latched freeze: SPACE wins over a release issued before it and over `l` in the same tick **(user 12-22)**; a guard freeze never replaces a latched freeze (controller ruling). The module freezes its controller when it sees
  the latch. The agent's stop skill does the same through `Control.stop_request`; this is the only stop
  message. It is applied before the tick's loss check, also for the session retired last (1 s long); before acceptance it is dropped. The skill reports it as unconfirmed until the freeze id comes (controller ruling). `Frame.freeze` reports a guard freeze only.
- A freeze holds the one waiting frame unsent. On `resume` it is sent first (one slew step), unless
  the release drops it (see "Relay messages").
- A freeze is accepted in every state, also during a switch and during the recovery. It stops the motion
  but not the packets that keep an issued switch alive. While frozen, no new switch is executed.
- The latch stays until the console reads a `release` with the newest `freeze_id`. The console,
  not the module, keeps the latch and its cause, so a dead module cannot lose a human stop.
- The stop path in the console takes no lock that disk or relay work holds. The key-to-packet time is
  measured from the terminal (pty) to the packet on the wire, with a full relay and a slow disk, and once
  on PC2.
- The stop is not an emergency stop: SONIC keeps control of the motors.

## Recovery when the module dies

The console announces the module as lost by the rule in "Relay messages" (Liveness) and retires its
session.

1. **Hold.** The console keeps sending the last executed packet. It knows it exactly, because it sent it.
2. **Human stop wins.** If a human freeze is latched, there is no automatic motion: the console holds
   and waits for the key "lower now". A guard freeze is not a human stop. `l` starts the motion under the latch and does not clear it, so a module accepted later still needs `resume` (controller ruling).
3. **Countdown (user).** The arm goes down 60 s after the receive time of the last valid message of the session. The
   console prints, without needing DimOS, "remove the case; the arm goes down in N s". Keys: `l` lower
   now, `+` 60 s more, `h` hold with no limit.
4. **Move.** The input is the snapshot of the last executed frame, the last executed packet, and the
   console's own mode state (which switch it issued and whether it was confirmed):

| State | Recovery |
|---|---|
| PLANNER, no switch issued (also the take-over before its switch) | keep sending the measured hold; nothing moves |
| POSE switch issued, not confirmed | keep sending the last pose packet until POSE is confirmed; then as "stance" |
| PLANNER switch issued, not confirmed | measured hold every tick; confirm |
| stance (arm down) | hand-back blend to the planner token, then the measured hand-back |
| raise segments | the rest of the raise path from the same frame to READY, then the lowering |
| ready, rearm | the lowering |
| trial stages, await_take, to_ready | blend to READY (token and hands), then the lowering |
| lower segments, stance hold, handback blend | the rest of the path from the same frame |

   A cut blend is finished as a blend from the last executed packet to its target over the ticks it had
   left. When the cut blend was not slew-clipped this is the same line. The lowering is: blend to the
   lowering start, the recorded lowering, blend to the stance, stance hold, hand-back blend, measured
   hand-back. A cut recording is eased in: `slow - 1` interpolated ticks from the last executed packet to the cut row, then the slowed rows. A module hand-back that had sent its hold but not its PLANNER command is dropped; the recovery does its own hand-back with a hold the console measures (controller ruling).
5. **Slow.** In the recovery every blend has 4 times its ticks, and each recorded row is held for 4 ticks
   with linear steps to the next row: 83 rows give 332 ticks, the last row held 4 ticks **(user 12-21)**. The
   token slew limit stays 0.05. Slower tokens do not surely mean slower joints, so the factor is a setting
   and is measured in MuJoCo. Measured: with 3 the slow lowering peaked at 1.09-1.13 rad/s, more than half of
   the normal lowering's 2.04 rad/s; with 4 at 0.94-0.97 rad/s.
6. **Stop during the recovery.** SPACE freezes the recovery's own commander; `l` goes on from where it
   stopped.
7. **End.** After the hand-back is confirmed, the console keeps sending the measured hold until the human
   ends SONIC with `O`. A new module run needs the key `a`.

The telemetry gate applies. If it fails, the console holds and does not move.

## Failures

| Event | Result |
|---|---|
| Policy server slow or gone | episode: chunk-age guard ends the trial, then `await_take`; before the first chunk: freeze |
| VLM slow or gone | re-arm does not pass; the robot holds READY; one update, not one per check |
| LLM or agent gone | the running count goes on; the stop key works; after the count the robot holds READY |
| Deploy restarted (index goes back) | freeze, fault; nothing that could start the new deploy; the operator engages again |
| Module dies or hangs (no message for 1 s) | "Recovery when the module dies" |
| `dimos stop` | the module closes the trial, writes its files if time allows, and stops sending frames; then recovery as for a dead module |
| Console dies | nothing sends; the deploy keeps the last token. The module sees no status for 0.5 s, freezes, reports, and sends `Hello`. A new console reads `console_state.json`; the key `a` accepts the same module run in any mode as a human freeze (see "Relay messages"); then `resume` goes on |
| Console dies during a switch | the restart loop starts it again within 1 s; from feedback alone it sends the deploy's current pose packet and the measured hold, which finish either switch without motion (see "Relay messages") |
| Console and module dead | the deploy keeps the last token with no alarm; an open switch can end in damping after 5 s. Way back: remove the case, support the robot, `O` |
| Console quit key | allowed only in confirmed PLANNER with no module frames that ask for POSE; otherwise the console asks for a typed "yes"; refused with no override while a switch is pending; an approved quit executes nothing more |

Typed words (controller ruling): while the console waits for a word (`yes`, `restarted`), letters are not keys; SPACE
stays the stop key and cancels the word. A refused quit still asks for the word, so a `yes` typed out of habit cannot
score a trial. Ctrl-C is the key `q`.

## Records

Each trial writes the same two files as today (`trial_NNN.npz`, `trial_NNN_frames.npz`) and the original
evidence log (`trial_NNN_evidence.jsonl`, `evidence/trial_NNN/*.jpg`, the same event names and fields).
New: `trial_NNN_raw.npz` for a later full replay, with its own recorder that runs from the reservation
to the end of `to_ready` (or the end of the session), so it also holds `await_take`: every feedback
message with its receive time, and every policy request and result with epoch, request time, capture
time, receive time and whether it was accepted. (The native trial recorder closes at the episode end.)

**Trial numbers.** One durable marker reserves a trial: the `trial_start` line, the first line of
`trial_NNN_evidence.jsonl`, written off the control thread before the trial moves: the line goes to a temporary file, is fsynced,
and the file is renamed to its name (atomic), so the marker is complete or absent and never cut.
Evidence that comes before the trial (re-arm decisions) is buffered and written after the marker. It is numbered highest + 1 on the disk thread, wrong only if another writer reserves a number in between (controller ruling). The next number is one
past the highest of: trial files, evidence files, verdicts, and writes still pending. A crash before the rename leaves no marker: the trial did not start and its number is free. The
native duplicate check in `LoopController.trial` is kept as it is. Because `trial_start` is on disk
first, the summary script (`summarize_session.py`) lists a trial that died before its other files.

**Scoring.** A human scores every trial in the console **(user)**: one key, `s` (success) or `1`-`8`
(failure reason, the original list). No note, no "redo" **(call)**: the user asks the agent for one more
trial instead. The console scores the oldest reserved trial without a verdict. The verdict goes to
`results.jsonl` in the original format. If the trial's files are not there yet, the score waits up to 10 s,
then is written with "no record", and only a failure is allowed for it. Such trials count as attempts.
Scoring never blocks the stop key or the sending of frames.

**Startup manifest.** `manifest_module.json` and `manifest_console.json` in the session folder: all
settings in force, checkpoint, ready-pose hash, source commits, and the commit of this code (the
`SOURCE_COMMIT` file of a PC2 install, else `git rev-parse HEAD`). Every console run, also a restart, rewrites `manifest_console.json` (controller ruling).

**Nothing slow on the control thread.** In the module, VLM checks, policy prewarm and requests, disk
writes and fsyncs run on worker threads; the control thread only reads their results. Frames keep
coming while a VLM call or a prewarm takes 10 s. In the console, disk writes run on their own thread. At its start the module calls `take_reference` once before its threads exist (the first numpy median call costs 9-56 ms) and then `gc.freeze()` (for that whole worker process). The policy worker takes a client factory: the client's constructor can block for 10 s (controller ruling).

## Checks

Each check has a named test or run in the plan's acceptance table.

1. **Ported tests.** The original's `test_loop_motion.py`, `test_loop_episode.py`, `test_loop_records.py`
   and the 27 controller tests of `test_loop_control.py` run against the port. The 12 harness tests and
   `test_loop_integration.py` are mapped to new tests where their behaviour still exists.
2. **Side by side on made-up input.** Original (`6a92e49`) and port get the same generated feedback,
   chunks, camera times and commands, with faults and stops in every stage (including `hold_rest`,
   `first_chunk`, `blend_in`, `to_ready`). Tokens, hands, labels, stages, guard verdicts and freeze reasons
   must be equal on every tick, as float32 (compared by per-tick hashes). Wire bytes come from the native
   encoders, not from the DimOS ones.
3. **Against the recordings.** The December trial files end one tick before the handover detector fires
   (the recorder closes first) and hold only `wait first chunk`, `blend in` and `episode`. So the check is:
   the detector does not fire before the recorded end, and the last sample is within one tick of firing.
   The telemetry file has 9 fields only; fixtures made from it name every added field.
4. **Request fixtures.** Policy and VLM request bodies equal the original's for the same camera message.
5. **New behaviour, unit tests:** one frame in flight and its acknowledgement, the `Hello` handshake, ids, stop precedence, freezes of both
   causes, engage table, quit rule, switch confirmation (also a lost switch command with an unchanged
   echo), telemetry gate, recovery table, interrupted recovery, the 60 s deadline from the last valid message, retired sessions, a stalled module, failed sends,
   movement lock (refused, repeated, closed), trial reservation across a crash.
6. **Full loop, no robot:** module, console, a fake deploy, fake policy server, fake camera and fake VLM,
   through MCP and the Agent's tool-update path, with restarts and lost connections. The fake deploy
   copies the real one where it matters: mode-only switches, the previous source keeps control until a
   usable packet, separate command and pose subscribers, the two 5 s limits with their two causes,
   clearing of arm targets on PLANNER, token echo, both hand target fields, no state before control
   starts, index restart, reconnecting senders.
7. **MuJoCo (user)**, real deploy code `e182107`, in an isolated network namespace. Start from the
   original setup (`docs/artifacts/g1_handover_20261026_autonomous_loop_sim` in the VoLoAgent worktree)
   with all its dependencies. Pass rules **(call)**:
   - logged for every run: every packet the console sends (time, token, hands, mode), arm and hand joint
     positions (both hands, 14 joints) and pelvis height at every physics step, contacts;
   - the console's packet log (console run id, tick, time, seq, packet kind, driving / frozen / recovery,
     token, hands, mode; one fixed-size binary record per packet, kept across restarts)
     is written while it runs, flushed every 0.2 s; a recorder outside module and console stores every
     deploy feedback message (5557) with its index. Checks of what was sent (pace, one packet per tick)
     use the packet log (including the slew of the pose packets sent); checks of what the deploy got (the
     echoed token's step, continuity across a kill) use the feedback, and only between consecutive feedback indices. Missing evidence makes a
     rule "inconclusive", not passed; the
     simulator worker is started with its startup request and acknowledgement, as in the original;
   - normal run, 3 trials: the pace rule above; one pose packet per tick from the console; 99% of send gaps at most 25 ms,
     none above 40 ms; no deploy stop; stop and resume in the raise as in the original's sim-03; the two
     pose-slew rules of "Pace" (sent: 0.05, pairs sent while the deploy reports PLANNER exempt; echoed: 0.10)
     **(user 12-22)**;
   - module killed in each state of the recovery table, case removed: first recovery packet within the
     slew limit of the last one (not applicable to the row "PLANNER, no switch issued": the take-over's last
     packet is a pose packet, the first recovery packet a hold, and the two cannot be compared; a rule can be
     "n/a" there, which is not "inconclusive" **(user 12-21)**; also "n/a" when both packets were sent while the
     deploy reported PLANNER, which ignores pose packets **(user 12-22)**); during the hold, pelvis height changes less than 2 cm and arm joints move
     less than 0.5 rad/s; during the slow lowering the peak arm joint speed (per physics step) is at most
     half of the normal lowering's peak in the same simulation; pelvis stays above 0.70 m; hand-back
     confirmed within 2 s; then standing, from 1 s to 5 s after the confirmation, with arm joints moving less
     than 0.1 rad **(user 12-21)** (the deploy itself settles the arm about 0.1 rad within 0.5 s of entering
     PLANNER, also in a normal hand-back: 0.112-0.131 rad); no case contact;
   - the same states with the case in place: contacts are recorded, not judged;
   - console killed during a trial, then a new console: no jump above the slew limit;
   - console killed right after a POSE command and right after a PLANNER command: the restarted
     console finishes the switch with no deploy stop and no arm motion above the hold rule;
   - with no switch pending, a pose packet in PLANNER and a planner packet in POSE do not move the arm
     (the planner packet does write the arm targets in POSE; the check is that they equal the held ones);
     arm joints move less than 0.1 rad in the restart window when the deploy is in POSE and less than 0.15 rad
     when it is in PLANNER (on entering PLANNER and at its first hold the deploy settles the arm about 0.1 rad:
     0.065-0.107 rad in 10 runs on `h100_174`) **(user 12-22)**, and less than 0.5 rad/s in both, except
     1.0 rad/s in `cross-packets-planner` **(user 12-22)**, the `planner` kill row's hold and
     `console-kill-planner-command` **(user 12-29)** (see "Residual risk: wrist at the POSE entry and during the
     raise");
   - a delayed PLANNER initialization (several seconds) with a console kill in it. The delay is emulated: the simulation's packet filter holds the PLANNER command for 3 s; the deploy's own planner start is not slowed (controller ruling).
   - planner packets delayed by 0.5 s, and all dropped, through a hand-back and through a restart
     followed by a hand-back: arm joints move less than 0.1 rad and finger joints less than 0.3 rad
     **(call)**, or the run fails and the numbers go to the user. These runs failed (see "Residual delivery
     risk"); the user accepted the risk **(user 12-21)**.
8. **Checks on 222 without motion**: (a) before engage, console `--listen-only`: a camera frame, the
   policy server's `info` (served model = checkpoint), one VLM answer; nothing sent. `--listen-only` runs no console core and publishes no status, so no module can be accepted by it (controller ruling). (b) The user restarts
   the console in sending mode and engages: telemetry fresh and compatible; key `a`; the module runs one
   policy prewarm (it needs fresh state, so only after engage; it sends only hold frames) and reports it.
   The user ends with `O`.
9. **Robot**, supported by the gantry or rope; the user starts SONIC. First the recovery once at READY with
   no case. Then a fresh module run (key `a`), a new session folder, and the DimOS integration test: 5
   bottle positions x 2 trials, pass with at least 8 of 10 **(user)**. Key-to-packet time measured once. Before any
   trial, the take-over alone: watch the right wrist at the POSE entry and during the raise for the two events of
   "Residual risk: wrist at the POSE entry and during the raise" **(user 12-22)**.

The user's general rule: a demo pipeline is tested with 1 position x 10 and passes with 9; a model or
DimOS integration test uses 5 positions x 2 and passes with 6 to 8, set for each task.

DDS runs only inside the isolated namespace of the simulation. Nothing in the existing folders on PC2
changes; this version gets its own folder. The servers on 5571 and 8301 are shared with the event
setup, so robot work waits until the event no longer needs them.

## Left to the builder

File split inside the new folder, exact reply texts, test layout, how the fake servers are built.

## Implementation rulings (controller, not user decisions)

Marked "(controller ruling)" at their topic. The rest: `2026-12-17-g1-bottle-handover-skill-rulings.md`.

## Review log

**First Codex review** (`gpt-6.3-astra`, read only): 6 critical, 7 important, 3 minor; approach 2 can
stand. Checked in the source by this session; fixed in revision 2 (engage and hand-back, 5 s rule, stop
in the take-over, telemetry checks, versions, parity method, policy/camera/VLM contract, preconditions).

**Second Codex review**, of revision 3: the console take-over could not be made safe. Verified by this
session: recorded tokens are not unique (80 of 83 raise rows, 65 of 83 lower rows) and their steps reach
0.0625 against a 0.05 slew, so a frame cannot be found from a token; `last_*_hand_action` is one tick old
(`*_hand_q_target` is this tick's). The user then chose A. Revision 4 answers the six points: recovery
state (the console knows what it sent; the snapshot has the segment), port ownership (the console only),
mode switches (the console sends and confirms them), stop and restart (latch in the console, ids,
engage table, quit rule), recovery motion (table, slow factor measured with pass rules), validation
(ported tests, side by side, policy image at the camera size, trial accounting).

**Third Codex review**, of revision 4 and the plan: architecture A sound; five points to change. Checked by
this session: 12 (not 19) harness tests; the second asset `ep76`; the December trial files hold three
phases and end before the detector fires; the telemetry file has 9 fields; `msgpack-numpy` is not in
`uv.lock`; before control the deploy publishes only its config. Revision 5: lockstep relay with executed
frames (no snapshot ahead of the robot), stop precedence, new consoles start frozen, freeze ids for guard
freezes too, POSE confirmed only by post-command feedback with `planner_reference_active` = 0, 60 s from
the last good frame (user), trial reservations, evidence and replay files, startup manifest, checks
rewritten to what the data allows. Not taken: dropping reviews altogether (the user kept one Codex review
of the whole branch before merging; per-task reviews dropped by the user).

**Fourth Codex review**, of revision 5 and plan edition 2: five points partly resolved; new: the first
session could never be accepted (frozen console + key `a` needed no freeze), the lockstep allowed two
frames in flight and a frozen queue hid releases, slow VLM or prewarm on the control thread would look
like a dead module, PUSH queues before connect, the raw recording closed before `await_take`, crashed
trials vanish from the summary (it needs `trial_start`; checked), golden files too big, simulation logs
missing values, PC2 has `SOURCE_COMMIT` and no `.git` (checked). Revision 6: `Hello` handshake, one frame
in flight with acknowledgement, controls outside the motion queue with `drop_pending`, `IMMEDIATE=1` and
deadlines, worker threads for slow work, raw recorder to the end of `to_ready`, `trial_start` written
with the reservation, manifest names, PC2 check split around engage, simulation logs.

**Fifth Codex review**, of revision 6: points 3-6 resolved; new: an accepted frozen module looked dead
(no message while waiting), a dropped frame left the module waiting forever, the native controller clears
`_then` when it computes the switch frame (checked), `PoseCommander.start` clears its queue (checked),
two stop messages, the 50 Hz pace was not measured, simulation evidence lost on a kill, no pre-engage
probe, session folder ownership. Revision 7: keepalive, `dropped_seq`, abort by console state (listed
as a change), start latch cleared by acceptance in PLANNER, `console_state.json`, commander kept on
console restart, one stop message, the pace rule, continuous logs and a feedback recorder, the session
folder owned by the console, a status probe.

**Sixth Codex review**, of revision 7: six of ten points resolved; four to settle: console restart could
deadlock or jump two steps, loss was still counted from frames only, a failed send had no rule, the
pace rule failed on the planned stop in the normal run. Revision 8: the outstanding frame is sent again
under the new console run; loss from any message, plus a stalled-module rule, and the session is
retired at loss; unsent messages kept and retried on a 20 ms timer; pace counted only while the module
drives; continuity from the separate feedback recorder. Old sentences that still said "last frame"
were fixed.

**Seventh Codex review**, of revision 8: restart, loss and send rules mostly resolved; to settle: a
console that dies during a pending switch (the deploy damps 5 s after the command unless it gets a usable
packet), a release handled before its frame arrives could not cancel it, sent-packet evidence lost at a
kill, trial confirmation not tied to a run. Revision 9: `cancel_seq`, binary packet log flushed while
running with checks split into sent and received, run-qualified trial ids (`<run>-t<n>`); the pending-
switch case: the user chose a restart loop with the pending switch and its packet saved before the
command.

**Eighth Codex review**, of revision 9: seven points, most from the saved-switch restart: the save and
the command race, a stale or cancelled switch can come back after a restart, the 5 s deadline across
retries, a normal quit during a switch, the fake deploy's switch rule (checked: during a pending POSE
switch any new valid v4 packet completes the handoff), one packet per tick not provable from the log,
replay continuity. Port 5556 rebinding and the lock file are not blockers (libzmq sets SO_REUSEADDR;
a killed process releases its flock). Fixed here: quit refused while a switch is pending, packet log
fields, rebase on the deploy's packet. The restart method waits for the user.
The user chose the restart without saved switch state: the restarted console sends, from feedback alone,
the deploy's current pose packet and the measured hold, which finish either pending switch without
motion. Revision 10.

**Ninth Codex review**, of revision 10: sending both packets causes no protocol reset (separate
subscribers); to settle: the hold cannot be built while the planner initializes (checked: the native
frame conversion rejects a missing heading before it looks at `planner_reference_active`), 1 s of
stable feedback does not prove that no switch is pending, the hand-back could be lost between the
acknowledgement and the command, cancel and rebase were not exact. Revision 11: both packets for 5.5 s
after a restart, neutral facing without a heading when the planner is inactive (a listed change),
switch frames acknowledged after the command and re-sent if a restarted console reports POSE, outstanding
frames discarded and recomputed after a rebase, more simulation cases.

**Tenth Codex review**, of revision 11: restart timing, missing heading and hand-back loss resolved; to
settle: the key `e` was still allowed during a restart (it sends a PLANNER mode command), a refused
hand-back frame was never acknowledged, a module that dies right after a restart release left no
snapshot, the 17 planner arm positions were not logged. Revision 12: `e` refused during the 5.5 s and
whenever the deploy publishes state, refused hand-back reported as dropped with its own freeze and a
fresh hold on `resume`, the restart freeze cleared only with the first rebased frame (no snapshot = hold
only), planner positions in the packet log.

**Eleventh Codex review**, of revision 12: the four points resolved except where the measured joints in
the log come from; to settle: the measurements were not carried with the hold, a lost mode command left
a switch pending for ever, silence on the feedback port could allow `e` while the deploy still controls.
Checked in `zmq_manager.hpp`: a mode command for the current mode does nothing. Revision 13: the mode
command repeated every tick until confirmed, the hold carries its 17 measured joints and feedback index,
`e` after a seen control needs the typed word `restarted`.

**Twelfth Codex review**, of revision 13: lost commands and silent feedback resolved; to settle: the
console's planner action lost the hold's measured joints and feedback index on the way to the log; a
POSE retry still running after a deploy restart could land in the same callback cycle as the engage and
turn it into `start=true, planner=false`. Revision 14: the engage first retires the session and any
pending switch; the console's planner action carries its hold.

**Thirteenth Codex review**, of revision 14: both points resolved; to settle: a stop between a waiting
hand-back frame and its PLANNER command would, on resume, apply joints measured before the stop. Revision
15: such a frame is cancelled on resume and a fresh hold is measured. The plan's revision reference fixed.

**Fourteenth Codex review**, of revision 15: the plan reference resolved; to settle: the console's own
recovery had the same stale-hold gap at SPACE before its PLANNER command, and a hold already sent stays
usable in the deploy for 1 s, so a quick resume with a late fresh hold could still use the old one.
Revision 16: recovery remeasures on `l`, the PLANNER command waits 1.1 s after the last old hold, and
`cancel_seq` covers hand-back frames.

**Fifteenth Codex review**, of revision 16: recovery remeasure and `cancel_seq` resolved; to settle: the
deploy times a planner message from its processing, not from the send, so the wait needs a delay bound;
the stall detector would retire a healthy module during a wait the console imposes. Revision 17: 1.5 s
wait with a 0.4 s delivery bound (measured), stall time excludes frames the console holds back.

**Sixteenth Codex review**, of revision 17: stall rule, reference and golden bytes resolved; to settle:
the deploy does not log when it processes a planner message, so the 0.4 s bound had no measurement; the
policy worker queued a built observation, which can be older than 0.5 s when it starts (the native
runner builds it when the worker takes the request). Checked: the deploy's callback runs inside its
receive call. Revision 18: delay measured with an independent subscriber on the same port, on PC2 in
the check without motion; the worker takes an epoch and builds the observation when it starts.

**Seventeenth Codex review**, of revision 18: observation freshness and policy golden resolved; to
settle: an independent subscriber cannot show the deploy's own processing delay, so the 1.5 s wait had no
proof. Revision 19 drops the timing rule: the PLANNER command waits until the current measured joints
agree with every hold sent in this hand-back, so any hold the deploy may still use targets the current
pose. The delay measurement steps are removed.

**Eighteenth Codex review**, of revision 19: the hold's targets equal its measurements up to float
rounding, and no other field varies; to settle: PLANNER can start with no hold at all if planner packets
are late or lost, and holds sent before the hand-back began (restart traffic) were outside the check;
fresh holds sent while the arm is pushed made agreement impossible. Revision 20: a 5 s history of every
hold the console sent, agreement against encoded targets, no new hold while they disagree, the
no-hold and late-hold cases named as residual risk with simulation runs.

**Nineteenth Codex review**, of revision 20: the three points resolved; to settle: finger joints were not
in the per-step simulator log, the design claimed a simulation of delays over 4 s that the plan does not
run, a restart hold that disagrees could keep itself in the history by being repeated. Revision 21: hand
joints logged per step, the claim narrowed, holds of another source are left to expire before a
hand-back starts.

**Twentieth Codex review**, of revision 21: the three points resolved; to settle: a repeated PLANNER
command was not under the agreement rule, and a crash between the reservation file and the `trial_start`
line left the two apart. Revision 22: agreement for every PLANNER command, and one marker (the
`trial_start` line creates the evidence file) instead of two.

**Twenty-first Codex review**, of revision 22: PLANNER retries resolved; to settle: a cut marker line
breaks `summarize_session.py`, and a console restart in PLANNER with an idle controller had no frame to
release with. Revision 23: the marker is written by temporary file and rename (complete or absent),
earlier evidence is buffered, and in confirmed PLANNER with an idle controller the release needs no frame.

**Simulation findings and user decisions of 2026-12-21** (revision 24). MuJoCo with the real deploy `e182107`
(`docs/artifacts/g1_bottle_handover_sim/README.md`). Changes: the recovery slow factor is 4, not 3 (with 3
the slow lowering peaked above half the normal lowering's speed); the standing rule after a hand-back starts
1 s after the PLANNER confirmation (the deploy settles the arm about 0.1 rad in its first 0.5 s in PLANNER);
the restart stream measures one hold per restart window and repeats it (measured every tick, the hold let the
arm sink 0.37-0.75 rad in PLANNER); the residual delivery risk has its measured numbers and is accepted; the
first-recovery-packet rule is "n/a" for the row "PLANNER, no switch issued". Open: one of three runs of a
pose packet in PLANNER after a console restart reached 0.523 rad/s against the hold rule's 0.5 rad/s (the
arm's first settling under the hold).

**Simulation re-analysis and user decisions of 2026-12-22** (revision 25). Changes to the analysis rules and the
risk list; the only change to the console or module is item (1), a code fix.
(1) The take-over follows the deploy's echoed token until the POSE switch is confirmed. (2) "The deploy's echoed
token never jumps more than one slew step" is two rules: every pose packet the console sends is at most one slew
step from the previous one it sent, and the deploy's echoed token moves at most two slew steps between consecutive
feedback messages; both are judged from the first pose packet the console sends (see "Pace"). (3) In the restart
window with the deploy in PLANNER, the arm does not move more than 0.15 rad (was 0.1 rad); the speed rule (0.5
rad/s) stays. (4) The wrist swing at the POSE entry is an accepted residual risk with its numbers and a first check
on the robot; the simulation reports it for every run. Re-analysis of the 95 runs (48 workstation, 47
`h100_174`): the three `cross-packets-planner` arm-motion failures (0.103-0.107 rad) and the echoed-token failure of
`h174-full-console-kill-trial-01` (0.0625) are gone; the remaining false verdicts are the
accepted delivery risk (12 workstation, 7 `h100_174`), the slow factor 3 runs (8), the two workstation runs from
before the restart-hold fix (`cross-packets-planner-01`, `planner-start-delayed-console-kill-01`), the workstation
`cross-packets-planner-fix1` speed (0.523 rad/s, open), the pose-entry swing (hold rule, 1.79 rad/s, one run) and one
send-gap maximum (42.35 ms, `h174-fix2-normal-03`).

**Second set of decisions of 2026-12-22, and the `h174-r2` set** (revision 26). Analysis rules only; no change to the
console or module. (1) In "every pose packet the console sends is at most one slew step from the previous one it
sent", a pair is exempt when the later packet was sent while the deploy's newest feedback reported PLANNER (698
exempt pairs in 14 runs, largest step 0.0625); "first recovery packet within the slew limit of the last one" is
"n/a" when both packets were sent while the deploy reported PLANNER. (2) The restart-window arm speed limit in
`cross-packets-planner` is 1.0 rad/s (was 0.5). (3) The wrist risk text is rewritten as two events plus the
posture finding (see "Residual risk: wrist at the POSE entry and during the raise"). The `h174-r2` set (53 runs
after the echoed-token fix) and the re-judged 95 older runs are in the simulation README.
Controller rulings were written in (2026-12-22, no new revision).
