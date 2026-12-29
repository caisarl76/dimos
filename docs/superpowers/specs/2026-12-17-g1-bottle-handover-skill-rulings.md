# G1 bottle handover skills: implementation rulings

These rulings belong to the design `2026-12-17-g1-bottle-handover-skill-design.md`. They are choices of the build (the controller), not user decisions. The user can change each of them. Most rulings are written in the design where their topic is specified, each marked "(controller ruling)". This file holds the rest.

## Rulings moved from the design

- Between the engage and the module's first frame the console sends no packet, as the original. The send-gap rule is
  counted from the session's acceptance.
- The 1.0 rad/s arm-speed limit applies to three windows where the deploy is in PLANNER: the restart window of
  `cross-packets-planner` (user 12-22), and the hold of `kill-planner-case-in/out` and the restart window of
  `console-kill-planner-command` (user 2026-12-29). Every other window keeps 0.5 rad/s.
- Simulation harness: model files are byte copies; LFS files come from the local store; the
  grounded startup follows the first `g1_debug` message; a console exit (0, 2 or 3) ends a run; the recorder stores
  every feedback topic; files copied from the original keep their code (`ruff: noqa`).

## Rulings after Codex branch review 2 (2026-12-22)

Terms: the **console** is the key console (the only sender to the deploy). The **module** is the DimOS module. The **echo** is the token the deploy reports back (`token_state`).

### Cancellations

- A release carries the highest seq the module has cancelled and the console has not yet reported as `dropped_seq`.
- The console cancels every frame up to that seq, also one that still waits.
- Reason: a stop between `resume` and its release voids the release. The next `resume` must still cancel the frame. This holds for the take-over switch frame and for the hand-back frame.

### Stop requests

- The console applies `stop_request` at the start of the tick, before the loss check and before any release.
- It also applies the stop of the session that this console retired last, for 1 s after the retirement (see review 3). A stop of a session it never held is dropped, as before.
- The stop skill says "sent, not confirmed yet" and names the SPACE key. Only the tool update with the `freeze_id` confirms the stop.

### A stall of the console itself

- A stall is a gap between two console ticks that is longer than the module-loss deadline (1 s).
- On its return the console does not move anything. A recovery that starts in that tick counts its 60 s from that tick. A recovery that already runs gets a deadline of at least 60 s from that tick, and a lowering in progress stops and waits for that deadline (or the key `l`). A hold with no limit (`h`) stays.
- The recovery table is not changed. After the countdown, a recovery from the raise stage still finishes the raise path and then lowers (design, "Recovery when the module dies", item 4). This is an open point for the user.
- If PLANNER was commanded and not confirmed, and no hold is left in the 5 s history, the console sends nothing. Review 4 removed the retry that started by itself: see "PLANNER commanded, not confirmed" there.

### Feedback decoding

- One function (`telemetry.numbers`) decodes every feedback field that a decision reads. Text, booleans, None and ragged data are not numbers. It never raises.
- One function (`telemetry.feedback_mode`) gives the mode: 1, 0 or unknown. The gate, the switch confirmation and the hold encoder use it.
- The gate keeps the highest index of every message with a valid index, compatible or not. A lower index is a deploy restart.

### Waiting frames and the echo

- A frame waits when its token is more than 0.10 from the echo, or when there is no usable echo. It also waits while the feedback is stale.
- A frame that waits longer than 1 s is refused: `dropped_seq`, fault, guard freeze. The value is the module-loss deadline (`lost_after_s`): after that time a missing frame already counts as a stalled motion, so an older frame is stale motion. The 5 s switch deadline was not used: 5 s of old motion is too much.
- After such a refusal, and after every refused frame that carries a pose packet (hand-back frames included), the module rebases on the console's last packet at `resume`.
- The recovery judges its next step against the echo: the step is sent when it is within 0.10 of the echo. It has no timeout. Without a usable echo, or with stale feedback, it repeats the last packet and does not move. There is no key that lowers blind.

### What the operator can do when the arm is stuck

| Case | Console shows | What to do |
|---|---|---|
| A frame waited over 1 s for the echo or for feedback | fault `frame N refused: the deploy's echoed token stayed behind ...` or `... no fresh deploy telemetry for 1 s`; guard freeze | Check the deploy terminal. Ask the agent to resume. If it comes again, the deploy does not take the packets: remove the case, support the robot, press `O` in the deploy terminal. |
| The recovery cannot lower | `lowering held: ...` | The console holds. Check the deploy terminal. If the echo does not come back: remove the case, support the robot, press `O` in the deploy terminal. |
| The console stalled | `CONSOLE STALLED for N s: holding; the countdown starts again` | Remove the case within 60 s, or press `h`. `l` lowers now. Press `a` for the module's new run when it waits. |

### Policy client

- Only the policy worker thread uses the live policy client and writes `served_model`. The prewarm runs as a job on that thread. The probe uses a client of its own; when it sees another model, the worker thread connects again.

### Simulation harness

- `run_sim.py` kills leftover processes only when they are in its own network namespace and their session id is one of the programs it launched. A process that made a new session is not found.
- `analyze.py`: the echo rule is inconclusive when a POSE entry's two feedback messages are not consecutive indices.

## Rulings after Codex branch review 3 (2026-12-22)

### The age of a waiting frame

- Each waiting frame has one clock. It starts when the frame arrives at the console.
- The console judges the clock on every tick, before anything can execute the frame. A frame older than 1 s (`lost_after_s`) is refused: `dropped_seq`, fault, guard freeze. This also holds on the tick where the feedback or the echo comes back, after a short stall of the console, and for a frame that waits behind a POSE switch that is not confirmed yet.
- Under a freeze or the start latch the clock does not run. A human releases the freeze, and the module cancels the frame if it does not want it.
- The console checks its deadlines (engage 5 s, POSE and PLANNER switch 2 s) before it reads the feedback of the tick. Feedback that arrives in the same tick as a passed deadline does not hide the fault.

### The saved session of a restarted console

- A restarted console keeps the session that it read from `console_state.json` until it accepts a session. It writes that session back to the file. Two or more restarts in a row can so accept the same module run with `a`.
- The restart freeze is not changed.

### The policy checkpoint

- The session gives the policy worker its checkpoint identity (the pin) when it is made (review 4; before: at `prepare`).
- With a pin, the worker asks the server for its identity after every inference (one `info` request). If the identity is not the pinned one, the action is not used: the result is made malformed, the loop freezes (guard freeze), and the freeze text names both identities.
- The prewarm also asks the identity, so `prepare` compares a fresh value.
- Reason for the extra request: the socket connects again by itself to a server that was started again. The identity read at connect can be old.

### Recovery keys and lines

- `h` and `+` are refused while the lowering runs. The line names SPACE as the stop.
- While a stop is latched (SPACE, an agent stop, or a failed hand-back), the console prints one line: `stopped: no automatic lowering; l goes on`. It prints no countdown.
- The console prints a countdown only when something waits for it. It prints "the arm goes down" only when the arm will move. A recovery in PLANNER prints `the deploy holds in PLANNER: nothing to lower`.
- `l` always prints a line. Without a recovery it says so.
- A recovery that cannot lower (no snapshot, or the arm's place on its path is not known) says that the console only holds, and refuses `l`.
- A console that finds the deploy in POSE from feedback alone says that it only holds, and names the way back.

### PLANNER commanded, not confirmed, and the hold disagrees

- Changed in review 4. See "PLANNER commanded, not confirmed" there.

### Retired sessions

- The status names the last 8 sessions that this console retired. A module that has no session and sees its own run id there takes a new run id.
- The stop of a retired session is applied only for the session retired last, and only for 1 s (`lost_after_s`) after the retirement. Both limits apply. Reason: a human stop ends the automatic lowering, so an old module must not be able to latch one.

### Feedback decoding (addition)

- `telemetry.numbers` refuses a boolean anywhere in a field, before numpy changes it to a number.
- These reads now use the shared decoders: `base_quat`, `base_quat_measured`, `reference_heading_quat`, the joint vectors and the index in `planner_hold.py`; the measured joints in `HoldHistory.agrees`; `body_q` and the hand joints in `lerobot_state`; the torque trace in `loop_control.py`.

### States with no way down from the console

These states are by design. The console holds and says so. The way back is: remove the case, support the robot, press `O` in the deploy terminal.

- A recovery with no snapshot of the module, or with an arm whose place on its path is not known.
- A restarted console in POSE with no module session to accept (the module is dead, or the state file is lost).

### Guard freeze whose cause stays

- `resume` is refused while the cause of a guard freeze is there (for example a dead camera). The reply now names the way down: stop the DimOS program. The console then starts its recovery and lowers the arm after the countdown, or at once with `l`.

### Simulation harness (addition)

- `analyze.py`: when the console sent a POSE command in the judged window, the echo rule needs at least one recorded PLANNER to POSE pair. Without it the rule is inconclusive. A window inside POSE needs no entry pair.

## Rulings after Codex branch review 4 (2026-12-22)

### Policy result: one deadline, and the camera before the blend

- An inference and the identity check after it share one deadline: 1 s (`RESULT_DEADLINE_S`, the same value as the chunk-age guard). A result that is later is a failed inference: no rows. In the episode the last chunk plays on and the chunk-age guard ends the trial. Before the first chunk the loop freezes.
- The identity check stays one `info` request after each inference, on the same socket. The reply of the policy server does not carry its checkpoint, and the server is not part of this branch. So "once per replan, under the same deadline" is the simplest form that is possible here.
- Worst-case added time per replan: the `info` round trip. A result is used only when inference plus `info` took 1 s or less. Review 5 corrected the bound on the camera frame: see "Policy result: what the 1 s bounds" there.
- The original loop starts its guards with the episode. Two additions: the first chunk is not blended in when the newest camera frame is older than the camera guard limit (0.5 s), and that guard runs through the blend in. The 25 parity scenarios are not changed by this (none has a stale camera before the episode).

### Policy readiness

- When the server's identity is not the checkpoint, `policy_ready` goes false. The warm-up then runs again every 2 s by itself and asks the identity anew. It is good only for the right checkpoint.
- `prepare`, `start` and the release of a guard freeze need `policy_ready`.

### PLANNER commanded, not confirmed

- The console tracks the issued PLANNER command apart from the hand-back attempt. When the feedback reports PLANNER after that command, it is the confirmation, also after the attempt was given up. A new hand-back frame that waited is then acknowledged as done. No new hand-back runs.
- After the 2 s switch deadline, when no command can go out (the hold disagrees, or no hold is left): nothing is retried by itself.
  - With a live module: the console goes back to POSE under a guard freeze (fault text). The module's `resume` sends a new hand-back with a fresh hold. `l` has no meaning here (removed).
  - In a recovery: the console says so, and `l` is the retry. `l` is a retry only in this state. Review 5: the command of that attempt stays given up, also when the agreement comes back.
- Removed: the retry that started by itself when no hold was left (review 2), and `l` as a retry with a live module or before the deadline (review 3).
- If the module dies after the console went back to POSE, the recovery hands back to PLANNER (the lowering was complete).

### Resume and the console mode

- `resume` is refused while the console reports mode `none`. No abort and no release is decided then.

### Sessions

- A session that finds its run id in the status list of retired sessions ends, whichever console run sent the status. The module then takes a new run id.
- An engage or a deploy restart retires the saved session of a restarted console and drops its waiting Hello. The status names it, so a live module takes a new run id, and that run waits.

## Rulings after Codex branch review 5 (2026-12-22)

### Pose packets while the deploy reports PLANNER

- PLANNER-time has one definition: the newest fresh feedback reports PLANNER (`ConsoleCore._planner_time`).
- In PLANNER-time every pose packet the console sends carries the deploy's echoed token. The hands stay the frame's. This covers the stance frames before the POSE switch, the switch tick and the pending ticks. It extends the user's decision of 12-22 (the switch follows the echo).
- Reason: the deploy keeps a pose packet that is younger than 100 ms when it enters POSE. Its command and pose subscribers are independent. If it reads the command first, the packet of the tick before is its first POSE token.
- One place does this: the end of the send path (`ConsoleCore._emit`). `_switch_packets` has no copy of it.
- With no usable echo in PLANNER-time: an issued switch repeats its last packet (it was an echo). Everything else sends no pose packet, and the console keeps the packet of before. A stance frame is acknowledged; its captured token is never sent. A switch is refused, as before.
- The slew check on sent packets (0.05) is skipped in PLANNER-time, by the same definition. The module is not changed: its stance frames keep the captured token, it sends no frame in `pending_pose`, and it rebases on the console's last packet at the confirmation.

### Policy readiness

- `prepare`, `start` and a guard `resume` ask one function (`HandoverSession._policy_not_ready`). It reads the worker's identity at the command, not at the last tick.
- A controller freeze that the policy caused (`first chunk inference failed`, `invalid policy result`) clears `policy_ready`. This covers no answer, an error, a late result, a bad result and another checkpoint. The warm-up then runs again by itself every 2 s. `resume` works only after a warm-up that answers with the right checkpoint.
- A failed replan in the episode does not clear it: it causes no freeze (the last chunk plays on, the chunk-age guard ends the trial), and a warm-up request then would delay the replans.

### Policy result: what the 1 s bounds

- Each socket wait of an inference and its identity check ends at the shared deadline (1 s from the start of the request). The request then fails with a timeout. It does not wait for the client's own 10 s.
- Exception: a first connect, or a connect after a failure, asks `info` with the client's own timeout. Its result is still rejected when the deadline is over.
- The age of the observation is judged when the session takes the result: a chunk whose camera frame is then older than 1 s is a failed inference (`policy result not used: ...`).
- The bound that holds: when a chunk is first used, its camera frame is at most 1 s old, and inference plus identity check took at most 1 s. The earlier statement "the result itself is at most 1 s old" was wrong for the camera frame (it could be 1.5 s old).
- The parity scenarios are not changed: the check is in the session, where the result is taken, not in the ported loop.

### Console stall and the hand-back

- A console stall (no tick for over 1 s) aborts a hand-back that has not commanded PLANNER yet. The recovery starts it again after the countdown or `l`. This holds also for a module's own hand-back: the stall retires the module at the same tick, and the hand-back does not go on into the recovery.
- The 10 s limit for the hold agreement is judged before the freshness of the feedback: the wait ends also when the feedback stopped.

### A PLANNER command that was given up

- After the 2 s switch deadline, when no command can go out, the command of that attempt is given up for good. It is not sent again when the agreement comes back, with or without `SPACE`. This is the hold-first choice of the two that the review named.
- With a live module the console goes back to POSE under a guard freeze as soon as fresh feedback reports POSE. In a recovery `l` is the retry.
- A late confirmation of the command is still taken. Before the deadline the command is sent on every tick with agreement (the rule of an issued switch).

### Mode `none` after a deploy restart

- After the feedback index went back, the console takes no mode from the feedback, and `e` needs 3 s without feedback. A deploy that already publishes its state must be stopped and started again in its terminal. The runbook has the steps.

## Rulings after Codex branch review 6 (2026-12-22)

- The invalid result of the policy worker (another checkpoint answered, or a malformed action) reaches the controller unchanged, so the controller freezes. The observation-age check and the result deadline apply only to a chunk that would be played. In the worker the checkpoint is compared before the deadline.
- The policy client gets the absolute deadline. It computes the wait that is left right before each socket wait, after the request is encoded and sent.
- A pose packet that is not sent in PLANNER-time (no usable echo) leaves the console's last packet and its kind as they were: the status reports what was sent last.
- Analysis: the hand-back motion rules (arm, finger) are inconclusive when the recording ends before "PLANNER confirmed + 5 s", like the standing rule.

## Rulings after Codex branch review 7 (2026-12-22)

### The console tick

- One tick of the console: first the reads (deploy feedback, relay), then the keys typed up to now, then the clock, then one step of the core.
- So a SPACE typed during a slow read is in the same decision as the frame that the read brought. The core decides on the time after the reads.
- A tick whose reads took longer than the stall limit (1 s) is a console stall for the core: it holds, the module is retired by the loss rule, and the frame of that tick and its mode request are not executed.

### Policy answers: wrong is not missing

- Rule: an answer that was received and is wrong freezes the controller. Only the absence of an answer is a failed inference.
- Received and wrong: an error reply of the server, a reply that cannot be decoded, a chunk that is not a finite [T, 78], another checkpoint. The worker passes these on as the invalid result (no rows). The identity is still asked after a malformed chunk.
- No answer: a timeout, a socket error, no observation, an input the client refuses before it sends. These are a failed inference.
- Both kinds of wrong answer are classified before the result deadline: a late wrong answer still freezes.
- Two exceptions stay, from the ported loop: a token above 1.25 is a failed inference, and a result for another epoch or stage is dropped.
- The age of the observation is judged with the clock read when the result is taken, not with the time of the tick's start.

## Rulings after Codex branch review 8 (2026-12-22): two structural rules

### Rule A: a decision is written soon after its clock, or not at all

- Every tick has one decision clock. It is read after everything slow: in the console after the reads and the keys (review 7), in the module after the skill commands and after the status and feedback that came meanwhile.
- The inputs keep the times they were received at (feedback, camera frame, console status). All guards of the controller (robot state 0.2 s, camera 0.5 s, chunk age) judge these times by the decision clock.
- A skill command decides on its own clock, read when the command starts. After a command that took longer than one tick, the commands that still wait run after the next tick, with fresh inputs.
- The handover status skill takes no lock on the control thread: `CameraSnapshots.latest` reads the newest finished snapshot with one reference read.
- The bound is `SEND_LATE_S` = 60 ms (three 50 Hz periods; `relay.py`). Reason: it is above every tick gap in the saved send logs (210 logs, 345,706 gaps: p99 20.1 ms, 5 gaps above 40 ms, max 59.5 ms, in a diagnosis run; a tick gap is an upper limit for the time from a decision to its last write). It is below the 0.1 s for which the deploy keeps a pose packet. The module side has no recorded numbers; the next simulation run must show no `not sent within` line.
- Console (`Console._write`, the one place that writes to the deploy link): for each pose packet, planner hold and mode command the time since the decision clock is checked. Over the bound: nothing more is written in this tick, and the core takes the decision back (review 9: `ConsoleCore.refused`, see the next section). The engage command is not under the guard (it is a key of the operator, and it has its own confirmation rule).
- The tick is then a console stall (`CONSOLE STALLED for 0.0N s`): a recovery holds and its countdown starts again; a hand-back that has not commanded PLANNER is aborted (its frame waits again). The next tick decides again, on new inputs.
- For the first mode command of a switch the console also looks at the keys typed since this tick's read. With a SPACE the command is not written and the switch is not issued; the SPACE and the other keys are handled by the next tick, in order.
- Module (`Outbox.flush`, the one place that sends to the relay): a frame is put with its decision clock. It is not sent later than the bound, also not on a retry. The session takes it as a fault (review 9: `HandoverSession.fault`, see the next section). Messages without motion (hello, keepalive, stop, release) are kept and retried as before.
- Mode confirmations (engage, POSE, PLANNER, the mode from feedback) need feedback that is fresh when the console reads it (0.5 s). The detection of a deploy restart (the index went back) does not need it.
- Not covered: a frame that waits in the relay socket while the console is paused for less than 1 s is executed when the console returns (it is stamped at its receipt). It is at most one slew step.

### Rule B: no value from the policy server raises; a wrong one freezes

- The client checks the identity answer: the served model is a text that is not empty, else `MalformedReplyError`. A chunk with no rows is refused in the decode, like a chunk with a wrong shape.
- `usable_chunk` and `accept_chunk` take any value: what is no array of numbers is the invalid result.
- Catch-all 1 (`PolicyWorker._infer`): a missing answer (`OSError`, which includes a timeout, and a zmq error) is a failed inference, as before. Every other exception of the request, the decode or the identity check is logged with its traceback and becomes the invalid result: the controller freezes. This now includes an input that the client refuses before it sends (a robot state that is not finite): it was a failed inference in review 7, and it is a freeze now.
- Catch-all 2 (`PolicyWorker._run`): an exception outside the request (for example in the observation callback) gives the invalid result for that request, and the worker thread goes on.
- Catch-all 3 (`BottleHandover._control_loop`): an exception in a control tick is logged with its traceback (once per distinct text), latches a guard freeze of the session (`module fault: ...`, reported to the console in the next frame) and is shown as `module_fault` by the status skill. The thread goes on. If every tick fails, no frame goes out and the console's module-loss rule holds the robot.
- Where the catch-alls stop: only `Exception` is caught, inside the loops. The stop of the module (`_stopping`), the closing of the session after the loop and the worker's stop are outside. Skill commands had their own catch already (the skill gets the error text). The console has no catch-all: a console that crashes is restarted by `console_loop`, and that restart rule was not changed.

### Analysis

- The restart-window rules (pelvis, arm speed, arm motion, finger motion) are inconclusive when the recording ends before the window ends, like the standing rule and the hand-back rules.

## Rulings after Codex branch review 9 (2026-12-22): a refused write is atomic

Review 9 found that the round-8 guard took a refused decision back field by field, and missed fields (the token a pending switch waits for; the recovery commander and its cursor; the module's commander target and its freeze report). The field-by-field rollback is removed. Each side has one mechanism.

### Console: the whole decision is put back (`ConsoleCore.refused`)

- A tick has two parts. Part 1 takes the inputs (feedback, relay messages, keys, a stop). Part 2 (`_emit`) decides the packets. Right before part 2 the core copies its whole state (`_checkpoint`).
- When the console refuses a write, the core puts that copy back as a whole. Nothing is named field by field: the switch, the hand-back, the recovery with its commander and cursor, the hold history, the acknowledgements and the events are all the ones of before the decision. The inputs of part 1 stay.
- Then the core notes only what was really written before the refusal: a pose packet is the last packet sent; a hold is in the hold history. A mode command is the last packet of a tick, so a refused tick never wrote one.
- A pending POSE switch has no token of its own any more (`PoseSwitch.token` is removed). The confirmation compares the echo with the last pose packet sent. One state cannot disagree with itself (finding 1).
- Not copied, because the decision never changes them in place: the feedback messages, the telemetry gate, the executed frames. Cost of the copy on the workstation: 0.08 ms per tick (p99 0.17 ms), 0.17 ms in a recovery (p99 0.30 ms).
- The checks come after the encoding, right before the socket write (finding 2): `DeployLink.send_pose/send_planner/send_mode(…, go)` encode the packet, then ask `go`, then write. They return False for a refused write.
- One property test holds the rule for every kind of decision (`test_refused_write_leaves_the_console_at_what_was_really_written`: stance frame, switch issue, switch retry, POSE frame, the hand-back hold tick and its final tick, freeze report, release, recovery hold, recovery lowering; each write index).

### Module: a refused frame is a fault (`HandoverSession.fault`)

- The module does not put a decision back (a decision can hold a policy request and file records). A frame that was not sent in time and an exception in the control tick go to one method, `fault`.
- The fault latches in every controller phase, also in COMPLETED (finding 3). While it is latched the module sends one frame only: the report. Its pose is the console's last packet (from the console status), it asks for no mode and carries no hold. No hand-back request follows before the resume.
- `resume_bottle_handover` cancels every frame sent before, clears the fault and starts again from the console's last packet (the path a console restart and a guard resume already use).
- The time check comes after the packing, right before the socket write (finding 2): `ModuleEnd.send(msg, go)` packs, asks `go`, writes; `Outbox.flush` gives the check as `go`.
- One property test holds the rule (`test_refused_frame_leaves_the_module_at_what_the_console_got`: switch, stance, raise, ready, episode, lower, hand-back and freeze-report frames; a late frame and an exception).

### Other rulings of review 9

- Camera (finding 4): the receipt time of an image is read right after `recv()`, before the JPEG decoding, and goes unchanged to `ingest()`.
- Policy reply (minor 6): the wire shape must be a list of two positive integers before the reshape; else `MalformedReplyError`.
- Exception to rule A (minor 7), kept on purpose: messages without motion are retried with no time limit, and a release is one of them. A release that arrives late (it was retried) lets a frame that waits at the console run, when that frame is still younger than 1 s. It is at most one slew step. A SPACE newer than the release makes the release void.
- The terminal-key race the review suspected (2026-12-28 update): there is no keyboard thread any more. The tick reads the terminal itself without waiting (`Console._pull`), and `go` reads it again right before the first mode command of a switch. So a key that the terminal holds when the tick looks is in that tick's decision; a key typed after that is handled in the next tick (20 ms nominal; a tick whose feedback or relay read is slow comes later, and the stall rule covers that). No thread scheduling is between the terminal and the tick. One look is one read of at most 4096 bytes, the whole input buffer of a Linux terminal: a SPACE behind held or pasted keys is seen in the same look, and a flood from a pipe cannot hold the tick (there a SPACE behind more than 4096 bytes waits for a later look). An error that passes is tried again at the next look. A closed or invalid terminal ends the reads; the console then puts the stop key in itself and prints `KEYBOARD LOST` (Codex review 13). A look of the mode-command guard that fills the read (4095 bytes from a terminal) counts as a SPACE: the command is not written in that tick (review 14). A lost keyboard during a lowering leaves the arm held with no automatic lowering: holding with a person present is chosen over motion with no stop key; the runbook row gives the way back. Kept (review 13): the simulation runner's `isolated()` trusts the variable that `start` sets; a hand-set wrong value passes it. It guards against an accident, not against a person who sets it. Kept limit (Codex review 12): the read after `select` could block if another program read the same terminal in between; the console is the only reader of its terminal, and the terminal is not set to non-blocking because that flag is shared with the shell that started the console.

## Rulings after Codex branch review 10 (2026-12-22)

- A frame that carries the module's freeze report latches the console's guard freeze also when it cannot take the frame slot (another frame waits there, or a hand-back holds its frame). The waiting frame and an issued switch keep their rules: a hand-back that has not commanded PLANNER is aborted by the freeze; one that has commanded goes on to its confirmation. The resume cancels through the report's sequence.
- In the guard of the first mode command of a switch, the console drains the typed keys first and reads the clock after that, right before it allows the write.
