# G1 bottle handover: runbook

## Purpose and scope

This page tells the operator how to run the G1 bottle handover on robot 222 (`pc2_222`).
The robot hands drink bottles to people. An LLM agent relays the operator's requests as skills.

The page covers:

- the install on PC2,
- the start order,
- the console keys,
- stop, resume and the failure paths,
- scoring trials,
- two checks that need no robot motion.

It does not cover the design. For the design, see `docs/superpowers/specs/2026-12-17-g1-bottle-handover-skill-design.md`.

Terms:

- **SONIC** is the robot's whole-body controller. Its program on PC2 is called the **deploy**.
- **Console** is the key console. It is the only process that sends packets to the deploy.
- **Module** is the DimOS module `BottleHandover`. It plans the motion and sends frames to the console.
- **Engage** means start SONIC control in the planner. Only the human does it, with the console key `e`.
- **Case** is the box that holds the bottle in front of the robot. It is put in place by hand.
- **READY** is the state with the arm raised, waiting for the first trial.

The human starts and ends SONIC, engages, and accepts the module run. No skill can do any of this.

## What runs where

| Process | Machine | Port |
|---|---|---|
| SONIC deploy | PC2 (222) | listens on 5556 (commands from the console), publishes feedback on 5557 |
| Camera (`composed_camera`) | PC2 (222) | 5555 |
| Key console (`console_loop.sh`) | PC2 (222), in tmux | binds 5556 |
| Module, agent and MCP server (`dimos run unitree-g1-bottle-handover-agentic`) | PC2 (222) | MCP server on 9990 (`McpServerConfig.port`) |
| `dimos humancli` | PC2 (222) | none |
| Policy server | workstation `192.168.0.62` | 5571 |
| VLM server (`qwen3-vl-4b`) | workstation `192.168.0.62` | 8301 |
| LLM provider | outside | the base URL in PC2's `.env` |

The policy server and the VLM server are shared with the event setup. Do not start robot work until the event no longer needs them.

## Preflight

Do all of this before you start anything.

1. The robot is supported by the gantry or by a rope. The arm moves with the robot standing. Do not run it free-standing.
2. The case-removal rule. The case comes in after the arm is raised. It must be gone before the arm is lowered. The code cannot see the case. The agent can misread you and lower too early, so say "the case is gone" only when it is gone.
3. Know the `h` key. If the module dies, the arm goes down by itself after 60 s. With the case still in place, that is a risk. `h` holds the arm with no time limit. Press it at once when the case is still there. `l` then lowers the arm.
4. Port 5556 is free. Only one console may bind it. If the console exits with code 2, something else uses the port (see Troubleshooting).
5. The policy server and the VLM server on the workstation run, and the event setup does not need them.
6. The user is at the SONIC deploy terminal. SONIC is ended only with `O` there.

## Install on PC2

Use the new folder `~/jihun/dimos-handover`. Never change an existing folder on PC2.

On the workstation, from this checkout:

```bash
PC2_DANCE_DIR=jihun/dimos-handover docker/g1-demo/pc2-dance.sh deploy pc2_222
```

The `deploy` subcommand copies the checkout to `~/jihun/dimos-handover` on PC2 and runs `uv sync`. It then imports the dance blueprint as its own check.

Then check the handover code on PC2:

```bash
ssh pc2_222 'cd ~/jihun/dimos-handover && .venv/bin/python -c "import dimos.robot.unitree.g1.blueprints.agentic.unitree_g1_bottle_handover_agentic"'
```

Load both ready-pose files. They are in `dimos/robot/unitree/g1/handover/data/`:

```bash
ssh pc2_222 'cd ~/jihun/dimos-handover && .venv/bin/python -c "
from pathlib import Path
from dimos.robot.unitree.g1.handover.loop_motion import load_ready_pose
d = Path(\"dimos/robot/unitree/g1/handover/data\")
for name in (\"ready_pose_261026_candA.npz\", \"ready_pose_261020_ep76.npz\"):
    load_ready_pose(d / name)
    print(\"loaded\", name)
"'
```

Both lines `loaded ...` must print. The console uses `ready_pose_261026_candA.npz`.

LLM access on PC2. Put the provider base URL and the key in the `.env` file in `~/jihun/dimos-handover` on PC2:

```
OPENAI_BASE_URL=<provider base URL>
OPENAI_API_KEY=<key>
```

Never write the key into this page, into a script, or into a shell history. Set the file mode to `600`.

TODO(user): the `uv sync` of `deploy` installs the extras `agents`, `web` and `sonic-feedback`. Check on PC2 that `import dimos.robot.unitree.g1.handover.console` and `import dimos.robot.unitree.g1.handover.module` work. If an import fails for a missing package, name the extra to add. This page does not know it.

## Start order

Use one tmux session on PC2 for the console. The deploy and the camera may run in the existing `g1-handover` tmux session that `/home/jihun/aix-1223/222-bottle/handover_panes.sh` makes (panes `T0` and `T1`). Type each command; press Enter only in this order.

1. **Deploy (T1 of `handover_panes.sh`).** Start the SONIC deploy on PC2. The command is the T1 line of the script:

   ```bash
   ssh -t pc2_222 'cd ~/GR00T-WholeBodyControl-deploy-20261027/gear_sonic_deploy && { conda deactivate 2>/dev/null; source scripts/setup_env.sh; export LD_PRELOAD=$PWD/thirdparty/unitree_sdk2/thirdparty/lib/aarch64/libddsc.so:$PWD/thirdparty/unitree_sdk2/thirdparty/lib/aarch64/libddscxx.so; just run g1_deploy_onnx_ref enP8p1s0 policy/sonic_v1_1/model_decoder.onnx reference/example/ --obs-config policy/sonic_v1_1/observation_config.yaml --encoder-file policy/sonic_v1_1/model_encoder.onnx --planner-file planner/target_vel/V2/planner_sonic.onnx --input-type zmq_manager --output-type all --zmq-host localhost --harness-planner-hold; }'
   ```

   The user starts it and waits until it has initialised.

2. **Camera (T0 of `handover_panes.sh`).**

   ```bash
   ssh -t pc2_222 'cd ~/GR00T-WholeBodyControl && .venv_camera/bin/python -u -m gear_sonic.camera.composed_camera --ego-view-camera realsense --realsense-enable-depth --port 5555'
   ```

3. **Console, in tmux, through the restart loop.** On PC2, in a new tmux pane:

   ```bash
   cd ~/jihun/dimos-handover
   PYTHON=.venv/bin/python dimos/robot/unitree/g1/handover/console_loop.sh \
     --session-dir ~/jihun/dimos-handover/sessions/handover-$(date +%m%d-%H%M)
   ```

   The folder after `--session-dir` is the session folder. The console and the module write trial files there. Use a new folder for each session. Keep this pane in the foreground: it takes the keys.

   Other console options: `--slow` (default 4), `--countdown` (default 60 s), `--deploy`, `--feedback`, `--runtime-dir`, `--listen-only`, `--restart`. Normally use none of them. `--restart` is set by the loop itself.

   Environment of `console_loop.sh`: `PYTHON` (default `python3`), `CONSOLE_LOOP_RESET_S` (default 60), `CONSOLE_LOOP_MAX` (default 3).

4. **Engage: press `e` in the console.** The console sends the engage command once. The robot stands in the planner. Wait for a console status line that starts with `[planner engaged]`.

5. **Module and agent.** In another PC2 pane:

   ```bash
   cd ~/jihun/dimos-handover
   .venv/bin/python -m dimos.cli.entry --viewer none run unitree-g1-bottle-handover-agentic
   ```

6. **Accept: press `a` in the console.** The console accepts the newest waiting module run. You see `session ... accepted`. The module learns the session folder from the console.

7. **Talk to the agent.** In a third PC2 pane: `.venv/bin/python -m dimos.cli.entry humancli`.

If the console shows `e refused: the console restarted less than 5.5 s ago`, wait for 5.5 s and press `e` again. While an engage waits for its confirmation (up to 5 s), `e` is refused: `e refused: an engage is outstanding`. If the planner is not confirmed after 5 s, the console shows a fault; the retry is `e`, `e` again within 3 s, then the word `restarted`.

## Talking to the agent

Type short requests in `dimos humancli`. The agent calls one skill for each request. The three motion requests are separate:

1. "Raise the arm."
2. "Hand over N bottles." Do this only after the arm is ready and the case and bottle are in place.
3. "The case is gone, please finish." This lowers the arm.

A tool update is a report. It never allows a motion. After an update, the agent waits for your next request.

Skills:

| Skill | What it does |
|---|---|
| `prepare_bottle_handover()` | Takes over from the planner and raises the right arm to READY. Returns at once; a tool update gives the `ready_id`. |
| `start_bottle_handover(count, ready_id)` | Runs `count` trials from READY. Each trial counts, also one that a stop ends. A stop ends the count. |
| `confirm_bottle_taken(trial_id)` | Use it when you say the person took the bottle and the arm did not feel it. |
| `stop_bottle_handover()` | Asks the console to stop the robot at once. Always allowed. The reply says `Stop sent ...; not confirmed yet`. The stop is confirmed only by the update that gives a `freeze_id`. Until then, `SPACE` is the sure stop. If the reply says `Stop NOT applied`, the console does not hold this module run (before key `a`, or after a retire): only `SPACE` stops then. |
| `resume_bottle_handover(freeze_id)` | Clears a stop or a guard freeze. After a stop in a trial the arm goes to READY and stays. More trials need a new start. |
| `finish_bottle_handover(ready_id)` | Lowers the arm and gives the robot back to the SONIC planner. Only after you say the case is gone. |
| `bottle_handover_status(probe=False)` | Shows the state as JSON. With `probe=true` it also asks the policy server for its model and the VLM one question on the newest camera frame. No motion. |

The ids (`ready_id`, `trial_id`, `freeze_id`) come from the newest tool update. An old id is refused.

After you restart the agent, the first request is `bottle_handover_status()`.

Order of one session: raise, put the case and bottle in place, start N trials, take the case away, say "the case is gone", the agent lowers the arm.

## Console keys and typed words

The console reads single keys. There is no Enter, except for typed words.

| Key | Effect |
|---|---|
| `SPACE` | Stop now. The console holds and sends the last packet again. Each press latches a freeze with a new `freeze_id`, also over a latched freeze; an older `freeze_id` no longer resumes. Always works, also while a word is typed. |
| `e` | Engage. Refused while the deploy is already in the planner, while an engage waits for its confirmation, and for 5.5 s after a console restart. After a deploy restart see the word `restarted`. |
| `a` | Accept the newest waiting module run. Refused for 5.5 s after a console restart. A new run is accepted only in confirmed PLANNER or before the first engage. |
| `l` | In a recovery: go on now (lower the arm, then the hand-back to the planner). It always prints a line: `lowering now`, or why nothing lowers (`l ignored: ...`, `l refused: ...`). After `PLANNER is not confirmed ...: no PLANNER command is sent; l measures the hold again` (only in a recovery, only after the 2 s switch deadline): `l` measures the hold again. Ignored when `SPACE` comes in the same tick (`l ignored: SPACE in the same tick`): press `l` again. |
| `+` | In a recovery, before the lowering starts: add 60 s (the `--countdown` value) to the countdown. Refused while the arm lowers (`+ refused: the lowering runs; SPACE stops`). |
| `h` | In a recovery, before the lowering starts: hold with no time limit. `l` lowers later. `h` does not stop a lowering: it is refused then (`h refused: the lowering runs; SPACE stops`). Use `SPACE` to stop. |
| `s` | Score the oldest trial without a verdict: success. |
| `1` to `8` | Score it as a failure with a reason (see below). |
| `q` or Ctrl-C | Quit. See below. |

Typed words (type the word, then Enter; Esc cancels; a word times out after 20 s; SPACE still stops):

| Word | When |
|---|---|
| `restarted` | After the deploy was restarted, or after an engage that was not confirmed in 5 s. Press `e`, then `e` again within 3 s, then type `restarted`. It confirms that SONIC was started again. |
| `yes` | To confirm `q` when the robot may be in POSE. |

`q` quits at once only in confirmed PLANNER with no module frame asking for POSE. Otherwise the console asks for `yes`. It refuses while a switch is pending. After an approved quit the console executes no frame and no switch.

Failure reasons for the keys `1` to `8`:

1. did not reach the object
2. grasp failed / missed
3. dropped the object
4. wrong object / target
5. collision (table, knocked over)
6. stalled / froze
7. safety stop (watchdog)
8. other

## Stop and resume

- **Stop.** Press `SPACE` in the console, or ask the agent to stop. The robot holds when the console shows `FROZEN` (the agent then gets the `freeze_id`). When you need a sure stop, press `SPACE` yourself. The stop is not an emergency stop: SONIC keeps control of the motors. `SPACE` wins over a resume that was asked before it: the resume is void and the new `freeze_id` is needed. The agent's stop works only while the console holds the module run (see `Stop NOT applied`).
- **Resume.** Ask the agent to resume. It calls `resume_bottle_handover(freeze_id)` with the newest `freeze_id`. A freeze caused by a guard (old telemetry, camera, policy) also needs its cause gone. After a stop in a trial the arm goes to READY and stays. Start more trials with a new request. One exception to "nothing late moves the robot": a resume that reaches the console late can still let one waiting step (at most one small step) run; a `SPACE` after it makes it void.

## If the DimOS program dies

The console notices when it has had no message from the module for 1 s. A console that itself stalled for more than 1 s does the same at its next tick, also when the module is alive. It prints `CONSOLE STALLED for N s: holding; the countdown starts again`, and the 60 s count from its return. A lowering that was in progress stops and waits for the same 60 s. A hand-back that had not yet commanded the planner is dropped and starts again after the 60 s or with `l`. Then:

1. The console keeps sending the last packet. Nothing moves.
2. It prints: remove the case; the arm goes down in N s.
3. After 60 s from the last valid message it lowers the arm, slowly (4 times slower than normal). Before that, you may press:
   - `l` to lower now,
   - `+` for 60 s more,
   - `h` to hold with no limit.
4. If a stop was latched (`SPACE`, or a stop from the agent), nothing moves by itself. The console prints `stopped: no automatic lowering; l goes on` once, prints no countdown, holds, and waits for `l`.
5. When the hand-back to the planner is confirmed, the console keeps sending the measured hold until you end SONIC with `O`.
6. To work again: start the module again (Start order, step 5) and press `a` for the new run. A module that is still alive makes a new run by itself: press `a` when the console shows that it waits.

Remove the case within the countdown, or press `h`.

## If the console dies

`console_loop.sh` starts the console again after an abnormal exit. It waits 0.2 s and passes `--restart`. It restarts at most 3 times in a row. A run longer than 60 s resets the count. After 3 restarts it gives up.

Exit code 0 (a normal quit) ends the loop. Exit codes 2 and 3 end it too (see Troubleshooting).

While the console is dead nothing sends. The deploy keeps the last token. The module sees no status for 0.5 s, freezes and reports. After the restart:

1. Wait 5.5 s. `e` and `a` are refused before that.
2. Press `a`. The console accepts the same module run as a human freeze.
3. Ask the agent to resume (`resume_bottle_handover(freeze_id)`).

If the console and the module are both dead, the deploy keeps the last token with no alarm. An open switch can end in damping after 5 s. The way back: remove the case, support the robot, press `O` in the deploy terminal.

## End

1. Remove the case.
2. Tell the agent the case is gone. It calls `finish_bottle_handover(ready_id)`. A tool update says when the arm is down and the planner is confirmed.
3. In the SONIC deploy terminal press `O`. SONIC is ended only with `O`. The user starts SONIC and ends it; no skill, key or script does.
4. Quit the console (`q`) and stop the module (`dimos stop`) after SONIC has ended.

## Scoring trials

Score each trial in the console after you see its result:

- `s` for a success,
- `1` to `8` for a failure with its reason.

One key scores the oldest reserved trial that has no verdict. The console waits up to 10 s for the trial's files. If they do not come, a failure is written as "no record", and `s` is refused. The verdicts go to `results.jsonl` in the session folder.

Pass rules (user): the DimOS integration test is 5 bottle positions x 2 trials. It passes with at least 8 of 10.

## Checks without motion (steps for the user)

Do these before the first robot run. They need the user's OK and the event setup must be free. Nothing in them moves the robot. The agent that wrote this page does not run them.

### Check (a): listen only, before engage

1. Start the camera (Start order, step 2). The SONIC deploy may run, but do not engage.
2. Start the console with `--listen-only`:

   ```bash
   PYTHON=.venv/bin/python dimos/robot/unitree/g1/handover/console_loop.sh \
     --session-dir ~/jihun/dimos-handover/sessions/check-a --listen-only
   ```

   It sends nothing. It prints feedback lines and relay lines.
3. Start the module (Start order, step 5) and `dimos humancli`. Do not press `a`: a listen-only console accepts nothing and publishes no status. The probe works without an accepted run.
4. Ask the agent for `bottle_handover_status(probe=true)`.

Pass when the `probe` part of the answer shows:

- `served_model` equal to the configured checkpoint (the policy server's `info`),
- `camera_age_s` under 0.5,
- one VLM answer under `vlm` (`outcome`, `reason`, `answers`). If `vlm` says `no camera frame from 127.0.0.1:5555`, the check fails.

Do not ask for a prewarm here. It needs fresh state from the deploy. Nothing is sent.

### Check (b): sending mode, engaged

1. Stop the listen-only console (`q`). Start it again without `--listen-only`, with a new `--session-dir`.
2. Press `e`. Wait for the planner. The robot stands in the planner.
3. Press `a` for the module run.
4. Pass when:
   - the telemetry is fresh and compatible (the agent's `bottle_handover_status()` shows no fault),
   - the module runs one policy prewarm and reports it (an event "policy warm-up answered (served model ...)"),
   - only hold frames are sent, and the robot stands in the planner.
5. The user ends with `O` in the deploy terminal.

Do not ask the agent to raise the arm in this check.

## Residual delivery risk

The deploy is not changed. Two cases cannot be excluded from outside:

- A planner hold that the deploy processes more than 4 s after it was sent. It would have left the deploy's 5 s history.
- A PLANNER start in which no hold arrives at all. The deploy then starts the planner with the upper-body override off and its default hand targets.

The native runner has the same exposure. The simulation checks planner packets delayed by 0.5 s and all packets dropped. A delay over 4 s is not simulated. It stays a named risk. The robot stays supported during every run for this reason.

Measured in the simulation (2026-12-21), at a hand-back:

- Planner holds delayed by 0.5 s: the fingers move 0.57-0.64 rad.
- All planner holds dropped: the fingers move 1.73 rad.
- The arm moves 0.11-0.13 rad in both cases. A normal hand-back moves it the same.

The user accepted this risk for this scope (2026-12-21). Mitigation as used:

- In the normal flow the hand-back comes after the bottle has been given.
- Console and deploy talk over loopback on the same computer.

Wrist events at the POSE entry and during the raise (the deploy is not changed). Measured in the simulation (2026-12-22). After startup the planner standing posture is one of two, about 50/50: A (right wrist roll about +0.24) or B (about -0.2).

- No-raise swing. With a constant token and no raise, the deploy's own policy can move the right wrist from posture A toward -0.25: 0.31-0.50 rad at 1.2-1.8 rad/s. Seen in 3 simulation cases.
- It does not always start right after the POSE entry. In one case it started 3.0 s into the hold.
- It was not seen in 13 POSE entries in the original loop's recordings on robot 222 (at most 0.061 rad, 0.36 rad/s).
- Fast roll during the raise. When the raise starts from posture B, the right wrist roll moves 0.60-0.65 rad at 3.8-4.3 rad/s about 0.6 s into the raise. From posture A the raise is slow (0.75-1.14 rad/s).
- The original loop on robot 222 shows the fast roll too (two recordings from posture B: 3.49 and 2.85 rad/s; seven from posture A: 1.66-1.84 rad/s). The cause is inferred, not tested.
- The raise starts 0.03 s after the POSE confirmation. The original waited 1.1 s in the simulation and 2-24 s on the robot (a human pressed Enter). This does not change the fast roll. A wait before the raise is an open option.

The user accepted this risk for this scope (2026-12-22).

**Warning:** keep people and the bottle clear of the right hand at engage and during the raise. Without a raise the right wrist can turn about 0.5 rad, up to 3 s or more after the POSE entry. During the raise it can turn about 0.6 rad at about 4 rad/s. Check this first in the robot test: watch the right wrist at the POSE entry and during the raise, with the robot supported, before any trial.

## Troubleshooting

| What you see | Cause and action |
|---|---|
| `console_loop: the console exited with code 2 ... not restarting` | Port 5556 is in use. Another console, or the old deploy link, holds it. Find the process (`ss -ltnp \| grep 5556`), end it and start the loop again. The loop does not retry. |
| Exit code 3 | Another console holds the relay lock (the folder from `--runtime-dir`, default `$XDG_RUNTIME_DIR/dimos-g1-handover`). Quit the other console, then start again. |
| `console_loop: ... 3 restarts in a row: giving up` | The console crashed 3 times. Read the pane and `console_events.jsonl` in the session folder. Fix the cause, then start the loop again. |
| `No camera frame from 127.0.0.1:5555. Nothing started.` | The camera process (T0) is not running or not publishing on 5555. Start it. Then ask for `prepare` again. |
| `The policy warm-up has not answered yet (...). Nothing started.` | The module has not had an answer from the policy server on `192.168.0.62:5571`. Check that the server runs and the network works. The module retries. Ask for `prepare` again later. |
| `The policy server serves '...', not the checkpoint '...'. Nothing started.` | The server runs another model. Start the right one. |
| `SONIC control is not engaged ...` | Press `e` in the console. |
| `No fresh, compatible deploy telemetry. Nothing started.` | The deploy feedback on 5557 is old or does not fit. Check the deploy terminal. |
| `a: no module session waits` | The module is not running or has not sent its hello. Start it (Start order, step 5). |
| `a refused: the deploy restarted; engage first` | The deploy was restarted. Press `e`, press `e` again within 3 s, type `restarted`, then press `a`. |
| `e refused: the deploy is in control and not in PLANNER` | Another sender holds the deploy in POSE. Find it before you go on. |
| `e refused: an engage is outstanding (PLANNER not confirmed yet)` | An engage was sent less than 5 s ago. Wait for `[planner engaged]` or for the fault. After the fault: `e`, `e` again within 3 s, type `restarted`. |
| `frame N held: ...` or `lowering held: the deploy's echoed token is behind the last pose packet` | The deploy has not followed the console's last pose packet yet (more than 0.10 behind, or no echo). The console repeats the last packet and goes on by itself when the echo follows. A frame that waits over 1 s is refused (next row). The lowering of a recovery waits with no limit: no key lowers blind. If `lowering held` stays, check the deploy terminal; the way back is: case out, support the robot, `O` in the deploy terminal. |
| Fault `frame N refused: the deploy's echoed token stayed behind the last pose packet for 1 s`, `... no fresh deploy telemetry for 1 s` or `... it waited N s (limit 1 s)` | A frame waited over 1 s at the console (for the deploy, for a POSE confirmation, or over a short stall of the console). An old frame is never executed, also when the deploy answers again. It was dropped; the robot holds (guard freeze). Check the deploy terminal, then ask the agent to resume. If it comes again, the deploy does not take the packets: remove the case, support the robot, press `O` in the deploy terminal. |
| Fault `frame N refused: token slew: ...` | A module frame was more than 0.05 from the last pose packet sent. Nothing was sent; the robot holds (guard freeze). Ask the agent to resume. If it comes again, stop and report it. |
| Fault `... POSE switch without a usable token echo from the deploy` | The deploy feedback has no valid token. The take-over was refused; the robot stays in the planner. While the deploy is in the planner, every pose packet of the console carries the token that the deploy reports; with no valid token the console sends no pose packet. Check the deploy terminal. |
| Fault `... hand-back refused: the hold disagrees with the joints measured now` | The arm moved more than 0.05 rad between the measurement and the hand-back. The robot holds in POSE. Ask the agent to resume; it measures again. |
| `PLANNER is not confirmed and the hold disagrees with the joints ...` | The hand-back to the planner was commanded and is not confirmed after 2 s, and the arm is more than 0.05 rad from the hold (or the console stalled and no hold is left). No command goes out, and nothing is retried by itself: also not when the arm comes back to the hold, and also not under `SPACE`. With a live module the line ends `POSE is held; resume sends a new hand-back`: the robot holds in POSE (guard freeze); ask the agent to resume. In a recovery the line ends `l measures the hold again`: press `l`; the console measures a new hold after 5 s and commands again. If the planner confirms late, the console takes it (`PLANNER confirmed`). |
| `... the console only holds ...; way back: case out, O` | The console cannot lower the arm from here: it has no snapshot of the module, the arm's place on its path is not known, or a restarted console found the deploy in POSE with no module run to accept. `l` is refused. If a module run of before waits, press `a`. Else: remove the case, support the robot, press `O` in the deploy terminal. |
| Freeze `invalid policy result: the policy server serves ..., not the checkpoint ...`, or a reply `The policy server serves ..., not the checkpoint ...` | The policy server does not serve the configured checkpoint. No action of it is used; prepare, start and resume are refused. Start the right checkpoint on the server. The module checks again by itself every 2 s; then ask the agent to resume (the arm goes to READY). A policy answer is also not used when the inference and the identity check together took more than 1 s, or when its camera frame is more than 1 s old at the moment the module takes it (`policy result not used: ...`): `first chunk inference failed`, or the trial ends. An answer that came and is wrong (values that are not finite, a wrong shape, an error reply of the server) freezes the trial: `invalid policy result: malformed policy reply: ...`. Only a missing answer is a failed request. After every freeze that the policy caused (`first chunk inference failed`, `invalid policy result ...`), start and resume are refused until a new warm-up answers with the right checkpoint. |
| `The guard freeze's cause is not gone: ...` and the arm is up | The agent cannot resume while the cause stays (for example a dead camera). To lower the arm: stop the DimOS program. The console lowers the arm after its countdown, or at once with `l`. |
| `The key console does not know the deploy's mode yet ... Nothing done.` | The console was restarted and has no usable deploy feedback yet, or it is not engaged. The resume was not applied and nothing was decided. Wait until the console status shows `planner` or `pose`, then ask the agent to resume again. |
| After a console restart you pressed `e`, and `a` says `a: no module session waits` or `a refused: ...` | An engage ends the take-over of the module run that the old console had. The module's next hello (within 1 s) waits as a new run: press `a` in confirmed PLANNER. |
| Fault `deploy restarted (feedback index went back): engage again`, and then `e` says `e: already engaged (PLANNER)` or `e refused: the deploy is in control ...` | The deploy was started again and already publishes its state. The console does not take its mode from this feedback, and `e` needs 3 s without feedback. Reset in the deploy terminal: stop the deploy (`O`), wait 3 s, start it again (Start order, step 1). Then in the console: `e`, `e` again within 3 s, type `restarted`, then `a`. Until then the console sends nothing and a resume is refused (`... does not know the deploy's mode yet`). |
| Fault `no hold agreement in 10 s: POSE is held` | The hand-back sent its hold, and for 10 s the arm did not agree with it (0.05 rad) or the deploy feedback was stale. No planner command went out. The robot holds in POSE. With a live module: ask the agent to resume. In a recovery: press `l`. |
| `CONSOLE STALLED for 0.0N s: holding`, or `SPACE before the mode command: the command was not written` | The console was more than 60 ms late between the decision of a tick and a write to the deploy. It wrote nothing late: the packet, the hold or the mode command of that tick was not sent, and a switch whose command was not sent did not start. The console decides again on the next tick. A recovery countdown starts again (`l` goes on at once). The `SPACE` line: `SPACE` came right before a mode command, and the stop follows on the next tick. The same line comes with no stop when a long paste filled the key buffer right before a mode command (the console cannot tell whether a `SPACE` is behind it): the command is decided again on the next tick. Do not paste text into the console. If the line comes again and again, the console host is too busy: stop and report it. |
| `KEYBOARD LOST: stop key put in` | The console cannot read its terminal any more (the terminal or the ssh session closed). It put the stop key in itself, as if you pressed SPACE, and reads no more keys. The arm stays where it is, and a lowering in progress stops and is not continued. The way back: remove the case, support the robot, press `O` in the SONIC terminal. The old console cannot read `q` and still holds its lock: stop it with `pkill -f console_loop.sh; pkill -f handover.console`, then start the console again in a terminal that stays open. |
| Freeze `module: frame N not sent within 60 ms of its decision` or `module: module fault: ...`, and `module_fault` in the handover status is not `null` | The module was too late to send a frame, or its control loop met an error. The frame was not sent; the robot holds (guard freeze). Ask the agent for the handover status and to resume. `module_fault` and the DimOS log name the error. If it comes again, stop and report it. |
