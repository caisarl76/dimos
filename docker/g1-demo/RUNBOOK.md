# G1 demo runbook (docker compose)

Everything runs from this directory on the demo workstation. Steps 1 to 3 are checks; 4 onward is
the demo. The robots are driven from the tmux panes that `demo.sh up` opens; every pane has its
command typed, not run: press Enter in the order given. Nothing here needs a dimos checkout:
the bundle is `compose.yaml`, `compose.demo.yaml`, `demo.sh`, `.env`, `volo/deploy/g1-loop/compose.yaml`
and the two loaded images (`dimos-g1-demo`, `volo-g1-workstation:g1-loop-final-20261028`).

## 0. New workstation, once

`.env` next to the compose files (compose and `demo.sh` both read it):

```
VOLO_DIR=./volo
PC2_SSH_HOST=unitree@192.168.0.223
PC2_222_SSH_HOST=unitree@192.168.0.222
SONIC_ENCODER=<path>/models--nvidia--GEAR-SONIC/snapshots/9c0ff22b4ffec27c5392e8e284eb2f2df7a5b4e2/sonic_v1_1/model_encoder.onnx
GEAR_SONIC_G1_DIR=<path>/g1
WORKSTATION_IP=<this machine's address on the robot network>
SSH_DIR=<path>/ssh
```

`WORKSTATION_IP` goes into 222's loop profile (`policy_host`) and the loop's VLM URL: the harness on
222 finds the policy and VLM servers through it; `demo.sh` refuses to start without it (no default). `SSH_DIR` is needed when `id -u` is not 1000: the
containers run as uid 1000 and cannot read another user's `~/.ssh`, which shows up as the tunnel
restarting with "Host key verification failed". Make the copy once:

```
sudo install -d -o 1000 -g 1000 -m 700 <path>/ssh
sudo install -o 1000 -g 1000 -m 600 ~/.ssh/id_rsa <path>/ssh/id_rsa      # the key the robots accept
ssh-keyscan 192.168.0.223 192.168.0.222 | sudo tee <path>/ssh/known_hosts >/dev/null
sudo chown 1000:1000 <path>/ssh/known_hosts
```

## 1. Clean slate

```
./demo.sh down
```

## 2. Verify files, ssh copy, images

```
grep -c SSH_DIR compose.yaml                                   # 2
grep -E 'WORKSTATION_IP|SSH_DIR|SSH_HOST' .env
sudo ls -la "$(sed -n 's/^SSH_DIR=//p' .env)"                  # drwx------ 1000, id_rsa 600, known_hosts non-empty
docker images | grep -E 'dimos-g1-demo|volo-g1-workstation'
docker compose -f compose.demo.yaml --profile workstation config --services   # tunnel dimos policy vlm
```

## 3. The tunnel's ssh, exactly as the container runs it

```
docker compose -f compose.demo.yaml run --rm --entrypoint ssh tunnel -o BatchMode=yes unitree@192.168.0.223 true && echo tunnel-ssh-ok
```

"Host key verification failed": pc2 is missing from the mounted `known_hosts` (or the directory is
unreadable, see step 0). "Permission denied (publickey)": wrong key file in the copy.

## 4. GPU servers and the panes

```
./demo.sh up
```

Starts policy and vlm, makes sure tunnel and dimos are stopped, opens tmux session `g1-demo`.
Window `ws` follows the server logs: wait for `ready on port 5571` (about 14 min from a cold disk).
`up` refuses while the session exists: attach to it or `demo.sh down` first.

## 5. Window 223, pane order

- `ctrl`: pc2's sudo password, clock check, guarded controller. Wait for the stance.
- `planner`: idle planner preview, then start; when it confirms and exits, the same line brings
  tunnel and dimos up. Check: `docker compose -f compose.demo.yaml ps tunnel` says Up and stays Up.
- `log`: wait until the blueprint lists its MCP tools (about a minute).
- `test`: one natural invite gesture with its line.
- `greeter`: the show. Ctrl-C ends it; the running gesture finishes.

"SONIC is not in confirmed planner idle": the controller is not attached through the tunnel, the
planner pane did not complete, or the test came within the first minute. Which one:

```
docker compose -f compose.demo.yaml logs --tail 20 tunnel
docker compose -f compose.demo.yaml exec dimos python -c "from dimos.porcelain.dimos import Dimos; a=Dimos.connect(); s=a.SonicExecutionModule.get_status(); print({k: s[k] for k in ('state','subscriptions_ready','feedback_fresh','feedback_age_s','ready','error')}); f=a.SonicExecutionModule.get_feedback(); print(None if f is None else f.reference_guard); a.stop()"
```

`subscriptions_ready` false or `feedback_fresh` false: tunnel or controller. Both true with
`planner_confirmed` false or `armed` true: redo the planner pane (step 7's note).

"stream did not arm (tick deadline missed); control returned to the planner": the blueprint's own
streaming loop (in the dimos container) stalled for more than 100 ms while arming, and the session
aborted itself; pc2 stays in planner idle. Every journal event is fsynced from that loop, and the
journal lives in the `dimos-state` volume: a Docker data root on an HDD that the policy server is
loading from at the same time, or CPU starvation while the GPU servers start, both do it. Wait for
`ready on port 5571` and a quiet box, then press Enter on the test pane again. If it recurs on an
idle box: `docker info --format '{{.DockerRootDir}}'`, `cat /proc/loadavg`, `docker stats --no-stream`.

## 6. Window 222, pane order

- `T0`: RealSense camera server on :5555. Leave it running.
- `T1`: SONIC deploy with planner hold. Wait for `Init Done`.
- Before `T2`, warm the policy server from 222 (the harness gives its first request 10 s, once;
  a cold server misses that). Talks only to the server, nothing reaches the robot:

  ```
  ssh unitree@192.168.0.222 'cd ~/GR00T-WholeBodyControl-loop-20261026 && PYTHONPATH=$PWD ~/GR00T-WholeBodyControl-harness-20261022/venv/bin/python -c "import numpy as np, time; from gear_sonic.utils.inference.lerobot_sonic_policy import LeRobotSonicPolicyClient as C; c=C(\"<WORKSTATION_IP>\", 5571, 30000); t=time.monotonic(); a,m=c.get_action({\"lerobot\":{\"state\":np.zeros(28,np.float32),\"image\":np.zeros((480,640,3),np.uint8),\"task\":\"probe\"}}); print(\"warm\", round(time.monotonic()-t,2), \"s\", m)"'
  ```

  Prints `warm <seconds> {...}`; run it until the time is well under 10 s.
- `T2`: prints `policy_host: <WORKSTATION_IP>`, then the harness.
- `k`: waits for T2 to subscribe, sends `k` once, prints status: `controller_running: true`,
  `policy_ready: true`. Never twice; `k` is a toggle.
- `rec`: telemetry recorder.
- `T3`: the loop. "Policy prewarm unavailable": the harness has no policy (wrong `policy_host`,
  policy server not ready) or no camera frames (T0). "upright_check: APIConnectionError": the loop
  cannot reach the VLM at its `--vlm-base-url`: a pane opened before `WORKSTATION_IP` was set still
  carries the old address; the vlm container is not serving yet (`curl -s http://127.0.0.1:8301/v1/models`
  on the workstation lists `qwen3-vl-4b` when it is); or the workstation's firewall blocks 8301 and
  5571 from the robot network (`curl -s --max-time 5 http://<WORKSTATION_IP>:8301/v1/models` from 222;
  `sudo ufw allow from 192.168.0.0/24 to any port 8301 proto tcp`, same for 5571).
- `T4`: verdict console; silent until a trial ends.

The harness prewarms the policy exactly once: at its first camera frame it sends one request with a
10 s deadline, and `policy_ready` is whatever that request returned, for the life of that harness.
So anything wrong at that moment (no T0, wrong `policy_host`, server still loading, cold server,
firewall) leaves `policy_ready: false` even after the cause is fixed. Fix the cause, warm the server
(above), restart T2, then `k` once. A policy server restart invalidates the harness the same way.

## 7. Shutdown

```
docker compose -f compose.demo.yaml exec dimos dimos mcp call stop_arm   # wait for its tool update in the log pane
# 222 panes: Ctrl-C T3, rec, T2, T1, T0; 223 panes: Ctrl-C greeter, then the controller in ctrl
./demo.sh down
```

Only the policy server: `docker compose -f compose.demo.yaml --profile workstation stop policy`
(`up -d --no-build policy` brings it back).

If anything on pc2 is restarted mid-demo, the planner script needs pc2's port 5556 free, which the
tunnel holds: `docker compose -f compose.demo.yaml stop tunnel dimos`, then the planner pane again.

## 8. Known issues (demo of 2026-10-29)

- 223: gestures and voice were interrupted mid-execution. Both cross the network between the
  workstation and pc2 on every gesture: the ticks go through the ssh tunnel (`-R 5556`), the
  feedback comes back through it (`-L 5557`), pc2's guard releases to the planner when the
  reference goes stale, and each voice line is an ssh command to pc2. A link that stalls for more
  than about 100 ms cuts the motion; a stalled ssh cuts the line. Not fixed. Next time, measure
  first (`ping -i 0.2 192.168.0.223` during a gesture; `ss -ti dst 192.168.0.223` for retransmits;
  is the workstation on Wi-Fi?), then either put the workstation on the wired robot network or
  move the tick source onto pc2 so the link carries commands only.
- 222: unstable from the visual gap between the demo room and the training data. Out of scope here.

## 9. Dance on PC2

Recorded whole-body dances (`unitree-g1-sonic-dance`) through the stock SONIC deploy, all on the
robot's PC2 (224: `ssh pc2_1`). A person presses Play on a web page; the person at the PC2 terminal
engages SONIC control and stops the dance. No LLM agent. Commands are `docker/g1-demo/pc2-dance.sh`
in `~/dimos-dance` (copied there by `pc2-dance.sh deploy [ssh-host]` from the workstation;
`PC2_DANCE_DIR` changes the directory under the PC2 user's home).

On 224 the copy is `~/jihun/dimos-dance` and the dance kit is `~/jihun/dance-kit`
(deploy: `PC2_DANCE_DIR=jihun/dimos-dance docker/g1-demo/pc2-dance.sh deploy pc2_1`). The kit holds
`motion/{bad_hit,catch_long,wave_x3}.npz`; `music` and `music_helper` are links to `~/dance/kit`.
`~/dance/kit` and the event deploy are not changed. `wave_x3` (3 waves, `tool_make_wave_x3.py`) is
the gentle test motion and has no music.

`_dex3` motions (checked with closed fists at speed 1.0 only) need `--sonicmotionplayer.hand-pose=fist`
and speed 1.0, also on the robot with default hands. Otherwise Play is refused and nothing starts.

Rule: only a person starts or stops SONIC control (`engage`, `disengage`, at the PC2 terminal). The
page has no engage, disengage, pause or stop control.

Who can reach what: the page (port 7790) listens on every PC2 interface, so anyone on the network
who can reach it can press Play. MCP (port 9990: play, pause, return, stop) listens on PC2's
loopback only, so only a shell on PC2 can use it; the page forwards Play to it on PC2 itself.
Engage and disengage are not MCP tools: the operator runs them on PC2, over the DimOS RPC bus.

`pc2-dance.sh deploy --local DIR` does only the copy step into a local directory, to check what a
deploy would send (tracked files plus untracked files that git does not ignore).

Greeter and dance cannot run together: both use PC2's port 5556 for the reference stream. Stop the
greeter (`pc2-greeter.sh stop`) and its controller first.

Hardware results (224, 2026-12-14) and open items: fork issue #44
(<https://github.com/caisarl76/dimos/issues/44>).

### Start

1. Terminal 1, the stock deploy (`pc2-dance.sh run` prints this command too). Wait for `Init Done`.

   ```
   cd ~/GR00T-WholeBodyControl/gear_sonic_deploy && source scripts/setup_env.sh && export LD_PRELOAD="$(pwd)/thirdparty/unitree_sdk2/thirdparty/lib/aarch64/libddsc.so:$(pwd)/thirdparty/unitree_sdk2/thirdparty/lib/aarch64/libddscxx.so" && bash deploy.sh --cp policy/sonic_v1_1/model --obs-config policy/sonic_v1_1/observation_config.yaml --input-type zmq_manager --output-type zmq --zmq-host localhost real
   ```

2. Terminal 2: `~/dimos-dance/docker/g1-demo/pc2-dance.sh run --sonicmotionplayer.kit-dir=~/dance/kit`
   Wait for `Blueprint started` and `Dance page serving`. On 224, at the event (volume 100):

   ```
   cd ~/jihun/dimos-dance && docker/g1-demo/pc2-dance.sh run --sonicmotionplayer.kit-dir=~/jihun/dance-kit --sonicmotionplayer.music-volume=100
   ```

3. Terminal 3: `pc2-dance.sh engage`. The robot stands under SONIC's planner.
   Expected: `Engaged: sent 5/5, confirmed: the deploy reports planner control.`
4. Terminal 4, BEFORE the first Play: `pc2-dance.sh keys` (the key console, below). Wait for
   `READY: keys are live: p i q`. Keep it open and in front of the person who stops the dance.
5. On any machine on the network: open `http://<pc2-ip>:7790/` (224: `http://192.168.0.224:7790/`).
   Press `Play <name>`. A motion without a music file shows `(no music)` on its button and plays
   without music. The volume slider applies from the next Play. The volume is the robot speaker's
   own setting: it stays after the dance, and the greeter's voice uses it too.

Options for `run` (after the blueprint name; defaults in brackets):

| Option | Meaning |
|---|---|
| `--sonicmotionplayer.kit-dir=DIR` | dance kit: `motion/*.npz`, `music/`, `music_helper/` [`~/dance/kit`] |
| `--sonicmotionplayer.reference-port=N` | PUB the deploy reads commands and poses from, `tcp://*:N` [5556] |
| `--sonicmotionplayer.feedback-endpoint=URL` | the deploy's g1_debug feedback [`tcp://localhost:5557`] |
| `--sonicmotionplayer.music-volume=N` | speaker volume at start, 0 to 100 [30]; the page's volume slider changes it for the next play |
| `--sonicdancepage.port=N` | the page [7790] |
| `--mcpserver.port=N` | MCP, used by the page and the commands below [9990] |

### Show loop (PC2 terminal)

`pc2-dance.sh show <motion>[:<line>]...` is the show console. Use it in place of `keys` (step 4) and the page (step 5): it has the stop keys too. Each act is its voice line (`<lines-dir>/<line>.wav`, played to its end by `g1_audio.py`), then its dance with music, then (with `--after`) one motion without music: the robot answers the applause. The acts repeat in order from the first one. The acts start only when `s` is pressed; `t` (with `--step`) starts one step motion on its own. The console never engages, disengages or opens port 5556: start the deploy, the blueprint and `engage` first, as above.

```
cd ~/jihun/dimos-show && docker/g1-demo/pc2-dance.sh show bad_hit:12_dance_bad catch_long:13_dance_catch kiss_shake:15_dance_kiss --after wave_hello_mirror --closing closing_talk:14_closing --act-s 65 --lines-dir ~/jihun/show-lines
```

On 224 the show has its own folders, beside the dance's: the checkout `~/jihun/dimos-show` (deploy: `PC2_DANCE_DIR=jihun/dimos-show docker/g1-demo/pc2-dance.sh deploy pc2_1`), the kit `~/jihun/show-kit` (`motion/`: the three dances, `wave_x3` and the arm motions below; `music` and `music_helper` are links into `~/dance/kit`) and the lines `~/jihun/show-lines`. The blueprint for the show (terminal 2):

```
cd ~/jihun/dimos-show && docker/g1-demo/pc2-dance.sh run --sonicmotionplayer.kit-dir=~/jihun/show-kit --sonicmotionplayer.music-volume=100 --sonicmotionplayer.walk-enabled=true --sonicdancepage.host=127.0.0.1
```

`--sonicdancepage.host=127.0.0.1` keeps the dance page on PC2 itself. Without it anyone on the venue's network can start a dance from the page, also while the console waits and a person stands next to the robot.

Keep `bad_hit` first: only its line (`12_dance_bad`) starts with "안녕하세요"; the lines of the second and third dance do not (user, 2026-12-17).

Start of a motion: SONIC's planner stands the robot in another pose than the kit's start pose. The player reads the robot's joints from the deploy's `g1_debug` (`body_q`) and, during the 2 s hold before the motion, moves the commanded pose from the measured one to the start pose (smooth, 1.3 s, ended 0.3 s before the motion). The log line `Start pose: blend from the measured joints` gives the largest joint step. With a deploy that never sends `body_q` (log: `Start pose: commanded at once, no blend`) or with `--sonicmotionplayer.enter-blend=false` (no log line), the start pose is commanded at once as before. When a measured joint is more than 1.0 rad from the start pose, or when the deploy has not sent `body_q` for 0.5 s after it did before, the play is refused (`Cannot play ...: a measured joint is ... rad from the start pose`, `The SONIC deploy stopped reporting the joint positions`): the robot does not stand as the planner holds it, or the feedback is not as expected. Check first with `cd ~/jihun/dimos-show && .venv/bin/python ~/jihun/show-kit/check_start_pose.py` (read only: it prints the measured joints beside the start pose).

One act takes about 57 s with `bad_hit` or `catch_long` and about 62 s with `kiss_shake` (37.2 s, the longest dance): hence `--act-s 65`. In 300 s the show plays five acts.

`wave_hello_mirror` (both hands wave to the audience) and `closing_talk` are arm motions in the kit, built with the greeter motions (below). `ovation` (both hands rise beside the head) is a spare for `--after`.

| Key | What happens |
|---|---|
| `s` | start, or go on with the next act |
| `w` | wait: the running dance plays to its end, then nothing new starts (no `--after` motion either). The robot stands in SONIC's planner |
| `e` | end of the show: the running dance plays to its end, then the `--closing` motion plays while its line is heard. Then the console prints `THE SHOW IS OVER` and waits. While the loop waits, `e` plays the closing at once. While the show ends, `s` and a second `e` do nothing; `w`, `p` or `i` cancels the ending. SONIC still stands the robot: only the operator stops SONIC (`O` in the deploy terminal) |
| `p` | `pause_motion`, as in the key console; the loop then waits for `s` |
| `i` | `stop_motion`, as in the key console; the loop then waits for `s` |
| `8` `2` `4` `6` | walk forward, walk backward, turn left, turn right. Only while the loop waits, and only if the blueprint runs with `--sonicmotionplayer.walk-enabled=true`. A key is a switch: one short press starts the walk (0.40 m/s, 0.20 rad/s), the same key again (or any key that is not a walk key) stops it, another walk key changes the direction. Do not hold a key: a held key, or keys pressed fast, stop the walk, and a new walk starts only 1 s after the last walk key. A walk stops by itself after `--walk-max-s` (5 s); press the key again to go on |
| `5` or SPACE | stand (stop walking) at once |
| `t` | with `--step` (the `event` command has it): one step-in-place motion, without music or line. At once when the loop waits, else after the running act; the loop then goes on as before. Each press plays the next of the `--step` motions (`step_in_place`, then its mirror image). Each press counts: two presses play two steps. `w`, `p`, `i` or `e` (and `d` or `g` with `--greeter`) takes away the steps that have not started yet. A `t` typed before READY, or within 1 s of the last `t` (a held key), is dropped; with `--sync`, `t` is refused until the player has confirmed the console. The walk keys are refused while a step is asked for or plays |
| `d` `g` | with `--greeter` (the `event` command): choose the dances (`d`) or the greeter acts (`g`). The running act plays to its end, without the `--after` motion, and nothing new starts; `s` then starts the chosen acts from the first one |
| `q` or Ctrl-C | closes the console only; a running dance goes on to its end |

The loop also waits (it prints `WAITING (<why>); s goes on`) when a dance does not start, when a dance does not play to its end with `control returned to SONIC's planner` in its result (a failure, and also a stop with `i`), when no stop notice comes in 120 s, when the MCP stream is down, and when the show time is over. After `p`, press `i` before `s`. After `i`, wait for the `WAITING (... stopped at ...)` line, then press `s`. `w` then `s` during a dance: the show goes on with the next act, without the `--after` motion. If the reason says the operator must engage again, run `pc2-dance.sh engage`, then press `s`. A voice line that fails is printed and the dance still plays. `w` during a voice line: no dance starts, and the same act plays again after `s`.

| Option | Meaning [default] |
|---|---|
| `--duration-s N` | show time from the first `s`, waits included [300]. A new `s` after the end starts a new show |
| `--act-s N` | an act starts only if this much show time is left, so the show does not run over [50]. Set it to the longest line + dance + `--after` motion |
| `--after MOTION` | a motion without music after each act that ended clean. Not after `w`, `p`, `i` or `e` [none] |
| `--closing MOTION[:LINE]` | the motion and line of the `e` key [none: `e` only ends the show] |
| `--closing-delay-s N` | the closing line starts this long after its motion is accepted [1.5] |
| `--walk-max-s N` | a walk switched on with `8` `2` `4` `6` stops by itself after this long; over 0, at most 30 [5] |
| `--lines-dir DIR` | the folder of the 16 kHz mono wavs [`~/lines`] |
| `--voice-command CMD` | the robot's player [`~/miniconda3/envs/unitree/bin/python ~/g1_audio.py`] |
| `--voice-volume N` | 0..100 [100] |
| `--port N` | MCP port on 127.0.0.1 [9990] |

Walking (`walk-enabled`): start the blueprint with `--sonicmotionplayer.walk-enabled=true`. The same blueprint runs the show, the greeter acts and the walk: there is no need to start it again for walking (until the first walk key it sends the same bytes as without the option). Do not set `walk-burst-s` for the walk keys: with a burst shorter than 0.4 s the robot starts and stops and does not walk (seen on 224 with 0.1 s); the console then ends the walk and says so. The reply to a walk key shows the speed (`Walking forward at 0.4 m/s for up to 0.8 s`). A walk is refused while a dance runs, before `engage`, after a dance that did not end clean, and when the deploy's feedback has no heading. A dance (and `disengage`) is refused while the robot walks and for 2 s after it; `s` first makes the robot stand. Until the first walk key after an engage or a dance, the blueprint sends the same bytes as without `walk-enabled`. After a walk the robot holds the heading it has when it stops, until the next dance or engage. The first walk is refused if the robot's heading is more than 0.3 rad from the planner's reference heading (`--sonicmotionplayer.walk-heading-tol`). While a walk is on, the console repeats the walk call every 0.2 s and each call is in force for 0.8 s, never past `--walk-max-s` (the player keeps that limit too, also when the stop is lost). A repeat that comes after the last call ran out is refused, so a slow reply ends the walk: if the console or the blueprint dies while walking, the robot stands within 1 s. When the blueprint ends a walk itself (an engage, the deploy out of planner control, a safety check), the console's repeats are refused and it prints why: press the key again. The console runs on PC2, so a frozen ssh link does not stop it: the walk then ends at `--walk-max-s`. The speed is `--sonicmotionplayer.walk-speed` (0.10 to 0.40 m/s, default 0.40: the user's choice after the event, 2026-12-23; 0.30 ran at the event; `sonic_navigation` commissioned 0.10 to 0.20 on robot 222). The speeds are what is commanded, not what was measured. Keep the whole way of one walk clear, in the direction it goes (backward too): 0.40 m/s for `--walk-max-s` 5 s is 2.0 m (2 s: 0.8 m), plus the stop distance (not measured at 0.40 yet), so at least 3 m. An operator at the keys can stop it earlier; a frozen ssh link cannot. Follow the hardware test order in `docs/superpowers/specs/2026-12-16-g1-224-show-design.md` Robot 222 walks from its key console: `pc2-dance.sh keys --walk-max-s 2` with the same keys 8 2 4 6 5 SPACE (not during a motion; walk keys typed before READY are dropped; quitting the console stops a walk and waits for the stop) and `--sonicmotionplayer.walk-enabled=true` on its blueprint (first step: `--sonicmotionplayer.walk-burst-s=0.1 --sonicmotionplayer.walk-speed=0.10` on the blueprint and `--walk-max-s 0.1` on the console: one press is one 0.1 s burst).

The event in one console (224): the dances and the greeter acts, with the settings of the two commands on this page. `d` or `g` chooses, `s` starts. The greeter acts have no time limit: they go on until `w`, `d` or `e` (`e` there ends the loop without a closing). A new show always starts at the first act (`bad_hit`): after the show time, after `e`, and after `d` or `g`. `w` then `s` goes on with the next act. Options of `show` can follow, e.g. `--walk-max-s 3`; `SHOW_LINES_DIR` names another lines folder.

```
cd ~/jihun/dimos-show && docker/g1-demo/pc2-dance.sh event
```

All four terminals at once (224): one tmux window with four panes, each with its command typed but not run. Start it in a plain terminal, not inside another tmux (it refuses that). Press Enter in this order, and wait each time: 1 SONIC deploy, wait for `Init Done`; 2 blueprint, wait for both `Dance page serving` and `Blueprint started`; 3 engage, wait for `confirmed: the deploy reports planner control`; 4 event console, wait for `READY: keys are live`. Options go to the event console. The pane with `KEYS GO HERE` gets the keys; a mouse click or Ctrl-b and an arrow key chooses another one. The mouse does nothing else. To read older lines press Ctrl-b `[`, then Page Up and Page Down; the title says that keys do not work, and `q` ends it. Press `q` only while the title says so: in pane 4 it otherwise closes the console.

```
~/jihun/dimos-show/docker/g1-demo/pc2-dance.sh tmux --walk-max-s 2
```

When the ssh link drops, the panes go on running, and so does the show or the greeter loop. Keys pressed while the link hangs can be lost or arrive late:

- The person at the robot watches it and has the Unitree remote: it is the only stop that does not need the link.
- Do not press walk keys again while the screen hangs. A walk ends at `--walk-max-s`; a late walk key can start a new one.
- Log in and run the same command. It brings the same panes back and puts out any other client, so one person has the keys. Before the first key, look at the robot and check that pane 4 says `KEYS GO HERE`. `i` stops a dance, `w` makes the loop wait.

Ctrl-b `d` leaves the session running. Do not kill the session or close pane 1 while the deploy runs: the deploy ends and the robot's joints lose their torque. Stop it with `O` in pane 1, the robot held.

Step in place (`t`): a robot that stands for a long time under SONIC heats its ankle motors, and the step motion moves the feet for 10 s. Copy the two files once into the kit: `cp dimos/robot/unitree/g1/gestures/step/*.npz <kit>/motion/` (224: `~/jihun/show-kit/motion/`). Without them `t` answers `Unknown motion` and the loop waits for `s`. Press `t` by hand for now, every few minutes; nothing presses it by itself. Checked in the MuJoCo simulation only (2026-12-22: no fall, real foot lift about 45 mm); the first run on a robot: blueprint with `--sonicmotionplayer.speed=0.5`, a person at the robot. In the simulation one play moves the robot about 6 cm forward and turns it about 6 degrees; the mirror image cancels the sideways part only, so watch where the robot stands after several plays and walk it back with the walk keys. On a Dex3 robot (222) run the blueprint with `--sonicmotionplayer.hand-pose=fist`.

Greeter acts alone (no music, the line with the gesture, a fresh random order each cycle, 3 s rest). The motions are built by `python -m dimos.robot.unitree.g1.tool_make_greeter_motions <kit>/motion --scene <scene_43dof.xml>`:

```
docker/g1-demo/pc2-dance.sh show --no-music --line-with-dance --shuffle --gap-s 3 greet_invite:06_invite greet_take:07_take greet_entrance:10_entrance greet_wave:16_wave_aix --lines-dir ~/jihun/show-lines
```

| Option | Meaning [default] |
|---|---|
| `--no-music` | play the motions without music |
| `--line-with-dance` | start the line when the motion is accepted, not before it (use with `--no-music`) |
| `--line-delay-s N` | with `--line-with-dance`: wait this long after the motion is accepted [0] |
| `--shuffle` | a fresh random order each cycle, never the same act twice in a row |
| `--gap-s N` | rest after each act [0] |
| `--greeter ACT...` | a second set of acts for the `g` key, played as the greeter command above plays them, with no time limit. Give it after the dances |
| `--greeter-gap-s N` | rest after a greeter act [3] |

Run on 224 and confirmed by the user (2026-12-17): the show, the greeter acts, walking and the `event` console. Not measured: the length of a full 5 minute show, the stop distance of a walk, and a console that dies during a walk.

### Stop (PC2 terminal)

Recommended: the key console, `pc2-dance.sh keys` (`--port N` if MCP runs on another port). One
keypress, no Enter. The stop keys for the demo are `p` and `i`. The console switches the terminal
to key mode first, then prints which keys are live (`READY: keys are live: p i q`); a key typed
while it starts is kept and sent once.

Speed, measured on a workstation against the fake deploy (5 presses of `p`): 13-58 ms from the key
press to the request applied by the module. The commands below first start a Python CLI, about
0.8 s. This is NOT the time for the body to stop. Against the fake deploy, the pose the player sends
reached its stop pose about 0.3 s after the request when level feet were near, and up to about
2.1 s after it at the worst point of catch_long, for `p` and `i`. The body itself was not timed.
On 224 (2026-12-14, 6 plays): from the `i` key to the log's `control returned to SONIC's planner`
took 3.4 s (slowdown, return to the start pose, hold, planner confirmed), and the largest gap
between two ticks was 21 to 24 ms.

| Key | Tool | What the robot does |
|---|---|---|
| `p` | `pause_motion` | slows to a stop where both feet are level and holds that pose |
| `i` | `stop_motion` | slows to a level-feet stop (or leaves the pause), returns to the start pose, planner |
| `f` or SPACE | `freeze_motion` | OFF by default. With `pc2-dance.sh keys --enable-freeze` only: starts slowing down at once, without waiting for level feet, then a slow return to the start pose. Not yet validated on hardware. Without the flag the key sends nothing and says so. |
| `q` or Ctrl-C | none | closes the console only; a running dance goes on |

After each key the console prints one line: time, key, tool, reply, round trip. A key pressed while
another call is still waiting for its reply goes out at once on its own. A failed call never stays
silent: `NOT SENT` only when the connection could not be made (the request never left; is the
blueprint running?); any other failure prints `NO REPLY: it may or may not have been applied -
press the key again`. No key plays, engages or disengages.

None of these keys, and none of the commands below, is an emergency stop: they do not cut motor
control, SONIC keeps balancing the robot. The usual hardware safety measures stay in place.

The same as one-shot commands:

- `pc2-dance.sh pause`: the dance slows to a stop where both feet are level and holds that pose.
- `pc2-dance.sh return`: the dance slows to a stop (or leaves the pause), returns to its start pose
  in 2 s, holds 1 s, then sends 5 planner commands: SONIC's planner stands the robot.
- `pc2-dance.sh freeze`: as the console's `f` with `--enable-freeze`. Not yet validated on
  hardware.
- `pc2-dance.sh play <name> [--no-music]`: Play without the page.
- `pc2-dance.sh stop`: `return`, wait until the dance has ended, then stop the blueprint. SONIC
  stays engaged in the planner. `dimos stop` or Ctrl-C alone also ends a running dance safely, but
  inside the 10 s shutdown budget. Checked on 224 (2026-12-14): Ctrl-C during `wave_x3` returned
  the robot to planner idle.
- `pc2-dance.sh disengage`: stop SONIC control. Refused while a dance runs.

The page and `play` only say that the dance started. The result of each dance is in the log:
`.venv/bin/dimos log -f`, line `Motion result`.

### Replies

| Reply | Meaning |
|---|---|
| `play_motion started; ...` | in 2 s the robot moves from the pose it stands in to the dance's start pose (a blend from the measured joints, see below), then the dance plays |
| `SONIC control is not engaged ...` | run `engage` first |
| `... the operator must engage again. Nothing started.` | the last dance did not end clean and confirmed, or the deploy restarted: run `engage` |
| `No fresh feedback from the SONIC deploy (...)` | (Play) the stock deploy is not running or not publishing. `engage` does not need feedback: the deploy is silent until its first start command |
| `No music file ...` | the motion has no music file. On the page its button shows `(no music)` and plays without music; in the terminal use `play <name> --no-music` |
| `A motion is paused; use stop_motion first.` | run `return` first |
| `play_motion is already running (<name>)` | one dance at a time |
| `pause requested; slowing to a level-feet stop near X s. ...` | pause taken, still slowing down; X is the motion time where it will hold |
| `paused at X s; holding this pose until stop_motion` | stopped: the robot holds the pose at motion time X |
| `the motion reached its end; returning to the start pose (not paused)` | the end came first: the robot returns as after a full dance |
| `Not playing yet (the robot holds the start pose); nothing paused.` | use `return` instead |
| `stopping at X s; ...` / `returning from the pause at X s; ...` | return taken |
| `already ending; ...` | a return is already in progress |
| `No motion is running.` | nothing to pause or return |
| `... not processed: the transmit thread is not responding ...` | the module is stuck: stop the robot by the stock deploy's own means |
| `Engaged again (<why>): sent 5/5, confirmed ...` | engage sent the planner commands again |
| `Engaged: sent 5/5, not confirmed ...` | the deploy did not report planner control within 1 s: check terminal 1 |

`Motion result` in the log: how the dance ended (`<name> finished`, `stopped at X s`,
`paused at X s, then stopped`, `stopped before the motion started`, `freeze at X s`,
`paused at X s, then freeze`, or `failed: ...`), then notes if something went wrong, then
`control returned to SONIC's planner` (the planner return was confirmed) or
`planner return requested, not confirmed`, and the largest gap between two ticks.

The next Play works when the run recorded no error and the planner return was confirmed. If an
error was recorded (`failed: ...`, or a note such as `start-pose return ...`,
`deploy feedback was lost`, `shutdown deadline`) or the return was not confirmed, run `engage` again
before the next Play, even when the line also says `control returned to SONIC's planner`.

### Known limits

- One failed pose send ends the dance: the robot returns to the start pose from the last pose that
  was sent, then the planner takes over (`failed: ...` in the result).
- Planner commands that the deploy lost are not retried by the module: the result says
  `not confirmed`, and the operator's `engage` sends them again.
- After a stall (the module's 50 Hz loop late), the dance is not sped up to catch up: it lags the
  music from then on.

## 10. Fleet dance (two robots, workstation as host)

Recorded dances on 222 and 224 from one run on the workstation (`unitree-g1-sonic-dance-fleet`,
issue #48). Each robot's executor runs on its Host `g1-<id>` on its PC2, beside the stock SONIC
deploy. The skills, one MCP server (loopback) and the fleet page run on the workstation. Design:
`docs/superpowers/specs/2026-12-14-g1-fleet-motion-player-design.md` (spec below).

Nothing in this section has run on a robot. Numbers marked "simulation, loopback" come from
`docs/artifacts/g1_fleet_motion_20261214/README.md`. They are not hardware results. This section
prepares the hardware checks. It is not yet a deploy procedure that runs as written.

| Part | State (2026-12-16) |
|---|---|
| Workstation software (skills, fleet module, page) | done |
| Hosted simulation (fake deploys, loopback) | passed |
| PC2 Host packaging (container, start script) | not done |
| Multi-robot step S5 | not done |
| Hardware acceptance (order below) | not run |

Start (after every gate below passed). The Hosts start first, `dimos host start -f`: the
workstation's, then one on each PC2 (`HOST__NAME=g1-<id>`, `HOST__CONNECT` to the workstation).
No PC2 Host container or start script exists in this repo yet (multi-robot step S5 is not done);
`<host-container>` below is that container once it exists.

```
G1_SONIC_HOSTS_FILE=<hosts.json> ROBOT_IPS=192.168.0.222,192.168.0.224 dimos run unitree-g1-sonic-dance-fleet
```

- `hosts.json`: one entry per robot, `ip` required. It may set `kit_dir`, `reference_port`,
  `feedback_endpoint`, `music_iface`, `local_control_port` (default 7791).
- Fleet page: `http://127.0.0.1:7792/`. `--sonicfleetdancepage.host <LAN address>` shares it.

### The person at each robot (fleet)

The fleet's executor has no engage or disengage RPC. The single-robot commands of section 9
(`pc2-dance.sh engage`, `disengage`, `pause`, `return`) call `SonicMotionPlayer` over RPC and do
not work here. In the fleet, the person at the robot uses the executor's local endpoint on that
PC2: `http://127.0.0.1:7791` (`local_control_port`). Only a shell on that PC2 reaches it.

```
curl -s -X POST http://127.0.0.1:7791/engage      # SONIC control on, in the planner (robot stands)
curl -s -X POST http://127.0.0.1:7791/disengage   # SONIC control off (only when no dance runs)
curl -s -X POST http://127.0.0.1:7791/stop        # return to the start pose, then the planner
curl -s -X POST http://127.0.0.1:7791/pause       # slow to a stop and hold that pose
curl -s http://127.0.0.1:7791/status
```

The key console sends the same actions with one key: `p` pause, `i` stop (return), `q` quit.
`f`/SPACE (freeze) only with `--enable-freeze`; freeze is not validated on hardware. Run it from
a checkout at the fleet revision. The event checkout on 224 has no `--local-port`.

```
python -m dimos.robot.unitree.g1.sonic_dance_keys --local-port 7791
```

Engage and disengage are never on the page, in MCP or on the workstation. A local stop or pause
of a member stops the other members of a sync run (spec 6.10).

### Preflight list (the user runs these; none is done yet)

A line passes only as the spec words it. Run each command on the machine named.

Clock:

1. Chrony runs on the workstation and on each PC2. Each PC2 uses the workstation as its server.
   Pass: `chronyc tracking` on each PC2 shows an offset below 5 ms. (2026-12-03: pc2_222 was
   about 990 s behind.)

   ```
   chronyc tracking
   ```

2. 222 on Wi-Fi. Pass: the offset stays below 5 ms over 10 minutes.

   ```
   watch -n 30 chronyc tracking
   ```

Host and container on each PC2:

3. The Host container can bind port 5556 and read `tcp://localhost:5557` (host networking).
   Pass: the container shares the host network, and the stock deploy's 5557 listener is visible.

   ```
   docker inspect -f '{{.HostConfig.NetworkMode}}' <host-container>
   ss -ltn 'sport = :5557'
   ```

4. `kit_dir` is mounted into the container, read-only. Pass: the mount shows `RW false`.

   ```
   docker inspect -f '{{range .Mounts}}{{.Source}} -> {{.Destination}} RW {{.RW}}{{"\n"}}{{end}}' <host-container>
   ```

5. The music helper runs inside the container: its unitree_sdk2 libraries (RPATH) and the
   192.168.123.x interface are visible. Pass: no `not found` line, and the interface is listed.

   ```
   docker exec <host-container> ldd <kit_dir>/music_helper/<helper binary>
   docker exec <host-container> ip -4 addr
   ```

6. The image holds the run's revision. Pass: `dimos host ls` shows every Host on it.

   ```
   dimos host ls
   ```

7. Port 5556 is free: no navigation graph, greeter or event stack runs. Pass: no output.

   ```
   ss -ltn 'sport = :5556'
   ```

Robot and files:

8. The stock deploy's `g1_debug` message carries `body_q`, and its rate is known. Pass: one
   message read from `tcp://localhost:5557` has `body_q`. Without `body_q`, the video is the only
   applied-start measure. (No repo command reads this message; use the stock deploy's own tools.)
9. 222 has the dance kit (motions, music, music helper). The hashes of the motion and music files
   to play are equal on 222 and 224, and both run the same `speed`. The music file has the speed
   in its name: `music/<name>_x<speed>.wav`, for example `wave_x3_x1.wav` at speed 1.0 and
   `wave_x3_x0.5.wav` at 0.5. Pass: the two `sha256sum` outputs are equal line by line.

   ```
   cd <kit_dir> && sha256sum motion/<name>.npz music/<name>_x1.wav
   ```

10. 222 has Dex3 hands. Pass: each motion is checked for hand-body contact before 222 plays it.
    The check tool is not built yet (issue #51).
11. 224: the fleet folder and container are separate from the event setup. Pass: the file hashes
    of the event folders are equal before and after. Runs on 224 need the user's go-ahead (below).

    ```
    find ~/dance/kit ~/jihun/dimos-dance ~/jihun/dance-kit -type f -exec sha256sum {} + | sort -k2 > /tmp/event-before.sha256
    ```

    Run it again after, into `/tmp/event-after.sha256`, then `diff` the two files. No output is a pass.
12. Speaker volume for the music robot is set. Pass: the person at that robot confirms it
    (`--g1_<id>/sonicmotionexecutor.music_volume N` on the root's `dimos run`; the volume stays
    on the speaker after the run).

### Trust statement (spec 6.8)

This design trusts every local process and every logged-in user of the PC2. That is accepted for
development and for the isolated checks. The endpoint listens on `127.0.0.1` of the PC2 only. The
PC2 Host container uses host networking, so every process and every ssh session on that PC2 can
reach it, and no other machine can. The bind does not prove that a person made the call. Who may
log in to the PC2 is the control. No token is added. Any change that makes the endpoint reachable
from outside the PC2 goes back to design review.

Review PC2 access before real operation: who can log in, and which containers share the host
network.

### Order on hardware (P7)

Each step starts only after the one before it passed.

1. 222 alone.
2. 224 alone. It needs the 224 go-ahead below.
3. Both.

Pass condition for 1 and 2, each robot alone: list, play, stop, heartbeat stop and local stop
end standing in the planner. Report the stop latency from key press to applied, next to today's
13-58 ms.

Pass condition for 3, both robots: the first scene. Report the five measures below, the heartbeat
gaps on 222's Wi-Fi, and the safe ending under `dimos stop` at the root. The applied start skew
is at most 50 ms in 5 of 5 judged starts. A start whose measure is "not judged" is repeated and
listed apart.

The lost-link stop on a robot runs only after its own go-ahead (below).

### The five measures (spec 6.6)

Every sync start reports these. Clock offset and playback lag come from the fleet and the
executors in every run. The other three need hardware.

| Measure | How it is taken on hardware |
|---|---|
| Clock offset | The clock check at step 1 of every sync run: 5 probes per robot, the smallest uncertainty is used, the limit is on each pair (10 ms, a first experimental value). Also `chronyc tracking` in the preflight. |
| Start dispatch skew | Each executor logs `start_error_ms` ("Sync run first play window"): its first play window's send time less `T`, on its own monotonic clock. The status gives the same value as `start_error_s`. The skew is the difference of the two robots' values. On hardware the pair's clock error adds to it, because each PC2 turns `T` into its own clock. |
| Applied start skew | Per robot: best time shift between the commanded joints and the measured `body_q` in the `g1_debug` feedback, over the first seconds. Check with one video of both robots (240 fps where possible, one frame is 4.2 ms). The 20 ms target and the 50 ms limit apply to this measure. |
| Playback lag and drift | The executor gives `lag_s`, `lag_max_s` and `sampled_wall_s` in its status. For each robot the fleet adds the start error and the lag: `behind_s = start_error_s + lag_s`. Drift is the largest `behind_s` less the smallest, from one 10 Hz poll round. Marks: above 20 ms "drift"; above 50 ms for 1 s "out_of_sync" (a warning, the run goes on). A robot whose `lag_max_s` passes 0.2 s stops the run. |
| Audio-motion offset | Video with sound of the music robot. Tune with `music_trim_s` (default 0). |

When a result is "not judged": a hardware result is judged only when its uncertainty is at most
10 ms and, where both methods exist, they agree within 20 ms. Otherwise report it as "not judged",
not as a pass or a fail. The feedback method has an uncertainty of about one feedback period plus
the pair's clock error. The video method has one frame.

Simulation (loopback, one clock, no controller, no speaker) shows only the protocol and the
dispatch time. In 10 sync starts the first play windows of the two fake deploys were 0.001-2.061 ms
apart, and each executor was 0.69-1.39 ms from `T`. It says nothing about the applied start or
the audio.

### Two go-aheads the user must give

Each is separate. A yes to one is not a yes to the other. Do not start the step before the user
says it in this session.

**GO-AHEAD 1: any run on robot 224.**

**GO-AHEAD 2: the lost-link stop on a robot (spec 6.7).**

Why the second one exists. With the workstation lost, a robot in play enters its ordinary stop
about 1.0 s after the last heartbeat, waits for level feet, returns to the start pose and hands
back to the planner. Expected time from root loss to the first planner request is about 6.1 s
(`catch_long`). It is an expected time, not an upper bound: late ticks make it longer. In
simulation, loopback, the first planner command came 4.25-4.36 s after the fault. The user
accepted 5.1 s for an operator's `stop_motion` (2026-12-10). That is not an approval for the
lost-link case.

Robot 224's 12/23 event setup is not touched by any step: `~/dance/kit`, `~/jihun/dimos-dance`,
`~/jihun/dance-kit` and its event deploy. The fleet folder and container are separate.

### Stays open in issue #48

- Automatic port 5556 handoff (navigation, then dance, then navigation; greeter). Until then a
  robot is in one blueprint at a time. The executor refuses to start when it cannot bind 5556.
  The PC2 Host start script of spec 6.9 (refuse when 5556 is held or another stack runs) is not
  written yet; until it is, preflight line 7 is the only check before the start.
- An agent blueprint. The fleet has no LLM agent and no `freeze_motion`.
- The Dex3 collision check tool (issue #51). Until it exists, preflight line 10 is a manual check.
