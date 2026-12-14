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
| `play_motion started; ...` | the dance holds its start pose 2 s, then plays |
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

`Motion result` in the log: `<name> finished`, `stopped at X s`, `paused at X s, then stopped`, or
`failed: ...`, then notes on the ending if it was not normal, then `control returned to SONIC's
planner` (the planner return was confirmed) or `planner return requested, not confirmed`, and the
largest gap between two ticks. The next Play works only when the dance ended normally AND the return
was confirmed: `finished`, `stopped at` or `paused at ..., then stopped`, no notes in between, and
`control returned to SONIC's planner`. After anything else (`failed: ...`, a note such as
`start-pose return ...`, `deploy feedback was lost`, `shutdown deadline`, or `not confirmed`), run
`engage` again before the next Play, even when the line also says `control returned to SONIC's
planner`.

### Known limits

- One failed pose send ends the dance: the robot returns to the start pose from the last pose that
  was sent, then the planner takes over (`failed: ...` in the result).
- Planner commands that the deploy lost are not retried by the module: the result says
  `not confirmed`, and the operator's `engage` sends them again.
- After a stall (the module's 50 Hz loop late), the dance is not sped up to catch up: it lags the
  music from then on.
