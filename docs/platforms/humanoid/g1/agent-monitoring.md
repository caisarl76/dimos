# G1 frontier agent monitoring

This page is the operator runbook for watching the G1 frontier agent. It has one written command set for each step: the simulator, the two-host simulator, and the real robot.

The monitor is `dimos/robot/unitree/g1/agent_monitor.py`. It is a read-only process on the workstation. It measures how old each watched topic is, how long the LLM waits, whether a stop was confirmed, and how goals end. It prints text and alerts. It does not send commands.

## What is verified, and what is not

Verified on 2026-12-02 on the workstation (logs under `logs/monitor/`):

- Step 1, stream loss: after `dimos stop`, `STALE odom` showed after 1.3 s and `STALE color_image` after 2.6 s.
- Step 1, LLM stall: with the model stub set to a 45 s delay, `LLM_SLOW` showed 20.6 s after the message and cleared when the stub answered.
- Step 1, run isolation: the simulator ran in Zenoh domain `a`. A small publisher sent `odom` in domain `b`. After the simulator stopped, the monitor of domain `a` showed `STALE odom`. The monitor of domain `b` still showed a fresh `odom`.
- Step 1, stop: the real model called `stop_moving`. The result began with `Stopped.` and no `STOP_` alert showed.
- Step 1, Cockpit in Chromium: the head camera showed live frames, the map showed the robot marker and a green path during a simulated move, and the chat displayed a browser message and the local model stub’s reply.
- Step 1, Cockpit with the real model (2026-12-03, Chrome): the camera and map panels were live, and the agent panel showed a question, the tool calls `stop_moving` and `current_time` with their results, and the reply.
- Step 2, two-host simulator with `--agentic`: one monitor log has fresh `odometry`, `lidar_raw` and `imu_raw`, a parsed `navigation_status`, the agent's `navigation_status` tool call with its result and reply, `STALE` and `NAV_FAULT` lines during the simulator's outage cases, and the phase change `stopping` then `disarmed`.

Verified on 2026-12-03 on the server h100_174 (GPU 2, docker image `jihun/dimos-a2-sim:20261202`, log `logs/monitor/h174-mon-agentic-01.jsonl`):

- Step 2, simulator verdict with `--agentic`: run `mon-agentic-01` passed all 101 cases while the monitor and the agent were attached. The agent made two `navigation_status` tool calls and replied. This is one run.

Verified on 2026-12-04 on the server h100_174 (run `mon-native-02`, log `logs/monitor/h174-mon-native-02.jsonl`):

- Step 2, native guard line: the two-host simulator now writes `native-sampler.jsonl` in its run directory, with the same 25 Hz rows as `walk_agent.py` on pc2. `monitor_two_host.sh` passes it as `--native-log`. The run passed all 101 cases. The line showed `IDLE` before the session, mode 1 while walking, `latched True` in the `native_watchdog` case, and `feedback_lost` after it.
- Sampler stall: in `publisher_restart`, one sampler RPC call blocked for 120 s (the default RPC timeout). No rows arrived, and the monitor showed `NATIVE_LOG_STALE` for that time. The same can happen with `walk_agent.py` on hardware.
- Sampler stall fixed in the simulator (run `mon-native-05`, all 101 cases passed): the sampler has its own RPC client with 0.5 s per call for `get_feedback` and `get_navigation_status`. The harness client keeps its timeouts. The sampler is dropped before the owner is frozen and comes back with the new owner. Result: the longest gap between rows was 0.1 s. In `publisher_restart`, error rows (`no pc2 graph attached`) for 4.7 s, then valid rows again. `NATIVE_LOG_STALE` on 1 screen (118 before). A silent `get_feedback` or `get_navigation_status` fails the sample in 0.5 s (unit test `test_native_sampler_gives_up_on_a_silent_owner_within_its_own_timeout`).

Verified on 2026-12-04 on the server h100_174 (alerts while walking; runs `mon-native-02` and `mon-native-03`):

- Old rules, `mon-native-02`: the 9 `control_busy` replies were drawn on 18 screens as `NAV_FAULT`. `GOAL_FAILS` stayed on for 222 s after the third planner cancel, also while `corridor_detour` reached its goal.
- The same log replayed through the new rules: 0 `NAV_FAULT` screens for `control_busy` and no `PEER_CONTROL_BUSY`.
- New rules, `mon-native-03` (all 101 cases passed): no alert in the normal walking cases (`forward` to `right_turn`, `teleop_preempts_goal`, `agent_skills`). `control_busy` showed on 8 screens without an alert. No `GOAL_FAILS` or `WALK_REFUSALS`. The fault cases still raised `STALE`, `NAV_FAULT` and `MCP_UNREACHABLE`.

Verified on 2026-12-04 on the server h100_174 (real model; run `mon-llm-02`, log `logs/monitor/h174-mon-llm-02.jsonl`, trace `logs/llm-trace/h174-mon-llm-02`):

- Step 2, real model: the agent ran outside the simulator namespace with `agent-llm` (model `gpt-6.2-astra`) and reached the router and MCP server through `demo_netns_bridge.py`. The run passed all 101 cases.
- Three questions "What is the navigation status? Only report it". Each time, the agent called only `navigation_status` and reported its result: active and idle, then faulted `readiness_expired` (an outage case was running), then active and `following_path`. The longest wait for the model on the monitor was 6.5 s. No `LLM_SLOW`.
- The sampler stall came back in `publisher_restart`: `NATIVE_LOG_STALE` on 118 screens. This run was before the sampler fix.

Verified on 2026-12-11 on the server h100_174 (camera path; fork main 3832d343fe, image `jihun/dimos-a2-sim:20261208`, run `mon-cam-03` with `--camera`, log `logs/monitor/h174-mon-cam-03.jsonl`):

- The run passed all 101 cases with the camera graph and the stand-in frame server.
- The monitor joined the peer router and, with `--camera-router`, the pc2 router. `color_image` was fresh on 330 of 331 screens.
- `STALE color_image 2.8s` showed on 1 screen, in `publisher_restart`, together with `STALE` for the other inputs. The next screen had a fresh frame again.

Not verified:

- In the two-host `agent` mode the model is a scripted stub (`demo_slow_llm.py`). The `agent-llm` mode uses the real model (run `mon-llm-02` above).
- On the workstation, the two-host run of 2026-12-02 ended with a failed assertion of its own (`unsupported/no resets required`). Runs without `--agentic` failed the same way that day, because the workstation was loaded. Use a quiet host for the verdict.
- No hardware check of the monitor has been run.
- The camera alert on hardware has not been run (see Limits). In the simulator the topic path has (2026-12-11), with stand-in frames.
- The native guard line has not been run on hardware. In the simulator it has (2026-12-04).

## Step 1: simulator

Start the simulator with the cockpit blueprint, then start the monitor in a second terminal.

```bash skip
dimos --simulation mujoco --viewer rerun run --local-relay unitree-g1-agentic-cockpit \
  --agent.trace-dir logs/llm-trace/$(date +%Y%m%d-%H%M%S)
python -m dimos.robot.unitree.g1.agent_monitor --profile sim --log logs/monitor/$(date +%Y%m%d-%H%M%S).jsonl
```

Optional tools, each in its own terminal: `dimos agentspy`, `dimos spy`, `dimos top`, `dimos log -f`.

For a namespaced run, pass `--zenoh-domain <name>` to the simulator and `--domain <name>` to the monitor. A second publisher in a different Zenoh domain is sufficient to verify isolation.

## Step 2: two-host simulator

The two-host simulator is started with `run_two_host.sh <run-name> --agentic`. Then attach the monitor, the agent, or one question with `monitor_two_host.sh`. The scripts are in `docs/artifacts/g1_navigation_sonic_20261013/`.

```bash skip
cd docs/artifacts/g1_navigation_sonic_20261013
./run_two_host.sh <run-name> --agentic   # or --camera: --agentic plus the head camera graph
./monitor_two_host.sh <run-name> monitor logs/monitor/$(date +%Y%m%d-%H%M%S).jsonl
./monitor_two_host.sh <run-name> agent        # or: agent-llm (real model)
./monitor_two_host.sh <run-name> ask "<text>"
```

Run each `monitor_two_host.sh` line in its own terminal. The `agent` mode starts the scripted model stub and the agent. The `agent-llm` mode starts the agent with a real model: set `OPENAI_API_KEY` and `OPENAI_BASE_URL` first. The namespace has no route to the model, so this agent runs outside it and reaches the router and MCP server through Unix sockets (`demo_netns_bridge.py`). The bridge takes two free host ports for each run, so it never uses a port that another run holds. It waits up to 3 minutes until the peer router listens inside the namespace and the MCP server answers through the bridge's own port. It stops with the reason if the simulator or a bridge side exits. The `ask` mode sends one message to the agent. Do not use `dimos agent-send` here: it publishes on the pc2 side, and the agent listens on the peer side.

Start the attachment once the run manifest exists. It waits up to three minutes for that run’s peer router. The log path is relative to the repository root.

The simulator script cancels goals on purpose. In the SONIC profile a cancel does not count (see `WALK_REFUSALS`).

With `--camera`, pc2 runs `unitree-g1-sonic-navigation-pc2-agentic-camera`. A stand-in frame server sends one gray 640x480 JPEG at 10 Hz on `127.0.0.1:5555`, as `g1_head_camera_server.py` does on pc2. MuJoCo renders no image here, so this checks the topic path, not the picture. `color_image` is on the pc2 router, as on the robot. The manifest says `camera`, and `monitor` mode then also joins the pc2 router with `--camera-router`.

### On the server h100_174

The workstation is often too loaded for this simulator. The server has a docker setup in `/mnt/data01/jhkim/dimos_a2/`. Copy the code there first (see `run.sh` in that directory for the layout). Run one simulator at a time on GPU 2.

```bash skip
ssh h100_174
cd /mnt/data01/jhkim/dimos_a2
./run_monitoring.sh <run-name> &       # run_two_host.sh <run-name> --agentic in a container
# Other code copy, image or flag: M=<copy path> IMG=<image> RUN_ARG=--camera ./run_monitoring.sh <run-name> &
# and the same M for attach_monitoring.sh.
./attach_monitoring.sh <run-name>      # monitor, agent, and three questions
./attach_llm.sh <run-name>             # the same with agent-llm; reads the model key from stdin
```

`attach_llm.sh` keeps the key only in process environments. Read the key in the foreground shell before you start it in the background: a background job gets an empty stdin.

The outputs are `mon-<run-name>/monitor.out`, `mon-<run-name>/agent.out`, and the monitor log `logs/monitor/h174-<run-name>.jsonl` under the code copy. The verdict is `status` in `two-host-sim/<run-name>/results.json`.

The simulator runs in a private network namespace. The Rerun web page is not reachable from the host browser. Check the map view on the hardware harness (Step 3).

## Step 3: real robot

Create the local `logs/monitor` directory before redirecting the sampler output. Run these commands on the workstation after the walk harness shows its menu. Before the session, run `bash launch.sh --check-only` on pc2. This is the readiness probe.

```bash skip
PYTHONPATH=$PWD .venv/bin/python dimos/robot/unitree/g1/deploy/sonic_navigation/workstation/rerun_view.py
AGENT__MCP_SERVER_URL=http://<pc2>:9990/mcp dimos run unitree-g1-sonic-navigation-agent \
  --agent.trace-dir logs/llm-trace/$(date +%Y%m%d-%H%M%S)
python -m dimos.robot.unitree.g1.agent_monitor --profile sonic \
  --router tcp/127.0.0.1:17211 --mcp-url http://<pc2>:9990/mcp \
  --native-log logs/monitor/native.jsonl --log logs/monitor/$(date +%Y%m%d-%H%M%S).jsonl
ssh pc2 'tail -n 0 -F <pc2 run directory>/walk-<session>.jsonl' > logs/monitor/native.jsonl
ssh -N -L 17111:127.0.0.1:17111 pc2   # camera only: pc2's graph router, for --camera-router
dimos agentspy
ssh pc2 'tegrastats --interval 2000 & while sleep 2; do echo "loadavg $(cut -d" " -f1-3 /proc/loadavg) / $(nproc) cpus"; done'
```

Run each command in its own terminal. Open the Rerun URL that `rerun_view.py` prints.

Screen layout:

| Position | Content |
|---|---|
| Left | Rerun |
| Right, top | the monitor |
| Right, middle | `dimos agentspy` |
| Right, bottom | the pc2 load terminal |

## What the monitor shows

The display has these labels:

| Label | Meaning |
|---|---|
| `session phase (pc2)` | Phase of the SONIC navigation session on pc2. Phase `active` means the operator began a session. |
| `peer planner (workstation)` | State of the planner on the workstation. |
| `native guard (pc2 sampler)` | Newest row of the walk-harness sampler log. |
| `stop:` | Note about the last stop: `session already disarmed`, or `disarmed observed; not linked to the stop (no session id)`. |

### Evidence rules

The monitor accepts only this proof.

| Question | Proof | Not proof |
|---|---|---|
| Sim stop confirmed? | A `stop_moving` tool result whose text is JSON with `message` starting `Stopped.` (`MoveToSkillContainer.stop_moving` returns it only after the planner is idle and the pose is still). | Any other text. A failed tool call reaches the agent as plain exception text: `Agent._mcp_tool_to_langchain.call_tool` drops MCP `isError`, so `ToolMessage.status` stays `success`. |
| SONIC stop confirmed? | **Not confirmable from MCP yet.** The `stop_walking` result `Stopping: navigation phase stopping.` shows that the live session took the stop. A later `disarmed` poll is shown as a note, but it is not linked to the stop: the status has no execution session id, and a restarted execution process also starts `disarmed`. So `STOP_UNCONFIRMED` stays until the next accepted `walk_to`. On hardware, read the native guard line. The confirmation comes back once the stop result and the status name the same session. | Any poll: `disarmed`, `stopping` or `fault`. A fault shows as `NAV_FAULT`, not as this stop failing. |
| SONIC stop with nothing to stop? | The result says phase `disarmed` or `pose`: `SonicNavigationSession.end` returns at once and sends nothing. The display says `stop: session already disarmed`. No alert. | This is not a native acknowledgement. |
| SONIC stop failed? | The result says phase `fault`, or any other text. | A poll with phase `fault`: that is the current session, maybe not the one that took the stop (`NAV_FAULT`). |
| Goal refused (SONIC)? | A `walk_to` refusal reply as listed for `WALK_REFUSALS` in the alert table. A result that starts with `Walking to` sets the count back to 0. Any other result (for example an exception reply) is `result unknown`. | `goal_reached` with `data == False`: the planner also sends it for every cancel, and the harness ends the session at 0.3 m before the planner declares arrival. The MCP status has no per-goal end reason. |
| Goal ended without arrival (sim)? | A `move_to` tool result with `metadata.outcome` `failed`, `cancelled`, `timed_out` or `no_pose` (`move_to` blocks until the terminal outcome). | A result without one of these outcomes, for example `Error running tool ...`: the display says `move_to: result unknown`. |
| Native SONIC IDLE? | Not shown from MCP (no session id). On hardware, the native guard line shows the native mode from the walk-harness sampler. | Peer planner state `idle`. That is the workstation planner, not the native controller. An already-disarmed stop result. A `disarmed` poll. |
| Native guard state (hardware)? | The newest row of the walk-harness sampler log (`walk_agent.py` writes `/verification/walk-<session>.jsonl` at 25 Hz): `mode`, `latched`, `lease_armed`, and feedback age = row `monotonic` minus row `feedback_monotonic` (both are pc2 clocks). The row must have reached the workstation less than `--native-budget` seconds ago. | A row older than the budget (the display says `unknown`, samples stopped). An error row. A row with `feedback` false. |

### Alert table

Defaults are calibration knobs. On the real robot, the first action for every alert is the native stop.

| Alert | Condition | Default | What the operator does |
|---|---|---|---|
| `WAITING <topic>` | topic never received since start, after the grace time | `--grace 5` | Native stop on the real robot. Check that the source process runs and that the router or domain is right. |
| `STALE <topic> <age>s` | time since last receipt > budget | sim: `odom` 1.0, `color_image` 2.0. sonic: `odometry` 1.0, `lidar_raw` 1.0, `imu_raw` 1.0. Override or add with `--watch name=seconds` | Native stop on the real robot. Do not send new goals until the topic is fresh. |
| `LLM_SLOW <s>s` | last agent message is a Human or Tool message, agent not idle, wait > budget | `--llm-budget 20` | Native stop on the real robot. Check the model endpoint and the trace directory. |
| `STOP_UNCONFIRMED <s>s` | a stop tool call has no proof (Evidence rules) after budget. A SONIC stop stays here until the next accepted `walk_to` | `--stop-budget 5` | Native stop. Do not assume the robot is stopped. |
| `STOP_FAILED` | a stop result that is not proof (sim); a SONIC stop result with phase `fault` or unknown text. Stays until a later stop result that is not a failure (a SONIC one then shows as `STOP_UNCONFIRMED`) | | Native stop. Read the stop result in `dimos agentspy`. |
| `NATIVE_LOG_STALE <s>s` | `--native-log` is set and no new sampler row arrived within the budget | `--native-budget 3` | Native stop. Check that the walk harness runs and that the ssh tail is alive. |
| `GOAL_FAILS <n>` | Step 1 only: n `move_to` results in a row with `metadata.outcome` `failed`, `cancelled`, `timed_out` or `no_pose`. A result without a known outcome is not counted; it shows as `move_to: result unknown` | `--goal-fail-limit 3` | Native stop. Look at the map in Rerun before the next goal. |
| `WALK_REFUSALS <n>` | SONIC: n `walk_to` refusals in a row (`Refused:`, `Not walking: no active navigation session`, `Goal refused by the navigation stack`). A reply from an exception (`Goal refused: <error>`, `Not walking: could not begin ...`, `Error running tool ...`) is not counted, because the goal may have been taken and only the reply lost. It shows as `walk_to: result unknown` | `--goal-fail-limit 3` | Check that the operator began a session and the area is clear. |
| `PEER_CONTROL_BUSY <n> polls` | the peer answered `control_busy` in n status polls in a row. One reply can show on two screens, so the count is polls. The peer line shows `control_busy` from the first poll. | 3 polls (about 4 s at `--mcp-period 2`) | Native stop if the robot does not respond. Read the peer log. |
| `NAV_FAULT <text>` | session phase `fault`, a session fault other than `None`, a peer fault other than `None` or `control_busy`, peer status unavailable, or status text that does not parse | poll every `--mcp-period 2` | Native stop. Read `<text>` and the pc2 logs. |
| `MCP_UNREACHABLE` | the MCP poll fails or times out | timeout 1 s | Native stop. Check the network to pc2 and the MCP server. |

## Limits

- **pc2 load limits are initial values.** They are: load average above the CPU count, or a `tegrastats` temperature within 10 °C of its trip point (`/sys/class/thermal/thermal_zone*/trip_point_0_temp`). To confirm on the first hardware run.
- **Camera alert on hardware: not run yet.** With `graph-agentic-camera` (`AGENT_CAMERA.md`), `color_image` is on pc2's own Zenoh router (`127.0.0.1:17111` on pc2), not on the workstation peer router. Order: start the camera server on pc2, then the camera graph, then the ssh tunnel above, then add `--camera-router tcp/127.0.0.1:17111` to the monitor. The flag adds `color_image` with 2.0 s to the watch list and subscribes only to that key on the second router, so no other pc2 stream crosses the link. Each frame still crosses the LAN (640x480 at 10 Hz): measure that load on the first run. Without a camera graph, leave the flag off, or the monitor shows `WAITING color_image`.
- **Native guard line.** It reads the walk-harness sampler log, so it works only while the harness runs. `<pc2 run directory>` is the host directory that `launch.sh` mounts at `/verification`. `<session>` is the harness output directory name. Rows arrive in bursts, because the file is buffered. Until `walk_agent.py` gets the simulator's sampler fix, one call into a frozen or dead execution worker stops its rows for 120 s. `unknown (samples stopped …)` for more than a few seconds means the sampler or the ssh tail stopped. Not yet run on hardware. Guard fields that the sampler does not record stay open until a pc2 re-provision.
- **`WALK_REFUSALS`** sees only refusals. A goal that `walk_to` accepted and the planner then could not reach (for example no path) is not seen by the monitor.
- **Stops.** The monitor sees only stops that the agent makes. An operator's native stop or a direct MCP call does not appear on `/agent`.
- **Topic age** is receipt age on the workstation. Source-stamp checks stay in the readiness probe and `NavigationReadiness`.
