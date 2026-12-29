# G1 SONIC navigation: agent with the head camera

This runbook adds the head camera to the agent session of `README.md`
("Agent skills: `graph-agentic`"). Read that file first. Everything there stays in
force: the operator runs every pc2 command, the operator begins each navigation
request, and the operator's native stop stays live.

## What you get

`graph-agentic-camera` is `graph-agentic` plus two modules on pc2:

- `G1HeadCamera` reads the frames of `g1_head_camera_server.py` on `127.0.0.1:5555`.
- `ObserveSkill` gives the agent one more tool, `observe()`. It returns the latest
  camera image.

The image is colour only, 640x480, about 10 frames per second. There is no depth.
The agent cannot measure a distance from it. The camera connects only to `observe`;
the graph validator refuses any other connection, so a camera fault cannot reach
the walking commands.

## What is checked and what is not

| Item | State |
|---|---|
| Frame format of the pc2 camera server | Checked on pc2_222 (2026-12-03) |
| `G1HeadCamera` against the live pc2_222 server | Checked: 20 frames in 2 s, colours correct |
| Agent → MCP → `observe` → image → answer | Checked on the workstation with a saved pc2_222 frame and the real model |
| `graph-agentic-camera` payload on pc2_222 | Installed from `3832d343fe` (2026-12-10); `--check-only` ready |
| Phase 1 on pc2_222: `observe` with no request open | Passed 2026-12-14 (`session-20261214-1`): one call, 0.10 s, 640x480 |
| Phase 2 on pc2_222: `walk_to` inside `agent_session` | Passed 2026-12-28 (`session-20261228-4`): two sessions, 1.81 m and 1.25 m walked; `walk_to` refused 4 times with no request open |
| `observe` and `stop_walking` inside an open request | **Not run yet** |
| `graph-agentic-camera` on pc2_223 | **Not run.** 223 also needs a new payload |
| Camera server on pc2_223 | **Not checked.** The path below is from pc2_222 |

Do it in two phases. Phase 1 (steps 1 to 6) checks `observe` with the robot
supported and no navigation request open, so `walk_to` is refused. Phase 2 (step 7)
opens a request for walking, only after phase 1 works.

## Before you start

1. On pc2_222, use the installed payload listed above. On pc2_223, rebuild the
   image with the camera modules and provision the new payload before the run
   (`README.md`, "Provision pc2").
2. The workstation needs the model key in its environment (`OPENAI_API_KEY`, and
   `OPENAI_BASE_URL` if the model is not served by OpenAI). Do not write the key
   into a file in this repository.
3. Use `dimos run unitree-g1-sonic-navigation-agent` for the agent, as shown below.
   Do not use any other agent front end for a robot session.

## Procedure

Steps 1 to 3 are on pc2. Steps 4 to 7 are on the workstation.

1. Start the camera server (its own terminal). It does not start by itself.

   ```bash
   cd ~/g1_sonic_eval
   .venv/bin/python code/g1_head_camera_server.py --name egocentric --width 640 --height 480 --publish-fps 10
   ```

   It must print the device, `as 'egocentric' on port 5555`. The name must be
   `egocentric`; `G1HeadCamera` drops frames with another name.

2. Start the controller as in `README.md`: `sudo jetson_clocks`, then `native`,
   then `start`.

3. Start the graph with the camera, in place of `graph` or `graph-agentic`:

   ```bash
   bash launch.sh --commission operator-ready-<today> graph-agentic-camera
   ```

4. Start the walk harness as in `README.md`, with `--pc2 222` on pc2_222.
   If you plan to continue to phase 2, choose any optional flags at startup.
   Use `--prior-session <session-dir>` to count earlier passes on the same pc2
   with today's operator token. Only if the support crane is behind the robot,
   you can use `--ignore-rear-occupancy`. It affects goal clearance checks
   throughout this harness run, including `agent_session`.

   The harness starts the peer graph and stops at `case (or quit)>`. In phase 1, run no case: leave it at
   that prompt. No navigation request is open, so the agent cannot walk.

5. Start the agent, in another terminal:

   ```bash
   ulimit -l 524288  # zenoh SHM is on here: 512 MiB, see D3 in the upstream sync decisions
   AGENT__MCP_SERVER_URL=http://<pc2 ip>:9990/mcp dimos run unitree-g1-sonic-navigation-agent
   ```

   `<pc2 ip>` is `192.168.0.222` on 222 and `192.168.0.223` on 223. The default model
   (`openai/gpt-6.1-terra`) is served by genon: set `OPENAI_BASE_URL=https://api.genon.ai/v1`.
   The log must show `Discovered tools from MCP server` with `observe`, `walk_to`,
   `turn_in_place`, `stop_walking` and `navigation_status` in the list. If `observe`
   is missing, the graph of step 3 is not the camera graph: stop here. A payload
   built before `turn_in_place` was added lacks only that tool.

6. Type to the agent with `dimos humancli` in one more terminal. First message:

   ```text
   Use the observe tool once and tell me what is in front of the robot. Do not walk.
   ```

   Compare the answer with what you see. If the agent calls `walk_to` anyway, it must
   be refused with `no active navigation session`. This ends phase 1.

7. Phase 2, walking. Do this only after phase 1 works. Clear the area around the
   robot, including the object on the left on 222. Run any remaining prerequisites
   for `agent_session` in order
   (`idle`, `operator_stop`, `forward_020`, `curve_left_020`, `curve_right_020`,
   `goal_1m`). These cases include walking and turning.
   Then run `agent_session`. It begins a
   request with the goal-case clearance check and holds it until you press Enter.
   Give walking tasks only after the harness prints `Session open`.

## If something is wrong

- `observe` fails or times out: the camera server is not running, or it
  uses another `--name`. The graph log on pc2 counts dropped frames.
- The agent describes an old scene: check that the camera server still prints no
  errors. `G1HeadCamera` keeps only the newest frame, so a stale answer means the
  server stopped.
- The agent says there is no active session: the operator has not begun a request
  in the walk harness. This is the intended gate.
- The robot must stop now: use the operator's native stop. Do not rely on the
  agent's `stop_walking` for safety.

## Stop

1. Stop the agent (Ctrl-C) and the walk harness.
2. On pc2: `bash stop.sh` stops the graph container.
3. Stop the controller with the operator shutdown in its terminal.
4. Stop the camera server (Ctrl-C). It holds the camera device until it ends.

## Limits

- The camera looks forward and down. It does not see behind the robot or to the
  far sides.
- pc2's clock can differ from the workstation's by many minutes. The image
  timestamp is the time pc2's graph received the frame, not the camera's time.
- A slow model answer does not slow the robot's control loop, but the robot keeps
  walking to its last goal while the model thinks. Keep goals short (at most 3 m).
