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
| `graph-agentic-camera` in the pc2 container | **Not run yet.** Needs a new payload on pc2 |
| Camera server on pc2_223 | **Not checked.** The path below is from pc2_222 |

Do the first run with the robot supported and with `observe` only (step 6). Add
`walk_to` after that works.

## Before you start

1. Provision pc2 with a payload built from a commit that contains this file
   (`README.md`, "Provision pc2"). The image must be rebuilt: the new modules are
   Python code inside it.
2. The workstation needs the model key in its environment (`OPENAI_API_KEY`, and
   `OPENAI_BASE_URL` if the model is not served by OpenAI). Do not write the key
   into a file in this repository.
3. Use `dimos run unitree-g1-sonic-navigation-agent` for the agent, as shown below.
   Do not use any other agent front end for a robot session.

## Procedure

Steps 1 to 3 are on pc2. Steps 4 to 6 are on the workstation.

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

4. Start the walk harness as in `README.md`. It starts the peer graph and lets the
   operator begin a request.

5. Start the agent, in another terminal:

   ```bash
   ulimit -l 1048576
   AGENT__MCP_SERVER_URL=http://192.168.0.223:9990/mcp dimos run unitree-g1-sonic-navigation-agent
   ```

   The log must show `Discovered tools from MCP server` with `observe`, `walk_to`,
   `stop_walking` and `navigation_status` in the list. If `observe` is missing, the
   graph of step 3 is not the camera graph: stop here.

6. Type to the agent with `dimos humancli` in one more terminal. First message:

   ```text
   Use the observe tool once and tell me what is in front of the robot. Do not walk.
   ```

   Compare the answer with what you see. Then give walking tasks. `walk_to` works
   only inside a request the operator began in the walk harness.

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
