# G1 SONIC navigation deployment

DimOS navigation through one guarded SONIC controller on a Unitree G1, split over two
hosts:

- **pc2** (`unitree@192.168.0.223` or `unitree@192.168.0.222`, the robot's Jetson): the
  native SONIC controller and a container running the pc2 graph (sensor sender, relay,
  execution owner). Two robots are supported: `223` and `222`.
- **The workstation**: the peer graph (sensor receiver, PointLIO, ray map, costmap,
  replanning A*, MovementManager, peer module), the walk harness and the viewer.

Verification history, robot sessions and simulation evidence are in
[docs/artifacts/g1_navigation_sonic_20261013](/docs/artifacts/g1_navigation_sonic_20261013/)
and the [verification report](/docs/platforms/humanoid/g1/navigation-verification-2026-10-09.md).
Provisioning attempts 1-12 are recorded in
[pc2-provision/summary.json](/docs/artifacts/g1_navigation_sonic_20261013/pc2-package/pc2-provision/summary.json);
attempt 12 (2026-10-22, commit `7320a98e1`) is the installed one.

## Layout

| Path | Purpose |
| --- | --- |
| `pc2/assemble.py` | Rebuilds one host's pc2 payload from committed inputs (`--host 223\|222`) into `build/sonic-navigation-pc2/<host>/payload`, writes `build/sonic-navigation-pc2/<host>/manifest.json` |
| `pc2/hosts.json` | Everything that differs per robot: IP, ssh alias, planner port, guard stage, controller and engine hashes, hands, mount |
| `pc2/manifest.json` | The tracked, read-only record of the 223 install |
| `pc2/Dockerfile.base` | The small base image, built by `provision.sh` when missing |
| `pc2/inputs/`, `pc2/native-navigation-pc2.patch` | pc2's baseline native source, the manipulation port and the navigation guard port, with provenance |
| `pc2/Dockerfile`, `pc2/package/` | The pc2 graph image: graph entry, configs, smoke check, private zenoh router |
| `pc2/provision.sh` | On pc2: fingerprint checks, native build and tests, model copy, image build, smoke check |
| `pc2/launch.sh` | On pc2: `--check-only`, `--mount-check <robot id> <N>`, or `--commission operator-ready-<today> native\|start\|graph\|graph-agentic` |
| `pc2/stop.sh` | Stops only the task's graph container |
| `pc2_tools/` | Shipped in the pc2 image: `readiness_probe.py` (`--check-only`), `operator_start.py` (`start`), `walk_agent.py` (attached by the walk harness), and `extrinsic_check.py`, the static mount check |
| `workstation/peer_host.py` | The peer graph with its private zenoh router, started by the walk harness |
| `workstation/walk_harness.py` | The supervised robot session: bounded named cases, evidence in `results.json` |
| `workstation/rerun_view.py` | Live Rerun web view of the peer: costmaps, voxel map, robot marker, path |
| `workstation/extrinsic-acceptance-<id>.json` | The operator-accepted torso-to-MID360 mount of one host (`223` exists) |

## Provision pc2

Run when the code changes; the robot must be idle (no SONIC process, no task container).
Each host has its own payload. `provision.sh` refuses another host's payload.

1. On the workstation, from the root of a clean, committed checkout, with its venv:
   `.venv/bin/python -m dimos.robot.unitree.g1.deploy.sonic_navigation.pc2.assemble --host 223`
   (or `--host 222`). The assembler imports DimOS, so a bare `python …/assemble.py`
   fails. The payload is `build/sonic-navigation-pc2/<host>/payload`.
   `pc2/hosts.json` holds everything that differs per robot: IP, ssh alias, planner port
   (17103 for 223, 17104 for 222), guard stage, controller and engine hashes, hands and
   mount.
2. On pc2, set the previous install aside as
   `sonic-navigation-20261013.attemptN-<why>`, remove the image
   `dimos-g1-sonic-navigation:20261013`, and copy the payload to
   `/home/unitree/dimos-navigation-verify-20261009/sonic-navigation-20261013/package/`.
   On a new host, create that folder first (`ssh <alias> mkdir -p …/package`); `rsync`
   creates only the last folder. To keep the old image, tag it first, then remove the name:
   `docker image tag dimos-g1-sonic-navigation:20261013 dimos-g1-sonic-navigation:20261013-attemptN`
   and `docker rmi dimos-g1-sonic-navigation:20261013`.
3. On pc2, in `package/`: `bash provision.sh`. It refuses an existing task directory or
   image, and checks the 1,232 stored environment fingerprints, the original native
   source files and the shared controllers before and after. On first use it writes
   `environment-before.sha256`. It builds the small base image (`Dockerfile.base`) when
   missing and records its ID in `provision/base-image.id`. A cached base image must carry
   the hash of this `Dockerfile.base` in its label, or `provision.sh` refuses it.
   `launch.sh` runs only the image ID recorded in `provision/image-inspect.json`, never the
   shared tag.
4. `bash launch.sh --check-only` must report ready with nothing blocking.

## pc2_222 one-time setup

1. `sudo usermod -aG docker unitree`, then log in again. `docker ps` must work.
2. `sudo jetson_clocks` after each boot.
3. The Dex3 hands are enabled on 222. `--check-only` blocks on Dex3 command traffic
   (`active_hand_commands`) and on missing Dex3 state (`hand_state_unready:<side>`,
   `hand_evidence_missing`).

### Mount check on a new host

A new host starts with `torso_to_sensor` null, so `--check-only` blocks with
`extrinsic_uncommissioned`. Only the nominal mount (`torso_to_mid360()`) can be accepted
today. A measured mount needs a peer change.

The capture reads the MID-360 IMU, the pelvis IMU, the waist joint angles and the LiDAR
floor. It needs a level floor in view and a robot that is still (pelvis gyro RMS below
0.05 rad/s); it does not need a controller. Take it in the posture navigation uses: SONIC
standing in planner IDLE.

1. The operator starts SONIC and stands the robot: `launch.sh --commission
   operator-ready-<today> native`, then `start`. `start` begins real motor control and
   returns after three feedback samples confirm planner IDLE. Do not start `graph`: it
   refuses an install whose mount is not accepted.
2. With the robot standing still in IDLE, run 3 captures on pc2, naming the robot you
   intend (`N` = 1, 2, 3):
   ```bash
   cd /home/unitree/dimos-navigation-verify-20261009/sonic-navigation-20261013/package
   bash launch.sh --mount-check 222 N
   ```
   It refuses when the install or this host is another robot, verifies the package, and
   runs the provisioned image ID. Each `checks/extrinsic/extrinsic-N.json` records `robot`
   and `image_id`; check both before acceptance. It never overwrites a capture.
3. After the third capture, the operator stops SONIC with the operator shutdown (`O`/`o`
   in the native terminal, robot supported) and confirms that no controller runs:
   `pgrep -af g1_deploy_onnx_ref` prints nothing. `stop.sh` stops only the graph, not
   SONIC. Provisioning (step 6) needs no SONIC process.
4. On acceptance, add `workstation/extrinsic-acceptance-<id>.json`, with the fields of the
   223 file plus `host`, and set `torso_to_sensor` for the host in `pc2/hosts.json`. The
   walk harness refuses a file that does not name the host or does not equal the nominal
   transform.
5. Commit the acceptance file and the `hosts.json` change. The assembler refuses
   uncommitted changes under `dimos/`.
6. Replace the install: set the task aside and keep the old image (Provision pc2, step 2),
   then assemble into a new folder:
   `.venv/bin/python -m dimos.robot.unitree.g1.deploy.sonic_navigation.pc2.assemble --host <id> --output build/sonic-navigation-pc2/<id>-mount/payload`.
   Copy that payload and run `provision.sh` again (the base image is reused).
7. `bash launch.sh --check-only` must report nothing blocking.

## Run a session

The operator runs every pc2 command. Each needs fresh standing, clear-area, stop and
sole-controller readiness, and today's token. `--commission` starts real motor
control.

On pc2, in `package/`, three terminals, in this order:

```bash
sudo jetson_clocks
bash launch.sh --commission operator-ready-<today> native   # the SONIC controller
bash launch.sh --commission operator-ready-<today> start    # once: the operator start, planner IDLE
bash launch.sh --commission operator-ready-<today> graph    # or graph-agentic, see below
```

On the workstation, from the repository root:

```bash
PYTHONPATH=$PWD .venv/bin/python dimos/robot/unitree/g1/deploy/sonic_navigation/workstation/walk_harness.py \
  --operator-ready operator-ready-<today> \
  --output docs/artifacts/g1_navigation_sonic_20261013/hardware/session-<date>-<n> \
  [--pc2 223|222] [--prior-session <earlier session today>] [--ignore-rear-occupancy]
```

- `--pc2` (default `223`) picks the host's ssh alias, endpoints and acceptance file.
  `--prior-session` must come from the same pc2.
- The first session on 222 runs the cases in this order: `idle`, `operator_stop`,
  `forward_010`. Watch the hands.

- The walk harness starts the peer graph and attaches the walk agent to the pc2
  container. A case is offered once its prerequisites passed today.
- `--ignore-rear-occupancy` leaves the support crane behind the robot out of the goal
  pre-check. It is for supported experiments only.
- The MID360 cannot see the floor within about 1 m of the robot, so whatever passes
  through there (the operator setting up a box) stays in the map. The goal cases ask
  the operator to confirm the area clear and to stand at least 1 m to the side of the
  path, then refresh the map: everything 0.12 m above the mapped floor within 2.5 m
  is cleared, and live scans rebuild what is still visible within 2 s. The
  `refresh_map` case does the same on its own. A real object nearer than about 0.7 m
  is not seen again after a refresh.
- If the pre-check would refuse a goal for occupied cells within 0.5 m, the harness
  looks for map points at least 0.12 m above the floor within 0.1 m of each cell.
  Cells with none are map residue: it refreshes once more, and ignores them if they
  stay (`near_ignored`). If the lidar sees something, it prints where (ahead, left,
  height) and asks the operator. Only `n` (nothing real there) lets the goal go
  ahead (`near_override`); any other answer refuses it. `near_cells` keeps the cells,
  and `near_first` the check before the second refresh. A snapshot without map
  points or stamps, one whose points are older than its grid, or one that shows no
  near cells while the summary counts some, refuses the goal.
- `turn_in_place` keeps the goal at the robot and never walks. The planner refuses
  it when an observed obstacle is within half the rotation diameter (0.4 m on the
  G1), and cancels it if a replan finds the robot off the spot. `agent_session`
  counts a facing change of 10 degrees or more (`max_turn_deg`) as motion.
- `record_lidar` records 30 s of PointLio scans and sensor poses, plus the map within
  3 m before and after, into `lidar-NN.npz` while the operator steps about 1 m in front
  of the robot and leaves. The robot does not move. The recording can be replayed
  through the ray map offline to see why those voxels are not cleared.
- The planner keeps a goal with no path for 3 s, replanning every 0.5 s with the robot
  standing, before it gives up; the goal case ends 4.5 s after the goal without a plan.

Viewer, in another terminal, once the harness shows its menu. It needs the
`visualization` extra (`uv sync --extra visualization --inexact`); Rerun is optional.

```bash
PYTHONPATH=$PWD .venv/bin/python dimos/robot/unitree/g1/deploy/sonic_navigation/workstation/rerun_view.py
```

Open the printed URL, `http://localhost:9878/?url=rerun%2Bhttp://localhost:9877/proxy`.
Restart the viewer after each new harness session.

The workstation peer needs the PointLIO and ray-map native binaries at
`dimos/hardware/sensors/lidar/pointlio/rust/result/bin/pointlio_native` and
`dimos/mapping/ray_tracing/rust/result/bin/voxel_ray_tracing`. They are built by nix. On
a host without nix, build both with a cargo of 1.78 or newer (`cargo build --release`
in each `rust/` directory) and link the binaries from `target/release` there.

## Agent skills: `graph-agentic`

`graph-agentic` starts the same graph plus `SonicNavigationSkills` and an MCP server on
pc2's LAN address (`192.168.0.223:9990` on 223, `192.168.0.222:9990` on 222,
`pc2/package/config/pc2-graph-agentic.json`).
Use it in place of `graph`.

- The skills are `walk_to(forward_m, left_m)`, `turn_in_place(left_deg)`,
  `stop_walking()` and `navigation_status()`.
- They act only inside a navigation request the operator began, and never begin one
  themselves.
- The validator refuses an MCP server bound to all interfaces. `--check-only` checks
  that port 9990 is free.

The harness case `agent_session` (after `goal_1m`) begins a request with the same
clearance check as a goal case, sends no goal of its own, and holds the request until
the operator presses Enter. On the agentic graph a request stays open, the robot
standing, for 60 s after the last velocity command (`navigation_idle_end_seconds`;
2 s on the plain graph), so there is time to type the agent's task after the harness
prints `Session open`, and to give it more goals in the same request. A task sent
before `Session open` is refused (no active session). A readiness lapse still ends the
request after 2 s.

Once the walk harness has begun a request, start the agent on the workstation:

```bash
AGENT__MCP_SERVER_URL=http://<pc2 ip>:9990/mcp dimos run unitree-g1-sonic-navigation-agent
```

## Safety notes

- `launch.sh --commission … graph` refuses while any SONIC controller other than this
  task's binary runs: other controllers subscribe to `127.0.0.1:5556`, which the
  execution owner binds.
- `start` refuses while the graph container exists.
- `graph` and `graph-agentic` refuse an install whose mount is not accepted (`torso_to_sensor` null
  in `package/config/probe.json`).
- Navigation commands are bounded by the commissioned envelope: 0.2 m/s walking,
  0.2 rad/s turning and a 0.2 rad facing lead, enforced on pc2 and in the peer
  validator.
- The operator's native stop stays live in every session.
