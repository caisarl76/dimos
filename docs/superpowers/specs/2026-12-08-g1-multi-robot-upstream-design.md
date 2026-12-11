# G1 multi-robot control on the upstream approach (namespace + hosted)

- Date: 2026-12-08
- Status: draft, revised 2026-12-09 after a static review against fork `53f9d6d53e` and upstream
  `2e3d6a9508` (five findings, all confirmed in source; changes in 6.1, 6.3, 6.4, 6.6, 6.7, 6.8),
  and again 2026-12-10 after a second review (DDS domains, same-run latch test, Host cleanup
  timing, `_peer` provider, TF isolation test), and a third review the same day (controller DDS
  domain, pc2-only stop test, cleanup limit wording, per-Host state dirs), and a fourth review the
  same day (S3 g pass condition vs normal cancel; heartbeat required in fleet mode only).
  Rebased 2026-12-10 onto fork main `3832d343fe` (#41, #37): base, dependency policy and mount
  revised in sections 4, 5 and 6.9 (reviewer-approved).
- Branch / worktree: `jihun/feat/g1-multi-upstream` at `/home/jihun/work/dimos-g1-multi-upstream`, from fork main `3832d343fe` (rebased 2026-12-10; the first S0 attempt on `53f9d6d53e` predated #41 and #37 and is kept on `jihun/chore/g1-multi-upstream-s0-stale`)
- Robots: 222 (`pc2_222`, 192.168.0.222) and 224 (`pc2_1`, 192.168.0.224; people also call this robot "113"). 223 is in repair.

## 1. Intent

We want one dimOS run to control two or more Unitree G1 robots, and one LLM agent to command them.
We follow the upstream dimOS approach: one blueprint, one namespace per robot (`.namespace()`), and
each robot's part placed on that robot's pc2 (`.hosted()`, with `dimos host` on each machine).

The user chose this over the alternative "independent stack per robot plus a fleet gateway"
(comparison done on 2026-12-08). The reason is to stay on the upstream path: one run that owns
all robots, Spec resolution per namespace, one code revision on every machine, and upstream
features such as the Orchestrator.

## 2. Success scenes

Phase 1 (this document):

> The operator opens a navigation request on 222 and on 224. Then one agent gets one text, for
> example "222: walk 1 m forward. 224: walk 0.5 m left." Each robot walks to its own goal.
> A stop sent to one robot does not stop the other.

Phase 2 (a separate design document, later):

> Both robots play the same whole-body motion (legs included, SONIC v1.1 tokens) and start it at
> the same time. If one robot stops, both stop.

## 3. Goals, non-goals, anti-goals

Goals (phase 1):

- G1. Bring fork main up to upstream main, with no regression in the G1 SONIC work.
- G2. Run `dimos host` on each pc2 inside a container, and on the workstation.
- G3. A fleet blueprint: per robot, the SONIC navigation pc2 half is namespaced and hosted on that
  robot's pc2; the peer half and the robot's navigation skills are namespaced and stay on the
  workstation. One McpServer and one Agent serve all robots.
- G4. Namespaced skills reach the LLM as distinct tools.
- G5. A robot profile for 224, installed in an isolated folder and container.
- G6. Verified in simulation with two robots first, then on hardware: 222 alone, 224 alone, both.

Non-goals (phase 1):

- Synchronized whole-body motion, clock sync, motion handoff on port 5556 (phase 2).
- Arm skills, gestures and voice in the fleet run. `unitree-g1-sonic-arm-dual` stays as it is.
- Replacing the pc2 to peer ZMQ link (`sonic_navigation_link.py`) with zenoh streams.
- Raising the 0.2 m/s walk ceiling or changing any navigation safety limit.
- Upstream PRs. The work lives in the fork (caisarl76/dimos).

Anti-goals (failure even if the scene works):

- A1. Any change to 224's 12/23 event setup (the solo dance and greeter, run by another session).
  Before 12/23, B work on 224 happens only inside its own folder, image and container.
- A2. A regression in 222 single-robot navigation (PR #36), the dual-arm blueprint, or the 223/224
  greeter path.
- A3. An agent that can begin a navigation request by itself (decision B2 stays).
- A4. A silent tool-name collision in MCP (the current behavior).

## 4. Constraints

- Network: the company LAN 192.168.0.x, no VPN (user decision). `dimos host` has no
  authentication; this is accepted for this LAN. Hosts listen on the LAN interface only, never on
  `0.0.0.0`. 222's pc2 is on Wi-Fi (USB dongle); do not recommend wired Ethernet for 222.
- 224 before 12/23: no `dimos host install` (it writes a systemd user unit and `.env` in the robot
  user's environment). The Host runs in a container with host networking, started by a script in
  an isolated folder, for example `/home/unitree/dimos-multi-upstream/`. Its SONIC guard stage is
  its own copy. B hardware runs on 224 need the user's go-ahead each time, because they share ports
  5556, 5557, 9990 and the zenoh ports with the event setup.
- One owner of the SONIC reference port `127.0.0.1:5556` per robot. In phase 1 the owner is the
  navigation `SonicExecutionModule` in the hosted pc2 fragment.
- The operator starts SONIC, stands the robot and opens each navigation request. The user runs every
  pc2 command.
- Agent model: `gpt-6.2-astra` through genon (see the frontier work, PR #37).
- Commits (user decision 2026-12-08): on this branch, local commits are allowed, for the S0 merge
  and for each step's result, so every Host can sit on one commit. Do not push without asking.
- Python and DDS policy (revised 2026-12-10, reviewer-approved): follow fork main after #41.
  Python 3.12 (`.python-version`, `requires-python <3.13`); `pyproject.toml` declares
  `cyclonedds>=11.1.0` and `unitree-sdk2py-dimos>=1.0.4`, and `uv.lock` resolves them to 11.1.0 and
  1.0.4. The pc2 base image is `dimos-g1-sonic-navigation-base:20261208-cdds11` (CycloneDDS C lib
  11.1.0, validated on pc2_222 in sessions 20261209-1/-2). Python 3.14 stays out of phase 1.
- MID-360 mount (revised 2026-12-10): `sonic_navigation_mount.py` (#41) reads the mount from
  `g1.urdf` and adds the 180 degree roll the URDF lacks; `assemble.py` refuses a `torso_to_sensor`
  other than `nominal_mount()`. The per-robot accepted mount check (`launch.sh --mount-check`,
  3 captures) stays; 224 keeps `torso_to_sensor: null` until its check is accepted (S6).
- Simulation host: the h100 server in Docker (`run.sh`), 16 CPUs per two-host sim
  (`--cpuset-cpus`), GPU 4. More CPUs per sim make the loop stall.

## 5. Current state (facts)

- Upstream provides `.namespace(prefix, shared=...)` (#2725; `docs/usage/blueprints.md`,
  "Multi-robot blueprints"), `.hosted(host=, tags=, ...)` and `dimos host`
  (`docs/usage/distributed/`), `ROBOT_IPS` with `global_config.parsed_robot_ips` and
  `require_robot_ips`, and Go2 examples (`unitree_go2_multi.py`, `unitree_go2_multi_teleop.py`).
- Fork main `3832d343fe` already holds upstream `c1ff37f820` (#41). Upstream main `2e3d6a9508` is
  16 commits ahead of that base. (Against the old fork main `53f9d6d53e` it was 107 commits and 22
  conflict hunks.) Files changed on both sides include `dimos/core/coordination/blueprints.py`,
  `module_coordinator.py`, `global_config.py`, `dimos/mapping/ray_tracing/**` (Python and Rust),
  `dimos/navigation/go2/replanning_a_star/**`, `all_blueprints.py`, `pyproject.toml`, `uv.lock`, CI
  files. Relevant upstream commits: Orchestrator (#5203, #5262, #5323, #5626), hosted fixes
  (#5498, #5628), namespaced TF frames (#5296), MCP keep-alive fix (#5635).
- `McpServer.on_system_modules` keys skills by function name only
  (`dimos/agents/mcp/mcp_server.py:418`). Two namespaced copies of `SonicNavigationSkills` give one
  `walk_to` tool; the last one wins, with no error. This is still true on upstream main.
- `Agent` takes one MCP URL (`AgentConfig.mcp_server_url`), or the McpServer in its blueprint.
- Hosted runs split the blueprint into one fragment per Host (`dimos/hosted/fragment_compiler.py`).
  Each Host's coordinator passes only its own fragment's modules to `on_system_modules`
  (`module_coordinator.py` `_send_on_system_modules`). So an McpServer on the workstation never
  sees a skill module that runs on a pc2. A Spec reference that crosses Hosts becomes a
  `RemoteModuleReference`, so a workstation module can call a pc2 module's RPCs.
- Inside a namespace, TF frame ids get the instance prefix (`frame_id_prefix`). Upstream PointLio
  composes it itself, so it publishes `g1_222/odom -> g1_222/mid360_link`. The fork's SONIC sensor
  receiver accepts odometry only when `(frame_id, child_frame_id) == (odom_frame, "mid360_link")`
  (`sonic_navigation_sensor_module.py:482`, `SENSOR_FRAME` is a constant). `.namespace()` shares the
  `tf` stream across namespaces unless `share_tf=False` (`blueprints.py`, `namespace`).
- `HostDaemon.start()` de-duplicates only a retry of the same `run_id`; any other `run_id` starts a
  new fragment (`dimos/hosted/daemon.py`). Its root-loss watch polls every `min(grace/2, 5 s)`,
  each query has a 2 s timeout, and a failed query counts as "root alive"
  (`_watch_runs`, `_root_alive`). The 30 s grace counts from the first poll that saw the root gone;
  the stop starts at the first poll after the grace. `_stop_run` then waits in `_terminate`:
  terminate and join (up to `stop_timeout`, 15 s), kill and join (15 s), then the children (15 s;
  a child still alive gets `kill()` with no wait after it). A failed root query also clears the
  absence time counted so far. So upstream gives no hard upper bound from root loss to "fragment
  tree gone".
- The review (2026-12-10) read the native controller source `g1_deploy_onnx_ref.cpp`: it calls
  `ChannelFactory::Instance()->Init(0, networkInterface)`, so DDS domain 0 is fixed. The sim harness
  runs a binary from a separate runtime path; whether that binary has the same line is not checked
  yet.
- `SonicNavigationSkills._peer` needs `get_navigation_peer_status()`. In the fork, the provider is
  the pc2's `SonicNavigationRelayModule` (`sonic_navigation_relay_module.py:331`), not the
  workstation peer module.
- The sim worker asserts `DOMAIN_ID == 0` (`demo_navigation_sim_worker.py:43`). The MuJoCo bridge
  and the native controller talk over the DDS topics `rt/lowstate` and `rt/lowcmd`.
- The two-host sim runs everything in one network namespace made with `unshare --net`, with `lo`
  only; the worker refuses any other interface (`demo_navigation_sim_worker.py:39`). Reference and
  feedback ports are flags (`--reference-port 18556 --feedback-port 18557`). The ZMQ link accepts
  only `tcp://` endpoints (`sonic_navigation_link.py:338`).
- A Host accepts only fragments built from its own revision (git commit plus a hash of
  uncommitted changes). If the blueprint root is lost, each Host starts stopping its fragments
  30 s (`HOST__RUN_LOSS_GRACE`) after the first poll that saw the root gone (details below).
  A Host keeps a persistent id in `$XDG_STATE_HOME/dimos/hosted/host_id` and holds
  `$XDG_RUNTIME_DIR/.../host.lock` while it runs (`dimos/hosted/machine.py`). Every run's streams live in their own zenoh domain.
- SONIC navigation today (PR #28, PR #36):
  - pc2 half `unitree_g1_sonic_navigation_pc2(_agentic)`: `SonicNavigationSensorSender`,
    `SonicNavigationRelayModule`, `SonicExecutionModule(navigation_enabled=True)`, and in the
    agentic variant `SonicNavigationSkills` + `McpServer`. Runs in a pinned container on pc2,
    started by `launch.sh --commission`, with a private loopback zenoh router
    (`pc2/package/zenoh_router.py`).
  - Workstation half `unitree_g1_sonic_navigation_peer`: sensor receiver, PointLio, ray-tracing
    voxel map, costmap, replanning A*, MovementManager, `SonicNavigationPeerModule`. Started by
    `walk_harness.py` through `peer_host.py` (own process, private zenoh router,
    `serve_coordinator_rpc=False`).
  - The two halves talk over a bounded JSON ZMQ link; the pc2 half dials the peer at
    `peer_endpoint` (`tcp://192.168.0.62:17103` for 223, `:17104` for 222).
  - Both halves have graph validators (`validate_sonic_navigation_graph`, role `pc2` / `peer`).
  - Per-robot facts are in `pc2/hosts.json` (223, 222). 224's pc2 holds the 223 stack unchanged
    (same guard stage folder and controller hash, per the greeter session on 2026-12-08); it has no
    profile and no accepted mount.
  - Hardware: 222 passed its sessions (2026-12-04). Simulation: two-host harness
    (`docs/artifacts/g1_navigation_sonic_20261013/run_two_host.sh`, `demo_navigation_two_host.py`),
    101 cases, passes on h100.

## 6. Design (phase 1)

### 6.1 Step order

Each step has a pass condition. A step starts only after the one before it passed.

| Step | Work | Pass condition |
|---|---|---|
| S0 | Merge upstream main `2e3d6a9508` into fork main `3832d343fe`. Resolve conflicts, keeping the fork's G1 SONIC behavior and the #41 decisions. Regenerate `all_blueprints.py`. | Fast test suite has no new failures against fork main (known failure: `test_module_reloading`). G1 SONIC unit tests pass. The 101-case two-host sim passes on h100 at the merged head (one full pass; the known flaky cases in #34 count as flaky only if they also fail on fork main). Dual-arm tests pass. |
| S1 | MCP tool names for namespaced skills (6.3). | Unit tests: two namespaced copies of a skill module give two distinct tools; a module without a namespace keeps its plain name; a real collision fails at startup with a clear error. |
| S2 | Host runtime image and scripts (6.2), single-run Host (6.7), root heartbeat (6.8), sim controller domain (6.6). | (a) A workstation Host and two stand-in "robot" Hosts see each other in `dimos host ls`, on one revision, with three names and three different Host ids. (a2) The sim controller binary that the harness really runs: record its source revision and whether it can take a DDS domain; if not, add the sim-only domain option (6.6) and show the controller and its sim talk on domain 1. (b) Cross-Host skills: a toy blueprint with two namespaces puts a fake execution module on each stand-in Host and the skill module local. `tools/list` on the workstation McpServer shows both qualified tools, and each call reaches its own namespace's hosted module, never the other one. This includes `navigation_status`, whose `_peer` call goes to that namespace's hosted relay. (c) Single run: two roots with different `run_id`s start against one stand-in Host at the same time. Exactly one starts; the other gets a refusal; the first keeps running and its streams keep flowing. After the first run ends, a third root is still refused until the Host restarts. (d) Heartbeat: a stand-in subscriber sees the root heartbeat stop within 1 s of `SIGKILL` on the root. |
| S3 | Fleet blueprint (6.4), one robot, in simulation (6.6): the pc2 half hosted on a stand-in Host, the peer and skills local. | (a) Frames: inside the namespace, `g1_222/odom -> g1_222/base_link` is produced and readiness `base_tf` is OK. (b) The two-host sim cases `goal_1m` and `agent_session` pass through the fleet blueprint. (c) Root killed (`SIGKILL` on `dimos run` only): the last non-zero walk command at the sim's reference port comes at most 2 s after the kill. (d) Whole workstation side lost (root and workstation Host killed): same 2 s limit. (e) Latch in the same run: while the robot walks (non-zero walk commands in the 0.5 s before), the root gets `SIGSTOP` for 1.5 s, then `SIGCONT`. This pauses only the heartbeat; the run, its Hosts and its execution module stay the same. Pass: idle is seen at the reference port at most 2 s after `SIGSTOP`; after `SIGCONT`, a goal with the old `request_id` is refused and the robot stays idle; only after the operator opens a new request does `walk_to` move it again. (f) Fragment cleanup, after (c): record three times from the Host log and process table: first poll that saw the root gone, start of `_stop_run`, fragment process tree gone. Pass: in S3's normal loopback setup, the tree is gone at most 90 s after the kill, and the robot stays idle the whole time. 90 s is a test limit, not a bound upstream guarantees, and not a safety limit; the robot's stop comes from (c). (g) pc2 stops on its own: only the pc2 execution module stops getting heartbeats (sim-only drop switch, 6.8); the root and the peer keep theirs. Pass: (1) up to the moment the pc2 declares expiry, the peer's heartbeat and readiness were valid and it was sending non-zero walk commands (so the peer did not stop first); (2) the pc2's recorded end reason is heartbeat expiry; (3) idle is seen at the reference port at most 2 s after the drop starts. After that, the normal async `cancel_navigation` to the peer and its `cancel_goal()` are allowed; the pass condition is that no non-zero reference appears again until the operator opens a new request. (h) Heartbeat mode: the same test session also runs the existing single-robot pc2 harness path (`ModuleCoordinator.build()` with no `dimos run`, then `begin_navigation()`, as in `demo_navigation_two_host.py`) and its `goal_1m` passes with heartbeat not required. |
| S4 | Two robots in simulation (6.6), one scripted MCP client. Plus one LLM tool-choice check. | (0) DDS check before S4 (6.6): with both sim pairs up, one recorder per domain. Each recorder first sees `rt/lowcmd` and `rt/lowstate` from its own pair's writers (count above zero), so a recorder that never connected cannot pass. Then, while 222 walks, the recorder on 224's domain counts zero messages from 222's writers, and the reverse. (a) Frames: 224's other inputs stay fresh; only 224's TF publication is blocked, while 222's TF keeps flowing. Pass: 224's `base_tf` readiness entry is not refreshed (stale or missing) and 224 is not ready. Then 224's TF is restored, and the same entry returns to OK. (b) Scripted calls give each robot its own goal, `g1_222__walk_to(1.0, 0)` and `g1_224__walk_to(0, 0.5)`; both arrive. (Restored 2026-12-11, external review: the approved success scene is 224 left 0.5 m. The planner fix e38fc8b18b removes the Go2 sim turn tuning that made the 90° goal rotate at 0.8 rad/s, above the commissioned 0.2 rad/s. The diagonal goal `g1_224__walk_to(1.0, 0.5)` stays as an extra diagnostic case, `two_goals_diagonal`, reported apart and not part of the verdict.) (c) `g1_222__stop_walking` leaves 224 walking. (d) One robot's sim stopped: the other keeps walking. (e) LLM check, outside the sim namespace: the agent gets the two-robot tool list from an McpServer with recording stubs and the success-scene text; it calls `g1_222__walk_to(1.0, 0)` and `g1_224__walk_to(0, 0.5)` and nothing else, in 5 of 5 tries. |
| S5 | 222 hardware, fleet blueprint, one robot. | `--check-only` returns `[]`. Walk-harness cases `goal_1m` and `agent_session` pass as in PR #36. |
| S6 | 224 profile and isolated install, then 224 alone on hardware. | `hosts.json` has `224`. Mount check accepted on 224 (3 captures). `--check-only` returns `[]`. `goal_1m` passes. The event setup on 224 is byte-identical before and after (file hashes of its folders, its images and containers untouched). |
| S7 | Both robots on hardware, one agent. | The phase 1 success scene (section 2). |

### 6.2 Host runtime

- Workstation: a Host runs from this worktree's checkout. A container or a plain process is the
  builder's call; it must not disturb other sessions on the workstation (MCP port 9990, other
  `dimos run` stacks, the g1-demo compose project).
- pc2 (222 and 224): a container image that holds a dimOS checkout at the run's revision and runs
  `dimos host start -f`. Build on the existing small aarch64 base (`pc2/Dockerfile.base`) so the
  pc2 Python environment matches the provisioned navigation image. Host networking. Settings through
  environment variables: `HOST__NAME=g1-<id>`, `HOST__TAGS=g1,robot=<id>`,
  `HOST__LISTEN=tcp/127.0.0.1:7447,iface/<lan interface>`, `HOST__CONNECT=<workstation router>`.
- Revision: the image carries the checkout. A new revision means a new image (or `dimos host sync`
  inside the container, if that keeps the container reproducible). Builder's call; the result must
  be that `dimos host ls` shows every Host on the root's revision before a run.
- 224: image, container and scripts under the isolated folder; the guard stage is a copy, not the
  event's folder.

### 6.3 MCP tool names (my call)

`McpServer` names a skill `<namespace>__<function>` when its module is inside a namespace, for
example `g1_222__walk_to`, and keeps the plain name otherwise. The namespace's `/` separators
become `__`, since MCP tool names allow only letters, digits, `_` and `-`. The tool description
starts with the robot, for example `[robot g1_222]`. The same name works with
`dimos mcp call g1_222__walk_to ...`. A collision that is left after this (two modules with the same
qualified name) is a startup error, not a silent overwrite.

Placement (fixes review finding 1): a skill module must run on the same Host as the McpServer,
because each Host reports only its own modules. So each robot's `SonicNavigationSkills` runs on the
workstation, in that robot's namespace. Its `_execution` Spec resolves, namespace first, to the
robot's `SonicExecutionModule` on that pc2 and is called across Hosts. Its `_peer` Spec keeps its
current interface (`get_navigation_peer_status`), so it resolves to the robot's
`SonicNavigationRelayModule` on the same pc2, also across Hosts. Both remote calls stay inside the
skill's namespace. The pc2 fragment has no McpServer and no skill module. The fleet validator
rejects a graph that places a `@skill` module on a Host without the McpServer.

This is a small, generic change to `McpServer` that fits upstream. The alternative, one fleet
skill container whose skills take a `robot` argument (as in the dual-arm container), stays open if
the LLM handles qualified names badly in S4. The system prompt lists the robots and the naming rule.

### 6.4 Fleet blueprint

- New blueprints `unitree-g1-sonic-navigation-fleet` and `-fleet-agentic` (names are the builder's
  call), registered in `all_blueprints.py`.
- Robots come from a run-time list, for example `ROBOT_IDS=222,224`, resolved through `hosts.json`
  (IP, peer port, Host name). `require_robot_ips`-style check: an empty or unknown id fails at build.
- Per robot `<id>`:
  - pc2 half, namespaced `g1_<id>`, `.hosted(host="g1-<id>")`: sensor sender, relay,
    `SonicExecutionModule`. No skills, no McpServer.
  - peer half and `SonicNavigationSkills`, namespaced `g1_<id>`, local (workstation).
  - `.namespace("g1_<id>", share_tf=False)`. No module in phase 1 needs another robot's TF, so each
    robot keeps its own `tf` stream.
  - The ZMQ link keeps per-robot peer ports. 224 needs its own port (17105 suggested); 223 keeps
    17103 for when it returns.
- Shared, local: one `McpServer`, one `Agent` (agentic variant only).
- The graph validators must accept a namespaced fleet graph: each namespace is checked as one
  robot's `pc2` and `peer` roles.
- The pc2 private zenoh router is not used in hosted mode; the run's own zenoh domain gives the
  isolation. The builder confirms no module depends on that private router.
- MCP binding: the McpServer now runs on the workstation. It binds an explicit LAN or loopback
  address, never all interfaces (same rule as the current validator).

Frame rule (my call, fixes review finding 2): inside a robot namespace every frame id is
`<namespace>/<frame>`, from the sensor input to the `walk_to` goal. The fork's SONIC modules build
their frame names from one helper that applies the module's `frame_id_prefix`, the same way
upstream PointLio does. This replaces the constant `SENSOR_FRAME` and the raw `odom_frame` and
`base_frame` config values in the sensor sender and receiver, the peer readiness check, and the
`walk_to` goal frame (`base_link`). With no namespace the prefix is empty, so single-robot graphs
(PR #36) keep their frame names. Tests: the existing single-robot frame tests stay green; a
namespaced test feeds `g1_222/odom -> g1_222/mid360_link` and expects base odometry out, and feeds
plain `odom -> mid360_link` and expects it refused.

### 6.5 Operator flow

- The operator still starts SONIC and confirms planner idle on each robot, then starts the fleet
  run, then opens a navigation request per robot.
- `walk_harness.py` (or a fleet variant) must reach the namespaced modules of one robot inside the
  fleet run, instead of starting its own peer. Builder's call how; requirement: per-robot request
  begin and end, with the same clearance check and evidence (`results.json`) as today.
- The agent never begins a request (decision B2).

### 6.6 Simulation layout

My call, fixes review finding 5. One fleet sim test runs in ONE network namespace with `lo` only,
made the same way as today (`unshare --net` in the h100 container). Inside it run:

| Process | Role | Loopback ports |
|---|---|---|
| sim worker 222 (MuJoCo + SONIC sim controller) | robot 222 | reference/feedback 18556/18557 |
| sim worker 224 | robot 224 | 18656/18657 |
| stand-in Host `g1-222` + its fragment | pc2 of 222 | own zenoh listen port; dials peer 17104 |
| stand-in Host `g1-224` + its fragment | pc2 of 224 | own zenoh listen port; dials peer 17105 |
| workstation Host + root `dimos run` (peers, skills, McpServer, scripted MCP client) | workstation | zenoh router, MCP port, peer link 17104/17105 |

- Every connection is `tcp/127.0.0.1:<port>`; all ports differ, so the two robots never share one.
- DDS (fixes review 2, finding 1): separate ports do not separate DDS. Each sim/controller pair gets
  its own DDS domain, set on both sides: 222's pair uses domain 1, 224's pair uses domain 2. The
  worker's assert becomes "domain equals the one given for this pair", never 0 when two pairs run.
  Hardware keeps domain 0 (each robot has its own internal network).
- Controller domain (my call): the reviewed controller source fixes domain 0. S2 (a2) checks the
  binary the harness really runs. If it has the same fixed line, the sim build gets an option for
  the DDS domain, default 0, so the hardware build and its behavior stay the same. The hardware
  controller binary is not rebuilt or touched. Until the sim binary takes a domain and S4 (0)
  passes, S4 is blocked.
- Host state: three Hosts in one container must not share an id or a lock. Each Host gets its own
  `XDG_STATE_HOME` and `XDG_RUNTIME_DIR`. The root `dimos run` uses the workstation Host's
  environment.
  The existing isolation check (worker refuses any interface but `lo`) stays as it is. No process
  in the test can reach the LAN or the internet.
- Hardware keeps 5556/5557 on each pc2. Only the sim moves ports, through the existing flags and the
  pc2 graph's `reference_bind` / `feedback_endpoint`.
- The LLM needs the internet, so the sim uses a scripted MCP client. The LLM is checked separately
  (S4 e), outside the namespace, against recording stubs that never reach a robot or a sim.
- CPU: today one two-host sim needs 16 CPUs. Two sims in one namespace need more. The builder
  measures one-robot fleet sim load in S3 and asks for the cpuset needed for S4 (two disjoint
  16-CPU sets in one container, GPU 4) before S4. If h100 cannot give it, the builder reports
  before S4.

### 6.7 pc2 safety gate and Host lifetime (my call, from the builder check)

- The pc2 Host is not always on. It runs only during an operator session. An operator script on
  pc2 (in the isolated folder on 224) starts it, and stops it at the end of the session.
- Before it starts the Host, that script runs the same refusals as `launch.sh --commission … graph`
  today: package and revision check, accepted mount (`torso_to_sensor` not null), no other SONIC
  controller holding `127.0.0.1:5556`, no other graph or Host container. It keeps the container
  limits (`--cpus 2 --memory 4g --cap-drop ALL`, or measured values if the Host needs more).
- Single run per Host life (fixes review finding 3). The start script's checks cannot see a second
  run that arrives later at an already running Host, and upstream `HostDaemon.start()` starts any
  new `run_id`. So the Host itself enforces it: a new Host setting (for example
  `HOST__SINGLE_RUN=true`) makes `start()` accept the first `run_id` and refuse every other
  `run_id` for the rest of the Host's life, even after that run ends. The check and the
  registration of the run happen under the daemon's existing lock, in one step, so two roots that
  call at the same time cannot both pass. A retry of the accepted `run_id` keeps its current
  de-duplication. A new run needs a new Host start, which re-runs the start script's checks. The
  default (setting off) keeps upstream behavior, so the workstation Host is unchanged.
- Second line of defence: `SonicExecutionModule` binds `127.0.0.1:5556` exclusively. If the bind
  fails, the module fails its start and never sends a reference.
- On 224, nothing of B runs outside an operator session, so the event setup cannot be disturbed
  between sessions.

### 6.8 Root loss (my call, from the builder check)

Modules without `.hosted()` run on the workstation's Host daemon, not in the `dimos run` process.
So when only the root dies, the peer half (planner, MovementManager) can keep sending commands, and
the pc2 readiness limit does not trip because the link stays alive. The Host's own root-loss watch
cannot give 2 s: it polls every 5 s, and a failed query counts as alive (review finding 4).

Signal (my call):

- Owner: the `dimos run` root process, and only it. It publishes a heartbeat on a run-scoped zenoh
  key at 10 Hz: `run_id` and a sequence number that only goes up. No module and no Host publishes
  on that key. This is a small, generic change in the root; the G1 modules consume it.
- Judge: `SonicExecutionModule` on the pc2, the module closest to the robot. It records the pc2's
  local monotonic time when it receives a heartbeat with a higher sequence. No clocks are compared
  across machines.
- Mode (my call): heartbeat is required only in the fleet blueprint. A config field on
  `SonicExecutionModule` (for example `require_root_heartbeat`, default off) is set by the fleet
  blueprint, and the fleet validator refuses a fleet graph without it. The existing single-robot
  blueprints (PR #36) and the existing 101-case harness, which builds the pc2 with
  `ModuleCoordinator.build()` and no `dimos run`, keep today's behavior. S0's regression run comes
  before this change, so S3 (h) checks the single-robot path again after it.
- Expiry (fleet mode): no new sequence for 1.0 s. Then the module ends the open navigation request
  (the same path as `stop_walking`, which also sends the async `cancel_navigation` to the peer),
  records the end reason "heartbeat expired", sends the idle reference, and latches. Before the
  first heartbeat, it accepts no request (fail closed).
- No resume: the latch clears only when the operator opens a new request, and only while fresh
  heartbeats arrive. A heartbeat that comes back alone never restarts walking.
- The peer module watches the same heartbeat and stops planning on expiry, but the robot's safety
  depends only on the pc2 side. S3 (g) proves this: it drops the heartbeat at the pc2 only, while
  the peer keeps walking commands coming.
- Sim-only drop switch: the execution module gets a config field, default off, that makes it
  ignore heartbeats while a given file exists (the same pattern as the sim worker's `imu-noise`
  file). The pc2 graph validator refuses a hardware graph with this field set.

Timing in S3: measured from `SIGKILL` on the root to the last non-zero walk command at the sim's
reference port, limit 2 s (1.0 s expiry + up to 0.1 s heartbeat gap + stop path). The latch is
tested in the same run by pausing the root (S3 e), because a new root would need a new Host and a
new execution module. The Host's fragment cleanup is recorded in three times and has a 90 s test limit
in S3's normal loopback setup (S3 f); upstream gives no hard bound, and phase 1 does not change its
defaults. When the root cannot be queried (network split), the Host may
never stop the fragment; the robot is already stopped by the heartbeat, and the fragment stays
harmless until the operator ends the session.

### 6.9 Base branch and the agent model (my call, from the builder check)

The branch builds on fork main, which since 2026-12-10 includes the frontier work (PR #37, merged as
`3832d343fe`). The fleet's pc2 half still has no camera or observe tool in phase 1. The agent
uses fork main's provider routing for `gpt-6*` models (from #37, `67cce4c53d`); the fleet agent
blueprints build on the SONIC navigation agent blueprints as #37 left them.

## 7. Phase 2 outline (not designed here)

Phase 2 gets its own design document after S7. Known topics:

- Clock sync across pc2s (pc2_222's clock was about 990 s behind the workstation on 2026-12-03);
  check upstream `ClockSyncConfigurator`.
- Start at a shared time; stop propagation (one stops, both stop).
- Whole-body token playback. The event session builds a single-robot player for 224 by 12/23;
  whether phase 2 reuses it is decided when phase 2 starts.
- Leg checks and session-chunk length are built for arm motions; whole-body motion needs new
  limits.
- Port 5556 handoff between the navigation execution owner and the motion player on the same robot.
- Upstream Orchestrator for walk-then-dance sequences.

## 8. Left to the builder

- Conflict resolution details in S0, as long as the S0 pass condition holds.
- Host runtime packaging (6.2) and revision handling.
- Exact blueprint names, config fields and the robot list format.
- How the walk harness reaches namespaced modules (6.5).
- The sim layout details (6.6).

## 9. Risks

- The upstream merge touches the navigation stack (ray tracing, A*) that PR #36 validated on
  hardware. S0's sim gate covers simulation only; S5 re-checks hardware.
- `dimos host` has never run on a Jetson pc2. aarch64 wheels, memory and CPU headroom beside the
  SONIC controller are unknown until S2 on hardware (first touched in S5).
- Zenoh over 222's Wi-Fi. The hosted run carries RPC and stream traffic between the workstation and
  pc2, on top of the existing ZMQ link. Wi-Fi loss looks like root loss on the pc2: the 1.0 s
  heartbeat expiry (6.8) may stop 222 on short drops. This is the safe side; if it happens often,
  the builder reports drop counts from S5 before anyone changes the expiry.
- Two sims at once may exceed h100's quiet CPU budget.
