# G1 SONIC navigation on pc2_222: implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Provision and run the SONIC navigation package on pc2_222 (`192.168.0.222`), with the 223 package unchanged in behavior except for the new base image.

**Architecture:** One package, two host profiles. `pc2/hosts.json` holds everything that differs per robot. `assemble.py --host <id>` renders a per-host payload: a `host.env` that `provision.sh` and `launch.sh` source, the configs with the host's IP, and the host's hash files. The native source is the same tree for both hosts (the 223 baseline plus the manipulation and navigation patches); each pc2 builds it with its own toolchain. A new small `Dockerfile.base` replaces the 3-image 223 base chain on both hosts.

**Tech stack:** bash (provision/launch), Python 3.12 (assemble, walk harness), Docker on JetPack R36.4.3, CycloneDDS 0.10.5, uv.

**Spec:** this plan. The decisions come from the 2026-12-01 session: port to 222, keep the Dex3 hands enabled, add `unitree` to the docker group, and use a new small base image.

## Facts this plan rests on (checked on 2026-12-01, read-only)

| Item | 223 (installed) | 222 |
|---|---|---|
| Original GR00T tree | `a9d20b2` + local changes | `087f9ac` + local changes; 7 of the 71 baseline files differ |
| Guard stage | `/home/unitree/dimos-sonic-guard-pc2-223-20261014` | `/home/unitree/dimos-sonic-guard-20261014` |
| Shared controllers | `bc0b17c4…`, `9c6ee5fb…` | original `5526b184…`, guard `c59a9220…` |
| Models | 111 files | ONNX equal; the 2 TensorRT engines differ (device-built) |
| Navigation patch onto the local guard | applies | 7 of 24 hunks fail; **not used**: we build the 223 tree instead |
| `--motor-k[pd]-scale` (222-only source) | n/a | not used by 222's launcher, so nothing is lost |
| Dex3 hands | none, `--disable-dex3-hands` | mounted; **keep enabled** (user decision) |
| Docker for `unitree` | docker group (added 2026-10-09) | permission denied; user adds the group |
| MID360 | accepted mount, 2026-10-15 (= nominal `torso_to_mid360()`) | answers at `.120`; mount not yet checked |
| Planner link | graph relay → `tcp://192.168.0.62:17103` | **new port `17104`**, so a leftover 223 graph cannot reach the 222 planner |
| JetPack, disk | R36.4.3 | R36.4.3, 1.6 TB free |

## Global constraints

- The operator (the user) runs every command on pc2 and every `launch.sh --commission`. Claude runs only read-only `ssh` on 222.
- Nothing on 222 outside the task directory changes. That covers `~/GR00T-WholeBodyControl`, `~/dimos-sonic-guard-20261014`, `~/dimos`, the venvs and the host packages. `provision.sh` proves this with before/after fingerprints.
- Task root on both hosts: `/home/unitree/dimos-navigation-verify-20261009/sonic-navigation-20261013`. Image `dimos-g1-sonic-navigation:20261013`; container `dimos-g1-sonic-navigation-graph-20261013`.
- The 223 profile reproduces today's 223 values exactly: IP, guard stage, controllers, baseline, models, `--disable-dex3-hands` and the torso-to-sensor value.
- No IPs or host paths in code outside `hosts.json`. The walk harness reads `hosts.json` too, so the pc2 graph and the workstation peer get the planner endpoint from one place.
- Every "Commit" step means stage the files and report; the user commits when they ask. Commits have no `Co-Authored-By` trailer. Push with `HEAD:refs/heads/jihun/feat/g1-sonic-navigation-222`.


## Review focus

1. **Wrong host's payload on a pc2.** `launch.sh` and `provision.sh` refuse when `host.env`'s `PC2_HOST_IP` is not one of the host's addresses. Test in Task 3; `provision.sh` uses the same check.
2. **A leftover 223 graph reaches the 222 planner.** Each host has its own `peer_endpoint`; the 222 relay and the 222 peer agree, and 223 keeps `17103`. Tests in Tasks 2 and 5.
3. **An acceptance that does not match what the peer uses.** The peer always uses the nominal `torso_to_mid360()`. The harness refuses an acceptance file for another host, or one whose transform differs from the nominal value. Tests in Task 5.
4. **A hand controller already active on 222.** With hands enabled, `--check-only` blocks on Dex3 command traffic and on missing Dex3 state. Test in Task 4.
5. **223 results unlock 222 motion.** `--prior-session` refuses a session recorded for another pc2. Test in Task 5.

---

### Task 1: Capture 222's host inputs (read-only)

**Files:**
- Create: `dimos/robot/unitree/g1/deploy/sonic_navigation/pc2/hosts/222-native-baseline.json`
- Create: `dimos/robot/unitree/g1/deploy/sonic_navigation/pc2/hosts.json`

**Interfaces:**
- Produces: `hosts.json` = `{"<id>": HostProfile}` with keys:
  - `ip: str`, `ssh: str` (the workstation ssh alias: `pc2` / `pc2_222`);
  - `peer_endpoint: str` (223: `tcp://192.168.0.62:17103`; 222: `tcp://192.168.0.62:17104`);
  - `guard_stage: str`, `shared_controllers: {path: sha256}`, `native_baseline: str` (path relative to `pc2/`), `model_overrides: {relative_path: sha256}`;
  - `dex3_hands: bool`;
  - `torso_to_sensor: list[float] | null`. A non-null value must equal the nominal `torso_to_mid360()` (`[t.x, t.y, t.z, q.x, q.y, q.z, q.w]`), because that is what the peer uses.

- [ ] **Step 1:** On 222, read-only: hash the 71 baseline paths of `inputs/native-baseline.json` under `/home/unitree/GR00T-WholeBodyControl`. Write `{root, captured_unix, head: "087f9ac…", sha256: {...}}` in the same shape as `inputs/native-baseline.json`.
- [ ] **Step 2:** On 222, read-only: `sha256sum --check` the 111 model paths from `inputs/assets-manifest.json`. All 111 must exist. Only the two device-built engines, `policy/sonic_v1_1/encoder_model_encoder.trt` and `policy/sonic_v1_1/policy_model_decoder.trt`, may differ; record their 222 hashes as `model_overrides`. Any other missing or differing path: stop and report it to the user. Do not record it.
- [ ] **Step 3:** Write `hosts.json`. Fill `223` from today's constants: `assemble.py` `SHARED_CONTROLLERS`, `inputs/native-baseline.json`, no overrides, `dex3_hands: false`, and `torso_to_sensor` from `package/config/probe.json`. Fill `222` with steps 1–2, the two controller hashes in the facts table, `dex3_hands: true` and `torso_to_sensor: null`.
- [ ] **Step 4:** Commit: `feat(g1-nav): host profiles for pc2_223 and pc2_222`.

### Task 2: `render_host` in `assemble.py`

**Files:**
- Modify: `pc2/assemble.py`
- Create: `pc2/test_assemble.py`

**Interfaces:**
- Consumes: `hosts.json` (Task 1).
- Produces: `load_hosts() -> dict[str, dict[str, Any]]` (reads `pc2/hosts.json`; Task 5 uses it) and `render_host(profile: dict[str, Any], out: Path) -> None`. `render_host` writes these into `out`:
  - `host.env`, with `PC2_HOST_IP`, `GUARD_STAGE`, `DEX3_HANDS=enabled|disabled` and `BASE_IMAGE=dimos-g1-sonic-navigation-base:20261201`;
  - `shared-controllers.sha256` and `native-baseline.sha256`;
  - `models.sha256`, which is the assets manifest with `model_overrides` applied.

  It also changes `package/config/*.json`: `192.168.0.223` → the host IP, `peer_endpoint` → the profile's, `pc2-223` in the profile name → `pc2-<id>`. In `probe.json` it sets `torso_to_sensor` and `dex3_hands`. It raises `ValueError` when `torso_to_sensor` is not null and not the nominal `torso_to_mid360()`, or when `model_overrides` names a path other than the two TensorRT engines.
- CLI: `assemble.py --host {222,223}` (required). The default output becomes `build/sonic-navigation-pc2/<host>/payload`. The generated manifest goes to `<output>/../manifest.json`, beside its payload. `assemble.py` no longer writes anything under `dimos/`; the tracked `pc2/manifest.json` stays as the read-only 223 comparison fixture.

- [ ] **Step 1: Failing tests** in `test_assemble.py`. Each calls `render_host` on a tmp copy of `package/`; none needs git or a clean HEAD:
  - `test_222_payload_has_no_223_address`: no file under `out` contains `192.168.0.223`; `pc2-graph.json` binds `tcp://192.168.0.222:17101`.
  - `test_222_graphs_use_their_own_planner_endpoint`: `peer_endpoint` is `tcp://192.168.0.62:17104` in both `pc2-graph.json` and `pc2-graph-agentic.json`.
  - `test_222_host_env_enables_hands`: `host.env` has `DEX3_HANDS=enabled` and `GUARD_STAGE=/home/unitree/dimos-sonic-guard-20261014`; `probe.json` has `"dex3_hands": true`.
  - `test_222_models_use_its_own_engines`: the two `.trt` lines carry the 222 hashes; the other 109 match the assets manifest.
  - `test_222_probe_extrinsic_uncommissioned`: `probe.json` `torso_to_sensor` is `null`.
  - `test_non_nominal_mount_refused`: a profile whose `torso_to_sensor` differs from the nominal in one value → `ValueError`.
  - `test_override_outside_engines_refused`: a profile with an override for an `.onnx` path → `ValueError`.
  - `test_223_render_matches_today`: `pc2-graph.json` bytes are unchanged (so `peer_endpoint` stays `17103`); `probe.json` is unchanged except the new `"dex3_hands": false`; `host.env` has `DEX3_HANDS=disabled`.
- [ ] **Step 2:** Run `pytest dimos/robot/unitree/g1/deploy/sonic_navigation/pc2/test_assemble.py -v` → FAIL (`render_host` missing).
- [ ] **Step 3:** Implement `load_hosts`, `render_host` and `--host`. Move `SHARED_CONTROLLERS` and the manifest `target` into the profile. Add `pc2_tools/extrinsic_check.py` to the payload.
- [ ] **Step 4:** The tests pass. (The full `assemble.py --host` run needs a committed HEAD; it is in Task 6.)
- [ ] **Step 5:** Commit: `feat(g1-nav): render a per-host pc2 payload`.

### Task 3: Host-aware provision and launch, small base image

**Files:**
- Create: `pc2/Dockerfile.base`, `pc2/snapshot_environments.py`
- Modify: `pc2/provision.sh`, `pc2/launch.sh`, `pc2/Dockerfile` (default `BASE_IMAGE`), `pc2/assemble.py` (`PACKAGE_FILES` gains `Dockerfile.base` and `snapshot_environments.py`), `pc2/test_sonic_navigation_pc2_launch.py`

**Interfaces:**
- Consumes: `host.env` (Task 2).
- `Dockerfile.base` is `ubuntu:24.04` plus these apt packages: `ca-certificates curl git build-essential cmake pkg-config libgl1 libglib2.0-0 libturbojpeg libsndfile1 portaudio19-dev liblcm-dev iproute2 libgfortran5`. It adds:
  - user `nav` with uid 1001;
  - uv, with `UV_PYTHON_INSTALL_DIR=/opt/navigation/python`, `UV_CACHE_DIR=/opt/navigation/uv-cache` and `UV_LINK_MODE=copy`;
  - CycloneDDS 0.10.5 built into `/opt/cyclonedds`, with the same cmake flags as the archived `g1_navigation_20261009/Dockerfile`.

  It has no nix, Rust, FAST-LIO or DimOS source.
- `snapshot_environments.py` is the archived `g1_navigation_20261009/snapshot_environments.py`, unchanged (the same 1,232-file rule).

- [ ] **Step 1: Failing tests** in `test_sonic_navigation_pc2_launch.py` (the `host` fixture writes a `host.env`):
  - `test_native_command_disables_hands_only_when_host_says_so`: `DEX3_HANDS=disabled` → `command.txt` has `--disable-dex3-hands`; `enabled` → it does not.
  - `test_launch_refuses_payload_for_another_host`: `PC2_HOST_IP=192.168.0.222` on a stub host whose `hostname -I` gives `.223` → exit 1, "payload is for 192.168.0.222".
- [ ] **Step 2:** Run the launch tests → the 2 new tests FAIL.
- [ ] **Step 3:** `launch.sh` and `provision.sh` source `$package/host.env`, refuse when `PC2_HOST_IP` is not in `hostname -I`, and use `$GUARD_STAGE`. `launch.sh` native adds `--disable-dex3-hands` only when `DEX3_HANDS=disabled`. `provision.sh` changes in three ways:
  - (a) If `$verify_root/environment-before.sha256` is missing, it writes it with `python3 snapshot_environments.py` before the first snapshot.
  - (b) If `$BASE_IMAGE` is missing, it builds it with `docker build --network host -f Dockerfile.base`. Either way, it records `docker image inspect --format '{{.Id}}'` in `$log/base-image.id`, replacing the pinned `base_image_id`. The reviewer checks this by reading the script; `provision.sh` has no unit test.
  - (c) The native-tests assertion stays as it is.
- [ ] **Step 4:** The launch tests pass (all of them, old and new).
- [ ] **Step 5:** Commit: `feat(g1-nav): host-aware pc2 provision and launch on a small base image`.

### Task 4: Readiness probe watches the Dex3 hands

**Files:**
- Modify: `pc2_tools/readiness_probe.py`, `pc2_tools/test_readiness_probe.py`

**Interfaces:**
- Consumes: `probe.json` `dex3_hands` (Task 2).
- When `dex3_hands` is true, the probe also opens readers, never writers:
  - `rt/dex3/left/cmd`, `rt/dex3/right/cmd` (`HandCmd_`): it counts samples as `hand_cmd_traffic_samples`, and adds both topics to the command-writer list it already records;
  - `rt/dex3/left/state`, `rt/dex3/right/state` (`HandState_`): it reports `hand_state: {"left": n, "right": n}` sample counts.
  - Both types come from `unitree_sdk2py.idl.unitree_hg.msg.dds_`. When `dex3_hands` is false, nothing changes.
- `probe_topics(config: dict[str, Any]) -> list[str]` returns every DDS topic the probe reads. With `dex3_hands: true` it adds the four Dex3 topics.
- The report copies `dex3_hands` from the config. `verdict()` uses it as the expected hand mode:
  - expected true: `hand_evidence_missing` when `hand_cmd_traffic_samples` or `hand_state` is absent; `active_hand_commands` when `hand_cmd_traffic_samples > 0`; `hand_state_unready:<side>` when a side has 0 samples;
  - expected false (223): no hand checks, as today.

- [ ] **Step 1: Failing tests** (offline):
  - `test_222_config_reads_all_hand_topics`: `probe_topics` on the `probe.json` that `render_host` writes for 222 contains `rt/dex3/left/cmd`, `rt/dex3/right/cmd`, `rt/dex3/left/state` and `rt/dex3/right/state`.
  - `test_222_report_without_hand_evidence_blocks`: a ready report with `dex3_hands: true` and no hand keys → `hand_evidence_missing`.
  - `test_hand_command_traffic_blocks`: `dex3_hands: true`, `hand_cmd_traffic_samples: 5` → `active_hand_commands`.
  - `test_missing_hand_state_blocks`: `dex3_hands: true`, `hand_state: {"left": 40, "right": 0}` → `hand_state_unready:right`.
  - `test_223_report_without_hands_is_unchanged`: today's ready report with `dex3_hands: false` → no new issues.
- [ ] **Step 2:** Run → FAIL. **Step 3:** Implement. **Step 4:** `pytest dimos/robot/unitree/g1/deploy/sonic_navigation/pc2_tools -q` passes.
- [ ] **Step 5:** Commit: `feat(g1-nav): readiness probe blocks on active Dex3 commands`.

### Task 5: Walk harness picks the pc2

**Files:**
- Modify: `workstation/walk_harness.py`, `workstation/test_walk_harness.py`, `workstation/test_walk_harness_session.py`
- Rename: `workstation/extrinsic-acceptance.json` → `workstation/extrinsic-acceptance-223.json`, adding `"host": "223"`

**Interfaces:**
- Consumes: `load_hosts()` (Task 2).
- `--pc2 {223,222}` (default `223`) selects, from `hosts.json`:
  - the ssh alias;
  - `cloud` and `state` on the host IP (`:17101`, `:17102`) and `link_bind` = the host's `peer_endpoint`;
  - the default acceptance file `extrinsic-acceptance-<id>.json`.

  `ENDPOINTS` and `PC2` go away. `results.json` records `"pc2": "<id>"` and the chosen endpoints.
- The acceptance check requires `accepted is True`, `mount == MOUNT`, `host == <id>`, and `torso_to_sensor_xyz_xyzw` equal to the nominal `torso_to_mid360()` within `1e-9`.
- `prior_passed(sessions, token, pc2)` refuses a session whose `results.json` `pc2` is missing or differs.

- [ ] **Step 1: Failing tests:**
  - `test_pc2_222_uses_its_alias_and_endpoints`: `agent_command` starts with `ssh -o BatchMode=yes pc2_222`; `cloud`/`state` use `192.168.0.222`; `link_bind` is `tcp://192.168.0.62:17104`.
  - `test_222_relay_and_peer_agree`: the `peer_endpoint` in `render_host`'s 222 `pc2-graph.json` equals the harness's 222 `link_bind`.
  - `test_223_keeps_its_endpoint`: the 223 `link_bind` is `tcp://192.168.0.62:17103`.
  - `test_222_without_acceptance_refuses`: a missing `extrinsic-acceptance-222.json` → `SystemExit` naming the file.
  - `test_copied_223_acceptance_refused_for_222`: the 223 file passed with `--pc2 222` → `SystemExit`.
  - `test_acceptance_with_other_transform_refused`: one transform value changed → `SystemExit`.
  - `test_prior_session_from_other_pc2_refused`: a 223 `results.json` imported with `--pc2 222` → `SystemExit`.
- [ ] **Step 2:** Run → FAIL. **Step 3:** Implement. **Step 4:** `pytest dimos/robot/unitree/g1/deploy/sonic_navigation -q`: all pass except the known `test_map_refresh.py` failure (the Task 6 baseline), which Task 6 step 6 fixes.
- [ ] **Step 5:** Commit: `feat(g1-nav): walk harness selects pc2_223 or pc2_222`.

### Task 6: README, checks, payload and image check, PR

- [ ] **Step 1:** `README.md`:
  - per-host provisioning (`assemble.py --host`);
  - the 222 one-time steps: the docker group, then `sudo jetson_clocks` after each boot;
  - the mount check and the update path of Task 7 step 5;
  - `--pc2 222` for the walk harness, and the first-session order;
  - `192.168.0.222:9990` for the agent.
- [ ] **Step 2:** `pre-commit run --all-files`, `mypy` on the deploy package, `pytest dimos/robot/unitree/g1 -q`. Baseline from 2026-12-01: 1 known failure, `RayTracingVoxelMap` "unknown field `pre_trace_subsample`" (the stale ray-map binding). Any other failure is new and must be fixed or reported.
- [ ] **Step 3:** Ask the user to commit. The rest of this task needs a committed HEAD, because `assemble.py` archives the DimOS source from HEAD and refuses changes under `dimos/`.
- [ ] **Step 4:** From one clean checkout, run in this order: `.venv/bin/python -m dimos.robot.unitree.g1.deploy.sonic_navigation.pc2.assemble --host 223`, then `.venv/bin/python -m dimos.robot.unitree.g1.deploy.sonic_navigation.pc2.assemble --host 222`. Both succeed. Then:
  - `git status --porcelain dimos/` is empty (nothing written into the source);
  - `build/sonic-navigation-pc2/223/manifest.json` `native` section equals the tracked `pc2/manifest.json` `native` section.
- [ ] **Step 5: Workstation image check.** Build `Dockerfile.base`, then the navigation image from the 222 payload, then `docker run --rm --network none … smoke.py`. The smoke JSON must report ok. This is x86, so it checks the recipe, not ARM64.
- [ ] **Step 6: Workstation map check.** The workstation peer runs `RayTracingVoxelMap`, so the image smoke test does not cover it. On the workstation that hosts the peer, run `pytest dimos/robot/unitree/g1/deploy/sonic_navigation/workstation/test_map_refresh.py -v -rs`. It must PASS; a skip (no binary) does not count. If it fails with "unknown field `pre_trace_subsample`", rebuild `dimos/mapping/ray_tracing/rust/result/bin/voxel_ray_tracing` from the current source with cargo (as done on 2026-11-27) and run the test again. The rebuilt binary is a build output and is not committed.
- [ ] **Step 7:** Push and open a draft PR on the fork. Merge after review.

### Task 7: Operator steps on 222 (the user runs these)

1. `sudo usermod -aG docker unitree`, then log in again. Check: `docker ps` works as `unitree`.
2. Workstation: copy the payload that Task 6 built and checked, `build/sonic-navigation-pc2/222/payload`, to `…/sonic-navigation-20261013/package/` on 222. Do not assemble again.
3. 222, in `package/`: `bash provision.sh`. Expect native tests: everything passes except `FK.TestFKAndGlobalVelocities`. The fingerprints, the original source and both shared controllers must be unchanged.
4. `bash launch.sh --check-only`. Expect blocking = `[extrinsic_uncommissioned]` only. Any `active_hand_commands` or `hand_state_unready:*` stops here.
5. **Mount check and update.** The operator stands the robot with SONIC (`--commission … native`, then `start`; planner IDLE). `graph` stays refused until the accepted payload is installed. Run `bash launch.sh --mount-check 222 N` for N = 1, 2, 3 and review the results with Claude; each result must record `robot: "222"` and the provisioned `image_id`. After the third capture, the operator stops SONIC with the operator shutdown (`O`/`o` in the native terminal, robot supported) and confirms `pgrep -af g1_deploy_onnx_ref` prints nothing; `stop.sh` stops only the graph. Provisioning needs no SONIC process. The install from commit 9caa7eb2fa has no `--mount-check`, so it is set aside first and the payload from the review-fix commit is provisioned (the base image is reused).
   - If the nominal mount is accepted, Claude writes `workstation/extrinsic-acceptance-222.json` (`host: "222"`, the nominal transform) and sets the 222 `torso_to_sensor` in `hosts.json` to that value. The user commits. Re-assembly needs that commit.
   - The update path is the README's replacement procedure, the same one used for 223:
     - set the task aside as `sonic-navigation-20261013.attempt1-pre-mount`;
     - keep the old image as `docker image tag dimos-g1-sonic-navigation:20261013 dimos-g1-sonic-navigation:20261013-attempt1`, then `docker rmi dimos-g1-sonic-navigation:20261013`;
     - re-assemble into a new folder, `.venv/bin/python -m dimos.robot.unitree.g1.deploy.sonic_navigation.pc2.assemble --host 222 --output build/sonic-navigation-pc2/222-mount/payload`, copy that payload, and run `provision.sh` again (the base image is reused).
   - If the nominal mount is not accepted, stop. A measured mount needs a peer change, which is out of this plan.
6. `bash launch.sh --check-only` again. Blocking must be `[]`.
7. First session (needs Task 6 step 6 passed on this workstation): `native`, `start` and `graph`, then the walk harness `--pc2 222` in this order: `idle` → `operator_stop` → `forward_010`. Watch the hands; this is their first run with navigation.

## Not in this plan

- Porting the navigation patch onto 222's local guard source (the 7 failing hunks). Add it only if the 223 tree fails to build or to run on 222.
- 222's motor gain scaling option (`--motor-k[pd]-scale`). 222's launcher doesn't use it.
- A measured (non-nominal) mount for the peer. Today the peer uses only the nominal `torso_to_mid360()`.
- Re-provisioning 223. Its next provision also uses the new base image and needs the renamed acceptance file.
