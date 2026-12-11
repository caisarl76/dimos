# G1 Multi-Robot (Upstream Namespace + Hosted) Phase 1 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** One `dimos run` and one agent send walk commands to G1 robots 222 and 224, each robot's pc2 half hosted on its own pc2 through `dimos host`, with no regression in single-robot SONIC navigation.

**Architecture:** Start from fork main `3832d343fe` (#41 upstream sync to `c1ff37f820`, #37 frontier) and merge upstream main `2e3d6a9508` into it. Add generic pieces to upstream code (qualified MCP tool names, a single-run Host, a root heartbeat, validators on the hosted entry point) and G1 pieces (namespaced frames, fleet-mode heartbeat in the SONIC modules, a fleet blueprint: per robot, pc2 half hosted on `g1-<id>`, peer half + skills local, all under `.namespace("g1_<id>", share_tf=False)`). Prove the S2 premises first (Hosts, cross-Host skills, DDS domains), then build the stop path and the fleet, then sim S3/S4, then hardware 222, 224, both.

**Tech Stack:** Python 3.12, dimOS (blueprints, `dimos/hosted`), zenoh, ZMQ (`sonic_navigation_link.py`), CycloneDDS 11.1 (Python side; the native controller keeps its own `libddsc`), MuJoCo sim + native SONIC controller (C++), Docker on h100 and on pc2 (aarch64 Jetson), bash (pc2 launcher), pytest.

**Spec:** `docs/superpowers/specs/2026-12-08-g1-multi-robot-upstream-design.md` (approved 2026-12-10). Section numbers below (6.3, S3 (e), …) refer to it.

## Global Constraints

- Work only in worktree `/home/jihun/work/dimos-g1-multi-upstream`, branch `jihun/feat/g1-multi-upstream`. Local commits allowed; never push without asking the user. No `Co-Authored-By` trailers (fork CI rejects them).
- Base: fork main `3832d343fe`. Upstream target: `2e3d6a9508` (16 commits past fork main's upstream base `c1ff37f820`), not a newer upstream head. The earlier attempt on fork main `53f9d6d53e` is kept on `jihun/chore/g1-multi-upstream-s0-stale` for reference only.
- Dependency policy is fork main's (#41 decisions): Python 3.12 (`.python-version`, `requires-python <3.13`); `pyproject.toml` declares `cyclonedds>=11.1.0` and `unitree-sdk2py-dimos>=1.0.4`; `uv.lock` resolves them to 11.1.0 and 1.0.4. pc2 base image `dimos-g1-sonic-navigation-base:20261208-cdds11` (CycloneDDS C lib 11.1.0).
- MID-360 mount: `dimos/robot/unitree/g1/sonic_navigation_mount.py` (#41) reads the mount from `g1.urdf` and adds the 180 degree roll for the upside-down MID-360 (`torso_to_mid360()`, `nominal_mount()`). `assemble.py` refuses a profile whose `torso_to_sensor` is not `nominal_mount()`. Each robot still needs its own accepted mount check (`launch.sh --mount-check <id> <N>`, 3 captures) before a navigation start; 224 keeps `torso_to_sensor: null` until then.
- Sim image on h100: `jihun/dimos-a2-sim:20261208` matches fork main's lock for the nav stack (only optional extras missing). A merge that changes the lock gets a derived image whose recipe is kept next to `run.sh`. `run_two_host.sh` sets `ulimit -l 524288` (512 MiB, #37); check `/proc/<pid>/limits` of the sim processes in each image once (64 MiB dropped `global_map`).
- Network: company LAN 192.168.0.x. Hosts listen on the LAN interface (`iface/<name>`) or loopback, never `0.0.0.0`. McpServer binds an explicit address. Do not recommend wired Ethernet for 222.
- 224 (`pc2_1`, 192.168.0.224): no `dimos host install`, nothing outside `/home/unitree/dimos-multi-upstream/`, guard stage is a copy. The 12/23 event setup must stay unchanged (Task 16 defines the comparison). Every hardware run on 224 needs the user's go-ahead that day.
- The user runs every pc2 command. The operator starts SONIC, stands the robot, opens each navigation request. The agent never begins a request.
- One owner of `127.0.0.1:5556` per robot (navigation `SonicExecutionModule`); pc2 starts are refused beside any SONIC controller that is not the task's own binary (`launch.sh` `foreign_controllers()`).
- Agent model `gpt-6.2-astra` via genon.
- Sim: h100 Docker (`run.sh`), GPU 4, 16 CPUs per two-host sim (`--cpuset-cpus`). Do not give one sim more CPUs.
- Tool names: `<namespace with "/" → "__">__<function>`, description prefix `[robot <namespace>] `.
- Heartbeat: key `dimos/runs/{run_id}/heartbeat`, 10 Hz, payload `{"run_id": str, "seq": int}`, expiry 1.0 s on the receiver's monotonic clock, required in fleet mode only.
- Sim ports: 222 reference/feedback 18556/18557, 224 18656/18657; peer link 17104 (222), 17105 (224); DDS domain 1 (222 pair), 2 (224 pair). Hardware stays domain 0 and 5556/5557.
- Fast-test known failures on fork main: the failing ids in `~/g1-fleet-evidence/s0/baseline-junit.xml` (Task 0 Step 2; LFS-backed tests fail in a worktree without LFS objects).
- Evidence of any run is written outside the worktree while the run lasts (`~/g1-fleet-evidence/<session>/`) and committed only after the session (Task 14): `dimos host` compares a revision that includes uncommitted changes.

## Review Focus

1. Single-run Host after its run ended: a retry of the same `run_id` must also be refused (upstream would start it again) — test in Task 2.
2. A heartbeat with a repeated or lower `seq` (re-delivery, a second root with the same run id) must not refresh freshness — test in Task 3.
3. A namespaced skill whose `_execution` or `_peer` Spec resolves to the other robot's module — Task 9 asserts each namespace's references resolve inside it, and the fleet validator rejects a graph where they do not.
4. A goal for the old `request_id` arriving after a heartbeat expiry, while heartbeats are fresh again — refused (Task 8).
5. Final configuration differs from the blueprint. Seen by the root (root CLI or config overrides) → refused before any fragment starts (Task 9). Only on a Host (a pc2 Host's own environment sets `require_root_heartbeat=false` or `heartbeat_drop_flag`) → the module refuses to start in that fragment, sends no reference, and the run's other fragments are stopped (Task 8 unit test, Task 9 hosted test).

## Execution order

0 → 1 → 2 → 3 → 4 → 5 → 6 (S2 gate: Tasks 2–6 pass) → 7 → 8 → 9 → 10 (S3) → 11 (S4) → 12 → 13 → 14 → 15 (S5) → 16 (S6) → 17 (S7). A step starts only after the one before it passed (spec 6.1).

---

## File Structure

| File | Responsibility |
|---|---|
| `dimos/agents/mcp/mcp_server.py` (modify), `test_mcp_server_qualified_names.py` (new) | qualified tool names, collision error |
| `dimos/hosted/config.py`, `daemon.py` (modify), `test_daemon.py` (modify) | `single_run` |
| `dimos/hosted/protocol.py`, `deploy.py` (modify), `heartbeat.py`, `test_heartbeat.py` (new) | root heartbeat |
| `dimos/hosted/deploy.py` (modify), `dimos/core/coordination/blueprints.py`, `module_coordinator.py` (modify) | validators and placement checks on the hosted entry point |
| `dimos/robot/unitree/g1/deploy/sonic_navigation/pc2/checks.sh` (new), `launch.sh` (modify), `test_sonic_navigation_pc2_launch.py` (modify) | shared pc2 refusals |
| `dimos/robot/unitree/g1/deploy/fleet/` (new) | `Dockerfile.host`, `host_start.sh`, `stand_in_hosts.sh`, `release.sh`, `README.md`, `test_host_start.py` |
| `dimos/robot/unitree/g1/test_fleet_cross_host_skills.py` (new) | S2 (b), and the three-Host fixture reused by Task 9 |
| `docs/artifacts/g1_navigation_sonic_20261013/demo_navigation_sim_worker.py`, `demo_navigation_sim.py` (modify), `native-dds-domain.patch` (new, if needed) | per-pair DDS domain |
| `dimos/robot/unitree/g1/sonic_navigation_frames.py` (new); sensor, peer, skills modules (modify) | namespaced frames |
| `dimos/robot/unitree/g1/sonic_execution_module.py`, `sonic_navigation_peer_module.py` (modify) | fleet-mode heartbeat |
| `dimos/robot/unitree/g1/sonic_navigation_fleet.py`, `blueprints/navigation/unitree_g1_sonic_navigation_fleet{,_agentic}.py` (new); `unitree_g1_sonic_navigation_{pc2,peer}.py`, `sonic_navigation_graph.py` (modify) | fleet blueprints and validator |
| `dimos/robot/unitree/g1/sonic_navigation_telemetry.py`, `deploy/sonic_navigation/workstation/fleet_walk_agent.py` (new); `walk_harness.py`, `peer_host.py` (modify) | harness inside a fleet run |
| `docs/artifacts/g1_multi_upstream_20261210/` (new) | S0 evidence, fleet sim harness, LLM check, hardware evidence |

---

### Task 0: S0 — fork main `3832d343fe` + upstream `2e3d6a9508`

**Files:** whole tree (merge); `dimos/robot/all_blueprints.py` (regenerated); `docs/artifacts/g1_multi_upstream_20261210/s0/` (evidence).

- [ ] **Step 1: Branch** — `jihun/feat/g1-multi-upstream` = fork main `3832d343fe` + the design/plan commit only. Earlier S0 fixes are re-applied only where the problem shows again on this base.

- [ ] **Step 2: Baseline at the branch head (fork main code)**

```bash
B=~/g1-fleet-evidence/s0; mkdir -p $B; git rev-parse HEAD > $B/baseline-sha.txt
uv run pytest -q -p no:cacheprovider --junitxml=$B/baseline-junit.xml > $B/baseline-pytest.log 2>&1; echo $? > $B/baseline-exit.txt
```
Plus one 101-case two-host sim on h100 at the same SHA (image `20261208`), with the memlock of the sim processes recorded (`h100-memlock-*.txt`). Expected: the known failures only; sim 101/101, or the failing cases recorded as the baseline.

- [ ] **Step 3: Merge and resolve** — `git merge --no-ff --no-commit 2e3d6a9508`. Rule: take upstream code; keep fork main's G1 SONIC behavior and the #41 decisions (dependency policy and mount above, upstream `ci.yml` with fork policy). `uv lock` if `pyproject.toml` changed. Rebuild the Rust natives if their sources changed (`cargo build --release` in the pointlio and ray_tracing crates, rustup 1.92; `result/bin/<name>` links to `target/release/<name>`). Then `uv sync && uv run pytest dimos/robot/test_all_blueprints_generation.py -q` (regenerates the registry).

- [ ] **Step 4: Commit the merge before any test**

```bash
git add -A && git status --short   # only merge files; no docs/superpowers changes
git commit -m "merge: upstream main 2e3d6a9508 into g1 multi-upstream"
git rev-parse HEAD > ~/g1-fleet-evidence/s0/merge-sha.txt
```

- [ ] **Step 5: Local suites at the final merge SHA**

```bash
B=~/g1-fleet-evidence/s0
uv run pytest -q -p no:cacheprovider --junitxml=$B/merge-junit.xml > $B/merge-pytest.log 2>&1; echo $? > $B/merge-exit.txt
uv run pytest dimos/robot/unitree/g1 -q --junitxml=$B/g1-junit.xml > $B/g1-pytest.log 2>&1; echo $? > $B/g1-exit.txt
```
Expected: failing ids in `merge-junit.xml` ⊆ baseline failing ids, or each extra one shown to be environmental (a direct check in the evidence); `g1-exit.txt` is `0` (includes SONIC navigation and dual-arm tests).

- [ ] **Step 6: 101-case two-host sim on h100 at the same SHA** — sync the worktree at `merge-sha.txt` (rsync, `sync_h100_multi.sh` pattern) and record `git rev-parse HEAD` in the evidence; same CPU set, GPU and memlock as Step 2; image `20261208` or a derived one if the lock changed.
Expected: one full pass. A case from issue #34 that fails counts as flaky only if it also fails at `baseline-sha.txt`; re-run it there to show it.

- [ ] **Step 7: Commit the evidence** — copy `~/g1-fleet-evidence/s0` to `docs/artifacts/g1_multi_upstream_20261210/s0/`; `git commit -m "test(g1): S0 merge evidence"`.

---

### Task 1: S1 — qualified MCP tool names

**Files:** Modify `dimos/agents/mcp/mcp_server.py` (`on_system_modules`, `_handle_tools_list`, tool lookup). Test `dimos/agents/mcp/test_mcp_server_qualified_names.py`.

**Interfaces:**
- Produces: `qualified_tool_name(instance_name: str | None, func_name: str) -> str`. `app.state.skills_by_name` and `app.state.rpc_calls` keyed by the qualified name; `RpcCall` keeps the real `func_name` as the method.

- [ ] **Step 1: Write the failing tests**

```python
def test_plain_name_without_namespace():
    assert qualified_tool_name("sonicnavigationskills", "walk_to") == "walk_to"
    assert qualified_tool_name(None, "walk_to") == "walk_to"

def test_namespace_prefix():
    assert qualified_tool_name("g1_222/sonicnavigationskills", "walk_to") == "g1_222__walk_to"
    assert qualified_tool_name("fleet/g1_222/sonicnavigationskills", "walk_to") == "fleet__g1_222__walk_to"

def test_two_namespaced_copies_give_two_tools(fake_modules):
    # two RPCClient stand-ins: instance_name "g1_222/skills", "g1_224/skills";
    # get_skills() -> [SkillInfo(class_name="Skills", func_name="walk_to", args_schema=SCHEMA)]
    server.on_system_modules(fake_modules)
    tools = {t["name"]: t for t in _handle_tools_list(1, app.state.skills)["result"]["tools"]}
    assert sorted(tools) == ["g1_222__walk_to", "g1_224__walk_to"]
    assert tools["g1_224__walk_to"]["description"].startswith("[robot g1_224] ")
    assert app.state.rpc_calls["g1_224__walk_to"]  # bound to the g1_224 module's remote_name

def test_real_collision_fails_at_startup(fake_modules_same_namespace):
    with pytest.raises(RuntimeError, match="g1_222__walk_to"):
        server.on_system_modules(fake_modules_same_namespace)
```
- [ ] **Step 2: Run** `uv run pytest dimos/agents/mcp/test_mcp_server_qualified_names.py -v` → FAIL (`qualified_tool_name` not defined).
- [ ] **Step 3: Implement** — namespace = `instance_name.rpartition("/")[0]`; empty → `func_name`, else `namespace.replace("/", "__") + "__" + func_name`. `on_system_modules` raises `RuntimeError` naming the tool and both modules on a duplicate. The description prefix only when namespaced. Capability holders and `dimos mcp call` use the qualified name.
- [ ] **Step 4: Run** `uv run pytest dimos/agents/mcp -q` → PASS.
- [ ] **Step 5: Commit** `feat(mcp): qualified tool names for namespaced skills; collisions fail at startup`

---

### Task 2: S2 (c) — single-run Host

**Files:** Modify `dimos/hosted/config.py` (`HostConfig.single_run: bool = False`), `dimos/hosted/daemon.py` (`HostDaemon.start`). Test `dimos/hosted/test_daemon.py`.

**Interfaces:**
- Produces: env `HOST__SINGLE_RUN=true`; refusal `RuntimeError("Host <name> accepts one run per start; it took <run_id>")` from `start()`.

- [ ] **Step 1: Write the failing tests** (reuse the fixtures in `test_daemon.py`)

```python
def test_single_run_refuses_other_run(single_run_daemon, fragment_for):
    single_run_daemon.start(fragment_for("run-a"))
    with pytest.raises(RuntimeError, match="accepts one run"):
        single_run_daemon.start(fragment_for("run-b"))
    assert single_run_daemon.status("run-a").state == "running"

def test_single_run_same_id_retry_is_deduplicated(single_run_daemon, fragment_for):
    single_run_daemon.start(fragment_for("run-a"))
    pid = single_run_daemon._deployments["run-a"].process.pid
    single_run_daemon.start(fragment_for("run-a"))
    assert single_run_daemon._deployments["run-a"].process.pid == pid
    assert single_run_daemon.describe().active_run_ids == ("run-a",)

def test_single_run_refuses_after_run_ended(single_run_daemon, fragment_for):
    single_run_daemon.start(fragment_for("run-a")); single_run_daemon.stop("run-a")
    for run_id in ("run-a", "run-c"):
        with pytest.raises(RuntimeError, match="accepts one run"):
            single_run_daemon.start(fragment_for(run_id))

def test_single_run_concurrent_starts_one_wins(single_run_daemon, fragment_for):
    results = safe_thread_map(["run-a", "run-b"], lambda r: _try(single_run_daemon.start, fragment_for(r)))
    assert sum(isinstance(r, RuntimeError) for r in results) == 1

def test_default_keeps_upstream_behavior(daemon, fragment_for):
    daemon.start(fragment_for("run-a")); daemon.start(fragment_for("run-b"))
    assert set(daemon.describe().active_run_ids) == {"run-a", "run-b"}
```
- [ ] **Step 2: Run** `uv run pytest dimos/hosted/test_daemon.py -k single_run -v` → FAIL.
- [ ] **Step 3: Implement** — `_accepted_run_id: str | None`. Inside the existing `with self._lock:` block of `start()`, after `_refresh_locked()` and before the de-dup check: if `single_run`, `_accepted_run_id` is set, and (`fragment.run_id != _accepted_run_id` or the accepted run is no longer in `_deployments`) → raise. Set `_accepted_run_id` in the same block before `process.start()`.
- [ ] **Step 4: Run** `uv run pytest dimos/hosted -q` → PASS.
- [ ] **Step 5: Commit** `feat(hosted): HOST__SINGLE_RUN accepts one run per Host start`

---

### Task 3: S2 (d) — root heartbeat

**Files:** Modify `dimos/hosted/protocol.py` (`RUN_HEARTBEAT_KEY = "dimos/runs/{run_id}/heartbeat"`), `dimos/hosted/deploy.py` (start the publisher right after the run liveliness token, in the same `ExitStack`). Create `dimos/hosted/heartbeat.py`. Test `dimos/hosted/test_heartbeat.py`.

**Interfaces:**
- Produces:
  - `class HeartbeatWatch(expiry_s: float = 1.0, clock: Callable[[], float] = time.monotonic)`: `observe(seq: int) -> None`, `fresh() -> bool`, `seen() -> bool`.
  - `root_heartbeat(session: zenoh.Session, run_id: str, period_s: float = 0.1) -> ContextManager[None]`.
  - `subscribe_root_heartbeat(run_id: str, g: GlobalConfig, on_seq: Callable[[int], None]) -> Callable[[], None]` (returns undeclare). Session from `default_session_pool`, configured from `g` with the same builder the merged tree's zenoh transport uses.

- [ ] **Step 1: Write the failing tests**

```python
def test_watch_fresh_then_expires():
    t = [0.0]; w = HeartbeatWatch(expiry_s=1.0, clock=lambda: t[0])
    assert not w.fresh() and not w.seen()
    w.observe(1); assert w.fresh()
    t[0] = 0.99; assert w.fresh()
    t[0] = 1.01; assert not w.fresh()

def test_repeated_or_lower_seq_does_not_refresh():
    t = [0.0]; w = HeartbeatWatch(clock=lambda: t[0])
    w.observe(5); t[0] = 0.9; w.observe(5); w.observe(4)
    t[0] = 1.05; assert not w.fresh()

def test_publisher_reaches_subscriber(zenoh_pair):  # linked sessions, as test_daemon's root fixtures
    seqs = []
    undeclare = subscribe_root_heartbeat("run-1", zenoh_pair.global_config, seqs.append)
    with root_heartbeat(zenoh_pair.root_session, "run-1"):
        wait_until(lambda: len(seqs) >= 5, timeout=2.0)
    assert seqs == sorted(seqs) and len(set(seqs)) == len(seqs)
    undeclare()

def test_other_run_id_ignored(zenoh_pair): ...   # publisher "run-2" -> subscriber "run-1" sees nothing

def test_sigkill_root_expires_within_1s():       # S2 (d)
    # child process runs root_heartbeat; parent watches; os.kill(child, SIGKILL)
    # assert not watch.fresh() at most 1.1 s after the kill
```
- [ ] **Step 2: Run** `uv run pytest dimos/hosted/test_heartbeat.py -v` → FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** `uv run pytest dimos/hosted -q` → PASS.
- [ ] **Step 5: Commit** `feat(hosted): root heartbeat on dimos/runs/{run_id}/heartbeat`

---

### Task 4: S2 (a) — Host runtime and shared pc2 refusals

**Files:**
- Create `dimos/robot/unitree/g1/deploy/sonic_navigation/pc2/checks.sh`: move `foreign_controllers`, `verify_package` and the `graph`-branch refusals out of `launch.sh` **unchanged**, as functions: `refuse_unaccepted_mount` (payload `package/package/config/probe.json` `torso_to_sensor` null), `refuse_foreign_controllers` (`foreign_controllers` non-empty), `refuse_existing_container <name>`. `launch.sh` sources it; its behavior and messages stay the same.
- Modify `dimos/robot/unitree/g1/deploy/sonic_navigation/pc2/assemble.py`: add `"checks.sh"` to `PACKAGE_FILES` (the payload copies only listed top-level scripts).
- Modify `pc2/launch.sh` and `pc2/provision.sh`: `verify_root="${SONIC_NAV_VERIFY_ROOT:-/home/unitree/dimos-navigation-verify-20261009}"`, the provisioned image tag from `SONIC_NAV_IMAGE_TAG` and the base image tag from `SONIC_NAV_BASE_TAG` (defaults: today's tags). When `SONIC_NAV_BASE_TAG` is set and that tag does not exist, `provision.sh` builds the base under that tag only, never under the shared one. Defaults keep 222/223 behavior byte-for-byte; 224's isolated install sets all of them inside its folder (Task 16).
- Create `dimos/robot/unitree/g1/deploy/fleet/host_start.sh` (pc2): args `--robot <id> --lan-iface <name> --workstation <ip>:<port>`. Sources `checks.sh`; runs `verify_package`, `refuse_unaccepted_mount`, `refuse_foreign_controllers`, `refuse_existing_container` for both the graph container and the Host container; then `docker run --rm --network host --cpus 2 --memory 4g --cap-drop ALL` the Host image with `HOST__NAME=g1-<id>`, `HOST__TAGS=g1,robot=<id>`, `HOST__LISTEN=tcp/127.0.0.1:7447,iface/<lan iface>`, `HOST__CONNECT=tcp/<workstation>`, `HOST__SINGLE_RUN=true`, own `XDG_STATE_HOME`/`XDG_RUNTIME_DIR` under the folder it runs from. Like `graph`, it runs no full readiness probe (SONIC is already running then).
- Create `dimos/robot/unitree/g1/deploy/fleet/Dockerfile.host` (FROM the image built from `pc2/Dockerfile.base`; copies the checkout at the release commit; `CMD dimos host start -f`).
- Create `dimos/robot/unitree/g1/deploy/fleet/stand_in_hosts.sh`: one workstation Host + N stand-in Hosts as processes, each with its own `XDG_STATE_HOME`, `XDG_RUNTIME_DIR`, `HOST__LISTEN=tcp/127.0.0.1:<port>`, `HOST__SINGLE_RUN=true` for stand-ins; `--workstation-only` starts just the workstation Host (LAN listen); prints the env for the root (the workstation Host's).
- Test: `dimos/robot/unitree/g1/deploy/sonic_navigation/pc2/test_sonic_navigation_pc2_launch.py` (unchanged cases stay green), new `dimos/robot/unitree/g1/deploy/fleet/test_host_start.py` (offline, with the `SONIC_PROC_ROOT`/`SONIC_SYSFS_ROOT` overrides and a fake `docker` on `PATH`, as the launch test does).

- [ ] **Step 1: Write the failing tests** (`test_host_start.py`)

```python
def test_allowed_controller_only_starts_host(fake_pc2):
    fake_pc2.controller(exe=fake_pc2.task_binary)               # this task's binary
    r = fake_pc2.run("host_start.sh", "--robot", "222", "--lan-iface", "wlan0", "--workstation", "192.168.0.62:7447")
    assert r.returncode == 0 and fake_pc2.docker_runs() == ["host"]

def test_foreign_subscriber_beside_allowed_refuses(fake_pc2):
    fake_pc2.controller(exe=fake_pc2.task_binary)
    fake_pc2.controller(exe="/home/unitree/GR00T-WholeBodyControl/gear_sonic_deploy/target/release/g1_deploy_onnx_ref")
    r = fake_pc2.run("host_start.sh", ...)
    assert r.returncode != 0 and "not owned by this task" in r.stderr and fake_pc2.docker_runs() == []

def test_unaccepted_mount_refuses(fake_pc2): ...     # torso_to_sensor null -> no docker run
def test_existing_graph_container_refuses(fake_pc2): ...

def test_assembled_payload_launcher_loads_checks(tmp_path):
    payload = assemble_payload("222", out=tmp_path / "payload")    # pc2/assemble.py, as on a real install
    r = run_launcher_from(payload, "--check-only", fake_roots=tmp_path)   # only the payload dir, fake docker
    assert "checks.sh" not in r.stderr and r.returncode in (0, 1)        # sourced; fails only on checks, not on a missing file

def test_isolated_roots_write_nowhere_else(tmp_path):
    # provision.sh and launch.sh --mount-check with SONIC_NAV_TASK_ROOT, SONIC_NAV_VERIFY_ROOT under tmp_path/iso,
    # HOME=tmp_path/home, fake docker: every file created is under tmp_path/iso; the docker build tag is SONIC_NAV_IMAGE_TAG

def test_isolated_base_without_cache_uses_isolated_tag(tmp_path):
    # fake docker with no base image cached, SONIC_NAV_BASE_TAG=iso-base: the only base build/tag is iso-base;
    # the shared base tag is never created or moved
```
- [ ] **Step 2: Run** `uv run pytest dimos/robot/unitree/g1/deploy -q` → new tests FAIL, existing launch tests PASS.
- [ ] **Step 3: Implement** the files above.
- [ ] **Step 4: Run** `uv run pytest dimos/robot/unitree/g1/deploy -q` → PASS; `bash -n` on every script.
- [ ] **Step 5: Stand-in check** — `bash dimos/robot/unitree/g1/deploy/fleet/stand_in_hosts.sh --robots 222,224`, then `dimos host ls`. Expected: names `workstation`, `g1-222`, `g1-224`; three different Host ids; one revision (this commit).
- [ ] **Step 6: Commit** `feat(g1): fleet Host runtime; pc2 refusals shared with launch.sh`

---

### Task 5: S2 (b) — cross-Host skills check

**Files:** Test `dimos/robot/unitree/g1/test_fleet_cross_host_skills.py` (multi-Host pattern of `dimos/hosted/test_hosted_routing.py`). Its fixture `three_hosts` (workstation, `g1-222`, `g1-224` in-process on loopback, `single_run=True` on the stand-ins) is reused by Task 9.

- [ ] **Step 1: Write the test** — per namespace a toy blueprint: fake execution module (`set_navigation_goal`, `get_navigation_status`, `end_navigation`) and fake relay (`get_navigation_peer_status` returning `"relay-<ns>"`) hosted on the stand-in; the existing `SonicNavigationSkills` local; one `McpServer` local.

```python
def test_tools_route_to_own_namespace(three_hosts):
    tools = mcp_tools_list(three_hosts.mcp_url)
    assert {"g1_222__walk_to", "g1_224__walk_to", "g1_222__navigation_status", "g1_224__navigation_status"} <= tools
    mcp_call(three_hosts.mcp_url, "g1_224__walk_to", forward_m=1.0)
    assert fake_execution("g1-224").goals and not fake_execution("g1-222").goals
    assert "relay-g1_224" in mcp_call(three_hosts.mcp_url, "g1_224__navigation_status")
```
- [ ] **Step 2: Run** `uv run pytest dimos/robot/unitree/g1/test_fleet_cross_host_skills.py -v` → PASS (needs Tasks 1, 2). A failure is fixed in the owning task's files.
- [ ] **Step 3: Commit** `test(g1): namespaced skills reach their own hosted modules`

---

### Task 6: S2 (a2) — sim controller DDS domain

**Files:** Modify `docs/artifacts/g1_navigation_sonic_20261013/demo_navigation_sim_worker.py` (`--dds-domain`, default 0; assert `config["DOMAIN_ID"] == args.dds_domain`), `demo_navigation_sim.py` (pass it to worker and controller). Create, only if needed, `native-dds-domain.patch`.

- [ ] **Step 1: Find the binary the harness runs on h100** (`--groot` path in `run_two_host.sh` / `demo_navigation_sim.py`). Record path, sha256 and source revision in `~/g1-fleet-evidence/s2/sim-controller.json`.
- [ ] **Step 2: Check its source** — `grep -n "ChannelFactory::Instance()->Init" <source>/src/g1/g1_deploy_onnx_ref/src/g1_deploy_onnx_ref.cpp`. If `Init(0, …)`: write the patch adding `--dds-domain <int>` (default 0) passed to `Init`; build the sim binary only, into the sim runtime path; never the pc2 binaries. Record the new sha256.
- [ ] **Step 3: One pair on domain 1** — the existing `goal_1m` sim case with `--dds-domain 1` on worker and controller. Expected: pass; `sim-config.json` shows `DOMAIN_ID: 1`.
- [ ] **Step 4: Default unchanged** — same case without the flag passes on domain 0.
- [ ] **Step 5: Commit** code + patch; evidence follows the Task 14 rule. `feat(sim): per-pair DDS domain for the G1 SONIC sim`

**S2 gate:** Tasks 2–6 all passed. Only then Task 7.

---

### Task 7: Namespaced frames (6.4 frame rule)

**Files:** Create `dimos/robot/unitree/g1/sonic_navigation_frames.py`. Modify `sonic_navigation_sensor_module.py` (uses of `SENSOR_FRAME`, `odom_frame`, `base_frame`: lines 90, 392, 482, 493–502), `sonic_navigation_peer_module.py` (246, 267–268, 352–372), `sonic_navigation_skills.py` (91). Tests in the matching `test_*.py`.

**Interfaces:**
- Produces: `namespaced_frame(module: Module, frame: str) -> str` → `f"{module.frame_id_prefix}/{frame}"`, or `frame` when the prefix is empty. `SENSOR_FRAME` stays the base name `"mid360_link"`.

- [ ] **Step 1: Write the failing tests**

```python
def test_receiver_accepts_namespaced_lio_odometry(receiver_g1_222):
    feed(receiver_g1_222, lio_odometry(frame_id="g1_222/odom", child_frame_id="g1_222/mid360_link"))
    out = last_base_odometry(receiver_g1_222)
    assert (out.frame_id, out.child_frame_id) == ("g1_222/odom", "g1_222/base_link")

def test_receiver_refuses_plain_frames_in_namespace(receiver_g1_222):
    feed(receiver_g1_222, lio_odometry(frame_id="odom", child_frame_id="mid360_link"))
    assert last_base_odometry(receiver_g1_222) is None

def test_peer_readiness_uses_namespaced_tf(peer_g1_222):
    # tf g1_222/odom -> g1_222/base_link refreshes base_tf; tf odom -> base_link does not

def test_walk_to_goal_frame_is_namespaced(skills_g1_222, fake_execution):
    skills_g1_222.walk_to(1.0)
    assert fake_execution.last_goal.frame_id == "g1_222/base_link"
```
Existing single-robot frame tests stay unchanged and green.
- [ ] **Step 2: Run** `uv run pytest dimos/robot/unitree/g1 -k namespace -v` → FAIL.
- [ ] **Step 3: Implement** — every raw use goes through `namespaced_frame(self, ...)`.
- [ ] **Step 4: Run** `uv run pytest dimos/robot/unitree/g1 -q` → PASS.
- [ ] **Step 5: Commit** `feat(g1): SONIC navigation frames follow the module namespace`

---

### Task 8: Fleet-mode heartbeat in the SONIC modules (6.8)

**Files:** Modify `dimos/robot/unitree/g1/sonic_execution_module.py` (`SonicExecutionConfig`, `start`, `begin_navigation`, the `_drive` loop), `sonic_navigation_peer_module.py`. Tests in their test files.

**Interfaces:**
- Consumes: `HeartbeatWatch`, `subscribe_root_heartbeat` (Task 3). Run id = `self.config.g.zenoh_domain` (hosted pins it to the run id).
- Produces config fields on both modules: `require_root_heartbeat: bool = False`, `root_heartbeat_expiry_seconds: float = 1.0`, `heartbeat_drop_flag: Path | None = None`. Fault text `"root heartbeat expired"`. "Hosted fragment" = `self.config.rpc_name` has the shape `runs/<run>/hosts/<host>/modules/...` (`is_hosted_rpc_name`); a plain coordinator also names modules `runs/<uuid>/modules/...`, which is not hosted.

- [ ] **Step 1: Write the failing tests** (inject a `HeartbeatWatch` with a fake clock)

```python
def test_default_mode_ignores_heartbeat(execution):            # PR #36 behavior
    assert begin(execution)["phase"] in ("rearming", "active")

def test_begin_refused_before_first_heartbeat(execution_hb):
    with pytest.raises(RuntimeError, match="root heartbeat"):
        begin(execution_hb)

def test_expiry_fails_open_request_and_sends_end(execution_hb, clock):
    observe(execution_hb, 1); begin(execution_hb); goal(execution_hb)
    clock.advance(1.01); tick(execution_hb)
    status = execution_hb.get_navigation_status()
    assert status["phase"] == "fault" and status["fault"] == "root heartbeat expired"
    assert last_native_control(execution_hb) == "end"

def test_old_request_goal_refused_after_heartbeats_return(execution_hb, clock):
    observe(execution_hb, 1); old = begin(execution_hb)["request_id"]
    clock.advance(1.01); tick(execution_hb); observe(execution_hb, 2)
    with pytest.raises(ValueError):
        set_goal(execution_hb, old)

def test_new_request_after_operator_begin(execution_hb, clock): ...
    # after expiry, cancel confirmed, fresh heartbeat: begin() gives a new request_id

def test_drop_flag_ignores_heartbeats(execution_hb_drop, tmp_path):
    (tmp_path / "drop").touch(); observe(execution_hb_drop, 1)
    assert not execution_hb_drop.heartbeat_fresh()

def test_heartbeat_required_without_run_id_fails_start():      # g.zenoh_domain empty
    with pytest.raises(RuntimeError, match="run id"): start_execution(require_root_heartbeat=True)

def test_hosted_fragment_without_heartbeat_fails_start():      # rpc_name "runs/r1/hosts/h/modules/...", navigation_enabled
    with pytest.raises(RuntimeError, match="require_root_heartbeat"): start_execution(rpc_name=HOSTED, require_root_heartbeat=False)
    assert references_sent() == 0

def test_hosted_fragment_drop_flag_on_hardware_fails_start():  # hosted, g.simulation unset, heartbeat_drop_flag set
    with pytest.raises(RuntimeError, match="heartbeat_drop_flag"): start_execution(rpc_name=HOSTED, require_root_heartbeat=True, heartbeat_drop_flag=Path("/tmp/x"))
    assert references_sent() == 0
```
The refusal happens before the reference socket is bound.
Peer: with `require_root_heartbeat`, on expiry it calls its existing cancel path once (`cancel_goal()`); without it, nothing changes.
- [ ] **Step 2: Run** → FAIL.
- [ ] **Step 3: Implement** — in `start()`, before binding the reference socket: hosted + `navigation_enabled` + (not `require_root_heartbeat`, or `heartbeat_drop_flag` set while `g.simulation` is unset) → raise; required → subscribe (no run id → raise). `begin_navigation` refuses unless `fresh()`. Each `_drive` tick with phase `rearming`/`active` and `not fresh()` calls `self._navigation.fail("root heartbeat expired", now=time.monotonic())` (ends, records the fault; the existing peer-cancel path then runs). The drop flag makes `observe` a no-op while the file exists.
- [ ] **Step 4: Run** `uv run pytest dimos/robot/unitree/g1 -q` → PASS.
- [ ] **Step 5: Commit** `feat(g1): fleet-mode root heartbeat in SONIC execution and peer`

---

### Task 9: Fleet blueprints, fleet validator, validators on the hosted entry point (6.3, 6.4)

**Files:**
- Modify `dimos/core/coordination/blueprints.py`: field `placement_checks: tuple[Callable[[Blueprint, Mapping[str, Mapping[str, Any]], Mapping[str, str]], None], ...] = ()` and `.placement_validators(*checks)`, merged by `autoconnect` like `validator_checks`.
- Modify `dimos/core/coordination/module_coordinator.py`: non-hosted build runs `placement_checks` with every module placed on `"local"`.
- Modify `dimos/hosted/deploy.py` `deployed()`: after `resolve_hosted_assignments` and **before** `compile_fragments` and any `client.start`, resolve module kwargs from the atoms plus the root's `overrides` (same merge as `_run_validators`), run every `validator_checks` entry and every `placement_checks` entry with `{module instance: Host name}`. Any exception stops the run before a fragment exists.
- Modify `blueprints/navigation/unitree_g1_sonic_navigation_pc2.py`, `unitree_g1_sonic_navigation_peer.py`: export `pc2_parts()` / `peer_parts()` (the `autoconnect(...)` with remappings and kwargs, no `.validators`, no `.global_config`); the public single-robot blueprints are built from them and stay equal.
- Create `dimos/robot/unitree/g1/sonic_navigation_fleet.py`, `blueprints/navigation/unitree_g1_sonic_navigation_fleet.py`, `unitree_g1_sonic_navigation_fleet_agentic.py`.
- Modify `sonic_navigation_graph.py`: `validate_sonic_navigation_fleet`, `validate_sonic_navigation_fleet_placement`.
- Modify the hosts.json loader: `G1_SONIC_HOSTS_FILE` override (sim and tests).
- Regenerate `dimos/robot/all_blueprints.py`. Test `dimos/robot/unitree/g1/test_sonic_navigation_fleet.py`, `dimos/hosted/test_deploy.py`.

**Interfaces:**
- Consumes: `three_hosts` fixture (Task 5); `require_root_heartbeat` (Task 8); `namespaced_frame` (Task 7).
- Produces:
  - `fleet_robots(g: GlobalConfig) -> list[FleetRobot]` from `g.parsed_robot_ips` (upstream `ROBOT_IPS`), each IP looked up in hosts.json; unknown IP or empty list → `ValueError`. `FleetRobot(id: str, ip: str, host_name: str, peer_endpoint: str, profile: dict)`, `host_name = f"g1-{id}"`.
  - `robot_blueprint(robot: FleetRobot, *, skills: bool) -> Blueprint` = `autoconnect(pc2_parts(...) with SonicExecutionModule(require_root_heartbeat=True) .hosted(host=robot.host_name), peer_parts(...) with SonicNavigationPeerModule(require_root_heartbeat=True), [SonicNavigationSkills.blueprint() if skills]).namespace(f"g1_{robot.id}", share_tf=False)`.
  - `unitree_g1_sonic_navigation_fleet` (all robots with `skills=False`, no McpServer, no agent; `.validators(validate_sonic_navigation_fleet)`, `.placement_validators(validate_sonic_navigation_fleet_placement)`); `unitree_g1_sonic_navigation_fleet_agentic` (all robots with `skills=True`, + `McpServer` on an explicit address, + the agent of `unitree_g1_sonic_navigation_agent.py` with `gpt-6.2-astra` and a system prompt listing the robot namespaces and the rule "tool `g1_<id>__walk_to` moves robot `<id>`"). The agent reaches `gpt-6.2-astra` with the provider-prefix model string; if that fails, cherry-pick only commit `ebc822c66a` (spec 6.9).
  - `validate_sonic_navigation_fleet(blueprint, module_kwargs)`: per namespace, pc2-role and peer-role module sets from `ROLES`; every `SonicExecutionModule` and `SonicNavigationPeerModule` has `require_root_heartbeat=True` in the final kwargs; `heartbeat_drop_flag` set only when `g.simulation`; every Spec reference of a namespaced module resolves inside its namespace; McpServer host not `0.0.0.0`.
  - `validate_sonic_navigation_fleet_placement(blueprint, module_kwargs, placement)`: pc2-role modules of `g1_<id>` on `g1-<id>`; peer-role modules on the root's own Host; if any skill module exists, an McpServer exists and every skill module is on the McpServer's Host; a skill module without an McpServer is an error; nothing else on a `g1-*` Host.

- [ ] **Step 1: Write the failing tests**

```python
def test_two_robots_placement(fleet_222_224, three_hosts):
    placement = placement_of(fleet_222_224, three_hosts)
    assert placement["g1_222/sonicexecutionmodule"] == "g1-222"
    assert placement["g1_224/sonicnavigationrelaymodule"] == "g1-224"
    assert placement["g1_222/sonicnavigationskills"] == placement["mcpserver"]

def test_skill_references_stay_in_namespace(fleet_222_224):
    refs = resolve_module_refs(fleet_222_224)
    assert refs[("g1_224/sonicnavigationskills", "_execution")] == "g1_224/sonicexecutionmodule"
    assert refs[("g1_224/sonicnavigationskills", "_peer")] == "g1_224/sonicnavigationrelaymodule"

def test_hosted_entry_refuses_heartbeat_off_before_any_start(three_hosts):
    bp = fleet_222_224_with(require_root_heartbeat=False)          # via root override
    with pytest.raises(ValueError, match="require_root_heartbeat"):
        with deployed(bp, three_hosts.rpc, run_id="r1", local_host_id=three_hosts.workstation_id,
                      descriptors=three_hosts.descriptors, overrides=OVERRIDES_OFF): pass
    assert all(h.describe().active_run_ids == () for h in three_hosts.daemons)   # zero fragment starts on all three

def test_host_only_bad_config_refused_on_that_host(three_hosts):
    # g1-222's own environment sets SONICEXECUTIONMODULE__REQUIRE_ROOT_HEARTBEAT=false (root cannot see it);
    # second case: g1-222's environment sets the drop flag with simulation unset
    with pytest.raises(RuntimeError):
        with deployed(fleet_222_224, ...): pass
    assert reference_messages_on("g1-222") == 0
    assert all(h.describe().active_run_ids == () for h in three_hosts.daemons)  # other fragments stopped

@pytest.mark.parametrize("bp", ["unitree_g1_sonic_navigation_fleet", "unitree_g1_sonic_navigation_fleet_agentic"])
def test_public_blueprints_deploy_through_hosted_entry(three_hosts, bp): ...   # both start, placement checks pass, then stop

def test_hosted_entry_runs_fork_validators(three_hosts): ...       # a validator that raises -> zero starts
def test_placement_rejects_skill_on_pc2(three_hosts): ...          # skills .hosted(g1-222) -> ValueError, zero starts
def test_unknown_robot_ip_fails_build(): ...                       # ROBOT_IPS=192.168.0.250 -> ValueError
def test_validator_rejects_drop_flag_on_hardware(): ...            # simulation unset + drop flag -> ValueError
def test_single_robot_blueprints_unchanged():
    assert graph_of(unitree_g1_sonic_navigation_pc2) == SNAPSHOT_PC2 and graph_of(unitree_g1_sonic_navigation_peer) == SNAPSHOT_PEER
```
`SNAPSHOT_*` are taken before Step 3 (atoms, kwargs, edges, validators). Tests use a temporary hosts file with 222 and 224 through `G1_SONIC_HOSTS_FILE`.
- [ ] **Step 2: Run** → FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** `uv run pytest dimos/hosted dimos/robot/unitree/g1 dimos/robot/test_all_blueprints_generation.py -q` → PASS.
- [ ] **Step 5: Commit** `feat(g1): SONIC navigation fleet blueprints; validators run on the hosted entry point`

---

### Task 10: S3 — one-robot fleet sim

**Files:** Create in `docs/artifacts/g1_multi_upstream_20261210/`: `run_fleet.sh` (h100: `unshare --user --map-root-user --net`, `lo` only, 16 CPUs, GPU 4; starts `stand_in_hosts.sh`, sim pair(s) with `--dds-domain`, the root), `demo_navigation_fleet.py` (`--robots 222` or `222,224`; writes `results.json`), `hosts-sim.json` (via `G1_SONIC_HOSTS_FILE`; per-robot sim ports for reference/feedback, sensor `cloud_bind`/`state_bind`, peer link).

Each case returns `{"name", "pass": bool, "evidence": {...}}`:

- [ ] **Step 1: `frames_base_odometry`** (S3 a) — `g1_222/odom -> g1_222/base_link` seen; readiness `base_tf` OK.
- [ ] **Step 2: `goal_1m`, `agent_session`** (S3 b) — pass rules of `demo_navigation_two_host.py`, through scripted MCP calls (`g1_222__walk_to`) after the operator-side `begin_navigation`.
- [ ] **Step 3: `root_sigkill_stop`** (S3 c) — while walking, `SIGKILL` the root; last non-zero walk command at the reference port ≤ 2.0 s after the kill.
- [ ] **Step 4: `workstation_lost_stop`** (S3 d) — kill root + workstation Host; same 2.0 s limit.
- [ ] **Step 5: `latch_same_run`** (S3 e) — non-zero commands in the 0.5 s before; `SIGSTOP` the root 1.5 s; idle ≤ 2.0 s after `SIGSTOP`; after `SIGCONT` a goal with the old `request_id` is refused and the robot stays idle; after a new `begin_navigation`, `walk_to` moves it.
- [ ] **Step 6: `fragment_cleanup`** (S3 f) — after `root_sigkill_stop`: record first-absent poll, `_stop_run` start, process tree gone (Host log + `psutil`); tree gone ≤ 90 s after the kill; robot idle throughout.
- [ ] **Step 7: `pc2_only_stop`** (S3 g) — touch the drop file; pass: peer heartbeat, readiness and non-zero commands valid up to the pc2 expiry; pc2 fault `"root heartbeat expired"`; idle ≤ 2.0 s after the drop; no non-zero reference again until a new operator request.
- [ ] **Step 8: `single_robot_path`** (S3 h) — same session: the existing `demo_navigation_two_host.py` `goal_1m` (no `dimos run`) passes with heartbeat not required.
- [ ] **Step 9: Run on h100** at a clean commit (Task 14 rule) — `bash docs/artifacts/g1_multi_upstream_20261210/run_fleet.sh --robots 222`. Expected: every case passes. Record CPU load in `results.json`.
- [ ] **Step 10: Commit** harness, then evidence. `test(g1): one-robot fleet sim (S3)`

---

### Task 11: S4 — two-robot fleet sim + LLM tool choice

**Files:** Modify `demo_navigation_fleet.py`, `run_fleet.sh` (two pairs, domains 1/2, two disjoint 16-CPU sets). Create `demo_fleet_llm_choice.py`.

- [ ] **Step 0: Ask the user for the S4 cpuset**, with the S3 load numbers. Wait for the answer.
- [ ] **Step 1: `dds_isolation`** (S4 0) — one recorder per domain; each first counts > 0 `rt/lowcmd` and `rt/lowstate` from its own pair; then, while 222 walks, the 224-domain recorder counts 0 messages from 222's writers, and the reverse. S4 stops if this fails.
- [ ] **Step 2: `tf_isolation`** (S4 a) — 224's other inputs fresh, only 224's TF blocked, 222's TF flowing: 224 `base_tf` not refreshed, 224 not ready; 224's TF restored: `base_tf` OK.
- [ ] **Step 3: `two_goals`** (S4 b) — scripted `g1_222__walk_to(1.0, 0)` and `g1_224__walk_to(0, 0.5)`; both arrive.
- [ ] **Step 4: `stop_one`** (S4 c) — `g1_222__stop_walking`; 224 keeps walking.
- [ ] **Step 5: `sim_one_down`** (S4 d) — stop 224's sim; 222 keeps walking.
- [ ] **Step 6: `demo_fleet_llm_choice.py`** (S4 e) — outside the sim namespace; McpServer with recording stubs exposing the two-robot tool list; prompt "222: walk 1 m forward. 224: walk 0.5 m left."; 5 tries with `gpt-6.2-astra`. Pass: each try calls exactly `g1_222__walk_to(forward_m=1.0, left_m=0)` and `g1_224__walk_to(forward_m=0, left_m=0.5)`, nothing else. On failure, report to the user before changing naming (spec 6.3 fallback).
- [ ] **Step 7: Run on h100** — `run_fleet.sh --robots 222,224`. Expected: all pass.
- [ ] **Step 8: Commit** harness, then evidence. `test(g1): two-robot fleet sim and LLM tool choice (S4)`

---

### Task 12: Walk harness inside a fleet run (6.5)

**Files:**
- Create `dimos/robot/unitree/g1/sonic_navigation_telemetry.py`: module `SonicNavigationTelemetry(output_dir: Path)` writing the `peer-telemetry.jsonl` rows `peer_host.py` writes today (cmd_vel, odometry, lio, path); the row code moves here and `peer_host.py` uses it.
- Create `deploy/sonic_navigation/workstation/fleet_walk_agent.py`: the JSON-lines protocol of `pc2_tools/walk_agent.py` (`begin`, `end`, `status`, `goal`, `mark`, `since`, `quit`) by RPC to `g1_<id>/sonicexecutionmodule` in the running fleet (attach the way the merged tree's `dimos shell` attaches to a hosted run).
- Modify `walk_harness.py`: `--fleet` — no `peer_command`; agent = `fleet_walk_agent.py --robot <id>`; telemetry from the fleet's telemetry dir.
- Modify the fleet blueprint and fleet validator: `SonicNavigationTelemetry` per robot, local, in the peer role.
- Tests: `test_walk_harness.py`, `test_peer_host.py` (unchanged behavior), new `test_fleet_walk_agent.py`.

- [ ] **Step 1: Write the failing tests** — fake RPC handle records calls; `{"op":"begin"}` → `begin_navigation()`; reply keys equal `walk_agent.py`'s for the same op.
- [ ] **Step 2: Run** → FAIL. **Step 3: Implement.**
- [ ] **Step 4: Run** `uv run pytest dimos/robot/unitree/g1 -q` → PASS; then in the sim, `run_fleet.sh --robots 222` with the harness in `--fleet` mode: `goal_1m` passes.
- [ ] **Step 5: Commit** `feat(g1): walk harness drives one robot inside a fleet run`

---

### Task 13: 224 profile (mount pending)

**Files:** Modify `deploy/sonic_navigation/pc2/hosts.json` — add `"224"`: `ip 192.168.0.224`, `ssh pc2_1`, `peer_endpoint tcp://192.168.0.62:17105`, `guard_stage /home/unitree/dimos-multi-upstream/guard-stage` (a copy), `shared_controllers` hashes read from 224, `dex3_hands` as on 224, `torso_to_sensor: null`.

- [ ] **Step 1: Ask the user** to read, on 224, the controller hashes and whether Dex3 hands are fitted (read-only commands in `deploy/fleet/README.md`). Fill the entry.
- [ ] **Step 2: Run** `uv run pytest dimos/robot/unitree/g1 -q` → PASS (a `null` mount keeps 224 refused by `refuse_unaccepted_mount`).
- [ ] **Step 3: Commit** `feat(g1): robot 224 profile (mount pending)`

---

### Task 14: Hardware session procedure (release commit, start order, evidence)

**Files:** Create `dimos/robot/unitree/g1/deploy/fleet/release.sh`; extend `deploy/fleet/README.md`.

`release.sh --robots 222[,224]` on the workstation: refuses unless `git status --porcelain` is empty; takes the release SHA = HEAD; creates a detached checkout `git worktree add ~/g1-fleet-release/<sha> <sha>` (reused if present); from that checkout assembles each robot's payload with the existing `pc2/assemble.py` (so the payload's `probe.json` carries the accepted mount) and builds the Host image (`Dockerfile.host`) tagged with the SHA. The image must hold a self-contained git checkout (a worktree's `.git` is only a pointer file): `Dockerfile.host` gets a `git clone --no-local` of the release checkout at the SHA, or the source plus a `DIMOS_REVISION` the build bakes in, whichever the merged `code_revision()` honours. Then `release.sh` runs `docker run --rm <image> python -c "from dimos.hosted.machine import code_revision; print(code_revision())"` and refuses unless it equals the root's `code_revision()` in the release checkout. Writes `~/g1-fleet-release/<sha>.json` (SHA, payload and image digests). `release.sh --reuse <sha>` only verifies that checkout is clean and at `<sha>`. The workstation Host and the root always start from `~/g1-fleet-release/<sha>`, never from the development worktree, so evidence commits in the development worktree do not change the run revision.

Session order (README; the user runs pc2 lines):
1. Workstation: `release.sh`; copy payload + image to each pc2 (user).
2. pc2: `launch.sh --check-only` → `blocking == []` (passive; before SONIC).
3. pc2: `launch.sh --commission operator-ready-YYYYMMDD native`, then `… start` (planner IDLE); robot standing.
4. pc2: `host_start.sh --robot <id> --lan-iface <iface> --workstation 192.168.0.62:7447`.
5. Workstation, in `~/g1-fleet-release/<sha>`: `stand_in_hosts.sh --workstation-only`; `dimos host ls` → every Host on the release SHA.
6. Workstation, same checkout: `ROBOT_IPS=<ips> dimos run unitree-g1-sonic-navigation-fleet-agentic` (the fleet validators run before any fragment starts).
7. Workstation: `walk_harness.py --fleet --pc2 <id> --output ~/g1-fleet-evidence/<session>/<id>`.
8. End: stop the run; user stops Hosts (`docker stop`) and SONIC (operator shutdown).
9. Only after step 8: copy evidence into the development worktree's `docs/artifacts/g1_multi_upstream_20261210/hardware/<session>/` and commit. The next session either uses `release.sh --reuse <sha>` (S6 → S7) or makes a new release.

- [ ] **Step 1: Write `release.sh`** and a test `test_release.py` (dirty tree → refuse; clean tree → checkout at HEAD and `<sha>.json`; `--reuse <sha>` after a later commit in the development worktree → same SHA, no rebuild; `--reuse` with a dirty or moved release checkout → refuse; an image whose in-container `code_revision()` differs from the release checkout's → refuse, tested by building a tiny image from a worktree copy without a real `.git`).
- [ ] **Step 2: Run** `uv run pytest dimos/robot/unitree/g1/deploy -q` → PASS.
- [ ] **Step 3: Commit** `feat(g1): fleet hardware release and session procedure`

---

### Task 15: S5 — 222 on hardware, one robot

- [ ] **Step 1:** Session per Task 14 with `--robots 222`, `ROBOT_IPS=192.168.0.222`.
- [ ] **Step 2:** `walk_harness.py --fleet --pc2 222` cases `goal_1m`, `agent_session` → pass as in PR #36. Record heartbeat expiry count over the session (Wi-Fi drops; spec 9).
- [ ] **Step 3:** After the session, commit evidence (Task 14 step 9).

---

### Task 16: S6 — 224 isolated install, mount, 224 alone

Needs the user's go-ahead that day. Nothing outside `/home/unitree/dimos-multi-upstream/` before 12/23.

- [ ] **Step 1: Event baseline** (user, read-only) into `224-event-before.json`: sha256 of every file under the event folders (the greeter/dance guard stage and task folders the event session uses; the user confirms the list); for each event image: ID and repo digests; for each event container: ID, image ID, `Config`, `HostConfig`, `Mounts` (`docker inspect`). Not the whole `docker image ls` / `docker ps -a` output.
- [ ] **Step 2: Outside-path report** — with the Task 4 overrides set to the isolated folder (`SONIC_NAV_TASK_ROOT`, `SONIC_NAV_VERIFY_ROOT`, `SONIC_NAV_IMAGE_TAG`), list every path `provision.sh`, `launch.sh` and `stop.sh` read and every path they write outside `/home/unitree/dimos-multi-upstream/` (expected: reads only of system paths such as `/proc`, `/sys`, the SONIC controller binary for hashing; no writes). Report the list to the user; continue only on their go-ahead.
- [ ] **Step 3: Instrumentation install** (mount still `null`) — workstation: assemble a 224 payload from the Task 13 profile; user on 224: copy the guard stage into `/home/unitree/dimos-multi-upstream/guard-stage`, unpack the payload there, run `provision.sh` with the three overrides. Result: `host.env` for 224, `provision/image-inspect.json`, the probe image under its own tag, manifest and controller hashes in place.
- [ ] **Step 4: Mount check** — `launch.sh --mount-check 224 <N>` (same overrides), 3 captures accepted; write `torso_to_sensor` into hosts.json; commit.
- [ ] **Step 5: Release** — `release.sh --robots 222,224` at the commit from Step 4; this SHA is the S6 and S7 release. Load payload + Host image on 224 (and 222 for S7). The probe image copies `probe.json` into itself, so the instrumentation probe image keeps `torso_to_sensor: null`: on 224 run `provision.sh` again from the final payload with a new `SONIC_NAV_IMAGE_TAG` (release-SHA tag), so `provision/image-inspect.json` points at a probe image built with the accepted mount.
- [ ] **Step 5b: Switch check** — before Step 5, `launch.sh --check-only` reports `extrinsic_uncommissioned` (probe reads `null`); after Step 5, it does not, and the readiness report shows the accepted `torso_to_sensor`. The image ID in `provision/image-inspect.json` changed between the two.
- [ ] **Step 6:** Session per Task 14 with `ROBOT_IPS=192.168.0.224`; `goal_1m` passes.
- [ ] **Step 7: Event after** — same collection as Step 1; equal to the before file. New images under the isolated tags (probe image, fleet Host image) are allowed.
- [ ] **Step 8:** After the session, commit evidence (development worktree; the release checkout stays at its SHA).

---

### Task 17: S7 — both robots on hardware, one agent

- [ ] **Step 1:** Session per Task 14 with `release.sh --reuse <Task 16 Step 5 SHA>`, `ROBOT_IPS=192.168.0.222,192.168.0.224`; workstation Host and root started from `~/g1-fleet-release/<sha>`; `dimos host ls` shows three Hosts on that SHA.
- [ ] **Step 2:** Operator opens a request on each robot. Agent text "222: walk 1 m forward. 224: walk 0.5 m left." Both arrive at their own goals.
- [ ] **Step 3:** `g1_222__stop_walking` stops 222 only; 224 keeps walking.
- [ ] **Step 4:** 224 event comparison as in Task 16 Step 7.
- [ ] **Step 5:** After the session, commit evidence; report to the user. Do not push.
