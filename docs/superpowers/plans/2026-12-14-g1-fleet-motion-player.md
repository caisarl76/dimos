# G1 Fleet Motion Player Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** One `dimos run` on the workstation commands the dances of two or more G1 robots: one robot alone, or all in a synchronized run, with each PC2 able to stop by itself.

**Architecture:** Per robot, a `SonicMotionExecutor` (RPC only) is namespaced `g1_<id>` and hosted on that robot's PC2; a thin `SonicMotionSkills` in the same namespace stays on the workstation. One `SonicMotionFleet` module on the workstation holds all fleet logic (sync runs with prepare/commit/cancel, stop propagation, lag watch); the MCP tools and the fleet page both call it. The single-robot `SonicMotionPlayer` keeps its behavior.

**Tech Stack:** Python 3.12, dimOS modules/blueprints, `dimos host` (`.namespace()`, `.hosted()`), zenoh RPC, ZMQ (stock SONIC deploy link), `http.server`, pytest.

**Spec:** `docs/superpowers/specs/2026-12-14-g1-fleet-motion-player-design.md` (read it first; section numbers below are its sections).

## Global Constraints

- Worktree `/home/jihun/work/dimos-g1-fleet-motion`, branch `jihun/feat/g1-fleet-motion`. Never work in another session's worktree.
- **No commit, no push, no hardware or ssh access without the user's word.** Work goes on between the review checkpoints C1-C5 (Execution order); at each one: report, then wait. The "Commit" line of a task is run only after the go-ahead, as a local commit, with no AI co-author trailer. Task 10 starts real Hosts, which need one committed revision: ask before it.
- Reviews are done by the user's other session. Do not dispatch reviewer agents; give a review handoff (changed files, test output, risks).
- Robot 224's event setup (`~/dance/kit`, `~/jihun/dimos-dance`, `~/jihun/dance-kit`, the event deploy) is never touched.
- The single-robot path must not change: `test_sonic_motion_player.py`, `test_sonic_motion_core.py`, `test_sonic_dance_keys.py`, `test_sonic_reference.py` pass **with no edit to those files**. The tool names of `unitree-g1-sonic-dance` stay `play_motion`, `stop_motion`, `freeze_motion`, `pause_motion`.
- `engage` and `disengage` are never an MCP tool, a page route, or an RPC of `SonicMotionExecutor`.
- Tests that start Hosts use the in-process loopback fixture `three_hosts` (`fleet_test_support.py`). Tests that start real processes run inside `unshare -rn` with `lo` only, never on the workstation's host network.
- Values from the spec, used verbatim: heartbeat expiry 1.0 s; `fleet_contact_expiry_s` 1.0 s; keepalive call timeout 0.3 s; poll 5 Hz, 10 Hz for sync members; link lost = no good answer for `link_lost_s` 0.8 s (provisional until Task 1's measurement); lead 6.0 s; prepare timeout 1.5 s; prepare refused when `T - hold_s` is under 1.0 s away or `T` over 30 s away; 16 remembered run ids; `max_pair_clock_error_s` 0.010; 5 clock probes; drift 20 ms (mark), 50 ms for 1 s (alarm), lag 0.2 s (stop the run); first play send within 2 ms of `T`; tick gaps stay within 18-40 ms.
- Code style of `AGENTS.md`: imports at the top, `requests` for HTTP, type annotations, mypy strict, no hardcoded ports (use config and shared constants).
- After adding a blueprint: `uv run pytest dimos/robot/test_all_blueprints_generation.py`.

## Review Focus

1. A motion file is replaced on one PC2 between the page's list and the run: the gate must use the bytes read at `sync_prepare`, not the list's cached hash (test in Task 7).
2. The PC2 wall clock steps (chrony correction) after the commit: the start must not move, because `T` became a monotonic time once (test in Task 7).
3. `ROBOT_IPS` holds one robot: `play_motion_all` still works as a sync run of one (test in Task 9).
4. A status dict with a missing key, or an exception in one robot's poll: the fleet loop must go on and count a failed poll for that robot only (test in Task 8).
5. Two "Play all" requests at the same time: exactly one run starts; the other is refused with the reason (test in Task 9).

## Execution order

Revised 2026-12-14 after the plan review (circular dependency between Tasks 4 and 6 removed).
Tasks 4 and 6 are each done in two parts. Run order:

| Order | Task | Part | Checkpoint |
|---|---|---|---|
| 1 | 0 | Base merge | C1 |
| 2 | 1 | Reach + measured RPC timeout behavior | C1 |
| 3 | 2 | Executor split | C2 |
| 4 | 3 | Status, end reasons, `stop_run` | C2 |
| 5 | 5 | Root heartbeat | C2 |
| 6 | 6A | Local endpoint, key console, port rule (no blueprint) | C2 |
| 7 | 4A | `SonicMotionSkills` and its unit tests (fake Executor, no Host) | C2 |
| 8 | 6B | `sonic_dance_fleet.py`, validators, blueprint, registry | C2 |
| 9 | 4B | Fixture `dance_fleet` and the hosted integration tests | C2 |
| 10 | 7 | Sync run on the PC2 side | C3 |
| 11 | 8 | Fleet logic, pure | C3 |
| 12 | 9 | `SonicMotionFleet`, two robots | C3 |
| 13 | 10 | Process-level simulation | C4 |
| 14 | 11 | Fleet page | C5 |
| 15 | 12 | Hardware procedure (written, not run) | C5 |

- 6A = the parts of Task 6 that need no Skills module: `sonic_motion_local_control.py`, `local_control_port`, `sonic_dance_keys.py --local-port`, the bind-conflict test. 6B = `sonic_dance_fleet.py`, the validators, the blueprint and `all_blueprints.py`.
- 4A = `sonic_motion_skills.py` with `test_sonic_motion_skills.py` against a fake Executor object. 4B = the `dance_fleet` fixture, `test_fleet_motion_hosts.py`, and the two `dance_fleet` tests listed under Task 6.
- External review happens at C1-C5, not per task. The main session checks every task's diff and test output itself. Report at once, whatever the checkpoint, when Task 1 breaks a design assumption or one of the four unchanged single-robot test files fails.
- Who does what (model routing of the user's instructions; no reviewer agents): the main session does Tasks 0, 1, 2, 3, 5, 7, 9, 10 and the Executor side of 6A. An `implementer` agent gets, one at a time and never on a file another agent has open: 4A, the HTTP and key-console part of 6A, 8, 11, and the first draft of 12.

## Changes made during C2 (2026-12-14)

- **The Executor stays in `sonic_motion_player.py`**, not a new `sonic_motion_executor.py`. The unchanged player tests patch that module's globals (`STOP_TIMEOUT_S`, `_cut_s`, `encode_pose_window`); a class in another module would not see the patches. Wherever this plan says `sonic_motion_executor.py`, read `sonic_motion_player.py`; `SonicMotionExecutorConfig` and `SonicMotionExecutor` are imported from there.
- Hooks are `_on_rebind`, `_on_started`, `_on_start_failed`, `_detach_result(run) -> str | None`, `_deliver_result(key, text)` (not one `_on_result`): the player's stream must be detached under `_lifecycle` before the run is released, and the update sent after, with no lock.
- Lag (Task 3) counts play windows, not the cursor: `lag_s = (now - t0) - n / 50`. `motion_time / speed` would count the 0.3 s start ramp as lag. Spec 6.6 is corrected. `lag_max_s` is the run's maximum; no read resets it.
- `freeze_motion` from the local endpoint ends the run with `stopped_local`; the endpoint has `/freeze` (the key console's `f`, off unless `--enable-freeze`; spec 6.8). The local `/pause` detaches a sync member in Task 7 (not yet: no sync runs before Task 7). `pause_motion` has no resume: a second pause holds.
- C2 review fixes: `leaving` and `stop_reason` are set when the transmit thread applies a request the session accepted (`_applied`), never for a refused one; the first applied stop's reason wins. The local endpoint starts before the ZMQ link and threads, and any start failure releases the endpoint and the heartbeat subscription (`_release_start`). The fleet validator refuses `local_control_port=None`. Registry check before a commit: `CI=1 .venv/bin/python -m pytest dimos/robot/test_all_blueprints_generation.py -q`.
- `LOCAL_CONTROL_PORT = 7791` (beside the single-robot page's 7790), per robot overridable in the hosts file.
- Task 4A was done in the main session (small, and its follow loop depends on the executor's status shape); 6A's key-console part went to an implementer.
- The key console no longer imports `urllib3` (fixes the fork lint DEP003 from PR #49).

## Changes made during C3.1 (2026-12-15, C3 review R1-R9)

- R1: a person's stop (local `/stop`, `/freeze`, the `stop_motion` RPC) also drops a sync run that is prepared or committed on that robot (`_stop_any`); the start time then passes and nothing moves. Tested in both states and through the fleet (the other member is cancelled).
- R2: the fleet registers the run before its first setup step (phases `setup` -> `committing` -> `active`); Stop All and a stop of a member mark it in any phase, and the setup checks the mark between steps. Stop All asks every robot's executor directly (`stop_motion`, which also drops a scheduled run), never the cached status.
- R3: a committed member begins its hold only after a keepalive that came after its commit (`SyncSlot.confirmed`); the fleet sends keepalives only once every commit succeeded. Guarantee, stated in `sonic_motion_sync.py` and spec 6.5: no member moves unless the fleet saw every commit succeed. Not guaranteed: a cancel lost less than `fleet_contact_expiry_s` (1.0 s) before the hold time lets that member begin its hold; it stops by the lease within 1.0 s of the last keepalive. A sweep over lead, hold, commit time and keepalive patterns checks the rule.
- R4: the poll threads renew a lease only while the coordinator finished a tick in the last 0.3 s; a coordinator that raises or hangs stops every renewal (unit tests).
- R5: the hosted committed-stage test is split: the workstation fragment lost (`fleet_lost` on both, no pose mode) and the root heartbeat lost on one robot through the sim drop flag (`heartbeat_expired`, the other cancelled, no pose mode).
- R6: the per-robot `stop_motion` skill calls the fleet's `stop_one` (optional Spec `_fleet`); for a sync member every member gets `stop_motion` at once and the reply has each robot's answer.
- R7: `valid_status` checks every field the coordinator reads (types, finite numbers, run id, last). `left_plan` also reports a member on another run (`other_run`) and a member's own end reason for this run.
- R8: a member result that cannot come any more counts as unknown (alarm): idle without this run's result for `result_wait_s` (2.0 s), or unreachable for `lost_give_up_s` (15 s). A run stopped before its commit marks members not started without an alarm.
- R9 (verification plan): `_wire`'s switches fail at once (functional faults). A real lost packet makes the caller wait out its timeout, and a late answer can arrive after it; C4 uses real timeouts (a stalled or killed process, a blocked network namespace) and reports the two kinds apart.
- Also fixed: the executor records `leaving` before it releases the stop or freeze reply.
- R10 (C3.1 re-review): `_install_pending` cleared `_pending` before it set `_run`, so a lock-free stop in between saw neither and was lost. Now `_run` is set first and `_pending` cleared last, and `_stop_any` reads `_pending` before `_run`: one of them always holds the run. A hook at the supervisor thread's start checks it (fails on the old order with `(False, False)`).
- R11 (C3.1 re-review): an exception inside `play_motion_all`'s setup cancels the run everywhere and closes it (`done`, or `cancelled` once commits went out), so it never stays in `setup` and blocks later runs.
- Regression found and fixed in C3.1: the first R1 fix took the executor lock in the stop path, so a stop waited behind a stalled transmit thread (`test_a_repeated_request_during_a_stall_is_not_reported_as_applied` failed). The stop of a scheduled run is now recorded without a lock (`_drop_asked`) and applied by the transmit thread at its next tick, before any start; a stop of a running motion keeps the old lock-free path.

## Changes made during C3 (2026-12-15)

- The executor's sync state is a pure `SyncSlot` in `sonic_motion_sync.py` (C2 review: not in the player file); the executor holds one and acts on its `tick()`. The RPCs (`sync_prepare/commit/cancel/keepalive`) and the tick alignment stay in `sonic_motion_player.py`.
- `sync_prepare` copies the motion and music bytes into a private folder and hashes those bytes; the run plays from that folder (music too), which is removed when the run ends. A replaced kit file after the prepare cannot reach a sync run.
- The first play window goes out within 2 ms of `T` in the executor tests and the two robots' first play messages are within 10 ms on loopback; `start_error_s` is in the status and the result (C2 review).
- The fleet module judges a member only on a status read sent after the commit (a read from before showed "idle" and cancelled every run). The motion's own ending (returning, settle, handback, ended) is part of the plan; an ending after a stop carries `leaving`.
- `play_motion_all` has a `music` flag (default True) for a motion without music.
- Sim fault switches act on every fleet RPC through one wrapper (`_wire`): `drop_requests` refuses before acting, `drop_answers` acts and then fails; the local endpoint reads `_status()` without them.
- ~~(h) changed: a member whose cancel is lost never starts.~~ Wrong (C3 review R3, counterexample: prepare 3.1 s ahead, hold 2 s, commit at 0.2 s, no keepalive: the hold began). Corrected in C3.1 below.
- `SonicMotionSkills` follow loop: per-call timeout 0.3 s (a Spec call waits 120 s by default), ends with the module (`STOPPED`), a non-dict status counts as a failed read.
- Measured on loopback (stand-in Hosts, fake deploys): local stop reaching the other robot 0.096 s; requests to one robot blocked: other stops at 0.78 s, the blocked one by its lease at 0.98 s; answers lost one way: both at about 0.80 s (the stop_run request arrives). 100 timed-out calls leave no pending callback and no thread.

## File Structure

All paths are under `dimos/robot/unitree/g1/` unless a full path is given.

| File | Responsibility |
|---|---|
| `sonic_motion_executor.py` (new) | `SonicMotionExecutor`: the player's link, threads, runs, status, heartbeat, sync reservation. RPC only. |
| `sonic_motion_player.py` (modify) | `SonicMotionPlayer`: the Executor plus today's skills and `engage`/`disengage` RPCs. Same names and texts. |
| `sonic_motion_sync.py` (new) | Pure logic of the PC2 side of a sync run: reservation states, remembered ids, lease, play conditions. No I/O. |
| `sonic_motion_local_control.py` (new) | The loopback HTTP endpoint that runs inside the Executor process. |
| `sonic_motion_skills.py` (new) | `SonicMotionSkills`: per-robot workstation skills, result as a tool update. |
| `sonic_motion_fleet_core.py` (new) | Pure fleet logic: clock check, sync flow decisions, propagation table, lag policy. No RPC, no threads. |
| `sonic_motion_fleet.py` (new) | `SonicMotionFleet` module: Executor handles, poll threads, fleet skills, methods for the page. |
| `sonic_fleet_dance_page.py` (new) | `SonicFleetDancePage`: HTML and JSON API; calls `SonicMotionFleet` only. |
| `sonic_dance_fleet.py` (new) | Robot list from `ROBOT_IPS` + hosts file, per-robot blueprint parts, fleet validators. |
| `blueprints/basic/unitree_g1_sonic_dance_fleet.py` (new) | The blueprint `unitree-g1-sonic-dance-fleet`. |
| `sonic_dance_keys.py` (modify) | Option to talk to the local endpoint. |
| `fleet_test_support.py` (modify) | A `dance_fleet` fixture: `three_hosts` plus one fake deploy per robot. |
| `demo_fleet_dance_sim.py` (new) | Process-level sim cases (kills, pauses, time measures) inside `unshare -rn`. |
| `docker/g1-demo/RUNBOOK.md` (modify) | Section "Fleet dance": preflight list and the hardware procedure. |

---

### Task 0: P0 - base

**Files:** merge only; `dimos/robot/all_blueprints.py` regenerated.

- [ ] **Step 1:** In the worktree (made with LFS smudge off): fetch only the LFS files the tests need, per revision. Before the merge the player fixtures do not exist here; after the merge run `git lfs pull --include 'dimos/robot/unitree/g1/test_data/**'` and whatever else the failing collection names. Then the environment as in the phase 1 worktree (`uv sync` with the same extras as `/home/jihun/work/dimos-g1-multi-upstream`).
- [ ] **Step 2: Baselines before the merge.** Full log and JUnit XML per revision, exit code kept:
  `set -o pipefail; uv run pytest -q --junitxml=<scratch>/base-19f8cef14e.xml 2>&1 | tee <scratch>/base-19f8cef14e.log` here, and the same with `base-e2880e23de` in a detached checkout of `e2880e23de`. The failing test ids are read from the XML.
- [ ] **Step 3: Merge** `git merge --no-commit e2880e23de`. Expected overlaps: `.gitattributes`, `pyproject.toml`, `dimos/robot/all_blueprints.py`, `blueprints/agentic/unitree_g1_sonic_navigation_agent.py`. Keep both sides' entries; keep Python 3.12, `cyclonedds>=11.1.0`, torch `<2.8` (the branch's policy). Then `uv run pytest dimos/robot/test_all_blueprints_generation.py`.
- [ ] **Step 4: Verify.**
  `uv run pytest dimos/robot/unitree/g1 dimos/hosted dimos/agents/mcp -q` → no failure.
  `set -o pipefail; uv run pytest -q --junitxml=<scratch>/merged.xml 2>&1 | tee <scratch>/merged.log` → the set of failing ids from `merged.xml` minus the union of the two baseline sets is empty (compared by test id, with a small script, not by eye).
- [ ] **Step 5: Checkpoint.** Report the conflict resolutions and both id lists. The merge stays uncommitted until the go-ahead. Commit: `Merge fork main e2880e23de (motion player) into the multi-robot base`.

---

### Task 1: P0.5 - one workstation module reaches many namespaced instances

**Files:**
- Test: `test_fleet_rpc_reach.py` (new)
- Modify after the result: spec section 6.1 (write the way found)

**Interfaces:**
- Consumes: `three_hosts` (`fleet_test_support.py`), `dimos.hosted.protocol.run_module_rpc_name`, `ZenohRPC`.
- **Result (2026-12-14): way (b) passed all checks and was tried first, because the blueprint machinery owns the proxies' lifetime; way (a) was not needed. See spec 6.1. The fleet module declares slots `_executor_0` … `_executor_7: MotionExecutorSpec | None`; `sonic_dance_fleet.py` adds `.remappings([(SonicMotionFleet, f"_executor_{i}", f"g1_{id}/sonicmotionexecutor")])`; calls use `proxy.rpc.call_sync(..., rpc_timeout=...)`. Toy modules: `fleet_rpc_reach_test_support.py`.**
- Produces: `reach(robot_id: str) -> RpcHandle` - the one way a workstation module gets a callable handle to the module of a given type in namespace `g1_<id>` on Host `g1-<id>`. Tasks 8-9 use exactly this. Put it in `sonic_motion_fleet.py` if it needs more than a few lines; its name and signature are fixed here.

- [ ] **Step 1: Write the test.** A toy module `Echo` (RPCs `who() -> str` returning its namespace, `slow(seconds: float) -> str`), one per namespace `g1_222`/`g1_224`, each hosted on its stand-in; a toy workstation module `Caller` (no namespace) with RPC `ask(robot_id: str, method: str) -> str` that uses `reach`.

```python
def test_identity(reach_fleet):
    assert reach_fleet.ask("222", "who") == "g1_222"
    assert reach_fleet.ask("224", "who") == "g1_224"

def test_slow_instance_does_not_delay_the_other(reach_fleet):
    slow = reach_fleet.ask_async("222", "slow", 2.0)
    wait_until(lambda: reach_fleet.marker("222", "slow_started"), timeout=1.0)   # the handler is running now
    t0 = time.monotonic()
    assert reach_fleet.ask("224", "who") == "g1_224"
    assert time.monotonic() - t0 < 0.3
    assert not slow.done()                                                       # it was still in progress

def test_stopped_host_fails_fast_and_alone(reach_fleet):
    reach_fleet.stop_host("g1-222")
    assert reach_fleet.ask("224", "who") == "g1_224"
    t0 = time.monotonic()
    with pytest.raises(Exception):
        reach_fleet.ask("222", "who", timeout=1.0)
    assert time.monotonic() - t0 < 1.5

def test_call_timeout_behavior(reach_fleet):
    # Measured, then written into the plan: with timeout=0.3 against a 2 s handler, when does the
    # call return; does a second call to the same instance wait for the first; does the late answer
    # of an abandoned call reach a later call. Assert only: the call returns in 0.3 s ± 0.1 s.
    ...

def test_no_client_left_after_stop(reach_fleet):
    ...  # after the run stops: no live thread or zenoh subscriber made by reach()
```
- [ ] **Step 2: Run** `uv run pytest dimos/robot/unitree/g1/test_fleet_rpc_reach.py -v`. Try, in this order, and keep the first that passes all four: (a) a client by qualified RPC name (`run_module_rpc_name(run_id, host_id, module_name)`, as `dimos shell` attaches); (b) one Spec attribute per robot filled by a remapping in the blueprint. Do not invent a third without asking.
- [ ] **Step 3:** Write the way that passed, and its limits (timeouts, what a caller sees on failure), into spec 6.1. With the measured timeout behavior, check the provisional times of spec 6.7/6.10 (`link_lost_s` 0.8 s, lease 1.0 s, call timeout 0.3 s) and the limits of Task 9's (f3), (f6), (f8); correct the numbers in the spec and in Task 9 if the measurement says so, and report the change at C1. If none of the two ways passes: stop, report, wait.
- [ ] **Step 4: Checkpoint.** Commit: `test(g1): a workstation module reaches each robot's hosted module by robot id`.

---

### Task 2: P1 - Executor split, single-robot path unchanged

**Files:**
- Create: `sonic_motion_executor.py`
- Modify: `sonic_motion_player.py`
- Test: `test_sonic_motion_executor.py` (new); the four existing test files unchanged

**Interfaces:**
- Produces: `class SonicMotionExecutorConfig(ModuleConfig)` with every field of today's `SonicMotionPlayerConfig`; `class SonicMotionExecutor(Module)` with `dedicated_worker = True` and RPCs
  `play(name: str, music: bool = True) -> dict[str, Any]` (`{"ok": bool, "text": str, "play_id": str | None}`; the text is today's `play_motion` reply, word for word),
  `stop_motion() -> str`, `pause_motion() -> str`, `freeze_motion() -> str`, `list_motions() -> list[str]`, `list_music() -> list[str]`, `get_music_volume() -> int`, `set_music_volume(volume: int) -> str`;
  plain methods (no `@rpc`) `_engage() -> str`, `_disengage() -> str`;
  hook `_on_result(run_name: str, text: str) -> None` called once per run with the final result text (default: log only).
- `SonicMotionPlayer(SonicMotionExecutor)`: `config: SonicMotionPlayerConfig` (same fields); `@rpc engage/disengage` calling `_engage/_disengage`; `@skill play_motion/stop_motion/freeze_motion/pause_motion` with today's docstrings and texts; `_on_result` sends the tool update as today.

- [ ] **Step 1: Write the failing tests** in `test_sonic_motion_executor.py` (use the `FakeDeploy` helper of `test_sonic_motion_player.py` by import):

```python
def test_executor_has_no_skill_and_no_engage_rpc():
    assert not [n for n in dir(SonicMotionExecutor) if getattr(getattr(SonicMotionExecutor, n), "__skill__", False)]
    for name in ("engage", "disengage"):
        assert not getattr(getattr(SonicMotionExecutor, name, None), "__rpc__", False)

def test_player_keeps_its_tools_and_rpcs():
    skills = {n for n in dir(SonicMotionPlayer) if getattr(getattr(SonicMotionPlayer, n), "__skill__", False)}
    assert skills == {"play_motion", "stop_motion", "freeze_motion", "pause_motion"}
    assert SonicMotionPlayer.engage.__rpc__ and SonicMotionPlayer.disengage.__rpc__

def test_executor_plays_to_the_end_without_a_tool_stream(fake_deploy, executor):
    executor._engage(); reply = executor.play("bad_hit", music=False)
    assert reply["ok"] and reply["play_id"]
    assert fake_deploy.wait_planner_commands(5, timeout=60)   # same sequence as the player test
```
- [ ] **Step 2:** Run → FAIL (no module).
- [ ] **Step 3: Move, do not rewrite.** Move the module body to `sonic_motion_executor.py`; keep lock order, constants and log texts. The only cut is at the tool stream: every `start_tool`/`stop_tool`/tool-update call moves behind `_on_result` and two more hooks if needed (`_on_started`, `_on_rebind`), which `SonicMotionPlayer` overrides. Names that tests import from `sonic_motion_player` (`SonicMotionPlayerConfig`, `safe_ending_s`, constants) stay importable from there.
- [ ] **Step 4: Verify.**
  `uv run pytest dimos/robot/unitree/g1/test_sonic_motion_player.py dimos/robot/unitree/g1/test_sonic_motion_core.py dimos/robot/unitree/g1/test_sonic_dance_keys.py dimos/robot/unitree/g1/test_sonic_reference.py -q` → PASS, and `git diff --stat -- '*test_sonic_motion_player.py' '*test_sonic_motion_core.py' '*test_sonic_dance_keys.py' '*test_sonic_reference.py'` → empty.
  `uv run pytest dimos/robot/unitree/g1/test_sonic_motion_executor.py -v` → PASS. `uv run mypy dimos/robot/unitree/g1/sonic_motion_executor.py dimos/robot/unitree/g1/sonic_motion_player.py` → clean.
- [ ] **Step 5: Checkpoint.** Commit: `refactor(g1): SonicMotionExecutor holds the motion player's execution; SonicMotionPlayer keeps its skills`.

---

### Task 3: Status, end reasons, run-scoped stop (6.2, 6.3)

**Files:** Modify `sonic_motion_executor.py`; Test `test_sonic_motion_executor.py`.

**Interfaces:**
- Produces: `get_motion_status() -> dict[str, Any]` with keys `state`, `run_id`, `name`, `music`, `motion_time_s`, `engaged`, `approved`, `why`, `feedback_fresh`, `planner_active`, `heartbeat_fresh`, `heartbeat_max_gap_s`, `heartbeat_expiries`, `fleet_contact_fresh`, `lag_s`, `lag_max_s`, `max_tick_gap_s`, `sampled_wall_s`, `leaving`, `detached`, `last` (`{"run_id", "name", "text", "end_reason", "confirmed"}` or `None`).
  `state` ∈ `idle, prepared, committed, hold, play, pausing, paused, stopping, returning, settle, handback, ended`. `end_reason` ∈ `completed, stopped_by_request, stopped_local, heartbeat_expired, fleet_lost, sync_cancelled, feedback_lost, left_pose_mode, send_failed, error, shutdown`.
  `stop_run(run_id: str) -> dict[str, Any]` (`{"ok": bool, "text": str}`; `ok=False`, text `"not current"` when `run_id` is not the active run's id).
  `clock_probe() -> dict[str, float]` (`{"wall_s", "mono_s"}`, both read first in the handler).
  `run_id` of an independent play is its `play_id`. `get_motion_status` changes nothing. `lag_max_s` is the largest lag since the run's first play tick; no call resets it, so the order of readers cannot change what the fleet sees. For an independent play, lag is measured from the first play tick.

- [ ] **Step 1: Failing tests** (one per row; all with the fake deploy):

```python
def test_status_walks_the_states(executor):        # idle → hold → play → returning → settle → handback → ended → idle fields
def test_leaving_is_set_when_the_stop_is_recorded_not_when_it_ends(executor):
    executor.play("catch_long", False); wait_state(executor, "play"); executor.stop_motion()
    s = executor.get_motion_status()
    assert s["leaving"] == "stopped_by_request" and s["state"] in ("play", "stopping")
@pytest.mark.parametrize("cause,reason", [("end", "completed"), ("stop_motion", "stopped_by_request"),
    ("feedback_stop", "feedback_lost"), ("deploy_to_planner", "left_pose_mode"), ("module_stop", "shutdown")])
def test_end_reason(executor, fake_deploy, cause, reason): ...
def test_stop_run_ignores_another_id(executor):
    first = executor.play("bad_hit", False)["play_id"]; finish(executor)
    second = executor.play("bad_hit", False)["play_id"]; wait_state(executor, "play")
    assert executor.stop_run(first) == {"ok": False, "text": "not current"}
    assert executor.get_motion_status()["leaving"] == ""
    assert executor.stop_run(second)["ok"]
def test_lag_max_survives_any_number_of_reads(executor):   # block the tx thread 100 ms: lag_max_s ≈ 0.1 on the 1st and on the 5th read
def test_status_read_changes_nothing(executor):           # 50 reads during a play: the deploy's message log equals a run with no reads
```
- [ ] **Step 2:** Run → FAIL. **Step 3:** Implement. `leaving` is written where the request or fault is first recorded (`_request_stop`, the pause and freeze paths, `_fail`, the watch), lock-free like the existing request flags. **Step 4:** `uv run pytest dimos/robot/unitree/g1/test_sonic_motion_executor.py -v` and the four unchanged files → PASS.
- [ ] **Step 5: Checkpoint.** Commit: `feat(g1): motion executor status, end reasons and run-scoped stop`.

---

### Task 4: P2 - `SonicMotionSkills`, one robot hosted

**Files:**
- Create: `sonic_motion_skills.py`
- Modify: `fleet_test_support.py` (fixture `dance_fleet`)
- Test: `test_sonic_motion_skills.py`, `test_fleet_motion_hosts.py` (new)

**Interfaces:**
- Consumes: Task 2-3 RPCs; Task 5 heartbeat (the fixture's run must publish the root heartbeat, as the fleet tests of phase 1 do through `deployed`); Task 6 local endpoint, `dance_robots`, `robot_blueprint` and validators; `three_hosts`; `demo_sonic_fake_deploy.py`.
- Produces: `class MotionExecutorSpec(Spec, Protocol)` (`play`, `stop_motion`, `pause_motion`, `get_motion_status`, `list_motions`); `class SonicMotionSkills(Module)` with `_executor: MotionExecutorSpec` and skills
  `play_motion(name: str, music: bool = True) -> str` (`lifecycle="background"`, `uses=[CAP_MOVEMENT]`; returns the Executor's text; then follows the status at 5 Hz and sends `last["text"]` as the tool update when that `play_id` ends; a status that fails 3 times in a row gives the update `"Link to the robot lost; the result is unknown."`),
  `stop_motion() -> str`, `pause_motion() -> str` (refused with `"A synchronized run cannot be paused from the workstation."` when the status shows a sync run that is not detached), `motion_status() -> str`.
  Fixture `dance_fleet(three_hosts, tmp_path) -> DanceFleet` with `.mcp_url`, `.deploy_log(robot_id) -> list[Message]`, `.local_url(robot_id)`, `.rpc_call(robot_id, method, *args)`, and a helper `engage(dance_fleet, robot_id)` that posts `/engage` to the local endpoint: per robot one fake deploy on its own free ports and one hosted Executor (`reference_port`, `feedback_endpoint` from the fixture; `kit_dir` = a temp kit built from `test_data/motion_player/`).

- [ ] **Step 1: Failing tests.**

```python
def test_tools_are_qualified(dance_fleet):
    assert {"g1_222__play_motion", "g1_222__stop_motion", "g1_222__motion_status"} <= mcp_tools_list(dance_fleet.mcp_url)
    assert not {t for t in mcp_tools_list(dance_fleet.mcp_url) if "engage" in t}

def test_play_to_end_result_reaches_the_workstation(dance_fleet):
    engage(dance_fleet, "222")
    assert "started" in mcp_call(dance_fleet.mcp_url, "g1_222__play_motion", name="bad_hit", music=False)
    update = wait_tool_update(dance_fleet.mcp_url, "g1_222__play_motion", timeout=60)
    assert "planner" in update
    assert kinds(dance_fleet.deploy_log("222")) == kinds(SINGLE_ROBOT_REFERENCE_LOG)   # same message sequence as the loopback test
    assert pose_messages(dance_fleet.deploy_log("224")) == []

def test_stop_mid_play(dance_fleet): ...          # ends with planner commands; update names where it stopped
def test_skill_module_on_a_robot_host_is_refused(three_hosts): ...   # placement validator of Task 6
```
- [ ] **Step 2-4:** Run → FAIL; implement; `uv run pytest dimos/robot/unitree/g1/test_sonic_motion_skills.py dimos/robot/unitree/g1/test_fleet_motion_hosts.py -v` → PASS.
- [ ] **Step 5: Checkpoint.** Commit: `feat(g1): per-robot motion skills on the workstation call the hosted executor`.

---

### Task 5: P3 - root heartbeat in the Executor (6.7)

**Files:** Modify `sonic_motion_executor.py`; Test `test_sonic_motion_executor.py`.

**Interfaces:**
- Consumes: `dimos.hosted.heartbeat.RootHeartbeatGate`, as `SonicExecutionModule` uses it.
- Produces: config `require_root_heartbeat: bool = False`, `root_heartbeat_expiry_seconds: float = 1.0`, `heartbeat_drop_flag: Path | None = None`. Start-time check, as in `SonicExecutionModule._check_heartbeat_config`: a hosted Executor (`is_hosted_rpc_name`) without `require_root_heartbeat` raises; a drop flag outside simulation raises.

- [ ] **Step 1: Failing tests** (inject the gate's clock and sequence numbers; no real root):

```python
def test_no_heartbeat_seen_refuses_play(hb_executor):
    assert "heartbeat" in hb_executor.play("bad_hit", False)["text"] and not hb_executor.play("bad_hit", False)["ok"]
def test_expiry_in_play_runs_the_ordinary_stop(hb_executor, fake_deploy):
    start_play(hb_executor); stop_beats(hb_executor)
    wait_leaving(hb_executor, "heartbeat_expired", within=1.2)
    assert ending_kinds(fake_deploy) == ORDINARY_STOP_KINDS        # ramp, return, settle, 5 planner commands; never the emergency return
    assert hb_executor.get_motion_status()["last"]["end_reason"] == "heartbeat_expired"
def test_expiry_in_hold_goes_to_planner(hb_executor): ...
def test_expiry_while_paused_returns(hb_executor): ...
def test_returned_heartbeat_restarts_nothing(hb_executor): ...     # beats again: state stays idle, no pose message
def test_gap_counters(hb_executor): ...                            # heartbeat_max_gap_s, heartbeat_expiries
def test_single_robot_player_ignores_heartbeat(player): ...        # default off: plays with no beats at all
```
- [ ] **Step 2-4:** Run → FAIL; implement (the supervisor's watch asks `fresh()` each loop and records the stop like a stop request; reason `heartbeat_expired`); run this file and the four unchanged files → PASS.
- [ ] **Step 5: Checkpoint.** Commit: `feat(g1): the motion executor ends a motion when the root heartbeat expires`.

---

### Task 6: P3 - local control, operator-only, port rule, fleet blueprint (6.8, 6.9, 6.13)

**Files:**
- Create: `sonic_motion_local_control.py`, `sonic_dance_fleet.py`, `blueprints/basic/unitree_g1_sonic_dance_fleet.py`
- Modify: `sonic_motion_executor.py`, `sonic_dance_keys.py`, `dimos/robot/all_blueprints.py` (generated)
- Test: `test_sonic_motion_local_control.py`, `test_sonic_dance_fleet.py` (new); `test_sonic_dance_keys.py` gets **added** tests only, in a new file `test_sonic_dance_keys_local.py`

**Interfaces:**
- Produces:
  Executor config `local_control_port: int | None = None` (bind `127.0.0.1` only; the address is not configurable).
  `sonic_motion_local_control.serve(executor: SonicMotionExecutor, port: int) -> Callable[[], None]` (returns the closer). Routes, all `POST` with a JSON reply `{"text": str}`: `/stop`, `/pause`, `/engage`, `/disengage`; `GET /status` → the status dict. Each is a direct method call. `/pause` is today's `pause_motion` (a second one resumes, as the key `p` does). State rules: an accepted `/stop` ends the run with `stopped_local` and does not detach; an accepted `/pause` on a sync member in `hold` or `play` sets `detached` (Task 7 uses it); `GET /status`, `/engage`, `/disengage` and every refused request change no run state.
  `sonic_dance_keys.py`: option `--local-port N` → the console posts to `http://127.0.0.1:N/<route>` instead of MCP; keys and printed texts unchanged.
  `sonic_dance_fleet.py`: `dance_robots(g: GlobalConfig) -> list[DanceRobot]` (`id`, `ip`, `host_name = f"g1-{id}"`, `profile`; from `ROBOT_IPS` and `hosts_file()`; needs only `ip` in a profile; same errors as `fleet_robots` for empty, repeated or unknown IPs); `robot_blueprint(robot: DanceRobot) -> MetaBlueprint` (Executor hosted with `require_root_heartbeat=True`, `local_control_port`, per-profile `kit_dir`/ports/`music_iface`; `SonicMotionSkills` local; `.namespace(f"g1_{id}", share_tf=False)`); `dance_fleet_parts(g) -> MetaBlueprint`; `validate_dance_fleet(...)` and `validate_dance_fleet_placement(...)`: refuse a `@skill` module on a robot Host, a hosted Executor without `require_root_heartbeat`, a `SonicMotionPlayer` anywhere in the graph, `heartbeat_drop_flag` or any sim test switch outside simulation.
  Blueprint variable `unitree_g1_sonic_dance_fleet` (this task: robots + `McpServer`; Tasks 9 and 11 add the fleet module and the page).

- [ ] **Step 1: Failing tests.**

```python
def test_local_stop_needs_no_rpc(executor_with_local):            # start play; POST /stop → ordinary stop, end_reason "stopped_local"
def test_engage_only_through_the_local_endpoint(dance_fleet):   # added to test_fleet_motion_hosts.py in Task 4, where the fixture exists
    with pytest.raises(Exception):
        dance_fleet.rpc_call("222", "engage")                     # no such RPC on the Executor
    assert not {t for t in mcp_tools_list(dance_fleet.mcp_url) if "engage" in t}
    assert requests.post(dance_fleet.local_url("222") + "/engage").json()["text"]
def test_status_and_refused_requests_change_nothing(executor_with_local):   # GET /status x20, POST /pause while idle, POST /engage in play: state, leaving, detached unchanged
def test_endpoint_refuses_other_addresses(executor_with_local):   # connect to a non-loopback local address → ConnectionRefusedError
def test_local_stop_with_the_workstation_side_gone(dance_fleet):   # also added in Task 4  # stop the workstation Host and root; heartbeat ignored by the test flag; POST /stop still ends the run
def test_bind_conflict_fails_start_and_sends_nothing(tmp_path):   # another PUB holds the port → start raises; the SUB probe saw 0 messages
def test_validators(...):                                         # one case per refusal listed above
def test_keys_local_mode_same_texts(fake_local_endpoint): ...
```
- [ ] **Step 2-4:** Run → FAIL; implement; `uv run pytest dimos/robot/unitree/g1/test_sonic_motion_local_control.py dimos/robot/unitree/g1/test_sonic_dance_fleet.py dimos/robot/unitree/g1/test_sonic_dance_keys_local.py dimos/robot/test_all_blueprints_generation.py -v` → PASS (the two `dance_fleet` tests above run in Task 4).
- [ ] **Step 5: Checkpoint.** Commit: `feat(g1): loopback operator control in the executor, and the fleet dance blueprint with its validators`.

---

### Task 7: Sync run on the PC2 side (6.5, 6.6 start alignment, 6.7 lease, 6.11)

**Files:**
- Create: `sonic_motion_sync.py`
- Modify: `sonic_motion_executor.py`
- Test: `test_sonic_motion_sync.py` (pure), `test_sonic_motion_executor.py`

**Interfaces:**
- Produces (Executor RPCs):
  `sync_prepare(run_id: str, name: str, music: bool, start_wall_s: float) -> dict[str, Any]` → `{"ok", "text", "conditions"}` with `conditions = {"motion_sha256", "music_sha256" (str | None), "frames", "duration_s", "speed", "hold_s", "ramp_s", "return_s", "settle_s", "look", "revision"}` (`revision` from `dimos.hosted.machine.code_revision`).
  `sync_commit(run_id: str) -> dict[str, Any]`, `sync_cancel(run_id: str) -> dict[str, Any]`, `sync_keepalive(run_id: str) -> dict[str, Any]` (the status dict plus `"renewed": bool`).
  Config: `fleet_contact_expiry_s: float = 1.0`, `music_trim_s: float = 0.0` (added to the music start offset), sim-only `sync_test_switches: Path | None = None` (a JSON file read per call: `{"drop_commit": bool, "drop_cancel": bool, "drop_answers": bool, "fail_stop_run": bool}`; refused outside simulation by the validator of Task 6).
- `sonic_motion_sync.py` (pure): `class SyncSlot` with `prepare(run_id, now_wall, start_wall, hold_s) -> Verdict`, `commit(run_id) -> Verdict`, `cancel(run_id) -> Verdict`, `keepalive(run_id, now_mono) -> bool`, `tick(now_mono) -> Action` (`none | begin_hold | self_cancel | contact_lost`), `detach()`, `finish(run_id)`; it keeps the last 16 ended ids.

- [ ] **Step 1: Pure tests** (`test_sonic_motion_sync.py`), one assertion each:
  prepare refused when `start - hold_s - now < 1.0` and when `start - now > 30`; refused for a remembered id and while another id is held; the same prepare twice → the same verdict, state unchanged; commit of an unknown id refused; commit twice → same; no commit by `start - hold_s` → `tick` gives `self_cancel`; cancel of an unknown or ended id → ok; cancel before the hold → slot empty; keepalive of another id → `False`; no keepalive for 1.0 s after commit → `contact_lost`; two keepalives missed (0.2 s) → `none`; after `detach()` → never `contact_lost`; the 17th ended id pushes out the 1st.
- [ ] **Step 2: Executor tests** (fake deploy):

```python
def test_first_play_send_is_at_T(executor, fake_deploy):
    T = time.time() + 4.0; prepare_commit(executor, "r1", "bad_hit", T)
    assert abs(first_play_recv_wall(fake_deploy) - T) < 0.010      # receive side, one clock
    assert abs(executor_log_first_play_wall(executor) - T) < 0.002
    assert 0.018 <= min_gap(fake_deploy) and max_gap(fake_deploy) <= 0.040
def test_wall_clock_step_after_commit_does_not_move_the_start(executor, patched_wall): ...   # Review Focus 2
def test_gate_hashes_the_bytes_it_plays(executor, kit):                                      # Review Focus 1
    listed = executor.list_motion_files()["bad_hit"]["motion_sha256"]
    replace_motion_keeping_size_and_mtime(kit, "bad_hit")
    assert executor.sync_prepare("r1", "bad_hit", False, soon())["conditions"]["motion_sha256"] != listed
def test_music_played_is_the_music_hashed(executor, kit, helper_stub):      # replace the .wav after prepare, same size and mtime: the helper stub's recorded sha256 of the file it was given == conditions["music_sha256"]
def test_local_stop_and_local_pause_end_differently(executor_with_local):   # sync run: /stop → stopped_local, detached False; /pause → state paused, detached True, leaving set
def test_second_local_pause_holds(executor_with_local):                    # second /pause: still paused, detached stays True, no fleet_lost
def test_refused_local_pause_does_not_detach(executor_with_local):          # /pause in hold ("not playing yet") or during the ending: detached stays False, leaving stays empty
def test_status_has_sync(executor):                                          # "sync": False for an independent play and idle, True from prepare to the end of a sync run
def test_executor_refuses_rpc_pause_of_a_sync_member(executor):             # pause_motion() RPC on an attached sync member: refused with SYNC_PAUSE text, no state change (the skills' status check is only a fast path; the executor decides)
def test_end_reason_priority(executor):                                     # fleet_lost then stopped_local then sync_cancelled requests: the first applied wins; a fault seen later (feedback lost) still names the end (fault first)
def test_start_error_is_reported(executor):                                  # status/last carry start_error_s = first play send - T (monotonic), apart from lag_s
def test_uncommitted_run_never_reaches_the_deploy(executor, fake_deploy): ...   # prepare only → no pose-mode command, state back to idle
def test_cancel_in_hold_goes_to_planner / test_cancel_in_play_is_the_ordinary_stop
def test_heartbeat_expiry_while_committed_cancels(hb_executor, fake_deploy): ...
def test_contact_lost_in_play_ends_with_fleet_lost(executor): ...
def test_local_pause_detaches(executor_with_local): ...   # status detached=True; no fleet_lost afterwards; keepalive says renewed=False
def test_stale_ids(executor): ...   # commit/stop_run/cancel of the run before leave a new run untouched
```
  Also `list_motion_files() -> dict[str, dict[str, Any]]` (`frames`, `duration_s`, `motion_sha256`, `music_sha256`; cached by size and mtime).
- [ ] **Step 3: Implement.** `T` → monotonic once, at commit: `t_mono = time.monotonic() + (start_wall_s - time.time())`. The transmit loop moves its phase one time before the hold so that a tick falls on `t_mono`; the hold length in ticks is `round(hold_s * 50)` counted back from `t_mono`. Motion: read the file once, hash the bytes, `load_motion` from the same bytes (`io.BytesIO`). Music: at prepare read the `.wav` once, hash the bytes, and write the same bytes to a private file (mode 0600, in a temp folder the Executor makes and removes); the helper plays that copy. The file under `kit_dir` is not opened again for this run.
- [ ] **Step 4:** `uv run pytest dimos/robot/unitree/g1/test_sonic_motion_sync.py dimos/robot/unitree/g1/test_sonic_motion_executor.py -v` and the four unchanged files → PASS.
- [ ] **Step 5: Checkpoint.** Commit: `feat(g1): scheduled synchronized start in the motion executor (prepare, commit, cancel, contact lease)`.

---

### Task 8: Fleet logic, pure (6.5 fleet rules, 6.6, 6.10)

**Files:** Create `sonic_motion_fleet_core.py`; Test `test_sonic_motion_fleet_core.py`.

**Interfaces:**
- Produces:
  `clock_pairs(probes: dict[str, list[Probe]], limit_s: float = 0.010) -> ClockVerdict` (`Probe = (t0, t1, wall_s)`; per robot the probe with the smallest `(t1 - t0) / 2`; `offset = wall_s - (t0 + t1) / 2`; fails when any pair has `|off_i - off_j| + u_i + u_j > limit_s`; the verdict carries every pair's numbers).
  `conditions_differ(conditions: dict[str, dict[str, Any]]) -> list[tuple[str, str]]` (robot, item).
  `ready(status: dict[str, Any]) -> str | None` (the reason a robot cannot join, or `None`).
  `left_plan(status: dict[str, Any] | None, expected: set[str], link_lost: bool) -> str | None`.
  `action_for(state: str, detached: bool) -> Literal["cancel", "stop_run", "none"]` (the table of 6.10).
  `class DriftWatch` with `update(lags: dict[str, tuple[float, float]], now: float) -> DriftVerdict` - per robot `(behind_s, lag_max_s)` with `behind_s = start_error_s + lag_s` (C2 review: start error and playback lag both count; drift = max − min of `behind_s`) - (`drift_s`, `mark: Literal["ok", "drift", "out_of_sync"]`, `stop: bool`; values 0.020, 0.050 for 1.0 s, 0.2 on `lag_max_s`; `drift_action: Literal["warn", "stop"] = "warn"`).
  `class PollHealth(link_lost_s: float = 0.8)` (`ok(now)`, `failed(now)`, `lost(now) -> bool`: true when the last good answer is older than `link_lost_s`; it is asked by a timer, so it does not wait for a call to return).

- [ ] **Step 1: Failing tests,** with these fixed cases: offsets `+4 ms` and `-4 ms`, `u = 1 ms` each → pass (10 ms); `+5` and `-5`, `u = 1` → fail (12 ms); one robot → pass; conditions differing in `speed` only → `[("224", "speed")]`; `music_sha256` `None` on both → no difference, `None` on one → difference; `left_plan` for `leaving="stopped_local"`, for state `paused`, for `ended` + `completed` (→ `None`), for a link lost by `PollHealth` (no good answer for 0.8 s; 0.7 s → not lost), for a status with a missing key (→ counted as a failed poll, not an exception; Review Focus 4); `action_for` for each row of the 6.10 table and for a detached member (`none`); drift 0.019 → `ok`, 0.021 → `drift`, 0.051 for 0.9 s → `drift`, for 1.0 s → `out_of_sync` and `stop=False`, `lag_max_s` 0.21 on one robot → `stop=True`, `drift_action="stop"` → `stop=True` at `out_of_sync`.
- [ ] **Step 2-4:** Run → FAIL; implement; `uv run pytest dimos/robot/unitree/g1/test_sonic_motion_fleet_core.py -v` → PASS.
- [ ] **Step 5: Checkpoint.** Commit: `feat(g1): fleet motion decisions as pure functions`.

---

### Task 9: P4 - `SonicMotionFleet` module, two robots

**Files:**
- Create: `sonic_motion_fleet.py`
- Modify: `blueprints/basic/unitree_g1_sonic_dance_fleet.py`, `sonic_dance_fleet.py`, `fleet_test_support.py`
- Test: `test_fleet_motion_hosts.py`

**Interfaces:**
- Consumes: `reach` (Task 1), Executor RPCs (Tasks 3, 7), `sonic_motion_fleet_core` (Task 8).
- Produces: `class SonicMotionFleetConfig(ModuleConfig)`: `robot_ids: list[str]`, `lead_s: float = 6.0`, `prepare_timeout_s: float = 1.5`, `call_timeout_s: float = 0.3`, `max_pair_clock_error_s: float = 0.010`, `drift_action: Literal["warn", "stop"] = "warn"`.
  `class SonicMotionFleet(Module)`: skills `play_motion_all(name: str, music_robot: str = "") -> str`, `stop_motion_all() -> str`, `fleet_motion_status() -> str`; RPCs for the page `fleet_state() -> dict[str, Any]` (`{"robots": {id: {"status" | None, "link": "ok" | "lost", "motions": {...}}}, "run": {"run_id", "name", "music_robot", "members", "drift_s", "mark", "alarm"} | None, "same": {motion: "yes" | "no"}}`), `play_one(robot_id: str, name: str, music: bool) -> str`, `stop_one(robot_id: str) -> str`.
  One poll thread per robot (5 Hz; 10 Hz and `sync_keepalive` for the members the fleet wants to keep playing; one call in flight per robot). One lock makes `play_motion_all` single: a second call while a run is being set up or is active returns `"A synchronized run is already active (<name>); nothing started."`.
  `stop_one` on a sync member = a person's stop: `stop_run(run_id)` to every member at once. `stop_one` on a detached or independent robot = `stop_motion()` once. `stop_motion_all` = for each robot, `stop_run(current id)` if it has a run, sent at once to all, plus `stop_motion()` to detached robots.

- [ ] **Step 0 (C2 review additions):** `SonicMotionSkills._follow` ends with the module (a stop event checked each poll; `stop()` joins it); its status call uses the Task 1 call helper with a timeout, so "link lost" takes about `3 × (poll + timeout)` and the test asserts that bound; a malformed status (not a dict, missing keys, wrong types) counts as a failed read, never an exception out of the thread; 100 plays in a row leave no follow thread and no callback behind.
- [ ] **Step 0b (C2 review; DriftWatch itself is Task 8):** the poll feeds DriftWatch both measures: `start_error_s` (first play send minus `T`, per robot) and `lag_s` (since the first play send). The fleet's drift is `max_i(start_error_i + lag_i) - min_i(start_error_i + lag_i)`; the DriftWatch of Task 8 takes these sums, and its tests include a case where the lags are equal and the start errors differ.
- [ ] **Step 0: Before the poll loop (C1 review).** (a) Callback growth: with the toy graph of Task 1, call a busy instance 600 times with a 0.3 s timeout (one minute of 10 Hz timeouts), then 600 good calls. Record the size of the RPC layer's response map (or whatever holds pending callbacks; find it in `dimos/protocol/rpc/`), thread count and open file count before and after. Pass: no growth beyond a fixed small number. If it grows, fix it in the fleet's call helper (or report the RPC layer bug at C3) before Step 3. (b) The slot limit is one constant, `MAX_FLEET_ROBOTS = 8`, beside the slots; `dance_fleet_parts` raises at build for 9 or more robots with a message naming the limit.
- [ ] **Step 1: Failing tests** (fixture `dance_fleet` with both robots, the fleet module added; switches through `sync_test_switches`):

```python
def test_play_one_leaves_the_other_idle(dance_fleet)                    # (a1) 224's deploy: planner idle only
def test_independent_plays_stop_one_keeps_the_other(dance_fleet)        # (a2)
def test_play_all_both_play_to_the_end(dance_fleet)                     # (b) first play messages ≤ 10 ms apart
def test_prepare_failure_moves_no_robot(dance_fleet)                    # (c) 224 not engaged → no pose-mode command at either deploy; reply names 224
def test_dropped_commit_moves_no_robot(dance_fleet)                     # (d)
def test_duplicate_and_stale_commands(dance_fleet)                      # (e), (f10)
def test_local_stop_propagates_within_half_a_second(dance_fleet):       # (f)
    t_req = local_post(dance_fleet, "222", "/stop")
    assert stop_applied_wall(dance_fleet, "224") - t_req <= 0.5         # propagation delay; ending time reported apart
def test_local_pause_stops_the_other_and_stays_paused(dance_fleet)      # (f2)
def test_blocked_polls_one_member(dance_fleet)                          # (f3) from the fault: link lost detected ≤ 0.9 s; 224's stop applied ≤ 1.2 s; 222's stop ENTERED ≤ 1.2 s (lease); 222's end reason fleet_lost (ending time reported apart)
def test_one_way_fault(dance_fleet)                                     # (f6) drop_answers on 222, from the first dropped answer: detected ≤ 0.9 s; 222's stop ENTERED ≤ 2.0 s (0.8 + 1.0 + margin); 224's stop applied ≤ 1.2 s; end reason fleet_lost
def test_stop_run_fails_but_polls_work(dance_fleet)                     # (f7) fail_stop_run on 222: it still ends, by the lease
def test_two_lost_polls_do_not_end_a_run(dance_fleet)                   # (f8) two keepalive timeouts in a row (0.6 s with no answer): no link lost, no stop; and never two keepalives in flight to one robot
def test_detached_member(dance_fleet)                                   # (f9) lease expiry does nothing; Stop all returns it; play_motion_all refused, names it
def test_conditions_gate(dance_fleet)                                   # (g) motion hash, music hash, music missing on one, speed: each refused, names robot + item
def test_uncancellable_member_is_stopped_and_alarmed(dance_fleet)       # (h) drop_cancel on 222
def test_heartbeat_expiry_while_committed(dance_fleet)                  # (f5) no pose-mode command anywhere
def test_one_robot_fleet(dance_fleet_one)                               # Review Focus 3; slots 1-7 stay None and are never called
def test_robot_count_limits()                                           # blueprint build only, no Hosts: 1, 2 and 8 robots build with slots 0..n-1 remapped and the rest None; 9 raises naming MAX_FLEET_ROBOTS
def test_timeouts_leave_nothing_behind(reach_toy)                       # Step 0 (a) as a test, 100 timeouts (shorter), same pass rule
def test_two_play_all_at_once(dance_fleet)                              # Review Focus 5: one "started", one "already active"
```
- [ ] **Step 2-4:** Run → FAIL; implement; `uv run pytest dimos/robot/unitree/g1/test_fleet_motion_hosts.py -v` → PASS; `uv run pytest dimos/robot/unitree/g1 dimos/hosted -q` → no new failure.
- [ ] **Step 5: Checkpoint.** Every fault test records five times and the report lists them apart: fault made, fault detected by the fleet, lease expired on the PC2, stop entered, run ended. Limits are set on the first four only. Report the measured propagation delays (min, median, max over 10 runs of (f)). Commit: `feat(g1): SonicMotionFleet runs synchronized dances and propagates stops`.

---

### Task 10: P3 and P5 - process-level simulation

**Files:**
- Create: `demo_fleet_dance_sim.py`, `docs/artifacts/g1_fleet_motion_20261214/run-fleet-dance.sh`, `docs/artifacts/g1_fleet_motion_20261214/README.md` (results)

**Interfaces:**
- Consumes: the blueprint of Task 9; `demo_sonic_fake_deploy.py --log`; the layout of `docs/artifacts/g1_multi_upstream_20261210/run-fleet.sh` (three Hosts with their own `XDG_STATE_HOME`/`XDG_RUNTIME_DIR`, a sim hosts file through `G1_SONIC_HOSTS_FILE`).
- Produces: `run-fleet-dance.sh <run-name>` = `unshare -rn` → `ip link set lo up` → workstation Host, stand-in Hosts `g1-222`/`g1-224`, two fake deploys on distinct loopback ports, root `dimos run unitree-g1-sonic-dance-fleet` → `python -m dimos.robot.unitree.g1.demo_fleet_dance_sim --case <name> --out <dir>`; exit 0 only if every case passed; `results.json` with every measured time.

- [ ] **Step 1: Cases and pass conditions** (each written as a function `case_<name>() -> CaseResult` that reads the fake deploy logs and Executor logs):

| Case | Pass |
|---|---|
| `root_kill_play` (P3 a) | After `SIGKILL` of the root in `play`: stop entered ≤ 1.2 s. Apart: the run ends with planner commands, reason `heartbeat_expired`. Reported for `bad_hit` and `catch_long`: stop entered, first planner request, verdict |
| `root_pause` (P3 b) | `SIGSTOP` 1.5 s in `play`: stop entered ≤ 1.2 s after `SIGSTOP`; after `SIGCONT` the ending goes on to the planner; no new pose-mode command for 10 s |
| `root_stop_midplay` (P3 f) | `dimos stop` at the root in `play`: the safe ending's five planner commands are in the deploy log before the fragment's worker exits |
| `fleet_worker_kill` (P4 f4) | The `SonicMotionFleet` worker is killed in a sync run, the root lives: both members end with `fleet_lost` |
| `sync_start_x10` (P5) | 10 sync starts: first play messages of the two deploys ≤ 10 ms apart; each ≤ 2 ms from `T` in its Executor log |
| `stall_100ms` (P5) | `SIGSTOP` 100 ms of one Executor's worker: `lag_s` and `lag_max_s` show 0.1 s ± one tick; the run is marked `out_of_sync` after 1 s; the show goes on |
| `stall_300ms_x10` (P5) | 300 ms, 10 repeats at random poll phases: the fleet stops the run every time |
| `clock_offset` (P5) | A pair offset of 15 ms injected (sim switch on `clock_probe`): the run is refused and the reply shows the pair's numbers |

- [ ] **Step 2: Run** `bash docs/artifacts/g1_fleet_motion_20261214/run-fleet-dance.sh sim-01` → exit 0. A failing case is fixed in the owning task's files, with a unit test added there.
- [ ] **Step 3:** Write `README.md`: the table with measured values, the three ending times of `root_kill_play` (this is the report the lost-link go-ahead of spec 6.7 needs), and what simulation does not show (applied start, audio).
- [ ] **Step 4: Checkpoint.** Commit: `test(g1): fleet dance process-level simulation and its evidence`.

---

### Task 11: P6 - fleet page

**Files:**
- Create: `sonic_fleet_dance_page.py`
- Modify: `blueprints/basic/unitree_g1_sonic_dance_fleet.py`
- Test: `test_sonic_fleet_dance_page.py`

**Interfaces:**
- Consumes: `SonicMotionFleet.fleet_state/play_one/stop_one/play_motion_all/stop_motion_all` through a Spec (same Host).
- Produces: `class SonicFleetDancePageConfig(ModuleConfig)`: `host: str = "127.0.0.1"` (a start with `0.0.0.0` or `::` raises), `port: int` (default from a shared constant beside the single-robot page's). Routes: `GET /` (HTML of spec 6.12), `GET /api/fleet` → `fleet_state()`, `POST /api/play` `{"robot": "<id>" | "all", "name": str, "music": bool, "music_robot": str}`, `POST /api/stop` `{"robot": "<id>" | "all"}`. Each handler is one call of one fleet method; the JavaScript only renders `fleet_state` and posts.

- [ ] **Step 1: Failing tests.**

```python
def test_page_and_mcp_give_the_same_result(dance_fleet_page):     # play all + stop all through /api, then through MCP: same reply texts, same deploy message kinds
def test_state_fields(dance_fleet_page):                          # every state of spec 6.3 that the fixture can reach appears in /api/fleet; "same" is "no" after one robot's file is changed
def test_no_engage_pause_routes(dance_fleet_page):                # POST /api/engage, /api/disengage, /api/pause → 404
def test_refuses_all_interfaces():                                # host="0.0.0.0" → start raises
def test_html_has_no_fleet_logic(page_html):                      # no "sync_", "prepare", "commit", "keepalive" in the script
```
- [ ] **Step 2-4:** Run → FAIL; implement; `uv run pytest dimos/robot/unitree/g1/test_sonic_fleet_dance_page.py dimos/robot/test_all_blueprints_generation.py -v` → PASS. For the look: with the sim of Task 10 running, a headless browser started inside the same network namespace (`chromium --headless --screenshot`, by `run-fleet-dance.sh --page-shot`) saves screenshots of the idle page, a sync run and an alarm under `docs/artifacts/g1_fleet_motion_20261214/page/`. A browser on the workstation cannot reach that namespace's loopback. If no headless browser is installed, save `curl` of `/` and `/api/fleet` instead and say so in the report.
- [ ] **Step 5: Checkpoint.** Commit: `feat(g1): fleet dance page on the workstation`.

---

### Task 12: P7 - hardware procedure (written, not run)

**Files:** Modify `docker/g1-demo/RUNBOOK.md` (new section "Fleet dance"); no `RUNBOOK.ko.md` change unless the user asks.

- [ ] **Step 1:** Write the section: (1) the preflight list of spec section 8, each line with its command and the expected output (`chronyc tracking`, `ss -ltn 'sport = :5556'`, `sha256sum` of the kit files, `dimos host ls`); (2) trust statement of spec 6.8 and "review PC2 access before real operation"; (3) the order 222 alone → 224 alone → both, each with its pass condition from spec P7; (4) how each of the five measures of spec 6.6 is taken and when a result is "not judged"; (5) the two separate go-aheads: any run on 224, and the lost-link stop on a robot; (6) what stays open in issue #48 (automatic 5556 handoff, agent blueprint, Dex3 collision check tool).
- [ ] **Step 2: Verify** by reading it against spec sections 6.6, 6.7, 6.8, 7 (P7) and 8: every preflight line and every P7 pass condition is there.
- [ ] **Step 3: Checkpoint.** Commit: `docs(g1): fleet dance preflight list and hardware procedure`. Then stop: every hardware step needs the user.

---

## Spec coverage

| Spec | Task |
|---|---|
| 6.1 modules, P0.5 | 1, 2, 4, 9 |
| 6.2, 6.3 interface, status, `stop_run` | 3, 7 |
| 6.4 MCP tools | 4, 9 |
| 6.5 prepare / commit / cancel, play conditions | 7 (PC2), 8-9 (fleet) |
| 6.6 alignment, clock check, lag policy, measures | 7, 8, 10; hardware measures in 12 |
| 6.7 heartbeat, fleet contact lease, failure table | 5, 7, 9, 10 |
| 6.8 local control, operator-only, trust statement | 6, 12 |
| 6.9 port rule | 6 |
| 6.10 propagation, detached member | 7, 8, 9 |
| 6.11 checksums | 7, 9 |
| 6.12 page | 11 |
| 6.13 blueprint, validators | 6, 9, 11 |
| 7 P0-P7 | 0, 1, 2, 4, 5-6, 9, 10, 11, 12 |
| 8 preflight | 12 |

### Changes made during C4 (Task 10) and its review

- Harness `demo_fleet_dance_sim.py` and launcher `docs/artifacts/g1_fleet_motion_20261214/run-fleet-dance.sh`;
  results and limits in that folder's README. Real faults only (signals, iptables DROP, tc netem delay).
- C4 review R1: the fleet worker to kill is picked only from this run's log, this stack's workstation
  Host tree, younger than the stack (`select_fleet_pid`, unit test); none or two candidates fail the case.
- R2: launcher `set -euo pipefail`; exit 0 / 1 (unknown case) / 124 (timeout) checked. On SIGTERM the
  harness ignores the second SIGTERM `timeout` sends to the group and finishes its cleanup.
- R3: first play window (first frame + hold ticks) and first pose change are reported apart.
- R4/R5: stall_300ms checks both end reasons and the fleet's drift reason; stall_100ms reports when each
  mark was first seen and fails if out_of_sync shows before 0.9 s.
- R6: root_stop_midplay times the executor's own process (bound to the reference port) apart from the
  fragment tree.
- Added: net_cut_222, net_delay_222 (222 on its own workstation port, isolation checked); 32 MiB music.
- Found by the harness: stop times must be read for both robots in one loop (sequential reads made the
  second robot's time the harness's). The fake deploy log is in microseconds (ms hid the skew).

### Changes made during C5 (Tasks 11-12)

- Page `sonic_fleet_dance_page.py` calls `SonicMotionFleet` through a Spec (same Host), no MCP hop.
  Port 7792 (`FLEET_PAGE_PORT`); a host of `0.0.0.0`, `::` or empty fails at config. The robot
  rows also mark the sync members and the music robot (the 6.12 mockup's "music").
- Hosted page tests use a `dance_extra` fixture (more workstation blueprints) in `fleet_test_support.py`.
- Screenshots: `page_shots` case of the C4 harness, headless Google Chrome in the namespace with a
  throwaway profile; files under `docs/artifacts/g1_fleet_motion_20261214/page/` (PNG is LFS).
- RUNBOOK section 10 drafted by a subagent, checked here. Not in the spec's repo: a PC2 Host start
  script (6.9) and a PC2 Host container; the RUNBOOK says so and keeps a `<host-container>` placeholder.
- Pre-commit found: no pre-commit hook is installed in this clone (commits C1-C4 ran none);
  `sonic_motion_player.py` is 108 KB, over the 75 KB large-file limit (71.5 KB on fork main);
  em dashes in this plan (fixed); results JSON without a final newline (harness fixed).

### Changes made after the C5 review

- Large file: `sonic_motion_player.py` is in `[tool.largefiles].ignore`, with the reason (its
  tests patch module globals and check shared timing and locks). A split is a separate refactor.
  The hook also lists `.github/workflows/ci.yml` and `demo_navigation_fleet.py`; both come
  unchanged from the multi-robot base `19f8cef14e`. No hook is installed (shared git directory);
  pre-commit runs by hand on the branch's files, and the C1-C4 commits are not rewritten.
- Page buttons read the music settings when pressed (they were fixed at each 500 ms render).
  The poll no longer rebuilds the tables: rows are built when the robots or the motion files
  change, and cells are updated in place.
- Stale state: `fleet_state` gives `status_age_s` per robot and, for the run, `music` and
  `ended` (member -> end reason). A lost robot's row shows its last answer in grey with its age
  and "engaged: unknown"; a member that ended shows how; a lost member shows "its end not seen
  yet". When the page cannot reach the workstation, it says so with the age of the last answer
  and dims the tables. A stop reply says a stop is confirmed only by the robot's row.
- Host check: the page resolves the host as the server would bind it; "0", "0.0", "0x0" (all
  0.0.0.0) are refused like "0.0.0.0" and "::".
- Browser test (`test_sonic_fleet_dance_page_browser.py`, `web_browser` marker, Playwright of
  the `browser-tests` group; falls back to the installed Google Chrome). With the old
  render-time capture, its first test fails (it sent music robot 222 after 224 was chosen).
- RUNBOOK section 10: a status table; the fleet operator controls (local endpoint by curl, key
  console with `--local-port`) kept apart from section 9's single-robot commands; the music
  file name `<name>_x<speed>.wav`; the start and drift measures as the code computes them.
