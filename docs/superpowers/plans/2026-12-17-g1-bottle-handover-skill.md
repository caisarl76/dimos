# G1 bottle handover as DimOS skills: Implementation Plan (edition 2)

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Run the validated 222 bottle handover loop from a DimOS agent: skills raise, hand over N bottles and lower; a separate key console owns the SONIC link, stops without the LLM, and lowers the arm by itself 60 s after the last valid message of a dead DimOS program.

**Architecture:** The ported control core (from GR00T-WholeBodyControl `6a92e49` and VoLoAgent `d3abce5`) runs in the DimOS module `BottleHandover`. The key console drives a 50 Hz lockstep: each console tick asks for one frame, the module computes it, the console sends it to the SONIC deploy unchanged. The console alone binds port 5556, keeps the freeze latch, scores trials and runs the recovery.

**Tech Stack:** Python 3.12, numpy, pyzmq, msgpack, PIL, openai client, DimOS `Module`/`@skill`/`McpServer`/`Agent`, pytest, ruff, mypy; MuJoCo and deploy `e182107` for the simulation.

**Spec:** `docs/superpowers/specs/2026-12-17-g1-bottle-handover-skill-design.md` (revision 23, section "Relay messages" is the relay). Read the whole design before any task; each task names the sections it implements.

## Global Constraints

- Sources: native `6a92e49`, runner `d3abce5`, deploy `e182107`. Read native files with `git -C /home/jihun/work/GR00T-WholeBodyControl show 6a92e49:<path>`, runner files with `git -C /home/jihun/work/VoLoAgent/.worktrees/g1-harness show d3abce5:<path>`. Never edit those repositories or another session's worktree.
- Ported code keeps its behaviour and numbers. Allowed changes: imports, type annotations, moving inline imports to the top, formatting for ruff, and small boundary changes that a test proves equal. Each ported file has `# Ported from <repo> <path> at <commit> (Apache-2.0).` under the license header.
- Values that must not change: slew 0.05 per tick, token bound 1.25, chunk blend 0.3 s, anchor 1.0 s, replan 0.4 s, hold-rest 75 ticks, blends 50 ticks, hand-back blend 100 ticks, stance hold 100 ticks, 30 s cap, the limits of `EpisodeGuards`, `TakeDetector` and `HandoverDetector`, feedback max age 0.5 s, camera max age 0.5 s, VLM deadline and decision expiry 10 s, policy timeout 10 s, prompt `pick drink bottle from the table and handover`, checkpoint `/mnt/data/jihun/g1_models/wbt_groot_handover261015_he_full/pretrained_model`.
- Ready pose `ready_pose_261026_candA.npz` SHA-256 `f5312f385ecbe4ec4679f40d08c9f6d631c691cba89fe398dece542b4ea640ee` (66,220 bytes) and `ready_pose_261020_ep76.npz` (65,332 bytes, tests only); both under the 75 KB repo limit, no LFS.
- No code path sends `stop=true`. Only the console's engage sends `start=true`. The deploy port is bound on `tcp://127.0.0.1:5556`.
- Do not change `SonicMotionPlayer`, `SonicExecutionModule`, `SonicServiceModule`, `sonic_policy_client.py`, `sonic_feedback.py`, `sonic_reference.py`.
- New code: `dimos/robot/unitree/g1/handover/` (tests beside it, `test_*.py`). Code in this folder except `module.py` and `prompts.py` imports nothing from DimOS but `dimos.robot.unitree.g1.sonic_reference`.
- Environment (/home is nearly full): `mkdir -p /mnt/data/jihun/venvs/dimos-rorqual && ln -s /mnt/data/jihun/venvs/dimos-rorqual .venv && UV_CACHE_DIR=/mnt/data/jihun/uv-cache bash scripts/install.sh --mode dev --project-dir .`; then `uv run --no-sync pytest <path> -q`, `uv run --no-sync ruff check <path>`, `uv run --no-sync mypy <path>`.
- Every task ends with its tests, ruff and mypy passing on the files it touched. No per-task review (user). One Codex review (`codex:review`, model `gpt-6.3-astra`) of the whole branch before the merge (user).
- Commits only when the user asks; no AI co-author line in commit messages.
- Robot rules: the user starts SONIC; SONIC ends only with `O`; the robot is supported; DDS only inside `unshare -rn`; the servers on 5571 and 8301 are not touched until the user says the event no longer needs them.

## Review Focus

- **Console started while another program holds 5556** (the dance player): the console exits with code 2 and "port 5556 is in use", sends nothing. Test: Task 10.
- **The agent calls `prepare_bottle_handover` twice in a row**: one take-over and one raise; the second call says it is running and rebinds the stream. Test: Task 12.
- **Camera server not running at `prepare`**: refused with "no camera frame from 127.0.0.1:5555"; nothing moves. Test: Task 11.
- **VLM reply with prose or a code fence around the JSON**: parsed as the original; a reply with no JSON object is "unknown" and resets the streak. Test: Task 5.
- **A trial scored before its files exist**: the score waits up to 10 s, then is written as "no record"; SPACE still works meanwhile. Test: Task 10.

## Acceptance table (design "Checks" to tests)

| Design check | Where |
|---|---|
| 1 ported tests | Task 1 (27 + motion, episode, records), Task 11 (12 harness tests and the integration-test behaviours, mapped) |
| 2 side by side | Task 2 |
| 3 recordings | Task 2 Step 6, Task 4 Step 3 |
| 4 request fixtures | Task 5 (VLM), Task 11 (policy) |
| 5 new behaviour | Tasks 3, 6, 8, 9, 10, 11, 12 |
| 6 full loop | Task 13 |
| 7 MuJoCo | Tasks 14, 15 |
| 8 no-motion checks on 222 | Task 16 |
| 9 robot | Task 17 |

---

### Task 1: Port the control core and its tests

Design: "Sources", "States" (kept exactly).

**Files:**
- Create: `dimos/robot/unitree/g1/handover/__init__.py` (empty), `loop_motion.py`, `loop_episode.py`, `loop_records.py`, `lerobot_sonic_policy.py`, `loop_control.py`
- Create: `dimos/robot/unitree/g1/handover/data/ready_pose_261026_candA.{npz,json}`, `ready_pose_261020_ep76.{npz,json}` (from native `gear_sonic/data/handover/`)
- Test: `test_loop_motion.py`, `test_loop_episode.py`, `test_loop_records.py`, `test_loop_control.py`, `_loop_test_support.py` (shared helpers)

**Interfaces:**
- Produces:
  - `loop_motion`: `READY_POSE_PATH`, `TOKEN_ABS_MAX`, `ReadyPose`, `load_ready_pose(path=READY_POSE_PATH)`, `PoseCommander(max_token_step)` as in the source.
  - `loop_episode`: `EpisodeGuards`, `HandoverDetector`, `TakeDetector`, `take_torque`, `take_reference` and constants as in the source.
  - `lerobot_sonic_policy`: `lerobot_state`, `LeRobotSonicPolicyClient`, `TokenStream`, `RIGHT_SWAP`.
  - `loop_records`: `TrialRecorder`, `TrialWriter`, `next_trial`.
  - `loop_control`: `ControlError(code: str, message: str)` (body from native `harness_control.py`), `LoopController(...)`; hooks protocol `request_policy_chunk() -> int`, `switch_to_pose() -> None`, `switch_to_planner() -> None`.

- [ ] **Step 1: Make the environment** (Global Constraints). Expected: `uv run --no-sync python -c "import dimos"` exits 0.
- [ ] **Step 2: Copy the five source files and four asset files.** Change only what Global Constraints allows. `READY_POSE_PATH = Path(__file__).parent / "data/ready_pose_261026_candA.npz"`.
- [ ] **Step 3: Copy the tests.** `test_loop_motion.py`, `test_loop_episode.py`, `test_loop_records.py` with import changes. From `test_loop_control.py`, the 27 tests that use none of `make_hc`, `HarnessControl`, `request`, `decode_response`. Replace the imported helpers (`ReadyHooks`, `Hooks`, `SERVED`, `PROFILE`, `NAMES`, `RAISED`, `TARGET`, `state`) with a stub in `_loop_test_support.py` that implements the three hook methods and records calls. The test at native line 457 keeps its assertions before line 475 here; the part after goes to Task 11. List the 12 harness tests (native lines 275, 290, 310, 457 (rest), 507, 525, 539, 581, 617, 630, 692, 744) and the behaviours of `test_loop_integration.py` lines 205-238, 271-285, 323-376 in the module docstring under "Moved to test_session.py (Task 11)".
- [ ] **Step 4: Run.** `uv run --no-sync pytest dimos/robot/unitree/g1/handover -q`. Expected: all pass. A failure is a port bug; fix the port, not the test. Then ruff and mypy on the folder.

### Task 2: Cursor, snapshot and side-by-side parity

Design: "Relay messages" (snapshot after the frame), "Checks" 2 and 3.

**Files:**
- Modify: `loop_motion.py` (add `PoseCommander.cursor`), `loop_control.py` (add `LoopController.snapshot`)
- Create: `parity_scenarios.py` (numpy only), `docs/artifacts/g1_bottle_handover/parity/demo_make_golden.py` (runs the original; outside pytest's test roots)
- Create: `dimos/robot/unitree/g1/handover/test_data/golden_<scenario>.npz`
- Test: `test_parity.py`, additions in `test_loop_motion.py`, `test_loop_control.py`

**Interfaces:**
- Produces:
  - `PoseCommander.rebase(token, hands) -> None`: sets `last_token`/`last_hands` (the slew start) to the given packet and keeps the queue; test `test_rebase_keeps_queue_and_limits_first_step`.
  - `PoseCommander.cursor() -> tuple[str, int, int] | None`: (label, index, ticks) of the head segment after the last `tick`; `None` with an empty queue; ticks 0 for `follow`.
  - `LoopController.snapshot() -> dict` with keys `phase, stage, frozen_stage, cursor, planner, stance_hands, trial_no` (lists of floats, or `None`).
  - `parity_scenarios.SCENARIOS: dict[str, Scenario]`; `run_scenario(make_controller, scenario) -> dict[str, list]` with per-tick `token`, `hands` (float32 lists), `label`, `stage`, `phase`, `trial_end_reason`, `freeze_reason` (`LoopController.reason`), `guard` (the verdict `EpisodeGuards.check` returned that tick, or `None`).

- [ ] **Step 1: Failing tests:** `test_cursor_tracks_head_segment` (after `blend_to(..., 50, "to raise start")` and 10 ticks: `("to raise start", 10, 50)`; empty queue: `None`); `test_snapshot_after_take_over_and_raise` (60 ticks after `take_over`: stage `stance`, `planner` = the take-over token; 70 ticks into the raise: `cursor[0] == "raise"`).
- [ ] **Step 2: Implement, run.** Expected: PASS.
- [ ] **Step 3: Write the scenarios.** Full session (take-over, raise, 2 trials ended by `HandoverDetector`, take by torque, to_ready, end); one trial ended by each guard (cap, chunk age, state age, camera age, echo, speed, range); failed first chunk; malformed chunk; a freeze followed by `resume` in each of: stance before and after the switch, raise, ready, hold_rest, first_chunk, blend_in, episode, await_take, to_ready, lower, handback. Feedback is generated: `body_q` along the path, hands, `motor_torque` with load then unload, `token_state` echo, advancing index.
- [ ] **Step 4: Write `demo_make_golden.py`.** It runs `git -C /home/jihun/work/GR00T-WholeBodyControl archive 6a92e49 gear_sonic/utils gear_sonic/data/handover | tar -x -C <tmpdir>`, puts `<tmpdir>` first on `sys.path`, runs each scenario through the native `LoopController`, and writes `golden_<name>.npz` (compressed): per tick an 8-byte BLAKE2b digest of the float32 bytes of token and hands, integer codes for labels, stages, phases, reasons and guard verdicts (code tables in the file), and the full float32 values of every 50th tick. Long scenarios are split into parts of at most 500 ticks; every file must be under 75 KB (the script asserts it).
- [ ] **Step 5: Run it, then write `test_parity.py`.** `@pytest.mark.parametrize("name", SCENARIOS)` `test_port_matches_original`: equal digests and equal labels, stages, phases, reasons, guard verdicts on every tick. Expected: PASS.
- [ ] **Step 6: Recording check** `test_december_detector_does_not_fire_early` (skipped when `/mnt/data/jihun/g1_eval_sessions/g1_handover_loop_robot_20261208_pr21` is missing): for each of the 10 trials, feeding `state[:, 21:28].mean(1)` with `wall` into `HandoverDetector` does not fire before the last row, and the open time at the last row is within one 20 ms tick of `open_s` (1.0 s). The docstring says why exact firing cannot be checked (the recorder closes first).

### Task 3: Records: reservations, evidence, raw replay, manifest

Design: "Records".

**Files:**
- Modify: `loop_records.py`
- Create: `evidence.py`, `manifest.py`
- Test: `test_records_new.py`

**Interfaces:**
- Produces:
  - `loop_records.reserve_trial(session_dir: Path, evidence: EvidenceLog, wall: float) -> int`: writes one marker, the `trial_start` line of `trial_NNN_evidence.jsonl`, through a temporary file, fsync and `os.replace` (complete or absent; called from a worker thread); `EvidenceLog` buffers events of a trial that has no marker yet and writes them after it; `reserve_trial` itself picks NNN = one past the highest of trial files, evidence files, `trial` values in `results.jsonl`, and `TrialWriter` pending writes. The native `next_trial` stays unchanged and is not used for numbering.
  - `loop_records.RawRecorder(session_dir, trial)`, separate from `TrialRecorder`, open from the reservation to the end of `to_ready`: `feedback(t: float, raw: bytes)`, `policy(epoch: int, requested_at: float, captured_at: float, received_at: float | None, rows: ndarray | None, accepted: bool)`; `close()` writes `trial_NNN_raw.npz` (keys `feedback_t`, `feedback` + `feedback_offsets` as uint8 buffer, `policy_epoch`, `policy_requested_at`, `policy_captured_at`, `policy_received_at`, `policy_accepted`, `policy_rows` + `policy_offsets`).
  - `evidence.EvidenceLog(session_dir)` with `event(trial, kind, **fields)` and `frame(trial, frame_id, jpeg: bytes) -> str`: port of runner `loop.py` `EvidenceLog` (same file names and fields; frame names from the SHA-256 of the frame id).
  - `manifest.write_manifest(session_dir: Path, role: Literal["module", "console"], settings: dict) -> Path`: `manifest_<role>.json` with settings, the ready-pose hash, the source commits and this code's commit (`SOURCE_COMMIT` file at the install root if present, else `git rev-parse HEAD`).
- [ ] **Step 1: Failing tests:** `test_reserve_counts_evidence_files_and_verdicts`; `test_marker_is_atomic` (a crash before the rename leaves only a temporary file, which numbering and the summary reader ignore; the number is free); `test_pretrial_evidence_written_after_marker`; `test_reserved_number_not_reused_after_crash` (reserve 3, no files, new process state: next reserve gives 4); `test_controller_trial_accepts_reserved_number` (the native duplicate check in `LoopController.trial` passes for a reserved but unwritten number); `test_raw_file_round_trip`; `test_raw_recorder_covers_await_take`; `test_manifest_reads_source_commit_without_git`; `test_evidence_file_names_match_runner`; `test_summary_reader_reads_trial` (run `/home/jihun/aix-1223/222-bottle/summarize_session.py` on a session with one complete trial and one that has only its reservation and `trial_start` plus a "no record" verdict: exit 0, both rows present; skipped when the file is missing).
- [ ] **Step 2: Implement, run.** Expected: PASS.

### Task 4: Telemetry gate and measured planner hold

Design: "States" (telemetry gate, hand-back), "Changed on purpose".

**Files:**
- Create: `telemetry.py`, `planner_hold.py`
- Modify: `docs/artifacts/g1_bottle_handover/parity/demo_make_golden.py` (writes `test_data/golden_planner_hold.json`)
- Test: `test_telemetry.py`, `test_planner_hold.py`

**Interfaces:**
- Produces:
  - `telemetry.FEEDBACK_MAX_AGE_S = 0.5`; `compatible(msg: dict) -> bool` (native `_compatible_feedback`, except a missing hand-valid flag is incompatible); `TelemetryGate.observe(msg: dict, received_at: float) -> Literal["new", "duplicate", "restart", "incompatible"]`, `fresh(now) -> bool`, `latest`, `latest_at`, `index`.
  - `planner_hold.PlannerHold(upper_body: tuple[float, ...], left_hand: tuple[float, ...], right_hand: tuple[float, ...], yaw: float, measured: tuple[float, ...], feedback_index: int)` (`measured` = the 17 measured joints before clipping, carried through relay, console and packet log); `measured_hold(feedback: dict) -> PlannerHold` (native `StandingReset` first command with measured hands: float32 inward rounding of the bounds, `LEFT_ARM_BOUNDS`, `RIGHT_ARM_BOUNDS`, `WAIST_BOUNDS` at `6a92e49`; raises `ValueError`); `encode_planner_hold(hold, feedback) -> bytes` (reference frame via `planner_command_in_reference_frame`, except that with `planner_reference_active` = 0 the neutral facing is used without checking the heading; bytes via `build_planner_message`); `planner_active(feedback) -> bool`.
- [ ] **Step 1: Failing tests, telemetry:** `test_duplicate_does_not_refresh_age`, `test_rollback_is_restart`, `test_missing_hand_flag_incompatible`, `test_false_hand_flag_incompatible`, `test_no_planner_hold_capability_incompatible`, `test_fresh_until_half_second`.
- [ ] **Step 2: Golden fixtures.** The script builds 4 feedback dicts from rows of `telemetry-pr21-1208-r1.npz` (fields `body_q_measured_motor`, `left_hand_q`, `right_hand_q`, `base_quat`, `planner_reference_active`, `harness_planner_hold_enabled`, `index` cast to int) and adds the missing fields with fixed values listed in the JSON (`reference_heading_quat` two headings, hand-valid flags true, `left_hand_q_measured`/`right_hand_q_measured` = the hand columns). It stores the native bytes as hex.
- [ ] **Step 3: Failing tests, hold:** `test_hold_bytes_match_native` (4 cases), `test_hold_refuses_arm_out_of_bounds`, `test_hold_refuses_missing_heading`, `test_planner_inactive_gives_neutral_facing`; `test_planner_inactive_without_heading_still_encodes`.
- [ ] **Step 4: Implement, run.** Expected: PASS.

### Task 5: Camera snapshots and re-arm VLM checks

Design: "States" (camera, VLM request), "Review Focus" VLM line.

**Files:**
- Create: `camera.py`, `rearm.py`
- Modify: `demo_make_golden.py` (writes `test_data/vlm_request_golden.json` from the runner at `d3abce5`)
- Test: `test_camera.py`, `test_rearm.py`

**Interfaces:**
- Produces:
  - `camera.decode_camera_message(raw: bytes, key: str = "ego_view") -> tuple[float, ndarray] | None`: `msgpack.unpackb(raw, raw=False)` with no extra package; color as raw JPEG bytes (BGR to RGB) or base64 string (as decoded); other encodings of the key give `None`.
  - `camera.CameraSnapshots(max_age_s=0.5)`: `ingest(timestamp, rgb, now)`, `latest(now) -> Snapshot | None`; `Snapshot(frame_id: str, received_at: float, jpeg: bytes, rgb: ndarray)`; rules of native `observation_snapshot.py` lines 23-78: repeated timestamp keeps the first receive time; the first backwards timestamp is rejected, clears the cached frame, and a new generation starts with the next advancing one; JPEG by PIL quality 85.
  - `rearm.PROMPT`, `EMPTY_PROMPT`, `TAKEN_PROMPT` (verbatim), `RearmDecision`, `RearmMonitor(vlm_call, now_fn, camera_max_age_s=0.5, monitor_deadline_s=10.0, decision_expiry_s=10.0)` with `begin(step)` and `check(snapshot) -> RearmDecision`; `make_vlm_call(base_url, model, api_key="local", timeout_s=10.0) -> Callable[[str, list], str]` (OpenAI client, `max_retries=0`, system `""`, `temperature=0.0`; the configured model must be a non-reasoning model); `image_url(snapshot) -> str` (decode the q85 JPEG, encode RGB at quality 90, base64 data URL).
- [ ] **Step 1: Failing tests, camera:** `test_raw_jpeg_flipped_to_rgb`, `test_base64_jpeg_not_flipped`, `test_repeated_timestamp_keeps_first_receive_time`, `test_backwards_timestamp_rejected_then_new_generation`, `test_old_frame_not_returned`.
- [ ] **Step 2: Failing tests, re-arm** (fake `vlm_call`): `test_two_distinct_yes_complete`, `test_repeated_frame_keeps_streak`, `test_empty_step_second_prompt_only_after_yes`, `test_malformed_reply_unknown_and_resets`, `test_reply_in_code_fence_parses` (Review Focus), `test_timeout_is_failure`, `test_expired_decision_is_failure`, `test_taken_yes_only_when_false`; `test_request_body_matches_runner` against `vlm_request_golden.json` (stub HTTP transport records the body).
- [ ] **Step 3: Recording check** `test_saved_replies_give_saved_decisions`: for the December session's `trial_*_evidence.jsonl` rearm decisions, feeding the saved raw replies through `RearmMonitor` gives the saved outcomes (skipped when missing).
- [ ] **Step 4: Implement, run.** Expected: PASS.

### Task 6: Relay, deploy link and feedback receiver

Design: "Relay messages", "Engage" (start flag), "Anti-goals".

**Files:**
- Create: `relay.py`, `deploy_link.py`
- Test: `test_relay.py`, `test_deploy_link.py`

**Interfaces:**
- Produces:
  - `relay.runtime_dir() -> Path` (`$XDG_RUNTIME_DIR/dimos-g1-handover`, else `/tmp/dimos-g1-handover-<uid>`; mode 0700); `relay.frames_endpoint(dir)`, `relay.status_endpoint(dir)` (`ipc://<dir>/frames`, `ipc://<dir>/status`); `relay.ConsoleLock(dir)` (flock on `<dir>/console.lock`; `acquire()` raises `ConsoleRunning`).
  - Dataclasses `relay.Snapshot`, `relay.Hello`, `relay.Control`, `relay.Frame`, `relay.Status` with exactly the fields of the design's "Relay messages" section (`Frame.freeze: str | None`, `Control.release: tuple[str, int | None] | None` (freeze id, cancel_seq), `Status.waiting: list[str]`, `Status.dropped_seq: int | None`, `Status.session_dir: str | None`, `Status.start_latch: bool`, every module message with `console_run: str` and `session: str`, `Control.keepalive: bool`, `Status.last_packet: PosePacket | HoldPacket | None` (tagged: `{"kind": "pose", token, hands}` or `{"kind": "hold", ...PlannerHold}`; both round-trip tested), `Status.freeze_id: str | None`, `Status.freeze_cause: Literal["human", "guard"] | None`, `Status.accepted: str | None`, `Status.executed_seq: int | None`, `Status.tick: int`).
  - `relay.pack(msg) -> bytes`, `relay.unpack(data) -> Hello | Control | Frame | Status` (msgpack; refuses unknown keys, wrong types, non-finite numbers).
  - `relay.ModuleEnd(dir)`: `frames` PUSH (`IMMEDIATE=1` before connect, `SNDHWM=4`, `send(..., NOBLOCK)`; `send(msg: Hello | Control | Frame) -> bool`), `status` SUB with `CONFLATE`; `recv_status() -> Status | None`.
  - `relay.ConsoleEnd(dir)`: binds both; `recv() -> list[Hello | Control | Frame]` (all waiting, in order), `publish(status)`.
  - `deploy_link.DeployLink(endpoint="tcp://127.0.0.1:5556")`: `open()` raises `PortInUse`; `send_pose(token, hands)` (`encode_token_reference`, frame index +1), `send_mode(planner: bool)` (`encode_command(start=False, stop=False, planner=...)`), `send_engage()` (`encode_command(start=True, stop=False, planner=True)`), `send_planner(packet: bytes)`, `close()`. No method can send `stop=true`.
  - `deploy_link.FeedbackReceiver(endpoint="tcp://127.0.0.1:5557")`: SUB on `g1_debug`; `poll() -> list[tuple[dict, bytes, float]]` (message, raw bytes, monotonic receive time), all new messages in order.
- [ ] **Step 0: Golden bytes.** Extend `demo_make_golden.py` to write `test_data/golden_link.json`: native `pack_pose_message` for one token and hands, and native `build_command_message` for engage and both mode-only commands (hex).
- [ ] **Step 1: Failing tests:** `test_frame_round_trip`, `test_unpack_refuses_nan_and_unknown_key`, `test_second_console_lock_refused`, `test_runtime_dir_mode_0700`, `test_push_does_not_block_without_console` (with `IMMEDIATE=1` and no console, `send` returns False within 5 ms and nothing is delivered to a console that binds later), `test_link_refuses_used_port`, `test_link_bytes_equal_native` (native-generated hex from the golden script for one pose, the mode-only commands and engage), `test_link_has_no_stop_path` (all bytes sent in a run of every method: the command `stop` byte is 0), `test_feedback_receiver_returns_all_in_order`.
- [ ] **Step 2: Implement, run.** Expected: PASS.

### Task 7: Fakes for tests without a robot

Design: "Checks" 6.

**Files:**
- Create: `testing.py`
- Test: `test_fakes.py`

**Interfaces:**
- Produces:
  - `testing.FakeDeploy(reference_port, feedback_port)`: thread; publishes no `g1_debug` before an engage, only a config message; models mode-only switches, the previous source in control until a usable packet (POSE: a packet buffered before the command counts only if strictly younger than 100 ms; any valid v4 packet received while the handoff is pending completes it; PLANNER: the planner initializes, which does not need a hold packet; a buffered POSE packet counts only if strictly younger than 100 ms; while the planner initializes, `reference_heading_quat` is empty), separate command and pose subscribers, the POSE handoff 5 s limit and the PLANNER start 5 s limit (`stopped=True`, `stop_reason` = `"pose_handoff_timeout"` or `"planner_init_timeout"`), clears arm and hand targets on PLANNER entry, `planner_reference_active` 0 after a confirmed POSE handoff and 1 in PLANNER, `token_state` = planner token in PLANNER and the received token in POSE, `left_hand_q_target`/`right_hand_q_target` this tick and `last_*_hand_action` one tick older, `*_hand_feedback_valid`, `harness_planner_hold_enabled`, `body_q_measured_motor` following the commanded path, `motor_torque`, every field that native `lerobot_sonic_policy.lerobot_state`, `harness_control._compatible_feedback` and `planner_heading_frame` read (listed in the docstring from those files at `6a92e49`, with measured hand fields and `reference_heading_quat`), `restart()` (index back to 0, back to "no state before engage"), `drop_next_command()`, `drop_next_planner(n)`, `push_arm(rad, seconds)` (measured arm joints offset for a while, then back to the target), `delay_processing(seconds)`; the newest planner message stays usable for 1 s from its processing time, as in `zmq_manager.hpp`. `received: list[tuple[float, str, dict]]`.
  - `testing.FakePolicyServer(port, rows: Callable[[int], ndarray], model: str)` (msgpack `info` and `chunk`), `testing.FakeCamera(port, key="ego_view", fps=30)` (composed-camera msgpack with raw JPEG bytes and advancing timestamps; `pause()`), `testing.FakeVlm(port, answer: Callable[[list], str])` (`/v1/chat/completions`).
- [ ] **Step 1: Failing tests:** one per listed behaviour of `FakeDeploy`, including `test_echo_of_planner_token_before_switch` and `test_dropped_mode_command_keeps_planner`.
- [ ] **Step 2: Implement, run.** Expected: PASS. Ports from `socket.bind(("127.0.0.1", 0))`.

### Task 8: Console core: lockstep, freezes, sessions, engage, switches

Design: "Relay messages", "Engage", "States" (mode switches), "Stop".

**Files:**
- Create: `console_core.py` (pure logic, no sockets)
- Test: `test_console_core.py`

**Interfaces:**
- Consumes: `relay` dataclasses, `TelemetryGate`, `planner_hold`, `loop_motion.ReadyPose`.
- Produces: `ConsoleCore(*, console_id: str, ready: ReadyPose, switch_confirm_s=2.0)`; `tick(now: float, keys: str, feedback: list[tuple[dict, bytes, float]], messages: list[Hello | Control | Frame]) -> list[Action]` where `Action` is one of `("pose", token, hands)`, `("mode", planner: bool)`, `("engage",)`, `("planner", packet: bytes, hold: PlannerHold)`; `status() -> Status` (with the next `tick`); `events() -> list[str]` (terminal lines); `executed: list[Frame]` (the last 50 executed frames). Keys handled here: SPACE (freeze), `e` (engage), `a` (accept the newest waiting module session).
- [ ] **Step 1: Failing tests, lockstep and order:** `test_one_frame_per_tick_in_order_unchanged`; `test_no_frame_repeats_last_executed`; `test_status_carries_executed_seq_and_last_packet`; `test_frames_of_unaccepted_session_ignored`; `test_hello_listed_as_waiting`; `test_new_console_starts_with_start_latch_and_accepts_under_it`; `test_new_run_accepted_only_in_planner`; `test_same_run_accepted_in_pose_with_deploy_packet`; `test_acceptance_keeps_freeze`; `test_messages_of_other_console_run_dropped`; `test_status_published_right_after_send`; `test_start_latch_cleared_by_accepting_new_run`; `test_same_run_after_restart_is_human_freeze`; `test_console_state_file_read_on_start`; `test_keepalive_keeps_frozen_module_alive`.
- [ ] **Step 2: Failing tests, freezes:** `test_space_before_frames_in_same_tick`; `test_freeze_holds_waiting_frame_unsent`; `test_control_read_while_frozen`; `test_release_needs_newest_freeze_id`; `test_release_cancel_seq_before_frame_arrives` (release and frame in one batch, and release first then frame later: the frame is never sent, `dropped_seq` reported); `test_release_cancel_seq_drops_waiting_frame`; `test_agent_stop_request_is_human`; `test_module_freeze_is_guard`; `test_after_release_pending_frame_sent_first`; `test_no_switch_executed_while_frozen_but_issued_switch_kept_alive`.
- [ ] **Step 3: Failing tests, engage and switches:** one per row of the design's engage table; `test_only_engage_has_start`; `test_engage_refused_while_deploy_publishes_state_and_after_restart`; `test_engage_after_seen_control_needs_typed_restarted` (feedback receiver closed while the fake deploy is in POSE: `e` alone sends nothing); `test_engage_retires_pending_switch_first` (deploy restarted while a POSE switch is pending: after `e` + `restarted` no POSE command is sent again, and the engage command reaches the fake deploy as `start=true, planner=true`); `test_restart_freeze_cleared_with_first_rebased_frame`; `test_restart_in_planner_with_idle_controller_releases_without_frame` (idle module, and a take-over aborted before its switch); `test_no_snapshot_after_restart_holds_only`; `test_refused_handback_reported_dropped`; `test_pose_confirmed_only_after_command_with_active_0_and_echo`; `test_lost_pose_command_with_unchanged_echo_not_confirmed`; `test_planner_confirmed_after_command_with_active_1`; `test_planner_request_without_hold_refused_stays_pose`; `test_hold_sent_before_planner_command`; `test_planner_retry_needs_agreement` (first PLANNER command dropped, the arm pushed before the retry: no command until agreement is back, holds go on); `test_hold_history_agreement` (history of 5 s from hand-back, recovery and restart holds; command only when current joints agree with every encoded target; no new hold while they disagree, the newest one repeated; restart during a trial then hand-back 6 s later: old holds left the history; hand-back asked 2 s after the last restart hold that disagrees: that hold is not sent again, the pose packet goes on, and the hand-back starts when it has left the history, without a fault); `test_switch_frame_acknowledged_after_command`; `test_unconfirmed_2s_fault_keeps_sending`; `test_mode_command_repeated_each_tick_until_confirmed` (with `FakeDeploy.drop_next_command()`: the switch still happens, a repeated same-mode command changes nothing); `test_restart_index_drops_session_and_engage`.
- [ ] **Step 4: Implement, run.** Expected: PASS.

### Task 9: Recovery

Design: "Recovery when the module dies".

**Files:**
- Create: `recovery.py`
- Modify: `console_core.py` (module loss, countdown, recovery commander, keys `l`, `+`, `h`)
- Test: `test_recovery.py`, additions in `test_console_core.py`

**Interfaces:**
- Produces:
  - `recovery.slow_rows(rows: ndarray, k: int) -> ndarray`: `len(rows) * k` rows; row i held as the start of k linear steps to row i+1; the last row held k ticks.
  - `recovery.plan(snapshot: Snapshot, last_token, last_hands, mode: str, switch_confirmed: bool, ready: ReadyPose, slow: int) -> list[Step]`; `Step` one of `("blend", token, hands, ticks, label)`, `("play", tokens, hands, label)`, `("handback",)`, `("confirm_pose",)`, `("hold",)`; rows per the design's recovery table.
  - `ConsoleCore` settings `slow=3` (changed by the user on 2026-12-21: `slow=4`), `countdown_s=60.0`, `lost_after_s=1.0`; the deadline is `last_message_received_at + countdown_s` (the last valid message of the accepted session); loss also when in POSE, unfrozen, not in recovery, no new frame for 1 s while keepalives come.
- [ ] **Step 1: Failing tests, plan:** one per row of the recovery table; `test_cut_blend_same_line_when_not_clipped`; `test_slow_rows_counts` (83 rows, k=3: 249).
- [ ] **Step 2: Failing tests, console:** `test_loss_announced_after_1s`; `test_motion_starts_60s_after_last_message` (not 61 s); `test_keepalives_without_frames_in_pose_is_lost`; `test_held_back_frame_is_not_a_stall` (pending switch, hand-back wait, freeze); `test_late_messages_of_retired_session_ignored` (keepalive and release after loss); `test_first_recovery_packet_within_slew`; `test_keys_lower_now_more_hold`; `test_human_freeze_blocks_auto_lowering` (no motion at 120 s; `l` starts it); `test_guard_freeze_does_not_block`; `test_space_during_recovery_then_l_continues`; `test_space_between_recovery_hold_and_planner_command_l_remeasures` (new hold with a newer feedback index; PLANNER command only when the current measured joints agree with every hold of this hand-back within 0.05 rad); `test_telemetry_fail_holds`; `test_handback_confirmed_then_hold_kept`; `test_duplicate_seq_and_applied_release_ignored`; `test_pending_pose_switch_completed_then_handback`; `test_pending_planner_switch_confirmed`.
- [ ] **Step 3: Implement, run.** Expected: PASS.

### Task 10: Console process: terminal, scoring, send log, timing

Design: "Records" (scoring), "Failures" (quit), "Stop" (timing).

**Files:**
- Create: `console.py`
- Test: `test_console_io.py`

**Interfaces:**
- Consumes: `ConsoleCore`, `DeployLink`, `FeedbackReceiver`, `relay.ConsoleEnd`, `ConsoleLock`, `write_manifest`, `loop_records.reserve_trial` file rules.
- Produces: `python -m dimos.robot.unitree.g1.handover.console --session-dir DIR [--slow 3] (changed by the user on 2026-12-21: default 4) [--countdown 60] [--deploy tcp://127.0.0.1:5556] [--feedback tcp://127.0.0.1:5557] [--runtime-dir DIR] [--listen-only]`. `--listen-only`: no bind of 5556, no packet sent, feedback and frames only logged. Keys: SPACE, `e`, `a`, `l`, `+`, `h`, `s`, `1`-`8`, `q` (quit rule of the design; otherwise asks for `yes` + Enter). A reader thread puts keys in a queue; the 50 Hz loop reads it first; disk writes (verdicts, send log) on a separate thread. Send logs, flushed every 0.2 s by the writer thread: `console_send.bin` (one fixed-size record per packet: console run id, tick, monotonic time, seq, packet kind, driving/frozen/recovery/restart state, mode, token 64 x float32, hands 14 x float32, planner upper-body 17 x float32 and planner hands 14 x float32 for hold packets (zeros otherwise), the hold's `measured` 17 x float32 and `feedback_index` (also for holds the console builds itself during a restart or recovery); appended across restarts) and `console_events.jsonl` (keys, switches, freezes, recovery state).
- [ ] **Step 1: Failing tests:** `test_used_5556_exits_2` (Review Focus); `test_engage_then_nothing_without_module` (with `FakeDeploy`: one engage, no other packet); `test_score_oldest_reserved_trial`; `test_score_waits_then_no_record` (Review Focus; SPACE works during the wait); `test_no_record_only_failure`; `test_quit_refused_in_pose`; `test_quit_refused_with_yes_during_pending_switch` (both directions); `test_quit_in_confirmed_planner`; `test_listen_only_sends_nothing`; `test_space_pty_to_wire_latency` (during active motion with one frame in flight and a verdict writer blocked 1 s: pty key to the first held packet at `FakeDeploy`; record the distribution in the test output; assert p99 under 40 ms).
- [ ] **Step 2: Restart loop.** `dimos/robot/unitree/g1/handover/console_loop.sh` (bash): runs the console with the given arguments; after a non-zero exit waits 0.2 s and starts it again, at most 3 times in a row (a run longer than 60 s resets the count); exit code 0 ends it. The console alone holds the lock descriptor (the loop script does not take the lock). Test with a real TCP PUB on a free port and an existing lock file. Test `test_restart_loop_finishes_pending_switch`: with `FakeDeploy`, kill the console (SIGKILL) right after a POSE command and right after a PLANNER command: the restarted console, from feedback alone, sends the deploy's echoed pose packet and the measured hold within 1.5 s of the kill and for 5.5 s; the fake deploy completes the switch and does not stop; the external token it holds does not change (planner-generated tokens may change by themselves and are not compared); also a kill 3 s after the command; `a` and quit refused during the 5.5 s; `test_restart_without_pending_switch_moves_nothing` (in PLANNER and in POSE); `test_restart_loop_stops_after_three` and `test_normal_quit_not_restarted`.
- [ ] **Step 3: Implement, run.** Expected: PASS.

### Task 11: Policy worker and the handover session

Design: "Operator and agent interface", "States", "Records" (trial numbers).

**Files:**
- Create: `policy_worker.py`, `session.py`
- Test: `test_policy_worker.py`, `test_session.py`

**Interfaces:**
- Consumes: Tasks 1-6.
- Produces:
  - `policy_worker.PolicyWorker(client: LeRobotSonicPolicyClient, prompt: str, right_order)`: one thread, one request in flight; `request(epoch: int) -> None` (a newer epoch replaces a request not yet started); the worker builds the observation when it starts the request, from the newest camera snapshot and feedback through an `observe() -> dict` callable given at construction, as native `run_vla_inference.py` lines 360-377 and 1092-1097; `results() -> list[tuple[int, float, ndarray | None]]` (epoch, captured_at, `[T,78]` rows); `prewarm(observation, deadline_s=10.0) -> bool` (native `validate_native_action`: finite `[1,40,64]`, `[1,40,7]`, `[1,40,7]`, token within 1.25); rows built as native `run_vla_inference.py` lines 1353-1377.
  - `session.HandoverSession` is built only after acceptance (the module's control loop sends `Hello` before that): `HandoverSession(controller, monitor, policy: PolicyWorker, camera: CameraSnapshots, gate: TelemetryGate, session_dir: Path (from the status at acceptance), checkpoint: str, run_id: str, evidence: EvidenceLog)`; `tick(now, status: Status | None) -> Hello | Frame | None` (`Hello` every 0.2 s while not accepted; runs on a 20 ms timer; a frame only when `status.executed_seq` or `status.dropped_seq` equals the last sent seq; a message whose send fails is kept and sent again next loop, in order; after acceptance by a new console run, every outstanding frame is discarded (a cancelled one retired), the commander is rebased on the deploy's echoed packet, and a new frame with a new seq is computed; never blocks: VLM checks, prewarm, reservation and evidence writes are submitted to worker threads and their results read on later ticks); `control() -> list[Control]` (stop, release, trial_started, sent at once; a keepalive every 0.2 s); the next frame is sent after `executed_seq` or `dropped_seq` equals the last seq; `abort_take_over()` when `resume` comes and the console has not issued the POSE switch; on a console restart the commander and its queue are kept; skill methods `prepare(now)`, `start(count, ready_id, now)`, `confirm(trial_id: str, now)`, `request_stop(now)`, `resume(freeze_id, now)`, `finish(ready_id, now)` returning reply `str`; `status(now) -> dict`; `events() -> list[str]`. Ids as in the design (`<run>-r<n>` for READY). Trial numbers from `reserve_trial`.
- [ ] **Step 1: Failing tests, worker:** `test_one_in_flight_newer_replaces`, `test_observation_built_when_request_starts` (a 2 s inference in flight: the next request's observation is taken after it, not when queued), `test_rows_from_action_dict`, `test_prewarm_rejects_bad_shape_and_bound`, `test_policy_request_body_matches_native` (golden `test_data/golden_policy_request.json`, written by a new step of `demo_make_golden.py` from the native client on the same observation; image at camera size, quality 90).
- [ ] **Step 2: Failing tests, preconditions:** one per row of the interface table's "Allowed when"; `test_prepare_refused_without_camera` (Review Focus); `test_prepare_refused_served_model_differs`; `test_prepare_refused_without_accepted_session`.
- [ ] **Step 3: Failing tests, order:** `test_full_session` (prepare → take_over held at stance until status POSE → raise → READY event with `ready_id` → start(2, ready_id) → bottle only → trial 0 reserved → await_take → torque take → to_ready → empty skipped → trial 1 → count done → new READY id → finish → lower → handback → PLANNER); `test_rearm_skip_rules`; `test_vlm_in_await_take_only_for_skip_rule`; `test_evidence_written_per_trial`.
- [ ] **Step 4: Failing tests, ids and freezes:** `test_old_ready_id_refused`; `test_ids_include_run_id`; `test_confirm_wrong_trial_or_early_refused`; `test_confirm_of_previous_run_refused` (same trial number, other run); `test_resume_old_freeze_id_refused`; `test_guard_freeze_resume_needs_cause_gone`; `test_freeze_ends_count`; `test_resume_after_trial_goes_ready_and_stays`; `test_resume_before_switch_aborts_take_over`; `test_console_restart_rebases_and_recomputes` (old console died before and after sending the outstanding frame, and with the deploy two steps behind: no deadlock, the first frame after `resume` within one slew step of the deploy's echo, a cancelled frame never sent); `test_completed_but_pose_resends_handback`; `test_refused_handback_freeze_then_resume_fresh_hold`; `test_stop_before_handback_command_resume_measures_fresh_hold` (SPACE while the hand-back frame waits: on resume it is cancelled, a new hold with a newer feedback index is sent before the PLANNER command; when the old hold was already sent, the PLANNER command comes only when the current measured joints agree with the old hold's measured joints within 0.05 rad (the fake arm pushed 0.1 rad during the stop and released: the command waits until it is back; never back in 10 s: fault, POSE held); the session is not retired during the wait); `test_stream_closed_only_after_confirmed_planner`; `test_failed_send_retried_in_order`; `test_timer_ticks_without_status`; `test_frames_continue_during_3s_vlm_and_10s_prewarm` (one frame per acknowledged tick throughout); `test_resume_before_switch_aborts_by_console_state` (native `_then` already cleared: still aborts, phase `IDLE`, `cancel_seq` set); `test_dropped_seq_unblocks_next_frame`; `test_console_restart_keeps_queued_path`; `test_trials_written_to_console_session_dir`.
- [ ] **Step 5: Mapped tests** from Task 1 Step 3 (the 12 harness tests and the integration behaviours), each named `test_mapped_<native name>`, or listed in the docstring as not applicable with the reason (lease, reclaim and native keyboard are replaced by the console).
- [ ] **Step 6: Implement, run.** Expected: PASS.

### Task 12: The DimOS module and skills

Design: "Parts", "Operator and agent interface" (movement lock).

**Files:**
- Create: `module.py`
- Test: `test_module.py`

**Interfaces:**
- Produces:
  - `BottleHandoverConfig(ModuleConfig)`: `policy_host = "192.168.0.62"`, `policy_port = 5571`, `checkpoint`, `prompt` (Global values), `vlm_base_url = "http://192.168.0.62:8301/v1"`, `vlm_model = "qwen3-vl-4b"`, `camera_endpoint = "tcp://127.0.0.1:5555"`, `feedback_endpoint = "tcp://127.0.0.1:5557"`, `runtime_dir: Path | None = None` (no session folder: it comes from the console status).
  - `BottleHandover(Module)`: `config: BottleHandoverConfig`; `dedicated_worker = True`. One control thread owns the session and the controller; it runs on a 20 ms timer and reads the newest status each loop. One sender thread owns the PUSH socket and sends from a queue in order (retrying failed sends); the control thread and the skill threads only put messages on that queue. Skill calls put a command in a queue and wait for the control thread's reply (at most 1 s). `stop_bottle_handover` puts `Control.stop_request` on the sender queue directly, so a busy control thread cannot delay it. Tool updates are published from a separate thread, never from the control tick.
  - Skills: `prepare_bottle_handover() -> str` with `@skill(uses=[CAP_MOVEMENT], lifecycle="background")` (stream opened on the skill thread; closed after a confirmed hand-back, a failure before the raise, or `stop()`; repeat and refusal as `SonicMotionPlayer.play_motion` lines 783-818: a refused call that holds a capability gives back its own token only); `start_bottle_handover(count: int, ready_id: str)`, `confirm_bottle_taken(trial_id: str)` (`<run>-t<n>`, from the tool update; files and scores keep plain numbers), `stop_bottle_handover()`, `resume_bottle_handover(freeze_id: str)`, `finish_bottle_handover(ready_id: str)`, `bottle_handover_status(probe: bool = False)` (JSON; `probe=True` asks the policy server's `info` and one VLM question on the newest camera frame, no motion) with plain `@skill`.
  - `stop()`: closes the open trial (files if time allows), stops sending frames, closes the stream.
- [ ] **Step 1: Failing tests** (fakes from Task 7, console core in a thread): `test_repeated_prepare_one_raise` (Review Focus); `test_refused_prepare_releases_only_its_token` (as `test_sonic_motion_player.py` lines 3539-3565); `test_stream_closed_after_handback`; `test_events_reach_tool_stream`; `test_stop_skill_while_control_busy` (control thread blocked 0.5 s: the console receives `Control.stop_request` within 0.1 s, from the skill thread); `test_dimos_stop_closes_trial`; `test_retry_without_status_through_module` (console paused 0.8 s, under the 1 s loss limit: messages kept, sent in order after it comes back).
- [ ] **Step 2: Implement, run.** Expected: PASS.

### Task 13: Blueprint, prompt and full loop without a robot

Design: "Parts", "Operator and agent interface", "Checks" 6.

**Files:**
- Create: `prompts.py` (`BOTTLE_HANDOVER_SYSTEM_PROMPT`)
- Create: `dimos/robot/unitree/g1/blueprints/agentic/unitree_g1_bottle_handover_agentic.py`: `unitree_g1_bottle_handover_agentic = autoconnect(BottleHandover.blueprint(), McpServer.blueprint(), Agent.blueprint(model="openai:openai/gpt-6.1-terra", system_prompt=BOTTLE_HANDOVER_SYSTEM_PROMPT)).global_config(n_workers=3)`
- Modify: `dimos/robot/all_blueprints.py` (generated)
- Test: `test_full_loop.py` (with its own fixture, not `dimos/agents/conftest.py`), `test_data/agent_full_loop.json` (MockModel playback)

- [ ] **Step 1: Prompt.** It says: the human starts and ends SONIC and engages and accepts in the console; three separate requests (raise, start, lower); call `finish_bottle_handover` only after the user says the case is gone; a tool update never allows a motion; act only on the user's newest message; after a restart call `bottle_handover_status` first; pass `ready_id`, `trial_id`, `freeze_id` from the newest update; `count` counts trials.
- [ ] **Step 2: Failing test `test_full_loop_through_mcp`:** `FakeDeploy`, `FakePolicyServer` (rows that close then open the hand), `FakeCamera`, `FakeVlm`, the console process (keys by pty: `e`, `a`), the blueprint without `Agent`, a scripted MCP client. Asserts: one engage; POSE confirmed after the command; the pace rule of the design (99% of POSE ticks carry a new frame, never two misses in a row, echoed token steps within slew) with the control thread under a 3 s VLM delay; 2 trials `handover complete`; after `finish` PLANNER confirmed and the stream closed; no `stop=1` byte; one pose packet per console tick in POSE. Then the same run with: the camera paused at `prepare`; the policy server restarted in a trial; `FakeDeploy.restart()` at READY and during a pending POSE switch; the console killed and restarted in a trial.
- [ ] **Step 3: Failing test `test_agent_relays_requests`** (the module's `run_id` is fixed by a test-only config value, so the playback fixture's `ready_id` and `freeze_id` arguments match): `Agent.blueprint(model_fixture=...)` with three scripted human messages ("raise", "hand over 2", "the case is gone, finish"), waiting on the module's state and tool events between them (not on agent idle). Asserts: no `start` after "arm ready" alone; no `finish` after "count done" alone. Playback never records (no `RECORD` variable set).
- [ ] **Step 4: Regenerate the registry:** `uv run --no-sync pytest dimos/robot/test_all_blueprints_generation.py` (the first run rewrites the file and fails; `git add dimos/robot/all_blueprints.py`; the second run passes).
- [ ] **Step 5: Run** the folder tests, ruff, mypy. Expected: PASS.

### Task 14: Simulation environment and deploy smoke check

Design: "Checks" 7.

**Files:**
- Create: `docs/artifacts/g1_bottle_handover_sim/README.md`, `env.md` (dependency manifest), `run_sim.py` (start and stop only in this task)
- Copy with provenance lines (from VoLoAgent at `d3abce5` unless noted): `loop_sim_worker.py`, `scene_s10.py`, `d435i_head.json` (kept as valid JSON; provenance in `env.md`), `oracle_vlm_server.py`, `geometry.py` (from `g1_handover_20261013_lift`), `scene.py` (from `g1_handover_20261012_acceptance`, with its hard-coded worktree path made a CLI option); `grounded_startup.py` and `scene_fixture.py` are read from their external runtime folder, path pinned in `env.md`.

- [ ] **Step 1: Build the deploy.** `git -C /home/jihun/work/GR00T-WholeBodyControl worktree add /mnt/data/jihun/gr00t-e182107 e182107`; in `/mnt/data/jihun/gr00t-e182107`: `git lfs pull --include='gear_sonic_deploy/thirdparty/**,gear_sonic/data/robot_model/**'` (network; if objects are missing, ask the user); then in `gear_sonic_deploy`: `source scripts/setup_env.sh && just build`. Record the binary's sha256 in `env.md`. Model and reference files (decoder, encoder, planner ONNX, reference motions) from `/home/jihun/work/GR00T-WholeBodyControl` as the original simulation did; list their paths and hashes.
- [ ] **Step 2: Oracle.** Extend `oracle_vlm_server.py` with the `TAKEN_PROMPT` contract (`bottle_on_robot_hand` from the simulator state).
- [ ] **Step 3: Worker.** Start the worker with its startup request and wait for the acknowledgement, as `run_autonomous_loop.py` does. Add to `loop_sim_worker.py`: a request "remove the case" with an acknowledgement; at every physics step the arm joint positions, the 14 hand joint positions, pelvis height and contacts, written to a compressed file beside the 20 Hz state.
- [ ] **Step 4: Network namespace and bridges.** `run_sim.py` starts, inside `unshare -rn` with `ip link set lo up`: the simulator, the deploy (DDS domain 37, `lo`, ports 11555/11556/11557), the oracle on 8302, the console (`--deploy tcp://127.0.0.1:11556 --feedback tcp://127.0.0.1:11557 --runtime-dir <run>/relay`), the DimOS blueprint without `Agent` (config pointing at the same ports and runtime dir). The policy server on the host is reached through: host `socat UNIX-LISTEN:<run>/policy.sock,fork TCP:127.0.0.1:<policy port>`, inside `socat TCP-LISTEN:5571,bind=127.0.0.1,fork UNIX-CONNECT:<run>/policy.sock` (a file socket, not an abstract one). The policy server is started by the user, or with their OK, on a free GPU and port.
- [ ] **Step 4b: Feedback recorder.** `run_sim.py` also starts a small recorder (a separate process) that subscribes to the deploy feedback and writes every message with its receive time, flushed every 0.2 s.
- [ ] **Step 5: Smoke run:** engage, accept, prepare, raise, finish, `O`-equivalent stop of the simulator. Expected: POSE and PLANNER confirmed, no deploy stop.

### Task 15: Simulation runs and analysis

Design: "Checks" 7 pass rules.

**Files:**
- Modify: `run_sim.py` (scenarios), create `analyze.py`, `runs/<name>/result.json`

- [ ] **Step 1: Scenarios:** `normal` (3 trials; stop and resume in the raise, excluded from the pace count as the design says; the scripted person; `confirm_bottle_taken` scripted when the contact-free bottle gives no torque take); `kill-<state>` for each row of the recovery table, case removed; the same rows with the case in place; `console-kill` during a trial, then the restarted console, `a`, `resume`; console killed right after a POSE command and right after a PLANNER command; with no switch pending, a pose packet in PLANNER and a planner packet in POSE (the logged planner positions compared with the measured joints they were built from, and the logged feedback index matched to a message in the feedback recorder, and the arm joints in the simulator checked for motion separately); a PLANNER initialization delayed by several seconds with a console kill in it. Planner packets delayed 0.5 s, and all dropped (a filter process between console and deploy on the planner topic), through a hand-back and through a restart followed by a hand-back: arm motion under 0.1 rad, finger motion under 0.3 rad.
- [ ] **Step 2: `analyze.py`:** from the console packet log, the feedback recorder, the deploy log and the per-step simulator log, compute each pass rule of the design as true, false or inconclusive (missing evidence) with its value; sent-packet rules from `console_send.bin`, deploy-side rules from the feedback recorder between consecutive indices only; and the normal lowering's peak arm speed for the comparison.
- [ ] **Step 3: Run all and write `result.json`.** Expected: every rule true. If a slow-factor rule fails, run `--slow 4` and `--slow 5`, give the numbers to the user, and do not pick a value without them.
- [ ] **Step 4: README** with the results table, provenance and limits (oracle VLM, contact-free bottle).

### Task 16: PC2 install, runbook, checks on 222 without motion

Design: "Checks" 8.

**Files:**
- Create: `docs/platforms/humanoid/g1/bottle-handover.md` (English) and `bottle-handover.ko.md` (Korean)

- [ ] **Step 1: Runbook.** PC2 folder `~/jihun/dimos-handover` (new). Install: `PC2_DANCE_DIR=jihun/dimos-handover docker/g1-demo/pc2-dance.sh deploy pc2_222`, then on PC2 `.venv/bin/python -c 'import dimos.robot.unitree.g1.blueprints.agentic.unitree_g1_bottle_handover_agentic'` and a load of both ready-pose files. Order: deploy (T1 command of `/home/jihun/aix-1223/222-bottle/handover_panes.sh`), camera (T0 of that file), console in tmux through `console_loop.sh`, `e`, `dimos run unitree-g1-bottle-handover-agentic`, `a` (the session folder is the console's `--session-dir`), then the user talks to the agent (`dimos humancli` on PC2). LLM access on PC2: the provider settings in PC2's `.env` (base URL and key as in `genon-llm-access`; the key never in the runbook). Residual risk: late or lost planner packets at a hand-back (design, "Residual delivery risk"). Preflight: the case-removal rule, the `h` key, the robot supported. Stop: SPACE. End: the agent's finish, then `O`.
- [ ] **Step 2: Check (a), only with the user's OK and when the event setup is free:** console `--listen-only`; the module with camera, policy and VLM; `bottle_handover_status(probe=True)` shows camera age under 0.5 s, the policy server's `info` with served model = checkpoint, one VLM answer. No prewarm (it needs fresh state). Nothing sent.
- [ ] **Step 3: Check (b):** the user restarts the console in sending mode and engages;  telemetry fresh and compatible; key `a`; the module runs one prewarm and reports it; only hold frames are sent; the robot stands in the planner. The user ends with `O`.

### Task 17: Robot test (user-run)

Design: "Checks" 9.

- [ ] **Step 1:** Robot supported; the user starts SONIC, engages, accepts. Recovery once at READY with no case: kill the DimOS run; the console lowers at 60 s; hand-back confirmed.
- [ ] **Step 2:** In confirmed PLANNER, quit the console and start it with a new `--session-dir`; fresh module run, key `a`, prewarm passed. DimOS integration test: 5 bottle positions x 2 trials, scored in the console, each position and attempt noted. Pass: at least 8 of 10. Measure the SPACE key-to-packet time once.
- [ ] **Step 3:** Copy the session from PC2 to `/mnt/data/jihun/g1_eval_sessions/` with a README (versions from the manifests, results, delays by `summarize_session.py`), and report to the user.

### Final: whole-branch review

- [ ] Codex review of the whole branch (`codex:review`, `gpt-6.3-astra`), fix what it finds that the user accepts, then the user decides on commit, push and merge.
