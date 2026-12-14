# G1 Motion Player (dance) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A DimOS module with skills `play_motion` / `stop_motion` that plays the dance kit's whole-body motions on a G1 through the stock SONIC deploy and always ends in planner standing.

**Architecture:** Port the dance kit's player (`dance_player.py`) into three layers: a pure player core (resampling, cursor, pause, return blend), a pure session sequencer (hold -> play -> stop/return -> settle -> planner), and a thin module that owns the ZMQ link, a 50 Hz transmit thread, the music subprocess and the skills. The kit's hardware logs from robot 224 are the golden reference for the core.

**Tech Stack:** Python 3.12, numpy, pyzmq, msgpack (all already dependencies), DimOS `Module` / `@skill` / `@rpc`, pytest.

**Spec:** `docs/superpowers/specs/2026-12-10-g1-motion-player-design.md`

## Global Constraints

- Reference implementation: `/mnt/data/jihun/g1-dance-kit/dance_player.py` and `zmq_planner_sender.py` (commit `c99fd3f1aa` of `genonai/physical_ai_DimOS`, branch `AIX`). For the `p` and `i` commands the port must send the same joints and quat per tick (1e-5).
- Defaults copied from the kit: `RATE = 50.0`, `ramp_s = 0.3`, `return_s = 2.0`, `settle_s = 1.0`, `look = 60` (window of 61 frames), `speed = 1.0`. This design's own: `hold_s = 2.0`, feedback freshness `0.5 s`, tick-gap bound `40 ms`.
- Hands: fixed open-hand joints `R_OPEN = [0.0, 0.724, 0.0, 0.4, 0.0, 0.4, 0.0]`; left hand is `-R_OPEN`.
- Joint order on the wire: `MUJOCO_TO_ISAACLAB = [0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10, 16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28]` (the repo already has this table as `ISAAC_FROM_MOTOR` in `sonic_arm_reference.py`; reuse it).
- Only an operator starts or stops SONIC control. No skill sends `command(start=True, planner=True)` from the un-engaged state or `command(start=False, ...)`.
- Never write to `~/dance/kit` or change the deploy on robot 224. Never run anything on a robot from a test.
- No commits: leave all changes uncommitted (user rule). No AI co-author trailers anywhere.
- Repo rules (AGENTS.md): imports at top, type annotations, mypy strict, no hardcoded ports (config fields), `@skill` needs a docstring and returns `str`, do not stack `@rpc` on `@skill`.
- Explanations to the user: Korean, simple language.

## Review Focus

1. `play_motion` with a name that is not a plain file stem (`"../x"`, `"bad_hit.npz"`, `""`) -> refused with the list of available names; no path outside `kit_dir/motion` is opened.
2. `stop_motion` called twice, or during the return -> second call reports "already ending"; the sequence is not restarted and the five-command planner handback runs once.
3. `stop()` (shutdown) while in `hold`, before the dance started -> goes to planner without a return blend from a wrong pose.
4. Deploy feedback stops mid-play -> music stops, safe ending still runs, result names the feedback loss.
5. A motion file without `feet_level` -> every frame counts as level (kit behaviour); stop still works.

Each has a test in the task that owns the code (Tasks 1, 2, 3).

---

### Task 1: Player core and golden replay

**Files:**
- Create: `dimos/robot/unitree/g1/sonic_motion_core.py`
- Create: `dimos/robot/unitree/g1/test_sonic_motion_core.py`
- Create: `dimos/robot/unitree/g1/test_data/motion_player/` (fixtures; check `docs/development/large_file_management.md` for whether `.npz` test data must go through LFS and follow it)

**Interfaces:**
- Produces:

```python
RATE = 50.0

@dataclass(frozen=True)
class Motion:
    joints: NDArray[np.float64]   # [N, 29] at 50 Hz, MuJoCo motor order
    quat: NDArray[np.float64]     # [N, 4] wxyz, sign-continuous
    level: NDArray[np.bool_]      # [N] both feet level
    def max_stop_wait_s(self, speed: float, ramp_s: float) -> float   # longest wall-time wait from any row (every row, the last included) to its stop target
    duration_s: float             # (source frames - 1) / source fps

def load_motion(path: Path) -> Motion   # ValueError on a bad file (missing q/fps, wrong shape, non-finite)

PlayerState = Literal["hold", "play", "pause", "ret", "end"]

class MotionPlayer:
    def __init__(self, motion: Motion, *, speed: float = 1.0, ramp_s: float = 0.3,
                 return_s: float = 2.0, look: int = 60) -> None
    state: PlayerState            # starts "hold", cursor 0
    cursor: float                 # in 50 Hz rows
    velocity: float               # rows per tick; 0.0 when stopped
    def play(self) -> None                      # hold/end -> play from 0
    def request_pause(self) -> float            # play -> pause target row (kit stop_target); no-op if already requested
    def start_return(self, tick: int) -> None   # play/pause/end -> ret, from the last sent pose
    def window(self, tick: int) -> tuple[NDArray[np.float64], NDArray[np.float64]]  # [look+1, 29], [look+1, 4]
    def step(self, tick: int) -> None           # advance one tick; ret -> hold when the blend is done
```

`window` then `step` per tick, in that order, exactly as the kit's `_tx` calls `P.future` then `P.step`. `window` also records the last sent pose (the kit's `P.last`).

- [ ] **Step 1: Build the fixtures.** From `/mnt/data/jihun/g1-dance-kit/logs-224/`: copy `bad_final.npz` and `bad_v3.npz`, and from `/mnt/data/jihun/g1-dance-kit/motion/` copy `bad_hit.npz` and `catch_long.npz` (used by the stop-wait tests); from `badfinal_1x_cmd.npz` keep ticks covering the second play (pause at motion time 23.06 s, return) and from `dance2_cmd.npz` the play that has the return-before-pause (return from 12.72 s), each saved as `{tick, state, cursor, joint_mj, quat}` float32/str arrays. A `_cmd.npz` row is `(tick, wall, state, cursor, joints[29], quat[4])` logged before `step`. Verify: fixtures load and total under 1 MB.

- [ ] **Step 2: Write the failing tests** in `test_sonic_motion_core.py`:

```python
def test_resample_matches_kit_first_row_and_length():      # bad_final: len == floor(T*50)+1, row 0 == q[0, 7:]
def test_quat_sign_is_continuous():                         # dot(quat[k], quat[k-1]) >= 0 for all k
def test_missing_feet_level_counts_as_level():              # npz without feet_level -> level.all()
def test_load_motion_rejects_bad_file(tmp_path):            # missing "q" -> ValueError
def test_golden_play_pause_return_badfinal():               # replay fixture; per tick assert state, cursor, joints, quat (atol 1e-5)
def test_golden_return_before_pause_dance2():               # same for the dance2 fixture
def test_pause_request_twice_keeps_target():                # second request_pause returns the same row
def test_pause_state_starts_while_still_moving():           # tick state becomes "pause": velocity == speed; reaches 0.0 after ramp_s*50 ticks
def test_stop_target_needs_consecutive_level_rows_catch_long():  # request_pause at cursor 1054 -> 1146.0 (92 rows, 1.84 s)
def test_max_stop_wait_values():                            # bad_hit 0.0; catch_long 1.84 at speed 1.0 (atol 0.02); at speed 0.5 assert it equals a brute-force scan over every row
def test_max_stop_wait_counts_the_final_rows():             # synthetic 6 s motion, level everywhere except rows N-80..N-1: wait == 79 rows / 50
def test_stop_target_last_frame_ends_instead_of_pausing():  # synthetic motion, level False except last rows: state goes "end", never "pause"
def test_return_from_end_reaches_hold_in_return_s():        # 100 ticks at return_s=2.0, then state == "hold", cursor == 0
```

Golden replay drives the player from the log itself: call `play()` at the first logged `play` tick; call `request_pause()` at the tick whose logged cursor equals the pause event's `motion_t * 50` (speed 1.0, cursor is an integer there: 22.8 s -> 1140 in badfinal); call `start_return(tick)` at the first logged `ret` tick. Compare `window(tick)[0][0]` and `[1][0]` with the logged joints and quat on every tick.

- [ ] **Step 3: Run** `uv run pytest dimos/robot/unitree/g1/test_sonic_motion_core.py -v`: expect import failure.

- [ ] **Step 4: Implement `sonic_motion_core.py`** by porting from `dance_player.py`: lines 73–86 (resampling, `nlerp`, sign fix, `LEVEL`), `stop_target`, `pose_at`, and `Player.future` / `Player.step` (pause ramp: `dv = speed / max(1, ramp_s * RATE)`; return: smoothstep over `return_s * RATE` ticks from the last sent pose to `pose_at(0)`). No I/O, no globals, no threads.

- [ ] **Step 5: Run the tests**: expect all pass. Run `uv run mypy dimos/robot/unitree/g1/sonic_motion_core.py`: expect no errors.

---

### Task 2: Session sequencer and wire messages

**Files:**
- Modify: `dimos/robot/unitree/g1/sonic_motion_core.py` (add `MotionSession`)
- Modify: `dimos/robot/unitree/g1/sonic_reference.py` (add two builders)
- Modify: `dimos/robot/unitree/g1/test_sonic_motion_core.py`, `dimos/robot/unitree/g1/test_sonic_reference.py`

**Interfaces:**
- Consumes: `MotionPlayer`, `Motion`, `RATE` from Task 1; existing `encode_command(*, start, stop, planner) -> bytes` and `_message` in `sonic_reference.py`.
- Produces:

```python
# sonic_reference.py
def encode_planner_idle(left_hand: Sequence[float], right_hand: Sequence[float]) -> bytes
    # kit build_planner_message(0, [0,0,0], [1,0,0], speed=-1, height=-1, hands) byte-for-byte
def encode_pose_window(joint_pos: NDArray[Any], joint_vel: NDArray[Any], body_quat: NDArray[Any],
                       frame_index: NDArray[Any], left_hand: Sequence[float],
                       right_hand: Sequence[float]) -> bytes
    # kit pack_pose_message(..., topic="pose", version=1) byte-for-byte; inputs already in IsaacLab order

# sonic_motion_core.py
Phase = Literal["hold", "play", "stopping", "ret", "settle", "done"]

@dataclass(frozen=True)
class Tick:
    commands: tuple[tuple[bool, bool], ...]   # (start, planner) command messages to send this tick, in order
    pose: tuple[NDArray[np.float64], NDArray[np.float64]] | None   # window to send; None = send planner idle

class MotionSession:
    def __init__(self, player: MotionPlayer, *, hold_s: float = 2.0, settle_s: float = 1.0) -> None
    phase: Phase
    outcome: str | None            # set when phase == "done": "finished" | "stopped at <t> s"
    def advance(self, tick: int) -> Tick
    def request_stop(self) -> str  # message for the caller; idempotent
```

Sequence `advance` must produce (ticks at 50 Hz):
- `hold`: pose = start-pose window. `commands = ((True, False),)` on ticks 10, 15, 20 of the phase (the kit streams the start pose for 0.2 s, then sends the command 3 times at 0.1 s spacing). After `hold_s` -> `player.play()`, phase `play`.
- `play`: pose windows. When `player.state == "end"` -> `player.start_return(tick)`, phase `ret`, outcome base "finished".
- `request_stop()` in `play` -> `player.request_pause()`, phase `stopping`. In `stopping`: when `player.state == "pause" and player.velocity == 0.0` -> `start_return`, phase `ret` (the kit sets `pause` on the tick the ramp starts; returning then would skip the slowdown); when `player.state == "end"` (stop target was the last frame) -> `start_return`, phase `ret`. Outcome base "stopped at {cursor/RATE:.2f} s". In `hold` -> phase `settle` with zero remaining time (no return blend). In `stopping`/`ret`/`settle` -> returns "already ending" and changes nothing.
- `ret`: pose windows until `player.state == "hold"`, then phase `settle` for `settle_s` (start-pose window).
- end of `settle`: phase `handback`: `pose=None` on every tick and `commands = ((True, True),)` on ticks 0, 5, 10, 15, 20 of the phase (the kit queues 5 at 0.1 s spacing while the planner stream runs), then phase `done`; later ticks return `Tick((), None)`. Add `"handback"` to `Phase`.
- `hold_s` below 0.5 raises ValueError (the three pose-mode commands go out at 0.2, 0.3, 0.4 s).

- [ ] **Step 1: Write the failing tests.**

```python
# test_sonic_reference.py: expected bytes come from the kit's functions, copied into the test as a
# tiny local reference (struct/json only, ~25 lines) so the test does not import the kit
def test_planner_idle_matches_kit_bytes():
def test_pose_window_matches_kit_bytes():          # 61x29 ramp input, frame_index 7..67
def test_command_matches_kit_bytes():              # existing encode_command vs kit build_command_message, 4 flag combos

# test_sonic_motion_core.py
def test_session_full_run_ends_with_five_planner_commands(): # counts (True, True) == 5, 5 ticks apart; last phase "done"; outcome "finished"
def test_session_return_starts_only_at_zero_velocity():      # on the first "ret" tick the previous velocity was 0.0 and the blend starts from the last slowed pose
def test_session_stop_with_last_frame_target_still_returns(): # phases stopping -> ret -> settle -> handback -> done
def test_session_rejects_hold_s_under_half_second():
def test_session_hold_sends_three_pose_commands_then_plays_after_hold_s():
def test_session_stop_mid_play_pauses_on_level_frame_then_returns():  # outcome startswith "stopped at"
def test_session_stop_twice_is_idempotent():                 # Review Focus 2
def test_session_stop_during_hold_skips_return():            # Review Focus 3: no "ret" phase seen
def test_session_stop_during_return_changes_nothing():
```

If `encode_command` does not match the kit's bytes, stop and report: the stock deploy would then need the kit's exact builder.

- [ ] **Step 2: Run** the two test files: expect failures for the new names.
- [ ] **Step 3: Implement** the two builders (header via the existing `_message`) and `MotionSession`.
- [ ] **Step 4: Run** the tests and mypy on both source files: expect pass.

---

### Task 3: `SonicMotionPlayer` module

**Files:**
- Create: `dimos/robot/unitree/g1/sonic_motion_player.py`
- Create: `dimos/robot/unitree/g1/test_sonic_motion_player.py`

**Interfaces:**
- Consumes: `load_motion`, `MotionPlayer`, `MotionSession`, `Tick`, `RATE` (Tasks 1–2); `encode_command`, `encode_planner_idle`, `encode_pose_window` (Task 2); `ISAAC_FROM_MOTOR` from `sonic_arm_reference.py`; `TOPIC` from `sonic_feedback.py`; `CAP_MOVEMENT`; the background-skill pattern of `ArmLauncher._launch` in `sonic_arm_skill.py` (`start_tool` / `tool_update` / `stop_tool`, `lifecycle="background"`).
- Produces:

```python
class SonicMotionPlayerConfig(ModuleConfig):
    kit_dir: Path = Path("~/dance/kit")
    reference_port: int = 5556                      # PUB bind, tcp://*:<port>
    feedback_endpoint: str = "tcp://localhost:5557"
    speed: float = 1.0                              # 1.0 or 0.5
    hold_s: float = 2.0
    ramp_s: float = 0.3
    return_s: float = 2.0
    settle_s: float = 1.0
    look: int = 60
    music_volume: int = 30                          # 0..100
    music_iface: str = "auto"

class SonicMotionPlayer(Module):
    config: SonicMotionPlayerConfig
    @rpc def start(self) -> None
    @rpc def stop(self) -> None
    @rpc def engage(self) -> str          # operator only
    @rpc def disengage(self) -> str       # operator only; refused unless idle in planner
    @skill(uses=[CAP_MOVEMENT], lifecycle="background")
    def play_motion(self, name: str, music: bool = True) -> str
    @skill
    def stop_motion(self) -> str
```

Behaviour to implement:
- `start()`: bind PUB, connect SUB (subscribe `g1_debug`), start a receive thread (records last receive time only) and a 50 Hz transmit thread (`nxt += 1 / RATE; sleep(max(0, nxt - now))`, as the kit). Sends nothing until engaged.
- `engage()`: refuse if feedback is not fresh (0.5 s); send `encode_command(start=True, stop=False, planner=True)` 5 times at 0.1 s spacing; then the transmit thread sends `encode_planner_idle` every tick. `disengage()`: only when engaged and no session; `encode_command(start=False, stop=True, planner=True)` 5 times; stop sending.
- Transmit thread per tick, engaged: with a session -> `t = session.advance(tick)`; send each command; send `encode_pose_window(J[:, ISAAC_FROM_MOTOR], gradient(J, 1/RATE)[:, ISAAC_FROM_MOTOR], U, arange(tick, tick+len(J)), -R_OPEN, R_OPEN)` or planner idle if `t.pose is None`. The tick counter (used for `frame_index`) increases by one on every tick that sends a pose window and stays unchanged on planner ticks, as in the kit. Without a session -> planner idle. Record the largest gap between sends and log it with the result.
- `play_motion`: refuse (plain return string, nothing started) when: shutting down; a session is active (same-tool retry rebinds the stream like `_launch`); not engaged; feedback stale; `name` is not in `sorted(p.stem for p in (kit_dir/"motion").glob("*.npz"))` (message lists them: Review Focus 1); `music=True` and `kit_dir/music/{name}_x{speed:g}.wav` or `kit_dir/music_helper/build/dance_music` is missing. Otherwise create the session, return `"play_motion started; a tool update reports the result. Call stop_motion to stop early."` When the session reaches `done`: `tool_update` with `"{name} {outcome}; <confirmation wording below> (max tick gap {ms} ms)"`, then `stop_tool`.
- `stop_motion`: `"No motion is running."` without a session, else `session.request_stop()`'s message.
- Receive thread: decode each `g1_debug` message enough to keep `planner_reference_active` (a 1-element list; see `sonic_feedback.py` for the envelope) and the receive time.
- Result wording: record the send time of the session's first planner command. Only a feedback message received after that time with `planner_reference_active == 1` confirms; a value cached from before never does. Seen within 2 s -> `"...; control returned to SONIC's planner"`. Not seen -> `"...; planner return requested, not confirmed"`. The tool update is sent when the verdict is in, not when the session reaches `done`. (The field's meaning was checked against 224's logs on 2026-12-10: 0 in pose mode, 1 in the planner, flips within about 0.1 s of the first command.)
- Feedback older than 0.5 s during a session: log a warning, stop music, `session.request_stop()`, and append `"; deploy feedback was lost"` to the outcome (Review Focus 4).
- Music: when the session phase becomes `play`, start `[helper, iface, wav, f"{cursor/RATE/speed - ramp_s/2:.3f}", str(music_volume)]`; terminate (1.5 s, then kill) when the phase leaves `play`. `iface == "auto"` -> the interface holding a `192.168.123.` address, else `eth0` (kit lines 184–190). A helper that exits within 0.5 s -> warning with its output, motion continues.
- `stop()`: close admission; if a session is active call `request_stop()` and wait for the session's `done` **and its confirmation verdict** (timeout `hold_s + motion.max_stop_wait_s(speed, ramp_s) + ramp_s + return_s + settle_s + 0.5 + 2.0 + 1.0` s, where the trailing 1.0 s is the margin for a stop requested while the playback speed is still ramping up); only then stop the receive thread; stop music; stop threads; close sockets; `super().stop()`. Never sends a disengage.

- [ ] **Step 1: Write the failing tests** with a fake deploy fixture (ZMQ SUB on a free port collecting `(time, topic, bytes)`, plus a PUB sending a minimal `g1_debug` message at 50 Hz; build the config with those ports and `kit_dir=tmp_path` holding one small synthetic 3 s motion and a stub `dance_music` shell script that logs its arguments):

```python
def test_play_refused_before_engage():
def test_engage_refused_without_feedback():
def test_play_unknown_or_unsafe_name_lists_available():      # "../x", "bad_hit.npz", "" (Review Focus 1)
def test_play_to_end_ends_in_planner_and_reports_finished(): # last command decodes to start=1, planner=1; planner messages follow
def test_stop_motion_mid_play_reports_stopped_and_ends_in_planner():
def test_stop_motion_twice_second_says_already_ending():     # Review Focus 2
def test_second_play_while_running_is_refused_or_rebound():
def test_module_stop_mid_play_runs_safe_ending():            # planner command received before sockets close
def test_feedback_loss_mid_play_ends_safely():               # stop the fake PUB; outcome mentions feedback (Review Focus 4)
def test_music_starts_at_play_and_stops_on_stop():           # stub log has one start with offset ~ -0.15; process gone after stop
def test_missing_music_refuses_when_music_true_and_plays_when_false():
def test_no_pose_gap_over_40ms_in_fake_deploy_receive_log(): # full 3 s run; consecutive pose messages in the fake's receive log; the module's send gap is asserted too
def test_three_pose_mode_commands_arrive_before_first_play_row():
def test_result_says_not_confirmed_when_deploy_is_gone():    # close the fake's SUB and PUB mid-return
def test_result_says_returned_when_planner_reference_active():
def test_cached_planner_flag_from_before_the_command_does_not_confirm():  # fake keeps sending 1 during the dance, then goes silent at the first planner command -> "not confirmed"
def test_module_stop_waits_for_late_confirmation():          # fake confirms 1 s after the first planner command; stop() mid-play -> logged result "control returned"
def test_module_stop_reports_not_confirmed_when_none_comes(): # fake never confirms; stop() returns after the 2 s window with "not confirmed" logged
def test_stop_requested_on_each_tick_of_the_speed_ramp_finishes_inside_the_shutdown_timeout():
    # for each of the first ceil(ramp_s * 50) + 1 play ticks: request the stop on that tick; the last planner command and the logged result
    # must arrive before the stop() timeout. max_stop_wait_s assumes full speed, so the timeout carries a margin; this test is what proves the margin is enough
    # (use the pure MotionSession with catch_long for the tick sweep to keep it fast, and one real-module run for the worst tick found)
def test_no_message_sent_before_engage():
```

Use short timings in config (`hold_s=0.5, return_s=0.4, settle_s=0.2`) to keep the file under ~30 s. The fake deploy reports `planner_reference_active` 0 after a pose-mode command and 1 after a planner command.

- [ ] **Step 2: Run** `uv run pytest dimos/robot/unitree/g1/test_sonic_motion_player.py -v`: expect import failure.
- [ ] **Step 3: Implement** `sonic_motion_player.py`. Skill docstrings (shown to the LLM) must say: plays a named whole-body motion; requires the operator to have engaged SONIC; never starts control; `stop_motion` returns the robot to the start pose then planner standing; returns at once, result by tool update.
- [ ] **Step 4: Run** the tests, then `uv run mypy dimos/robot/unitree/g1/sonic_motion_player.py`, then the three test files together: expect pass.

---

### Task 4: Blueprint, launcher, operator notes

**Files:**
- Create: `dimos/robot/unitree/g1/blueprints/basic/unitree_g1_sonic_dance.py`
- Modify (generated): `dimos/robot/all_blueprints.py` via `uv run pytest dimos/robot/test_all_blueprints_generation.py`
- Create: `docker/g1-demo/pc2-dance.sh`
- Modify: `docker/g1-demo/RUNBOOK.md` (new section "Dance on PC2"); leave `RUNBOOK.ko.md` for the Korean mirror step after review

**Interfaces:**
- Consumes: `SonicMotionPlayer` (Task 3); `McpServer.blueprint()`; the shape of `/home/jihun/work/dimos-greeter-pc2/docker/g1-demo/pc2-greeter.sh` (uncommitted in another worktree; read it as the pattern for `deploy` / `run` / `stop`, do not depend on it).
- Produces: blueprint variable `unitree_g1_sonic_dance` = `autoconnect(SonicMotionPlayer.blueprint(), McpServer.blueprint())`, registry name `unitree-g1-sonic-dance`; script commands `deploy [ssh-host]`, `run [options]`, `engage`, `disengage`, `stop`.

- [ ] **Step 1: Blueprint.** Module docstring states the operator rule (start the stock deploy with the teammate's command, `Init Done`, then `pc2-dance.sh run`, then `engage`) and that greeter and dance cannot run together (port 5556). Regenerate the registry. Verify: `uv run dimos list | grep unitree-g1-sonic-dance` prints one line; `uv run pytest dimos/robot/test_all_blueprints_generation.py` passes.
- [ ] **Step 2: Launcher.** `run` = `dimos run unitree-g1-sonic-dance --mcpserver.host=0.0.0.0 "$@"`; `engage` / `disengage` call the operator RPCs (find how the repo calls a non-skill RPC from a shell: `dimos shell` or the pattern used for `check_dex3_finger_order`: and use that); `stop` = `stop_motion` via MCP, poll until a `stop_motion` call answers "No motion is running.", then `dimos stop`. `run` prints the deploy command from the spec first. Verify: `bash -n docker/g1-demo/pc2-dance.sh`; `shellcheck` if installed.
- [ ] **Step 3: Workstation smoke test (no robot).** Start the Task 3 fake deploy as a script, `dimos run unitree-g1-sonic-dance` with `kit_dir` pointing at `/mnt/data/jihun/g1-dance-kit` and `reference_port` / `feedback_endpoint` at the fake; `engage`; MCP `play_motion bad_hit music=false`; after 10 s `stop_motion`. Pass: tool update "bad_hit stopped at ... s; control returned to SONIC's planner", fake deploy's last command is planner, no pose gap over 40 ms in the fake's receive log.
  Then a second run: `play_motion catch_long music=false`, and at about 21 s of motion (row 1054 region) run the real `dimos stop` from another shell, without `stop_motion`. Pass: the fake deploy receives the slowdown, the return, and five planner commands before the process exits; note how long `dimos stop` took. Third run, same as the second but with the fake deploy dropping its SUB after the 4th planner command (sends 5+ fail or go nowhere) and never confirming: record elapsed times from `dimos stop` to first planner command, last result log line, and process exit; pass = the result line ("planner commands sent: 4/5 ... not confirmed") is logged and the process exits before the 10 s worker kill. If the worker is killed before the planner commands, stop and report (the shutdown timeout of the coordinator must be raised or the ending shortened).
- [ ] **Step 4: RUNBOOK section** with the operator sequence and the hardware checklist of Task 5.

---

### Task 5: Hardware run on 224 (operator = the user; not for an agent to start)

Prepare only; the user starts the deploy and runs the motion commands, or tells the agent to send each one.

- [ ] **Step 1:** `pc2-dance.sh deploy pc2_1` into a new folder (`~/dimos-dance`), not touching `~/dance/kit` or `~/dimos-greeter`. Verify the blueprint starts without the deploy and `play_motion` is refused ("not engaged").
- [ ] **Step 2 (user at the robot):** stock deploy up, `run`, `engage`. Then one command at a time, each on the user's word:
  (a) `bad_hit`, `music=false`, full play;
  (b) `bad_hit`, `stop_motion` at about 5 s, 15 s, 25 s;
  (c) `bad_hit` with music;
  (d) `catch_long` full, then a stop inside a non-level stretch;
  (e) `dimos stop` mid-dance.
- [ ] **Step 3:** For each run record: result message, stop-request-to-still time, max tick gap, and whether the robot ended standing in the planner. Pass = all runs end standing in the planner, messages match what happened, no tick gap over 40 ms. Compare the tick gaps with the kit's own `_cmd.npz` wall times; if the module's are worse, report before any further run.
