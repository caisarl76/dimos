# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""HandoverSession against the real ConsoleCore and FakeDeploy, tick by tick (`_session_test_support.SessionRig`).

Mapped native tests (GR00T-WholeBodyControl 6a92e49 gear_sonic/tests/test_loop_control.py, the 12 harness tests, and
test_loop_integration.py), each as `test_mapped_<native name>` below, except:

- 275 test_stray_native_key_in_loop_freezes_without_its_action: not applicable. The native keyboard is replaced by
  the key console; its SPACE freeze is tested in test_console_core.py and here in the freeze tests.
- 539 test_release_in_loop_leaves_it_frozen_and_reclaimable: not applicable. There is no lease or release; a module
  the console retires ends its session (`test_retired_session_ends`), and the console's recovery takes over.
- test_loop_integration 308 test_prompt_in_loop_is_dropped_and_motion_keys_freeze: not applicable (native keyboard
  and prompt input; the agent's text never reaches the loop).
- test_loop_integration 366 (prewarm lost at take-over): mapped in test_policy_worker.py.
- The lease parts of 290 and 692 map to the console status: no status for 0.5 s freezes the loop (the lease), and the
  same run accepted again by a restarted console resumes it (the reclaim).
"""

from collections.abc import Iterator
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from itertools import pairwise
import json
from pathlib import Path
import threading
from typing import Any

import numpy as np
import pytest
import zmq

from dimos.robot.unitree.g1.handover import loop_records, relay
from dimos.robot.unitree.g1.handover._session_test_support import (
    CHECKPOINT,
    READY,
    TICK,
    InlineExecutor,
    SessionRig,
    handover_rows,
)
from dimos.robot.unitree.g1.handover.lerobot_sonic_policy import RIGHT_SWAP
from dimos.robot.unitree.g1.handover.loop_records import TrialWriter
from dimos.robot.unitree.g1.handover.relay import (
    SEND_LATE_S,
    Control,
    Frame,
    Hello,
    ModuleEnd,
    PosePacket,
    Status,
)
from dimos.robot.unitree.g1.handover.session import HandoverSession, Outbox

LOADED, TAKEN = (-8.1, -5.2), (-5.45, -3.4)  # native test_take_detected torques (shoulder, elbow)
SLEW = 0.05 + 1e-5


@pytest.fixture
def rig(tmp_path) -> Iterator[SessionRig]:
    r = SessionRig(tmp_path)
    r.torque(*LOADED)
    yield r
    if r.session is not None:
        r.session.close(r.t, "test end", flush_s=10)
    assert TrialWriter.flush(10)


def at_ready(rig: SessionRig) -> tuple[HandoverSession, str]:
    s = rig.engage_and_accept()
    return s, rig.ready()


def to_await(rig: SessionRig, s: HandoverSession) -> None:
    rig.until(lambda: s._cs == "await", 40)


def take(rig: SessionRig, s: HandoverSession) -> None:
    """The bottle is lifted 0.5 s into the hold (the reference takes the hold's first 0.3 s too)."""
    rig.run(0.5)
    rig.torque(*TAKEN)
    rig.until(lambda: s._cs != "await", 5)
    rig.torque(*LOADED)


def evidence(rig: SessionRig, trial: int) -> list[dict[str, Any]]:
    path = rig.session_dir / f"trial_{trial:03d}_evidence.jsonl"
    return [json.loads(line) for line in path.read_text().splitlines()]


def kinds(rig: SessionRig, trial: int) -> list[str]:
    return [row["kind"] for row in evidence(rig, trial)]


def lower(rig: SessionRig, s: HandoverSession, ready_id: str) -> None:
    assert s.finish(ready_id, rig.t).startswith("Lowering")
    rig.until(lambda: s.controller.phase == "COMPLETED", 15)


def executed_tokens(rig: SessionRig, since: float = 0.0) -> np.ndarray:
    return np.array([p for _, p in rig.poses(since)])


def freeze_id(rig: SessionRig) -> str:
    fid = rig.status().freeze_id
    assert fid is not None
    return fid


# ---- order of steps ------------------------------------------------------------------------------------------


def test_full_session(rig):
    s = rig.engage_and_accept()
    assert s.prepare(rig.t).startswith("prepare_bottle_handover started")
    rig.until(lambda: s.controller.stage == "stance" and s.controller.phase == "LOOP_HOLD", 3)
    assert rig.status().mode in (
        "pending_pose",
        "planner",
    )  # held at the stance until the console reports POSE
    assert s.step == "take_over"
    rig.until(lambda: rig.status().mode == "pose", 3)
    rig.until(lambda: s.step == "raise", 1)
    rig.until(lambda: s.ready_id is not None, 6)
    first_ready = s.ready_id
    assert any(e.startswith("arm ready: ready_id run1-r1") for e in rig.events)
    assert s.start(2, first_ready, rig.t).startswith("Handing over 2")
    rig.until(lambda: s._trial is not None, 5)
    assert s._trial == 0 and rig.vlm_calls and set(rig.vlm_calls) == {"bottle"}  # bottle only
    to_await(rig, s)
    assert s.controller.trial_end_reason == "handover complete"
    take(rig, s)  # by torque
    rig.until(lambda: s._trial == 1, 10)
    assert "empty" not in rig.vlm_calls  # the handover skipped the empty step
    to_await(rig, s)
    take(rig, s)
    rig.until(lambda: s.step == "ready", 10)
    assert s.ready_id == "run1-r2" and any("count done" in e for e in rig.events)
    lower(rig, s, s.ready_id)
    labels = [f.snapshot.cursor[0] for f in rig.frames()[-400:] if f.snapshot.cursor]
    for label in ("to lower start", "lower", "blend out", "hold rest", "handback blend"):
        assert label in labels
    assert s.stream_open and rig.status().mode != "planner"  # COMPLETED, PLANNER not confirmed yet
    rig.until(lambda: s.step == "idle", 5)
    assert rig.status().mode == "planner" and not s.stream_open
    assert any(e.startswith("arm lowered") for e in rig.events)
    assert [c for c in rig.commands() if c["start"]] == [rig.commands()[0]]  # one engage
    assert not any(c["stop"] for c in rig.commands())


def test_take_over_follows_the_deploys_token_until_pose(rig):
    """The deploy's planner token moves by one quantum (0.0625) after the take-over captured it: every pose packet of
    the pending switch is the newest echo, and the first packets after the confirmation are slew-limited from it."""
    s = rig.engage_and_accept()
    d = rig.sim.deploy
    assert s.prepare(rig.t).startswith("prepare_bottle_handover started")
    rig.run(0.2)
    d.planner_token = d.planner_token + 0.0625  # after the capture, before the switch
    d._drop_commands = 6  # the switch stays pending for 6 ticks
    rig.until(lambda: rig.status().mode == "pending_pose", 3)
    pending = 0
    while rig.status().mode == "pending_pose":
        echo = rig.last_fb
        assert echo["planner_reference_active"][0] > 0.5
        assert [a[1] for a in rig.actions[-1][1] if a[0] == "pose"] == [
            pytest.approx(echo["token_state"], abs=1e-6)
        ]
        if pending == 2:
            d.planner_token = d.planner_token + 0.0625  # again, while the switch is pending
        pending += 1
        rig.step()
    assert pending >= 5
    since, live = rig.t, np.asarray(d.planner_token, np.float32)
    rig.until(lambda: s.ready_id is not None, 15)
    tokens = executed_tokens(rig, since)
    assert np.abs(tokens[0] - live).max() <= 1e-6
    assert np.abs(np.diff(tokens, axis=0)).max() <= SLEW
    assert rig.status().fault is None and rig.status().freeze_id is None


def test_rearm_skip_rules(rig):
    """Bottle only on the first trial after a start and after a handover or a hold in which the VLM saw the bottle
    on the robot hand; otherwise empty, then bottle (runner _trials, R30)."""
    rows = {"mode": "handover"}

    def policy(n: int) -> Any:
        if rows["mode"] == "fail" and n > 0:
            return None  # replans fail: the chunk age ends the trial without a handover
        return handover_rows(n)

    rig.policy.rows = policy
    s, ready_id = at_ready(rig)
    begins: list[str] = []
    real_begin = rig.monitor.begin
    rig.monitor.begin = lambda step: (begins.append(step), real_begin(step))[1]  # type: ignore[method-assign]
    s.start(4, ready_id, rig.t)
    to_await(rig, s)  # trial 0: first after start -> bottle only; ends with a handover
    assert begins == ["bottle", "taken"]
    rows["mode"] = "fail"
    take(rig, s)
    to_await(rig, s)  # trial 1: after a handover -> bottle only; ends by the chunk age
    assert s.controller.trial_end_reason == "no valid chunk for 1 s"
    assert begins[2:] == ["bottle", "taken"]
    rig.on_hand = True  # the VLM sees the bottle on the robot hand during the hold
    rig.run(0.3)
    rig.on_hand = False
    take(rig, s)
    to_await(rig, s)  # trial 2: after the VLM saw the bottle on the hand -> bottle only
    assert begins[4:] == ["bottle", "taken"]
    take(rig, s)
    to_await(rig, s)  # trial 3: no handover, nothing seen on the hand -> empty, then bottle
    assert begins[6:] == ["empty", "bottle", "taken"]
    take(rig, s)
    rig.until(lambda: s.step == "ready", 5)
    skips = [row for t in (1, 2) for row in evidence(rig, t) if row["kind"] == "rearm_skip_empty"]
    assert [row["reason"] for row in skips] == [
        "trial 0 ended with a handover",
        "the VLM saw the bottle on the robot hand after trial 1",
    ]


def test_vlm_in_await_take_only_for_skip_rule(rig):
    s, ready_id = at_ready(rig)
    s.start(1, ready_id, rig.t)
    to_await(rig, s)
    calls = len(rig.vlm_calls)
    rig.run(3.0)  # the VLM says the hand is empty ("taken": yes) again and again: the hold stays
    assert len(rig.vlm_calls) > calls + 10 and set(rig.vlm_calls[calls:]) == {"taken"}
    assert s._cs == "await" and s.controller.stage == "await_take"
    take(rig, s)
    assert s._cs == "to_ready"


def test_evidence_written_per_trial(rig):
    s, ready_id = at_ready(rig)
    s.start(2, ready_id, rig.t)
    for _ in range(2):
        to_await(rig, s)
        take(rig, s)
    rig.until(lambda: s.step == "ready", 5)
    assert TrialWriter.flush(10)
    for trial in (0, 1):
        names = kinds(rig, trial)
        assert names[0] == "trial_start"
        for kind in ("rearm_begin", "rearm_decision", "rearm_end", "trial_end", "taken_begin"):
            assert kind in names, (trial, names)
        assert names.index("rearm_end") < names.index("trial_end") < names.index("taken_confirmed")
        assert names[-1] == "to_ready"
        confirmed = next(r for r in evidence(rig, trial) if r["kind"] == "taken_confirmed")
        assert confirmed["by"] == "torque"
        frames = list((rig.session_dir / "evidence" / f"trial_{trial:03d}").glob("*.jpg"))
        assert frames
        for suffix in (".npz", "_frames.npz", "_raw.npz"):
            assert (rig.session_dir / f"trial_{trial:03d}{suffix}").exists()
    raw = np.load(rig.session_dir / "trial_000_raw.npz")
    assert len(raw["feedback_t"]) > 100 and raw["policy_accepted"].any()


# ---- preconditions (design "Operator and agent interface", "Allowed when") --------------------------------------


def test_prepare_refused_without_accepted_session(rig):
    rig.step("e")
    rig.until(lambda: rig.status().mode == "planner", 5)
    s = rig.build()  # never accepted
    rig.run(0.5)
    assert "has not accepted" in s.prepare(rig.t)
    assert s.controller.phase == "IDLE" and not rig.frames()


def test_prepare_refused_not_engaged(rig):
    rig.until(lambda: bool(rig.status().waiting), 2)
    rig.step("a")  # a new run is accepted before the engage
    s = rig.build()
    rig.run(0.3)
    assert "not engaged" in s.prepare(rig.t)


def test_prepare_refused_without_camera(rig):
    s = rig.engage_and_accept()
    rig.camera_on = False
    rig.run(0.6)
    assert s.prepare(rig.t) == "No camera frame from 127.0.0.1:5555. Nothing started."
    rig.run(0.5)
    assert s.controller.phase == "IDLE" and not rig.frames() and rig.status().mode == "planner"


def test_prepare_refused_served_model_differs(rig):
    rig.policy.served_model = "/mnt/data/other/checkpoint-20000"
    s = rig.engage_and_accept(wait_policy=False)
    rig.run(0.2)
    assert "not the checkpoint" in s.prepare(rig.t)
    rig.policy.served_model = None
    assert s.prepare(rig.t).endswith("Nothing started.")
    rig.policy.served_model = CHECKPOINT.replace("/pretrained_model", "/./pretrained_model/")
    rig.until(lambda: s.policy_ready, 5)  # the next warm-up validates it (review 4)
    assert s.prepare(rig.t).startswith("prepare_bottle_handover started")  # equal after normpath


def test_prepare_refused_without_policy_warmup(rig):
    rig.policy.prewarm_ok = False
    rig.step("e")
    rig.until(lambda: rig.status().mode == "planner", 5)
    rig.until(lambda: bool(rig.status().waiting), 2)
    rig.step("a")
    s = rig.build()
    rig.run(0.5)
    assert "warm-up has not answered" in s.prepare(rig.t)
    rig.policy.prewarm_ok = True
    rig.until(lambda: s.policy_ready, 3)  # retried
    assert s.prepare(rig.t).startswith("prepare_bottle_handover started")


def test_prepare_refused_stale_telemetry_or_console_gone(rig):
    s = rig.engage_and_accept()
    rig.feedback_on = False
    rig.run(0.6)
    assert "telemetry" in s.prepare(rig.t)
    rig.feedback_on = True
    rig.run(0.2)
    rig.status_on = False
    rig.run(0.6)
    assert "No status from the key console" in s.prepare(rig.t)


def test_prepare_refused_while_frozen_or_not_planner(rig):
    s = rig.engage_and_accept()
    rig.step(" ")
    rig.step()
    assert "freeze is latched" in s.prepare(rig.t)
    assert s.resume(freeze_id(rig), rig.t) == "Resumed."
    rig.run(0.1)
    s._status = Status(
        **{**rig.status().__dict__, "mode": "pose"}
    )  # as if the deploy reported POSE
    s._status_at = rig.t
    assert "not in confirmed PLANNER" in s.prepare(rig.t)


def test_start_and_finish_preconditions(rig):
    s, ready_id = at_ready(rig)
    assert "whole number" in s.start(0, ready_id, rig.t)
    assert "whole number" in s.start(True, ready_id, rig.t)  # type: ignore[arg-type]
    assert "is old" in s.start(1, "run1-r0", rig.t)
    assert "is old" in s.finish("run1-r0", rig.t)
    rig.step(" ")
    rig.step()
    assert "not at READY" in s.start(1, ready_id, rig.t)  # the freeze ended the READY wait
    fid = freeze_id(rig)
    s.resume(fid, rig.t)
    rig.until(lambda: s.ready_id is not None, 3)
    assert s.ready_id != ready_id
    assert "is old" in s.start(1, ready_id, rig.t)  # test_old_ready_id_refused, by a freeze


def test_old_ready_id_refused(rig):
    s, ready_id = at_ready(rig)
    s.start(1, ready_id, rig.t)
    to_await(rig, s)
    take(rig, s)
    rig.until(lambda: s.step == "ready", 5)
    assert "is old" in s.start(1, ready_id, rig.t)
    assert "is old" in s.finish(ready_id, rig.t)
    assert s.start(1, s.ready_id, rig.t).startswith("Handing over")


def test_ids_include_run_id(rig):
    s, ready_id = at_ready(rig)
    assert ready_id == "run1-r1"
    s.start(1, ready_id, rig.t)
    to_await(rig, s)
    assert s.status(rig.t)["trial_id"] == "run1-t0"
    assert any("trial run1-t0 started" in e for e in rig.events)


def test_confirm_wrong_trial_or_early_refused(rig):
    s, ready_id = at_ready(rig)
    assert "No trial waits" in s.confirm("run1-t0", rig.t)
    s.start(1, ready_id, rig.t)
    to_await(rig, s)
    assert "Too early" in s.confirm("run1-t0", rig.t)
    rig.run(1.0)
    assert "is not the trial" in s.confirm("run1-t1", rig.t)
    assert s.confirm("run1-t0", rig.t).startswith("Taken confirmed")
    rig.until(lambda: s.step == "ready", 5)
    names = kinds(rig, 0)
    confirmed = next(r for r in evidence(rig, 0) if r["kind"] == "taken_confirmed")
    assert confirmed["by"] == "operator" and "to_ready" in names


def test_confirm_of_previous_run_refused(rig):
    s, ready_id = at_ready(rig)
    s.start(1, ready_id, rig.t)
    to_await(rig, s)
    rig.run(1.0)
    assert "is not the trial" in s.confirm(
        "run0-t0", rig.t
    )  # same trial number, another module run
    assert s._cs == "await"


def test_stop_always_allowed(rig):
    s = rig.engage_and_accept()
    assert s.request_stop(rig.t).startswith(
        "Stop sent"
    )  # idle: the console latches a human freeze anyway
    rig.run(0.1)
    assert rig.status().freeze_cause == "human"
    rig.console_on = False
    rig.run(0.6)
    assert "not confirmed" in s.request_stop(rig.t)


def test_status_always(rig):
    s = rig.build()
    assert s.status(rig.t)["console"] is None
    s = rig.engage_and_accept()
    status = s.status(rig.t)
    assert status["console"]["accepted"] and status["step"] == "idle" and status["policy_ready"]
    json.dumps(status)


def test_mapped_take_over_refuses_swapped_right_hand_order(rig):
    """Native 581 test_take_over_refuses_swapped_right_hand_order, through prepare."""
    s = rig.engage_and_accept()
    s.controller.right_order = RIGHT_SWAP
    assert "dataset" in s.prepare(rig.t)
    assert s.controller.phase == "IDLE"


# ---- ids and freezes ---------------------------------------------------------------------------------------


def test_resume_old_freeze_id_refused(rig):
    s, _ = at_ready(rig)
    rig.step(" ")
    rig.step()
    first = freeze_id(rig)
    assert s.resume(first, rig.t).startswith("Resumed")
    rig.until(lambda: s.ready_id is not None, 3)
    rig.step(" ")
    rig.step()
    second = freeze_id(rig)
    assert second != first and second.startswith("c1-")
    assert "not the newest" in s.resume(first, rig.t)
    assert "already" in (s.resume(second, rig.t), s.resume(second, rig.t))[1]


def test_guard_freeze_resume_needs_cause_gone(rig):
    s, ready_id = at_ready(rig)
    s.start(1, ready_id, rig.t)
    rig.until(lambda: s.controller.stage == "episode", 10)
    rig.camera_on = False
    rig.until(lambda: rig.status().freeze_cause == "guard", 2)
    assert s.controller.frozen_stage == "episode" and "camera frame" in s.controller.reason
    fid = freeze_id(rig)
    assert any(fid in e and "cause guard" in e for e in rig.events)
    assert "camera" in s.resume(fid, rig.t)  # the cause is still there
    rig.camera_on = True
    rig.run(0.1)
    assert s.resume(fid, rig.t).startswith("Resumed: the arm goes to READY")
    rig.until(lambda: s.step == "ready", 3)


def test_freeze_ends_count(rig):
    s, ready_id = at_ready(rig)
    s.start(3, ready_id, rig.t)
    rig.until(lambda: s.controller.stage == "episode", 10)
    rig.step(" ")
    rig.step()
    assert s.step == "to_ready" and s._left == 0
    s.resume(freeze_id(rig), rig.t)
    rig.until(lambda: s.step == "ready", 3)
    rig.run(3.0)
    assert s.step == "ready" and s._trial is None
    assert not (rig.session_dir / "trial_001_evidence.jsonl").exists()
    assert kinds(rig, 0)[-1] in ("trial_end", "loop_freeze", "resume")


def test_resume_after_trial_goes_ready_and_stays(rig):
    s, ready_id = at_ready(rig)
    s.start(2, ready_id, rig.t)
    to_await(rig, s)
    rig.step(" ")
    rig.step()
    calls = len(rig.vlm_calls)
    assert s.resume(freeze_id(rig), rig.t).startswith("Resumed: the arm goes to READY")
    rig.until(lambda: s.step == "ready", 3)
    assert s.ready_id == "run1-r2"
    rig.run(2.0)
    assert s.step == "ready" and len(rig.vlm_calls) == calls  # no re-arm: a new start is needed


def _space_before_switch(rig: SessionRig, s: HandoverSession, ticks: int | None) -> Frame | None:
    s.prepare(rig.t)
    if ticks is not None:
        rig.run(ticks * TICK)  # still before the switch frame
        switch = None
    else:  # the switch frame is computed (native _then cleared) and waits for the next console tick
        rig.until(
            lambda: any(isinstance(m, Frame) and m.mode_request == "pose" for m in rig._wire), 3
        )
        switch = next(m for m in rig._wire if isinstance(m, Frame) and m.mode_request == "pose")
    rig.step(" ")
    rig.step()
    return switch


def _assert_take_over_aborted(rig: SessionRig, s: HandoverSession, cancel: int | None) -> None:
    fid = freeze_id(rig)
    reply = s.resume(fid, rig.t)
    assert reply.startswith("Take-over aborted")
    c = s.controller
    assert (c.phase, c.stage, c._then, s.step, s.stream_open) == ("IDLE", None, None, "idle", False)
    assert not c.commander.busy and not c.commander.frozen
    release = [m for m in rig.outbox._items if isinstance(m, Control) and m.release]
    rig.run(0.3)
    sent = [m for m in rig.sent if isinstance(m, Control) and m.release]
    assert sent[-1].release == (fid, cancel) or (release and release[-1].release == (fid, cancel))
    status = rig.status()
    assert status.freeze_id is None and status.mode == "planner"
    if cancel is not None:
        assert status.dropped_seq == cancel
    assert all(c["planner"] for c in rig.commands())  # no POSE command was ever sent


def test_mapped_freeze_during_take_over_aborts_it_on_resume(rig):
    s = rig.engage_and_accept()
    _space_before_switch(rig, s, 20)
    assert s.controller.frozen_stage == "stance" and s.controller._then is not None
    _assert_take_over_aborted(rig, s, s._seq)
    assert s.prepare(rig.t).startswith("prepare_bottle_handover started")  # a new planner token
    rig.until(lambda: rig.status().mode == "pose", 3)


def test_resume_before_switch_aborts_take_over(rig):
    s = rig.engage_and_accept()
    _space_before_switch(rig, s, 10)
    _assert_take_over_aborted(rig, s, s._seq)


def test_resume_before_switch_aborts_by_console_state(rig):
    s = rig.engage_and_accept()
    switch = _space_before_switch(rig, s, None)
    assert switch is not None
    assert s.controller._then is None  # the native controller already cleared it
    assert rig.status().mode == "planner"  # the console has not issued the switch
    _assert_take_over_aborted(rig, s, switch.seq)


# ---- console restarts ---------------------------------------------------------------------------------------


def _in_raise(rig: SessionRig, s: HandoverSession) -> None:
    s.prepare(rig.t)
    rig.until(
        lambda: s.controller.commander.cursor() is not None
        and s.controller.commander.cursor()[0] == "raise"
        and s.controller.commander.cursor()[1] > 30,
        10,
    )


@pytest.mark.parametrize("case", ["before_send", "after_send", "deploy_behind"])
def test_console_restart_rebases_and_recomputes(rig, case):
    s = rig.engage_and_accept()
    _in_raise(rig, s)
    if (
        case == "after_send"
    ):  # the console sends the outstanding frame, its status never reaches the module
        rig.status_on = False
        rig.step()
        rig.status_on = True
    if case == "deploy_behind":  # the deploy missed the last two packets: two slew steps behind
        on_pose = rig.sim.deploy._on_pose
        rig.sim.deploy._on_pose = lambda raw, now: None
        rig.run(2 * TICK)
        rig.sim.deploy._on_pose = on_pose
    lost = [m for m in rig._wire if isinstance(m, Frame)]
    killed = rig.t
    rig.restart_console()
    fid = rig.accept_again()
    assert s.controller.phase == "LOOP_FROZEN" and s.controller.frozen_stage == "raise"
    echo = np.asarray(rig.sim.deploy._pose_token, np.float32)
    if case == "deploy_behind":
        assert np.abs(echo - s.controller.commander.last_token).max() > SLEW  # two steps behind
    resumed = rig.t
    assert s.resume(fid, rig.t).startswith("Resumed: the raise goes on")
    rig.until(lambda: rig.status().freeze_id is None, 2)
    rig.run(0.5)
    assert rig.status().fault is None, rig.console_events
    after = executed_tokens(rig, resumed + TICK / 2)
    moving = after[np.abs(after - echo).max(axis=1) > 1e-6]
    assert len(moving) > 10  # no deadlock: the raise goes on
    assert (
        np.abs(moving[0] - echo).max() <= SLEW
    )  # the first new frame is one slew step from the echo
    assert all(f.console_run == "c2" for f in rig.core.executed)
    for frame in lost:  # the outstanding frame of the dead console is never sent
        token = np.asarray(frame.pose.token, np.float32)
        assert not any(np.array_equal(token, p) for p in executed_tokens(rig, killed))


def test_console_restart_keeps_queued_path(rig):
    s = rig.engage_and_accept()
    _in_raise(rig, s)
    label, index, _ = s.controller.commander.cursor()
    rig.restart_console()
    fid = rig.accept_again()
    s.resume(fid, rig.t)
    rig.until(lambda: rig.status().freeze_id is None, 2)
    rig.step()
    after = s.controller.commander.cursor()
    assert after[0] == label and index < after[1] <= index + 3  # the same path, from the same frame
    rig.until(lambda: s.ready_id is not None, 6)


def test_completed_but_pose_resends_handback(rig):
    s, ready_id = at_ready(rig)
    lower(rig, s, ready_id)
    old = next(m for m in rig._wire if isinstance(m, Frame) and m.mode_request == "planner")
    rig.restart_console()  # dies before it reads the hand-back frame: the deploy stays in POSE
    fid = rig.accept_again()
    assert rig.status().mode == "pose" and s.stream_open
    rig.run(0.3)
    assert not [f for f in rig.frames() if f.seq > old.seq]  # frozen: nothing new before resume
    s.resume(fid, rig.t)
    rig.until(lambda: s.step == "idle", 10)
    again = [f for f in rig.frames() if f.mode_request == "planner" and f.seq > old.seq]
    assert len(again) == 1 and again[0].planner_hold is not None
    assert again[0].planner_hold.feedback_index > old.planner_hold.feedback_index
    assert rig.status().mode == "planner" and not s.stream_open


def test_refused_handback_freeze_then_resume_fresh_hold(rig):
    s, ready_id = at_ready(rig)
    real = s._measure_hold
    calls = [0]

    def first_fails() -> Any:
        calls[0] += 1
        return None if calls[0] == 1 else real()

    s._measure_hold = first_fails  # type: ignore[method-assign]
    lower(rig, s, ready_id)
    rig.until(lambda: s._handback_refused, 2)
    status = rig.status()
    assert status.freeze_cause == "guard" and "hand-back refused" in (status.fault or "")
    assert status.mode == "pose" and s.stream_open
    rig.run(0.5)
    assert not [f for f in rig.frames() if f.mode_request == "planner" and f.planner_hold]
    s.resume(status.freeze_id, rig.t)
    rig.until(lambda: s.step == "idle", 10)
    assert rig.status().mode == "planner"


def _actions_since(rig: SessionRig, since: float) -> list[tuple[float, Any]]:
    return [(t, a) for t, actions in rig.actions if t >= since for a in actions]


@pytest.mark.parametrize("back", [True, False], ids=["back", "never_back"])
def test_stop_before_handback_command_resume_measures_fresh_hold(rig, back):
    s, ready_id = at_ready(rig)
    lower(rig, s, ready_id)
    old = next(m for m in rig._wire if isinstance(m, Frame) and m.mode_request == "planner")
    t0 = rig.t + TICK / 2
    rig.step()  # the console executes the hand-back frame: pose and the first hold
    assert [a[0] for _, a in _actions_since(rig, t0)] == ["pose", "planner"]
    rig.step(" ")  # SPACE in the next tick, before the PLANNER command
    assert not [a for _, a in _actions_since(rig, t0) if a[0] == "mode"]
    fid = freeze_id(rig)
    rig.sim.push_arm(0.1, 0.5)  # the arm is pushed during the stop, then released
    rig.run(1.0)
    assert s.step == "handback" and rig.status().mode == "pose"
    resumed = rig.t
    assert s.resume(fid, rig.t).startswith("The hand-back goes on")
    rig.step()  # the release and the new hand-back frame (a fresh hold) go out
    new = next(f for f in rig.frames() if f.seq > old.seq)
    assert new.mode_request == "planner" and new.planner_hold is not None
    assert (
        new.planner_hold.feedback_index > old.planner_hold.feedback_index
    )  # measured after the stop
    pushed = rig.t
    rig.sim.push_arm(
        0.1, 3.0 if back else 60.0
    )  # the arm is pushed again before the console uses it
    rig.until(
        lambda: rig.status().dropped_seq == old.seq, 0.2
    )  # cancelled; the next frame is unblocked
    if back:
        rig.until(lambda: rig.status().mode == "planner", 12)
        command = next(t for t, a in _actions_since(rig, resumed) if a == ("mode", True))
        assert command >= pushed + 3.0 - TICK  # the command waited until the arm was back
        first_new_hold = next(
            t
            for t, a in _actions_since(rig, resumed)
            if a[0] == "planner" and a[2] == new.planner_hold
        )
        assert first_new_hold < command  # hold before command
        rig.until(lambda: s.step == "idle", 2)
    else:
        # The old hold leaves the history after 5 s; the new one was measured before the push and disagrees with
        # the joints measured now: it is not sent (Codex branch review 1, finding 8), the hand-back is refused.
        rig.until(lambda: rig.status().fault is not None, 20)
        assert "hold disagrees" in rig.status().fault and rig.status().mode == "pose"
        assert not [
            a
            for _, a in _actions_since(rig, resumed)
            if a[0] == "planner" and a[2] == new.planner_hold
        ]
        assert not [a for _, a in _actions_since(rig, resumed) if a == ("mode", True)]
        rig.run(1.5)
        assert rig.status().accepted == rig.run_id and s.dead is None  # not retired during the wait
        assert not rig.sim.deploy.stopped


def test_stream_closed_only_after_confirmed_planner(tmp_path):
    rig = SessionRig(tmp_path, deploy={"planner_init_s": 1.5})
    rig.torque(*LOADED)
    try:
        s, ready_id = at_ready(rig)
        lower(rig, s, ready_id)
        rig.run(1.0)  # the planner initializes for 1.5 s
        assert s.controller.phase == "COMPLETED" and s.stream_open
        assert rig.status().mode == "pending_planner"
        rig.until(lambda: not s.stream_open, 3)
        assert rig.status().mode == "planner"
    finally:
        if rig.session is not None:
            rig.session.close(rig.t, flush_s=10)


def test_retired_session_ends(rig):
    s, _ = at_ready(rig)
    rig.sim.deploy.restart()  # silent until the next engage: the module freezes on stale feedback
    rig.run(3.2)
    assert s.controller.phase == "LOOP_FROZEN" and s.dead is None
    rig.step("e")
    rig.step("e")
    rig.step(words=("restarted",))  # the engage retires the session
    rig.run(0.5)
    assert s.dead is not None and rig.status().accepted is None
    assert not s.stream_open and s.tick(rig.t, rig.status()) is None


# ---- sends, timer, pace ----------------------------------------------------------------------------------------


def test_failed_send_retried_in_order(rig):
    s, _ = at_ready(rig)
    rig.send_ok = lambda msg: False
    rig.run(0.3)
    kept = len(rig.outbox)
    assert kept >= 2  # the outstanding frame and keepalives are kept
    rig.send_ok = lambda msg: True
    rig.run(0.5)
    assert len(rig.outbox) == 0
    seqs = [f.seq for f in rig.frames()]
    assert seqs == list(range(seqs[0], seqs[0] + len(seqs)))  # each frame once, in order
    executed = [f.seq for f in rig.core.executed]
    assert executed == sorted(executed)
    assert rig.status().fault is None and rig.status().accepted == rig.run_id


def test_outbox_keeps_order_after_a_failed_send():
    box, out, fail = Outbox(), [], [True]
    for i in range(5):
        box.put(Control("c", "m", trial_started=i))
    box.put(Control("c", "m", stop_request=True), front=True)
    assert box.flush(lambda m, go: not fail[0] and not out.append(m)) == 0 and len(box) == 6
    fail[0] = False
    assert box.flush(lambda m, go: not out.append(m)) == 6
    assert out[0].stop_request and [m.trial_started for m in out[1:]] == [0, 1, 2, 3, 4]


def test_timer_ticks_without_status(rig):
    s, _ = at_ready(rig)
    rig.status_on = False  # the console's status stops reaching the module
    start = len(rig.sent)
    rig.run(0.4)
    assert s.controller.phase == "LOOP_HOLD"  # not yet 0.5 s
    rig.run(0.6)
    assert s.controller.phase == "LOOP_FROZEN" and s.controller.reason == "console status lost"
    keepalives = [m for m in rig.sent[start:] if isinstance(m, Control) and m.keepalive]
    hellos = [m for m in rig.sent[start:] if isinstance(m, Hello)]
    assert len(keepalives) >= 2 and len(hellos) >= 2  # the 20 ms timer runs without any status
    assert hellos[-1].snapshot is not None and hellos[-1].snapshot.phase == "LOOP_FROZEN"


def test_frames_continue_during_3s_vlm_and_10s_prewarm(tmp_path):
    gate = threading.Event()
    rig = SessionRig(
        tmp_path,
        executor=lambda name: InlineExecutor() if name == "handover-io" else ThreadPoolExecutor(1),
    )
    real_vlm = rig._vlm

    def slow_vlm(system: str, content: list[Any]) -> str:
        gate.wait(10)
        return real_vlm(system, content)

    rig.monitor.vlm_call = slow_vlm
    rig.torque(*LOADED)
    try:
        s = rig.engage_and_accept()
        ready_id = rig.ready()
        s.start(1, ready_id, rig.t)

        def one_frame_per_tick(seconds: float) -> None:
            for _ in range(round(seconds / TICK)):
                before = rig.status().executed_seq
                rig.step()
                assert rig.status().executed_seq == before + 1

        one_frame_per_tick(3.0)  # the VLM call takes 3 s (it waits on the gate)
        assert s._cs == "rearm"
        gate.set()
        rig.until(lambda: s.step == "count" and s._cs == "await", 15)
        s.confirm(f"run1-t{s._trial}", rig.t + 2)  # too early anyway; the hold continues
        rig.run(1.0)
        s.confirm(f"run1-t{s._trial}", rig.t)
        rig.until(lambda: s.step == "ready", 5)
        rig.policy.prewarm_gate = threading.Event()
        s.policy_ready = False  # a warm-up again, as at startup: it blocks for 10 s
        one_frame_per_tick(10.0)
        assert rig.policy.prewarms >= 2 and not s.policy_ready
        rig.policy.prewarm_gate.set()
    finally:
        gate.set()
        if rig.policy.prewarm_gate is not None:
            rig.policy.prewarm_gate.set()
        if rig.session is not None:
            rig.session.close(rig.t, flush_s=10)


def test_trials_written_to_console_session_dir(rig):
    rig.step("e")
    rig.until(lambda: rig.status().mode == "planner", 5)
    rig.until(lambda: bool(rig.status().waiting), 2)
    rig.step("a")
    s = rig.build()
    s.session_dir = rig.tmp / "not_the_console_dir"  # the console's status names its own folder
    s._console_run = None
    s._accepted = False
    rig.until(lambda: s.policy_ready, 2)
    ready_id = rig.ready()
    s.start(1, ready_id, rig.t)
    to_await(rig, s)
    take(rig, s)
    rig.until(lambda: s.step == "ready", 5)
    assert TrialWriter.flush(10)
    assert s.session_dir == Path(rig.status().session_dir) == rig.session_dir
    assert (rig.session_dir / "trial_000.npz").exists() and (
        rig.session_dir / "manifest_module.json"
    ).exists()
    assert not (rig.tmp / "not_the_console_dir").exists()


# ---- mapped native tests (test_loop_control.py harness tests, test_loop_integration.py) ------------------------------


def test_mapped_lease_expiry_in_loop_freezes_and_allows_reclaim(rig):
    s = rig.engage_and_accept()
    s.prepare(rig.t)
    rig.until(lambda: s.step == "raise", 4)
    rig.restart_console()
    assert s.controller.phase == "LOOP_FROZEN" and s.controller.reason == "console status lost"
    fid = rig.accept_again()  # the reclaim: the same run, accepted again
    assert s.controller.phase == "LOOP_FROZEN"
    s.resume(fid, rig.t)
    rig.until(lambda: s.ready_id is not None, 6)


def test_mapped_telemetry_restart_in_loop_freezes_and_retires_owner(rig):
    s = rig.engage_and_accept()
    s.prepare(rig.t)
    rig.until(lambda: s.controller.stage == "stance", 2)
    assert rig.last_fb is not None
    s.feedback({**rig.last_fb, "index": 2}, b"", rig.t)  # the index went back: the deploy restarted
    assert s.controller.phase == "LOOP_FROZEN" and "deploy restarted" in s.controller.reason
    assert s.dead is not None and s.tick(rig.t, rig.status()) is None


def test_mapped_loop_methods_rejected_outside_their_phase(rig):
    s = rig.engage_and_accept()
    assert "not at READY" in s.start(1, "run1-r1", rig.t)
    assert "not at READY" in s.finish("run1-r1", rig.t)
    assert "Nothing is frozen" in s.resume("c1-f1", rig.t)
    assert "No trial waits" in s.confirm("run1-t0", rig.t)
    s.prepare(rig.t)
    assert "already running" in s.prepare(rig.t)
    assert "not at READY" in s.start(1, "run1-r1", rig.t)
    assert s.controller.phase.startswith("LOOP_")


def test_mapped_override_after_loop_completes_before_hc_tick_takes_the_normal_path(rig):
    s, ready_id = at_ready(rig)
    lower(rig, s, ready_id)
    rig.step()
    assert rig.status().mode in ("pending_planner", "pose")
    s.request_stop(
        rig.t
    )  # a stop between COMPLETED and the confirmed PLANNER: no error, no freeze of the loop
    rig.step()
    rig.step()
    assert s.controller.phase == "COMPLETED" and s.controller.reason is None
    s.resume(freeze_id(rig), rig.t)
    rig.until(lambda: s.step == "idle", 10)
    assert s.prepare(rig.t).startswith(
        "prepare_bottle_handover started"
    )  # take-over from COMPLETED


def test_mapped_take_over_refuses_unless_the_served_model_is_the_checkpoint(rig):
    rig.policy.served_model = CHECKPOINT + "/"
    s = rig.engage_and_accept()
    assert s.prepare(rig.t).startswith("prepare_bottle_handover started")
    assert s.controller.model == CHECKPOINT + "/"  # each trial records the served model


def test_mapped_os_error_in_a_loop_call_is_an_invalid_request(rig):
    s, ready_id = at_ready(rig)
    rig.session_dir.chmod(0o500)
    try:
        s.start(1, ready_id, rig.t)
        rig.until(lambda: s.step == "ready", 5)
    finally:
        rig.session_dir.chmod(0o700)
    assert any("reservation failed" in e and "Permission denied" in e for e in rig.events)
    assert s.controller.stage == "ready" and s._trial is None


def test_mapped_lease_expiry_in_await_take_freezes_and_rpc_to_ready(rig):
    s, ready_id = at_ready(rig)
    s.start(1, ready_id, rig.t)
    to_await(rig, s)
    rig.restart_console()
    assert (
        s.controller.frozen_stage == "await_take" and s.controller.reason == "console status lost"
    )
    assert "No trial waits" in s.confirm("run1-t0", rig.t)
    fid = rig.accept_again()
    assert s.resume(fid, rig.t).startswith("Resumed: the arm goes to READY")
    rig.until(lambda: s.step == "ready", 3)


def test_mapped_take_detected_in_await_take_and_reset_between_trials(rig):
    s, ready_id = at_ready(rig)
    s.start(2, ready_id, rig.t)
    for trial in (0, 1):
        to_await(rig, s)
        assert s._trial == trial
        rig.run(3.0)  # the loaded hold: no take
        assert s.controller.take_detected is False and s._cs == "await"
        rig.torque(*TAKEN)
        rig.run(0.98)
        assert not s.controller.take_detected
        rig.until(lambda: s._cs != "await", 0.2)
        rig.torque(*LOADED)
        assert s.controller.take_detected is False  # reset by to_ready
    rig.until(lambda: s.step == "ready", 5)


def test_mapped_loop_phases_publish_every_tick(rig):
    s, ready_id = at_ready(rig)
    s.start(2, ready_id, rig.t)
    for _ in range(2):
        to_await(rig, s)
        take(rig, s)
    rig.until(lambda: s.step == "ready", 5)
    lower(rig, s, s.ready_id)
    rig.until(lambda: s.step == "idle", 5)
    driven = [
        (a.executed_seq, b.executed_seq)
        for a, b in pairwise(rig.statuses)
        if a.mode == b.mode == "pose"
        and a.freeze_id is None
        and b.freeze_id is None
        and a.executed_seq is not None
    ]
    misses = [i for i, (x, y) in enumerate(driven) if y != x + 1]
    assert len(driven) > 1000 and len(misses) <= len(driven) // 100
    assert not any(b - a == 1 for a, b in pairwise(misses))  # never two in a row
    per_tick = [sum(1 for a in actions if a[0] == "pose") for _, actions in rig.actions]
    assert max(per_tick) == 1  # one pose packet per console tick


def test_mapped_first_chunk_bootstrap_through_inference_queue(rig):
    s, ready_id = at_ready(rig)
    s.start(1, ready_id, rig.t)
    rig.until(lambda: s.controller.stage == "first_chunk", 10)
    assert len(rig.policy.requests) == 1  # asked once, when the hold rest ended
    rig.step()
    assert s.controller.stage == "blend_in"  # delivered: the blend in starts on the next frame


def test_mapped_slow_trial_write_does_not_stall_ticks(rig, monkeypatch):
    release = threading.Event()
    original = loop_records._save_npz

    def slow_save(path: Path, compress: bool = True, **arrays: Any) -> None:
        if path.name == "trial_000.npz":
            release.wait(10)
        original(path, compress, **arrays)

    monkeypatch.setattr(loop_records, "_save_npz", slow_save)
    s, ready_id = at_ready(rig)
    s.start(1, ready_id, rig.t)
    try:
        to_await(rig, s)
        for _ in range(100):  # the trial file is being written: frames go on every tick
            before = rig.status().executed_seq
            rig.step()
            assert rig.status().executed_seq == before + 1
        assert not (rig.session_dir / "trial_000.npz").exists()
    finally:
        release.set()
    assert TrialWriter.flush(10) and (rig.session_dir / "trial_000.npz").exists()


def test_mapped_loop_trial_uses_anchoring(rig):
    s, ready_id = at_ready(rig)
    s.start(1, ready_id, rig.t)
    to_await(rig, s)
    tokens = executed_tokens(rig)
    assert (
        np.abs(np.diff(tokens, axis=0)).max() <= SLEW
    )  # replans continue from the token sent before


def test_mapped_failed_inference_in_loop(rig):
    rig.policy.rows = lambda n: None  # the first chunk fails: freeze
    s, ready_id = at_ready(rig)
    s.start(1, ready_id, rig.t)
    rig.until(lambda: s.controller.phase == "LOOP_FROZEN", 10)
    assert s.controller.frozen_stage == "first_chunk"
    assert s.controller.reason == "first chunk inference failed"
    rig.step()
    assert rig.status().freeze_cause == "guard"
    rig.until(lambda: s.policy_ready, 5)  # the freeze cleared it: a new warm-up must answer first
    s.resume(freeze_id(rig), rig.t)
    rig.until(lambda: s.step == "ready", 3)
    rig.policy.rows = (
        lambda n: handover_rows(0) if n == 0 else None
    )  # replans fail: chunk age ends it
    s.start(1, s.ready_id, rig.t)
    to_await(rig, s)
    assert s.controller.trial_end_reason == "no valid chunk for 1 s"


def test_mapped_shutdown_flushes_trial_writer_and_reports_errors(rig, monkeypatch):
    def broken_save(path: Path, compress: bool = True, **arrays: Any) -> None:
        raise OSError("disk full")

    monkeypatch.setattr(TrialWriter, "errors", [])
    s, ready_id = at_ready(rig)
    s.start(1, ready_id, rig.t)
    rig.until(lambda: s.controller.stage == "episode", 10)
    monkeypatch.setattr(loop_records, "_save_npz", broken_save)
    s.close(rig.t, "dimos stop", flush_s=10)
    rig.session = None
    assert s.controller.trial_end_reason == "dimos stop"
    assert any("disk full" in str(e) for e in TrialWriter.errors)
    assert s.tick(rig.t, rig.status()) is None  # no frame after the end


def test_mapped_no_loop_tick_after_session_end(rig, monkeypatch):
    s, ready_id = at_ready(rig)
    lower(rig, s, ready_id)
    rig.until(lambda: s.step == "idle", 5)
    ticks = [0]
    original = type(s.controller).tick

    def counting(self: Any, *args: Any) -> Any:
        ticks[0] += 1
        return original(self, *args)

    monkeypatch.setattr(type(s.controller), "tick", counting)
    frames = len(rig.frames())
    rig.run(1.0)
    assert ticks[0] == 0 and len(rig.frames()) == frames
    holds = [a for _, a in _actions_since(rig, rig.t - 0.9) if a[0] == "planner"]
    assert holds and not [a for _, a in _actions_since(rig, rig.t - 0.9) if a[0] == "pose"]


def test_handback_pose_and_ready_hands_unchanged(rig):
    """The hand-back frame carries the last blend tick (the planner token, hands 0) with the measured hold."""
    s, ready_id = at_ready(rig)
    lower(rig, s, ready_id)
    frame = next(m for m in rig._wire if isinstance(m, Frame) and m.mode_request == "planner")
    assert frame.pose == PosePacket(tuple(frame.snapshot.planner), (0.0,) * 14)
    assert READY.token.shape == (64,)


def test_dropped_seq_unblocks_next_frame(rig):
    """A frame the release cancels is acknowledged as dropped_seq; the module sends the next frame at once."""
    s, ready_id = at_ready(rig)
    lower(rig, s, ready_id)
    old = next(m for m in rig._wire if isinstance(m, Frame) and m.mode_request == "planner")
    rig.step(" ")  # SPACE in the tick the hand-back frame arrives: it waits, unsent
    fid = freeze_id(rig)
    rig.run(0.2)
    assert rig.status().executed_seq != old.seq and s._outstanding == old.seq
    s.resume(fid, rig.t)
    rig.until(lambda: rig.status().dropped_seq == old.seq, 0.2)
    assert s._outstanding == old.seq + 1  # computed in the tick that read the release's status
    assert [f.seq for f in rig.frames()][-1] == old.seq + 1
    rig.until(lambda: s.step == "idle", 5)


# ---- Codex branch review 1 (2026-12-22) -----------------------------------------------------------------------------


def test_guard_freeze_while_the_pose_switch_is_pending_keeps_the_slew(rig):
    """Finding 1: the planner token moves 0.125 after the capture; one incompatible feedback message freezes the module
    while the switch is pending. The guard frame after the confirmation and every packet after the resume are within
    one slew step of the packet before."""
    s = rig.engage_and_accept()
    d = rig.sim.deploy
    assert s.prepare(rig.t).startswith("prepare_bottle_handover started")
    rig.run(0.2)
    d.planner_token = d.planner_token + 0.0625  # after the capture, before the switch
    d._drop_commands = 6
    rig.until(lambda: rig.status().mode == "pending_pose", 3)
    d.planner_token = d.planner_token + 0.0625  # again, while the switch is pending
    rig.step()
    d.hand_valid = False
    rig.step()
    d.hand_valid = True
    assert s.controller.phase == "LOOP_FROZEN" and rig.status().mode == "pending_pose"
    rig.until(lambda: rig.status().mode == "pose", 3)
    since = rig.t
    rig.until(lambda: rig.status().freeze_cause == "guard", 1)
    rig.run(0.2)
    assert s.resume(freeze_id(rig), rig.t).startswith("Resumed")
    rig.until(lambda: s.ready_id is not None, 15)
    tokens = executed_tokens(rig, since)
    assert np.abs(tokens[0] - np.asarray(d.planner_token, np.float32)).max() <= 1e-6
    assert np.abs(np.diff(tokens, axis=0)).max() <= SLEW
    assert rig.status().fault is None


def test_refused_frame_rebases_on_resume(rig):
    """Finding 9: a frame the console refuses for its slew is never sent; on resume the module rebases on the console's
    last packet, so the next frame is one slew step from what the deploy holds and the raise goes on."""
    s = rig.engage_and_accept()
    assert s.prepare(rig.t).startswith("prepare_bottle_handover started")
    rig.until(lambda: s.step == "raise", 5)
    rig.run(0.5)
    c = s.controller.commander
    c.rebase(
        c.last_token + 0.2, c.last_hands
    )  # a module fault: its next frame is far from the last packet sent
    since = rig.t
    rig.until(lambda: rig.status().freeze_cause == "guard", 1)
    assert "slew" in rig.status().fault and rig.status().dropped_seq is not None
    rig.run(0.2)
    assert s.resume(freeze_id(rig), rig.t).startswith("Resumed")
    rig.until(lambda: s.ready_id is not None, 15)
    assert np.abs(np.diff(executed_tokens(rig, since), axis=0)).max() <= SLEW
    assert rig.status().fault is None


def test_close_again_after_a_retire(tmp_path):
    """Finding 12: the module retires a session with `close(wait=False)` and closes it again at its own stop."""
    rig = SessionRig(tmp_path, executor=lambda name: ThreadPoolExecutor(1, thread_name_prefix=name))
    s = rig.engage_and_accept()
    s.close(rig.t, "retired", flush_s=0, wait=False)
    s.close(rig.t, "retired", flush_s=1)  # RuntimeError: cannot schedule new futures after shutdown
    assert s.dead == "retired"


def test_stop_that_cannot_be_applied_says_so(rig):
    """Finding 10: the console drops the stop of a session it does not hold (retired, or not accepted again): the
    reply names the SPACE key and does not say the stop was sent."""
    s, _ = at_ready(rig)
    rig.restart_console()
    rig.run(0.2)  # the new console has not accepted this run
    reply = s.request_stop(rig.t)
    assert "Stop sent" not in reply and "NOT applied" in reply and "SPACE" in reply
    assert not any(isinstance(m, Control) and m.stop_request for m in rig.sent)
    s._die(rig.t, "retired")
    reply = s.request_stop(rig.t)
    assert "Stop sent" not in reply and "NOT applied" in reply and "SPACE" in reply


# ---- Codex branch review 2 (2026-12-22) -----------------------------------------------------------------------------


def test_second_stop_does_not_resurrect_the_cancelled_switch_frame(rig):
    """Finding 1: SPACE holds the take-over's switch frame; resume aborts the take-over and cancels the frame; a second
    SPACE voids that release (and its cancellation). The resume of the newest freeze still cancels the frame: the
    console never issues POSE for a module that is idle."""
    s = rig.engage_and_accept()
    assert s.prepare(rig.t).startswith("prepare_bottle_handover started")
    rig.until(lambda: any(isinstance(m, Frame) and m.mode_request == "pose" for m in rig._wire), 5)
    switch = next(m for m in rig._wire if isinstance(m, Frame) and m.mode_request == "pose")
    rig.step(" ")  # SPACE in the tick the switch frame arrives: it waits
    assert rig.status().mode == "planner"
    rig.step()
    first = freeze_id(rig)
    assert s.resume(first, rig.t).startswith("Take-over aborted")
    rig.step()  # the release (with the cancellation) is on the wire
    rig.step(" ")  # the second SPACE in the tick it arrives: the release names an old freeze
    rig.step()
    second = freeze_id(rig)
    assert second != first and rig.status().dropped_seq != switch.seq
    assert s.resume(second, rig.t) == "Resumed."
    rig.run(1.0)
    status = rig.status()
    assert status.freeze_id is None and status.mode == "planner"
    assert status.dropped_seq == switch.seq and s.controller.phase == "IDLE"
    assert not [c for c in rig.commands() if not c["planner"]]


def test_second_stop_does_not_resurrect_the_cancelled_handback_frame(rig):
    """Finding 1, hand-back: the same with the hand-back frame: after the voided release the old frame (and its old
    hold) is never executed; the hand-back goes on with a frame measured after the last resume."""
    s, ready_id = at_ready(rig)
    lower(rig, s, ready_id)
    old = next(m for m in rig._wire if isinstance(m, Frame) and m.mode_request == "planner")
    rig.step()  # the console executes the hand-back frame: pose and the first hold
    rig.step(" ")  # SPACE before the PLANNER command: the frame waits again
    first = freeze_id(rig)
    assert s.resume(first, rig.t).startswith("The hand-back goes on")
    rig.step()
    rig.step(" ")  # the release arrives after the second SPACE
    rig.step()
    second = freeze_id(rig)
    assert second != first
    assert s.resume(second, rig.t).startswith("The hand-back goes on")
    resumed = rig.t
    rig.until(lambda: rig.status().mode == "planner", 12)
    assert old.seq not in [f.seq for f in rig.core.executed]
    holds = [a[2] for _, a in _actions_since(rig, resumed) if a[0] == "planner"]
    assert holds and old.planner_hold not in holds
    rig.until(lambda: s.step == "idle", 2)


def test_stop_reply_does_not_say_the_robot_holds_before_the_console_confirms(rig):
    """Finding 2b: the stop is on its way; the reply says so and names the SPACE key."""
    s, _ = at_ready(rig)
    reply = s.request_stop(rig.t)
    assert reply.startswith("Stop sent") and "not confirmed" in reply and "SPACE" in reply
    assert "the robot holds" not in reply


def test_live_module_sees_its_retirement_after_a_console_stall(rig):
    """Finding 6: the console stalls for 1.5 s. The module loses the status after 0.5 s and is no longer "accepted"
    when the console returns and retires its run: it still ends this session (the module then renews its run id)."""
    s, _ = at_ready(rig)
    rig.console_on = False
    send, rig._send = (
        rig._send,
        lambda msg, go=None: True,
    )  # the console's socket still takes the messages; it reads later
    rig.run(1.5)
    rig._send = send
    assert s.dead is None and not s._accepted
    rig.console_on = True
    rig.run(0.2)
    assert rig.status().accepted is None and rig.status().recovery
    assert s.dead is not None and "retired" in s.dead


def test_refused_handback_frame_rebases_on_resume(rig):
    """Finding 7: the console refuses the hand-back frame for its slew (the module's token is 0.125 from the last
    packet sent). After resume the next hand-back frame starts from the console's last packet: not refused again."""
    s, ready_id = at_ready(rig)
    lower(rig, s, ready_id)
    c = s.controller.commander
    c.rebase(c.last_token + 0.125, c.last_hands)  # a module fault: its token is off the path
    n = next(
        n for n, m in enumerate(rig._wire) if isinstance(m, Frame) and m.mode_request == "planner"
    )
    off = PosePacket(tuple(float(v) for v in c.last_token), rig._wire[n].pose.hands)
    rig._wire[n] = replace(rig._wire[n], pose=off)
    rig.until(lambda: rig.status().fault is not None, 1)
    assert "slew" in rig.status().fault
    rig.run(0.2)
    assert s.resume(freeze_id(rig), rig.t).startswith("The hand-back goes on")
    rig.until(lambda: rig.status().mode == "planner", 12)
    assert rig.status().fault is None


# ---- Codex branch review 3 (2026-12-22) -----------------------------------------------------------------------------


def test_two_console_restarts_in_a_row_with_the_arm_raised(rig):
    """Finding B: the console restarts, and restarts again before the operator pressed `a`. The module is alive and
    the arm is at READY. `a` on the third console accepts the same run; resume and finish lower the arm."""
    s, _ = at_ready(rig)
    rig.restart_console("c2")
    rig.run(1.0)  # the second console runs (and saves its state) without an acceptance
    rig.restart_console("c3")
    fid = rig.accept_again()
    assert rig.status().accepted == rig.run_id and s.dead is None
    assert s.resume(fid, rig.t).startswith("Resumed")
    rig.until(lambda: s.ready_id is not None, 10)
    assert s.finish(s.ready_id, rig.t).startswith("Lowering")
    rig.until(lambda: s.step == "idle", 30)
    assert rig.status().mode == "planner"


def test_session_pins_the_checkpoint_in_the_policy_worker(rig):
    """Finding C: the checkpoint that `prepare` checks is the one the worker accepts actions from."""
    s = rig.engage_and_accept()
    assert (
        rig.policy.pinned == CHECKPOINT
    )  # from the start (review 4): the warm-up validates against it too
    assert s.prepare(rig.t).startswith("prepare_bottle_handover started")


def test_refused_guard_resume_names_the_way_down_and_the_way_works(rig):
    """Review 3, the adversarial pass: the arm is at READY, the camera is dead, a guard freeze is latched. `resume`
    is refused for as long as the camera is dead, so the module cannot lower the arm. The reply names the way down
    (stop the DimOS program), and that way works: the console lowers the arm after the module is gone."""
    s, _ = at_ready(rig)
    rig.camera_on = False
    rig.core._fault_now("test")  # any guard freeze
    rig.run(1.0)
    reply = s.resume(rig.status().freeze_id, rig.t)
    assert "cause is not gone" in reply and "stop the DimOS program" in reply
    s.close(rig.t, "dimos stop")
    rig.session, rig.send_ok = None, lambda msg: False  # the program is gone: no message
    rig.until(lambda: rig.core.status().recovery, 3)
    rig.step("l")
    rig.until(lambda: rig.core.status().mode == "planner", 60)


# ---- Codex branch review 4 (2026-12-22) -----------------------------------------------------------------------------


def test_take_over_resume_is_refused_while_the_console_mode_is_unknown(rig):
    """Finding 3: the console restarts right after the POSE switch; the feedback is incompatible through its window,
    so the restarted console does not know the mode. `resume` does not decide (no abort to IDLE); with the mode known
    (POSE) the same resume goes on and the arm rises."""
    s = rig.engage_and_accept()
    assert s.prepare(rig.t).startswith("prepare_bottle_handover started")
    rig.until(lambda: rig.status().mode in ("pending_pose", "pose"), 5)
    rig.sim.deploy.hand_valid = False
    rig.restart_console("c2")
    fid = rig.accept_again()
    assert rig.status().mode == "none"
    reply = s.resume(fid, rig.t)
    assert "mode" in reply and reply.endswith("Nothing done.") and s.step == "take_over"
    rig.sim.deploy.hand_valid = True
    rig.until(lambda: rig.status().mode == "pose", 5)
    assert s.resume(rig.status().freeze_id, rig.t).startswith("Resumed")
    rig.until(lambda: s.ready_id is not None, 20)


def test_checkpoint_mismatch_clears_policy_ready_until_it_is_validated_again(rig):
    """Finding 4: the server serves another checkpoint: `policy_ready` goes false, a guard freeze is not released,
    and the warm-up runs again by itself. With the right checkpoint back, readiness returns and resume works."""
    s, _ = at_ready(rig)
    rig.core._fault_now("test")  # any guard freeze
    rig.policy.served_model = "/models/other"
    rig.run(0.2)
    assert not s.policy_ready
    reply = s.resume(rig.status().freeze_id, rig.t)
    assert "cause is not gone" in reply and "/models/other" in reply
    before = rig.policy.prewarms
    rig.run(4.5)
    assert (
        rig.policy.prewarms > before and not s.policy_ready
    )  # validated again, still the wrong checkpoint
    rig.policy.served_model = CHECKPOINT
    rig.until(lambda: s.policy_ready, 5)
    assert s.resume(rig.status().freeze_id, rig.t).startswith("Resumed")


def test_prepare_never_passes_on_a_wrong_checkpoint_and_sees_the_right_one_later(rig):
    """Finding 4: before the first prepare the server serves another checkpoint: not ready, prepare refused with the
    two identities. The right checkpoint is started: the next warm-up sees it and prepare starts."""
    rig.policy.served_model = "/models/other"
    s = rig.engage_and_accept(wait_policy=False)
    rig.run(1.0)
    reply = s.prepare(rig.t)
    assert "/models/other" in reply and reply.endswith("Nothing started.") and not s.policy_ready
    rig.policy.served_model = CHECKPOINT
    rig.until(lambda: s.policy_ready, 5)
    assert s.prepare(rig.t).startswith("prepare_bottle_handover started")


def test_retirement_named_by_another_console_run_ends_the_session(rig):
    """Finding 5: the session never saw its acceptance by the restarted console (it still knows the old console
    run). The new console's status names this run as retired: the session ends, so the module takes a new run."""
    s, _ = at_ready(rig)
    status = replace(rig.status(), console_run="c2", accepted=None, retired=[rig.run_id])
    s.tick(rig.t + 0.02, status)
    assert s.dead is not None and "retired" in s.dead


def test_start_is_refused_while_the_policy_is_not_ready(rig):
    """Review 4, the state table: at READY the server is found to serve another checkpoint (a status probe sees
    it). No trial starts on it."""
    s, ready_id = at_ready(rig)
    rig.policy.served_model = "/models/other"
    rig.run(0.1)
    reply = s.start(1, ready_id, rig.t)
    assert "/models/other" in reply and reply.endswith("Nothing started.") and s.step == "ready"


# ---- Codex branch review 5 ----------------------------------------------------------------------------------------


def test_policy_failure_freeze_clears_policy_ready_until_validated_again(rig):
    """Review 5, finding 2: the first inference fails after a good warm-up. The freeze clears `policy_ready`; the
    resume is refused while the server does not answer a new warm-up, and works after a matching one."""
    rig.policy.rows = lambda n: None
    s, ready_id = at_ready(rig)
    rig.policy.prewarm_ok = False  # the server is gone
    s.start(1, ready_id, rig.t)
    rig.until(lambda: s.controller.phase == "LOOP_FROZEN", 10)
    rig.until(lambda: rig.status().freeze_cause == "guard", 1)
    assert not s.policy_ready
    reply = s.resume(freeze_id(rig), rig.t)
    assert "cause is not gone" in reply and "policy not ready" in reply
    rig.policy.prewarm_ok = True
    rig.until(lambda: s.policy_ready, 5)
    assert s.resume(freeze_id(rig), rig.t).startswith("Resumed")


def test_start_and_resume_read_the_served_identity_at_the_command(rig):
    """Review 5, finding 2: the worker learns of another checkpoint between two ticks. A `start` and a guard
    `resume` that run before the next tick are refused."""
    s, ready_id = at_ready(rig)
    rig.policy.served_model = "/models/other"  # no tick since
    reply = s.start(1, ready_id, rig.t)
    assert "/models/other" in reply and reply.endswith("Nothing started.") and s.step == "ready"
    rig.policy.served_model = CHECKPOINT
    rig.until(lambda: s.policy_ready, 5)
    rig.core._fault_now("test")  # any guard freeze
    rig.run(0.1)
    assert s.policy_ready
    rig.policy.served_model = "/models/other"  # no tick since
    reply = s.resume(freeze_id(rig), rig.t)
    assert "cause is not gone" in reply and "/models/other" in reply


@pytest.mark.parametrize("age, used", [(0.9, True), (1.0, False)])
def test_policy_result_is_not_used_when_its_camera_frame_is_older_than_1_s(rig, age, used):
    """Review 5, finding 3: the age of the observation is judged when the result is taken: a chunk whose camera frame
    is then older than 1 s is a failed inference (the first chunk: freeze), also when the newest frame is fresh."""
    s, ready_id = at_ready(rig)
    rig.policy.observation_age = age  # the result is taken one tick (0.02 s) after the request
    s.start(1, ready_id, rig.t)
    rig.until(lambda: s.controller.stage in ("blend_in", "frozen"), 10)
    assert (s.controller.stage == "blend_in") is used
    if not used:
        assert s.controller.reason == "first chunk inference failed"
        assert any("camera frame" in e and "old" in e for e in rig.events)


# ---- Codex branch review 6 ----------------------------------------------------------------------------------------


@pytest.mark.parametrize("age", [0.979, 0.99])  # taken one tick later: 0.999 s and 1.010 s
def test_wrong_checkpoint_in_the_episode_freezes_at_any_observation_age(rig, age):
    """Review 6, finding 1: in the episode the server changes to another checkpoint. The worker's invalid result
    (no rows) reaches the controller also when its camera frame is older than 1 s: guard freeze, naming the
    checkpoint. The age check is for usable chunks only."""
    s, ready_id = at_ready(rig)
    s.start(1, ready_id, rig.t)
    rig.until(lambda: s.controller.stage == "episode", 20)
    wrong = "the policy server serves '/models/other', not the checkpoint"
    rig.policy.rows = lambda n: np.empty(
        (0, 78), np.float32
    )  # what the worker gives for another checkpoint
    rig.policy.served_model, rig.policy.last_error = "/models/other", wrong
    rig.policy.observation_age = age
    rig.until(lambda: s.controller.phase == "LOOP_FROZEN", 2)
    assert s.controller.reason == "invalid policy result"
    rig.until(lambda: rig.status().freeze_cause == "guard", 1)
    assert any("/models/other" in e for e in rig.console_events) and not s.policy_ready


# ---- Codex branch review 7 ----------------------------------------------------------------------------------------


def test_observation_age_uses_the_clock_when_the_result_is_taken(rig):
    """Review 7, finding 3: the camera frame is 0.997 s old at the start of the control tick and 1.009 s old when
    the result is taken (12 ms of work before it). It is not used."""
    s, ready_id = at_ready(rig)
    s._clock = lambda: rig.t + 0.012
    rig.policy.observation_age = 0.977  # taken one tick (0.02 s) after the request
    s.start(1, ready_id, rig.t)
    rig.until(lambda: s.controller.stage in ("blend_in", "frozen"), 10)
    assert s.controller.stage == "frozen" and s.controller.reason == "first chunk inference failed"


# ---- Codex branch review 8 ----------------------------------------------------------------------------------------


@pytest.mark.parametrize("served", [123, ["x"], {"a": 1}, None, ""])
def test_identity_that_is_no_text_is_another_checkpoint_not_an_exception(rig, served):
    """Review 8, finding 3: the worker's identity is not a text. The session's comparison does not raise: the
    policy is not ready, and start is refused."""
    s, ready_id = at_ready(rig)
    rig.policy.served_model = served
    rig.run(0.1)
    assert not s.policy_ready
    assert s.start(1, ready_id, rig.t).endswith("Nothing started.")


class _Socket:
    def __init__(self) -> None:
        self.sent: list[bytes] = []
        self.full = False

    def send(self, data: bytes, flags: int = 0) -> None:
        if self.full:
            raise zmq.Again()
        self.sent.append(data)


@pytest.mark.parametrize(
    "point", ["before the first send", "after a failed send", "in the packing"]
)
def test_outbox_sends_no_frame_later_than_the_bound_after_its_decision(rig, monkeypatch, point):
    """Reviews 8 and 9, class A: a frame is decided at 10.000 s. The socket write would come later than the bound:
    the send starts late, or it comes again after a send that failed, or the packing of the message takes long
    (review 9, finding 2: the check is after the packing, right before the write). The frame is not written: it is
    handed back as stale. Messages with no decision time (a stop, a keepalive) are kept and sent in order."""
    clock = [10.0]
    box = Outbox(clock=lambda: clock[0])
    end, sock = ModuleEnd.__new__(ModuleEnd), _Socket()
    end.frames = sock
    at_ready(rig)
    frame = rig.frames()[-1]
    stop = Control("c1", "m1", stop_request=True)
    box.put(stop)
    box.put(frame, decided_at=10.0)
    if point == "after a failed send":
        clock[0], sock.full = 10.0 + SEND_LATE_S - 0.01, True
        assert box.flush(end.send) == 0 and len(box) == 2
        clock[0], sock.full = 10.0 + SEND_LATE_S + 0.001, False
    elif point == "in the packing":
        pack = relay.pack

        def slow(msg: Any) -> bytes:
            clock[0] += 0.21 * isinstance(msg, Frame)
            return pack(msg)

        monkeypatch.setattr(relay, "pack", slow)
    else:
        clock[0] = 10.0 + SEND_LATE_S + 0.001
    assert box.flush(end.send) == 1 and len(box) == 0
    assert [type(relay.unpack(d)) for d in sock.sent] == [Control]
    assert box.stale() == [frame] and box.stale() == []
    monkeypatch.undo()
    box.put(replace(frame, seq=frame.seq + 1), decided_at=clock[0] - SEND_LATE_S + 0.001)  # in time
    assert box.flush(end.send) == 1 and len(sock.sent) == 2


def test_frame_that_was_not_sent_in_time_is_a_guard_freeze(rig):
    """Review 8, class A: the module could not send a frame in time. The session takes it as not sent: a guard
    freeze that the next frame reports, and resume starts again from the console's last packet."""
    s, _ready_id = at_ready(rig)
    frame = next(m for m in reversed(rig.sent) if isinstance(m, Frame))
    s._outstanding = frame.seq  # as if it still waited in the outbox
    s.unsent(frame, rig.t)
    assert s._outstanding is None and s._faulted
    assert s.controller.phase == "LOOP_FROZEN" and "not sent" in s.controller.reason
    report = replace(frame, seq=frame.seq + 1, freeze=s._unreported_freeze)
    s._outstanding, s._unreported_freeze = (
        report.seq,
        None,
    )  # the frame with the report is not sent in time too
    s.unsent(report, rig.t)
    rig.until(lambda: rig.status().freeze_cause == "guard", 1)
    assert any("not sent" in e for e in rig.console_events)


JUNK_ROWS = {
    "int": 123,
    "text": "chunk",
    "list": [1.0, 2.0],
    "ragged": [[1.0], [1.0, 2.0]],
    "dict": {"action": 1},
    "empty": np.empty((0, 78), np.float32),
    "NaN": np.full((40, 78), np.nan, np.float32),
    "40x77": np.zeros((40, 77), np.float32),
}


@pytest.mark.parametrize("junk", JUNK_ROWS.values(), ids=JUNK_ROWS.keys())
def test_junk_policy_result_in_the_episode_is_a_guard_freeze_not_an_exception(rig, junk):
    """Review 8, class B: whatever the policy result is (not None: that is a missing answer), the session's tick
    does not raise: the controller freezes with `invalid policy result`, the console gets a guard freeze, and the
    session goes on ticking."""
    s, ready_id = at_ready(rig)
    s.start(1, ready_id, rig.t)
    rig.until(lambda: s.controller.stage == "episode", 20)
    rig.policy.rows = lambda n: junk
    rig.until(lambda: s.controller.phase == "LOOP_FROZEN", 2)
    assert s.controller.reason == "invalid policy result"
    rig.until(lambda: rig.status().freeze_cause == "guard", 1)
    rig.run(0.5)
    assert s.dead is None


# ---- Codex branch review 9: a frame that is not sent changes nothing that the console did not get -------------------

FRAME_KINDS = {  # (which frame, the matching frame that is refused: 1 = the first)
    "switch": (lambda s, f: f.mode_request == "pose", 1),
    "stance": (lambda s, f: s.step == "take_over" and f.mode_request is None, 2),
    "raise": (lambda s, f: s.step == "raise", 5),
    "ready": (lambda s, f: s.ready_id is not None, 3),
    "episode": (lambda s, f: s.controller.stage == "episode", 5),
    "lower": (lambda s, f: s.step == "lower" and f.mode_request is None, 5),
    "handback": (lambda s, f: f.mode_request == "planner", 1),
    "freeze_report": (lambda s, f: f.freeze is not None, 1),
}


@pytest.mark.parametrize("how", ["late", "exception"])
@pytest.mark.parametrize("kind", FRAME_KINDS)
def test_refused_frame_leaves_the_module_at_what_the_console_got(rig, kind, how):
    """Review 9, rule A on the module side (findings 3 and the control-loop exception). One frame of each kind is
    not sent (the module was too late, or its control tick raised after the frame was made). Then:

    1. every pose packet of the console is within the slew limit of the one before, and no frame is refused for slew;
    2. the fault is latched in every controller phase and reaches the console as a guard freeze; its report frame
       carries the console's last packet, no mode request and no hold;
    3. no frame at all follows the report before the agent's resume (so no hand-back request);
    4. after the resume the run goes on to its end with healthy inputs: READY, the hand-back, PLANNER."""
    which, nth = FRAME_KINDS[kind]
    s = rig.engage_and_accept()
    seen = [0]
    refused: list[tuple[float, Frame]] = []
    send = s._send

    def match(frame: Frame) -> bool:
        if refused or not which(s, frame):
            return False
        seen[0] += 1
        if seen[0] < nth:
            return False
        refused.append((rig.t, frame))
        return True

    def raising(st: Status, args: dict[str, Any]) -> Frame:
        frame = send(st, args)
        if match(frame):
            raise RuntimeError("boom")
        return frame

    if how == "late":
        rig.late = match
    else:
        s._send = raising  # type: ignore[method-assign]
    resumed: list[tuple[float, str, int]] = []  # (time, freeze id, frames sent before the resume)
    started = finished = guard = False
    console_last: dict[
        int, Any
    ] = {}  # frame seq: the console's last packet in the status the frame was made on
    for _ in range(6000):
        rig.step()
        st = rig.status()
        if rig.frames():
            console_last.setdefault(rig.frames()[-1].seq, st.last_packet)
        if st.freeze_id is not None and st.freeze_id not in [r[1] for r in resumed]:
            assert st.freeze_cause == "guard"
            reply = s.resume(st.freeze_id, rig.t)
            assert "Nothing done" not in reply, reply
            resumed.append((rig.t, st.freeze_id, len(rig.frames())))
        elif s.step == "idle" and st.mode == "planner" and st.freeze_id is None:
            if finished:
                break
            s.prepare(rig.t)
        elif s.ready_id is not None and kind == "freeze_report" and not guard:
            guard = s._freeze_loop(rig.t, "a guard of the test")
        elif s.ready_id is not None and kind == "episode" and not started and not refused:
            started = s.start(1, s.ready_id, rig.t).startswith("Handing over")
        elif s.ready_id is not None and not finished and (refused or kind in ("lower", "handback")):
            finished = s.finish(s.ready_id, rig.t).startswith("Lowering")
    assert refused and resumed and finished, (
        refused,
        resumed,
        rig.events[-6:],
        rig.console_events[-6:],
    )
    assert s.dead is None and s.step == "idle" and rig.status().mode == "planner"  # 4
    at, lost = refused[0]
    fault = next(i for i, (t, _fid, _n) in enumerate(resumed) if t >= at)
    before = [f for f in rig.frames() if f.seq < lost.seq]
    between = [f for f in rig.frames() if f.seq > lost.seq][: resumed[fault][2] - len(before)]
    assert len(between) == 1, between  # 3: only the report
    report = between[0]
    assert (
        report.freeze is not None and report.mode_request is None and report.planner_hold is None
    )  # 2
    if report.pose is not None:
        assert report.pose == console_last[report.seq]
    tokens = [np.asarray(token) for _t, token in rig.poses(at - 1.0)]
    assert max(float(np.abs(b - a).max()) for a, b in pairwise(tokens)) <= 0.05 + 1e-6  # 1
    assert not any("refused" in e for e in rig.console_events)


# ---- Codex branch review 10: a fault report is not lost behind a frame that waits at the console ---------------------


@pytest.mark.parametrize("when", ["before PLANNER is issued", "PLANNER issued, not confirmed"])
def test_fault_report_latches_the_console_over_a_waiting_handback_frame(rig, when):
    """Review 10, finding 1: the console has the hand-back frame. Then the module's control tick raises. The report
    frame finds the frame slot occupied; it still latches the guard freeze. No PLANNER command is issued without
    that freeze in the first ordering (there the hold agreement comes some ticks late, so the command still
    waits when the report comes). After the resume the module leaves the hand-back, and a new prepare and start
    work."""
    s, ready_id = at_ready(rig)
    assert s.finish(ready_id, rig.t).startswith("Lowering")
    tick, raised = s.tick, []

    def raising(now: float, status: Any, *a: Any) -> Any:
        hb = rig.core._handback
        waiting = hb is not None and hb.frame is not None
        if not raised and waiting and (hb.command_at is None) == (when.startswith("before")):
            raised[:] = [len(rig.commands()), rig.n]
            raise RuntimeError("boom")
        return tick(now, status, *a)

    s.tick = raising  # type: ignore[method-assign]
    if when.startswith("before"):
        agrees = rig.core._hold_agrees
        rig.core._hold_agrees = lambda now: bool(raised) and rig.n > raised[1] + 3 and agrees(now)  # type: ignore[method-assign]
    rig.until(lambda: bool(raised), 30)
    rig.until(lambda: rig.status().freeze_cause == "guard", 2)
    if when.startswith("before"):
        rig.run(1.0)
        assert len(rig.commands()) == raised[0] and rig.status().mode == "pose"
    assert "Nothing" not in s.resume(freeze_id(rig), rig.t)
    rig.until(lambda: s.step == "idle" and rig.status().mode == "planner", 30)
    assert rig.status().freeze_id is None and s.dead is None
    assert s.start(1, rig.ready(), rig.t).startswith("Handing over")
