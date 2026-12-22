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

"""Recovery when the module dies: the plan (`recovery.plan`, `slow_rows`) and the console's recovery."""

import numpy as np
import pytest

from dimos.robot.unitree.g1.handover._console_test_support import (
    PLANNER_POSE,
    READY,
    Mod,
    Rig,
    kinds,
    pose,
    poses,
    snap,
)
from dimos.robot.unitree.g1.handover.loop_control import TRIAL_STAGES
from dimos.robot.unitree.g1.handover.loop_motion import PoseCommander
from dimos.robot.unitree.g1.handover.recovery import CONFIRM_POSE, HANDBACK, HOLD, plan, slow_rows
from dimos.robot.unitree.g1.handover.testing import PLANNER_TOKEN

K = 4  # the console's default slow factor (the user, 2026-12-21; was 3)
PLANNER = np.asarray(PLANNER_TOKEN, np.float32)
ZERO = np.zeros(14, np.float32)


def labels(steps):
    return [(s[0], s[-1] if s[0] in ("blend", "play") else None) for s in steps]


def ticks(step):
    return step[3] if step[0] == "blend" else len(step[1])


LOWERING = [
    ("blend", "to lower start"),
    ("play", "lower"),
    ("blend", "blend out"),
    ("play", "hold rest"),
    ("blend", "handback blend"),
    ("handback", None),
]


def check_lowering(steps):
    assert labels(steps) == LOWERING
    assert [ticks(s) for s in steps[:5]] == [50 * K, 83 * K, 50 * K, 100 * K, 100 * K]
    np.testing.assert_array_equal(steps[0][1], READY.lower_tokens[0])
    np.testing.assert_array_equal(steps[1][1], slow_rows(READY.lower_tokens, K))
    np.testing.assert_array_equal(steps[2][1], PLANNER)  # the stance token is the planner token
    np.testing.assert_array_equal(steps[4][1], PLANNER)
    np.testing.assert_array_equal(steps[4][2], ZERO)


def plan_for(snapshot, mode="pose", confirmed=True, last=None):
    last_token = READY.token if last is None else last[0]
    last_hands = READY.hands if last is None else last[1]
    return plan(snapshot, last_token, last_hands, mode, confirmed, READY, K)


# ---- Step 1: the plan, one test per row of the recovery table -----------------------------------------------------


@pytest.mark.parametrize(
    "snapshot",
    [
        snap(None, phase="IDLE"),
        snap("stance", phase="LOOP_MOTION", cursor=("planner token", 20, 50)),
    ],
)
def test_row_planner_no_switch_issued_holds(snapshot):
    assert plan_for(snapshot, mode="planner", confirmed=True) == [HOLD]


def test_row_pose_switch_issued_not_confirmed():
    steps = plan_for(snap("stance"), mode="pose", confirmed=False)
    assert steps[0] == CONFIRM_POSE
    assert labels(steps[1:]) == [("blend", "handback blend"), ("handback", None)]
    assert ticks(steps[1]) == 100 * K


def test_row_planner_switch_issued_not_confirmed():
    assert plan_for(snap(None, phase="COMPLETED"), mode="planner", confirmed=False) == [HANDBACK]


def test_row_stance():
    steps = plan_for(snap("stance"))
    assert labels(steps) == [("blend", "handback blend"), ("handback", None)]
    assert ticks(steps[0]) == 100 * K
    np.testing.assert_array_equal(steps[0][1], PLANNER)


@pytest.mark.parametrize("label,index", [("to raise start", 10), ("raise", 40), ("to ready", 30)])
def test_row_raise_rest_of_path_then_lowering(label, index):
    last = (READY.raise_tokens[39], READY.raise_hands[39])
    length = 83 if label == "raise" else 50
    steps = plan_for(snap("raise", phase="LOOP_MOTION", cursor=(label, index, length)), last=last)
    expected = {
        "to raise start": [("blend", "to raise start"), ("play", "raise"), ("blend", "to ready")],
        "raise": [("play", "raise"), ("blend", "to ready")],
        "to ready": [("blend", "to ready")],
    }[label]
    assert labels(steps[: len(expected)]) == expected
    check_lowering(steps[len(expected) :])
    head = steps[0]
    if (
        label == "raise"
    ):  # the rest of the recording from the same frame, from the last executed packet
        rows = np.vstack([last[0][None], READY.raise_tokens[index:]])
        np.testing.assert_array_equal(head[1], slow_rows(rows, K)[1:])
        assert len(head[1]) == (83 - index + 1) * K - 1
        np.testing.assert_array_equal(head[1][K - 1], READY.raise_tokens[index])
    else:
        assert ticks(head) == (50 - index) * K


def test_row_raise_frozen_goes_on_same_path():
    steps = plan_for(
        snap("frozen", phase="LOOP_FROZEN", frozen_stage="raise", cursor=("to ready", 5, 50))
    )
    assert labels(steps[:1]) == [("blend", "to ready")] and ticks(steps[0]) == 45 * K
    check_lowering(steps[1:])


@pytest.mark.parametrize("stage", ["ready", "rearm"])
def test_row_ready_rearm_lowering(stage):
    check_lowering(plan_for(snap(stage)))


@pytest.mark.parametrize("stage", TRIAL_STAGES)
@pytest.mark.parametrize("frozen", [False, True])
def test_row_trial_stages_blend_to_ready_then_lowering(stage, frozen):
    s = snap("frozen", phase="LOOP_FROZEN", frozen_stage=stage) if frozen else snap(stage)
    steps = plan_for(s)
    assert labels(steps[:1]) == [("blend", "to ready")] and ticks(steps[0]) == 50 * K
    np.testing.assert_array_equal(steps[0][1], READY.token)
    np.testing.assert_array_equal(steps[0][2], READY.hands)
    check_lowering(steps[1:])


@pytest.mark.parametrize(
    "stage,cursor,expected",
    [
        ("lower", ("to lower start", 10, 50), LOWERING),
        ("lower", ("lower", 20, 83), LOWERING[1:]),
        ("lower", ("blend out", 10, 50), LOWERING[2:]),
        ("lower", ("hold rest", 30, 100), LOWERING[3:]),
        ("handback", ("handback blend", 97, 100), LOWERING[4:]),
        ("handback", None, LOWERING[5:]),
    ],
)
def test_row_lower_stance_hold_handback_rest_of_path(stage, cursor, expected):
    steps = plan_for(snap(stage, phase="LOOP_MOTION", cursor=cursor))
    assert labels(steps) == expected
    if cursor is not None and steps[0][0] == "blend":
        assert ticks(steps[0]) == (cursor[2] - cursor[1]) * K
    if cursor == ("hold rest", 30, 100):
        assert len(steps[0][1]) == (100 - 30 + 1) * K - 1


def test_unknown_position_only_holds():
    assert plan_for(snap("raise", cursor=("lower", 3, 83))) == [
        HOLD
    ]  # the cursor names no raise segment
    assert plan_for(snap("frozen", phase="LOOP_FROZEN", frozen_stage=None)) == [HOLD]
    assert plan_for(None) == [HOLD]
    assert plan_for(None, confirmed=False) == [CONFIRM_POSE, HOLD]
    assert plan_for(snap("stance"), mode="none") == [HOLD]


def test_cut_blend_same_line_when_not_clipped():
    start = READY.token + 0.3  # 0.3 over 50 ticks: 0.006 per tick, never clipped by the 0.05 slew
    original = PoseCommander(0.05)
    original.start(start, READY.hands)
    original.blend_to(READY.token, READY.hands, 50, "to ready")
    cut = 20
    for _ in range(cut):
        last = original.tick(0.0)
    rest_original = [original.tick(0.0)[0] for _ in range(50 - cut)]
    snapshot = snap("raise", phase="LOOP_MOTION", cursor=("to ready", cut, 50))
    for slow in (1, 3):
        (step, *_rest) = plan(snapshot, last[0], last[1], "pose", True, READY, slow)
        assert step[0] == "blend" and step[3] == (50 - cut) * slow
        again = PoseCommander(0.05)
        again.start(last[0], last[1])
        again.blend_to(step[1], step[2], step[3], step[4])
        rest = [again.tick(0.0)[0] for _ in range(step[3])]
        np.testing.assert_allclose(
            rest[slow - 1 :: slow], rest_original, atol=1e-6
        )  # the same line
        direction = READY.token - last[0]
        for point in rest:
            offset = point - last[0]
            s = float(offset @ direction / (direction @ direction))
            np.testing.assert_allclose(offset, s * direction, atol=1e-6)


def test_slow_rows_counts():
    out = slow_rows(READY.raise_tokens, 3)
    assert out.shape == (249, 64)
    rows = READY.raise_tokens
    np.testing.assert_array_equal(out[0], rows[0])
    np.testing.assert_allclose(out[1], rows[0] + (rows[1] - rows[0]) / 3, atol=1e-6)
    np.testing.assert_allclose(out[2], rows[0] + 2 * (rows[1] - rows[0]) / 3, atol=1e-6)
    np.testing.assert_array_equal(out[3], rows[1])
    np.testing.assert_array_equal(out[-3:], np.tile(rows[-1], (3, 1)))  # the last row held 3 ticks
    assert slow_rows(rows, 1).shape == (83, 64)
    with pytest.raises(ValueError):
        slow_rows(rows, 0)


# ---- Step 2: the console --------------------------------------------------------------------------------------------


def driving(stage="ready", token=None, cursor=None, **core) -> tuple[Rig, Mod, tuple[float, ...]]:
    """POSE, the module driving at `token` (READY by default) with a snapshot in `stage`."""
    rig = Rig(core=core or None)
    m = rig.ready_in_pose()
    p = token or pose(READY.token, READY.hands)
    m.drive = (p, snap(stage, phase="LOOP_HOLD", cursor=cursor))
    rig.until(lambda: rig.core.status().last_packet == p, limit=200)
    rig.run(0.2)
    return rig, m, p.token


def kill(m: Mod) -> None:
    m.alive = False


def test_loss_announced_after_1s():
    rig, m, _ = driving()
    kill(m)
    last = rig.t
    rig.run(0.98)
    assert not rig.core.status().recovery
    rig.until(lambda: rig.core.status().recovery, limit=5)
    assert rig.t - last > 1.0 and any("MODULE LOST" in e for e in rig.events)
    assert rig.core.status().accepted is None


def test_motion_starts_60s_after_last_message():
    rig, m, token = driving("ready")
    kill(m)
    last = rig.t
    rig.until(lambda: poses(rig.log[-1][1]) != [token], limit=round(61.0 / 0.02))
    assert (
        60.0 <= round(rig.t - last, 6) < 60.0 + 0.021
    )  # 60 s from the last valid message, not from the loss
    assert any("remove the case" in e for e in rig.events)


def test_keepalives_without_frames_in_pose_is_lost():
    rig, m, _ = driving()
    m.drive = None  # keepalives still come
    rig.run(0.9)
    assert not rig.core.status().recovery
    rig.run(0.2)
    assert rig.core.status().recovery and any("stalled" in e for e in rig.events)


@pytest.mark.parametrize("held", ["pending_switch", "handback_wait", "freeze"])
def test_held_back_frame_is_not_a_stall(held):
    rig = Rig()
    rig.engage()
    m = rig.mod()
    m.accept()
    if held == "pending_switch":
        rig.sim.deploy._drop_commands = 80  # POSE is confirmed after 1.6 s
        rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose")])
        rig.run(1.5)
        assert rig.core.status().mode == "pending_pose"
    else:
        rig.to_pose(m)
        rig.run(0.2)
        m.drive = None
        if held == "handback_wait":  # a hold measured with the arm pushed: no agreement for 1.5 s
            rig.sim.push_arm(0.2, 0.05)
            rig.tick()
            hold = rig.hold()
            rig.tick(msgs=[m.frame(PLANNER_POSE, hold=hold, mode="planner", snapshot=snap(None))])
        else:
            rig.tick(" ")
        rig.run(1.5)
        assert rig.core.status().mode == "pose"
    assert not rig.core.status().recovery and rig.core.status().accepted == "m1"


def test_late_messages_of_retired_session_ignored():
    rig, m, _ = driving()
    rig.tick(" ")
    fid = rig.core.status().freeze_id
    kill(m)
    rig.run(1.1)
    assert rig.core.status().recovery
    rig.tick(msgs=[m.ctl(keepalive=True), m.release(freeze_id=fid), m.hello()])
    status = rig.core.status()
    assert status.recovery and status.accepted is None and status.freeze_id == fid
    assert status.waiting == []


def test_first_recovery_packet_within_slew():
    row = 40
    p = pose(READY.raise_tokens[row - 1], READY.raise_hands[row - 1])
    rig, m, token = driving("raise", token=p, cursor=("raise", row, 83))
    kill(m)
    rig.run(1.1)
    first = poses(rig.tick("l"))[0]
    assert first != token
    assert np.abs(np.asarray(first) - np.asarray(token)).max() <= 0.05 + 1e-6
    previous = np.asarray(first)
    for actions in rig.run(2.0):
        now = np.asarray(poses(actions)[0])
        assert np.abs(now - previous).max() <= 0.05 + 1e-6
        previous = now


def test_keys_lower_now_more_hold():
    rig, m, token = driving("ready", countdown_s=2.0)
    kill(m)
    last = rig.t
    rig.run(1.1)
    rig.tick("+")  # 2 s more: no motion at 2 s, motion at 4 s
    rig.until(lambda: poses(rig.log[-1][1]) != [token], limit=300)
    assert 4.0 <= rig.t - last < 4.03
    rig2, m2, token2 = driving("ready", countdown_s=2.0)
    kill(m2)
    rig2.run(1.1)
    rig2.tick("h")  # hold with no limit
    for actions in rig2.run(5.0):
        assert poses(actions) == [token2]
    assert poses(rig2.tick("l")) != [token2]  # lower now


def test_human_freeze_blocks_auto_lowering():
    rig, m, token = driving("ready")
    rig.tick(" ")
    kill(m)
    for actions in rig.run(120.0):
        assert poses(actions) == [token]
    assert rig.core.status().freeze_cause == "human"
    assert poses(rig.tick("l")) != [token]


def test_guard_freeze_does_not_block():
    rig, m, token = driving("ready", countdown_s=3.0)
    m.drive = None
    rig.tick(msgs=[m.frame(pose(READY.token, READY.hands), freeze="camera older than 0.5 s")])
    assert rig.core.status().freeze_cause == "guard"
    kill(m)
    last = rig.t
    rig.until(lambda: poses(rig.log[-1][1]) != [token], limit=300)
    assert 3.0 <= rig.t - last < 3.03


def test_space_during_recovery_then_l_continues():
    rig, m, _ = driving("ready")
    kill(m)
    rig.run(1.1)
    moving = [poses(a)[0] for a in [rig.tick("l"), *rig.run(1.0)]]
    assert moving[-1] != moving[0]
    paused = rig.tick(" ")
    stopped = poses(paused)[0]
    for actions in rig.run(1.0):
        assert poses(actions) == [stopped]
    after = poses(rig.tick("l"))[0]
    assert after != stopped and np.abs(np.asarray(after) - np.asarray(stopped)).max() <= 0.05 + 1e-6
    # it goes on from where it stopped: 51 commander ticks done of the 200-tick blend (50 x slow 4) to the lowering
    # start
    assert rig.core._rec.commander.cursor() == ("to lower start", 52, 200)


def _recovery_from_stance(**core):
    rig, m, token = driving("stance", token=PLANNER_POSE, slow=1, **core)
    kill(m)
    rig.run(1.1)
    rig.tick("l")
    rig.until(
        lambda: "planner" in kinds(rig.log[-1][1]), limit=200
    )  # the hand-back blend, then the first hold
    return rig


def test_space_between_recovery_hold_and_planner_command_l_remeasures():
    rig = _recovery_from_stance()
    first = rig.log[-1][1][-1][2]
    rig.sim.push_arm(0.2, 0.5)  # no agreement: no PLANNER command
    rig.tick()
    rig.tick(" ")
    for actions in rig.run(0.6):
        assert ("mode", True) not in actions
    assert rig.core.status().mode == "pose"
    actions = rig.tick("l")
    while "planner" not in kinds(actions):
        actions = rig.tick()
    assert kinds(actions) == ["pose", "planner"]
    second = actions[1][2]
    assert second.feedback_index > first.feedback_index  # a new hold, measured after the stop
    assert ("mode", True) not in rig.log[-1][1]  # hold first, command in a later tick
    rig.until(lambda: ("mode", True) in rig.log[-1][1], limit=50)
    fb = rig.fb
    upper = np.asarray(fb["body_q_measured_motor"])[
        [12, 13, 14, 15, 22, 16, 23, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28]
    ]
    for hold in (
        first,
        second,
    ):  # every hold still in the history agrees with the joints measured now
        assert np.abs(upper - np.asarray(hold.upper_body, np.float32)).max() <= 0.05
    rig.until(lambda: rig.core.status().mode == "planner", limit=30)


def test_telemetry_fail_holds():
    rig, m, _ = driving("ready")
    kill(m)
    rig.run(1.1)
    rig.tick("l")
    rig.run(0.5)
    rig.feedback_on = False
    rig.run(0.5)  # the gate goes stale after 0.5 s
    held = poses(rig.log[-1][1])
    for actions in rig.run(1.0):
        assert poses(actions) == held
    rig.feedback_on = True
    rig.tick()
    assert poses(rig.tick()) != held


def test_handback_confirmed_then_hold_kept():
    rig = _recovery_from_stance()
    rig.until(lambda: rig.core.status().mode == "planner", limit=30)
    assert rig.sim.deploy.ref_source == "planner" and rig.core.status().recovery
    for actions in rig.run(5.0):
        assert kinds(actions) == ["planner"]
    assert not rig.sim.deploy.stopped


def test_duplicate_seq_and_applied_release_ignored():
    rig = Rig()
    rig.engage()
    m = rig.mod()
    m.accept()
    a = m.frame(pose(0.01))
    rig.tick(msgs=[a])
    rig.tick(msgs=[a])  # a retry of an executed frame
    assert [f.seq for f in rig.core.executed] == [a.seq]
    rig.tick(" ")
    f1 = rig.core.status().freeze_id
    release = m.release()
    rig.tick(msgs=[release])
    assert rig.core.status().freeze_id is None
    rig.tick(msgs=[m.ctl(stop_request=True)])
    f2 = rig.core.status().freeze_id
    rig.tick(msgs=[release])  # the applied release again
    assert rig.core.status().freeze_id == f2 != f1


def test_pending_pose_switch_completed_then_handback():
    rig = Rig(core=dict(countdown_s=2.0, slow=1))
    rig.engage()
    m = rig.mod()
    m.accept()
    rig.sim.deploy._drop_commands = 60  # POSE confirmed only after the module is lost
    rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose", snapshot=snap("stance"))])
    kill(m)
    rig.run(1.1)
    assert rig.core.status().recovery and rig.core.status().mode == "pending_pose"
    rig.until(lambda: rig.core.status().mode == "pose", limit=30)
    assert rig.core.status().fault is None
    rig.until(lambda: rig.core.status().mode == "planner", limit=400)
    labels_sent = [kinds(a) for _, a in rig.log]
    assert ["pose", "planner"] in labels_sent and ["planner", "mode"] in labels_sent
    assert rig.sim.deploy.ref_source == "planner" and not rig.sim.deploy.stopped


def test_module_lost_while_pose_switch_pending_starts_from_the_followed_token():
    """The deploy's planner token moves by one quantum while the switch is pending and the module is already lost:
    the pending packets follow the echo, and the recovery's first moving packet is one slew step from the last one."""
    rig = Rig(core=dict(countdown_s=2.0, slow=1))
    rig.engage()
    m = rig.mod()
    m.accept()
    d = rig.sim.deploy
    d._drop_commands = 80  # POSE confirmed only after the module is lost
    rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose", snapshot=snap("stance"))])
    kill(m)
    rig.run(1.1)
    assert rig.core.status().recovery and rig.core.status().mode == "pending_pose"
    d.planner_token = d.planner_token + 0.0625
    moved = np.asarray(d.planner_token, np.float32)
    assert np.asarray(poses(rig.tick())[0]) == pytest.approx(moved, abs=1e-6)
    rig.until(lambda: rig.core.status().mode == "pose", limit=40)
    start = len(rig.log) - 1
    assert rig.core.status().fault is None
    rig.until(lambda: rig.core.status().mode == "planner", limit=400)
    sent = np.array([p for _, a in rig.log[start:] for p in poses(a)])
    assert np.abs(sent[0] - moved).max() <= 1e-6
    assert len(np.unique(sent, axis=0)) > 50  # the lowering blend ran
    assert np.abs(np.diff(sent, axis=0)).max() <= 0.05 + 1e-6
    assert rig.sim.deploy.ref_source == "planner" and not rig.sim.deploy.stopped


def test_pending_planner_switch_confirmed():
    rig = Rig(deploy=dict(planner_init_s=1.5))
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.tick(msgs=[m.frame(PLANNER_POSE, hold=rig.hold(), mode="planner", snapshot=snap(None))])
    kill(m)
    rig.tick()
    assert rig.core.status().mode == "pending_planner"
    rig.run(1.1)
    assert rig.core.status().recovery and rig.core.status().mode == "pending_planner"
    for actions in rig.run(0.2):
        assert kinds(actions) in (["planner", "mode"], ["planner"])  # measured hold every tick
    rig.until(lambda: rig.core.status().mode == "planner", limit=30)
    assert rig.core.status().fault is None and rig.sim.deploy.ref_source == "planner"
    for actions in rig.run(1.0):
        assert kinds(actions) == ["planner"]


# ---- Codex branch review 1 (2026-12-22) ---------------------------------------------------------------------------


@pytest.mark.parametrize("keys", ["l ", " l"])
def test_space_wins_over_l_in_the_same_tick(keys):
    """Finding 2: SPACE and `l` typed in one tick: the stop wins, the lowering does not go on."""
    rig, m, _ = driving("ready")
    kill(m)
    rig.run(1.1)
    rig.tick("l")
    rig.run(0.5)
    stopped = poses(rig.log[-1][1])
    for actions in [rig.tick(keys), *rig.run(0.5)]:
        assert poses(actions) == stopped
    assert rig.core.status().freeze_cause == "human"
    assert poses(rig.tick("l")) != stopped  # a later `l` goes on


def test_recovery_does_not_run_ahead_of_the_deploy_echo():
    """Finding 9: the deploy does not take the recovery's pose packets: the console's own commander stops at most two
    slew steps from the echoed token, and goes on when the echo follows again."""
    rig, m, token = driving("ready", slow=1)
    kill(m)
    rig.run(1.1)
    d = rig.sim.deploy
    take_pose, d._on_pose = d._on_pose, lambda raw, now: None  # pose packets are lost on the way
    sent = [poses(a)[0] for a in [rig.tick("l"), *rig.run(2.0)]]
    ahead = np.abs(np.asarray(sent) - np.asarray(token)).max(axis=1)
    assert ahead.max() <= 0.10 + 1e-5
    assert rig.core.status().fault is None
    d._on_pose = take_pose
    rig.run(1.0)
    assert np.abs(np.asarray(poses(rig.log[-1][1])[0]) - np.asarray(token)).max() > 0.10 + 1e-5


# ---- Codex branch review 2 (2026-12-22) ---------------------------------------------------------------------------


def test_lowering_is_judged_by_its_next_step_not_by_the_last_packet():
    """Finding 5: the last packet is 0.0625 from the deploy's echo (the deploy takes no packets). A lowering whose
    next step is within two slew steps of the echo is sent; it stops only where the next step would be further."""
    rig, m, token = driving("ready", slow=1)
    kill(m)
    rig.run(1.1)
    d = rig.sim.deploy
    echo = np.asarray(token, np.float64)
    target = np.asarray(READY.lower_tokens[0], np.float64)  # where the lowering goes first
    away = -np.sign(target - echo)
    away[away == 0] = 1.0
    last = pose(echo + 0.0625 * away, READY.hands)
    rig.core._last_pose = last  # as after a POSE entry: one quantum from the deploy's token
    d._on_pose = lambda raw, now: None  # the echo stays
    sent = [poses(a)[0] for a in [rig.tick("l"), *rig.run(1.0)]]
    assert len({tuple(p) for p in sent}) >= 3, rig.events[-3:]  # it moved (before: never)
    ahead = np.abs(np.asarray(sent, np.float64) - echo).max(axis=1)
    assert ahead.max() <= 0.10 + 1e-5
    assert any("lowering held" in e for e in rig.events)


# ---- Codex branch review 3 (2026-12-22) ---------------------------------------------------------------------------


def test_l_on_a_hold_only_recovery_says_that_nothing_moves():
    """Finding F, the truth of the `l` line: a recovery that can only hold (unknown position) does not say
    "lowering now"."""
    rig, m, token = driving("raise", cursor=("no such segment", 0, 10))
    kill(m)
    rig.run(1.1)
    rig.events.clear()
    assert poses(rig.tick("l")) == [token]
    assert not any("lowering now" in e for e in rig.events)
    assert any("only holds" in e for e in rig.events)


def test_lowering_held_by_stale_feedback_says_so():
    """Review 3, the adversarial pass: `l` with stale deploy feedback moves nothing; the console says why."""
    rig, m, token = driving()
    kill(m)
    rig.run(1.1)
    rig.feedback_on = False
    rig.run(0.6)
    rig.events.clear()
    assert poses(rig.tick("l")) == [token]
    assert any("lowering held: no fresh deploy feedback" in e for e in rig.events)
