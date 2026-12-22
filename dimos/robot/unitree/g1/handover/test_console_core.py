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

"""ConsoleCore: lockstep, freezes, sessions, engage, mode switches (design: "Relay messages", "Engage", "States",
"Stop", "Failures")."""

import numpy as np
import pytest

from dimos.robot.unitree.g1.handover._console_test_support import (
    PLANNER_POSE,
    READY,
    TICK,
    Mod,
    Rig,
    SimDeploy,
    kinds,
    pose,
    poses,
    snap,
)
from dimos.robot.unitree.g1.handover.console_core import (
    ConsoleCore,
    load_console_state,
    save_console_state,
)
from dimos.robot.unitree.g1.handover.planner_hold import PlannerHold, planner_active
from dimos.robot.unitree.g1.handover.relay import Hello, PosePacket


def running_deploy(mode: str, token: float = 0.2, **kw) -> tuple[SimDeploy, float]:
    """A deploy already in control (engaged by an earlier console), in PLANNER or in POSE at `token`."""
    sim, t = SimDeploy(**kw), 50.0
    sim.apply([("engage",)], t)
    for _ in range(25):
        t += TICK
        sim.step(t)
    if mode == "pose":
        p = pose(token)
        for _ in range(25):
            t += TICK
            sim.step(t)
            sim.apply([("pose", p.token, p.hands), ("mode", False)], t)
        assert sim.deploy.ref_source == "pose"
    else:
        assert sim.deploy.ref_source == "planner"
    return sim, round(t, 6)


def restarted(mode: str = "pose", token: float = 0.2, **core) -> Rig:
    """A console that restarted after a crash; the module run `m1` was accepted by the old console."""
    sim, t = running_deploy(mode, token)
    return Rig(core=dict(restart=True, saved_state={"accepted": "m1"}, **core), sim=sim, t0=t)


def planner_rig() -> tuple[Rig, Mod]:
    rig = Rig()
    rig.engage()
    m = rig.mod()
    m.accept()
    return rig, m


def pose_rig() -> tuple[Rig, Mod]:
    """Confirmed POSE on a zero token: the console sends a frame's pose packet unchanged (in PLANNER it sends the
    deploy's echo instead)."""
    rig = Rig()
    rig.engage()
    rig.sim.deploy.planner_token = np.zeros(64)
    rig.tick()
    m = rig.mod()
    m.accept()
    rig.to_pose(m, pose(0.0))
    m.drive = None
    return rig, m


# ---- Step 1: lockstep and order -----------------------------------------------------------------------------------


def test_one_frame_per_tick_in_order_unchanged():
    rig, m = pose_rig()
    sent = []
    for k in range(5):
        f = m.frame(pose(0.01 * k, hands=[0.1 * k] * 14))
        actions = rig.tick(msgs=[f])
        assert actions == [("pose", f.pose.token, f.pose.hands)]  # the frame's packet, unchanged
        assert rig.core.status().executed_seq == f.seq
        sent.append(f.seq)
    assert [f.seq for f in rig.core.executed[-5:]] == sent
    # two frames in one tick (the module broke lockstep): one frame per tick, the later one is not sent
    a, b = m.frame(pose(0.06)), m.frame(pose(0.07))
    assert poses(rig.tick(msgs=[a, b])) == [a.pose.token]
    assert poses(rig.tick()) == [a.pose.token]
    assert rig.core.status().executed_seq == a.seq


def test_no_frame_repeats_last_executed():
    rig, m = pose_rig()
    f = m.frame(pose(0.03))
    rig.tick(msgs=[f])
    for _ in range(10):
        assert rig.tick() == [("pose", f.pose.token, f.pose.hands)]
    assert rig.core.status().executed_seq == f.seq


def test_status_carries_executed_seq_and_last_packet():
    rig, m = planner_rig()
    assert rig.core.status().executed_seq is None
    rig, m = pose_rig()
    f = m.frame(pose(0.04, hands=[0.2] * 14))
    rig.tick(msgs=[f])
    status = rig.core.status()
    assert status.executed_seq == f.seq
    assert status.last_packet == f.pose
    assert status.accepted == "m1" and status.engaged and status.mode == "pose"


def test_frames_of_unaccepted_session_ignored():
    rig, m = planner_rig()
    other = rig.mod("m2", run_started=2.0)
    f = other.frame(pose(0.05))
    assert rig.tick(msgs=[other.hello(), f]) == []
    assert rig.core.status().executed_seq is None
    assert rig.core.status().waiting == ["m2"]


def test_hello_listed_as_waiting():
    rig = Rig()
    m = rig.mod()
    rig.tick(msgs=[m.hello()])
    assert rig.core.status().waiting == ["m1"]
    assert rig.core.status().accepted is None
    rig.run(1.1)  # no Hello for more than 1 s: no longer waiting
    assert rig.core.status().waiting == []


def test_new_console_starts_with_start_latch_and_accepts_under_it():
    rig = Rig()
    status = rig.core.status()
    assert status.start_latch and status.accepted is None and status.freeze_id is None
    m = rig.mod()
    rig.tick(msgs=[m.hello()])
    assert rig.core.status().start_latch
    rig.tick("a", msgs=[m.hello()])
    assert rig.core.status().accepted == "m1"


def test_new_run_accepted_only_in_planner():
    sim, t = running_deploy("pose")
    rig = Rig(sim=sim, t0=t)  # a fresh console next to a deploy that is in POSE
    rig.run(0.1)
    assert rig.core.status().mode == "pose"
    m = rig.mod("m9", run_started=9.0)
    rig.tick(msgs=[m.hello()])
    rig.tick("a", msgs=[m.hello()])
    assert rig.core.status().accepted is None
    assert any("only in confirmed PLANNER" in e for e in rig.events)
    # in confirmed PLANNER it is accepted
    sim2, t2 = running_deploy("planner")
    rig2 = Rig(sim=sim2, t0=t2)
    rig2.run(0.1)
    assert rig2.core.status().mode == "planner"
    m2 = rig2.mod("m9", run_started=9.0)
    m2.accept()


def test_same_run_accepted_in_pose_with_deploy_packet():
    rig = restarted("pose", token=0.2)
    rig.run(5.6)
    assert rig.core.status().mode == "pose"
    m = rig.mod("m1")
    m.accept()
    status = rig.core.status()
    deploy_packet = pose(0.2)
    assert status.executed_seq is None
    assert status.last_packet == deploy_packet  # token_state and this tick's hand targets
    assert status.freeze_cause == "human"
    assert poses(rig.tick()) == [deploy_packet.token]


def test_acceptance_keeps_freeze():
    rig = Rig()
    rig.engage()
    rig.tick(" ")
    fid = rig.core.status().freeze_id
    assert fid is not None
    m = rig.mod()
    m.accept()
    status = rig.core.status()
    assert status.freeze_id == fid and status.freeze_cause == "human"
    f = m.frame(pose(0.01))
    rig.tick(msgs=[f])
    assert rig.core.status().executed_seq is None  # still frozen


def test_messages_of_other_console_run_dropped():
    rig, m = planner_rig()
    stranger = Mod(rig, "m3", 3.0)
    stranger.console_run = "old-console"
    rig.tick(msgs=[stranger.hello()])
    assert rig.core.status().waiting == []
    f = m.frame(pose(0.02))
    old = type(f)("old-console", f.session, f.seq, f.snapshot, f.pose)
    rig.tick(msgs=[old])
    assert rig.core.status().executed_seq is None
    rig.tick(" ")
    stale = m.ctl(release=(rig.core.status().freeze_id, None))
    rig.tick(msgs=[type(stale)("old-console", stale.session, release=stale.release)])
    assert rig.core.status().freeze_id is not None


def test_status_published_right_after_send():
    rig, m = pose_rig()
    ticks_before = rig.core.status().tick
    f = m.frame(pose(0.02))
    actions = rig.core.tick(rig.t + TICK, "", [], [f])
    status = rig.core.status()
    assert poses(actions) == [f.pose.token]
    assert status.tick == ticks_before + 1 and status.executed_seq == f.seq


def test_start_latch_cleared_by_accepting_new_run():
    rig = Rig()
    m = rig.mod()
    m.accept()  # not engaged: nothing can move
    assert not rig.core.status().start_latch and rig.core.status().freeze_id is None
    rig2 = Rig()
    rig2.engage()
    m2 = rig2.mod()
    m2.accept()  # confirmed PLANNER
    assert not rig2.core.status().start_latch and rig2.core.status().freeze_id is None
    f = m2.frame(pose(0.01))
    assert kinds(rig2.tick(msgs=[f])) == ["pose"] and rig2.core.status().executed_seq == f.seq


def test_same_run_after_restart_is_human_freeze():
    rig = restarted("planner")
    rig.run(5.6)
    m = rig.mod("m1")
    m.accept(snap("stance", phase="LOOP_MOTION"))
    status = rig.core.status()
    assert (
        not status.start_latch and status.freeze_cause == "human" and status.freeze_id is not None
    )
    # released only with the freeze id; a guess is ignored
    rig.tick(msgs=[m.ctl(release=("c1-f99", None))])
    assert rig.core.status().freeze_id == status.freeze_id


def test_console_state_file_read_on_start(tmp_path):
    rig = Rig(core=dict(session_dir=str(tmp_path / "s1")))
    rig.engage()
    rig.mod().accept()
    save_console_state(tmp_path, rig.core.saved_state())
    state = load_console_state(tmp_path)
    assert (
        state is not None
        and state["accepted"] == "m1"
        and state["session_dir"] == str(tmp_path / "s1")
    )
    core = ConsoleCore(console_id="c2", ready=READY, restart=True, saved_state=state)
    assert any("m1" in e for e in core.events())
    newer = Mod(Rig(), "m7", 7.0)
    old = Mod(Rig(), "m1", 1.0)
    newer.console_run = old.console_run = "c2"
    core.tick(1.0, "", [], [newer.hello(), old.hello()])
    status = core.status()
    assert status.waiting == ["m1", "m7"]  # the saved session first
    assert status.session_dir == str(tmp_path / "s1") and status.start_latch
    assert load_console_state(tmp_path / "missing") is None


def test_keepalive_keeps_frozen_module_alive():
    rig, m = planner_rig()
    rig.tick(" ")
    rig.run(5.0)  # keepalives every 0.2 s, no frames
    assert rig.core.status().accepted == "m1" and not rig.core.status().recovery
    m.keepalive = False
    rig.run(1.1)
    assert rig.core.status().accepted is None and rig.core.status().recovery


# ---- Step 2: freezes ----------------------------------------------------------------------------------------------


def test_space_before_frames_in_same_tick():
    rig, m = pose_rig()
    a = m.frame(pose(0.01))
    rig.tick(msgs=[a])
    b = m.frame(pose(0.02))
    assert poses(rig.tick(" ", msgs=[b])) == [a.pose.token]
    status = rig.core.status()
    assert status.executed_seq == a.seq and status.freeze_cause == "human"


def test_freeze_holds_waiting_frame_unsent():
    rig, m = pose_rig()
    a = m.frame(pose(0.01))
    rig.tick(msgs=[a])
    rig.tick(" ")
    b = m.frame(pose(0.02))
    for actions in [rig.tick(msgs=[b]), *rig.run(1.0)]:
        assert poses(actions) == [a.pose.token]
    assert rig.core.status().executed_seq == a.seq


def test_control_read_while_frozen():
    rig, m = pose_rig()
    rig.tick(" ")
    b = m.frame(pose(0.02))
    rig.tick(msgs=[b])  # waits, frozen
    rig.tick(msgs=[m.ctl(trial_started=3), m.ctl(stop_request=True)])
    assert any("trial 3 started" in e for e in rig.events)
    fid = rig.core.status().freeze_id
    actions = rig.tick(msgs=[m.release(freeze_id=fid)])  # not queued behind the waiting frame
    assert rig.core.status().freeze_id is None
    assert poses(actions) == [b.pose.token]


def test_release_needs_newest_freeze_id():
    rig, m = pose_rig()
    a = m.frame(pose(0.01), freeze="state older than 0.2 s")
    rig.tick(msgs=[a])
    guard = rig.core.status().freeze_id
    rig.tick(" ")
    human = rig.core.status().freeze_id
    assert human != guard and rig.core.status().freeze_cause == "human"
    rig.tick(msgs=[m.release(freeze_id=guard)])
    assert rig.core.status().freeze_id == human
    actions = rig.tick(msgs=[m.release(freeze_id=human)])
    assert rig.core.status().freeze_id is None and poses(actions) == [a.pose.token]


def test_release_cancel_seq_before_frame_arrives():
    # release and frame in one batch
    rig, m = planner_rig()
    rig.tick(" ")
    f = m.frame(pose(0.05))
    actions = rig.tick(msgs=[m.release(cancel_seq=f.seq), f])
    assert poses(actions) == [] and rig.core.status().dropped_seq == f.seq
    # release first, the frame later
    rig2, m2 = planner_rig()
    rig2.tick(" ")
    f2 = m2.frame(pose(0.05))
    rig2.tick(msgs=[m2.release(cancel_seq=f2.seq)])
    assert rig2.core.status().dropped_seq == f2.seq  # at once, before the frame arrived
    for actions in [rig2.tick(msgs=[f2]), *rig2.run(0.2)]:
        assert f2.pose.token not in poses(actions)
    assert rig2.core.status().executed_seq is None


def test_release_cancel_seq_drops_waiting_frame():
    rig, m = pose_rig()
    a = m.frame(pose(0.01))
    rig.tick(msgs=[a])
    rig.tick(" ")
    b = m.frame(pose(0.02))
    rig.tick(msgs=[b])
    actions = rig.tick(msgs=[m.release(cancel_seq=b.seq)])
    status = rig.core.status()
    assert status.dropped_seq == b.seq and status.executed_seq == a.seq and status.freeze_id is None
    assert poses(actions) == [a.pose.token]
    c = m.frame(pose(0.015))
    assert poses(rig.tick(msgs=[c])) == [c.pose.token]


def test_agent_stop_request_is_human():
    rig, m = planner_rig()
    rig.tick(msgs=[m.ctl(stop_request=True)])
    assert rig.core.status().freeze_cause == "human"


def test_module_freeze_is_guard():
    rig, m = planner_rig()
    rig.tick(msgs=[m.frame(pose(0.01), freeze="camera older than 0.5 s")])
    status = rig.core.status()
    assert status.freeze_cause == "guard" and status.freeze_id is not None
    rig.tick(" ")  # a human stop is never weakened, and SPACE over a guard makes it human
    assert rig.core.status().freeze_cause == "human"
    rig.tick(msgs=[m.frame(pose(0.01), freeze="again")])
    assert rig.core.status().freeze_cause == "human"


def test_after_release_pending_frame_sent_first():
    rig, m = pose_rig()
    a = m.frame(pose(0.01))
    rig.tick(msgs=[a])
    rig.tick(" ")
    b = m.frame(pose(0.05))
    rig.tick(msgs=[b])
    actions = rig.tick(msgs=[m.release()])
    assert poses(actions) == [b.pose.token]
    assert abs(np.asarray(b.pose.token) - np.asarray(a.pose.token)).max() <= 0.05 + 1e-6


def test_no_switch_executed_while_frozen_but_issued_switch_kept_alive():
    rig, m = planner_rig()
    rig.tick(" ")
    sw = m.frame(PLANNER_POSE, mode="pose")
    for actions in [rig.tick(msgs=[sw]), *rig.run(0.5)]:
        assert "mode" not in kinds(actions)
    assert rig.core.status().mode == "planner"
    rig.tick(msgs=[m.release()])
    # issued switch, then a freeze: the command and the pose packet keep going until POSE is confirmed
    rig2, m2 = planner_rig()
    rig2.sim.deploy._drop_commands = 10
    rig2.tick(msgs=[m2.frame(PLANNER_POSE, mode="pose")])
    rig2.tick(" ")
    for actions in rig2.run(0.1):
        assert kinds(actions) == ["pose", "mode"]
    rig2.until(lambda: rig2.core.status().mode == "pose")
    assert rig2.core.status().freeze_cause == "human"


# ---- Step 3: engage and switches ------------------------------------------------------------------------------------


@pytest.mark.parametrize("row", ["never", "fresh_planner", "fresh_pose", "silent_3s"])
def test_engage_table(row):
    if row == "never":
        rig = Rig()
        assert rig.tick("e") == [("engage",)]
        rig.until(lambda: rig.core.status().engaged, limit=round(5.0 / TICK))
        assert rig.core.status().mode == "planner"
        return
    if row == "fresh_planner":
        rig = Rig()
        rig.engage()
        assert rig.tick("e") != [("engage",)]
        assert "already engaged" in rig.events[-1]
        return
    if row == "fresh_pose":
        sim, t = running_deploy("pose")
        rig = Rig(sim=sim, t0=t)
        rig.run(0.1)
        assert rig.tick("e") != [("engage",)]
        assert "refused" in rig.events[-1]
        return
    rig = Rig()
    rig.engage()
    rig.feedback_on = False  # had feedback, now none for 3 s
    rig.run(2.0)
    assert rig.tick("e") != [("engage",)] and "refused" in rig.events[-1]
    rig.run(1.1)
    assert rig.tick("e") != [("engage",)]  # asks for a second e
    rig.run(3.2)
    assert rig.tick("e") != [("engage",)]  # too late: asks again
    rig.run(1.0)
    assert rig.tick("e") != [
        ("engage",)
    ]  # second e within 3 s; the word is still needed (control was seen)
    assert rig.tick(words=["restarted"]) == [("engage",)]


def test_only_engage_has_start():
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.5)
    m.drive = None
    rig.tick(msgs=[m.frame(PLANNER_POSE, hold=rig.hold(), mode="planner", snapshot=snap(None))])
    rig.until(lambda: rig.core.status().mode == "planner")
    commands = rig.sim.commands()
    assert commands[0] == {"start": True, "stop": False, "planner": True}
    assert all(not c["start"] and not c["stop"] for c in commands[1:])
    assert {c["planner"] for c in commands[1:]} == {False, True}
    assert not any(a[0] == "engage" for _, actions in rig.log[2:] for a in actions)


def test_engage_refused_while_deploy_publishes_state_and_after_restart():
    rig = Rig()
    rig.engage()
    rig.run(1.0)
    assert rig.tick("e") != [("engage",)]
    # a restarted console: refused for 5.5 s, even with no feedback at all
    rig2 = Rig(core=dict(restart=True))
    rig2.run(1.0)
    assert rig2.tick("e") == [] and "5.5 s" in rig2.events[-1]
    rig2.run(4.0)
    assert rig2.tick("e") == []


def test_engage_after_seen_control_needs_typed_restarted():
    rig = Rig()
    rig.ready_in_pose()
    rig.feedback_on = (
        False  # the console's feedback receiver is closed; the deploy still controls in POSE
    )
    rig.run(3.2)
    for keys in ("e", "e"):
        assert "engage" not in kinds(rig.tick(keys))
    rig.run(0.5)
    assert all(not c["start"] for c in rig.sim.commands()[1:])
    assert rig.sim.deploy.ref_source == "pose" and not rig.sim.deploy.stopped
    assert rig.tick(words=["restarted"]) == [("engage",)]


def test_engage_retires_pending_switch_first():
    rig = Rig()
    rig.engage()
    m = rig.mod()
    m.accept()
    rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose")])
    rig.sim.deploy.restart()  # the deploy restarted while the POSE switch is pending
    rig.run(3.2)
    assert rig.core.status().mode == "pending_pose"
    rig.tick("e")
    rig.tick("e")
    assert rig.tick(words=["restarted"]) == [("engage",)]
    n_engage = len(rig.sim.commands()) - 1
    rig.run(1.0)
    commands = rig.sim.commands()
    assert commands[n_engage] == {"start": True, "stop": False, "planner": True}
    assert all(c["planner"] for c in commands[n_engage:])  # no POSE command after the engage
    assert rig.sim.deploy.mode == "planner" and not rig.sim.deploy.stopped
    status = rig.core.status()
    assert status.accepted is None and status.mode == "planner"
    assert m.frame(pose(0.0)).session in rig.core._retired


def test_restart_freeze_cleared_with_first_rebased_frame():
    for order in ("release_first", "frame_first"):
        rig = restarted("pose", token=0.2)
        rig.run(5.6)
        m = rig.mod("m1")
        m.seq = 40
        m.accept(snap("raise", phase="LOOP_FROZEN"))
        deploy_packet = rig.core.status().last_packet
        rebased = m.frame(pose(np.asarray(deploy_packet.token) + 0.05), snapshot=snap("raise"))
        if order == "release_first":
            rig.tick(msgs=[m.release()])
            assert rig.core.status().freeze_id is not None  # nothing to apply it with yet
            assert poses(rig.tick()) == [deploy_packet.token]
            actions = rig.tick(msgs=[rebased])
        else:
            assert poses(rig.tick(msgs=[rebased])) == [deploy_packet.token]
            actions = rig.tick(msgs=[m.release()])
        assert poses(actions) == [rebased.pose.token], order
        status = rig.core.status()
        assert status.freeze_id is None and status.executed_seq == rebased.seq


def test_first_rebased_frame_beyond_slew_refused():
    rig = restarted("pose", token=0.2)
    rig.run(5.6)
    m = rig.mod("m1")
    m.accept()
    far = m.frame(pose(0.3))  # 0.1 from the deploy's packet
    actions = rig.tick(msgs=[far, m.release()])
    assert poses(actions) == [pose(0.2).token]
    status = rig.core.status()
    assert (
        status.dropped_seq == far.seq and status.fault is not None and status.freeze_id is not None
    )


def test_restart_in_planner_with_idle_controller_releases_without_frame():
    rig = restarted("planner")
    rig.run(5.6)
    m = rig.mod("m1")
    m.accept(snap(None, phase="IDLE"))
    rig.tick(msgs=[m.release()])
    assert rig.core.status().freeze_id is None
    # a take-over aborted before its switch: the release carries the outstanding frame as cancel_seq
    rig2 = restarted("planner")
    rig2.run(5.6)
    m2 = rig2.mod("m1")
    m2.accept(
        snap("frozen", phase="LOOP_FROZEN", frozen_stage="stance", cursor=("planner token", 20, 50))
    )
    rig2.tick(msgs=[m2.release(cancel_seq=7)])
    status = rig2.core.status()
    assert status.freeze_id is None and status.dropped_seq == 7
    # a controller in a loop without a cancel waits for its rebased frame
    rig3 = restarted("planner")
    rig3.run(5.6)
    m3 = rig3.mod("m1")
    m3.accept(snap("stance", phase="LOOP_MOTION", cursor=("planner token", 20, 50)))
    rig3.tick(msgs=[m3.release()])
    assert rig3.core.status().freeze_id is not None


def test_no_snapshot_after_restart_holds_only():
    rig = restarted("pose", token=0.2, countdown_s=2.0)
    rig.run(5.6)
    m = rig.mod("m1")
    m.accept()
    m.alive = False  # the module dies before its first rebased frame
    rig.run(1.2)
    assert rig.core.status().recovery
    for actions in [*rig.run(3.0), rig.tick("l"), *rig.run(1.0)]:
        assert actions == [("pose", pose(0.2).token, pose(0.2).hands)]
    assert any("l refused" in e for e in rig.events)


def test_refused_handback_reported_dropped():
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    f = m.frame(PLANNER_POSE, mode="planner", snapshot=snap(None, phase="COMPLETED"))
    rig.tick(msgs=[f])
    status = rig.core.status()
    assert status.dropped_seq == f.seq and "hand-back refused" in status.fault
    assert status.freeze_cause == "guard"


def test_pose_confirmed_only_after_command_with_active_0_and_echo():
    rig, m = planner_rig()
    rig.sim.deploy._drop_commands = 1000  # the deploy never switches
    rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose")])
    before = dict(rig.fb)
    t = rig.t
    core = rig.core
    # feedback that repeats the index seen before the command, showing POSE and the echo: not proof
    stale = dict(before, planner_reference_active=[0.0], token_state=list(PLANNER_POSE.token))
    assert stale["index"] == core._gate.index
    core.tick(t + 0.01, "", [(stale, b"", t + 0.01)], [])
    assert core.status().mode == "pending_pose"
    newer = int(rig.fb["index"]) + 1
    # after the command, POSE, but another token: not confirmed
    wrong = dict(rig.fb, index=newer, planner_reference_active=[0.0], token_state=[0.9] * 64)
    core.tick(t + 0.015, "", [(wrong, b"", t + 0.015)], [])
    assert core.status().mode == "pending_pose"
    # after the command, still PLANNER with the same token (the echo alone proves nothing)
    same = dict(rig.fb, index=newer + 1, planner_reference_active=[1.0])
    core.tick(t + 0.016, "", [(same, b"", t + 0.016)], [])
    assert core.status().mode == "pending_pose"
    good = dict(
        rig.fb,
        index=newer + 2,
        planner_reference_active=[0.0],
        token_state=list(PLANNER_POSE.token),
    )
    core.tick(t + 0.018, "", [(good, b"", t + 0.018)], [])
    assert core.status().mode == "pose"


def test_pending_pose_switch_follows_the_deploys_echo():
    """The deploy's planner token moves by one quantum (0.0625) after the module captured it: the pose packet of the
    switch tick and of every pending tick is the newest echo, so POSE starts on the deploy's own token."""
    rig, m = planner_rig()
    d = rig.sim.deploy
    d._drop_commands = 10  # the deploy stays in PLANNER for 10 more commands
    d.planner_token = d.planner_token + 0.0625  # after the capture, before the switch frame
    assert poses(rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose")])) == [
        pytest.approx(rig.fb["token_state"], abs=1e-6)
    ]
    followed = 0
    for i in range(30):
        if i == 4:
            d.planner_token = d.planner_token + 0.0625  # again, while the switch is pending
        last = rig.fb["token_state"]
        actions = rig.tick()
        if rig.fb["planner_reference_active"][0] < 0.5:
            break
        assert kinds(actions) == ["pose", "mode"]
        assert poses(actions)[0] == pytest.approx(rig.fb["token_state"], abs=1e-6)
        followed += 1
    assert followed >= 9
    # the first token the deploy uses in POSE is within one slew step of its last planner token
    assert np.abs(np.asarray(rig.fb["token_state"]) - np.asarray(last)).max() <= 0.05 + 1e-6
    rig.until(lambda: rig.core.status().mode == "pose", limit=5)
    assert rig.core.status().fault is None
    held = np.asarray(d.planner_token, np.float32)
    assert np.abs(np.asarray(rig.core.status().last_packet.token) - held).max() <= 1e-6
    assert np.asarray(poses(rig.tick())[0]) == pytest.approx(
        held, abs=1e-6
    )  # no frame: the same packet


def test_lost_pose_command_with_unchanged_echo_not_confirmed():
    rig, m = planner_rig()
    rig.sim.deploy.drop_next_command()
    rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose")])
    rig.tick()  # the deploy's feedback after the lost command: PLANNER, echo = the sent planner token
    assert rig.fb["token_state"] == pytest.approx(list(PLANNER_POSE.token), abs=1e-6)
    assert rig.core.status().mode == "pending_pose"
    rig.until(lambda: rig.core.status().mode == "pose", limit=20)


def test_planner_confirmed_after_command_with_active_1():
    rig = Rig(deploy=dict(planner_init_s=0.3))
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.tick(msgs=[m.frame(PLANNER_POSE, hold=rig.hold(), mode="planner", snapshot=snap(None))])
    rig.tick()
    assert rig.core.status().mode == "pending_planner"
    rig.run(0.2)  # the planner initializes: feedback after the command still shows active 0
    assert rig.core.status().mode == "pending_planner"
    rig.until(lambda: rig.core.status().mode == "planner", limit=20)
    assert rig.fb["planner_reference_active"] == [1.0]


def test_planner_request_without_hold_refused_stays_pose():
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    last = rig.core.status().last_packet
    rig.tick(msgs=[m.frame(PLANNER_POSE, mode="planner", snapshot=snap(None))])
    for actions in rig.run(1.0):
        assert actions == [("pose", last.token, last.hands)]
    assert rig.core.status().mode == "pose" and rig.sim.deploy.mode == "pose"


def test_hold_sent_before_planner_command():
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    hold = rig.hold()
    last_blend_tick = pose(np.asarray(PLANNER_POSE.token) + 0.01)
    first = rig.tick(
        msgs=[m.frame(last_blend_tick, hold=hold, mode="planner", snapshot=snap(None))]
    )
    assert kinds(first) == ["pose", "planner"] and first[1][2] == hold
    assert first[0] == ("pose", last_blend_tick.token, last_blend_tick.hands)
    second = rig.tick()
    assert kinds(second) == ["pose", "planner", "mode"] and second[2] == ("mode", True)


def test_planner_retry_needs_agreement():
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    hold = rig.hold()
    rig.tick(msgs=[m.frame(PLANNER_POSE, hold=hold, mode="planner", snapshot=snap(None))])
    rig.sim.deploy.drop_next_command()  # the first PLANNER command is lost
    assert ("mode", True) in rig.tick()
    rig.sim.push_arm(0.2, 0.6)  # the arm is pushed before the retry
    pushed = rig.run(0.5)
    for actions in pushed:
        assert kinds(actions) == ["planner"]  # holds go on, no command
        assert actions[0][2] == hold  # the same hold, no new one
    assert rig.core.status().mode == "pending_planner"
    rig.until(lambda: rig.core.status().mode == "planner", limit=30)
    assert rig.core.status().fault is None


def _handback_after_restart(delay_s: float) -> tuple[Rig, Mod, float]:
    """A console restart during a trial: the restart holds were measured with the arm pushed by 0.2 rad. The module
    run is accepted again, rebases, drives, and asks for the hand-back `delay_s` after the restart window."""
    rig = restarted("pose", token=0.2)
    rig.sim.push_arm(0.2, 5.5)
    rig.run(5.6)
    last_restart_hold = max(t for t, actions in rig.log if "planner" in kinds(actions))
    m = rig.mod("m1")
    m.seq = 10
    m.accept()
    p = rig.core.status().last_packet
    rig.tick(msgs=[m.frame(p, snapshot=snap("stance")), m.release()])
    assert rig.core.status().freeze_id is None
    m.drive = (p, snap("stance"))
    rig.run(delay_s - 0.1)
    m.drive = None
    rig.tick(msgs=[m.frame(p, hold=rig.hold(), mode="planner", snapshot=snap(None))])
    return rig, m, last_restart_hold


@pytest.mark.parametrize(
    "case", ["no_new_hold_while_disagree", "restart_then_6s", "restart_hold_disagrees_2s"]
)
def test_hold_history_agreement(case):
    if case == "no_new_hold_while_disagree":
        # the frame's hold agrees when it is first sent; then the arm is pushed and the joints disagree with it
        # (a hold that disagrees already when it is first sent is refused: see
        # test_first_handback_hold_must_agree_with_the_joints_measured_now)
        rig = Rig(core=dict(agreement_limit_s=2.0))
        m = rig.ready_in_pose()
        rig.run(0.2)
        m.drive = None
        rig.tick()
        pushed_hold = rig.hold()
        first = rig.tick(
            msgs=[m.frame(PLANNER_POSE, hold=pushed_hold, mode="planner", snapshot=snap(None))]
        )
        assert kinds(first) == ["pose", "planner"]
        rig.sim.push_arm(0.2, 3.0)
        for actions in rig.run(1.9):
            assert kinds(actions) == ["pose", "planner"] and actions[1][2] == pushed_hold
        rig.run(0.2)
        status = rig.core.status()
        assert "no hold agreement" in status.fault and status.mode == "pose"
        assert ("mode", True) not in [a for _, actions in rig.log for a in actions]
        return
    if case == "restart_then_6s":
        rig, m, _ = _handback_after_restart(6.0)
        assert kinds(rig.log[-1][1]) == ["pose", "planner"]  # the old holds left the history
        assert ("mode", True) in rig.tick()
        rig.until(lambda: rig.core.status().mode == "planner", limit=30)
        return
    rig, m, last_restart_hold = _handback_after_restart(2.0)
    asked = rig.t
    rig.until(lambda: "planner" in kinds(rig.log[-1][1]), limit=400)
    first_hold = rig.t
    for t, actions in rig.log:
        if asked <= t < first_hold:
            assert kinds(actions) == [
                "pose"
            ]  # the restart hold is not sent again; the pose packet goes on
    assert first_hold - last_restart_hold > 5.0 - 1e-6
    assert first_hold - asked < 5.0
    rig.until(lambda: rig.core.status().mode == "planner", limit=30)
    assert rig.core.status().fault is None


def test_switch_frame_acknowledged_after_command():
    rig, m = planner_rig()
    a = m.frame(PLANNER_POSE)
    rig.tick(msgs=[a])
    rig.tick(" ")
    sw = m.frame(PLANNER_POSE, mode="pose")
    rig.tick(msgs=[sw])
    assert rig.core.status().executed_seq == a.seq  # not executed: no command yet
    actions = rig.tick(msgs=[m.release()])
    assert ("mode", False) in actions and rig.core.status().executed_seq == sw.seq
    # a hand-back frame: acknowledged with its PLANNER command, not with its first hold
    rig.until(lambda: rig.core.status().mode == "pose")
    hb = m.frame(PLANNER_POSE, hold=rig.hold(), mode="planner", snapshot=snap(None))
    rig.tick(msgs=[hb])
    assert rig.core.status().executed_seq == sw.seq
    assert ("mode", True) in rig.tick() and rig.core.status().executed_seq == hb.seq


def test_unconfirmed_2s_fault_keeps_sending():
    rig, m = planner_rig()
    rig.sim.deploy._drop_commands = 10_000
    rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose")])
    rig.run(1.9)
    assert rig.core.status().fault is None
    rig.run(0.2)
    status = rig.core.status()
    assert "not confirmed" in status.fault and status.freeze_cause == "guard"
    for actions in rig.run(0.5):
        assert kinds(actions) == ["pose", "mode"]


def test_mode_command_repeated_each_tick_until_confirmed():
    rig, m = planner_rig()
    rig.sim.deploy.drop_next_command()
    n0 = len(rig.sim.commands())
    rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose")])
    rig.until(lambda: rig.core.status().mode == "pose", limit=20)
    sent = [actions for _, actions in rig.log[-rig.n :] if ("mode", False) in actions]
    received = rig.sim.commands()[n0:]
    assert len(sent) >= 2 and len(received) >= 1  # the first one was lost
    assert all(c == {"start": False, "stop": False, "planner": False} for c in received)
    assert rig.sim.deploy.mode == "pose" and not rig.sim.deploy.stopped
    assert ("mode", False) not in rig.tick()  # confirmed: the command stops


def test_restart_index_drops_session_and_engage():
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.3)
    rig.sim.deploy.restart()
    rig.sim.deploy._start_flag = True  # the new deploy is in control: its index starts again at 0
    rig.run(0.1)
    status = rig.core.status()
    assert not status.engaged and status.accepted is None and status.mode == "none"
    assert "deploy restarted" in status.fault and status.freeze_cause == "guard"
    assert m.session in rig.core._retired
    for actions in rig.run(0.5):
        assert actions == []  # nothing that could start the new deploy
    assert rig.tick("e") == []
    assert rig.tick("a", msgs=[rig.mod("m5", 5.0).hello()]) == []
    assert rig.core.status().accepted is None


def test_quit_rule():
    rig, m = planner_rig()
    assert rig.core.quit_check(rig.t) == "ok"
    rig.sim.deploy._drop_commands = 10_000
    rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose")])
    assert rig.core.quit_check(rig.t) == "refused"  # a switch is pending
    rig2 = Rig()
    rig2.ready_in_pose()
    assert rig2.core.quit_check(rig2.t) == "confirm"
    rig3 = Rig(core=dict(restart=True))
    rig3.tick()
    assert rig3.core.quit_check(rig3.t) == "refused"  # restart window


def test_restart_window_sends_deploy_packet_and_hold():
    rig = restarted("pose", token=0.2)
    actions = rig.tick()
    assert kinds(actions) == ["pose", "planner"]
    assert actions[0] == ("pose", pose(0.2).token, pose(0.2).hands)
    assert actions[1][2].feedback_index == rig.fb["index"]
    rig.tick("a", msgs=[rig.mod("m1").hello()])
    assert rig.core.status().accepted is None  # a refused in the window
    rig.run(5.5)
    assert kinds(rig.tick()) == [
        "pose"
    ]  # after the window: only the packet of the mode the feedback reports
    # a hold that cannot be built never stops the pose packet
    rig2 = restarted("pose", token=0.2)
    rig2.sim.deploy.hold_enabled = True
    fb = dict(
        rig2.sim.step(rig2.t + TICK)[0][0], base_quat=[0, 0, 0, 0], base_quat_measured=[0, 0, 0, 0]
    )
    actions = rig2.core.tick(rig2.t + TICK, "", [(fb, b"", rig2.t + TICK)], [])
    assert kinds(actions) == ["pose"]


def _restart_holds(rig: Rig, seconds: float, drift: float = 0.0) -> list:
    """The planner holds a restart window sends while the measured arm joints drift by `drift` rad per tick."""
    holds = []
    for k in range(round(seconds / TICK)):
        if drift:
            rig.sim.push_arm(drift * (k + 1), 1.0)
        holds += [a[2] for a in rig.tick() if a[0] == "planner"]
    return holds


@pytest.mark.parametrize("mode", ["planner", "pose"])
def test_restart_window_repeats_one_hold_while_the_arm_drifts(mode):
    """Re-measured every tick, a deploy in PLANNER would take each new hold and the arm would follow its own sag
    (simulation: 0.37-0.75 rad in 5.5 s). The hold is measured once per window; the pose packet still follows the
    deploy's echo every tick."""
    rig = restarted(mode, token=0.2)
    holds = _restart_holds(rig, 5.4, drift=0.002)
    assert len(holds) == round(5.4 / TICK)
    assert all(h == holds[0] for h in holds)
    # the arm did drift: a fresh measurement would differ
    assert rig.hold().measured != holds[0].measured
    assert len(rig.core._history.entries) == 1  # one hold in the 5 s history


def test_new_restart_window_measures_a_fresh_hold():
    first = restarted("planner")
    held = _restart_holds(first, 1.0)[0]
    first.sim.push_arm(0.1, 10.0)  # the arm moved before the console crashed again
    second = Rig(
        core=dict(restart=True, saved_state={"accepted": "m1"}),
        console_id="c3",
        sim=first.sim,
        t0=first.t,
    )
    first_tick = [a[2] for a in second.tick() if a[0] == "planner"]
    # measured from this window's feedback
    assert first_tick and first_tick[0].measured == second.hold().measured
    assert first_tick[0] != held
    assert all(h == first_tick[0] for h in _restart_holds(second, 1.0))


def test_restart_hold_measurement_retried_after_a_failure():
    rig = restarted("planner")
    t = rig.t + TICK
    good = rig.sim.step(t)[0][0]
    bad = dict(good, base_quat=[0, 0, 0, 0], base_quat_measured=[0, 0, 0, 0])  # no valid heading
    assert kinds(rig.core.tick(t, "", [(bad, b"", t)], [])) == ["pose"]
    t += TICK
    good = rig.sim.step(t)[0][0]
    actions = rig.core.tick(t, "", [(good, b"", t)], [])
    assert kinds(actions) == ["pose", "planner"]
    assert actions[1][2].feedback_index == good["index"]
    rig.t = t
    assert all(h == actions[1][2] for h in _restart_holds(rig, 1.0, drift=0.002))


def test_telemetry_gate_holds_frames():
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    last = rig.core.status().last_packet
    rig.feedback_on = False
    rig.run(0.52)  # the newest feedback is older than 0.5 s
    f = m.frame(pose(np.asarray(PLANNER_POSE.token) + 0.02), snapshot=snap("stance"))
    for actions in [
        rig.tick(msgs=[f]),
        *rig.run(0.9),
    ]:  # (over 1 s the frame is refused: see the review-2 test)
        assert actions == [("pose", last.token, last.hands)]
    assert not rig.core.status().recovery  # a frame the console holds back is no stall
    rig.feedback_on = True
    assert poses(rig.tick()) == [f.pose.token]


def test_engage_not_confirmed_in_5s_faults():
    rig = Rig()
    rig.sim.deploy.drop_next_command()  # the engage is lost
    assert rig.tick("e") == [("engage",)]
    rig.run(4.9)
    assert rig.core.status().fault is None and not rig.core.status().engaged
    rig.run(0.2)
    assert "engage not confirmed" in rig.core.status().fault


# ---- Codex branch review 1 (2026-12-22) ---------------------------------------------------------------------------


def _frozen_with_waiting_frame():
    rig, m = pose_rig()
    a = m.frame(pose(0.01))
    rig.tick(msgs=[a])
    rig.tick(" ")
    b = m.frame(pose(0.02))
    rig.tick(msgs=[b])  # waits, frozen
    return rig, m, a, b


@pytest.mark.parametrize("release_tick", ["same", "next"])
def test_space_wins_over_a_release_issued_before_it(release_tick):
    """Finding 2: a release of the latched human freeze, issued before a new SPACE, arrives in the tick of that SPACE
    or one tick later. The stop stays (a new freeze id) and the waiting frame is not sent."""
    rig, _m, a, b = _frozen_with_waiting_frame()
    old = rig.core.status().freeze_id
    release = _m.release()
    if release_tick == "same":
        actions = rig.tick(" ", msgs=[release])
    else:
        rig.tick(" ")
        actions = rig.tick(msgs=[release])
    status = rig.core.status()
    assert status.freeze_cause == "human" and status.freeze_id not in (None, old)
    assert poses(actions) == [a.pose.token] and status.executed_seq == a.seq
    actions = rig.tick(msgs=[_m.release()])  # the newest id releases
    assert rig.core.status().freeze_id is None and poses(actions) == [b.pose.token]


def test_agent_stop_over_a_human_freeze_voids_the_older_release():
    """Finding 2: the agent's stop is a human stop too: a release of the id before it does nothing."""
    rig, m, a, _b = _frozen_with_waiting_frame()
    old = rig.core.status().freeze_id
    actions = rig.tick(msgs=[m.ctl(stop_request=True), m.release(freeze_id=old)])
    assert rig.core.status().freeze_id not in (None, old) and poses(actions) == [a.pose.token]


def test_space_voids_a_pending_restart_release():
    """Finding 2: a release that waits for the first rebased frame (console restart) does not clear a SPACE that came
    after it."""
    rig = restarted("pose", token=0.2)
    rig.run(5.6)
    m = rig.mod("m1")
    m.seq = 40
    m.accept(snap("raise", phase="LOOP_FROZEN"))
    deploy_packet = rig.core.status().last_packet
    rig.tick(msgs=[m.release()])  # waits for the first rebased frame
    rig.tick(" ")
    rebased = m.frame(pose(np.asarray(deploy_packet.token) + 0.05), snapshot=snap("raise"))
    actions = rig.tick(msgs=[rebased])
    status = rig.core.status()
    assert poses(actions) == [deploy_packet.token]
    assert status.freeze_cause == "human" and status.executed_seq is None
    assert poses(rig.tick(msgs=[m.release()])) == [
        rebased.pose.token
    ]  # the newest id, the frame waits


def test_engage_refused_while_an_engage_is_outstanding():
    """Finding 4: before the first feedback, a second `e` (key repeat) sends no second start command; after the 5 s
    fault the retry is row 4 of the engage table (e, e within 3 s, the word)."""
    rig = Rig()
    rig.feedback_on = False  # the deploy's first feedback has not reached the console yet
    assert rig.tick("ee") == [("engage",)]
    for _ in range(5):
        assert rig.tick("e") == []
    assert "engage is outstanding" in rig.events[-1]
    assert [c["start"] for c in rig.sim.commands()] == [True]
    rig.run(5.1)
    assert rig.core.status().fault == "engage not confirmed in 5 s"
    assert (
        rig.tick("e") == [] and rig.tick("e") == []
    )  # asks; the second e; the word is still needed
    assert [c["start"] for c in rig.sim.commands()] == [True]
    assert rig.tick(words=["restarted"]) == [("engage",)]


def test_pose_not_confirmed_without_mode_telemetry():
    """Finding 5: feedback after the command with the sent token but no `planner_reference_active` proves nothing."""
    rig, m = planner_rig()
    rig.sim.deploy._drop_commands = 1000  # the deploy never switches
    rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose")])
    t, core = rig.t, rig.core
    for n, value in enumerate(([], [0.5], "x", [0.0, 0.0]), start=1):
        bad = dict(rig.fb, index=int(rig.fb["index"]) + n, planner_reference_active=value)
        core.tick(t + 0.001 * n, "", [(bad, b"", t + 0.001 * n)], [])
        assert core.status().mode == "pending_pose", value
    missing = {k: v for k, v in rig.fb.items() if k != "planner_reference_active"}
    missing["index"] = int(rig.fb["index"]) + 9
    core.tick(t + 0.01, "", [(missing, b"", t + 0.01)], [])
    assert core.status().mode == "pending_pose"


def test_switch_token_is_the_echo_also_without_hand_targets():
    """Finding 6: the switch packet's token is the deploy's echoed token; the hand target fields are not needed for it."""
    rig, m = planner_rig()
    d = rig.sim.deploy
    d.planner_token = d.planner_token + 0.0625  # after the module captured the planner token
    rig.tick()
    fb = {k: v for k, v in rig.fb.items() if k != "left_hand_q_target"}
    fb["index"] = int(fb["index"]) + 1
    t = rig.t + TICK
    actions = rig.core.tick(t, "", [(fb, b"", t)], [m.frame(PLANNER_POSE, mode="pose")])
    assert kinds(actions) == ["pose", "mode"]
    assert poses(actions)[0] == pytest.approx(fb["token_state"], abs=1e-6)


@pytest.mark.parametrize("echo", ["missing", "nan", "short", "above_bound"])
def test_switch_refused_without_a_usable_echo(echo):
    """Finding 6: no usable echoed token: the POSE switch is refused, nothing is sent with the captured token."""
    rig, m = planner_rig()
    fb = dict(rig.fb, index=int(rig.fb["index"]) + 1)
    if echo == "missing":
        del fb["token_state"]
    else:
        fb["token_state"] = {
            "nan": [float("nan")] * 64,
            "short": [0.0] * 63,
            "above_bound": [1.3] * 64,
        }[echo]
    t = rig.t + TICK
    f = m.frame(PLANNER_POSE, mode="pose")
    actions = rig.core.tick(t, "", [(fb, b"", t)], [f])
    status = rig.core.status()
    assert "mode" not in kinds(actions) and "pose" not in kinds(actions)
    assert status.mode == "planner" and status.dropped_seq == f.seq
    assert status.freeze_cause == "guard" and "echo" in status.fault


def test_index_rollback_with_incompatible_payload_is_a_restart():
    """Finding 7: an index that goes back is a deploy restart also when the message is otherwise incompatible."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    bad = dict(rig.fb, index=1, left_hand_feedback_valid=False)
    t = rig.t + TICK
    assert rig.core.tick(t, "", [(bad, b"", t)], m.auto(0)) == []
    status = rig.core.status()
    assert status.accepted is None and "deploy restarted" in status.fault
    good = dict(
        rig.fb, index=int(rig.fb["index"]) + 5
    )  # a compatible index above the old one hides nothing
    assert rig.core.tick(t + TICK, "", [(good, b"", t + TICK)], []) == []
    assert rig.core.status().mode == "none"


def test_first_handback_hold_must_agree_with_the_joints_measured_now():
    """Finding 8: a module hold measured before the arm moved is not sent: the hand-back is refused (the module then
    measures a fresh hold on resume)."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.tick()
    stale = rig.hold()
    rig.sim.push_arm(0.2, 5.0)  # the arm moves 0.2 rad after the hold was measured
    rig.tick()
    f = m.frame(PLANNER_POSE, hold=stale, mode="planner", snapshot=snap(None, phase="COMPLETED"))
    for actions in [rig.tick(msgs=[f]), *rig.run(0.2)]:
        assert kinds(actions) == ["pose"]
    status = rig.core.status()
    assert status.mode == "pose" and status.dropped_seq == f.seq
    assert "hand-back refused" in status.fault and status.freeze_cause == "guard"


def test_pose_frame_beyond_one_slew_step_refused_in_pose():
    """Finding 9: in confirmed POSE a frame more than one slew step from the last pose packet sent is refused."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.tick()
    last = rig.core.status().last_packet
    ok = m.frame(pose(np.asarray(last.token) + 0.05))
    assert poses(rig.tick(msgs=[ok])) == [ok.pose.token]
    far = m.frame(pose(np.asarray(ok.pose.token) + 0.125))
    assert poses(rig.tick(msgs=[far])) == [ok.pose.token]
    status = rig.core.status()
    assert status.dropped_seq == far.seq and status.executed_seq == ok.seq
    assert status.freeze_cause == "guard" and "slew" in status.fault


def test_frame_held_while_the_deploy_echo_is_behind():
    """Finding 9: the deploy does not take the pose packets (its echoed token stays): the console sends at most two
    slew steps ahead of the echo, holds the next frame (no fault, no drop), and goes on when the echo catches up."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.tick()
    d = rig.sim.deploy
    start = np.asarray(rig.core.status().last_packet.token)
    take_pose, d._on_pose = d._on_pose, lambda raw, now: None  # pose packets are lost on the way
    f1, f2, f3 = (m.frame(pose(start + 0.05 * k)) for k in (1, 2, 3))
    assert poses(rig.tick(msgs=[f1])) == [f1.pose.token]
    assert poses(rig.tick(msgs=[f2])) == [f2.pose.token]
    for actions in [rig.tick(msgs=[f3]), *rig.run(0.2)]:
        assert poses(actions) == [f2.pose.token]  # 0.15 from the echo: held
    status = rig.core.status()
    assert status.executed_seq == f2.seq and status.dropped_seq is None
    assert status.fault is None and status.freeze_id is None and not status.recovery
    d._on_pose = take_pose
    rig.until(lambda: rig.core.status().executed_seq == f3.seq, limit=4)
    assert rig.core.status().fault is None


def test_late_frame_after_the_loss_deadline_is_not_executed():
    """Finding 11: the 1 s deadline is judged before the tick's messages: a frame that comes after it is dropped."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    token = rig.core.status().last_packet.token
    m.alive = False
    rig.run(1.0)  # exactly 1.0 s after the last message: not lost yet
    assert not rig.core.status().recovery
    late = m.frame(PLANNER_POSE)
    actions = rig.tick(msgs=[late, m.ctl(keepalive=True)])  # 1.02 s
    status = rig.core.status()
    assert status.recovery and status.accepted is None and status.executed_seq != late.seq
    assert poses(actions) == [token]


# ---- Codex branch review 2 (2026-12-22) -----------------------------------------------------------------------------


def _stall(rig: Rig, seconds: float) -> None:
    """The console process does not tick for `seconds` (its next tick comes that much later)."""
    rig.t = round(rig.t + seconds, 6)


def test_agent_stop_queued_during_a_console_stall_is_applied_before_the_retire():
    """Finding 2a: the console stalls for 1.5 s; the stop of the accepted session is in the same batch. The session is
    lost, but its stop is latched first: the recovery has a human stop and never lowers by itself."""
    rig = Rig()
    m = rig.ready_in_pose()
    m.drive = (pose(READY.token, READY.hands), snap("ready"))
    rig.until(lambda: rig.core.status().last_packet == m.drive[0], limit=200)
    m.alive = False
    token = rig.core.status().last_packet.token
    _stall(rig, 1.5)
    rig.tick(msgs=[m.ctl(stop_request=True)])
    status = rig.core.status()
    assert status.recovery and status.freeze_cause == "human"
    for actions in rig.run(62.0):
        assert poses(actions) == [token]
    assert any("no automatic lowering" in e for e in rig.events)


@pytest.mark.parametrize("stalled", [1.5, 61.0])
def test_console_stall_restarts_the_countdown_from_its_return(stalled):
    """Finding 2c: after a stall of the console itself the recovery holds for the full countdown from the console's
    return: no motion packet at once, also when the stall was longer than the countdown."""
    rig = Rig()
    m = rig.ready_in_pose()
    m.drive = (pose(READY.token, READY.hands), snap("ready"))
    rig.until(lambda: rig.core.status().last_packet == m.drive[0], limit=200)
    m.alive = False
    token = rig.core.status().last_packet.token
    _stall(rig, stalled)
    back = rig.t
    rig.tick()
    assert rig.core.status().recovery
    rig.until(lambda: poses(rig.log[-1][1]) != [token], limit=round(61.0 / 0.02))
    assert 60.0 <= round(rig.t - back, 6) < 60.0 + 0.021


def test_console_stall_during_a_recovery_restarts_its_countdown():
    """Finding 2c: the recovery was counting (and one that was lowering): after a console stall it holds again for the
    full countdown from the return."""
    rig = Rig()
    m = rig.ready_in_pose()
    m.drive = (pose(READY.token, READY.hands), snap("ready"))
    rig.until(lambda: rig.core.status().last_packet == m.drive[0], limit=200)
    m.alive = False
    rig.run(1.1)
    rig.tick("l")
    rig.run(0.5)  # lowering
    assert poses(rig.log[-1][1]) != poses(rig.log[-2][1])
    _stall(rig, 5.0)
    back = rig.t
    held = poses(rig.tick())
    assert held == poses(rig.log[-2][1])  # the last packet again: no step on the return
    rig.until(lambda: poses(rig.log[-1][1]) != held, limit=round(61.0 / 0.02))
    assert 60.0 <= round(rig.t - back, 6) < 60.0 + 0.021


@pytest.mark.parametrize("mode", [["1"], "1", [True], [1.0, 1.0], [float("nan")], None, [0.5]])
def test_malformed_mode_confirms_nothing(mode):
    """Finding 3: a mode that is not one clean number 0 or 1 is incompatible for the gate and for `planner_active`
    alike: POSE is not confirmed by it."""
    rig = Rig()
    rig.engage()
    rig.sim.deploy._drop_commands = (
        10_000  # the POSE command never arrives: the switch stays pending
    )
    m = rig.mod()
    m.accept()
    rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose")])
    rig.run(0.1)
    assert rig.core.status().mode == "pending_pose"
    fb = {**rig.fb, "planner_reference_active": mode, "index": rig.fb["index"] + 1}
    assert not planner_active(fb)
    rig.core.tick(rig.t + 0.001, "", [(fb, b"", rig.t + 0.001)], [])
    assert rig.core.status().mode == "pending_pose"


@pytest.mark.parametrize("token", [["x"] * 64, "abc", [[1.0] * 64, "y"], [True] * 64, None])
def test_malformed_echo_during_the_pending_switch_keeps_the_switch_packet(token):
    """Finding 9: a token echo that is not 64 clean numbers confirms nothing and raises nothing; the console keeps
    sending the switch packet."""
    rig = Rig()
    rig.engage()
    rig.sim.deploy._drop_commands = (
        10_000  # the POSE command never arrives: the switch stays pending
    )
    m = rig.mod()
    m.accept()
    rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose")])
    before = rig.run(0.1)[-1]
    fb = {
        **rig.fb,
        "planner_reference_active": [0.0],
        "token_state": token,
        "index": rig.fb["index"] + 1,
    }
    actions = rig.core.tick(rig.t + 0.001, "", [(fb, b"", rig.t + 0.001)], [])
    assert rig.core.status().mode == "pending_pose" and actions == before


def test_persistent_echo_lag_freezes_and_cancels_the_waiting_frame():
    """Finding 5: the deploy's echo stays behind for more than the module-loss deadline (1 s): the waiting frame is
    refused (dropped, fault, guard freeze) and never executed, also when the echo comes back later."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.tick()
    d = rig.sim.deploy
    start = np.asarray(rig.core.status().last_packet.token)
    take_pose, d._on_pose = d._on_pose, lambda raw, now: None  # pose packets are lost on the way
    f1, f2, f3 = (m.frame(pose(start + 0.05 * k)) for k in (1, 2, 3))
    rig.tick(msgs=[f1])
    rig.tick(msgs=[f2])
    rig.tick(msgs=[f3])
    rig.run(0.9)
    assert rig.core.status().fault is None and rig.core.status().dropped_seq is None
    rig.until(lambda: rig.core.status().fault is not None, limit=10)
    status = rig.core.status()
    assert "behind" in status.fault and status.dropped_seq == f3.seq
    assert status.freeze_cause == "guard" and status.accepted == m.session
    d._on_pose = take_pose
    for actions in rig.run(1.0):
        assert poses(actions) == [f2.pose.token]  # the minute-old (here: second-old) frame is gone
    assert rig.core.status().executed_seq == f2.seq


def test_pending_planner_after_a_console_stall_restarts_the_hold_sequence():
    """Finding 8 (changed in review 4: no retry by itself): PLANNER was commanded and is not confirmed; the console
    stalls for more than the hold history (5 s). It sends nothing and says so. `l`: it measures a new hold from
    fresh feedback, sends it before a new PLANNER command, and PLANNER is confirmed."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.sim.deploy._drop_commands = 10_000  # the PLANNER command is lost during the stall
    rig.run(0.2)
    m.drive = None
    rig.tick(msgs=[m.frame(PLANNER_POSE, hold=rig.hold(), mode="planner", snapshot=snap(None))])
    rig.until(lambda: rig.core.status().mode == "pending_planner", limit=10)
    _stall(rig, 5.12)
    rig.tick()
    rig.sim.deploy._drop_commands = 0
    assert all(kinds(a) == [] for a in rig.run(1.0))
    assert any("l measures the hold again" in e for e in rig.events)
    rig.tick("l")
    sent = [kinds(a) for a in rig.run(1.0)]
    assert ["planner", "mode"] in sent or ["pose", "planner", "mode"] in sent
    first_hold = next(n for n, k in enumerate(sent) if "planner" in k)
    first_mode = next(n for n, k in enumerate(sent) if "mode" in k)
    assert first_hold <= first_mode
    rig.until(lambda: rig.core.status().mode == "planner", limit=100)
    assert rig.sim.deploy.ref_source == "planner"


def test_agent_stop_that_arrives_just_after_the_retire_still_holds():
    """Finding 2a, the same race one tick later: the session was retired in the tick before its stop arrives. The stop
    of a session this console held is still a human stop: the recovery does not lower by itself."""
    rig = Rig()
    m = rig.ready_in_pose()
    m.drive = (pose(READY.token, READY.hands), snap("ready"))
    rig.until(lambda: rig.core.status().last_packet == m.drive[0], limit=200)
    m.alive = False
    rig.until(lambda: rig.core.status().recovery, limit=60)
    rig.tick(msgs=[m.ctl(stop_request=True)])
    assert rig.core.status().freeze_cause == "human"
    other = rig.mod("m2", run_started=2.0)
    rig.tick(
        msgs=[other.ctl(stop_request=True)]
    )  # a session this console never held: dropped, as before
    assert rig.core.status().freeze_id.endswith("-f1")


def test_frame_that_waits_for_fresh_telemetry_is_not_executed_late():
    """Finding 5, the same class: a frame that waits because the deploy feedback is stale is refused after the
    module-loss deadline (1 s); it is not executed when the feedback comes back later."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.tick()
    last = rig.core.status().last_packet
    rig.feedback_on = False
    rig.run(0.6)  # the newest feedback is older than 0.5 s
    frame = m.frame(pose(np.asarray(last.token) + 0.05))
    rig.tick(msgs=[frame])
    rig.run(0.9)
    assert rig.core.status().fault is None
    rig.until(lambda: rig.core.status().fault is not None, limit=10)
    status = rig.core.status()
    assert "telemetry" in status.fault and status.dropped_seq == frame.seq
    rig.feedback_on = True
    for actions in rig.run(0.5):
        assert poses(actions) == [last.token]


# ---- Codex branch review 3 (2026-12-22) -----------------------------------------------------------------------------


def _waiting_frame(rig: Rig, m: Mod):
    """POSE, the module quiet; returns (the console's last packet, a frame one slew step from it)."""
    rig.run(0.2)
    m.drive = None
    rig.tick()
    last = rig.core.status().last_packet
    return last, m.frame(pose(np.asarray(last.token) + 0.05))


def test_frame_is_not_executed_when_the_echo_recovers_after_the_limit():
    """Finding A: the frame waits 1.02 s for the echo; the echo is back in that very tick. The wait is judged before
    the frame is executed: refused."""
    rig = Rig()
    m = rig.ready_in_pose()
    last, f1 = _waiting_frame(rig, m)
    d = rig.sim.deploy
    take_pose, d._on_pose = d._on_pose, lambda raw, now: None
    f2, f3 = (m.frame(pose(np.asarray(last.token) + 0.05 * k)) for k in (2, 3))
    rig.tick(msgs=[f1])
    rig.tick(msgs=[f2])
    rig.tick(msgs=[f3])  # 0.15 from the echo: it waits
    rig.run(0.98)
    assert rig.core.status().fault is None
    d._on_pose = take_pose  # the echo follows again from the next feedback on
    rig.run(0.2)
    status = rig.core.status()
    assert (
        status.executed_seq == f2.seq and status.dropped_seq == f3.seq and "behind" in status.fault
    )
    assert f3.pose.token not in [p for _, a in rig.log for p in poses(a)]


def test_frame_is_not_executed_when_feedback_recovers_after_the_limit():
    """Finding A: the same for stale feedback that comes back just after the limit."""
    rig = Rig()
    m = rig.ready_in_pose()
    last, frame = _waiting_frame(rig, m)
    rig.feedback_on = False
    rig.run(0.6)
    rig.tick(msgs=[frame])
    rig.run(1.0)  # exactly at the limit: still waiting
    assert rig.core.status().fault is None
    rig.feedback_on = True
    rig.run(0.2)
    assert rig.core.status().dropped_seq == frame.seq and rig.core.status().fault is not None
    assert frame.pose.token not in [p for _, a in rig.log for p in poses(a)]


def test_frame_is_not_executed_after_a_short_console_stall_past_the_limit():
    """Finding A: the frame waits 0.6 s for feedback, then the console stalls 0.9 s (no module loss). The frame is
    1.5 s old when feedback is fresh again: refused."""
    rig = Rig()
    m = rig.ready_in_pose()
    last, frame = _waiting_frame(rig, m)
    rig.feedback_on = False
    rig.run(0.6)
    rig.tick(msgs=[frame])
    rig.run(0.6)
    rig.feedback_on = True
    _stall(rig, 0.9)
    rig.tick(msgs=[m.ctl(keepalive=True)])
    rig.run(0.2)
    assert rig.core.status().dropped_seq == frame.seq and not rig.core.status().recovery
    assert frame.pose.token not in [p for _, a in rig.log for p in poses(a)]


def test_frame_that_waited_under_a_freeze_is_sent_on_resume():
    """Finding A, the other side: the time under a freeze is not waiting time (a human resumes it)."""
    rig = Rig()
    m = rig.ready_in_pose()
    last, frame = _waiting_frame(rig, m)
    rig.tick(" ", msgs=[frame])
    rig.run(3.0)
    assert poses(rig.tick(msgs=[m.release()])) == [frame.pose.token]


def test_restarted_console_keeps_the_saved_session_until_it_is_accepted_again():
    """Finding B: the restarted console has not accepted the module run again yet. Its own saved state still names
    that run, so a second restart can accept it too."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    saved = rig.core.saved_state()
    assert saved["accepted"] == m.session
    second = ConsoleCore(console_id="c2", ready=READY, restart=True, saved_state=saved)
    second.tick(rig.t + 1.0, "", [], [])
    again = second.saved_state()
    assert again["accepted"] == m.session and again["run_started"] == saved["run_started"]
    third = ConsoleCore(console_id="c3", ready=READY, restart=True, saved_state=again)
    assert any(m.session in e for e in third.events())


def test_h_is_refused_while_the_arm_is_lowering():
    """Finding D: `h` during the lowering does not stop it; the console says so and names SPACE."""
    rig = Rig()
    m = rig.ready_in_pose()
    m.drive = (pose(READY.token, READY.hands), snap("ready"))
    rig.until(lambda: rig.core.status().last_packet == m.drive[0], limit=200)
    m.alive = False
    rig.run(1.1)
    rig.tick("l")
    rig.run(0.3)
    rig.events.clear()
    before = poses(rig.log[-1][1])
    assert poses(rig.tick("h")) != before  # the lowering goes on
    assert any("h refused" in e and "SPACE" in e for e in rig.events)
    assert not any("holding with no limit" in e for e in rig.events)
    held = poses(rig.tick(" "))
    assert poses(rig.tick()) == held


def test_no_countdown_lines_under_a_human_stop():
    """Finding D: with a human stop latched the console says once that nothing lowers by itself; no "goes down in
    N s" line follows, not at the deadline and not after `+`."""
    rig = Rig()
    m = rig.ready_in_pose()
    m.drive = (pose(READY.token, READY.hands), snap("ready"))
    rig.until(lambda: rig.core.status().last_packet == m.drive[0], limit=200)
    m.alive = False
    rig.run(1.1)
    rig.events.clear()
    rig.tick(" ")
    rig.run(62.0)
    rig.tick("+")
    rig.run(1.0)
    assert (
        sum("no automatic lowering" in e for e in rig.events) == 2
    )  # at the stop, and as the answer to `+`
    assert not any("goes down in" in e for e in rig.events)


def test_l_without_a_recovery_says_so():
    """Finding F, `l` is never silent: without a recovery the console says why nothing happens."""
    rig = Rig()
    rig.ready_in_pose()
    rig.events.clear()
    rig.tick("l")
    assert any(e.startswith("l ignored") for e in rig.events)


def test_pending_planner_with_a_disagreeing_hold_l_measures_again():
    """Finding F: PLANNER is commanded, not confirmed; the arm then stays 0.07 rad off the hold. After the switch
    deadline the console says that `l` measures again. `l`: the old hold leaves the history, a new hold is measured,
    sent before the command, and PLANNER is confirmed."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.sim.deploy._drop_commands = 10_000  # the PLANNER command is lost
    rig.tick(msgs=[m.frame(PLANNER_POSE, hold=rig.hold(), mode="planner", snapshot=snap(None))])
    rig.until(lambda: rig.core.status().mode == "pending_planner", limit=10)
    old = next(a[2] for a in rig.log[-1][1] if a[0] == "planner")
    rig.sim.push_arm(0.07, 1000.0)
    m.alive = False
    rig.run(4.0)
    assert rig.core.status().recovery and rig.core.status().mode == "pending_planner"
    assert all(
        "mode" not in kinds(a) for _, a in rig.log[-50:]
    )  # no command while the hold disagrees
    assert any("l measures the hold again" in e for e in rig.events)
    rig.sim.deploy._drop_commands = 0
    rig.tick("l")
    rig.until(lambda: rig.core.status().mode == "planner", limit=round(8.0 / TICK))
    new = rig.core.status().last_packet
    assert new != old and rig.sim.deploy.ref_source == "planner"


def test_retired_session_is_named_in_the_status():
    """Finding G: the status names the retired sessions, so a module that never saw its acceptance can renew."""
    rig = Rig()
    m = rig.ready_in_pose()
    m.alive = False
    rig.until(lambda: rig.core.status().recovery, limit=60)
    assert rig.core.status().retired == [m.session]


def test_stop_of_a_retired_session_is_applied_only_briefly_and_only_for_the_last_one():
    """Review 3, note: the stop of the session retired last is applied for 1 s (the module-loss deadline) after the
    retirement; later, or from a session retired before it, it is dropped."""
    rig = Rig()
    m = rig.ready_in_pose()
    m.alive = False
    rig.until(lambda: rig.core.status().recovery, limit=60)
    rig.run(1.1)
    rig.tick(msgs=[m.ctl(stop_request=True)])
    assert rig.core.status().freeze_id is None


def test_feedback_with_a_broken_quaternion_does_not_crash_the_console():
    """Finding E: `base_quat` / `reference_heading_quat` that are not four numbers: no hold from that message, no
    exception."""
    rig = Rig()
    rig.engage()
    rig.run(0.2)
    for field in ("base_quat", "reference_heading_quat"):
        for value in ({}, "abcd", [True] * 4, [[1.0, 0.0], [0.0]]):
            rig.t = round(rig.t + TICK, 6)
            fb = {**rig.sim.step(rig.t)[-1][0], field: value}
            rig.core.tick(rig.t, "", [(fb, b"", rig.t)], [])
    assert rig.core.status().mode == "planner"


def test_pending_planner_with_a_disagreeing_hold_and_a_live_module_goes_back_to_pose():
    """Finding F with the module alive (changed in review 4): no key. After the switch deadline with a hold that
    disagrees, the console itself goes back to POSE under the guard freeze; the module's next hand-back frame, after
    its resume, brings a fresh hold, and PLANNER is confirmed."""
    rig, m = _pending_planner_disagreeing()
    rig.run(2.5)
    status = rig.core.status()
    assert status.mode == "pose" and status.freeze_cause == "guard" and not status.recovery
    assert any("resume" in e and "hand-back" in e for e in rig.events)
    rig.sim.deploy._drop_commands = 0
    rig.run(5.1)  # the old hold left the history
    rig.tick(msgs=[m.release()])
    rig.tick(msgs=[m.frame(None, hold=rig.hold(), mode="planner", snapshot=snap(None))])
    rig.until(lambda: rig.core.status().mode == "planner", limit=100)


# ---- review 3, the adversarial pass: lines that tell the truth about motion -----------------------------------------


def test_recovery_in_pending_planner_announces_no_lowering():
    """PLANNER commanded, not confirmed, module lost: nothing will lower (the arm is down). No "goes down in" line,
    no "countdown over: lowering"."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.sim.deploy._drop_commands = 10_000
    rig.tick(msgs=[m.frame(PLANNER_POSE, hold=rig.hold(), mode="planner", snapshot=snap(None))])
    rig.until(lambda: rig.core.status().mode == "pending_planner", limit=10)
    m.alive = False
    rig.run(63.0)
    assert rig.core.status().recovery
    assert not any("goes down" in e or "lowering" in e for e in rig.events)


def test_recovery_in_confirmed_planner_says_nothing_to_lower():
    rig = Rig()
    rig.engage()
    m = rig.mod()
    m.accept()
    m.alive = False
    rig.run(63.0)
    assert rig.core.status().recovery
    assert any("nothing to lower" in e for e in rig.events)
    assert not any("goes down" in e or "countdown over" in e for e in rig.events)
    rig.events.clear()
    rig.tick("l")
    assert any("l ignored: nothing to lower" in e for e in rig.events)


def test_restarted_console_without_a_session_says_that_it_only_holds():
    """A restarted console finds the deploy in POSE and has no session to accept (no saved one, or a dead module):
    it lowers nothing, and it says so with the way back."""
    rig = Rig()
    rig.ready_in_pose()
    rig.run(0.2)
    rig.core = ConsoleCore(console_id="c2", ready=READY, restart=True)
    rig.events.clear()
    rig.run(6.0)
    assert rig.core.status().mode == "pose"
    assert any("only holds" in e and "way back" in e for e in rig.events)


def test_stall_line_names_a_countdown_only_when_there_is_one():
    rig = Rig()
    rig.engage()
    rig.run(0.2)
    rig.events.clear()
    _stall(rig, 1.5)
    rig.tick()
    assert any("CONSOLE STALLED" in e for e in rig.events)
    assert not any("countdown" in e for e in rig.events)


def test_frame_behind_a_pose_switch_that_is_not_confirmed_is_refused_after_the_limit():
    """Finding A, the same class: a frame that waits behind a pending POSE switch has the same clock. The switch is
    confirmed after 1.5 s; the frame (1.5 s old) is not executed then."""
    rig = Rig()
    rig.engage()
    m = rig.mod()
    m.accept()
    rig.sim.deploy._drop_commands = 75  # the POSE command is taken after 1.5 s
    rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose", snapshot=snap("stance"))])
    assert rig.core.status().mode == "pending_pose"
    late = m.frame(PLANNER_POSE, snapshot=snap("stance"))
    rig.tick(msgs=[late])
    rig.until(lambda: rig.core.status().mode == "pose", limit=200)
    status = rig.core.status()
    assert status.dropped_seq == late.seq and "POSE" in status.fault


# ---- Codex branch review 4 (2026-12-22) -----------------------------------------------------------------------------


def _late_planner_command(rig: Rig) -> None:
    """The lost PLANNER command reaches the deploy after all, with the hold that was sent beside it."""
    hold = next(a[1] for _, acts in reversed(rig.log) for a in acts if a[0] == "planner")
    rig.sim.deploy._drop_commands = 0
    rig.sim.link.send_planner(hold)
    rig.sim.link.send_mode(True)


def _pending_planner_disagreeing() -> tuple[Rig, Mod]:
    """PLANNER commanded and lost on the wire; the arm then stays 0.07 rad off the hold."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.sim.deploy._drop_commands = 10_000
    rig.tick(msgs=[m.frame(PLANNER_POSE, hold=rig.hold(), mode="planner", snapshot=snap(None))])
    rig.until(lambda: rig.core.status().mode == "pending_planner", limit=10)
    rig.sim.push_arm(0.07, 1000.0)
    return rig, m


def test_l_is_no_retry_before_the_pending_switch_deadline():
    """Finding 2: `l` does not end a PLANNER switch that is still inside its deadline, with or without a module."""
    for dead in (False, True):
        rig, m = _pending_planner_disagreeing()
        m.alive = not dead
        rig.run(1.5 if dead else 0.5)
        assert rig.core.status().recovery is dead
        rig.tick("l")
        rig.run(0.1)
        assert rig.core.status().mode == "pending_planner", dead


def test_late_planner_confirmation_after_the_console_went_back_to_pose():
    """Finding 2: the console went back to POSE (deadline, hold disagrees). The PLANNER command then arrives at the
    deploy after all. The console sees PLANNER in the feedback and takes it as the confirmation: no pose frame is
    sent into PLANNER, no new hand-back runs."""
    rig, m = _pending_planner_disagreeing()
    rig.run(2.5)
    assert rig.core.status().mode == "pose"
    _late_planner_command(rig)
    rig.until(
        lambda: rig.core.status().mode == "planner", limit=100
    )  # the planner starts, then reports active
    assert any("PLANNER confirmed" in e for e in rig.events)


def test_late_planner_confirmation_during_the_recovery_retry():
    """Finding 2, the recovery: `l` started the retry (the old hold expires first). PLANNER is confirmed late, before
    the new hold: the recovery ends in PLANNER and commands nothing more."""
    rig, m = _pending_planner_disagreeing()
    m.alive = False
    rig.run(4.0)
    rig.tick("l")
    assert rig.core.status().mode == "pose"
    _late_planner_command(rig)
    rig.until(
        lambda: rig.core.status().mode == "planner", limit=100
    )  # the planner starts, then reports active
    n = len(rig.log)
    rig.run(8.0)
    assert all("mode" not in kinds(a) for _, a in rig.log[n:])


def test_late_planner_confirmation_acknowledges_a_new_hand_back_frame():
    """Finding 2: the module's new hand-back frame waits (un-commanded) when the late confirmation comes: the frame
    is acknowledged as done, not left open and not refused."""
    rig, m = _pending_planner_disagreeing()
    rig.run(2.5)
    rig.tick(msgs=[m.release()])
    frame = m.frame(None, hold=rig.hold(), mode="planner", snapshot=snap(None))
    rig.tick(msgs=[frame])  # it waits: the old hold is still in the history and disagrees
    rig.run(0.1)
    assert rig.core.status().executed_seq != frame.seq and rig.core.status().mode == "pose"
    _late_planner_command(rig)
    rig.until(lambda: rig.core.status().mode == "planner", limit=100)
    rig.run(0.1)
    status = rig.core.status()
    assert status.mode == "planner" and status.executed_seq == frame.seq and status.fault is None


def test_engage_voids_the_saved_session_and_its_waiting_hello():
    """Finding 6: a restarted console has a saved session and its Hello waits. The operator engages (the deploy was
    started again). The run of before is not accepted without a new Hello, and the state file names no session."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    saved = rig.core.saved_state()
    core = ConsoleCore(console_id="c2", ready=READY, restart=True, saved_state=saved)
    t = rig.t + 10.0
    core.tick(t, "", [], [Hello("c2", m.session, 1.0, None)])
    assert core.status().waiting == [m.session]
    core._engage(t)
    assert core.status().waiting == [] and core.saved_state()["accepted"] is None
    assert core.status().retired == [m.session]  # the module ends that run and sends a new one
    core.tick(t + 0.02, "a", [], [])
    assert core.status().accepted is None


def test_deploy_restart_voids_the_saved_session_and_its_waiting_hello():
    """Finding 6, the other way in: the feedback index goes back."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    core = ConsoleCore(
        console_id="c2", ready=READY, restart=True, saved_state=rig.core.saved_state()
    )
    core.tick(rig.t, "", [], [Hello("c2", m.session, 1.0, None)])
    core._on_deploy_restart()
    assert core.status().waiting == [] and core.saved_state()["accepted"] is None


def test_module_death_after_the_return_to_pose_still_hands_back():
    """Review 4, the state table: the hand-back attempt ended (POSE held, the lowering is complete), then the module
    dies. The recovery is not "only holds": the lowering is done, so it hands back to PLANNER (countdown or `l`)."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.sim.deploy._drop_commands = 10_000
    done = snap(None, phase="COMPLETED")
    rig.tick(msgs=[m.frame(PLANNER_POSE, hold=rig.hold(), mode="planner", snapshot=done)])
    rig.until(lambda: rig.core.status().mode == "pending_planner", limit=10)
    rig.sim.push_arm(0.07, 1000.0)
    rig.run(2.5)
    assert rig.core.status().mode == "pose"
    m.alive = False
    rig.run(1.2)
    assert rig.core.status().recovery
    assert not any("only holds" in e for e in rig.events)
    rig.sim.deploy._drop_commands = 0
    rig.tick("l")
    assert any("hand-back to PLANNER now" in e for e in rig.events)
    rig.until(lambda: rig.core.status().mode == "planner", limit=round(8.0 / TICK))


# ---- Codex branch review 5 ----------------------------------------------------------------------------------------


def _stance_under_drift(rig: Rig, m: Mod) -> list:
    """The take-over's 49 stance frames (the captured planner token) while the deploy's planner token moves by a
    quantum (0.0625) three times: (the actions, the echo) of each tick."""
    d = rig.sim.deploy
    out = []
    for k in range(49):
        if k in (10, 30, 47):
            d.planner_token = d.planner_token + 0.0625
        actions = rig.tick(msgs=[m.frame(PLANNER_POSE, snapshot=snap("stance"))])
        out.append((actions, list(rig.fb["token_state"])))
    return out


def test_every_pose_packet_in_planner_carries_the_echo():
    """Review 5, finding 1: the planner token drifts 0.1875 during the stance frames. Every pose packet the console
    sends while the feedback reports PLANNER (stance frames, switch tick) is the echo of its tick; the hands stay
    the frame's."""
    rig, m = planner_rig()
    ticks = _stance_under_drift(rig, m)
    ticks.append((rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose")]), list(rig.fb["token_state"])))
    assert "mode" in kinds(ticks[-1][0])
    for actions, echo in ticks[-6:]:  # the 100 ms before the POSE command, and its tick
        assert poses(actions) == [pytest.approx(echo, abs=1e-6)]
    assert all(
        a[2] == PLANNER_POSE.hands for actions, _ in ticks for a in actions if a[0] == "pose"
    )
    assert rig.core.status().fault is None


def test_pose_starts_near_the_echo_when_the_command_is_consumed_first():
    """Review 5, finding 1: the deploy takes the POSE command before the pose packet of the same tick, so the packet
    of the tick before (20 ms old) is its first POSE token. That token is within one quantum of the echo."""
    rig, m = planner_rig()
    _stance_under_drift(rig, m)
    apply = rig.sim.apply
    rig.sim.apply = (
        lambda actions, now: apply(  # the switch tick's pose packet arrives after its command
            [a for a in actions if a[0] != "pose" or "mode" not in kinds(actions)], now
        )
    )
    planner = np.asarray(rig.fb["token_state"])
    assert "mode" in kinds(rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose")]))
    rig.sim.apply = apply
    rig.until(lambda: rig.fb["planner_reference_active"][0] < 0.5, limit=20)
    assert np.abs(np.asarray(rig.fb["token_state"]) - planner).max() <= 0.0625 + 1e-6


def test_stance_frame_without_a_usable_echo_sends_no_pose_packet():
    """Review 5, finding 1: fresh feedback reports PLANNER and has no usable echo: a stance frame's captured token
    is not sent (no pose packet), and it is not the packet a later tick repeats."""
    rig, m = planner_rig()
    before = rig.core.status().last_packet
    fb = dict(rig.fb, index=int(rig.fb["index"]) + 1)
    del fb["token_state"]
    t = rig.t + TICK
    actions = rig.core.tick(t, "", [(fb, b"", t)], [m.frame(pose(0.2), snapshot=snap("stance"))])
    assert "pose" not in kinds(actions)
    assert rig.core.status().last_packet == before


def test_console_stall_aborts_an_uncommanded_recovery_hand_back():
    """Review 5, finding 4: the recovery's hand-back sent its hold; the console then stalls for 1.3 s. On its return
    the countdown starts again and no PLANNER command goes out; the hand-back starts again with `l`."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.tick(msgs=[m.frame(PLANNER_POSE, snapshot=snap(None, phase="COMPLETED"))])
    m.alive = False
    rig.until(lambda: rig.core.status().recovery, limit=80)
    rig.tick("l")
    assert any("hand-back: hold sent" in e for e in rig.events) and rig.core.status().mode == "pose"
    _stall(rig, 1.3)
    sent = [a for actions in rig.run(1.0) for a in actions]
    assert any("the countdown starts again" in e for e in rig.events)
    assert ("mode", True) not in sent and rig.core.status().mode == "pose"
    rig.tick("l")
    rig.until(lambda: rig.core.status().mode == "planner", limit=round(8.0 / TICK))


def test_hold_agreement_limit_also_ends_with_stale_feedback():
    """Review 5, a missing state: the hand-back waits for the hold agreement and the feedback stops. The 10 s limit
    (2 s here) still ends the wait: fault, POSE is held. It does not wait for the feedback to come back."""
    rig = Rig(core=dict(agreement_limit_s=2.0))
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.tick()
    hold = rig.hold()
    rig.tick(msgs=[m.frame(PLANNER_POSE, hold=hold, mode="planner", snapshot=snap(None))])
    rig.sim.push_arm(0.2, 1000.0)
    rig.run(0.2)
    assert rig.core.status().mode == "pose" and rig.core.status().fault is None
    rig.feedback_on = False
    rig.run(2.2)
    status = rig.core.status()
    assert "no hold agreement" in (status.fault or "") and status.mode == "pose"


def test_given_up_planner_command_is_not_sent_again_when_agreement_returns():
    """Review 5, table row 14: in a recovery the console said that no PLANNER command is sent. The arm then comes
    back to the hold: still no command by itself, also not under SPACE. `l` is the way on."""
    rig, m = _pending_planner_disagreeing()
    m.alive = False
    rig.until(lambda: any("l measures the hold again" in e for e in rig.events), limit=200)
    rig.sim.push_arm(0.0, 0.0)  # the arm is back on the hold
    rig.sim.deploy._drop_commands = 0
    sent = [a for actions in [*rig.run(0.5), rig.tick(" "), *rig.run(0.5)] for a in actions]
    assert ("mode", True) not in sent and rig.core.status().mode == "pending_planner"
    rig.tick("l")
    rig.until(lambda: rig.core.status().mode == "planner", limit=round(8.0 / TICK))


def test_given_up_planner_command_with_a_live_module_ends_in_pose_when_feedback_returns():
    """Review 5, table row 14, with a live module: the switch deadline passes while the hold disagrees and the
    feedback is stale. Feedback and agreement come back together: no PLANNER command; POSE is held under a guard
    freeze and the module's resume sends a new hand-back."""
    rig, _m = _pending_planner_disagreeing()
    rig.run(0.5)
    rig.feedback_on = False
    rig.run(0.9)  # stale, inside the module-loss deadline of the frame clock
    rig.run(1.0)
    rig.sim.push_arm(0.0, 0.0)
    rig.sim.deploy._drop_commands = 0
    rig.feedback_on = True
    sent = [a for actions in rig.run(0.5) for a in actions]
    status = rig.core.status()
    assert ("mode", True) not in sent
    assert status.mode == "pose" and status.freeze_cause == "guard" and not status.recovery


def test_console_stall_aborts_an_uncommanded_hand_back_of_a_module():
    """Review 5, finding 4, the module's own hand-back: it waits for the hold agreement and the console stalls for
    1.3 s. The stall retires the module (the loss rule), and the hand-back does not go on into the recovery: no
    PLANNER command on the return; the recovery holds POSE for its countdown."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.tick()
    f = m.frame(PLANNER_POSE, hold=rig.hold(), mode="planner", snapshot=snap(None))
    rig.tick(msgs=[f])
    rig.sim.push_arm(0.2, 0.1)  # no agreement yet; the arm is back when the console returns
    rig.run(0.06)
    _stall(rig, 1.3)
    sent = [a for actions in rig.run(1.0) for a in actions]
    status = rig.core.status()
    assert ("mode", True) not in sent and status.mode == "pose" and status.recovery


# ---- Codex branch review 6 ----------------------------------------------------------------------------------------


def test_suppressed_stance_packet_keeps_the_reported_last_packet():
    """Review 6, finding 3: the console's last packet is a measured PLANNER hold; the first stance frame comes with
    no usable echo. No pose packet goes out and the status still reports the hold as the last packet."""
    rig = Rig()
    m = rig.ready_in_pose()
    rig.run(0.2)
    m.drive = None
    rig.tick(msgs=[m.frame(PLANNER_POSE, hold=rig.hold(), mode="planner", snapshot=snap(None))])
    rig.until(
        lambda: rig.core.status().mode == "planner", limit=100
    )  # a hand-back: the last packet is its hold
    before = rig.core.status().last_packet
    assert isinstance(before, PlannerHold)
    fb = dict(rig.fb, index=int(rig.fb["index"]) + 1)
    del fb["token_state"]
    t = rig.t + TICK
    actions = rig.core.tick(t, "", [(fb, b"", t)], [m.frame(pose(0.2), snapshot=snap("stance"))])
    assert "pose" not in kinds(actions) and rig.core.status().last_packet == before


# ---- Codex branch review 7 ----------------------------------------------------------------------------------------


def test_switch_frame_of_a_stall_tick_is_not_executed():
    """Review 7, finding 1, the core's part (it held before: a guard for the console's new tick order). The core's
    time jumps by 1.2 s (the console's reads were slow) and the tick brings the POSE-switch frame with fresh
    feedback and no SPACE: a console stall. The module is retired at this tick and its frame is not executed."""
    rig, m = planner_rig()
    for _ in range(3):
        rig.tick(msgs=[m.frame(PLANNER_POSE, snapshot=snap("stance"))])
    _stall(rig, 1.2)
    actions = rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose")])
    assert "mode" not in kinds(actions) and rig.core.status().mode == "planner"
    assert any("CONSOLE STALLED" in e for e in rig.events) and rig.core.status().accepted is None


# ---- Codex branch review 8 ----------------------------------------------------------------------------------------


@pytest.mark.parametrize("to", ["pose", "planner"])
def test_stale_feedback_confirms_no_switch(to):
    """Review 8, finding 4: feedback that is 0.6 s old when the console reads it (a slow read) does not confirm a
    POSE or a PLANNER switch. Fresh feedback does."""
    if to == "pose":
        rig, m = planner_rig()
        rig.tick(msgs=[m.frame(PLANNER_POSE, mode="pose")])
    else:
        rig = Rig()
        m = rig.ready_in_pose()
        rig.run(0.2)
        m.drive = None
        rig.tick(msgs=[m.frame(PLANNER_POSE, hold=rig.hold(), mode="planner", snapshot=snap(None))])
        rig.until(lambda: rig.core.status().mode == "pending_planner", limit=10)
    assert rig.core.status().mode == f"pending_{to}"
    for _ in range(10):  # the deploy switched; every message is 0.6 s old when it is read
        rig.t = round(rig.t + TICK, 6)
        feedback = [(msg, raw, at - 0.6) for msg, raw, at in rig.sim.step(rig.t)]
        rig.sim.apply(rig.core.tick(rig.t, "", feedback, m.auto(0)), rig.t)
    assert rig.core.status().mode == f"pending_{to}"
    rig.until(lambda: rig.core.status().mode == to, limit=10)


# ---- Codex branch review 10 -----------------------------------------------------------------------------------------

WAITING_FRAMES = {  # the frame that occupies the slot when the module's fault report comes
    "stance": lambda rig, m: m.frame(PLANNER_POSE),
    "switch": lambda rig, m: m.frame(PLANNER_POSE, mode="pose"),
    "raise": lambda rig, m: m.frame(_step(rig), snapshot=snap("raise")),
    "episode": lambda rig, m: m.frame(_step(rig), snapshot=snap("episode", phase="LOOP_RUNNING")),
    "lowering": lambda rig, m: m.frame(_step(rig), snapshot=snap("lower")),
    "handback": lambda rig, m: m.frame(_step(rig), hold=rig.hold(), mode="planner"),
}


def _step(rig: Rig) -> PosePacket:
    last = rig.core.status().last_packet
    assert isinstance(last, PosePacket)
    return PosePacket(tuple(v + 0.03 for v in last.token), last.hands)


@pytest.mark.parametrize("kind", WAITING_FRAMES)
def test_fault_report_latches_over_a_frame_that_waits_in_the_slot(kind):
    """Review 10, finding 1, every frame kind: the console reads a frame and the module's fault report in one tick
    (the report comes while the frame is not executed yet). The report cannot take the slot, but its guard freeze
    is latched. The waiting frame keeps its rules; the resume cancels through the report's sequence, and the
    waiting frame is never executed."""
    rig = Rig()
    if kind in ("stance", "switch"):
        rig.engage()
        m = rig.mod()
        m.accept()
    else:
        m = rig.ready_in_pose()
    frame = WAITING_FRAMES[kind](rig, m)
    report = m.frame(freeze="module fault: RuntimeError: boom")
    commands = len(rig.sim.commands())
    rig.tick(msgs=[frame, report])
    status = rig.core.status()
    assert status.freeze_cause == "guard" and status.executed_seq != frame.seq
    rig.run(0.3)
    assert len(rig.sim.commands()) == commands and rig.core.status().executed_seq != frame.seq
    rig.tick(msgs=[m.release(report.seq)])
    rig.run(0.3)
    status = rig.core.status()
    assert status.freeze_id is None and status.dropped_seq == report.seq
    assert status.executed_seq != frame.seq and len(rig.sim.commands()) == commands
