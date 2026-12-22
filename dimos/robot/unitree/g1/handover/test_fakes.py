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

from collections.abc import Callable
import socket
import time
from typing import Any

import msgpack
import numpy as np
import pytest
import zmq

from dimos.robot.unitree.g1.handover.camera import decode_camera_message
from dimos.robot.unitree.g1.handover.deploy_link import DeployLink, FeedbackReceiver
from dimos.robot.unitree.g1.handover.lerobot_sonic_policy import (
    LeRobotSonicPolicyClient,
    lerobot_state,
)
from dimos.robot.unitree.g1.handover.planner_hold import (
    G1_UPPER_BODY_JOINT_INDICES,
    PlannerHold,
    encode_planner_hold,
    measured_hold,
)
from dimos.robot.unitree.g1.handover.rearm import make_vlm_call
from dimos.robot.unitree.g1.handover.telemetry import TelemetryGate, compatible
from dimos.robot.unitree.g1.handover.testing import (
    ARM_GAIN,
    PLANNER_TOKEN,
    FakeCamera,
    FakeDeploy,
    FakePolicyServer,
    FakeVlm,
    prime,
)
from dimos.robot.unitree.g1.sonic_reference import encode_command, encode_planner_idle

ARMS = slice(12, 29)


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def tok(value: float) -> list[float]:
    return [value] * 64


class Rig:
    """A sender (DeployLink, bound), a FakeDeploy and a FeedbackReceiver, all on free local ports."""

    def __init__(self, **deploy_kw: Any) -> None:
        ref, fb = free_port(), free_port()
        self.fb_port = fb
        self.link = DeployLink(f"tcp://127.0.0.1:{ref}")
        self.link.open()
        self.deploy = FakeDeploy(ref, fb, **deploy_kw).start()
        self.receiver = FeedbackReceiver(f"tcp://127.0.0.1:{fb}")
        self.messages: list[dict[str, Any]] = []
        prime(self.link._send, self.deploy)

    def close(self) -> None:
        self.receiver.close()
        self.deploy.stop()
        self.link.close()

    def pump(self) -> None:
        self.messages += [m for m, _, _ in self.receiver.poll()]

    def wait(
        self,
        cond: Callable[[dict[str, Any]], bool],
        timeout: float = 5.0,
        each: Callable[[], None] | None = None,
    ) -> dict[str, Any]:
        """The first message from now on that satisfies `cond`; `each` runs every 20 ms meanwhile."""
        seen = len(self.messages)
        deadline = time.monotonic() + timeout
        while True:
            self.pump()
            for m in self.messages[seen:]:
                if cond(m):
                    return m
            seen = len(self.messages)
            assert time.monotonic() < deadline, f"timeout; last: {self.messages[-1:]}"
            if each is not None:
                each()
            time.sleep(0.02)

    def run_for(self, seconds: float, each: Callable[[], None] | None = None) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.pump()
            if each is not None:
                each()
            time.sleep(0.02)
        self.pump()

    @property
    def latest(self) -> dict[str, Any]:
        self.pump()
        return self.messages[-1]

    def engage(self) -> dict[str, Any]:
        self.link.send_engage()
        return self.wait(lambda m: m["planner_reference_active"] == [1.0])

    def to_pose(self, token: float = 0.5, hands: list[float] | None = None) -> dict[str, Any]:
        """Switch to POSE the way the console does: the mode command and a pose packet on every tick."""
        hands = hands or [0.0] * 14

        def send() -> None:
            self.link.send_mode(planner=False)
            self.link.send_pose(tok(token), hands)

        return self.wait(lambda m: m["planner_reference_active"] == [0.0], each=send)

    def to_planner(self) -> dict[str, Any]:
        return self.wait(
            lambda m: m["planner_reference_active"] == [1.0],
            each=lambda: self.link.send_mode(planner=True),
        )


@pytest.fixture
def make_rig():
    rigs: list[Rig] = []

    def make(**kw: Any) -> Rig:
        rigs.append(Rig(**kw))
        return rigs[-1]

    yield make
    for rig in rigs:
        rig.close()


def hold_packet(rig: Rig, upper: float = 0.2, left: float = 0.4, right: float = 0.5) -> bytes:
    feedback = rig.latest
    base = measured_hold(feedback)
    hold = PlannerHold(
        upper_body=(upper,) * 17,
        left_hand=(left,) * 7,
        right_hand=(right,) * 7,
        yaw=base.yaw,
        measured=base.measured,
        feedback_index=base.feedback_index,
    )
    return encode_planner_hold(hold, feedback)


# ---- FakeDeploy ------------------------------------------------------------------------------------------------


def test_only_config_before_engage(make_rig):
    rig = make_rig()
    raw = zmq.Context.instance().socket(zmq.SUB)
    raw.setsockopt(zmq.LINGER, 0)
    raw.setsockopt(zmq.SUBSCRIBE, b"")
    raw.connect(f"tcp://127.0.0.1:{rig.fb_port}")
    try:
        got: list[bytes] = []
        end = time.monotonic() + 0.8
        while time.monotonic() < end:
            if raw.poll(50):
                got.append(bytes(raw.recv()))
        assert any(g.startswith(b"robot_config") for g in got)
        assert not any(g.startswith(b"g1_debug") for g in got)
    finally:
        raw.close()
    rig.pump()
    assert rig.messages == []


def test_mode_only_command_does_not_start(make_rig):
    rig = make_rig()
    rig.link.send_mode(planner=True)
    rig.link.send_mode(planner=False)
    rig.link.send_pose(tok(0.1), [0.0] * 14)
    rig.run_for(0.5)
    assert rig.messages == []  # control has not started: no state
    assert rig.engage()["index"] >= 0


def test_engage_gives_planner_state(make_rig):
    rig = make_rig()
    first = rig.engage()
    assert first["planner_reference_active"] == [1.0]
    assert np.allclose(first["token_state"], PLANNER_TOKEN)
    assert len(first["reference_heading_quat"]) == 4
    assert first["harness_planner_hold_enabled"] == [1.0]
    assert len(first["motor_torque"]) == 29 and len(first["body_q_measured_motor"]) == 29
    rig.run_for(0.3)
    indexes = [m["index"] for m in rig.messages]
    assert indexes == list(range(indexes[0], indexes[0] + len(indexes)))


def test_previous_source_keeps_control_until_usable_packet(make_rig):
    rig = make_rig()
    rig.engage()
    rig.link.send_mode(planner=False)
    rig.run_for(0.4)
    assert rig.deploy.mode == "pose"
    assert rig.latest["planner_reference_active"] == [1.0]  # the planner still owns the reference
    assert np.allclose(rig.latest["token_state"], PLANNER_TOKEN)
    rig.link.send_pose(tok(0.5), [0.0] * 14)
    done = rig.wait(lambda m: m["planner_reference_active"] == [0.0])
    assert np.allclose(done["token_state"], 0.5) and done["reference_heading_quat"] == []


def test_buffered_pose_packet_counts_only_when_younger_than_100ms(make_rig):
    rig = make_rig()
    rig.engage()
    rig.link.send_pose(tok(0.5), [0.0] * 14)
    rig.run_for(0.3)  # the buffered packet is now older than 100 ms
    rig.link.send_mode(planner=False)
    rig.run_for(0.4)
    assert rig.deploy.mode == "pose" and rig.latest["planner_reference_active"] == [1.0]
    rig.link.send_mode(planner=True)  # back: the planner was never left
    rig.run_for(0.2)
    assert rig.deploy.mode == "planner" and rig.latest["planner_reference_active"] == [1.0]
    rig.link.send_pose(tok(0.6), [0.0] * 14)
    time.sleep(0.03)  # younger than 100 ms when the command is processed
    rig.link.send_mode(planner=False)
    done = rig.wait(lambda m: m["planner_reference_active"] == [0.0], timeout=2)
    assert np.allclose(done["token_state"], 0.6)


def test_any_valid_v4_packet_completes_a_pending_handoff(make_rig):
    rig = make_rig()
    rig.engage()
    rig.link.send_mode(planner=False)
    rig.run_for(0.3)
    rig.link._send(b"pose" + b"junk")  # a packet that does not decode completes nothing
    rig.run_for(0.2)
    assert rig.latest["planner_reference_active"] == [1.0]
    rig.link.send_pose(
        list(PLANNER_TOKEN), [0.0] * 14
    )  # any valid packet, also one with the planner token
    done = rig.wait(lambda m: m["planner_reference_active"] == [0.0])
    assert np.allclose(done["token_state"], PLANNER_TOKEN)


def test_command_and_pose_are_separate_subscribers(make_rig):
    rig = make_rig()
    rig.engage()
    assert rig.deploy.subscribed_topics == (b"command", b"planner", b"pose")
    rig.link.send_pose(tok(0.2), [0.0] * 14)  # pose before the command
    rig.link.send_mode(planner=False)
    rig.wait(lambda m: m["planner_reference_active"] == [0.0])
    rig.to_planner()
    rig.link.send_mode(planner=False)  # command before the pose
    rig.link.send_pose(tok(0.3), [0.0] * 14)
    rig.wait(lambda m: m["planner_reference_active"] == [0.0])
    kinds = {kind for _, kind, _ in rig.deploy.received}
    assert kinds == {"command", "pose"}


def test_echo_of_planner_token_before_switch(make_rig):
    rig = make_rig()
    rig.engage()
    rig.run_for(0.3, each=lambda: rig.link.send_pose(list(PLANNER_TOKEN), [0.0] * 14))
    assert rig.deploy.mode == "planner"
    for m in rig.messages[-5:]:  # the echo equals the sent token, but nothing was switched
        assert m["planner_reference_active"] == [1.0] and np.allclose(
            m["token_state"], PLANNER_TOKEN
        )
    rig.link.send_mode(planner=False)
    done = rig.wait(
        lambda m: m["planner_reference_active"] == [0.0],
        each=lambda: rig.link.send_pose(list(PLANNER_TOKEN), [0.0] * 14),
    )
    assert np.allclose(done["token_state"], PLANNER_TOKEN)  # the same echo; only the flag says POSE


def test_dropped_mode_command_keeps_planner(make_rig):
    rig = make_rig()
    rig.engage()
    commands = sum(1 for _, kind, _ in rig.deploy.received if kind == "command")
    rig.deploy.drop_next_command()
    rig.link.send_mode(planner=False)
    rig.run_for(0.4, each=lambda: rig.link.send_pose(tok(0.5), [0.0] * 14))
    assert rig.deploy.mode == "planner" and rig.latest["planner_reference_active"] == [1.0]
    assert sum(1 for _, kind, _ in rig.deploy.received if kind == "command") == commands
    done = rig.to_pose(0.5)  # the repeated command works
    assert np.allclose(done["token_state"], 0.5)
    rig.link.send_mode(planner=False)  # a command for the mode already active does nothing
    rig.run_for(0.2, each=lambda: rig.link.send_pose(tok(0.7), [0.0] * 14))
    assert rig.latest["planner_reference_active"] == [0.0] and rig.deploy.stop_reason is None


def test_pose_handoff_limit_stops_control(make_rig):
    rig = make_rig(handoff_limit_s=0.4)
    rig.engage()
    rig.link.send_mode(planner=False)
    end = time.monotonic() + 3
    while not rig.deploy.stopped:
        assert time.monotonic() < end
        rig.pump()
        time.sleep(0.02)
    assert rig.deploy.stop_reason == "pose_handoff_timeout"
    rig.pump()
    count = len(rig.messages)
    rig.run_for(0.2)
    assert len(rig.messages) == count  # no more state after the stop


def test_planner_start_limit_stops_control(make_rig):
    rig = make_rig(planner_init_s=30.0, planner_limit_s=0.4)
    rig.link.send_engage()
    end = time.monotonic() + 3
    while not rig.deploy.stopped:
        assert time.monotonic() < end
        rig.pump()
        time.sleep(0.02)
    assert rig.deploy.stop_reason == "planner_init_timeout"
    assert all(m["planner_reference_active"] == [0.0] for m in rig.messages)


def test_default_limits_are_five_seconds():
    deploy = FakeDeploy(1, 2)
    assert deploy.handoff_limit_s == 5.0 and deploy.planner_limit_s == 5.0


def test_stop_command_stops_control(make_rig):
    rig = make_rig()
    rig.engage()
    rig.link._send(encode_command(start=False, stop=True, planner=True))
    end = time.monotonic() + 3
    while not rig.deploy.stopped:
        assert time.monotonic() < end
        time.sleep(0.02)
    assert rig.deploy.stop_reason == "stop_command"


def test_planner_initializes_without_hold_and_heading_is_empty(make_rig):
    rig = make_rig(planner_init_s=0.6)
    rig.link.send_engage()
    rig.wait(lambda m: m["planner_reference_active"] == [1.0])
    rig.to_pose(0.5)
    planner_packets = sum(1 for _, kind, _ in rig.deploy.received if kind == "planner")
    rig.link.send_mode(planner=True)
    rig.link.send_pose(tok(0.5), [0.0] * 14)
    during = rig.wait(lambda m: m["index"] > 0, each=None)
    rig.run_for(0.2)
    init = [m for m in rig.messages if m["planner_reference_active"] == [0.0]][-3:]
    assert init and all(
        m["reference_heading_quat"] == [] and np.allclose(m["token_state"], 0.5) for m in init
    )
    done = rig.wait(lambda m: m["planner_reference_active"] == [1.0])
    assert len(done["reference_heading_quat"]) == 4 and np.allclose(
        done["token_state"], PLANNER_TOKEN
    )
    assert sum(1 for _, kind, _ in rig.deploy.received if kind == "planner") == planner_packets
    assert during is not None


def test_reference_active_zero_in_pose_one_in_planner(make_rig):
    rig = make_rig()
    rig.engage()
    assert rig.to_pose()["planner_reference_active"] == [0.0]
    assert np.allclose(rig.latest["token_state"], 0.5)
    assert rig.to_planner()["planner_reference_active"] == [1.0]
    assert np.allclose(rig.latest["token_state"], PLANNER_TOKEN)


def test_planner_entry_clears_arm_and_hand_targets(make_rig):
    rig = make_rig()
    rig.engage()
    hands = [0.7] * 14
    rig.to_pose(1.0, hands)
    pose = rig.wait(lambda m: np.allclose(m["left_hand_q_target"], 0.7))
    assert np.allclose(pose["body_q_target"][ARMS], ARM_GAIN)
    # PLANNER with no hold: arms at the rest pose, hands at their default.
    rig.link.send_mode(planner=True)
    done = rig.wait(lambda m: m["planner_reference_active"] == [1.0])
    assert np.allclose(done["body_q_target"], 0.0) and np.allclose(done["left_hand_q_target"], 0.0)
    assert np.allclose(done["right_hand_q_target"], 0.0)
    # POSE again, then PLANNER with a hold sent first: arms and hands at the hold.
    rig.to_pose(1.0, hands)
    rig.link.send_planner(hold_packet(rig))
    time.sleep(0.05)
    rig.link.send_mode(planner=True)
    held = rig.wait(lambda m: m["planner_reference_active"] == [1.0])
    upper = np.zeros(29)
    upper[G1_UPPER_BODY_JOINT_INDICES] = 0.2
    assert np.allclose(held["body_q_target"], upper)
    assert np.allclose(held["left_hand_q_target"], 0.4) and np.allclose(
        held["right_hand_q_target"], 0.5
    )


def test_planner_message_is_usable_for_one_second_from_processing(make_rig):
    rig = make_rig()
    rig.engage()
    rig.to_pose(1.0)
    rig.link.send_planner(hold_packet(rig))
    rig.run_for(1.3)  # older than 1 s when PLANNER starts: not used
    rig.link.send_mode(planner=True)
    stale = rig.wait(lambda m: m["planner_reference_active"] == [1.0])
    assert np.allclose(stale["body_q_target"], 0.0)
    # Processing 0.6 s late: sent 1.2 s before the command, but only 0.6 s old when it counts.
    rig.deploy.delay_processing(0.6)
    rig.to_pose(1.0)
    rig.link.send_planner(hold_packet(rig))
    rig.run_for(1.2)
    rig.link.send_mode(planner=True)
    used = rig.wait(lambda m: m["planner_reference_active"] == [1.0])
    assert np.allclose(np.asarray(used["body_q_target"])[G1_UPPER_BODY_JOINT_INDICES], 0.2)


def test_drop_next_planner(make_rig):
    rig = make_rig()
    rig.engage()
    rig.to_pose(1.0)
    packet = hold_packet(rig)
    rig.deploy.drop_next_planner(2)
    rig.link.send_planner(packet)
    rig.link.send_planner(packet)
    rig.run_for(0.2)
    rig.link.send_planner(packet)  # the third arrives
    time.sleep(0.05)
    rig.link.send_mode(planner=True)
    held = rig.wait(lambda m: m["planner_reference_active"] == [1.0])
    assert sum(1 for _, kind, _ in rig.deploy.received if kind == "planner") == 1
    assert np.allclose(np.asarray(held["body_q_target"])[G1_UPPER_BODY_JOINT_INDICES], 0.2)


def test_hand_targets_this_tick_and_last_action_one_tick_older(make_rig):
    rig = make_rig()
    rig.engage()
    rig.to_pose(0.5, [0.1] * 14)
    rig.run_for(0.1, each=lambda: rig.link.send_pose(tok(0.5), [0.1] * 14))
    rig.run_for(0.2, each=lambda: rig.link.send_pose(tok(0.5), [0.9] * 14))
    pairs = [
        (a, b)
        for a, b in zip(rig.messages, rig.messages[1:], strict=False)
        if b["index"] == a["index"] + 1
    ]
    assert len(pairs) > 10
    for a, b in pairs:
        assert b["last_left_hand_action"] == a["left_hand_q_target"]
        assert b["last_right_hand_action"] == a["right_hand_q_target"]
    changed = [(a, b) for a, b in pairs if a["left_hand_q_target"] != b["left_hand_q_target"]]
    assert changed
    a, b = changed[-1]  # the target has the new value this tick, the action one tick later
    assert np.allclose(b["left_hand_q_target"], 0.9) and np.allclose(
        b["last_left_hand_action"], 0.1
    )


def test_hand_valid_flags_and_hold_flag(make_rig):
    rig = make_rig()
    first = rig.engage()
    assert first["left_hand_feedback_valid"] is True and first["right_hand_feedback_valid"] is True
    assert compatible(first)
    rig.deploy.hand_valid = False
    bad = rig.wait(lambda m: m["left_hand_feedback_valid"] is False)
    assert not compatible(bad)
    rig.deploy.hand_valid, rig.deploy.hold_enabled = True, False
    off = rig.wait(
        lambda m: m["harness_planner_hold_enabled"] == [0.0] and m["left_hand_feedback_valid"]
    )
    assert not compatible(off)


def test_measured_joints_follow_the_commanded_path(make_rig):
    rig = make_rig()
    rig.engage()
    rig.to_pose(1.0)
    pose = rig.wait(lambda m: np.allclose(m["body_q_measured_motor"][ARMS], ARM_GAIN, atol=1e-3))
    assert np.allclose(pose["body_q_measured_motor"][:12], 0.0)
    rig.link.send_planner(hold_packet(rig))
    time.sleep(0.05)
    rig.link.send_mode(planner=True)
    held = rig.wait(
        lambda m: m["planner_reference_active"] == [1.0]
        and np.allclose(
            np.asarray(m["body_q_measured_motor"])[G1_UPPER_BODY_JOINT_INDICES], 0.2, atol=1e-3
        )
    )
    assert np.allclose(held["body_q_measured_motor"], held["body_q"])


def test_feedback_is_what_the_consumers_read(make_rig):
    rig = make_rig()
    planner = rig.engage()
    gate = TelemetryGate()
    assert gate.observe(planner, 1.0) == "new" and gate.fresh(1.1)
    assert lerobot_state(planner, np.arange(7)).shape == (28,)
    hold = measured_hold(planner)
    assert len(hold.upper_body) == 17 and np.isclose(hold.yaw, 0.3)
    assert encode_planner_hold(hold, planner).startswith(b"planner")
    pose = rig.to_pose()
    assert encode_planner_hold(hold, pose).startswith(
        b"planner"
    )  # active 0: the neutral facing, no heading needed
    rig.deploy.motor_torque[25] = 3.5
    assert rig.wait(lambda m: m["motor_torque"][25] == 3.5)["motor_torque"][25] == 3.5


def test_restart_resets_index_and_state(make_rig):
    rig = make_rig()
    rig.engage()
    rig.run_for(0.3)
    last = rig.latest["index"]
    assert last > 5
    rig.deploy.restart()
    rig.run_for(0.4)
    count = len(rig.messages)
    rig.run_for(0.2)
    assert len(rig.messages) == count  # no state before the next engage
    gate = TelemetryGate()
    gate.observe(rig.messages[-1], 1.0)
    rig.engage()
    first = rig.messages[count]  # the first state after the new engage
    assert first["index"] == 0 and rig.deploy.mode == "planner"
    assert gate.observe(first, 2.0) == "restart"  # the index went back
    assert rig.deploy.stopped is False


def test_push_arm_offsets_the_measured_arm_then_returns(make_rig):
    rig = make_rig()
    rig.engage()
    rig.to_pose(1.0)
    rig.wait(lambda m: np.allclose(m["body_q_measured_motor"][ARMS], ARM_GAIN, atol=1e-3))
    rig.deploy.push_arm(0.3, 0.4)
    pushed = rig.wait(lambda m: m["body_q_measured_motor"][20] > ARM_GAIN + 0.2)
    assert np.isclose(pushed["body_q_measured_motor"][20], ARM_GAIN + 0.3, atol=1e-3)
    assert np.isclose(
        pushed["body_q_measured_motor"][13], ARM_GAIN, atol=1e-3
    )  # the waist is not pushed
    back = rig.wait(
        lambda m: np.isclose(m["body_q_measured_motor"][20], ARM_GAIN, atol=1e-3), timeout=2
    )
    assert np.allclose(back["body_q_measured_motor"][15:], ARM_GAIN, atol=1e-3)


def test_received_records_commands_planner_and_pose(make_rig):
    rig = make_rig()
    rig.engage()
    rig.link.send_planner(encode_planner_idle([0.0] * 7, [0.0] * 7))
    rig.link.send_pose(tok(0.25), [0.0] * 14)
    rig.run_for(0.2)
    got = {kind: fields for _, kind, fields in rig.deploy.received}
    assert got["command"] == {"start": True, "stop": False, "planner": True}
    assert got["planner"]["mode"] == 0 and got["pose"]["version"] == 4
    assert np.allclose(got["pose"]["token_state"], 0.25) and got["pose"]["frame_index"] == 0
    times = [t for t, _, _ in rig.deploy.received]
    assert times == sorted(times)


# ---- policy server, camera, VLM --------------------------------------------------------------------------------


def test_policy_server_answers_the_client():
    port = free_port()
    chunks = [np.full((10, 78), 0.1 * (n + 1), np.float32) for n in range(3)]
    with FakePolicyServer(port, lambda n: chunks[n], "fake-model") as server:
        client = LeRobotSonicPolicyClient("127.0.0.1", port, 3000)
        try:
            assert client.model == "fake-model" and client.image_key == "ego_view"
            assert client.image_shape == (3, 48, 64)
            observation = {
                "lerobot": {
                    "state": np.zeros(28, np.float32),
                    "image": np.full((48, 64, 3), 90, np.uint8),
                    "task": "pick drink bottle from the table and handover",
                }
            }
            for n in range(2):
                action, info = client.get_action(observation)
                assert action["motion_token"].shape == (1, 10, 64)
                assert np.allclose(action["motion_token"], 0.1 * (n + 1))
                assert info["model"] == "fake-model"
        finally:
            client.close()
        asked = [r for r in server.requests if r["op"] == "chunk"]
        assert (
            len(asked) == 2 and asked[0]["task"] == "pick drink bottle from the table and handover"
        )
        assert (
            len(asked[0]["states"][0]) == 28
            and asked[0]["images"][0]["ego_view"][:2] == b"\xff\xd8"
        )


def test_policy_server_reports_unknown_op():
    port = free_port()
    with FakePolicyServer(port, lambda n: np.zeros((1, 78), np.float32), "m"):
        sock = zmq.Context.instance().socket(zmq.REQ)
        sock.setsockopt(zmq.LINGER, 0)
        sock.connect(f"tcp://127.0.0.1:{port}")
        try:
            sock.send(msgpack.packb({"op": "nope"}))
            assert sock.poll(2000)
            assert "error" in msgpack.unpackb(sock.recv(), raw=False)
        finally:
            sock.close()


def test_camera_messages_decode_advance_and_pause():
    port = free_port()
    sub = zmq.Context.instance().socket(zmq.SUB)
    sub.setsockopt(zmq.LINGER, 0)
    sub.setsockopt(zmq.SUBSCRIBE, b"")
    sub.connect(f"tcp://127.0.0.1:{port}")
    try:
        with FakeCamera(port, key="ego_view", fps=60) as camera:
            stamps = []
            end = time.monotonic() + 5
            while len(stamps) < 5:
                assert time.monotonic() < end
                if sub.poll(100):
                    decoded = decode_camera_message(bytes(sub.recv()), "ego_view")
                    assert decoded is not None
                    stamp, rgb = decoded
                    stamps.append(stamp)
                    assert (
                        rgb.shape == (48, 64, 3) and rgb[..., 0].mean() > rgb[..., 2].mean()
                    )  # red in RGB
            assert stamps == sorted(set(stamps))
            assert abs(stamps[-1] - time.time()) < 5
            camera.pause()
            time.sleep(0.1)
            while sub.poll(50):
                sub.recv()
            assert not sub.poll(300)
            camera.resume()
            assert sub.poll(2000)
    finally:
        sub.close()


def test_vlm_answers_chat_completions():
    port = free_port()
    seen: list[Any] = []

    def answer(messages: list[Any]) -> str:
        seen.append(messages)
        return '{"bottle_upright_on_case": true, "hand_at_bottle": false}'

    with FakeVlm(port, answer) as vlm:
        call = make_vlm_call(f"http://127.0.0.1:{port}/v1", "test-model", timeout_s=5.0)
        content = [{"type": "text", "text": "what do you see?"}]
        assert call("", content) == '{"bottle_upright_on_case": true, "hand_at_bottle": false}'
        body = vlm.requests[0]
        assert body["model"] == "test-model" and body["temperature"] == 0.0
        assert [m["role"] for m in body["messages"]] == ["system", "user"]
        assert seen[0][1]["content"] == content
