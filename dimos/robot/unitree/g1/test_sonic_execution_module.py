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

"""Real local ZMQ contract tests; the peer simulates protocol state, not physics."""

from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import struct
import threading
import time
from typing import Any
from uuid import uuid4

import msgpack
import numpy as np
import pytest
import zmq

from dimos.core.global_config import GlobalConfig
from dimos.core.transport_factory import make_transport
from dimos.hosted.heartbeat import RootHeartbeatGate
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.robot.unitree.g1.sonic_execution_module import SonicExecutionModule
from dimos.robot.unitree.g1.sonic_navigation import NavigationInput
from dimos.robot.unitree.g1.sonic_session import SonicModelProfile
from dimos.robot.unitree.g1.test_utils.sonic_planner_lease import PlannerLease, PlannerPacket
from dimos.utils.testing.waiting import wait_until


class ScriptedPeer:
    def __init__(self):
        self.ready = threading.Event()
        self.connected = threading.Event()
        self.stopping = threading.Event()
        self.pause_feedback = threading.Event()
        self.drop_pose_subscription = threading.Event()
        self.drop_planner_subscription = threading.Event()
        self.drop_command_subscription = threading.Event()
        self.lock = threading.Lock()
        self.packets = []
        self.error = None
        self.feedback_endpoint = None
        self.reference_endpoint = None
        self.thread = threading.Thread(target=self.run, daemon=True)

    def run(self):
        try:
            with zmq.Context() as ctx, ctx.socket(zmq.PUB) as pub, ctx.socket(zmq.SUB) as sub:
                pub.setsockopt(zmq.LINGER, 0)
                sub.setsockopt(zmq.LINGER, 0)
                sub.setsockopt(zmq.SUBSCRIBE, b"command")
                sub.setsockopt(zmq.SUBSCRIBE, b"pose")
                sub.setsockopt(zmq.SUBSCRIBE, b"planner")
                port = pub.bind_to_random_port("tcp://127.0.0.1")
                self.feedback_endpoint = f"tcp://127.0.0.1:{port}"
                self.ready.set()
                if not self.connected.wait(5) or self.stopping.is_set():
                    return
                sub.connect(self.reference_endpoint)
                planner, epoch, accepted, index, next_feedback = True, 1, -1, 0, 0.0
                lease = PlannerLease()
                while not self.stopping.is_set():
                    if self.drop_command_subscription.is_set():
                        sub.setsockopt(zmq.UNSUBSCRIBE, b"command")
                        self.drop_command_subscription.clear()
                    if self.drop_planner_subscription.is_set():
                        sub.setsockopt(zmq.UNSUBSCRIBE, b"planner")
                        self.drop_planner_subscription.clear()
                    if self.drop_pose_subscription.is_set():
                        sub.setsockopt(zmq.UNSUBSCRIBE, b"pose")
                        self.drop_pose_subscription.clear()
                    if sub.poll(3):
                        packet = sub.recv()
                        with self.lock:
                            self.packets.append(packet)
                        if packet.startswith(b"command"):
                            if len(packet) == 1310:
                                action = struct.unpack("<i", packet[1290:1294])[0]
                                seq, deadline = struct.unpack("<qd", packet[-16:])
                                if action == 1:
                                    lease.rearm(seq, deadline, time.monotonic())
                                else:
                                    lease.end(seq, deadline, time.monotonic())
                                    lease.acknowledge_end()
                            else:
                                selected = bool(packet[-1])
                                if planner and not selected:
                                    epoch += 1
                                    lease.enter_pose()
                                if not planner and selected:
                                    lease.handback(time.monotonic())
                                planner = selected
                        elif packet.startswith(b"planner"):
                            values = struct.unpack("<i8fqd", packet[1287:])
                            lease.accept(
                                PlannerPacket(
                                    values[0],
                                    values[1:4],
                                    values[4:7],
                                    values[7],
                                    values[8],
                                    values[9],
                                    values[10],
                                ),
                                time.monotonic(),
                            )
                            lease.install(time.monotonic())
                        elif not planner:
                            accepted = int(np.frombuffer(packet[1540:1548], dtype="<i8")[0])
                    now = time.monotonic()
                    lease.tick(now)
                    if now >= next_feedback and not self.pause_feedback.is_set():
                        index += 1
                        pub.send(
                            b"g1_debug"
                            + msgpack.packb(
                                {
                                    "index": index,
                                    "ros_timestamp": 0.0,
                                    "body_q": [0.0] * 29,
                                    "body_dq": [0.0] * 29,
                                    "left_hand_q": [0.1] * 7,
                                    "left_hand_dq": [0.0] * 7,
                                    "right_hand_q": [0.2] * 7,
                                    "right_hand_dq": [0.0] * 7,
                                    "token_state": [0.125] * 64,
                                    "base_quat_measured": [1.0, 0.0, 0.0, 0.0],
                                    "reference_heading_quat": [1.0, 0.0, 0.0, 0.0],
                                    "planner_reference_active": [int(planner)],
                                    "planner_guard": vars(lease.status),
                                    "reference_guard": {
                                        "armed": not planner,
                                        "expired": False,
                                        "planner_selected": planner,
                                        "planner_confirmed": planner,
                                        "rearm_requires_planner": False,
                                        "accepted_index": accepted,
                                        "applied_index": accepted,
                                        "rejected": 0,
                                        "epoch": epoch,
                                        "age_ms": 0.0,
                                    },
                                }
                            )
                        )
                        next_feedback = now + 0.01
        except Exception as exc:
            self.error = exc
            self.ready.set()

    def snapshot(self):
        with self.lock:
            return list(self.packets)


@pytest.fixture
def peer():
    peer = ScriptedPeer()
    peer.thread.start()
    try:
        assert peer.ready.wait(5)
        assert peer.error is None
        yield peer
    finally:
        peer.stopping.set()
        peer.connected.set()
        peer.thread.join(timeout=3)
        assert not peer.thread.is_alive()
        assert peer.error is None


@pytest.fixture
def execution_config(peer, tmp_path):
    return dict(
        reference_bind="tcp://127.0.0.1:*",
        feedback_endpoint=peer.feedback_endpoint,
        journal_dir=tmp_path,
        profile=SonicModelProfile(
            name="scripted-peer",
            source_fps=50,
            right_hand_order="native",
            handback_policy="native_planner",
            seed_seconds=0.06,
            blend_seconds=0.04,
            first_chunk_timeout=1.0,
            handback_timeout=0.4,
        ),
    )


@pytest.fixture
def execution(peer, execution_config):
    module = SonicExecutionModule(**execution_config)
    try:
        module.start()
        peer.reference_endpoint = module.get_status()["reference_endpoint"]
        peer.connected.set()
        try:
            wait_until(lambda: module.get_status()["ready"], timeout=3)
        except TimeoutError:
            pytest.fail(
                f"startup: {module.get_status()}, subscriptions={module._subscriptions}, peer_error={peer.error}"
            )
        yield module, peer
    finally:
        module.stop()


@pytest.fixture
def worker_execution(peer, execution_config, dimos_cluster):
    module = dimos_cluster.deploy(SonicExecutionModule, **execution_config)
    try:
        module.start()
        peer.reference_endpoint = module.get_status()["reference_endpoint"]
        peer.connected.set()
        wait_until(lambda: module.get_status()["ready"], timeout=3)
        yield module
    finally:
        module.stop()


def begin(module):
    status = module.start_task()
    wait_until(lambda: module.get_status()["task"]["phase"] == "waiting_for_chunk", timeout=3)
    return status["task_id"]


def submit(module, task_id, sequence=0, observed_at=None):
    observed_at = module.get_feedback().received_monotonic if observed_at is None else observed_at
    module.submit_chunk(task_id, sequence, observed_at, np.full((50, 78), 0.2))


def test_start_is_passive_and_reference_binding_is_exclusive(execution, tmp_path):
    module, peer = execution
    assert peer.snapshot() == []
    other = SonicExecutionModule(
        reference_bind=peer.reference_endpoint,
        feedback_endpoint=peer.feedback_endpoint,
        journal_dir=tmp_path / "other",
        profile=module.config.profile,
    )
    try:
        with pytest.raises(zmq.ZMQError, match="Address already in use"):
            other.start()
        assert peer.snapshot() == []
    finally:
        other.stop()


def test_finish_streams_actions_and_confirms_handback_without_task_success(execution):
    module, peer = execution
    task_id = begin(module)
    submit(module, task_id)
    wait_until(lambda: module.get_status()["task"]["last_frame_index"] > 8, timeout=2)
    module.finish_task(task_id)
    wait_until(lambda: module.get_status()["task"]["phase"] == "done", timeout=2)
    status = module.get_status()
    assert status["task"]["outcome"] == "finished"
    assert status["task"]["handback_confirmed"] is True
    assert status["task_success"] is None
    packets = peer.snapshot()
    poses = [p for p in packets if p.startswith(b"pose")]
    indices = [int(np.frombuffer(p[1540:1548], dtype="<i8")[0]) for p in poses]
    assert indices == sorted(set(indices))
    np.testing.assert_allclose(np.frombuffer(poses[0][1548:], dtype="<f4")[:7], 0.1)
    assert all(p[-3:-1] == b"\0\0" for p in packets if p.startswith(b"command"))
    last_command = max(i for i, packet in enumerate(packets) if packet.startswith(b"command"))
    assert not any(packet.startswith(b"pose") for packet in packets[last_command + 1 :])
    events = [json.loads(line) for line in Path(status["journal_path"]).read_text().splitlines()]
    assert events[-1]["event"] == "terminal"


def test_overlap_old_task_ids_and_late_chunks_are_rejected(execution):
    module, _ = execution
    first = begin(module)
    with pytest.raises(RuntimeError, match="active"):
        module.start_task()
    module.cancel_task(first)
    wait_until(lambda: module.get_status()["task"]["phase"] == "done", timeout=2)
    assert module.get_status()["task"]["outcome"] == "cancelled"
    second = begin(module)
    assert second != first
    with pytest.raises(ValueError, match="task"):
        submit(module, first)
    with pytest.raises(ValueError, match="task"):
        module.cancel_task(first)
    submit(module, second)
    module.finish_task(second)


def test_observation_time_is_preserved_and_stale_chunks_cannot_refresh_session(execution):
    module, _ = execution
    task_id = begin(module)
    submit(module, task_id)
    with pytest.raises(ValueError, match="observation"):
        submit(module, task_id, sequence=1, observed_at=time.monotonic() - 5)
    wait_until(lambda: module.get_status()["task"]["phase"] == "done", timeout=3)
    status = module.get_status()["task"]
    assert status["outcome"] == "failed"
    assert status["reason"] == "observation stale"
    assert status["handback_confirmed"] is True


def test_missing_feedback_fails_without_claiming_handback(execution):
    module, peer = execution
    begin(module)
    peer.pause_feedback.set()
    wait_until(lambda: module.get_status()["task"]["phase"] == "done", timeout=3)
    status = module.get_status()["task"]
    assert status["outcome"] == "failed"
    assert "feedback stale" in status["reason"]
    assert status["handback_confirmed"] is False
    assert module.get_feedback() is None


def test_action_source_failure_is_distinct_from_finish(execution):
    module, _ = execution
    task_id = begin(module)
    module.fail_task(task_id, "policy worker failed")
    wait_until(lambda: module.get_status()["task"]["phase"] == "done", timeout=2)
    status = module.get_status()["task"]
    assert status["outcome"] == "failed"
    assert status["reason"] == "policy worker failed"
    assert status["handback_confirmed"] is True


def test_module_stop_waits_for_planner_and_keeps_terminal_status(execution):
    module, _ = execution
    begin(module)
    module.stop()
    status = module.get_status()
    assert status["state"] == "stopped"
    assert status["task"]["outcome"] == "cancelled"
    assert status["task"]["handback_confirmed"] is True
    assert module.get_feedback() is None


def test_subscription_loss_fails_and_stops_policy_output(execution):
    module, peer = execution
    task_id = begin(module)
    submit(module, task_id)
    peer.drop_pose_subscription.set()
    wait_until(lambda: module.get_status()["task"]["phase"] == "done", timeout=2)
    status = module.get_status()
    assert status["state"] == "fault"
    assert status["task"]["outcome"] == "failed"
    assert "subscriptions lost" in status["task"]["reason"]
    assert status["task"]["handback_confirmed"] is True
    with pytest.raises(RuntimeError, match="subscriptions lost"):
        module.start_task()


def test_concurrent_stops_do_not_close_loop_before_bounded_handback(execution, mocker):
    module, peer = execution
    begin(module)
    peer.pause_feedback.set()
    # Intercept final loop closure so the regression reports its premature call
    # instead of stranding the first stop on an event loop closed by the second.
    close_module = module._close_module
    phases_at_close = []
    mocker.patch.object(
        module,
        "_close_module",
        side_effect=lambda: phases_at_close.append(module.get_status()["task"]["phase"]),
    )
    started = time.monotonic()
    try:
        with ThreadPoolExecutor(max_workers=2) as pool:
            first = pool.submit(module.stop)
            wait_until(lambda: module.get_status()["task"]["phase"] == "handback", timeout=1)
            second = pool.submit(module.stop)
            first.result(timeout=2)
            second.result(timeout=2)
        assert phases_at_close == ["done", "done"]
        assert time.monotonic() - started < 2
        status = module.get_status()["task"]
        assert status["outcome"] == "failed"
        assert status["handback_confirmed"] is False
    finally:
        close_module()


def test_worker_rpc_preserves_chunks_and_terminal_results(worker_execution):
    module = worker_execution
    task_id = begin(module)
    submit(module, task_id)
    assert module.get_status()["task"]["last_chunk_sequence"] == 0
    module.finish_task(task_id)
    wait_until(lambda: module.get_status()["task"]["phase"] == "done", timeout=2)
    status = module.get_status()["task"]
    assert status["outcome"] == "finished"
    assert status["handback_confirmed"] is True


def test_rpc_served_before_the_first_snapshot_is_a_clear_refusal(execution_config, mocker):
    # Module.__init__ serves RPC before this class caches its first snapshot; a walk
    # agent attaching to a just-started graph landed there (KeyError: 'state',
    # sessions 2026-10-22-1 and -5).
    early: list[Any] = []
    cache = SonicExecutionModule._cache

    def first_cache(self: SonicExecutionModule) -> None:
        if not early:
            early.append(self.get_feedback())
            with pytest.raises(RuntimeError, match="starting"):
                self.get_status()
            with pytest.raises(RuntimeError, match="starting"):
                self.get_navigation_status()
        cache(self)

    mocker.patch.object(SonicExecutionModule, "_cache", first_cache)
    module = SonicExecutionModule(**execution_config)
    try:
        assert early == [None]
        assert module.get_status()["state"] == "stopped"
    finally:
        module.stop()


@pytest.mark.parametrize("socket_name", ["_publisher", "_subscriber"])
def test_arrival_after_empty_poll_is_not_reported_as_receive_overload(
    execution_config, mocker, socket_name
):
    module = SonicExecutionModule(**execution_config)
    try:
        publisher = mocker.patch.object(module, "_publisher")
        subscriber = mocker.patch.object(module, "_subscriber")
        publisher.poll.return_value = subscriber.poll.return_value = 0
        target = getattr(module, socket_name)
        # Queue is empty at the receive boundary; a new packet arrives immediately
        # afterward. A second poll must not mistake it for an exhausted budget.
        target.poll.side_effect = [0, zmq.POLLIN]
        module._receive()
        assert target.recv.call_count == target.recv_multipart.call_count == 0
    finally:
        module.stop()


@pytest.mark.parametrize("socket_name", ["_publisher", "_subscriber"])
@pytest.mark.parametrize("extra_packet", [False, True])
def test_receive_budget_boundary(execution_config, mocker, socket_name, extra_packet):
    module = SonicExecutionModule(**execution_config)
    try:
        publisher = mocker.patch.object(module, "_publisher")
        subscriber = mocker.patch.object(module, "_subscriber")
        publisher.poll.return_value = subscriber.poll.return_value = 0
        target = getattr(module, socket_name)
        target.poll.side_effect = [zmq.POLLIN] * 64 + [zmq.POLLIN if extra_packet else 0]
        target.recv.return_value = b"\x01pose"
        target.recv_multipart.return_value = [b"g1_debuginvalid"]
        if extra_packet:
            with pytest.raises(RuntimeError, match="backlog exceeded receive budget"):
                module._receive()
        else:
            module._receive()
        assert target.recv.call_count + target.recv_multipart.call_count == 64
    finally:
        module.stop()


def test_atomic_navigation_requires_begin_and_shutdown_sends_end(execution_config, peer, mocker):
    module = SonicExecutionModule(**execution_config, navigation_enabled=True)
    module.set_transport(
        "navigation_input", make_transport(f"/navigation-test/{uuid4().hex}", NavigationInput)
    )
    control = mocker.Mock()
    control.cancel_navigation.side_effect = lambda request: {
        "request_id": request,
        "cancelled": True,
        "state": "idle",
    }
    control.get_navigation_peer_status.return_value = {}
    mocker.patch.object(module, "_navigation_control", control, create=True)

    def source(seq, speed=0):
        now = time.monotonic()
        module.queue_navigation_input(
            NavigationInput(
                Twist(linear=Vector3(speed, 0, 0)), seq, now + 0.35, now + 0.35, True, None
            )
        )

    try:
        started = time.monotonic()
        module.start()
        assert not module._navigation.publisher_ready(now=started + 0.249)
        peer.reference_endpoint = module.get_status()["reference_endpoint"]
        peer.connected.set()
        wait_until(
            lambda: module.get_status()["ready"],
            timeout=3,
        )
        source(1, 0.2)
        assert peer.snapshot() == []
        begin_status = module.begin_navigation()
        wait_until(lambda: module.get_navigation_status()["phase"] == "active", timeout=1)
        source(2, 0.2)
        wait_until(
            lambda: any(
                p.startswith(b"planner") and struct.unpack("<i", p[1287:1291])[0] == 1
                for p in peer.snapshot()
            ),
            timeout=1,
        )
        with pytest.raises(RuntimeError, match="active"):
            module.begin_navigation()
        module.stop()
        wait_until(lambda: peer.snapshot()[-1].startswith(b"command"), timeout=1)
        wait_until(lambda: control.cancel_navigation.called, timeout=1)
        control.cancel_navigation.assert_called_with(begin_status["request_id"])
        assert module.get_status()["state"] == "stopped"
    finally:
        module.stop()


@pytest.fixture
def navigating(execution_config, peer, mocker):
    yield from _navigating(execution_config, peer, mocker)


def _navigating(execution_config, peer, mocker, heartbeat_clock=None, **config):
    module = SonicExecutionModule(**execution_config, navigation_enabled=True, **config)
    if heartbeat_clock is not None:
        module._heartbeat = RootHeartbeatGate(clock=heartbeat_clock)
        heartbeat_clock.gate = module._heartbeat
    transport = make_transport(f"/navigation-test/{uuid4().hex}", NavigationInput)
    module.set_transport("navigation_input", transport)
    control = mocker.Mock()
    request_id = [None]
    release_cancel = threading.Event()
    release_cancel.set()

    def cancel(request):
        request_id[0] = request
        release_cancel.wait(3)
        return {"request_id": request, "cancelled": True, "state": "idle"}

    control.cancel_navigation.side_effect = cancel
    control.get_navigation_peer_status.side_effect = lambda: {
        "request_id": request_id[0],
        "cancelled": True,
        "state": "idle",
        "ready": True,
        "readiness_deadline": time.monotonic() + 0.35,
        "linear_speed_mps": 0.0,
        "yaw_rate_radps": 0.0,
        "settled_for_s": 0.5,
    }
    mocker.patch.object(module, "_navigation_control", control, create=True)
    source_stop = threading.Event()
    source_errors = []

    def feed():
        seq = 1
        try:
            while not source_stop.is_set():
                now = time.monotonic()
                transport.publish(
                    NavigationInput(
                        Twist(linear=Vector3(0.2, 0, 0)), seq, now + 0.35, now + 0.35, True, None
                    )
                )
                seq += 1
                source_stop.wait(0.05)
        except Exception as exc:
            source_errors.append(exc)

    source_thread = threading.Thread(target=feed, daemon=True)
    try:
        transport.start()
        module.start()
        peer.reference_endpoint = module.get_status()["reference_endpoint"]
        peer.connected.set()
        wait_until(lambda: module.get_status()["ready"], timeout=3)
        source_thread.start()
        wait_until(lambda: module._navigation_input is not None, timeout=1)
        if heartbeat_clock is not None:
            module._heartbeat.observe(1)
        module.begin_navigation()
        wait_until(lambda: module.get_navigation_status()["phase"] == "active", timeout=1)
        wait_until(lambda: module.get_feedback().planner_guard.mode == 1, timeout=1)
        control.cancel_navigation.assert_not_called()
        yield module, peer, control, release_cancel
    finally:
        release_cancel.set()
        source_stop.set()
        if source_thread.ident is not None:
            source_thread.join(timeout=1)
        module.stop()
        transport.stop()
        assert not source_errors


def test_blocked_cancel_cannot_delay_native_idle_or_module_stop(navigating):
    module, peer, control, release = navigating
    release.clear()
    module.end_navigation()
    wait_until(lambda: control.cancel_navigation.called, timeout=1)
    wait_until(
        lambda: (
            module.get_feedback().planner_guard.mode == 0
            and not module.get_feedback().planner_guard.lease_armed
        ),
        timeout=1,
    )
    with pytest.raises(RuntimeError, match="settling"):
        module.start_task()
    assert not module.get_navigation_status()["pose_ready"]
    started = time.monotonic()
    module.stop()
    assert time.monotonic() - started < 0.5
    assert not any(p.startswith(b"pose") for p in peer.snapshot())


def test_peer_restart_after_confirmed_cancel_is_cancelled_again(navigating):
    """A fresh peer holds no request: its status says request_mismatch until a new cancel."""
    module, _, control, _ = navigating
    module.end_navigation()
    wait_until(lambda: control.get_navigation_peer_status.called, timeout=2)
    confirmed_status = control.get_navigation_peer_status.side_effect
    restarted = [True]

    def cancel(request):
        restarted[0] = False  # the fresh peer adopts the request with the cancel
        return {"request_id": request, "cancelled": True, "state": "idle"}

    def status():
        if restarted[0]:
            return {
                "request_id": None,
                "cancelled": False,
                "state": "idle",
                "fault": "request_mismatch",
            }
        return confirmed_status()

    cancels = control.cancel_navigation.call_count
    control.get_navigation_peer_status.side_effect = status
    control.cancel_navigation.side_effect = cancel
    wait_until(lambda: control.cancel_navigation.call_count > cancels, timeout=2)
    wait_until(lambda: module.get_navigation_status()["pose_ready"], timeout=2)


@pytest.mark.parametrize("topic", ["command", "planner", "pose"])
def test_navigation_loses_any_required_subscription(navigating, topic):
    module, peer, _, _ = navigating
    getattr(peer, f"drop_{topic}_subscription").set()
    wait_until(lambda: module.get_navigation_status()["phase"] == "fault", timeout=1)
    assert module.get_navigation_status()["fault"] == "subscriptions_lost"
    assert module.get_status()["error"] is None
    assert not module.get_status()["subscriptions_ready"]


def test_navigation_to_pose_settles_and_handback_drops_old_target(navigating):
    module, peer, control, _ = navigating
    module.end_navigation()
    wait_until(lambda: module.get_navigation_status()["pose_ready"], timeout=2)
    assert control.get_navigation_peer_status.called
    task_id = begin(module)
    submit(module, task_id)
    wait_until(lambda: module.get_status()["task"]["last_frame_index"] > 20, timeout=2)
    assert module.get_navigation_status()["phase"] == "pose"
    packets = peer.snapshot()
    switch = max(i for i, p in enumerate(packets) if p.startswith(b"command") and len(p) == 1290)
    assert not any(p.startswith(b"planner") for p in packets[switch + 1 :])
    module.finish_task(task_id)
    wait_until(lambda: module.get_navigation_status()["phase"] == "disarmed", timeout=2)
    assert module.get_feedback().planner_guard.lease_armed is False
    assert module.get_navigation_status()["request_id"] is None


def test_feedback_fault_recovers_only_after_explicit_navigation_begin(navigating):
    module, peer, _, _ = navigating
    peer.pause_feedback.set()
    wait_until(lambda: module.get_navigation_status()["fault"] == "feedback_lost", timeout=1)
    assert module.get_status()["error"] is None
    peer.pause_feedback.clear()
    wait_until(lambda: module.get_navigation_status()["pose_ready"], timeout=2)
    assert module.get_navigation_status()["phase"] == "fault"
    assert not module.get_feedback().planner_guard.lease_armed
    module.begin_navigation()
    wait_until(lambda: module.get_navigation_status()["phase"] == "active", timeout=1)


def test_inflight_goal_cannot_reopen_gate_after_end(navigating):
    module, _, control, _ = navigating
    entered = threading.Event()
    release = threading.Event()

    def goal(request_id, pose):
        entered.set()
        release.wait(2)
        return True

    control.set_navigation_goal.side_effect = goal
    try:
        with ThreadPoolExecutor(max_workers=1) as pool:
            pending = pool.submit(
                module.set_navigation_goal,
                module.get_navigation_status()["request_id"],
                PoseStamped(),
            )
            assert entered.wait(1)
            module.end_navigation()
            wait_until(lambda: module.get_feedback().planner_guard.mode == 0, timeout=1)
            release.set()
            with pytest.raises(RuntimeError, match=r"admission closed \(phase "):
                pending.result(timeout=1)
        assert module.get_navigation_status()["phase"] != "active"
    finally:
        release.set()


def test_peer_refused_goal_says_so(navigating):
    module, _, control, _ = navigating
    control.set_navigation_goal.return_value = False
    with pytest.raises(RuntimeError, match=r"rejected or admission closed \(peer refused\)"):
        module.set_navigation_goal(module.get_navigation_status()["request_id"], PoseStamped())


def test_execution_fault_closes_navigation_before_peer_reply(navigating, mocker):
    module, peer, _, release = navigating
    release.clear()
    count = len(peer.snapshot())
    mocker.patch.object(module, "_receive", side_effect=RuntimeError("receive failed"))
    wait_until(lambda: module.get_status()["state"] == "fault", timeout=1)
    wait_until(lambda: any(p.startswith(b"command") for p in peer.snapshot()[count:]), timeout=1)
    assert module.get_navigation_status()["phase"] == "fault"
    assert all(
        not p.startswith(b"planner") or struct.unpack("<i", p[1287:1291])[0] == 0
        for p in peer.snapshot()[count:]
    )


class FakeClock:
    def __init__(self):
        self.now = 100.0
        self.gate = None

    def __call__(self):
        return self.now


@pytest.fixture
def clock():
    return FakeClock()


@pytest.fixture
def no_zenoh(mocker):
    return mocker.patch(
        "dimos.hosted.heartbeat.subscribe_root_heartbeat", return_value=mocker.Mock()
    )


@pytest.fixture
def navigating_hb(execution_config, peer, mocker, clock, no_zenoh):
    yield from _navigating(
        execution_config,
        peer,
        mocker,
        heartbeat_clock=clock,
        require_root_heartbeat=True,
        g=GlobalConfig(zenoh_domain="r1"),
    )


def test_plain_coordinator_rpc_name_is_not_hosted(execution_config, peer, mocker):
    name = f"runs/{uuid4().hex}/modules/SonicExecutionModule"
    for module, *_ in _navigating(execution_config, peer, mocker, rpc_name=name):
        assert module.get_navigation_status()["phase"] in ("rearming", "active")


def test_stop_unsubscribes(navigating_hb, no_zenoh):
    module, *_ = navigating_hb
    unsubscribe = no_zenoh.return_value
    module.stop()
    unsubscribe.assert_called_once()


def test_default_mode_ignores_heartbeat(navigating):
    module, *_ = navigating
    assert not module._heartbeat.watch.seen()
    assert module.get_navigation_status()["phase"] in ("rearming", "active")


def test_begin_refused_before_first_heartbeat(navigating_hb):
    module, _, _, _ = navigating_hb
    module.end_navigation()
    module._heartbeat = RootHeartbeatGate()
    with pytest.raises(RuntimeError, match="root heartbeat"):
        module.begin_navigation()


def test_expiry_fails_open_request_and_sends_end(navigating_hb, clock, peer):
    module, *_ = navigating_hb
    count = len(peer.snapshot())
    clock.now += 1.01
    wait_until(lambda: module.get_navigation_status()["phase"] == "fault", timeout=1)
    assert module.get_navigation_status()["fault"] == "root heartbeat expired"
    wait_until(lambda: any(p.startswith(b"command") for p in peer.snapshot()[count:]), timeout=1)
    time.sleep(0.1)
    after = peer.snapshot()[count:]
    end = next(i for i, p in enumerate(after) if p.startswith(b"command"))
    assert not any(p.startswith(b"planner") for p in after[:end])  # no motion before the end
    assert all(
        struct.unpack("<i", p[1287:1291])[0] == 0 for p in after[end:] if p.startswith(b"planner")
    )


def test_old_request_goal_refused_after_heartbeats_return(navigating_hb, clock):
    module, _, control, _ = navigating_hb
    old = module.get_navigation_status()["request_id"]
    clock.now += 1.01
    wait_until(lambda: module.get_navigation_status()["phase"] == "fault", timeout=1)
    module._heartbeat.observe(2)
    with pytest.raises(ValueError):
        module.set_navigation_goal(old, PoseStamped())
    control.set_navigation_goal.assert_not_called()


def test_new_request_after_operator_begin(navigating_hb, clock):
    module, *_ = navigating_hb
    old = module.get_navigation_status()["request_id"]
    clock.now += 1.01
    wait_until(lambda: module.get_navigation_status()["phase"] == "fault", timeout=1)
    wait_until(lambda: module.get_navigation_status()["pose_ready"], timeout=2)
    module._heartbeat.observe(2)
    status = module.begin_navigation()
    assert status["request_id"] != old


def test_drop_flag_ignores_heartbeats(tmp_path):
    flag = tmp_path / "drop"
    gate = RootHeartbeatGate(drop_flag=flag)
    flag.touch()
    gate.observe(1)
    assert not gate.watch.seen()
    flag.unlink()
    gate.observe(2)
    assert gate.watch.seen()


def test_heartbeat_required_without_run_id_fails_start(execution_config):
    module = SonicExecutionModule(**execution_config, require_root_heartbeat=True)
    try:
        with pytest.raises(RuntimeError, match="run id"):
            module.start()
    finally:
        module.stop()
    assert module.get_status()["reference_endpoint"] == ""


HOSTED = "runs/r1/hosts/h/modules/SonicExecutionModule"


def test_hosted_fragment_without_heartbeat_fails_start(execution_config):
    module = SonicExecutionModule(**execution_config, navigation_enabled=True, rpc_name=HOSTED)
    try:
        with pytest.raises(RuntimeError, match="require_root_heartbeat"):
            module.start()
    finally:
        module.stop()
    assert module.get_status()["reference_endpoint"] == ""


def test_hosted_fragment_with_a_long_heartbeat_expiry_fails_start(execution_config):
    """Review PR60-5: a Host's environment may set what the root's validator never saw."""
    module = SonicExecutionModule(
        **execution_config,
        navigation_enabled=True,
        rpc_name=HOSTED,
        require_root_heartbeat=True,
        root_heartbeat_expiry_seconds=30.0,
        g=GlobalConfig(zenoh_domain="r1"),
    )
    try:
        with pytest.raises(RuntimeError, match="root_heartbeat_expiry_seconds"):
            module.start()
    finally:
        module.stop()
    assert module.get_status()["reference_endpoint"] == ""


def test_hosted_fragment_drop_flag_on_hardware_fails_start(execution_config, tmp_path):
    module = SonicExecutionModule(
        **execution_config,
        navigation_enabled=True,
        rpc_name=HOSTED,
        require_root_heartbeat=True,
        heartbeat_drop_flag=tmp_path / "drop",
        g=GlobalConfig(zenoh_domain="r1"),
    )
    try:
        with pytest.raises(RuntimeError, match="heartbeat_drop_flag"):
            module.start()
    finally:
        module.stop()
    assert module.get_status()["reference_endpoint"] == ""
