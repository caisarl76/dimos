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

"""PolicyWorker: one request in flight, the observation built when a request starts, the [T, 78] rows, the prewarm
check and the request bytes against the native client (golden from demo_make_golden.py, part policy-request).

Mapped native integration behaviour (test_loop_integration.py 366, the prewarm lost at take-over): the prewarm here
does not go through the request queue, so it can never reach `accept_chunk`; `test_prewarm_never_reaches_results`
checks that. Re-arming the prewarm after the loop is not applicable: the module's warm-up runs once per session.
"""

from collections.abc import Callable, Iterator
import json
from pathlib import Path
import socket
import threading
import time
from typing import Any

import msgpack  # type: ignore[import-untyped]
import numpy as np
import pytest
import zmq

from dimos.robot.unitree.g1.handover.camera import CameraSnapshots, decode_camera_message
from dimos.robot.unitree.g1.handover.lerobot_sonic_policy import (
    LeRobotSonicPolicyClient,
    MalformedReplyError,
)
from dimos.robot.unitree.g1.handover.loop_control import usable_chunk
from dimos.robot.unitree.g1.handover.policy_worker import (
    PolicyWorker,
    action_rows,
    validate_native_action,
)
from dimos.robot.unitree.g1.handover.testing import FakePolicyServer

GOLDEN = Path(__file__).parent / "test_data" / "golden_policy_request.json"
MODEL = "/models/test"


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def wait(cond: Callable[[], Any], timeout: float) -> Any:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = cond()
        if value:
            return value
        time.sleep(0.005)
    raise AssertionError("timed out")


def good_rows(n: int = 0) -> np.ndarray:
    rows = np.zeros((40, 78), np.float32)
    rows[:, :64] = 0.1 * n
    rows[:, 64:] = np.arange(14) / 100
    return rows


def snapshot(now: float) -> Any:
    camera = CameraSnapshots()
    camera.ingest(1.0, np.full((48, 64, 3), 90, np.uint8), now)
    return camera.latest(now)


FEEDBACK = {"body_q": [0.0] * 29, "left_hand_q": [0.0] * 7, "right_hand_q": [0.1] * 7}


@pytest.fixture
def server() -> Iterator[Callable[..., FakePolicyServer]]:
    made: list[FakePolicyServer] = []

    def make(
        rows: Callable[[int], np.ndarray] = good_rows, delay_s: float = 0.0
    ) -> FakePolicyServer:
        s = FakePolicyServer(free_port(), rows, MODEL, delay_s=delay_s).start()
        made.append(s)
        return s

    yield make
    for s in made:
        s.stop()


@pytest.fixture
def workers() -> Iterator[Callable[..., PolicyWorker]]:
    made: list[PolicyWorker] = []

    def make(port: int, observe: Callable[[], Any], start: bool = True) -> PolicyWorker:
        w = PolicyWorker(
            lambda: LeRobotSonicPolicyClient("127.0.0.1", port, 10000),
            "task",
            np.arange(7),
            observe,
        )
        made.append(w)
        return w.start() if start else w

    yield make
    for w in made:
        w.stop()


def observation() -> dict[str, Any]:
    return {"feedback": FEEDBACK, "snapshot": snapshot(time.monotonic())}


def test_one_in_flight_newer_replaces(server, workers):
    s = server(delay_s=0.3)
    w = workers(s.port, observation)
    w.request(1)
    wait(lambda: len(s.requests) >= 2, 5)  # info, then chunk 1 is in flight
    w.request(2)
    w.request(3)  # 2 was not started: replaced
    results = wait(lambda: (r := w.results()) and r, 5)
    results += wait(lambda: w.results(), 5)
    assert [r[0] for r in results] == [1, 3]
    assert [r["op"] for r in s.requests] == ["info", "chunk", "chunk"]


def test_observation_built_when_request_starts(server, workers):
    s = server(delay_s=2.0)
    built: list[float] = []

    def observe() -> dict[str, Any]:
        built.append(time.monotonic())
        return observation()

    w = workers(s.port, observe)
    w.request(1)
    wait(lambda: built, 2)
    queued = time.monotonic()
    w.request(2)  # queued while the 2 s inference of 1 is in flight
    wait(lambda: len(built) == 2, 6)
    assert built[1] - queued >= 1.8  # taken when the request starts, after the first inference
    first = wait(lambda: w.results(), 3)
    assert first[0][0] == 1


def test_rows_from_action_dict(server, workers):
    action = {
        "motion_token": np.arange(64, dtype=np.float32)[None, None].repeat(40, 1) / 100,
        "left_hand_joints": np.full((1, 40, 7), 0.2, np.float32),
        "right_hand_joints": np.full((1, 40, 7), 0.3, np.float32),
    }
    rows = action_rows(action)
    assert rows.shape == (40, 78) and rows.dtype == np.float32
    np.testing.assert_array_equal(rows[:, :64], action["motion_token"][0])
    assert (rows[:, 64:71] == 0.2).all() and (rows[:, 71:] == 0.3).all()
    assert action_rows({"motion_token": np.zeros((1, 40, 64))}).shape == (0, 78)  # malformed
    s = server()
    w = workers(s.port, observation)
    w.request(7)
    epoch, captured, got = wait(lambda: w.results(), 5)[0]
    assert epoch == 7 and np.isfinite(captured)
    np.testing.assert_array_equal(got, good_rows())
    failed = workers(s.port, lambda: None)  # no fresh observation: a failed inference (None)
    failed.request(8)
    assert wait(lambda: failed.results(), 5)[0][2] is None


@pytest.mark.parametrize(
    "rows,ok",
    [
        (good_rows(), True),
        (good_rows()[:39], False),  # shape [1, 39, *]
        (np.where(np.arange(78) < 64, 1.3, 0.0).astype(np.float32)[None].repeat(40, 0), False),
        (np.where(np.arange(78) == 70, np.nan, 0.0).astype(np.float32)[None].repeat(40, 0), False),
    ],
    ids=["good", "shape", "bound", "nan"],
)
def test_prewarm_rejects_bad_shape_and_bound(server, workers, rows, ok):
    s = server(rows=lambda n: rows)
    w = workers(s.port, observation, start=False)
    assert w.prewarm(observation()) is ok
    assert w.prewarm(None) is False
    assert w.served_model == MODEL
    if ok:
        assert w.prewarm(observation(), deadline_s=-1.0) is False  # answered after the deadline
    assert validate_native_action({"motion_token": np.zeros((1, 40, 64))}) is False


def test_prewarm_never_reaches_results(server, workers):
    s = server()
    w = workers(s.port, observation)
    assert w.prewarm(observation())
    time.sleep(0.2)
    assert w.results() == []


def test_policy_request_body_matches_native(workers):
    golden = json.loads(GOLDEN.read_text())
    raw = bytes.fromhex(golden["camera_message_hex"])
    stamp, rgb = decode_camera_message(raw)
    camera = CameraSnapshots()
    now = time.monotonic()
    camera.ingest(stamp, rgb, now)
    snap = camera.latest(now)
    assert snap is not None
    context = zmq.Context.instance()
    rep = context.socket(zmq.REP)
    rep.setsockopt(zmq.LINGER, 0)
    port = rep.bind_to_random_port("tcp://127.0.0.1")
    got: list[bytes] = []
    rows = (np.arange(40 * 78, dtype=np.float32).reshape(40, 78) % 50) / 100

    def serve() -> None:
        for reply in (
            golden["info"],
            {"chunk": rows.tobytes(), "shape": [40, 78], "latency_s": 0.0},
        ):
            if not rep.poll(5000):
                return
            got.append(rep.recv())
            rep.send(msgpack.packb(reply, use_bin_type=True))

    thread = threading.Thread(target=serve)
    thread.start()
    try:
        w = PolicyWorker(
            lambda: LeRobotSonicPolicyClient("127.0.0.1", port, 10000),
            golden["prompt"],
            np.arange(7),
            lambda: {"feedback": golden["state"], "snapshot": snap},
        ).start()
        try:
            w.request(1)
            result = wait(lambda: w.results(), 5)[0]
        finally:
            w.stop()
    finally:
        thread.join(6)
        rep.close()
    assert got[0].hex() == golden["info_request_hex"]
    assert got[1].hex() == golden["chunk_request_hex"]  # image at the camera size, JPEG quality 90
    np.testing.assert_array_equal(result[2], rows)


def test_slow_probe_does_not_delay_a_policy_request(server):
    """Codex branch review 1, suspicion (policy client sharing): a probe whose new client is slow to connect does not
    hold back the worker's request."""
    s = server()
    slow = threading.Event()

    def connect() -> LeRobotSonicPolicyClient:
        if slow.is_set():
            time.sleep(1.0)  # the probe's `info` is answered late
        return LeRobotSonicPolicyClient("127.0.0.1", s.port, 10000)

    w = PolicyWorker(connect, "task", np.arange(7), observation).start()
    try:
        w.request(1)
        wait(lambda: w.results(), 5)
        slow.set()
        probe = threading.Thread(target=w.probe)
        probe.start()
        time.sleep(0.05)
        started = time.monotonic()
        w.request(2)
        wait(lambda: w.results(), 5)
        assert time.monotonic() - started < 0.5
        probe.join(5)
        assert w.served_model == MODEL
    finally:
        w.stop()


def test_live_client_is_used_only_on_the_worker_thread(server):
    """Codex branch review 2, suspicion (policy ownership): the prewarm and a reconnect after the probe saw another
    model run on the worker thread, as the requests do; the probe itself never writes `served_model`."""
    s = server()
    users: list[str] = []

    def connect() -> LeRobotSonicPolicyClient:
        users.append(threading.current_thread().name)
        return LeRobotSonicPolicyClient("127.0.0.1", s.port, 10000)

    w = PolicyWorker(connect, "task", np.arange(7), observation).start()
    try:
        assert w.prewarm(observation())
        assert users == ["handover-policy"]  # the live client: made and used by the worker
        w.served_model = (
            "an older model"  # as if the server now serves another checkpoint than at connect time
        )
        assert w.probe() == MODEL
        assert users[-1] == "MainThread"  # the probe's own client
        wait(
            lambda: w.served_model == MODEL, 5
        )  # the worker reconnected and read the identity itself
        assert users[-1] == "handover-policy" and len(users) == 3
    finally:
        w.stop()


def test_action_of_another_checkpoint_is_rejected_after_the_pin(server):
    """Codex branch review 3, finding C: `prepare` pinned model A. The server then serves B; a probe sees it and the
    worker connects again. Its next inference is not used: the result is malformed rows (the controller freezes on
    them) and the error names both identities."""
    a = server()
    b = FakePolicyServer(free_port(), good_rows, "/models/other", delay_s=0.0).start()
    port = [a.port]
    try:
        w = PolicyWorker(
            lambda: LeRobotSonicPolicyClient("127.0.0.1", port[0], 10000),
            "task",
            np.arange(7),
            observation,
        ).start()
        try:
            w.request(1)
            assert wait(lambda: w.results(), 5)[0][2].shape == (40, 78)
            w.pin(MODEL)
            port[0] = b.port  # the server now serves another checkpoint
            assert w.probe() == "/models/other"
            wait(lambda: w.served_model == "/models/other", 5)
            w.request(2)
            epoch, _, rows = wait(lambda: w.results(), 5)[0]
            assert epoch == 2 and rows.shape == (0, 78)
            assert "/models/other" in w.last_error and MODEL in w.last_error
            port[0] = a.port  # the right checkpoint again
            assert w.probe() == MODEL
            wait(lambda: w.served_model == MODEL, 5)
            w.request(3)
            assert wait(lambda: w.results(), 5)[0][2].shape == (40, 78)
        finally:
            w.stop()
    finally:
        b.stop()


def test_server_started_again_with_another_checkpoint_on_the_same_port_is_seen(server):
    """Finding C, the silent case: no probe. The server is started again on the same port with another checkpoint;
    the client's socket connects again by itself. The identity is asked after every inference once it is pinned."""
    a = server()
    w = PolicyWorker(
        lambda: LeRobotSonicPolicyClient("127.0.0.1", a.port, 10000),
        "task",
        np.arange(7),
        observation,
    ).start()
    try:
        w.pin(MODEL)
        w.request(1)
        assert wait(lambda: w.results(), 5)[0][2].shape == (40, 78)
        a.model = "/models/other"  # the same socket, another checkpoint
        w.request(2)
        assert wait(lambda: w.results(), 5)[0][2].shape == (0, 78)
        assert "/models/other" in w.last_error
    finally:
        w.stop()


# ---- Codex branch review 4 (2026-12-22) -----------------------------------------------------------------------------


def test_result_past_the_shared_deadline_is_a_failed_inference(server):
    """Finding 1: the inference (0.3 s) and the identity check (0.3 s) share one deadline (0.5 s here). The result
    comes after it: it is reported as a failed inference (no rows), never as a chunk."""
    s = server(delay_s=0.3)
    w = PolicyWorker(
        lambda: LeRobotSonicPolicyClient("127.0.0.1", s.port, 10000),
        "task",
        np.arange(7),
        observation,
        deadline_s=0.5,
    ).start()
    try:
        w.pin(MODEL)
        w.request(1)
        epoch, _, rows = wait(lambda: w.results(), 5)[0]
        assert epoch == 1 and rows is None
        assert "deadline" in w.last_error or "TimeoutError" in w.last_error
    finally:
        w.stop()


def test_prewarm_fails_when_the_server_serves_another_checkpoint(server):
    """Finding 4: with a pin, the prewarm (the re-validation) is good only for the pinned checkpoint."""
    s = server()
    w = PolicyWorker(
        lambda: LeRobotSonicPolicyClient("127.0.0.1", s.port, 10000),
        "task",
        np.arange(7),
        observation,
    ).start()
    try:
        w.pin("/models/other")
        assert w.prewarm(observation()) is False
        assert MODEL in w.last_error and "/models/other" in w.last_error
        w.pin(MODEL)
        assert w.prewarm(observation()) is True
    finally:
        w.stop()


def test_socket_wait_ends_at_the_shared_deadline(server):
    """Review 5, finding 3: the server stops answering (3 s per answer). The request does not wait for the client's
    own 10 s timeout, nor for the answer: it fails when the shared deadline (0.5 s here) is over."""
    s = server()
    w = PolicyWorker(
        lambda: LeRobotSonicPolicyClient("127.0.0.1", s.port, 10000),
        "task",
        np.arange(7),
        observation,
        deadline_s=0.5,
    ).start()
    try:
        w.pin(MODEL)
        w.request(1)
        assert wait(lambda: w.results(), 5)[0][2] is not None
        s.delay_s = 3.0
        w.request(2)
        epoch, _, rows = wait(lambda: w.results(), 1.5)[0]
        assert epoch == 2 and rows is None and "TimeoutError" in w.last_error
    finally:
        w.stop()


# ---- Codex branch review 6 ----------------------------------------------------------------------------------------


class _SlowSend:
    """A socket whose `send` takes 0.1 s and that never answers; it records the waits of `poll`."""

    def __init__(self) -> None:
        self.polls: list[int] = []

    def send(self, data: bytes) -> None:
        time.sleep(0.1)

    def poll(self, ms: int) -> int:
        self.polls.append(ms)
        return 0

    def close(self) -> None:
        pass


def test_socket_wait_is_computed_right_before_the_poll(server):
    """Review 6, finding 2: encoding and sending take time (0.1 s here). The poll waits only for what is left of the
    shared deadline (0.3 s) at that moment, not for what was left before the send."""
    s = server()
    client = LeRobotSonicPolicyClient("127.0.0.1", s.port, 10000)
    w = PolicyWorker(lambda: client, "task", np.arange(7), observation, deadline_s=0.3)
    w._client_locked()
    client.sock.close()
    client.sock = sock = _SlowSend()
    assert w._infer(observation()) is None and "TimeoutError" in w.last_error
    assert sock.polls and sock.polls[0] <= 200


class _OtherModel:
    """A client whose answer comes after the deadline, from a server that serves another checkpoint."""

    model = MODEL

    def __init__(self, clock: list[float]) -> None:
        self.clock = clock

    def get_action(self, inputs: Any, deadline_at: float | None = None) -> Any:
        self.clock[0] += 2.0
        return {}, {}

    def served(self, deadline_at: float | None = None) -> str:
        return "/models/other"

    def close(self) -> None:
        pass


def test_late_answer_of_another_checkpoint_is_still_the_invalid_result():
    """Review 6, finding 1, the same hole in the worker: the answer is late and the server serves another
    checkpoint. The result is the invalid one (the controller freezes), not a failed inference."""
    clock = [0.0]
    w = PolicyWorker(
        lambda: _OtherModel(clock), "task", np.arange(7), observation, now=lambda: clock[0]
    )
    w.pin(MODEL)
    assert w._infer(observation()) == {} and "/models/other" in w.last_error


# ---- Codex branch review 7 ----------------------------------------------------------------------------------------


def _nan_rows(n: int) -> np.ndarray:
    rows = good_rows(n)
    rows[3, 70] = np.nan  # one hand joint
    return rows


@pytest.mark.parametrize("bad", [_nan_rows, lambda n: good_rows(n)[:, :77]], ids=["nan", "40x77"])
def test_malformed_reply_is_the_invalid_result_and_the_identity_is_still_asked(server, bad):
    """Review 7, finding 2: the server answers in time with a chunk that is not finite, or not [T, 78]. The answer
    was received: the result is the invalid one (rows the controller freezes on), not a failed inference, and the
    identity request is still made."""
    s = server(rows=bad)
    w = PolicyWorker(
        lambda: LeRobotSonicPolicyClient("127.0.0.1", s.port, 10000),
        "task",
        np.arange(7),
        observation,
    ).start()
    try:
        w.pin(MODEL)
        w.request(1)
        epoch, captured, rows = wait(lambda: w.results(), 5)[0]
        assert epoch == 1 and rows is not None and not usable_chunk(rows, captured)
        assert "malformed" in w.last_error
        assert [r["op"] for r in s.requests[-2:]] == ["chunk", "info"]
    finally:
        w.stop()


class _LateEmpty(_OtherModel):
    def served(self, deadline_at: float | None = None) -> str:
        return MODEL


def test_late_malformed_action_is_still_the_invalid_result():
    """Review 7, finding 4: a malformed action of the right checkpoint that comes after the deadline is still the
    invalid result (the controller freezes), as when it comes in time."""
    clock = [0.0]
    w = PolicyWorker(
        lambda: _LateEmpty(clock), "task", np.arange(7), observation, now=lambda: clock[0]
    )
    w.pin(MODEL)
    assert w._infer(observation()) == {} and "malformed" in w.last_error


class _BadIdentity:
    """A client with a good action whose identity request gets an error reply."""

    model = MODEL

    def get_action(self, inputs: Any, deadline_at: float | None = None) -> Any:
        rows = good_rows()
        return {
            "motion_token": rows[None, :, :64],
            "left_hand_joints": rows[None, :, 64:71],
            "right_hand_joints": rows[None, :, 71:78],
        }, {}

    def served(self, deadline_at: float | None = None) -> str:
        raise MalformedReplyError("policy server: boom")

    def close(self) -> None:
        pass


def test_wrong_identity_answer_is_the_invalid_result():
    """Review 7, the filter audit: the identity request gets an answer that is wrong (an error reply). It was
    received: the action is not used and the result is the invalid one, not a failed inference."""
    w = PolicyWorker(lambda: _BadIdentity(), "task", np.arange(7), observation)
    w.pin(MODEL)
    assert w._infer(observation()) == {} and "malformed" in w.last_error


# ---- Codex branch review 8: unexpected values from the policy server ----------------------------------------------


def _empty_rows(n: int) -> np.ndarray:
    return good_rows(n)[:0]


JUNK = {
    "model None": dict(model=None),
    "model int": dict(model=123),
    "model list": dict(model=["/models/test"]),
    "model dict": dict(model={"path": "/models/test"}),
    "model empty": dict(model=""),
    "chunk empty": dict(rows=_empty_rows),
    "chunk NaN": dict(rows=_nan_rows),
    "chunk 40x77": dict(rows=lambda n: good_rows(n)[:, :77]),
}


@pytest.mark.parametrize("junk", JUNK.values(), ids=JUNK.keys())
def test_junk_from_the_policy_server_is_the_invalid_result_and_the_worker_lives(server, junk):
    """Review 8, class B: the server answers with a junk identity or a junk chunk. No exception leaves the worker:
    the result is the invalid one (the controller freezes on it) and the worker thread goes on (a later good answer
    is used)."""
    s = server()
    w = PolicyWorker(
        lambda: LeRobotSonicPolicyClient("127.0.0.1", s.port, 10000),
        "task",
        np.arange(7),
        observation,
    ).start()
    try:
        w.pin(MODEL)
        w.request(1)
        assert wait(lambda: w.results(), 5)[0][2] is not None  # connected, a good chunk
        good = s.rows
        s.rows, s.model = junk.get("rows", good), junk.get("model", MODEL)
        w.request(2)
        epoch, captured, rows = wait(lambda: w.results(), 5)[0]
        assert epoch == 2 and rows is not None and not usable_chunk(rows, captured)
        s.rows, s.model = good, MODEL
        w.request(3)
        epoch, captured, rows = wait(lambda: w.results(), 5)[0]
        assert epoch == 3 and usable_chunk(rows, captured) and w._thread.is_alive()
    finally:
        w.stop()


def test_client_refuses_an_empty_chunk_and_a_model_that_is_no_text(server):
    """Review 8, findings 3 and 5: the decode refuses a chunk with no rows and an identity that is not a text."""
    s = server(rows=_empty_rows)
    client = LeRobotSonicPolicyClient("127.0.0.1", s.port, 10000)
    try:
        inputs = PolicyWorker(lambda: client, "task", np.arange(7), observation)._lerobot(
            observation()
        )
        with pytest.raises(MalformedReplyError):
            client.get_action(inputs)
        s.model = 123
        with pytest.raises(MalformedReplyError):
            client.served()
    finally:
        client.close()


@pytest.mark.parametrize(
    "shape", [[-2, 78], [-1, 78], [4.0, 78], [True, 78], [4, 78, 1], "ab", None]
)
def test_client_refuses_wire_dimensions_that_are_not_positive_integers(mocker, shape):
    """Review 9, minor 6: 4 rows of 78 values come with a shape that reshape would accept or guess (-2, -1, a
    float, a bool) or that is no shape. The dimensions are checked before the reshape."""
    chunk = np.zeros((4, 78), np.float32).tobytes()
    reply = {"model": MODEL, "n_obs": 1, "image_keys": ["cam"], "shapes": {"cam": [3, 8, 8]}}
    reply |= {"chunk": chunk, "shape": shape}
    mocker.patch.object(LeRobotSonicPolicyClient, "_ask", side_effect=lambda *a: reply)
    client = LeRobotSonicPolicyClient("127.0.0.1", 1, 100)
    lerobot = {
        "state": np.zeros(28, np.float32),
        "image": np.zeros((8, 8, 3), np.uint8),
        "task": "task",
    }
    with pytest.raises(MalformedReplyError):
        client.get_action({"lerobot": lerobot})
    reply["shape"] = [4, 78]
    client.get_action({"lerobot": lerobot})


class _Raises(_BadIdentity):
    def get_action(self, inputs: Any, deadline_at: float | None = None) -> Any:
        raise KeyError("boom")


def test_unexpected_exception_in_the_request_is_the_invalid_result():
    """Review 8, class B: an exception that is not a missing answer (not a timeout, not a socket error) is not a
    failed inference: the invalid result, so the controller freezes."""
    w = PolicyWorker(lambda: _Raises(), "task", np.arange(7), observation)
    w.pin(MODEL)
    assert w._infer(observation()) == {} and "KeyError" in w.last_error


def test_worker_thread_survives_an_exception_outside_the_request(server):
    """Review 8, class B: the observation callback raises. The worker thread lives and reports the invalid result."""
    s = server()
    calls = [0]

    def observe() -> dict[str, Any]:
        calls[0] += 1
        if calls[0] == 1:
            raise RuntimeError("boom")
        return observation()

    w = PolicyWorker(
        lambda: LeRobotSonicPolicyClient("127.0.0.1", s.port, 10000), "task", np.arange(7), observe
    ).start()
    try:
        w.request(1)
        epoch, captured, rows = wait(lambda: w.results(), 5)[0]
        assert epoch == 1 and rows is not None and not usable_chunk(rows, captured)
        w.request(2)
        assert wait(lambda: w.results(), 5)[0][2] is not None and w._thread.is_alive()
    finally:
        w.stop()


def test_empty_chunk_then_no_identity_answer_is_the_invalid_result(server):
    """Review 8, finding 5: the server answers with a chunk that has no rows, and the identity request then gets no
    answer. An answer came and it is wrong: the invalid result, not a failed inference."""
    s = server(rows=_empty_rows)
    client = LeRobotSonicPolicyClient("127.0.0.1", s.port, 10000)

    def no_answer(deadline_at: float | None = None) -> str:
        raise TimeoutError("no identity answer")

    client.served = no_answer  # type: ignore[method-assign]
    w = PolicyWorker(lambda: client, "task", np.arange(7), observation)
    try:
        w.pin(MODEL)
        assert w._infer(observation()) == {} and "malformed" in w.last_error
    finally:
        client.close()
