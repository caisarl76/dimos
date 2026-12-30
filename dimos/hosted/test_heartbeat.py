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

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass
import json
import multiprocessing
import os
import signal
import socket
import threading
import time

import pytest
import zenoh

from dimos.core.global_config import GlobalConfig
from dimos.hosted.heartbeat import HeartbeatWatch, root_heartbeat, subscribe_root_heartbeat
from dimos.protocol.service.zenohservice import (
    ZenohConfig,
    ZenohSessionPool,
    default_session_pool,
)
from dimos.utils.testing.waiting import wait_until


def _free_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return int(probe.getsockname()[1])


@dataclass
class ZenohPair:
    global_config: GlobalConfig
    root_session: zenoh.Session
    endpoint: str


@pytest.fixture
def zenoh_pair() -> Iterator[ZenohPair]:
    """A loopback router, a root client session on it, and a GlobalConfig that dials it."""
    endpoint = f"tcp/127.0.0.1:{_free_port()}"
    pool = ZenohSessionPool()
    pool.acquire(ZenohConfig(mode="router", listen=[endpoint], connect=[], multicast=False))
    root = pool.acquire(
        ZenohConfig(mode="client", connect=[endpoint], multicast=False, scouting=False)
    )
    g = GlobalConfig(
        zenoh_mode="client", zenoh_connect=endpoint, zenoh_multicast=False, zenoh_scouting=False
    )
    try:
        yield ZenohPair(g, root, endpoint)
    finally:
        default_session_pool.close_all()
        pool.close_all()


def test_watch_fresh_then_expires() -> None:
    t = [0.0]
    w = HeartbeatWatch(expiry_s=1.0, clock=lambda: t[0])
    assert not w.fresh() and not w.seen()
    w.observe(1)
    assert w.fresh() and w.seen()
    t[0] = 0.99
    assert w.fresh()
    t[0] = 1.01
    assert not w.fresh()


def test_repeated_or_lower_seq_does_not_refresh() -> None:
    t = [0.0]
    w = HeartbeatWatch(clock=lambda: t[0])
    w.observe(5)
    t[0] = 0.9
    w.observe(5)
    w.observe(4)
    t[0] = 1.05
    assert not w.fresh()


def test_publisher_reaches_subscriber(zenoh_pair: ZenohPair) -> None:
    seqs: list[int] = []
    undeclare = subscribe_root_heartbeat("run-1", zenoh_pair.global_config, seqs.append)
    with root_heartbeat(zenoh_pair.root_session, "run-1"):
        wait_until(lambda: len(seqs) >= 5, timeout=3.0, interval=0.02)
    assert seqs[0] >= 1
    assert seqs == sorted(seqs) and len(set(seqs)) == len(seqs)
    undeclare()


def test_other_run_id_and_malformed_payload_ignored(zenoh_pair: ZenohPair) -> None:
    seqs: list[int] = []
    undeclare = subscribe_root_heartbeat("run-1", zenoh_pair.global_config, seqs.append)
    with root_heartbeat(zenoh_pair.root_session, "run-2"):
        time.sleep(0.5)
    assert seqs == []
    # Same key, bad payloads, then a good one: only the good one is delivered.
    pub = zenoh_pair.root_session.declare_publisher("dimos/runs/run-1/heartbeat")
    pub.put(b"not json")
    pub.put(json.dumps({"run_id": "run-1"}))
    pub.put(json.dumps({"run_id": "run-1", "seq": 7}))
    wait_until(lambda: seqs == [7], timeout=3.0, interval=0.02)
    pub.undeclare()
    undeclare()


def test_publisher_stops_on_exit(zenoh_pair: ZenohPair) -> None:
    seqs: list[int] = []
    undeclare = subscribe_root_heartbeat("run-1", zenoh_pair.global_config, seqs.append)
    with root_heartbeat(zenoh_pair.root_session, "run-1"):
        wait_until(lambda: len(seqs) >= 2, timeout=3.0, interval=0.02)
    assert not any(t.name == "heartbeat-run-1" for t in threading.enumerate())
    time.sleep(0.2)
    count = len(seqs)
    time.sleep(0.4)
    assert len(seqs) == count
    undeclare()


def _child_root(endpoint: str, ready: multiprocessing.synchronize.Event) -> None:
    pool = ZenohSessionPool()
    session = pool.acquire(
        ZenohConfig(mode="client", connect=[endpoint], multicast=False, scouting=False)
    )
    with root_heartbeat(session, "run-1"):
        ready.set()
        time.sleep(60)


def test_sigkill_root_expires_within_1s(zenoh_pair: ZenohPair) -> None:
    ctx = multiprocessing.get_context("spawn")
    ready = ctx.Event()
    child = ctx.Process(target=_child_root, args=(zenoh_pair.endpoint, ready), daemon=True)
    watch = HeartbeatWatch()
    undeclare = subscribe_root_heartbeat("run-1", zenoh_pair.global_config, watch.observe)
    child.start()
    try:
        assert ready.wait(30)
        wait_until(watch.fresh, timeout=5.0, interval=0.02)
        assert child.pid is not None
        killed_at = time.monotonic()
        os.kill(child.pid, signal.SIGKILL)
        wait_until(lambda: not watch.fresh(), timeout=1.1, interval=0.01)
        print(f"SIGKILL -> not fresh after {time.monotonic() - killed_at:.3f}s")
    finally:
        child.kill()
        child.join(5)
        undeclare()


def test_a_lapse_between_two_checks_is_counted() -> None:
    """Review R5-3: beats at 0.000 and 1.002 with checks at 0.999 and 1.004 (expiry 1 s)."""
    t = [0.0]
    w = HeartbeatWatch(expiry_s=1.0, clock=lambda: t[0])
    w.observe(1)
    mark = w.lapses()
    t[0] = 0.999
    assert w.fresh_since(mark)
    t[0] = 1.002
    w.observe(2)
    t[0] = 1.004
    assert w.fresh()  # a plain sample misses the lapse
    assert w.lapses() == mark + 1 and not w.fresh_since(mark)
    assert w.fresh_since(w.lapses())  # a new run, admitted now, is fine
