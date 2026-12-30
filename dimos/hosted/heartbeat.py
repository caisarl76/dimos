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

"""A blueprint root's heartbeat: 10 Hz on a run key, so a fragment can tell a dead root within ~1 s."""

from __future__ import annotations

from collections.abc import Callable, Iterator
from contextlib import contextmanager
import json
from pathlib import Path
import threading
import time

import zenoh

from dimos.core.global_config import GlobalConfig
from dimos.hosted.protocol import RUN_HEARTBEAT_KEY
from dimos.protocol.service.zenohservice import ZenohConfig, default_session_pool, split_csv
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class HeartbeatWatch:
    """Fresh while a newer sequence number arrived within `expiry_s` on the local clock.

    `lapses()` counts the beats that came after the deadline: a check that samples `fresh()`
    may miss a short lapse between two samples, so an active run compares counts too."""

    def __init__(self, expiry_s: float = 1.0, clock: Callable[[], float] = time.monotonic) -> None:
        self._expiry_s = expiry_s
        self._clock = clock
        self._lock = threading.Lock()
        self._highest: int | None = None
        self._refreshed_at = 0.0
        self._lapses = 0

    def observe(self, seq: int) -> None:
        """Refresh on a sequence number above every one seen; a repeat or a replay does not."""
        with self._lock:
            if self._highest is None or seq > self._highest:
                now = self._clock()
                if self._highest is not None and now - self._refreshed_at > self._expiry_s:
                    self._lapses += 1
                self._highest = seq
                self._refreshed_at = now

    def seen(self) -> bool:
        with self._lock:
            return self._highest is not None

    def fresh(self) -> bool:
        with self._lock:
            return (
                self._highest is not None and self._clock() - self._refreshed_at <= self._expiry_s
            )

    def snapshot(self) -> tuple[bool, bool, int]:
        """(seen, fresh, lapses), read together: a beat between two reads cannot split them."""
        with self._lock:
            fresh = (
                self._highest is not None and self._clock() - self._refreshed_at <= self._expiry_s
            )
            return self._highest is not None, fresh, self._lapses

    def lapses(self) -> int:
        with self._lock:
            return self._lapses

    def fresh_since(self, lapses: int) -> bool:
        """Fresh now and no lapse since `lapses` was read (an active run's mark)."""
        with self._lock:
            return self._lapses == lapses and (
                self._highest is not None and self._clock() - self._refreshed_at <= self._expiry_s
            )


@contextmanager
def root_heartbeat(session: zenoh.Session, run_id: str, period_s: float = 0.1) -> Iterator[None]:
    """Publish `{"run_id", "seq"}` on the run's heartbeat key until the block exits."""
    publisher = session.declare_publisher(RUN_HEARTBEAT_KEY.format(run_id=run_id))
    stop = threading.Event()

    def beat() -> None:
        seq = 0
        while not stop.is_set():
            seq += 1
            try:
                publisher.put(json.dumps({"run_id": run_id, "seq": seq}))
            except Exception:
                logger.warning("Heartbeat publish failed", run_id=run_id, exc_info=True)
            stop.wait(period_s)

    thread = threading.Thread(target=beat, name=f"heartbeat-{run_id}", daemon=True)
    thread.start()
    try:
        yield
    finally:
        stop.set()
        thread.join(timeout=1.0)
        publisher.undeclare()


def subscribe_root_heartbeat(
    run_id: str, g: GlobalConfig, on_seq: Callable[[int], None]
) -> Callable[[], None]:
    """Call `on_seq` with each heartbeat of `run_id`; returns the undeclare callable."""
    # ZenohConfig's defaults read the module-global config, so the fields come from `g` here.
    config = ZenohConfig(
        mode=g.zenoh_mode,
        connect=split_csv(g.zenoh_connect),
        scouting=g.zenoh_scouting,
        scouting_interface=g.zenoh_interface.strip(),
        multicast=g.zenoh_multicast,
        scout_addr=g.zenoh_scout_addr.strip(),
        gossip=g.zenoh_gossip,
        connect_timeout=g.zenoh_connect_timeout,
        shm=g.zenoh_shm,
    )
    session = default_session_pool.acquire(config)

    def on_sample(sample: zenoh.Sample) -> None:
        try:
            payload = json.loads(sample.payload.to_bytes())
            if payload["run_id"] != run_id:
                return
            seq = int(payload["seq"])
        except Exception:
            logger.debug("Ignoring malformed heartbeat", run_id=run_id, exc_info=True)
            return
        on_seq(seq)

    subscriber = session.declare_subscriber(RUN_HEARTBEAT_KEY.format(run_id=run_id), on_sample)
    return subscriber.undeclare


MAX_HOSTED_EXPIRY_S = 1.0  # a hosted safety module stops within 2 s of losing its root


def check_hosted_expiry(what: str, expiry_s: float) -> None:
    """A Host fragment checks its own resolved expiry: its environment may differ from the
    blueprint the root validated."""
    if not 0 < expiry_s <= MAX_HOSTED_EXPIRY_S:
        raise RuntimeError(
            f"a hosted {what} needs 0 < root_heartbeat_expiry_seconds <= {MAX_HOSTED_EXPIRY_S} s"
            f" (got {expiry_s})"
        )


class RootHeartbeatGate:
    """A module's view of its run's root heartbeat; a drop-flag file makes it ignore beats (sim only)."""

    def __init__(
        self,
        expiry_s: float = 1.0,
        drop_flag: Path | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.watch = HeartbeatWatch(expiry_s, clock)
        self._drop_flag = drop_flag
        self._unsubscribe: Callable[[], None] | None = None

    def observe(self, seq: int) -> None:
        if self._drop_flag is not None and self._drop_flag.exists():
            return
        self.watch.observe(seq)

    def subscribe(self, run_id: str, g: GlobalConfig) -> None:
        self._unsubscribe = subscribe_root_heartbeat(run_id, g, self.observe)

    def close(self) -> None:
        unsubscribe, self._unsubscribe = self._unsubscribe, None
        if unsubscribe is not None:
            unsubscribe()
