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

"""SyncSlot, the robot side of a synchronized run (plan Task 7, pure part)."""

from __future__ import annotations

import itertools

import pytest

from dimos.robot.unitree.g1.sonic_motion_sync import MIN_HOLD_LEAD_S, REMEMBERED, SyncSlot

TICK = 0.02
HOLD = 2.0


def _renew(slot: SyncSlot, run_id: str, *times: float) -> None:
    """The fleet's keepalives, each within the lease of the one before."""
    for t in times:
        assert slot.keepalive(run_id, t), t


def _prepared(slot: SyncSlot, run_id: str = "r1", lead: float = 5.0) -> None:
    assert slot.prepare(run_id, 1000.0, 50.0, 1000.0 + lead, HOLD, busy=False).ok


def test_prepare_converts_the_start_to_monotonic_once() -> None:
    slot = SyncSlot()
    _prepared(slot, lead=5.0)
    assert slot.state == "prepared"
    assert slot.start_mono == 55.0 and slot.hold_begin_mono == 53.0


def test_prepare_window() -> None:
    slot = SyncSlot()
    too_close = slot.prepare("r1", 1000.0, 50.0, 1000.0 + HOLD + 0.99, HOLD, busy=False)
    assert not too_close.ok and "too close" in too_close.text
    assert slot.prepare("r1", 1000.0, 50.0, 1000.0 + HOLD + 1.0, HOLD, busy=False).ok
    far = SyncSlot().prepare("r2", 1000.0, 50.0, 1030.01, HOLD, busy=False)
    assert not far.ok and "too far" in far.text


def test_prepare_refused_while_busy_or_another_run_held() -> None:
    slot = SyncSlot()
    assert not slot.prepare("r1", 1000.0, 50.0, 1005.0, HOLD, busy=True).ok
    _prepared(slot)
    other = slot.prepare("r2", 1000.0, 50.0, 1005.0, HOLD, busy=False)
    assert not other.ok and "r1" in other.text


def test_same_prepare_twice_is_the_same_answer() -> None:
    slot = SyncSlot()
    first = slot.prepare("r1", 1000.0, 50.0, 1005.0, HOLD, busy=False)
    again = slot.prepare("r1", 1001.0, 51.0, 1009.0, HOLD, busy=True)
    assert again == first and slot.start_mono == 55.0


def test_commit_rules() -> None:
    slot = SyncSlot()
    assert not slot.commit("r1", 50.0).ok  # not prepared
    _prepared(slot)
    assert not slot.commit("r9", 50.1).ok
    first = slot.commit("r1", 50.1)
    assert first.ok and slot.state == "committed"
    assert slot.commit("r1", 50.2) == first


def test_commit_after_the_hold_time_is_refused() -> None:
    slot = SyncSlot()
    _prepared(slot)
    late = slot.commit("r1", 53.0)
    assert not late.ok and "too late" in late.text.lower()


def test_no_commit_by_the_hold_time_cancels_itself() -> None:
    slot = SyncSlot()
    _prepared(slot)
    assert slot.tick(52.98, TICK) == "none"
    assert slot.tick(52.995, TICK) == "self_cancel"


def test_committed_slot_begins_the_hold_on_the_nearest_tick() -> None:
    slot = SyncSlot()
    _prepared(slot)
    slot.commit("r1", 50.1)
    _renew(slot, "r1", 51.0, 52.0, 52.9)
    assert slot.tick(52.98, TICK) == "none"
    assert slot.tick(52.991, TICK) == "begin_hold"
    assert slot.state == "started"
    assert slot.tick(53.0, TICK) == "none"


def test_cancel() -> None:
    slot = SyncSlot()
    assert slot.cancel("r1") == "none"
    _prepared(slot)
    assert slot.cancel("r1") == "dropped" and slot.state == "empty"
    _prepared(slot, "r2")
    slot.commit("r2", 50.1)
    _renew(slot, "r2", 51.0, 52.0, 52.9)
    slot.tick(53.0, TICK)
    assert slot.cancel("r2") == "stop" and slot.state == "started"
    assert slot.cancel("r9") == "none"


def test_keepalive_only_for_this_committed_run() -> None:
    slot = SyncSlot()
    _prepared(slot)
    assert not slot.keepalive("r1", 50.1)  # prepared only
    slot.commit("r1", 50.1)
    assert not slot.keepalive("r9", 50.2)
    assert slot.keepalive("r1", 50.2)


def test_contact_lost_after_the_expiry_once() -> None:
    slot = SyncSlot(contact_expiry_s=1.0)
    _prepared(slot, lead=10.0)
    slot.commit("r1", 50.0)
    assert slot.tick(50.99, TICK) == "none"
    assert slot.tick(51.01, TICK) == "contact_lost"
    assert slot.tick(51.02, TICK) == "none"
    assert slot.contact_fresh(51.02) is False


def test_two_missed_keepalives_do_not_lose_contact() -> None:
    slot = SyncSlot(contact_expiry_s=1.0)
    _prepared(slot, lead=10.0)
    slot.commit("r1", 50.0)
    for t in (50.1, 50.2, 50.5, 50.6):  # 0.3 s gap: two lost polls
        slot.keepalive("r1", t)
        assert slot.tick(t, TICK) == "none"
    assert slot.contact_fresh(50.6) is True


def test_detached_slot_has_no_lease() -> None:
    slot = SyncSlot(contact_expiry_s=1.0)
    _prepared(slot)
    slot.commit("r1", 50.1)
    _renew(slot, "r1", 51.0, 52.0, 52.9)
    slot.tick(53.0, TICK)
    assert slot.release("r1", 53.1, True)  # it plays: only a playing robot can be paused
    slot.detach()
    assert slot.contact_fresh(60.0) is None
    assert slot.tick(60.0, TICK) == "none"
    assert not slot.keepalive("r1", 60.0)


def test_finished_ids_are_refused_and_the_oldest_is_forgotten() -> None:
    slot = SyncSlot()
    for i in range(REMEMBERED + 1):
        _prepared(slot, f"r{i}")
        slot.finish(f"r{i}")
    assert not slot.prepare("r16", 1000.0, 50.0, 1005.0, HOLD, busy=False).ok
    assert not slot.commit("r16", 50.0).ok
    assert slot.prepare("r0", 1000.0, 50.0, 1005.0, HOLD, busy=False).ok  # pushed out


def test_a_cancelled_run_cannot_be_committed() -> None:
    slot = SyncSlot()
    _prepared(slot)
    slot.cancel("r1")
    late = slot.commit("r1", 50.1)
    assert not late.ok and "cancelled" in late.text


def test_review_counterexample_no_keepalive_never_begins() -> None:
    """C3 review: prepare 3.1 s ahead, hold 2 s, commit at 0.2 s, no keepalive: no hold."""
    slot = SyncSlot()
    assert slot.prepare("r", 0.0, 0.0, 3.1, 2.0, busy=False).ok
    assert slot.commit("r", 0.2).ok
    assert slot.tick(1.1, TICK) == "self_cancel"


@pytest.mark.parametrize(
    "lead,hold,commit_at,keepalives,expiry",
    [
        (lead, hold, commit_at, ka, 1.0)
        for lead, hold, commit_at, ka in itertools.product(
            [3.0, 4.0, 6.0, 10.0],
            [0.5, 2.0],
            [0.1, 0.5, 1.5],
            [(), (0.3,), (0.3, 0.9), "every 0.1 s", "every 0.1 s until 1.0"],
        )
        if lead - hold >= MIN_HOLD_LEAD_S and commit_at < lead - hold
    ],
)
def test_hold_begins_only_after_a_confirming_keepalive_within_the_lease(
    lead: float, hold: float, commit_at: float, keepalives: object, expiry: float
) -> None:
    """For every start: a keepalive came after the commit, and the last one is at most
    `expiry` old at the hold time. Otherwise the slot drops the run before the hold."""
    slot = SyncSlot(contact_expiry_s=expiry)
    assert slot.prepare("r", 0.0, 0.0, lead, hold, busy=False).ok
    if isinstance(keepalives, str):
        stop = 1.0 if keepalives.endswith("1.0") else lead
        times = [commit_at + 0.1 * k for k in range(1, 200) if commit_at + 0.1 * k < stop]
    else:
        times = [commit_at + t for t in keepalives]
    t, last_ka, began, i = 0.0, None, False, 0
    while t < lead + 1.0 and slot.state != "empty":
        if abs(t - commit_at) < 1e-9:
            assert slot.commit("r", t).ok
        while i < len(times) and times[i] <= t + 1e-9:
            if slot.keepalive("r", times[i]):
                last_ka = times[i]
            i += 1
        action = slot.tick(t, TICK)
        if action == "begin_hold":
            began = True
            assert last_ka is not None and last_ka > commit_at
            assert t - last_ka <= expiry
            break
        if action in ("self_cancel", "contact_lost"):
            slot.finish("r")  # what the executor does: the run is dropped
            break
        t = round(t + TICK / 2, 6)
    if not times:
        assert not began


def _started(slot: SyncSlot) -> None:
    """r1 holds from 53, T = 55 on the slot's clock."""
    _prepared(slot)
    slot.commit("r1", 50.1)
    _renew(slot, "r1", 51.0, 52.0, 52.9)
    assert slot.tick(53.0, TICK) == "begin_hold"


def test_a_started_run_without_a_release_is_refused_once_shortly_before_the_start() -> None:
    slot = SyncSlot(contact_expiry_s=10.0)
    _started(slot)
    assert slot.tick(54.89, TICK) == "none"
    assert slot.tick(54.91, TICK) == "not_released"
    assert slot.tick(54.93, TICK) == "none"
    assert not slot.release("r1", 54.95, True) and not slot.released  # too late
    assert slot.tick(55.1, TICK) == "none"


def test_a_release_counts_only_for_this_run_in_its_hold() -> None:
    slot = SyncSlot(contact_expiry_s=10.0)
    _prepared(slot)
    assert not slot.release("r1", 50.0, True)  # prepared
    slot.commit("r1", 50.1)
    slot.keepalive("r1", 52.9)
    assert not slot.release("r1", 52.9, True)  # committed
    assert slot.tick(53.0, TICK) == "begin_hold"
    assert not slot.release("r9", 53.5, True) and not slot.released
    assert not slot.release("r1", 54.0, False)  # this member is not ready itself
    assert slot.release("r1", 54.8, True)
    assert slot.tick(54.95, TICK) == "none" and slot.release("r1", 55.5, True)  # a repeat
    slot.finish("r1")
    _prepared(slot, "r2")
    assert not slot.released


def test_an_expired_lease_is_not_renewed_and_gives_no_release() -> None:
    """The transmit thread stalls over the expiry; a late call must not revive the lease."""
    slot = SyncSlot(contact_expiry_s=1.0)
    _started(slot)  # the last keepalive at 52.9
    assert not slot.release("r1", 53.95, True)
    assert not slot.keepalive("r1", 53.95)
    assert slot.tick(53.96, TICK) == "contact_lost"
