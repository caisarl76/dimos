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

from typing import Any

import pytest

from dimos.robot.unitree.g1.sonic_motion_fleet_core import (
    DriftWatch,
    PollHealth,
    Probe,
    action_for,
    clock_pairs,
    conditions_differ,
    left_plan,
    ready,
    valid_status,
)


def probe(offset: float, u: float = 0.001, t0: float = 100.0) -> Probe:
    t1 = t0 + 2 * u
    return (t0, t1, (t0 + t1) / 2 + offset)


# clock


def test_clock_within_limit() -> None:
    v = clock_pairs({"222": [probe(0.00395)], "224": [probe(-0.00395)]})
    assert v.ok
    assert v.pairs[0][2] == pytest.approx(0.0099)


def test_clock_over_limit() -> None:
    v = clock_pairs({"222": [probe(0.005)], "224": [probe(-0.005)]})
    assert not v.ok
    assert v.pairs[0][2] == pytest.approx(0.012)
    assert "222-224" in v.text
    assert "error 12.0 ms" in v.text


def test_clock_picks_smallest_uncertainty() -> None:
    v = clock_pairs({"222": [probe(0.05, u=0.01), probe(0.001, u=0.0005)]})
    off, u = v.offsets["222"]
    assert off == pytest.approx(0.001)
    assert u == pytest.approx(0.0005)


def test_clock_one_robot_ok() -> None:
    v = clock_pairs({"222": [probe(0.1)]})
    assert v.ok
    assert v.pairs == []


def test_clock_empty_probe_list() -> None:
    v = clock_pairs({"222": [probe(0.0)], "224": []})
    assert not v.ok
    assert "224" in v.text


# conditions


def test_conditions_speed_differs() -> None:
    c = {"222": {"speed": 1.0, "frames": 10}, "224": {"speed": 0.9, "frames": 10}}
    assert conditions_differ(c) == [("224", "speed")]


def test_conditions_none_equal() -> None:
    c = {"222": {"music_sha256": None}, "224": {"music_sha256": None}}
    assert conditions_differ(c) == []


def test_conditions_none_on_one() -> None:
    c = {"222": {"music_sha256": "abc"}, "224": {"music_sha256": None}}
    assert conditions_differ(c) == [("224", "music_sha256")]


def test_conditions_missing_key() -> None:
    c = {"222": {"speed": 1.0, "look": "a"}, "224": {"speed": 1.0}}
    assert conditions_differ(c) == [("224", "look")]


def test_conditions_one_robot() -> None:
    assert conditions_differ({"222": {"speed": 1.0}}) == []


# ready


def good() -> dict[str, Any]:
    return {
        "state": "idle",
        "engaged": True,
        "approved": True,
        "why": "",
        "feedback_fresh": True,
        "planner_active": True,
        "heartbeat_fresh": True,
        "detached": False,
    }


def test_ready_good() -> None:
    assert ready(good()) is None


def test_ready_not_dict() -> None:
    assert ready("x") == "no valid status"
    assert ready({}) == "no valid status"


def test_ready_reasons_in_order() -> None:
    s = {
        "state": "play",
        "engaged": False,
        "approved": False,
        "why": "",
        "feedback_fresh": False,
        "planner_active": False,
        "heartbeat_fresh": None,
        "detached": True,
    }
    assert ready(s) == "not idle (play)"
    s["state"] = "idle"
    assert ready(s) == "not engaged"
    s["engaged"] = True
    assert ready(s) == "needs a new engage: see the robot"
    s["why"] = "estop"
    assert ready(s) == "needs a new engage: estop"
    s["approved"] = True
    assert ready(s) == "no fresh feedback from the SONIC deploy"
    s["feedback_fresh"] = True
    assert ready(s) == "the deploy does not report planner control"
    s["planner_active"] = True
    assert ready(s) == "no fresh root heartbeat"
    s["heartbeat_fresh"] = True
    assert ready(s) == "detached"


# left_plan


def member(state: str = "play", **kw: Any) -> dict[str, Any]:
    run_id = None if state in ("idle", "ended") else "r1"
    return {
        "state": state,
        "leaving": "",
        "detached": False,
        "last": None,
        "run_id": run_id,
        "lag_s": 0.0,
        "lag_max_s": 0.0,
        "start_error_s": None,
        **kw,
    }


def test_left_plan_other_run() -> None:
    assert left_plan(member("play", run_id="r0"), {"play"}, False, "r1") == "other_run"


def test_left_plan_this_runs_end_reason() -> None:
    last = {"run_id": "r1", "end_reason": "stopped_local"}
    assert left_plan(member("idle", last=last), {"play"}, False, "r1") == "stopped_local"


@pytest.mark.parametrize(
    "change",
    [
        {"lag_s": "0.1"},
        {"lag_s": True},
        {"lag_max_s": float("nan")},
        {"lag_s": float("inf")},
        {"start_error_s": "x"},
        {"run_id": 7},
        {"last": "done"},
        {"last": {"run_id": None}},
    ],
)
def test_valid_status_rejects_bad_fields(change: dict[str, Any]) -> None:
    assert valid_status(member()) and not valid_status({**member(), **change})


def test_left_plan_leaving() -> None:
    assert left_plan(member(leaving="stopped_local"), {"play"}, False, "r1") == "stopped_local"


def test_left_plan_unexpected_state() -> None:
    assert left_plan(member("paused"), {"play"}, False, "r1") == "state:paused"


def test_left_plan_expected_state() -> None:
    assert left_plan(member("play"), {"play"}, False, "r1") is None


def test_left_plan_completed_this_run() -> None:
    last = {"run_id": "r1", "end_reason": "completed"}
    assert left_plan(member("ended", last=last), {"play"}, False, "r1") is None


def test_left_plan_completed_other_run() -> None:
    last = {"run_id": "r0", "end_reason": "completed"}
    assert left_plan(member("ended", last=last), {"play"}, False, "r1") == "state:ended"


def test_left_plan_link_lost_wins() -> None:
    assert left_plan(member("play"), {"play"}, True, "r1") == "link_lost"


def test_left_plan_missing_leaving() -> None:
    s = member("play")
    del s["leaving"]
    assert left_plan(s, {"play"}, False, "r1") == "bad_status"


# action_for


@pytest.mark.parametrize(
    ("state", "action"),
    [
        ("prepared", "cancel"),
        ("committed", "cancel"),
        ("hold", "cancel"),
        ("play", "stop_run"),
        ("pausing", "none"),
        ("paused", "none"),
        ("stopping", "none"),
        ("returning", "none"),
        ("settle", "none"),
        ("handback", "none"),
        ("ended", "none"),
        ("idle", "none"),
        ("mystery", "none"),
    ],
)
def test_action_for(state: str, action: str) -> None:
    assert action_for(state, False) == action


def test_action_for_detached() -> None:
    assert action_for("play", True) == "none"


# DriftWatch


def two(behind_b: float, lag_max: float = 0.0) -> dict[str, tuple[float, float]]:
    return {"222": (0.0, lag_max), "224": (behind_b, 0.0)}


def test_drift_ok() -> None:
    assert DriftWatch().update(two(0.019), 0.0).mark == "ok"


def test_drift_mark() -> None:
    assert DriftWatch().update(two(0.021), 0.0).mark == "drift"


def test_drift_not_yet_out_of_sync() -> None:
    w = DriftWatch()
    w.update(two(0.051), 0.0)
    assert w.update(two(0.051), 0.9).mark == "drift"


def test_drift_out_of_sync_after_hold() -> None:
    w = DriftWatch()
    w.update(two(0.051), 0.0)
    v = w.update(two(0.051), 1.0)
    assert v.mark == "out_of_sync"
    assert not v.stop


def test_drift_count_restarts_after_dip() -> None:
    w = DriftWatch()
    w.update(two(0.051), 0.0)
    w.update(two(0.04), 0.5)
    w.update(two(0.051), 0.6)
    assert w.update(two(0.051), 1.0).mark == "drift"
    assert w.update(two(0.051), 1.6).mark == "out_of_sync"


def test_drift_lag_stop() -> None:
    assert DriftWatch().update(two(0.0, lag_max=0.21), 0.0).stop


def test_drift_action_stop() -> None:
    w = DriftWatch(drift_action="stop")
    assert not w.update(two(0.051), 0.0).stop
    assert w.update(two(0.051), 1.0).stop


def test_drift_start_error_counts() -> None:
    v = DriftWatch().update({"222": (0.000, 0.0), "224": (0.030, 0.0)}, 0.0)
    assert v.drift_s == pytest.approx(0.030)
    assert v.mark == "drift"


def test_drift_one_robot() -> None:
    assert DriftWatch().update({"222": (0.3, 0.0)}, 0.0).drift_s == 0.0


# PollHealth


def test_poll_lost_without_ok() -> None:
    h = PollHealth(now=10.0)
    assert not h.lost(10.7)
    assert h.lost(10.81)


def test_poll_lost_after_ok() -> None:
    h = PollHealth(now=10.0)
    h.ok(10.5)
    assert not h.lost(11.2)
    assert h.lost(11.31)
