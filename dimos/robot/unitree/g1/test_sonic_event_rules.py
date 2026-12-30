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

import json
from pathlib import Path
from typing import Any

import pytest

from dimos.robot.unitree.g1.sonic_event_rules import (
    MIN_SAMPLES,
    Approved,
    ClockSample,
    check_prepared,
    event_ready,
    load_pairs,
    plan_clock,
    skew_verdict,
    start_for,
)

A224 = "a" * 64
A222 = "b" * 64
MUSIC = "c" * 64
PAIRS = {"bad": {"224": Approved(A224, MUSIC), "222": Approved(A222, None)}}


def _reply(motion: str, music: str | None, **over: Any) -> dict[str, Any]:
    cond = {
        "motion_sha256": motion,
        "music_sha256": music,
        "frames": 1500,
        "duration_s": 29.98,
        "speed": 1.0,
        "hold_s": 2.0,
        "ramp_s": 0.3,
        "return_s": 2.0,
        "settle_s": 1.0,
        "look": 60,
        "enter_blend": True,
        "revision": "r",
    }
    cond.update(over)
    return {
        "ok": True,
        "text": "prepared",
        "needs_release": True,
        "play_check": True,
        "conditions": cond,
    }


def _ok() -> dict[str, dict[str, Any]]:
    return {"224": _reply(A224, MUSIC), "222": _reply(A222, None)}


def test_check_prepared_passes_the_approved_pair() -> None:
    assert check_prepared("bad", _ok(), PAIRS) == []


def test_check_prepared_ignores_the_revision() -> None:
    replies = _ok()
    replies["222"]["conditions"]["revision"] = "other"
    assert check_prepared("bad", replies, PAIRS) == []


def test_check_prepared_finds_a_pair_field_mismatch() -> None:
    replies = _ok()
    replies["222"] = _reply(A222, None, frames=1499)
    assert any("frames" in p for p in check_prepared("bad", replies, PAIRS))


def test_check_prepared_finds_return_s_mismatch() -> None:
    replies = _ok()
    replies["224"] = _reply(A224, MUSIC, return_s=3.0)
    assert any("return_s" in p for p in check_prepared("bad", replies, PAIRS))


def test_check_prepared_finds_an_unapproved_motion() -> None:
    replies = _ok()
    replies["222"] = _reply("d" * 64, None)
    assert any("222" in p and "motion" in p for p in check_prepared("bad", replies, PAIRS))


def test_check_prepared_refuses_music_on_the_silent_robot() -> None:
    replies = _ok()
    replies["222"] = _reply(A222, MUSIC)
    assert any("222" in p and "music" in p for p in check_prepared("bad", replies, PAIRS))


def test_check_prepared_refuses_other_music() -> None:
    replies = _ok()
    replies["224"] = _reply(A224, "e" * 64)
    assert any("224" in p and "music" in p for p in check_prepared("bad", replies, PAIRS))


def test_check_prepared_refuses_missing_music() -> None:
    replies = _ok()
    replies["224"] = _reply(A224, None)
    assert any("224" in p and "music" in p for p in check_prepared("bad", replies, PAIRS))


def test_check_prepared_refuses_an_unknown_song_or_robot() -> None:
    assert check_prepared("catch catch", _ok(), PAIRS)
    replies = {**_ok(), "113": _reply(A224, None)}
    assert any("113" in p for p in check_prepared("bad", replies, PAIRS))


def test_check_prepared_refuses_a_failed_or_bad_reply() -> None:
    replies = _ok()
    replies["222"] = {"ok": False, "text": "busy"}
    assert any("222" in p for p in check_prepared("bad", replies, PAIRS))
    replies["222"] = {"ok": True, "needs_release": True, "play_check": True, "conditions": "x"}
    assert any("222" in p for p in check_prepared("bad", replies, PAIRS))


def test_load_pairs_reads_the_table(tmp_path: Path) -> None:
    path = tmp_path / "pairs.json"
    path.write_text(
        json.dumps(
            {
                "bad": {
                    "224": {"motion": "bad_hit", "motion_sha256": A224, "music_sha256": MUSIC},
                    "222": {"motion": "bad_hit_222", "motion_sha256": A222, "music_sha256": None},
                }
            }
        )
    )
    pairs = load_pairs(path)
    assert pairs["bad"]["224"] == Approved(A224, MUSIC, "bad_hit")
    assert pairs["bad"]["222"] == Approved(A222, None, "bad_hit_222")


@pytest.mark.parametrize(
    "body",
    [
        "not json",
        "[]",
        '{"bad": []}',
        '{"bad": {"224": {"motion_sha256": "short", "music_sha256": null}}}',
        '{"bad": {"224": {"music_sha256": null}}}',
        '{"bad": {"224": {"motion_sha256": "' + A224 + '", "music_sha256": 3}}}',
    ],
)
def test_load_pairs_rejects_a_bad_table(tmp_path: Path, body: str) -> None:
    path = tmp_path / "pairs.json"
    path.write_text(body)
    with pytest.raises(ValueError):
        load_pairs(path)


def test_load_pairs_reads_and_checks_hand_pose(tmp_path: Path) -> None:
    path = tmp_path / "pairs.json"
    e224 = {"motion": "wave_x3", "motion_sha256": A224, "music_sha256": None}
    e222 = {"motion": "wave_x3_dex3", "motion_sha256": A222, "music_sha256": None}
    path.write_text(json.dumps({"wave": {"224": e224, "222": {**e222, "hand_pose": "fist"}}}))
    pairs = load_pairs(path)["wave"]
    assert pairs["222"] == Approved(A222, None, "wave_x3_dex3", "fist")
    assert pairs["224"].hand_pose is None
    path.write_text(json.dumps({"wave": {"224": e224, "222": {**e222, "hand_pose": "claw"}}}))
    with pytest.raises(ValueError):
        load_pairs(path)


def test_check_prepared_compares_a_pinned_hand_pose() -> None:
    pairs = {
        "bad": {"224": Approved(A224, MUSIC, "", "open"), "222": Approved(A222, None, "", "fist")}
    }
    replies = {
        "224": _reply(A224, MUSIC, hand_pose="open"),
        "222": _reply(A222, None, hand_pose="fist"),
    }
    assert check_prepared("bad", replies, pairs) == []  # differing hands are no pair field
    replies["222"] = _reply(A222, None, hand_pose="open")
    assert check_prepared("bad", replies, pairs) == ["222: hands are open, approved fist"]
    assert check_prepared("bad", replies, PAIRS) == []  # not pinned: not checked


def test_load_pairs_rejects_a_missing_file(tmp_path: Path) -> None:
    with pytest.raises(ValueError):
        load_pairs(tmp_path / "none.json")


def _status(**over: Any) -> dict[str, Any]:
    status = {
        "state": "idle",
        "engaged": True,
        "approved": True,
        "why": "",
        "feedback_fresh": True,
        "planner_active": True,
        "heartbeat_fresh": None,  # no root heartbeat in the event setup
        "detached": False,
    }
    status.update(over)
    return status


def test_event_ready_needs_no_root_heartbeat() -> None:
    assert event_ready(_status(), show_required=False) is None


@pytest.mark.parametrize(
    "over",
    [
        {"state": "play"},
        {"engaged": False},
        {"approved": False},
        {"feedback_fresh": False},
        {"planner_active": False},
    ],
)
def test_event_ready_refuses(over: dict[str, Any]) -> None:
    assert event_ready(_status(**over), show_required=False) is not None


def test_event_ready_refuses_a_bad_status() -> None:
    assert event_ready(None, show_required=False) is not None


@pytest.mark.parametrize(
    "show",
    [None, {"state": "SHOW_RUNNING"}, {"state": "SHOW_WAIT_REQUESTED"}, {"state": "SHOW_UNKNOWN"}],
)
def test_event_ready_needs_the_show_waiting(show: Any) -> None:
    assert event_ready(_status(show=show), show_required=True) is not None


def test_event_ready_takes_the_show_waiting() -> None:
    status = _status(show={"state": "SHOW_WAITING"})
    assert event_ready(status, show_required=True) is None


def _probes(offset: float, rtt: float, n: int = 30) -> list[ClockSample]:
    """n probes; the shortest round trip is `rtt`, the robot clock is `offset` ahead."""
    out = []
    for i in range(n):
        t0 = 100.0 + i * 0.1
        r = rtt + 0.004 * (i % 5)
        out.append(ClockSample(t0, t0 + r, t0 + r / 2 + offset, 5000.0 + t0, 5000.0 + t0 + r))
    return out


def test_plan_clock_without_correction_refuses_a_large_offset() -> None:
    plan = plan_clock({"224": _probes(0.2, 0.004), "222": _probes(0.0, 0.004)}, correct=False)
    assert plan.verdict == "refuse"


def test_plan_clock_without_correction_takes_synced_clocks() -> None:
    plan = plan_clock({"224": _probes(0.001, 0.004), "222": _probes(0.0, 0.004)}, correct=False)
    assert plan.verdict == "target"
    assert plan.estimate_s == pytest.approx(0.001 + 0.002 + 0.002)


def test_plan_clock_with_correction_uses_the_round_trips() -> None:
    plan = plan_clock({"224": _probes(0.2, 0.010), "222": _probes(-0.1, 0.010)}, correct=True)
    assert plan.offsets["224"] == pytest.approx(0.2)
    assert plan.offsets["222"] == pytest.approx(-0.1)
    assert plan.estimate_s == pytest.approx(0.010)
    assert plan.verdict == "target"


def test_plan_clock_with_correction_allows_and_refuses() -> None:
    allowed = plan_clock({"224": _probes(0.2, 0.040), "222": _probes(0.0, 0.020)}, correct=True)
    assert allowed.verdict == "allowed"
    refused = plan_clock({"224": _probes(0.2, 0.080), "222": _probes(0.0, 0.040)}, correct=True)
    assert refused.verdict == "refuse"


def test_plan_clock_refuses_a_robot_without_probes() -> None:
    plan = plan_clock({"224": _probes(0.0, 0.004), "222": []}, correct=True)
    assert plan.verdict == "refuse"
    assert "222" in plan.text


def test_plan_clock_needs_enough_valid_samples() -> None:
    few = _probes(0.0, 0.004, n=MIN_SAMPLES - 1)
    plan = plan_clock({"224": _probes(0.0, 0.004), "222": few}, correct=True, tried={"222": 30})
    assert plan.verdict == "refuse" and f"{MIN_SAMPLES - 1} of 30" in plan.text
    ok = plan_clock({"224": _probes(0.0, 0.004), "222": _probes(0.0, 0.004, n=MIN_SAMPLES)},
                    correct=True, tried={"224": 30, "222": 30})  # fmt: skip
    assert ok.verdict == "target" and ok.samples == {"224": (30, 30), "222": (MIN_SAMPLES, 30)}


def test_plan_clock_drops_bad_samples() -> None:
    good = _probes(0.0, 0.004)
    bad = [
        ClockSample(1.0, 1.01, float("nan"), 10.0, 10.01),  # not finite
        ClockSample(1.0, 1.01, 1.0, 10.0, 9.9),  # negative round trip
        ClockSample(1.0, 2.0, 1.5, 10.0, 11.0),  # 1 s round trip
        ClockSample(1.0, 1.5, 1.0, 10.0, 10.001),  # the workstation wall clock jumped
    ]
    # The bad ones would give the shortest "round trips"; they must not be used.
    plan = plan_clock({"224": good + bad, "222": _probes(0.0, 0.004)}, correct=True)
    assert plan.samples["224"] == (30, 34)
    assert plan.uncertainty["224"] == pytest.approx(0.002)


def test_plan_clock_refuses_samples_far_apart() -> None:
    late = [x._replace(t0_mono=x.t0_mono + 60, t1_mono=x.t1_mono + 60) for x in _probes(0.0, 0.004)]
    plan = plan_clock({"224": _probes(0.0, 0.004), "222": late}, correct=True)
    assert plan.verdict == "refuse" and "span" in plan.text


def test_plan_clock_refuses_a_workstation_clock_set_between_samples() -> None:
    # Each sample is fine alone; from sample 15 on the wall clock is 0.2 s later (R24).
    moved = [x._replace(t0_wall=x.t0_wall + 0.2 * (i >= 15), t1_wall=x.t1_wall + 0.2 * (i >= 15),
                        robot_wall=x.robot_wall + 0.2 * (i >= 15))
             for i, x in enumerate(_probes(0.0, 0.004))]  # fmt: skip
    plan = plan_clock({"224": moved, "222": _probes(0.0, 0.004)}, correct=True)
    assert plan.verdict == "refuse" and "workstation clock changed" in plan.text


def test_plan_clock_refuses_a_robot_clock_set_between_samples() -> None:
    jumped = [x._replace(robot_wall=x.robot_wall + 0.05 * (i >= 15))
              for i, x in enumerate(_probes(0.0, 0.004))]  # fmt: skip
    plan = plan_clock({"224": jumped, "222": _probes(0.0, 0.004)}, correct=True)
    assert plan.verdict == "refuse" and "robot 224's clock changed" in plan.text


def test_plan_clock_takes_samples_that_agree_within_their_round_trips() -> None:
    # Slow samples scatter more, but within their own round trip: no refusal.
    noisy = [x._replace(robot_wall=x.robot_wall + (0.02 if i % 7 == 3 else 0.0),
                        t1_wall=x.t1_wall + 0.05 * (i % 7 == 3), t1_mono=x.t1_mono + 0.05 * (i % 7 == 3))
             for i, x in enumerate(_probes(0.0, 0.004))]  # fmt: skip
    plan = plan_clock({"224": noisy, "222": _probes(0.0, 0.004)}, correct=True)
    assert plan.verdict == "target", plan.text


def test_start_for() -> None:
    plan = plan_clock({"224": _probes(0.2, 0.010), "222": _probes(-0.1, 0.010)}, correct=True)
    assert start_for("224", 1000.0, plan, correct=True) == pytest.approx(1000.2)
    assert start_for("222", 1000.0, plan, correct=True) == pytest.approx(999.9)
    assert start_for("224", 1000.0, plan, correct=False) == 1000.0


@pytest.mark.parametrize(
    ("errors", "estimate", "verdict"),
    [
        ({"224": 0.010, "222": 0.005}, 0.005, "target"),
        ({"224": 0.035, "222": 0.005}, 0.005, "allowed"),
        ({"224": 0.080, "222": 0.005}, 0.005, "fail"),
        ({"224": 0.050, "222": 0.005}, 0.010, "undecided"),
    ],
)
def test_skew_verdict(errors: dict[str, float], estimate: float, verdict: str) -> None:
    skew, got = skew_verdict(errors, estimate)
    assert skew == pytest.approx(abs(errors["224"] - errors["222"]))
    assert got == verdict


def test_check_prepared_refuses_a_field_missing_on_both() -> None:
    replies = _ok()
    for reply in replies.values():
        del reply["conditions"]["return_s"]
    problems = check_prepared("bad", replies, PAIRS)
    assert any("224" in p and "return_s" in p for p in problems)
    assert any("222" in p and "return_s" in p for p in problems)


@pytest.mark.parametrize(
    "over",
    [{"frames": "1500"}, {"frames": -1}, {"frames": True}, {"look": 0},
     {"duration_s": float("nan")}, {"speed": 0.0}, {"hold_s": -0.1}, {"return_s": None}],
)  # fmt: skip
def test_check_prepared_refuses_bad_values(over: dict[str, Any]) -> None:
    replies = {"224": _reply(A224, MUSIC, **over), "222": _reply(A222, None, **over)}
    assert any("bad play conditions" in p for p in check_prepared("bad", replies, PAIRS))


def test_check_prepared_refuses_a_hold_too_short_for_the_release() -> None:
    replies = {"224": _reply(A224, MUSIC, hold_s=1.4), "222": _reply(A222, None, hold_s=1.4)}
    problems = check_prepared("bad", replies, PAIRS)
    assert len(problems) == 2 and all("too short to release" in p for p in problems), problems


@pytest.mark.parametrize("silent", [("224",), ("222",), ("224", "222")])
def test_check_prepared_refuses_a_reply_without_the_music_field(silent: tuple[str, ...]) -> None:
    pairs = {"wave": {r: Approved(h, None, "wave") for r, h in (("224", A224), ("222", A222))}}
    replies = {"224": _reply(A224, None), "222": _reply(A222, None)}
    assert check_prepared("wave", replies, pairs) == []
    for robot in silent:
        del replies[robot]["conditions"]["music_sha256"]
    problems = check_prepared("wave", replies, pairs)
    assert problems == [f"{r}: does not report its music file" for r in silent]


def test_load_pairs_takes_a_song_without_music(tmp_path: Path) -> None:
    path = tmp_path / "pairs.json"
    path.write_text(json.dumps({"wave": {
        "224": {"motion": "wave_x3", "motion_sha256": A224, "music_sha256": None},
        "222": {"motion": "wave_x3_dex3", "motion_sha256": A222, "music_sha256": None}}}))  # fmt: skip
    pairs = load_pairs(path)
    assert (
        pairs["wave"]["224"].music_sha256 is None and pairs["wave"]["222"].motion == "wave_x3_dex3"
    )


@pytest.mark.parametrize("key", [None, "music_sha265"])
def test_load_pairs_refuses_a_missing_or_misspelled_music_field(
    tmp_path: Path, key: str | None
) -> None:
    entry = {"motion": "bad_hit", "motion_sha256": A224, **({key: MUSIC} if key else {})}
    other = {"motion": "bad_hit_222", "motion_sha256": A222, "music_sha256": None}
    path = tmp_path / "pairs.json"
    path.write_text(json.dumps({"bad": {"224": entry, "222": other}}))
    with pytest.raises(ValueError, match="music_sha256 is missing"):
        load_pairs(path)


def _table(robots: dict[str, Any]) -> str:
    # Every entry gets a valid motion name, so only the rule under test can refuse the table.
    return json.dumps({"bad": {r: {"motion": f"m{r}", **e} for r, e in robots.items()}})


@pytest.mark.parametrize(
    "body",
    [
        "{}",
        _table({"224": {"motion_sha256": A224, "music_sha256": MUSIC}}),
        _table({"224": {"motion_sha256": A224, "music_sha256": MUSIC},
                "222": {"motion_sha256": A222, "music_sha256": None},
                "113": {"motion_sha256": A222, "music_sha256": None}}),
        _table({"224": {"motion_sha256": A224, "music_sha256": MUSIC},
                "222": {"motion_sha256": A222, "music_sha256": MUSIC}}),
        _table({"224": {"motion_sha256": A224, "music_sha256": None},
                "222": {"motion_sha256": A222, "music_sha256": MUSIC}}),
    ],
)  # fmt: skip
def test_load_pairs_needs_exactly_the_event_robots_and_one_music(tmp_path: Path, body: str) -> None:
    path = tmp_path / "pairs.json"
    path.write_text(body)
    with pytest.raises(ValueError):
        load_pairs(path)


@pytest.mark.parametrize(
    "over",
    [{}, {"hand_pose": "open"}, {"hand_pose": "fist", "speed": 0.5}],
    ids=["older player, no hand_pose", "open hands", "fists at speed 0.5"],
)
def test_a_dex3_motion_needs_a_reply_with_fists_at_speed_1(over: dict[str, Any]) -> None:
    """Also when the table does not pin the hands: an older player sends open hands."""
    pairs = {
        "wave": {
            "224": Approved(A224, None, "wave_x3"),
            "222": Approved(A222, None, "wave_x3_dex3"),
        }
    }
    replies = {"224": _reply(A224, None), "222": _reply(A222, None, **over)}
    if over.get("speed") == 0.5:
        replies["224"] = _reply(A224, None, speed=0.5)
    problems = check_prepared("wave", replies, pairs)
    assert any(p.startswith("222: wave_x3_dex3 plays only with closed fists") for p in problems), (
        problems
    )
    replies["222"] = _reply(A222, None, hand_pose="fist")
    replies["224"] = _reply(A224, None)
    assert check_prepared("wave", replies, pairs) == []


def test_check_prepared_refuses_a_player_without_the_play_check() -> None:
    replies = _ok()
    del replies["222"]["play_check"]  # the reply of eed33a108d
    assert check_prepared("bad", replies, PAIRS) == [
        "222: runs an older player without the release or the play check"
    ]


LINE = "e" * 64


def _line_table(e224: dict[str, Any], e222: dict[str, Any] | None = None) -> str:
    return _table({"224": {"motion_sha256": A224, "music_sha256": MUSIC, **e224},
                   "222": {"motion_sha256": A222, "music_sha256": None, **(e222 or {})}})  # fmt: skip


def test_a_line_is_in_the_table_with_its_hash(tmp_path: Path) -> None:
    path = tmp_path / "pairs.json"
    path.write_text(_line_table({"line": "12_dance_bad", "line_sha256": LINE}))
    assert load_pairs(path)["bad"]["224"].line == "12_dance_bad"
    assert load_pairs(path)["bad"]["222"].line is None


@pytest.mark.parametrize(
    "tables",
    [
        ({"line": "x"},),
        ({"line_sha256": LINE},),
        ({"line": "../x", "line_sha256": LINE},),
        ({"line": "x", "line_sha256": "e"},),
        ({}, {"line": "x", "line_sha256": LINE}),
    ],
)
def test_a_bad_line_entry_is_refused(tmp_path: Path, tables: tuple[dict[str, Any], ...]) -> None:
    path = tmp_path / "pairs.json"
    path.write_text(_line_table(*tables))
    with pytest.raises(ValueError):
        load_pairs(path)


def test_a_robot_may_stand_but_not_the_music_robot(tmp_path: Path) -> None:
    path = tmp_path / "pairs.json"
    plays = {"motion": "m", "motion_sha256": A224, "music_sha256": MUSIC}
    path.write_text(json.dumps({"bye": {"224": plays, "222": None}}))
    assert set(load_pairs(path)["bye"]) == {"224"}
    for bad in ({"224": None, "222": {**plays, "music_sha256": None}}, {"224": plays}):
        path.write_text(json.dumps({"bye": bad}))
        with pytest.raises(ValueError):
            load_pairs(path)
