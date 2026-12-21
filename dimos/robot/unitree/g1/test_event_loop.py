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

"""The two-robot dance loop against two fake robots behind the real event endpoint."""

from __future__ import annotations

from collections.abc import Iterator
import json
from pathlib import Path
import threading
import time

import pytest

from dimos.robot.unitree.g1 import event_loop
from dimos.robot.unitree.g1.demo_event_sync import Console
from dimos.robot.unitree.g1.sonic_test_support import wait_until
from dimos.robot.unitree.g1.test_event_sync import A222, A224, Rig, _playing

LINE = "e" * 64


@pytest.fixture
def rig(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Iterator[Rig]:
    monkeypatch.setattr(event_loop, "LINE_LEAD_S", 1.0)
    monkeypatch.setattr(event_loop, "APPLAUSE_LEAD_S", 0.8)
    pairs = {
        song: {
            "224": {"motion": song, "motion_sha256": A224, "music_sha256": None}
            | ({"line": f"line_{song}", "line_sha256": LINE} if song != "clap" else {}),
            "222": {"motion": f"{song}_dex3" if song != "clap" else song,
                    "motion_sha256": A222, "music_sha256": None, "hand_pose": "fist"},
        }
        for song in ("bad", "catch", "clap")
    }  # fmt: skip
    path = tmp_path / "pairs.json"
    path.write_text(json.dumps(pairs))
    r = Rig(path)
    r.robots["224"].music_sha = None
    r.robots["224"].line_sha = LINE
    yield r
    r.close()


def _console(rig: Rig, auto: bool = True) -> tuple[Console, list[str]]:
    for robot in rig.robots.values():
        robot.auto = auto
    said: list[str] = []
    console = Console(rig.fleet, said.append, ["bad", "catch"], "clap")
    wait_until(lambda: rig.fleet.stop_counts() is not None)
    return console, said


def _finish(rig: Rig, reason: str = "completed") -> None:
    for robot in rig.robots.values():
        robot.finish(reason)


def _waits(console: Console) -> None:
    assert console.loop is not None
    wait_until(lambda: not console.loop.going())  # type: ignore[union-attr]


def test_the_loop_plays_line_dance_applause_song_after_song(rig: Rig) -> None:
    console, said = _console(rig)
    console.key("l")
    wait_until(lambda: len(rig.robots["224"].prepared) >= 5, timeout=20.0)
    console.key("q")
    console.close()
    assert rig.robots["224"].prepared[:5] == [
        ("bad", "line_bad"), ("clap", ""), ("catch", "line_catch"), ("clap", ""),
        ("bad", "line_bad"),
    ]  # fmt: skip
    assert [n for n, _ in rig.robots["222"].prepared[:3]] == ["bad_dex3", "clap", "catch_dex3"]
    assert all(line == "" for _, line in rig.robots["222"].prepared)  # only 224 speaks
    count = len(rig.robots["224"].prepared)
    time.sleep(0.5)
    assert len(rig.robots["224"].prepared) == count and not console.loop.going()  # type: ignore[union-attr]


def test_w_plays_the_dance_to_its_end_without_applause(rig: Rig) -> None:
    console, said = _console(rig, auto=False)
    console.key("l")
    wait_until(lambda: _playing(rig))
    console.key("w")
    time.sleep(0.3)
    assert _playing(rig)
    _finish(rig)
    _waits(console)
    assert [n for n, _ in rig.robots["224"].prepared] == ["bad"]
    assert "WAITING (w); l goes on with 'catch'" in said[-1]
    console.key("l")  # the next song, not the same one again
    wait_until(lambda: _playing(rig))
    console.key("w")
    console.key("l")  # taken back: the applause follows
    _finish(rig)
    wait_until(lambda: len(rig.robots["224"].prepared) == 3)
    assert [n for n, _ in rig.robots["224"].prepared] == ["bad", "catch", "clap"]
    console.close()


def test_p_is_refused_while_the_loop_runs(rig: Rig) -> None:
    console, said = _console(rig, auto=False)
    console.key("l")
    wait_until(lambda: _playing(rig))
    console.key("p catch")
    assert "loop is running" in said[-1]
    console.close()


@pytest.mark.parametrize("who", ["workstation", "224", "222"])
@pytest.mark.parametrize("when", ["setup", "play"])
def test_a_stop_in_an_act_ends_the_loop(rig: Rig, who: str, when: str) -> None:
    console, said = _console(rig, auto=False)
    for robot in rig.robots.values():
        robot.clock_delay = 0.01
    console.key("l")
    if when == "play":
        wait_until(lambda: _playing(rig))
    else:
        time.sleep(0.2)  # in the clock check: nothing is prepared yet
    if who == "workstation":
        console.key("s")
    else:
        robot = rig.robots[who]
        robot.status["stops"] += 1
        if when == "play":
            robot.finish("stopped_by_request")
    _waits(console)
    assert "WAITING" in said[-1]
    time.sleep(0.4)
    assert not any("sync_commit" in r.methods() for r in rig.robots.values()) or when == "play"
    assert all(len(r.prepared) <= 1 for r in rig.robots.values())
    assert all(r._status()["state"] == "idle" for r in rig.robots.values())


@pytest.mark.parametrize("who", ["workstation", "224", "222"])
def test_a_stop_between_two_acts_starts_nothing_more(rig: Rig, who: str) -> None:
    """Nothing runs at that moment: a robot's stop finds no motion, only its count tells."""
    console, said = _console(rig, auto=False)
    console.key("l")
    wait_until(lambda: _playing(rig))
    for robot in rig.robots.values():
        robot.clock_delay = 0.01
    _finish(rig)
    wait_until(lambda: rig.fleet.event_report()["phase"] != "active")
    if who == "workstation":
        console.key("s")
    else:
        rig.robots[who].status["stops"] += 1
    _waits(console)
    commits = [r.methods().count("sync_commit") for r in rig.robots.values()]
    assert commits == [1, 1]  # the first dance only
    assert "WAITING" in said[-1]
    if who != "workstation":
        assert any("pressed at the robot" in line for line in said)


def test_a_stop_right_after_l_is_no_new_baseline(rig: Rig) -> None:
    console, said = _console(rig)
    console.key("l")
    rig.robots["222"].status["stops"] += 1
    _waits(console)
    assert "bad did not start" in said[-1]
    assert "sync_commit" not in rig.robots["224"].methods()


def test_l_needs_an_answer_of_both_robots(rig: Rig) -> None:
    console, said = _console(rig)
    rig.closers[1]()
    wait_until(lambda: rig.fleet.stop_counts() is None)
    console.key("p bad")
    assert "Nothing started" in said[-1] and console.starting is None
    console.key("l")
    assert "Nothing started" in said[-1] and not console.loop.going()  # type: ignore[union-attr]


def test_an_older_player_is_refused(rig: Rig) -> None:
    del rig.robots["222"].status["stops"]
    time.sleep(0.5)
    assert rig.fleet.stop_counts() is None


def test_an_unclean_ending_waits(rig: Rig) -> None:
    console, said = _console(rig, auto=False)
    console.key("l")
    wait_until(lambda: _playing(rig))
    rig.robots["224"].finish()
    rig.robots["222"].finish(confirmed=False)
    _waits(console)
    assert "did not end clean" in said[-1]


def test_a_refused_clock_check_is_tried_again(rig: Rig, monkeypatch: pytest.MonkeyPatch) -> None:
    console, said = _console(rig)
    real = rig.fleet.play_song
    refused: list[object] = []

    def play(*a: object) -> str:
        if len(refused) < 2:
            refused.append(a[0])
            return "Clock check failed: test. Nothing started."
        return real(*a)  # type: ignore[arg-type]

    monkeypatch.setattr(rig.fleet, "play_song", play)
    console.key("l")
    wait_until(lambda: len(rig.robots["224"].prepared) == 1)
    assert refused == ["bad", "bad"] and rig.robots["224"].prepared == [("bad", "line_bad")]
    console.close()


def test_an_applause_that_cannot_start_is_left_out(
    rig: Rig, monkeypatch: pytest.MonkeyPatch
) -> None:
    console, said = _console(rig)
    real = rig.fleet.play_song
    monkeypatch.setattr(
        rig.fleet, "play_song", lambda s, *a: "no; nothing started" if s == "clap" else real(s, *a)
    )
    console.key("l")
    wait_until(lambda: len(rig.robots["224"].prepared) == 2, timeout=10.0)
    assert [n for n, _ in rig.robots["224"].prepared] == ["bad", "catch"]
    console.close()


def test_the_wrong_line_file_starts_nothing(rig: Rig) -> None:
    rig.robots["224"].line_sha = "f" * 64
    console, said = _console(rig)
    console.key("l")
    _waits(console)
    assert any("line is not the approved line" in line for line in said)
    assert "sync_commit" not in rig.robots["224"].methods()


def test_a_single_start_says_no_line(rig: Rig) -> None:
    console, _ = _console(rig)
    console.key("p bad")
    wait_until(lambda: rig.robots["224"].prepared == [("bad", "")])
    console.close()


def test_the_robot_that_is_idle_a_moment_later_does_not_end_the_loop(rig: Rig) -> None:
    """As the real player: `last` is there a little before the state is idle again."""
    console, _ = _console(rig, auto=False)
    console.key("l")
    wait_until(lambda: _playing(rig))
    slow = rig.robots["222"]
    rig.robots["224"].finish()
    slow.finish()
    slow.status["state"] = "handback"
    threading.Timer(0.6, lambda: slow.status.update(state="idle")).start()
    wait_until(lambda: len(slow.prepared) == 2, timeout=5.0)
    console.close()


def test_a_wrong_loop_fails_before_anything_runs(rig: Rig) -> None:
    for songs, applause in ((["bad", "x"], None), (["clap"], None), (["bad"], "x")):
        with pytest.raises(ValueError):
            Console(rig.fleet, print, songs, applause)


@pytest.mark.parametrize("act", ["dance", "applause"])
def test_w_while_an_act_is_prepared_starts_it_not(rig: Rig, act: str) -> None:
    """Codex review: nothing moves yet, so w must not be followed by a motion."""
    console, said = _console(rig, auto=False)
    done = 0
    if act == "applause":
        console.key("l")
        wait_until(lambda: _playing(rig))
        done = 1
    for robot in rig.robots.values():
        robot.clock_delay = 0.01
    if act == "applause":
        _finish(rig)
        wait_until(lambda: rig.fleet.event_report()["song"] == "clap")
    else:
        console.key("l")
        wait_until(lambda: rig.fleet.event_report()["phase"] == "setup")
    console.key("w")
    _waits(console)
    time.sleep(0.5)
    assert [r.methods().count("sync_commit") for r in rig.robots.values()] == [done, done]
    assert "WAITING (w)" in said[-1]
    assert ("'catch'" if act == "applause" else "'bad'") in said[-1]


def test_the_counts_are_read_at_one_moment(rig: Rig) -> None:
    """Codex review: a robot's stop between two reads would have become the baseline."""
    console, _ = _console(rig)
    taken = []

    class Counting:
        def __init__(self, lock: threading.Lock) -> None:
            self.lock = lock

        def __enter__(self) -> None:
            self.lock.acquire()
            if threading.current_thread() is threading.main_thread():
                taken.append(1)

        def __exit__(self, *_: object) -> None:
            self.lock.release()

    rig.fleet._lock = Counting(rig.fleet._lock)  # type: ignore[assignment]
    assert rig.fleet.stop_counts() == (0, {"224": 0, "222": 0})
    assert len(taken) == 1
    console.close()


@pytest.mark.parametrize("who", ["workstation", "222"])
def test_a_dance_stopped_in_its_announcement_comes_again(rig: Rig, who: str) -> None:
    console, said = _console(rig, auto=False)
    for robot in rig.robots.values():  # committed, but no hold yet: 224 speaks
        robot.sync_keepalive = lambda _id, r=robot: {**r._status(), "renewed": True}  # type: ignore[method-assign, misc]
    console.key("l")
    wait_until(lambda: all(r._status()["state"] == "committed" for r in rig.robots.values()))
    if who == "workstation":
        console.key("s")
    else:
        rig.robots[who].status["stops"] += 1
        rig.robots[who].finish("stopped_by_request")
    _waits(console)
    assert "l goes on with 'bad'" in said[-1]


@pytest.mark.parametrize("step", ["sync_prepare", "sync_commit"])
def test_an_applause_that_one_robot_refuses_does_not_end_the_loop(rig: Rig, step: str) -> None:
    console, _ = _console(rig, auto=False)
    slow = rig.robots["224"]
    cancel = slow.sync_cancel

    def later(run_id: str) -> object:
        time.sleep(0.3)
        # As the real player: a late cancel touches only its own run.
        return cancel(run_id) if slow.status["run_id"] == run_id else {"ok": True, "text": ""}

    slow.sync_cancel = later  # type: ignore[method-assign]
    console.key("l")
    wait_until(lambda: _playing(rig))
    rig.robots["222"].fail.add(step)
    _finish(rig)
    wait_until(
        lambda: len(rig.robots["222"].methods()) > 0 and rig.fleet.event_report()["song"] == "clap"
    )
    wait_until(lambda: rig.robots["222"].methods().count(step) == 2)
    rig.robots["222"].fail.clear()
    wait_until(lambda: _playing(rig), timeout=8.0)
    assert rig.fleet.event_report()["song"] == "catch"
    console.close()


def test_a_dance_whose_results_are_lost_does_not_come_again(rig: Rig) -> None:
    console, said = _console(rig, auto=False)
    console.key("l")
    wait_until(lambda: _playing(rig))
    time.sleep(0.3)
    for close in rig.closers:
        close()
    wait_until(lambda: not console.loop.going(), timeout=8.0)  # type: ignore[union-attr]
    assert "l goes on with 'catch'" in said[-1]


@pytest.mark.parametrize("who", ["224", "222"])
def test_a_robot_stop_while_p_is_set_up_cancels_it(rig: Rig, who: str) -> None:
    """The robot has no motion to stop yet; only its count tells."""
    console, said = _console(rig)
    for robot in rig.robots.values():
        robot.clock_delay = 0.01
    console.key("p bad")
    time.sleep(0.2)
    rig.robots[who].status["stops"] += 1
    wait_until(lambda: any("pressed at the robot" in x for x in said))
    assert all("sync_commit" not in r.methods() for r in rig.robots.values())
