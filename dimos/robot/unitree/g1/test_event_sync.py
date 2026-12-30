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

"""The event coordinator (event sync design 4.2-4.6a) against two fake robots behind the real
event endpoint over HTTP on 127.0.0.1."""

from __future__ import annotations

from collections.abc import Callable, Iterator
import json
from pathlib import Path
import threading
import time
from typing import Any

import pytest

from dimos.robot.unitree.g1.demo_event_sync import Console, _robots
from dimos.robot.unitree.g1.event_sync import EventFleet
from dimos.robot.unitree.g1.sonic_event_endpoint import serve_event
from dimos.robot.unitree.g1.sonic_test_support import wait_until
from dimos.robot.unitree.g1.test_sonic_motion_player import _free_port

A224, A222, MUSIC = "a" * 64, "b" * 64, "c" * 64
COND = {"frames": 1500, "duration_s": 29.98, "speed": 1.0, "hold_s": 2.0, "ramp_s": 0.3,
        "return_s": 2.0, "settle_s": 1.0, "look": 60, "enter_blend": True, "revision": "r"}  # fmt: skip


class FakeRobot:
    """The Executor calls the endpoint makes, with a status that moves like the real one:
    prepared -> committed -> (first keepalive after the commit) hold -> (release) play -> ended
    by finish()."""

    def __init__(self, name: str, motion_sha: str, music_sha: str | None) -> None:
        self.name = name
        self.motion_sha, self.music_sha = motion_sha, music_sha
        self.lock = threading.Lock()
        self.calls: list[str] = []
        self.clock_offset = 0.0
        self.clock_delay = 0.0  # seconds before each clock answer (a slow Wi-Fi)
        self.fail: set[str] = set()  # methods that answer ok: False
        self.new = True  # False: an older player that needs no release
        self.play_check = True  # False: the player of eed33a108d (release, no play check)
        self.prepared_music: bool | None = None
        self.start_wall: float | None = None
        self.show = "SHOW_RUNNING"
        self.status: dict[str, Any] = {
            "state": "idle", "run_id": None, "leaving": "", "detached": False, "last": None,
            "lag_s": 0.0, "lag_max_s": 0.0, "start_error_s": None, "engaged": True,
            "approved": True, "feedback_fresh": True, "planner_active": True,
            "heartbeat_fresh": None, "stops": 0,
        }  # fmt: skip
        self.line_sha: str | None = None  # of the line file it has
        self.prepared: list[tuple[str, str]] = []  # (motion, line) of every prepare
        self.auto = False  # every run ends clean by itself, shortly after its start

    def _note(self, method: str) -> None:
        with self.lock:
            self.calls.append(method)

    def clock_probe(self) -> dict[str, float]:
        time.sleep(self.clock_delay)
        return {"wall_s": time.time() + self.clock_offset, "mono_s": time.monotonic()}

    def _status(self) -> dict[str, Any]:
        with self.lock:
            return dict(self.status)

    def _show_status(self) -> dict[str, str]:
        return {"state": self.show, "why": ""}

    def sync_prepare(
        self, run_id: str, name: str, music: bool, start_wall_s: float, line: str = ""
    ) -> Any:
        self._note("sync_prepare")
        self.prepared.append((name, line))
        if "sync_prepare" in self.fail:
            return {"ok": False, "text": "busy"}
        with self.lock:
            self.prepared_music, self.start_wall = music, start_wall_s
            self.status.update(state="prepared", run_id=run_id, hold_ready=False, released=False)
        # As the player: the hash of the music file it has, played or not.
        cond = {**COND, "motion_sha256": self.motion_sha, "music_sha256": self.music_sha,
                "line_sha256": self.line_sha if line else None,
                "hand_pose": "fist" if self.name == "222" else "open"}  # fmt: skip
        return {"stops": self.status["stops"], "ok": True, "text": "prepared", "conditions": cond, "needs_release": self.new,
                "play_check": self.new and self.play_check}  # fmt: skip

    def sync_commit(self, run_id: str) -> Any:
        self._note("sync_commit")
        with self.lock:
            ok = self.status["run_id"] == run_id and "sync_commit" not in self.fail
            if ok:
                self.status["state"] = "committed"
        return {"ok": ok, "text": "committed" if ok else "not prepared"}

    def sync_keepalive(self, run_id: str) -> Any:
        self._note("sync_keepalive")
        with self.lock:
            if self.status["run_id"] == run_id and self.status["state"] == "committed":
                self.status.update(state="hold", hold_ready=True)
            return {**self.status, "renewed": True}

    def sync_release(self, run_id: str) -> Any:
        self._note("sync_release")
        with self.lock:
            if self.status["run_id"] == run_id and self.status["state"] == "hold":
                self.status.update(
                    state="play", hold_ready=False, released=True,
                    start_error_s=0.004 if self.name == "224" else 0.001,
                )  # fmt: skip
                if self.auto:
                    threading.Timer(0.15, self._end, ("completed",)).start()
            return {**self.status, "renewed": True}

    def _end(self, reason: str, confirmed: bool = True) -> None:
        with self.lock:
            if self.status["run_id"] is not None:
                self.status["last"] = {"run_id": self.status["run_id"], "end_reason": reason,
                                       "confirmed": confirmed,
                                       "start_error_s": self.status["start_error_s"]}  # fmt: skip
            self.status.update(state="idle", run_id=None, leaving="")

    def sync_cancel(self, run_id: str) -> Any:
        self._note("sync_cancel")
        self._end("sync_cancelled", confirmed=False)
        return {"ok": True, "text": "cancelled"}

    def stop_run(self, run_id: str) -> Any:
        self._note("stop_run")
        self._end("stopped_by_request")
        return {"ok": True, "text": "stopping"}

    def finish(self, reason: str = "completed", confirmed: bool = True) -> None:
        self._end(reason, confirmed)

    def leave(self, why: str) -> None:
        with self.lock:
            self.status["leaving"] = why

    def methods(self) -> list[str]:
        with self.lock:
            return list(self.calls)


@pytest.fixture
def pairs_file(tmp_path: Path) -> Path:
    path = tmp_path / "pairs.json"
    path.write_text(json.dumps({"bad": {
        "224": {"motion": "bad_hit", "motion_sha256": A224, "music_sha256": MUSIC},
        "222": {"motion": "bad_hit_222", "motion_sha256": A222, "music_sha256": None},
    }}))  # fmt: skip
    return path


class Rig:
    def __init__(self, pairs: Path, correct_clock: bool = False, **kw: Any) -> None:
        self.robots = {"224": FakeRobot("224", A224, MUSIC), "222": FakeRobot("222", A222, None)}
        self.closers = []
        urls = {}
        for name, robot in self.robots.items():
            port = _free_port()
            self.closers.append(serve_event(robot, "127.0.0.1", port, "127.0.0.1", None))  # type: ignore[arg-type]
            urls[name] = f"http://127.0.0.1:{port}"
        self.fleet = EventFleet(
            urls=urls, pairs_file=pairs, correct_clock=correct_clock, show_robot=None,
            lead_s=1.0, result_wait_s=0.3, lost_give_up_s=0.6, **kw,
        )  # fmt: skip
        self.fleet.start()

    def close(self) -> None:
        self.fleet.stop()
        for close in self.closers:
            close()


@pytest.fixture
def rig(pairs_file: Path) -> Iterator[Rig]:
    r = Rig(pairs_file)
    yield r
    r.close()


def _playing(rig: Rig) -> bool:
    return all(r._status()["state"] == "play" for r in rig.robots.values())


def test_both_start_and_the_report_has_the_skew(rig: Rig) -> None:
    reply = rig.fleet.play_song("bad")
    assert "starts in" in reply, reply
    assert rig.robots["224"].prepared_music is True
    assert rig.robots["222"].prepared_music is False
    wait_until(lambda: _playing(rig))
    for robot in rig.robots.values():
        robot.finish()
    wait_until(lambda: rig.fleet.event_report()["phase"] == "done")
    report = rig.fleet.event_report()
    assert report["results"] == {"224": "confirmed", "222": "confirmed"}
    assert report["skew_s"] == pytest.approx(0.003)
    assert report["skew"] == "target"


def test_a_stop_on_one_robot_stops_the_other(rig: Rig) -> None:
    rig.fleet.play_song("bad")
    wait_until(lambda: _playing(rig))
    rig.robots["222"].leave("stopped_local")
    wait_until(lambda: "stop_run" in rig.robots["224"].methods())
    rig.robots["222"].finish("stopped_local")
    wait_until(lambda: rig.fleet.event_report()["phase"] == "done")
    assert rig.fleet.event_report()["results"] == {"224": "confirmed", "222": "confirmed"}
    assert "222" in rig.fleet.event_report()["why"]


def test_a_lost_robot_stops_the_other_and_is_unknown(rig: Rig) -> None:
    rig.fleet.play_song("bad")
    wait_until(lambda: _playing(rig))
    rig.closers[1]()  # 222's endpoint is gone (Wi-Fi cut / executor dead)
    t0 = time.monotonic()
    wait_until(lambda: "stop_run" in rig.robots["224"].methods())
    assert time.monotonic() - t0 < 2.0
    wait_until(lambda: rig.fleet.event_report()["phase"] == "done", timeout=5.0)
    report = rig.fleet.event_report()
    assert report["results"]["222"] == "unknown"
    assert report["results"]["224"] == "confirmed"


def test_an_unconfirmed_ending_is_failed_not_success(rig: Rig) -> None:
    rig.fleet.play_song("bad")
    wait_until(lambda: _playing(rig))
    rig.robots["224"].finish("completed", confirmed=False)  # planner return not confirmed
    rig.robots["222"].finish()
    wait_until(lambda: rig.fleet.event_report()["phase"] == "done")
    assert rig.fleet.event_report()["results"]["224"] == "failed"


def test_stop_all(rig: Rig) -> None:
    rig.fleet.play_song("bad")
    wait_until(lambda: _playing(rig))
    rig.fleet.stop_motion_all()
    for robot in rig.robots.values():
        assert "stop_run" in robot.methods()


def test_an_unapproved_motion_cancels_both(rig: Rig) -> None:
    rig.robots["222"].motion_sha = "d" * 64
    reply = rig.fleet.play_song("bad")
    assert "222" in reply and "approved" in reply and "Nothing started" in reply
    wait_until(lambda: all("sync_cancel" in r.methods() for r in rig.robots.values()))
    for robot in rig.robots.values():
        assert "sync_commit" not in robot.methods()


def test_a_failed_prepare_cancels_both(rig: Rig) -> None:
    rig.robots["224"].fail.add("sync_prepare")
    reply = rig.fleet.play_song("bad")
    assert "Nothing started" in reply
    wait_until(lambda: "sync_cancel" in rig.robots["222"].methods())
    assert "sync_commit" not in rig.robots["222"].methods()


def test_a_failed_commit_cancels_both(rig: Rig) -> None:
    rig.robots["222"].fail.add("sync_commit")
    reply = rig.fleet.play_song("bad")
    assert "Commit failed" in reply
    wait_until(lambda: "sync_cancel" in rig.robots["224"].methods())
    time.sleep(0.5)
    assert rig.robots["224"]._status()["state"] != "play"


def test_not_ready_starts_nothing(rig: Rig) -> None:
    rig.robots["222"].status["engaged"] = False
    reply = rig.fleet.play_song("bad")
    assert "222" in reply and "not engaged" in reply
    assert "sync_prepare" not in rig.robots["224"].methods()


def test_an_unknown_song_starts_nothing(rig: Rig) -> None:
    reply = rig.fleet.play_song("catch catch")
    assert "not in the approved table" in reply
    assert "sync_prepare" not in rig.robots["224"].methods()


def test_synced_clocks_assumed_refuses_an_offset(rig: Rig) -> None:
    rig.robots["224"].clock_offset = 0.2
    reply = rig.fleet.play_song("bad")
    assert "clock" in reply and "Nothing started" in reply
    assert "sync_prepare" not in rig.robots["224"].methods()


def test_corrected_clocks_send_each_robot_its_own_start(pairs_file: Path) -> None:
    rig = Rig(pairs_file, correct_clock=True)
    try:
        rig.robots["224"].clock_offset = 0.2
        reply = rig.fleet.play_song("bad")
        assert "starts in" in reply, reply
        diff = rig.robots["224"].start_wall - rig.robots["222"].start_wall  # type: ignore[operator]
        assert diff == pytest.approx(0.2, abs=0.005)
    finally:
        rig.close()


def test_the_show_robot_must_be_waiting(pairs_file: Path) -> None:
    rig = Rig(pairs_file)
    rig.fleet.show_robot = "224"
    try:
        reply = rig.fleet.play_song("bad")
        assert "224" in reply and "show loop is not waiting" in reply
        assert "sync_prepare" not in rig.robots["224"].methods()
        rig.robots["224"].show = "SHOW_WAITING"  # 222 has no show and is not asked for one
        assert "starts in" in rig.fleet.play_song("bad")
    finally:
        rig.close()


def test_a_bad_pairs_file_fails_at_once(tmp_path: Path) -> None:
    bad = tmp_path / "pairs.json"
    bad.write_text("{}")
    with pytest.raises(ValueError):
        EventFleet(urls={"224": "http://127.0.0.1:1", "222": "http://127.0.0.1:2"}, pairs_file=bad)


def test_stop_all_during_the_clock_check_cancels_at_once(rig: Rig) -> None:
    """Review R17: a stop while the clocks are measured ends the setup within one probe."""
    for robot in rig.robots.values():
        robot.clock_delay = 0.05
    replies: list[str] = []
    t = threading.Thread(target=lambda: replies.append(rig.fleet.play_song("bad")))
    t.start()
    time.sleep(0.3)  # in the clock check (30 x 2 probes x 50 ms)
    t0 = time.monotonic()
    rig.fleet.stop_motion_all()
    t.join(5.0)
    assert not t.is_alive() and time.monotonic() - t0 < 1.0
    assert replies and "Stopped during the setup" in replies[0]
    assert all("sync_prepare" not in r.methods() for r in rig.robots.values())


def test_the_clock_check_has_a_time_budget(rig: Rig, monkeypatch: pytest.MonkeyPatch) -> None:
    """Review R17/R20: slow answers end the check at its budget, with too few samples."""
    monkeypatch.setattr("dimos.robot.unitree.g1.event_sync.CLOCK_BUDGET_S", 0.5)
    rig.robots["222"].clock_delay = 0.2
    t0 = time.monotonic()
    reply = rig.fleet.play_song("bad")
    assert time.monotonic() - t0 < 2.0
    assert "too few valid clock samples" in reply and "Nothing started" in reply


@pytest.mark.parametrize(
    ("urls", "kw", "error"),
    [
        ({"224": "http://a:1", "222": "http://a:1"}, {}, "share an endpoint"),
        ({"224": "http://a:1", "223": "http://b:1"}, {}, "do not match"),
        ({"224": "http://a:1", "222": "http://b:1"}, {"show_robot": "22"}, "show robot"),
        ({"224": "http://a:1", "222": "http://b:1"}, {"music_robot": "222x"}, "music robot"),
    ],
)
def test_a_wrong_setup_fails_before_anything_runs(
    pairs_file: Path, urls: dict[str, str], kw: dict[str, Any], error: str
) -> None:
    """Review R21: robots, endpoints, show and music robot are checked at construction."""
    with pytest.raises(ValueError, match=error):
        EventFleet(urls=urls, pairs_file=pairs_file, **kw)


def test_the_console_takes_s_and_q_while_a_start_is_set_up(rig: Rig) -> None:
    """Review R17: the console is not blocked by a start; q stops it and ends."""
    for robot in rig.robots.values():
        robot.clock_delay = 0.05
    said: list[str] = []
    console = Console(rig.fleet, said.append)
    wait_until(lambda: rig.fleet.stop_counts() is not None)
    assert console.key("p bad")
    time.sleep(0.2)
    assert console.key("p bad")  # a second start is refused while the first is set up
    assert "being set up" in said[-1]
    t0 = time.monotonic()
    assert console.key("s")
    wait_until(lambda: any("Stopped during the setup" in x for x in said))
    assert time.monotonic() - t0 < 1.0
    assert not console.key("q")
    console.starting.join(1.0)  # type: ignore[union-attr]
    assert not console.starting.is_alive()  # type: ignore[union-attr]


@pytest.mark.parametrize("where", ["play_song", "_play_all"])
@pytest.mark.parametrize("key", ["s", "q"])
def test_a_stop_before_the_run_is_registered_still_cancels_it(
    rig: Rig, monkeypatch: pytest.MonkeyPatch, key: str, where: str
) -> None:
    """Review R23: the start thread is held before it reads the stop count (play_song) or
    before _play_all registers the run; s or q then finds no run, but the start must not go
    on afterwards."""
    held = threading.Event()
    original: Callable[..., str] = getattr(rig.fleet, where)

    def late(*a: Any) -> str:
        held.set()
        time.sleep(0.3)
        return original(*a)

    monkeypatch.setattr(rig.fleet, where, late)
    said: list[str] = []
    console = Console(rig.fleet, said.append)
    wait_until(lambda: rig.fleet.stop_counts() is not None)
    assert console.key("p bad")
    assert held.wait(1.0)
    if key == "s":
        assert console.key("s")
    else:
        assert not console.key("q")
        console.close()
    console.starting.join(2.0)  # type: ignore[union-attr]
    assert not console.starting.is_alive()  # type: ignore[union-attr]
    assert any("Stopped during the setup" in x for x in said), said
    for robot in rig.robots.values():
        assert "sync_prepare" not in robot.methods()
    if key == "s":  # the next start is not hit by the old stop
        monkeypatch.setattr(rig.fleet, where, original)
        assert "starts in" in rig.fleet.play_song("bad")
        wait_until(lambda: _playing(rig))
        for robot in rig.robots.values():
            robot.finish()


def _wave_rig(tmp_path: Path) -> Rig:
    path = tmp_path / "pairs.json"
    path.write_text(json.dumps({"wave": {
        "224": {"motion": "wave_x3", "motion_sha256": A224, "music_sha256": None},
        "222": {"motion": "wave_x3_dex3", "motion_sha256": A222, "music_sha256": None}}}))  # fmt: skip
    return Rig(path)


def test_a_song_without_music_plays_no_music_anywhere(tmp_path: Path) -> None:
    rig = _wave_rig(tmp_path)
    rig.robots["224"].music_sha = None  # no music file in the kit
    try:
        reply = rig.fleet.play_song("wave")
        assert "starts in" in reply and "no music" in reply, reply
        assert rig.robots["224"].prepared_music is False
        assert rig.robots["222"].prepared_music is False
        assert rig.fleet.fleet_state()["run"]["music"] is False
        wait_until(lambda: _playing(rig))
        for robot in rig.robots.values():
            robot.finish()
    finally:
        rig.close()


def test_a_song_without_music_is_refused_when_a_kit_has_its_music(tmp_path: Path) -> None:
    rig = _wave_rig(tmp_path)  # 224 reports a music file for the motion
    try:
        reply = rig.fleet.play_song("wave")
        assert "224: its kit has a music file" in reply and "Nothing started" in reply, reply
        for robot in rig.robots.values():
            assert "sync_commit" not in robot.methods()
    finally:
        rig.close()


@pytest.mark.parametrize("args", [("bad", "222", True), ("bad", "224", False)])
def test_the_inherited_start_cannot_change_the_approved_music(rig: Rig, args: Any) -> None:
    assert "set by the approved table" in rig.fleet.play_motion_all(*args)
    for robot in rig.robots.values():
        assert "sync_prepare" not in robot.methods()


def test_music_for_another_robot_than_the_music_robot_is_refused(pairs_file: Path) -> None:
    urls = {"224": "http://a:1", "222": "http://b:1"}
    with pytest.raises(ValueError, match="only 222 plays music"):
        EventFleet(urls=urls, pairs_file=pairs_file, music_robot="222")


def test_the_console_rejects_a_robot_given_twice() -> None:
    with pytest.raises(SystemExit, match="twice"):
        _robots(["224=http://a:1", "224=http://b:1"])


def test_a_player_without_the_release_is_refused_before_the_commit(rig: Rig) -> None:
    rig.robots["222"].new = False
    reply = rig.fleet.play_song("bad")
    assert "222: runs an older player without the release or the play check" in reply, reply
    for robot in rig.robots.values():
        assert not {"sync_commit", "sync_keepalive"} & set(robot.methods())


@pytest.mark.parametrize("correct", [False, True])
def test_the_release_limit_follows_the_robots_clocks(pairs_file: Path, correct: bool) -> None:
    """Both robots 0.5 s ahead of the workstation: uncorrected they start 0.5 s early, so the
    coordinator judges the release that much earlier; corrected they start at T."""
    rig = Rig(pairs_file, correct_clock=correct)
    try:
        for robot in rig.robots.values():
            robot.clock_offset = 0.5
        assert "starts in" in rig.fleet.play_song("bad")
        run = rig.fleet._run
        assert run is not None and run.start_mono is not None
        robots = [r.start_wall - 0.5 - time.time() + time.monotonic() for r in rig.robots.values()]  # type: ignore[operator]
        assert min(robots) - 0.05 <= run.start_mono <= min(robots)
    finally:
        rig.close()


def test_a_player_without_the_play_check_is_refused_before_the_commit(rig: Rig) -> None:
    """The reply of eed33a108d: the release, hand_pose and speed, but no play check."""
    rig.robots["222"].play_check = False
    reply = rig.fleet.play_song("bad")
    assert "222: runs an older player without the release or the play check" in reply, reply
    for robot in rig.robots.values():
        assert not {"sync_commit", "sync_keepalive"} & set(robot.methods())
