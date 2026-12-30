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

import argparse
from collections.abc import Callable
import contextlib
import math
import os
import pty
import sys
import threading
import time
from typing import Any

import pytest

from dimos.robot.unitree.g1 import sonic_show
from dimos.robot.unitree.g1.sonic_dance_keys import run
from dimos.robot.unitree.g1.sonic_show import (
    CLEAN,
    STARTED,
    Program,
    Show,
    ShowConsole,
    _walk_max,
    parse_act,
    speaker,
)
from dimos.robot.unitree.g1.sonic_show_link import Link, ShowClient, ShowServer
from dimos.robot.unitree.g1.test_sonic_motion_player import _free_port

ACTS = [("bad_hit", "12_bad"), ("catch_long", "13_catch")]


class _Stream:
    def __init__(self) -> None:
        self.up = threading.Event()
        self.ended = threading.Event()
        self.result: str | None = None
        self.up.set()


class _Robot:
    """A fake blueprint: records lines and dances; a dance ends `dance_s` after its start
    (None: it never ends)."""

    def __init__(self, dance_s: float | None = 0.05, result: str | None = None) -> None:
        self.events: list[str] = []
        self.said: list[str] = []
        self.stream = _Stream()
        self.dance_s = dance_s
        self.result = result
        self.reply = STARTED

    def speak(self, line: str) -> str | None:
        self.events.append(f"line {line}")
        return None

    def start(self, motion: str, music: bool = True) -> str:
        self.events.append(f"dance {motion}" if music else f"motion {motion}")
        if self.reply.startswith(STARTED) and self.dance_s is not None:
            threading.Timer(self.dance_s, self._end, [motion]).start()
        return self.reply

    def _end(self, motion: str) -> None:
        self.stream.result = self.result or f"{motion} finished; {CLEAN} (max tick gap 20 ms)"
        self.stream.ended.set()

    def show(self, **kwargs: Any) -> Show:
        show = Show(ACTS, self.start, self.speak, self.stream, self.said.append, **kwargs)
        threading.Thread(target=show.run, daemon=True).start()
        return show


def _until(done: Callable[[], bool], timeout: float = 5.0) -> None:
    end = time.monotonic() + timeout
    while not done():
        assert time.monotonic() < end, "timed out"
        time.sleep(0.01)


def test_nothing_starts_before_s_then_each_act_is_its_line_and_its_dance_in_order() -> None:
    robot = _Robot()
    show = robot.show()
    time.sleep(0.4)
    assert robot.events == []
    show.resume()
    _until(lambda: len(robot.events) >= 6)
    show.quit.set()
    assert robot.events[:6] == [
        "line 12_bad",
        "dance bad_hit",
        "line 13_catch",
        "dance catch_long",
        "line 12_bad",
        "dance bad_hit",
    ]


def test_w_lets_the_running_dance_end_then_s_goes_on_with_the_next_act() -> None:
    robot = _Robot(dance_s=0.3)
    show = robot.show()
    show.resume()
    _until(lambda: "dance bad_hit" in robot.events)
    show.hold("w")
    time.sleep(0.8)  # the dance ended at 0.3 s: nothing new started
    assert robot.events == ["line 12_bad", "dance bad_hit"]
    assert any("dance bad_hit ended" in line for line in robot.said)
    show.resume()
    _until(lambda: "dance catch_long" in robot.events)
    show.quit.set()
    assert robot.events[2:4] == ["line 13_catch", "dance catch_long"]


def test_w_during_the_line_starts_no_dance_and_the_same_act_plays_after_s() -> None:
    robot = _Robot()
    show = robot.show()
    spoke = robot.speak

    def speak_then_wait(line: str) -> str | None:
        spoke(line)
        show.hold("w")
        return None

    show.speak = speak_then_wait
    show.resume()
    _until(lambda: not show.go.is_set() and robot.events == ["line 12_bad"])
    time.sleep(0.4)
    assert robot.events == ["line 12_bad"]
    show.speak = spoke
    show.resume()
    _until(lambda: len(robot.events) >= 3)
    show.quit.set()
    assert robot.events[1:3] == ["line 12_bad", "dance bad_hit"]


@pytest.mark.parametrize(
    ("reply", "result", "why"),
    [
        ("SONIC control is not engaged; nothing started.", "", "bad_hit not started"),
        ("", "", "bad_hit not started"),
        (STARTED, f"bad_hit failed: x; {CLEAN}", "did not end clean"),
        (STARTED, f"bad_hit stopped at 9.00 s; {CLEAN}", "did not end clean"),
        (STARTED, f"catch_long finished; {CLEAN}", "did not end clean"),  # a late notice
        (
            STARTED,
            "bad_hit failed: x; planner return requested, not confirmed",
            "did not end clean",
        ),
    ],
)
def test_a_dance_that_does_not_start_or_end_clean_makes_the_loop_wait(
    reply: str, result: str, why: str
) -> None:
    robot = _Robot(result=result)
    robot.reply = reply
    show = robot.show()
    show.resume()
    _until(lambda: any(why in line for line in robot.said))
    time.sleep(0.4)
    show.quit.set()
    assert not show.go.is_set()
    assert robot.events == ["line 12_bad", "dance bad_hit"]


def test_a_lost_stream_or_a_missing_stop_notice_makes_the_loop_wait() -> None:
    robot = _Robot(dance_s=None)
    show = robot.show(timeout_s=0.2)
    show.resume()
    _until(lambda: any("no stop notice" in line for line in robot.said))
    robot.stream.up.clear()
    robot.stream.ended.set()  # as GestureStream on a loss: ended, no result
    show.quit.set()
    assert not show.go.is_set()
    assert robot.events == ["line 12_bad", "dance bad_hit"]


def test_no_act_starts_when_less_than_one_act_of_show_time_is_left() -> None:
    robot = _Robot(dance_s=0.3)
    show = robot.show(duration_s=1.0, act_s=0.5)
    show.resume()
    _until(lambda: any("show time" in line for line in robot.said))
    show.quit.set()
    # Acts start at about 0 s and 0.3 s; at 0.6 s only 0.4 s is left.
    assert robot.events == ["line 12_bad", "dance bad_hit", "line 13_catch", "dance catch_long"]
    assert not show.go.is_set()


def test_keys_s_and_w_drive_the_loop_and_p_i_make_it_wait_and_send_their_tool() -> None:
    posted: list[str] = []

    class _Reply:
        def raise_for_status(self) -> None:
            pass

        def json(self) -> dict[str, object]:
            return {"result": {"content": [{"type": "text", "text": "ok"}]}}

    class _Session:
        def post(self, url: str, json: dict[str, dict[str, str]], timeout: float) -> _Reply:
            posted.append(json["params"]["name"])
            return _Reply()

    show = Show(ACTS, lambda m, music: STARTED, lambda line: None, _Stream(), lambda line: None)
    console = ShowConsole("http://unused/mcp", show, session=_Session(), out=lambda line: None)
    assert console.press("s") is None and show.go.is_set()
    assert console.press("w") is None and not show.go.is_set()
    for key, tool in (("p", "pause_motion"), ("i", "stop_motion")):
        show.go.set()
        thread = console.press(key)
        assert thread is not None
        thread.join(5)
        assert not show.go.is_set() and posted[-1] == tool


def test_line_with_dance_starts_the_line_after_the_dance_is_accepted() -> None:
    robot = _Robot(dance_s=0.3)
    show = robot.show(line_with_dance=True, gap_s=0.2)
    show.resume()
    _until(lambda: len(robot.events) >= 4)
    show.quit.set()
    assert robot.events[:4] == ["dance bad_hit", "line 12_bad", "dance catch_long", "line 13_catch"]


def test_the_after_motion_follows_each_clean_dance_but_not_one_the_operator_made_the_last() -> None:
    robot = _Robot(dance_s=0.3)
    show = robot.show(after="ovation")
    show.resume()
    _until(lambda: len(robot.events) == 5)  # the second dance has started
    show.hold("w")  # it ends, and no answer to the applause follows
    time.sleep(0.8)
    show.quit.set()
    assert robot.events == [
        "line 12_bad",
        "dance bad_hit",
        "motion ovation",
        "line 13_catch",
        "dance catch_long",
    ]


def test_e_lets_the_dance_end_then_plays_the_closing_with_its_line_and_the_show_is_over() -> None:
    robot = _Robot(dance_s=0.3)
    show = robot.show(after="ovation", closing=("talk", "14_closing"), closing_delay_s=0.05)
    show.resume()
    _until(lambda: "dance bad_hit" in robot.events)
    show.finish()
    _until(lambda: any("SHOW IS OVER" in line for line in robot.said))
    assert robot.events == ["line 12_bad", "dance bad_hit", "motion talk", "line 14_closing"]
    assert not show.go.is_set() and not show.end.is_set()
    show.finish()  # while it waits: the closing plays at once
    _until(lambda: robot.events.count("motion talk") == 2)
    show.quit.set()


def test_w_then_s_during_a_dance_goes_on_with_the_next_act_without_the_after_motion() -> None:
    robot = _Robot(dance_s=0.3)
    show = robot.show(after="ovation")
    show.resume()
    _until(lambda: "dance bad_hit" in robot.events)
    show.hold("w")
    show.resume()
    _until(lambda: "dance catch_long" in robot.events)
    show.quit.set()
    assert robot.events[:4] == ["line 12_bad", "dance bad_hit", "line 13_catch", "dance catch_long"]


def test_a_stop_key_after_e_cancels_the_closing() -> None:
    robot = _Robot(dance_s=0.3)
    show = robot.show(closing=("talk", "14_closing"))
    show.resume()
    _until(lambda: "dance bad_hit" in robot.events)
    show.finish()
    show.hold("i")
    time.sleep(0.8)
    show.quit.set()
    assert robot.events == ["line 12_bad", "dance bad_hit"]
    assert any("the ending (e) is cancelled" in line for line in robot.said)
    assert not any("SHOW IS OVER" in line for line in robot.said)


def test_s_and_a_second_e_do_nothing_while_the_show_ends() -> None:
    robot = _Robot(dance_s=0.3)
    show = robot.show(closing=("talk", "14_closing"), closing_delay_s=0.0)
    show.resume()
    _until(lambda: "dance bad_hit" in robot.events)
    show.finish()
    show.resume()  # before the closing: the dance must not lead to a next act
    _until(lambda: "motion talk" in robot.events)
    show.resume()  # during the closing
    show.finish()
    _until(lambda: any("SHOW IS OVER" in line for line in robot.said))
    time.sleep(0.6)
    show.quit.set()
    assert robot.events == ["line 12_bad", "dance bad_hit", "motion talk", "line 14_closing"]
    assert not show.go.is_set() and not show.end.is_set()


def test_a_closing_that_ends_before_its_line_starts_has_no_line_and_is_not_the_end() -> None:
    robot = _Robot(dance_s=0.05, result=f"talk stopped at 0.10 s; {CLEAN}")
    show = robot.show(closing=("talk", "14_closing"), closing_delay_s=0.4)
    show.finish()
    _until(lambda: any("did not end clean" in line for line in robot.said))
    time.sleep(0.6)
    show.quit.set()
    assert robot.events == ["motion talk"]
    assert not any("SHOW IS OVER" in line for line in robot.said)


def test_a_wait_key_is_handled_after_a_start_in_flight_has_its_answer() -> None:
    order: list[str] = []
    shows: list[Show] = []

    def key() -> None:
        shows[0].hold("i")
        order.append("key")

    def start(motion: str, music: bool) -> str:
        threading.Thread(target=key).start()  # the operator presses i with play_motion on its way
        time.sleep(0.2)
        order.append("answer")
        return STARTED

    stream = _Stream()
    show = Show(ACTS, start, lambda line: None, stream, lambda text: None)
    shows.append(show)
    loop = threading.Thread(target=show.run, daemon=True)
    loop.start()
    show.resume()
    _until(lambda: len(order) == 2)
    show.quit.set()
    stream.ended.set()
    loop.join(5)
    assert order == ["answer", "key"]  # so the key's stop_motion finds the motion


def _walk_console(
    reply: str = "Walking {} at 0.4 m/s for up to 0.8 s; repeat to keep moving.", **kwargs: Any
) -> tuple[ShowConsole, Show, list[dict[str, Any]], list[str]]:
    """A console on a fake MCP session: (console, show, the walk calls posted, the lines said)."""
    posted: list[dict[str, Any]] = []
    said: list[str] = []

    class _Reply:
        def __init__(self, text: str) -> None:
            self.text = text

        def raise_for_status(self) -> None:
            pass

        def json(self) -> dict[str, object]:
            return {"result": {"content": [{"type": "text", "text": self.text}]}}

    class _Session:
        def post(self, url: str, json: dict[str, dict[str, Any]], timeout: float) -> _Reply:
            posted.append(json["params"])
            direction = json["params"]["arguments"].get("direction")
            stop = direction == "stop"
            return _Reply("Walk stopped; the robot stands." if stop else reply.format(direction))

    show = Show(ACTS, lambda m, music: STARTED, lambda line: None, _Stream(), lambda line: None)
    console = ShowConsole("http://unused/mcp", show, session=_Session(), out=said.append, **kwargs)
    return console, show, posted, said


def _directions(posted: list[dict[str, Any]]) -> list[str]:
    return [call["arguments"]["direction"] for call in posted if call["name"] == "walk"]


def test_a_walk_key_is_a_switch_the_console_repeats_the_call_until_the_key_is_pressed_again() -> (
    None
):
    console, show, posted, said = _walk_console()
    show.go.set()
    assert console.press("8") is None and not posted  # the loop runs: no walking
    assert "press w first" in said[-1]
    show.go.clear()
    time.sleep(1.1)  # a new press, not the same key still held
    before = time.monotonic()
    assert console.press("8") is not None
    _until(lambda: len(posted) >= 3)  # one press: the console keeps the walk going
    assert set(_directions(posted)) == {"forward"} and posted[0]["name"] == "walk"
    stamps = [call["arguments"]["sent_at"] for call in posted]
    assert before <= stamps[0] and stamps == sorted(stamps)  # this host's monotonic clock
    pressed = {call["arguments"]["since"] for call in posted}
    assert len(pressed) == 1 and before <= pressed.pop() <= stamps[0]  # one press, named in each
    assert stamps[1] - stamps[0] >= 0.15  # about WALK_REPEAT_S apart, not a busy loop
    time.sleep(1.1)  # longer than a held key's repeat gap: a second press
    thread = console.press("8")
    assert thread is not None
    thread.join(5)
    assert _directions(posted)[-1] == "stop" and not console.walking
    count = len(posted)
    time.sleep(0.5)
    assert len(posted) == count  # nothing more is sent after the stop
    assert len([line for line in said if "Walking" in line]) == 1  # the repeats print once


def test_a_held_walk_key_or_fast_presses_end_with_the_robot_standing() -> None:
    console, show, posted, _ = _walk_console()
    for _ in range(12):  # a held key repeats about every 0.03 s
        console.press("8")
        time.sleep(0.03)
    assert not console.walking  # the first repeat stopped it and no later one started it
    _until(lambda: _directions(posted)[-1] == "stop")
    assert _directions(posted).count("stop") == 1  # one stop call, not one per repeat
    time.sleep(1.1)
    console.press("8")  # a new press after the quiet time walks again
    _until(lambda: _directions(posted)[-1] == "forward")
    console.press("4")  # another key too soon after it: the doubt stops the walk
    _until(lambda: _directions(posted)[-1] == "stop")
    assert not console.walking and "left" not in _directions(posted)
    for _ in range(5):  # a held stop key
        console.press("5")
    time.sleep(0.2)
    assert _directions(posted).count("stop") == 2 and not console.walking


def test_another_walk_key_changes_the_direction_and_5_stops() -> None:
    console, show, posted, _ = _walk_console()
    console.press("8")
    _until(lambda: "forward" in _directions(posted))
    time.sleep(1.1)
    console.press("4")
    _until(lambda: "left" in _directions(posted))
    count = len(posted)
    _until(lambda: len(posted) >= count + 2)
    assert set(_directions(posted[count:])) == {"left"}  # the forward repeats ended
    assert "stop" not in _directions(posted)  # a change of direction, with no stand between
    console.press("5").join(5)  # type: ignore[union-attr]
    assert _directions(posted)[-1] == "stop" and not console.walking


def test_a_walk_stops_by_itself_after_the_time_limit_and_when_a_call_is_refused() -> None:
    console, show, posted, said = _walk_console(walk_max_s=0.5)
    thread = console.press("8")
    assert thread is not None
    thread.join(5)
    assert not thread.is_alive() and not console.walking
    assert _directions(posted)[-1] == "stop" and "0.5 s limit" in said[-1]
    assert 2 <= _directions(posted).count("forward") <= 4

    console, show, posted, said = _walk_console(
        reply="Walking is disabled (the blueprint runs without walk-enabled); nothing sent."
    )
    thread = console.press("8")
    assert thread is not None
    thread.join(5)
    assert _directions(posted) == ["forward", "stop"] and not console.walking
    assert "not accepted" in said[-1]

    # A burst shorter than the repeat gap: the robot would start and stop, so the walk ends with
    # the reason. One burst alone (the first hardware step, --walk-max-s 0.1) is still allowed.
    short = "Walking {} at 0.4 m/s for up to 0.1 s; repeat to keep moving."
    console, show, posted, said = _walk_console(reply=short)
    thread = console.press("8")
    assert thread is not None
    thread.join(5)
    assert _directions(posted) == ["forward", "stop"] and "walk-burst-s=0.1" in said[-1]
    console, show, posted, said = _walk_console(reply=short, walk_max_s=0.1)
    thread = console.press("8")
    assert thread is not None
    thread.join(5)
    assert _directions(posted) == ["forward", "stop"] and "0.1 s limit" in said[-1]

    # A key pressed just after a walk ended by itself was meant to stop it: it starts nothing.
    console, show, posted, said = _walk_console(walk_max_s=0.3)
    thread = console.press("8")
    assert thread is not None
    thread.join(5)
    count = len(posted)
    assert console.press("8") is None and not console.walking and len(posted) == count

    class _Down:
        def post(self, url: str, json: dict[str, Any], timeout: float) -> None:
            posted.append(json["params"])
            raise ConnectionError("down")

    console, show, posted, said = _walk_console()
    console.session = _Down()  # the MCP server is gone
    thread = console.press("8")
    assert thread is not None
    thread.join(5)
    assert _directions(posted) == ["forward", "stop"] and not console.walking


@pytest.mark.parametrize("key", ["w", "p", "x"])
def test_any_other_key_makes_a_walking_robot_stand(key: str) -> None:
    console, show, posted, _ = _walk_console()
    console.press("8")
    _until(lambda: "forward" in _directions(posted))
    console.press(key)
    _until(lambda: "stop" in _directions(posted))
    assert not console.walking


@pytest.mark.parametrize("text", ["nan", "inf", "0", "-1", "31"])
def test_the_walk_time_limit_must_be_a_real_bound(text: str) -> None:
    with pytest.raises(argparse.ArgumentTypeError):
        _walk_max(text)
    assert _walk_max("5") == 5.0


def test_s_and_e_make_the_robot_stand_first_and_a_closing_console_ends_the_walk() -> None:
    for key in "se":
        console, show, posted, _ = _walk_console()
        console.press("8")
        _until(lambda p=posted: "forward" in _directions(p))  # type: ignore[misc]
        console.press(key)
        _until(lambda p=posted: _directions(p)[-1] == "stop")  # type: ignore[misc]
        assert not console.walking
        count = len(posted)
        console.press(key)  # no walk is on: nothing more is sent
        assert len(posted) == count
        show.quit.set()

    console, show, posted, said = _walk_console()
    thread = console.press("8")
    assert thread is not None
    _until(lambda: "forward" in _directions(posted))
    show.quit.set()  # the console closes
    thread.join(5)
    assert _directions(posted)[-1] == "stop" and "console closes" in said[-1]


def test_a_wait_key_while_the_start_is_tried_again_starts_nothing() -> None:
    started: list[str] = []
    said: list[str] = []
    shows: list[Show] = []

    def start(motion: str, music: bool) -> str:
        started.append(motion)
        # the operator presses w while the loop waits to try again
        threading.Thread(target=shows[0].hold, args=("w",), daemon=True).start()
        return "The robot is walking or just walked; wait 1.2 s. Nothing started."

    show = Show(ACTS, start, lambda line: None, _Stream(), said.append)
    shows.append(show)
    loop = threading.Thread(target=show.run, daemon=True)
    loop.start()
    show.resume()
    _until(lambda: len(started) == 1)
    time.sleep(1.5)  # longer than the pause before the next try
    show.quit.set()
    loop.join(5)
    assert started == ["bad_hit"] and not any("not started" in line for line in said)


def test_a_start_refused_just_after_a_walk_is_tried_again() -> None:
    replies = iter(["The robot is walking or just walked; wait 1.2 s. Nothing started.", STARTED])
    stream = _Stream()
    started: list[str] = []

    def start(motion: str, music: bool) -> str:
        started.append(motion)
        return next(replies)

    show = Show(ACTS, start, lambda line: None, stream, lambda line: None)
    loop = threading.Thread(target=show.run, daemon=True)
    loop.start()
    show.resume()
    _until(lambda: len(started) == 2, 5.0)
    show.quit.set()
    stream.ended.set()
    loop.join(5)
    assert started == ["bad_hit", "bad_hit"]


def test_speaker_plays_the_wav_and_reports_a_failure() -> None:
    check = 'import sys; sys.exit(sys.argv[1:] != ["play", "/l/a.wav", "100"])'
    ok = speaker(f"{sys.executable} -c '{check}'", "/l", 100)
    assert ok("a") is None
    bad = speaker(f"{sys.executable} -c 'import sys; sys.exit(\"no wav\")'", "/l", 100)
    assert bad("a") == "no wav"
    assert "FileNotFoundError" in (speaker("/no/such/python x.py", "/l", 100)("a") or "")


def test_parse_act() -> None:
    assert parse_act("bad_hit:12_bad") == ("bad_hit", "12_bad")
    assert parse_act("wave_x3") == ("wave_x3", "")


@pytest.mark.parametrize("text", ["\u2014walk-max-s", "\u2013walk-max-s", "\u2011walk-max-s", "-x"])
def test_parse_act_refuses_a_dash(text: str) -> None:
    # 12/18 rehearsal: "—walk-max-s 2" (an em dash) became a greeter act, and the loop stopped
    # when the shuffle reached it.
    with pytest.raises(argparse.ArgumentTypeError, match="--"):
        parse_act(text)


# ---------------------------------------------------------------- two programs: d and g

GREETS = [("greet_invite", "06_invite"), ("greet_take", "07_take")]


def _greeter(**kwargs: Any) -> Program:
    """The greeter acts as main() makes them, without the shuffle (a fixed order to assert)."""
    settings: dict[str, Any] = dict(music=False, line_with_dance=True, duration_s=math.inf)
    return Program("the greeter acts", GREETS, **(settings | kwargs))


def test_a_new_show_starts_at_the_first_act_after_the_show_time_and_after_e() -> None:
    robot = _Robot(dance_s=0.3)
    show = robot.show(duration_s=1.0, act_s=0.8)  # one act at 0 s; at 0.3 s the time is over
    show.resume()
    _until(lambda: any("show time" in line for line in robot.said))
    assert robot.events == ["line 12_bad", "dance bad_hit"] and not show.go.is_set()
    robot.events.clear()
    show.resume()  # a new show: bad_hit again, not catch_long, the next in order
    _until(lambda: len(robot.events) >= 2)
    assert robot.events[:2] == ["line 12_bad", "dance bad_hit"]
    show.finish()  # e: no closing was given, the show is over after this dance
    _until(lambda: any("THE SHOW IS OVER" in line for line in robot.said))
    robot.events.clear()
    show.resume()
    _until(lambda: len(robot.events) >= 2)
    show.quit.set()
    assert robot.events[:2] == ["line 12_bad", "dance bad_hit"]


def test_a_choice_and_s_during_a_voice_line_start_the_chosen_acts_not_the_old_dance() -> None:
    robot = _Robot(dance_s=0.2)
    speaking, go_on = threading.Event(), threading.Event()

    def speak(line: str) -> str | None:
        robot.events.append(f"line {line}")
        speaking.set()
        go_on.wait(5)
        return None

    robot.speak = speak  # type: ignore[method-assign]
    show = robot.show(greeter=_greeter())
    show.resume()
    assert speaking.wait(5)  # the line of bad_hit is heard
    show.select("g")
    show.resume()  # both keys before the line ends
    go_on.set()
    _until(lambda: len(robot.events) >= 2)
    show.quit.set()
    assert robot.events[:2] == ["line 12_bad", "motion greet_invite"]  # bad_hit never starts
    assert "dance bad_hit" not in robot.events


def test_d_then_e_while_a_closing_plays_is_a_new_ending_with_its_own_closing() -> None:
    robot = _Robot(dance_s=0.4)
    show = robot.show(closing=("closing_talk", "14_closing"), greeter=_greeter())
    show.finish()  # e while waiting: the closing starts at once
    _until(lambda: "motion closing_talk" in robot.events)
    show.select("g")  # cancels the ending; the closing motion still plays to its end
    show.finish()  # e in the greeter acts: no closing there
    _until(lambda: any("THE SHOW IS OVER" in line for line in robot.said))
    time.sleep(0.6)
    show.quit.set()
    assert robot.events.count("motion closing_talk") == 1  # not played again for the greeter


def test_g_lets_the_dance_end_then_s_plays_the_greeter_acts_and_d_goes_back() -> None:
    robot = _Robot(dance_s=0.3)
    show = robot.show(after="wave", greeter=_greeter())
    show.resume()
    _until(lambda: "dance bad_hit" in robot.events)
    show.select("g")
    time.sleep(0.8)  # the dance ended at 0.3 s: no answer to the applause, nothing new
    assert robot.events == ["line 12_bad", "dance bad_hit"] and not show.go.is_set()
    assert any("dance bad_hit ended" in line for line in robot.said)
    assert any("the greeter acts chosen" in line for line in robot.said)
    robot.events.clear()
    show.resume()
    _until(lambda: len(robot.events) >= 4)
    show.select("d")
    # Without music, the line with its gesture (after the start), and no --after motion.
    assert robot.events[0] == "motion greet_invite" and "line 06_invite" in robot.events[1:3]
    assert "motion greet_take" in robot.events and "motion wave" not in robot.events
    assert not any(e.startswith("dance") for e in robot.events)
    _until(lambda: any("greet_take ended" in line for line in robot.said))
    robot.events.clear()
    show.resume()
    _until(lambda: len(robot.events) >= 3)
    show.quit.set()
    assert robot.events[:3] == ["line 12_bad", "dance bad_hit", "motion wave"]  # the first dance


def test_the_greeter_acts_have_no_time_limit_and_g_while_waiting_starts_nothing() -> None:
    robot = _Robot(dance_s=0.05)
    show = robot.show(duration_s=0.3, act_s=0.2, greeter=_greeter())
    show.select("g")
    time.sleep(0.4)
    assert robot.events == []  # a choice is not a start
    show.resume()
    time.sleep(1.2)  # four times the dances' show time
    assert len([e for e in robot.events if e.startswith("motion")]) >= 8
    assert not any("show time" in line for line in robot.said)
    show.select("d")  # the dances' show clock starts with their own first s, not before
    time.sleep(0.4)
    robot.events.clear()
    show.resume()
    _until(lambda: "dance bad_hit" in robot.events)
    show.quit.set()


def test_e_in_the_greeter_acts_ends_the_loop_without_a_closing_and_g_cancels_an_ending() -> None:
    robot = _Robot(dance_s=0.3)
    show = robot.show(closing=("closing_talk", "14_closing"), greeter=_greeter())
    show.select("g")
    show.resume()
    _until(lambda: "motion greet_invite" in robot.events)
    show.finish()
    _until(lambda: any("THE SHOW IS OVER" in line for line in robot.said))
    assert "motion closing_talk" not in robot.events  # the closing belongs to the dances
    assert not any(e == "motion greet_take" for e in robot.events)
    robot.events.clear()
    show.select("d")
    show.resume()
    _until(lambda: "dance bad_hit" in robot.events)
    show.finish()  # e during the dance, then g: the ending is cancelled, no closing plays
    show.select("g")
    time.sleep(0.8)
    show.quit.set()
    assert "motion closing_talk" not in robot.events and not show.end.is_set()
    assert any("ending (e) is cancelled" in line for line in robot.said)


def test_the_d_and_g_keys_choose_and_without_a_greeter_they_say_so() -> None:
    said: list[str] = []
    show = Show(ACTS, lambda m, music: STARTED, lambda line: None, _Stream(), said.append)
    console = ShowConsole("http://unused/mcp", show, out=said.append)
    assert " d g" not in console.ready_line() and "d g" not in console.legend()
    assert console.press("g") is None and show.program is show.programs["d"]
    assert "without --greeter" in said[-1]
    show.go.set()
    show.end.set()
    assert console.press("d") is None and "without --greeter" in said[-1]
    assert show.go.is_set() and show.end.is_set()  # it changes nothing: no wait, no cancel
    show.go.clear()
    show.end.clear()

    show = Show(
        ACTS,
        lambda m, music: STARTED,
        lambda line: None,
        _Stream(),
        said.append,
        greeter=_greeter(),
    )
    console = ShowConsole("http://unused/mcp", show, out=said.append)
    assert "s w e d g p i q" in console.ready_line() and "d g" in console.legend()
    show.go.set()
    assert console.press("g") is None
    assert show.program.name == "the greeter acts" and not show.go.is_set()
    assert console.press("d") is None and show.program is show.programs["d"]


def test_a_stream_lost_during_the_line_starts_no_dance() -> None:
    robot = _Robot()

    def speak(line: str) -> str | None:
        robot.events.append(f"line {line}")
        robot.stream.up.clear()  # as GestureStream on a loss
        robot.stream.ended.set()
        return None

    robot.speak = speak  # type: ignore[method-assign]
    show = robot.show()
    show.resume()
    _until(lambda: any("stream is down" in line for line in robot.said))
    time.sleep(0.2)
    show.quit.set()
    assert robot.events == ["line 12_bad"] and not show.go.is_set()


def test_w_then_s_during_a_dance_goes_on_without_the_after_motion() -> None:
    robot = _Robot(dance_s=0.3)
    show = robot.show(after="wave")
    show.resume()
    _until(lambda: "dance bad_hit" in robot.events)
    show.hold("w")
    show.resume()
    _until(lambda: "dance catch_long" in robot.events)
    assert "motion wave" not in robot.events
    _until(lambda: "motion wave" in robot.events)  # the next act is a whole one again
    show.quit.set()


def test_a_stop_key_that_meets_the_end_of_the_walk_starts_no_new_walk() -> None:
    console, show, posted, _ = _walk_console(walk_max_s=0.3)
    thread = console.press("8")
    assert thread is not None
    with console._walk_lock:  # the key thread is in its step while the walk reaches its limit
        time.sleep(0.6)
        assert console.walking  # the walk's own end waits for the step
        console._walk_key = -math.inf  # a long quiet time: the press counts as a deliberate one
        stop = console.press("8")  # meant to stop the walk
    assert stop is not None
    stop.join(5)
    thread.join(5)
    time.sleep(0.3)
    assert not console.walking and _directions(posted)[-1] == "stop"
    last_walk = max(i for i, d in enumerate(_directions(posted)) if d == "forward")
    assert "stop" not in _directions(posted)[:last_walk]


def test_every_walk_call_of_a_press_names_the_time_limit() -> None:
    console, show, posted, _ = _walk_console(walk_max_s=0.5)
    thread = console.press("8")
    assert thread is not None
    thread.join(5)
    calls = [c["arguments"] for c in posted if c["arguments"]["direction"] == "forward"]
    assert calls and all(c["max_s"] == 0.5 for c in calls)


# ------------------------------------------------------------- --sync: the link to the player


class _Link:
    """The player's yes or no (`why`: the reason of a no)."""

    def __init__(self) -> None:
        self.why: str | None = None
        self.state = "use"
        self.users: set[str] = set()
        self.log: list[str] = []
        self.dead = False  # the connection closed; the monitor has not seen it yet
        self.ready_at = -math.inf  # confirmed long ago

    def claim(self, who: str) -> str | None:
        self.log.append(f"claim {who.split()[0]}")
        if self.why is None:
            self.users.add(who)
        return self.why

    def owned(self) -> bool:
        return self.state == "use" and not self.dead

    def add(self, who: str) -> None:
        self.users.add(who)

    def free(self, who: str) -> None:
        if who in self.users:
            self.log.append(f"free {who.split()[0]}")
        self.users.discard(who)


def test_a_link_lost_after_the_claim_starts_no_motion() -> None:
    """Review R5-6: the connection closes after the claim and before the start; the monitor
    has not told it yet (state still "use"). No motion starts."""
    robot, link = _Robot(), _Link()
    claim = link.claim

    def claim_then_die(who: str) -> str | None:
        why = claim(who)
        link.dead = True
        return why

    link.claim = claim_then_die  # type: ignore[method-assign]
    show = robot.show(link=link)
    show.resume()
    _until(lambda: any("link to the player was lost" in text for text in robot.said))
    show.quit.set()
    assert not [e for e in robot.events if e.startswith(("dance", "motion"))], robot.events


@pytest.mark.parametrize("key", ["s", "e"])
def test_s_and_e_during_the_two_robot_dance_start_nothing_then_or_later(key: str) -> None:
    robot, link = _Robot(), _Link()
    link.why = "a two-robot dance is prepared or runs"
    show = robot.show(link=link, closing=("closing_talk", "14_closing"))
    show.resume() if key == "s" else show.finish()
    _until(lambda: any("two-robot dance" in text for text in robot.said))
    link.why = None  # the dance is over
    time.sleep(0.6)
    show.quit.set()
    assert robot.events == [] and not show.go.is_set() and not show.end.is_set()


@pytest.mark.parametrize("key", ["s", "e"])
def test_s_and_e_ask_the_player_at_once(monkeypatch: pytest.MonkeyPatch, key: str) -> None:
    """Not at the loop's next poll: the two-robot dance could end before it."""
    monkeypatch.setattr(sonic_show, "_POLL_S", 5.0)
    robot, link = _Robot(), _Link()
    link.why = "a two-robot dance is prepared or runs"
    show = robot.show(link=link, closing=("closing_talk", "14_closing"))
    time.sleep(0.2)  # the loop waits
    show.resume() if key == "s" else show.finish()
    _until(lambda: link.log == ["claim show"], timeout=0.2)
    show.quit.set()


def test_the_loop_keeps_the_robot_between_acts_and_gives_it_back_after_w() -> None:
    robot, link = _Robot(), _Link()
    show = robot.show(link=link)
    show.resume()
    _until(lambda: "dance catch_long" in robot.events)
    assert "free show" not in link.log
    show.hold("w")
    _until(lambda: not link.users)
    show.quit.set()
    assert robot.stream.ended.is_set()  # not before the dance's end


def test_a_line_with_a_dance_keeps_the_robot_until_it_has_ended() -> None:
    robot, link = _Robot(), _Link()
    speaking, done = threading.Event(), threading.Event()

    def speak(line: str) -> None:
        speaking.set()
        done.wait(5.0)

    robot.speak = speak  # type: ignore[method-assign,assignment]
    robot.dance_s = 0.3
    show = robot.show(link=link, line_with_dance=True)
    show.resume()
    assert speaking.wait(2.0)
    show.hold("w")
    _until(lambda: "free show" in link.log)
    assert len(link.users) == 1 and next(iter(link.users)).startswith("line")
    done.set()
    _until(lambda: not link.users)
    show.quit.set()


@pytest.mark.parametrize("sync", [True, False])
def test_s_after_the_show_time_starts_the_new_show_at_once_only_with_sync(sync: bool) -> None:
    robot = _Robot()
    show = robot.show(link=_Link() if sync else None, duration_s=1.0, act_s=0.5)
    show.resume()
    _until(lambda: "dance bad_hit" in robot.events)
    show.hold("w")
    time.sleep(1.0)  # the two-robot dance
    robot.events.clear()
    show.resume()
    time.sleep(0.5)
    show.quit.set()
    assert robot.events[:1] == (["line 12_bad"] if sync else [])


def test_a_walk_key_during_the_two_robot_dance_sends_no_walk(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    robot, link = _Robot(), _Link()
    link.why = "a two-robot dance is prepared or runs"
    show = robot.show(link=link)
    console = ShowConsole("http://127.0.0.1:1/mcp", show)
    sent: list[str] = []
    monkeypatch.setattr(
        console, "_send_walk", lambda direction, *a: sent.append(direction) or "Walk stopped"
    )
    thread = console.walk("forward")
    assert thread is not None
    thread.join(2.0)
    show.quit.set()
    assert sent == ["stop"] and not console.walking


@pytest.mark.parametrize("key", ["s", "e", "t", "8"])
def test_a_start_key_before_the_player_confirmed_the_console_is_dropped(key: str) -> None:
    robot, link = _Robot(), _Link()
    link.state = ""
    show = robot.show(link=link, closing=("closing_talk", "14_closing"), step=["step"])
    console = ShowConsole("http://127.0.0.1:1/mcp", show, out=robot.said.append)
    assert console.press(key) is None
    link.state = "waiting"  # right after the key
    time.sleep(0.5)
    show.quit.set()
    assert robot.events == [] and link.log == [] and not console.walking
    assert any("press the key again" in text for text in robot.said)


def test_a_lost_link_stops_the_walk(monkeypatch: pytest.MonkeyPatch) -> None:
    robot, link = _Robot(), _Link()
    console = ShowConsole("http://127.0.0.1:1/mcp", robot.show(link=link), walk_max_s=20.0)
    sent: list[str] = []

    def send(direction: str, *args: Any) -> str:
        sent.append(direction)
        return f"Walking {direction} at 0.4 m/s for up to 0.8 s"

    monkeypatch.setattr(console, "_send_walk", send)
    walk = console.walk("forward")
    assert walk is not None
    _until(lambda: sent.count("forward") >= 2)
    console.link_lost()
    walk.join(2.0)
    console.show.quit.set()
    _until(lambda: sent[-1] == "stop")
    assert not console.walking and not walk.is_alive() and not link.users


def test_a_walk_ends_when_the_link_drops_before_the_lost_notice(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    robot, link = _Robot(), _Link()
    console = ShowConsole("http://127.0.0.1:1/mcp", robot.show(link=link), walk_max_s=20.0)
    sent: list[str] = []

    def send(direction: str, *args: Any) -> str:
        sent.append(direction)
        return f"Walking {direction} at 0.4 m/s for up to 0.8 s"

    monkeypatch.setattr(console, "_send_walk", send)
    walk = console.walk("forward")
    assert walk is not None
    _until(lambda: sent.count("forward") >= 2)
    link.state = ""  # ShowClient._drop: link_lost has not run yet
    walk.join(2.0)
    console.show.quit.set()
    assert sent[-1] == "stop" and not console.walking and not walk.is_alive()


def test_s_in_the_two_robot_dance_is_refused_also_while_the_mcp_stream_is_down() -> None:
    robot, link = _Robot(), _Link()
    link.why = "a two-robot dance is prepared or runs"
    robot.stream.up.clear()
    show = robot.show(link=link)
    show.resume()
    _until(lambda: any("two-robot dance" in text for text in robot.said), timeout=1.0)
    link.why = None  # the dance ends
    robot.stream.up.set()  # and the stream is back
    time.sleep(0.6)
    show.quit.set()
    assert robot.events == [] and not show.go.is_set()


def test_start_keys_typed_before_the_console_was_up_start_nothing() -> None:
    def decide(link: Link, want: str) -> None:
        link.state = want

    robot, port = _Robot(), _free_port()
    server = ShowServer(port, decide)
    client = ShowClient(port, say=robot.said.append)
    show = robot.show(link=client)
    console = ShowConsole("http://127.0.0.1:1/mcp", show, out=robot.said.append)
    master, slave = pty.openpty()
    os.write(master, b"s8\n")
    reader = threading.Thread(target=run, args=(console, slave), daemon=True)
    try:
        reader.start()
        _until(lambda: client.state == "waiting")
        assert client.ready_at < math.inf
        time.sleep(0.5)
        assert robot.events == [] and not console.walking
        os.write(master, b"s")  # a fresh press
        _until(lambda: "dance bad_hit" in robot.events)
    finally:
        os.write(master, b"q")
        reader.join(5.0)
        show.quit.set()
        client.close()
        server.close()
        os.close(master)
        os.close(slave)


def test_the_playing_process_holds_the_link(tmp_path: Any) -> None:
    class Held:
        @contextlib.contextmanager
        def held(self) -> Any:
            with open(tmp_path / "fd", "w") as f:
                yield f.fileno()

    with open(tmp_path / "probe.py", "w") as f:
        f.write("import os,sys\n[os.write(int(d), b'x') for d in os.listdir('/proc/self/fd')")
        f.write(" if os.path.exists(f'/proc/self/fd/{d}') and int(d) > 2")
        f.write(" and os.readlink(f'/proc/self/fd/{d}').endswith('/fd')]\n")
    speak = speaker(f"{sys.executable} {tmp_path / 'probe.py'}", str(tmp_path), 50, Held())  # type: ignore[arg-type]
    assert speak("x") is None
    assert (tmp_path / "fd").read_text() == "x"


def test_t_plays_one_step_motion_without_music_while_the_loop_waits_and_each_press_the_next() -> (
    None
):
    robot = _Robot()
    show = robot.show(step=["step", "step_mirror"])
    for n in (1, 2, 3):
        show.step_once()
        _until(lambda n=n: sum("ended" in line for line in robot.said) == n)
        _until(lambda: not show.step.is_set())
    assert not show.go.is_set()  # the loop still waits: no act started
    assert robot.events == ["motion step", "motion step_mirror", "motion step"]
    show.quit.set()


def test_t_during_an_act_plays_the_step_after_it_and_the_loop_goes_on() -> None:
    robot = _Robot(dance_s=0.2)
    show = robot.show(step=["step"])
    show.resume()
    _until(lambda: "dance bad_hit" in robot.events)
    show.step_once()
    _until(lambda: "dance catch_long" in robot.events)
    assert robot.events[:5] == [
        "line 12_bad",
        "dance bad_hit",
        "motion step",
        "line 13_catch",
        "dance catch_long",
    ]
    show.quit.set()


def test_a_wait_key_takes_a_pending_step_away_and_a_failed_step_makes_the_loop_wait() -> None:
    robot = _Robot(dance_s=0.2)
    show = robot.show(step=["step"])
    show.resume()
    _until(lambda: "dance bad_hit" in robot.events)
    show.step_once()
    show.hold("w")
    _until(lambda: any("bad_hit ended" in line for line in robot.said))
    time.sleep(0.5)
    assert "motion step" not in robot.events and not show.step.is_set()
    robot.reply = "Unknown motion 'step'; nothing started."
    show.step_once()
    _until(lambda: any("step not started" in line for line in robot.said))
    _until(lambda: not show.step.is_set())
    assert not show.go.is_set()
    show.quit.set()


def test_t_without_step_motions_and_while_the_show_ends_says_so() -> None:
    said: list[str] = []
    show = Show(ACTS, lambda m, music: STARTED, lambda line: None, _Stream(), said.append)
    console = ShowConsole("http://unused/mcp", show, out=lambda line: None)
    assert console.press("t") is None and not show.step.is_set()
    assert "without --step" in said[-1] and " t " not in console.ready_line()
    show = Show(
        ACTS, lambda m, music: STARTED, lambda line: None, _Stream(), said.append, step=["step"]
    )
    console = ShowConsole("http://unused/mcp", show, out=lambda line: None)
    assert " t " in console.ready_line()
    show.finish()
    console.press("t")
    assert not show.step.is_set() and "while the show ends" in said[-1]


def test_t_during_the_two_robot_dance_plays_nothing() -> None:
    robot, link = _Robot(), _Link()
    link.why = "a two-robot dance is prepared or runs"
    show = robot.show(link=link, step=["step"])
    show.step_once()
    _until(lambda: any("two-robot dance" in text for text in robot.said))
    link.why = None  # the dance is over
    time.sleep(0.6)
    show.quit.set()
    assert robot.events == [] and not show.step.is_set()


def test_a_t_typed_before_ready_starts_nothing_and_a_fresh_t_does() -> None:
    """Review P61-1: a buffered t is dropped as a walk key is; only a fresh press moves."""
    robot = _Robot()
    show = robot.show(step=["step"])
    console = ShowConsole("http://127.0.0.1:1/mcp", show, out=robot.said.append)
    master, slave = pty.openpty()
    os.write(master, b"t")
    reader = threading.Thread(target=run, args=(console, slave), daemon=True)
    try:
        reader.start()
        _until(lambda: any("typed before READY is dropped" in text for text in robot.said))
        time.sleep(1.1)  # past the quiet time of the dropped t
        assert robot.events == [] and not show.step.is_set()
        os.write(master, b"t")  # a fresh press
        _until(lambda: "motion step" in robot.events)
    finally:
        os.write(master, b"q")
        reader.join(5.0)
        show.quit.set()
        os.close(master)
        os.close(slave)


def test_each_t_press_is_one_step_also_two_during_an_act_and_one_during_a_step() -> None:
    """Review P61-2: presses are counted, none is lost to a set event."""
    robot = _Robot(dance_s=0.3)
    show = robot.show(step=["a", "b", "c"])
    show.resume()
    _until(lambda: "dance bad_hit" in robot.events)
    show.hold("w")  # the act plays to its end; then only the steps
    show.step_once()
    show.step_once()
    _until(lambda: "motion a" in robot.events)
    show.step_once()  # during the step a
    _until(lambda: not show.step.is_set())
    _until(lambda: sum("ended" in line for line in robot.said) == 4)  # bad_hit, a, b, c
    assert [e for e in robot.events if e.startswith("motion")] == [
        "motion a",
        "motion b",
        "motion c",
    ]
    show.quit.set()


def test_a_step_taken_away_while_the_stream_is_down_starts_nothing_and_keeps_the_turn() -> None:
    """Review P61-3: w during the stream wait; the stream comes back; the old step does not
    start, and the next t plays the first motion, not its mirror."""
    robot = _Robot()
    robot.stream.up.clear()
    show = robot.show(step=["step", "step_mirror"])
    show.step_once()
    time.sleep(0.3)  # _step waits for the stream
    show.hold("w")
    robot.stream.up.set()
    time.sleep(0.5)
    assert robot.events == []
    show.step_once()
    _until(lambda: robot.events == ["motion step"])
    show.quit.set()


def test_an_old_step_failing_on_the_stream_does_not_cancel_a_newer_ending(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Review P61-3: t, then e while the step waits for the stream: the step's time-out does
    not clear the ending."""
    monkeypatch.setattr(sonic_show, "UP_WAIT_S", 0.3)
    robot = _Robot()
    robot.stream.up.clear()
    show = robot.show(step=["step"], closing=("closing_talk", "14_closing"))
    show.step_once()
    time.sleep(0.1)
    show.finish()
    # The step's stream wait runs out, then the closing's: no closing, the show is over.
    _until(lambda: any("THE SHOW IS OVER" in line for line in robot.said), timeout=2.0)
    show.quit.set()
    assert not any("ending (e) is cancelled" in line for line in robot.said), robot.said
    assert robot.events == []


def test_t_cuts_the_rest_after_a_greeter_act_short() -> None:
    """Review P61-4: the gap after an act ends for a step asked for, not only by quit."""
    robot = _Robot(dance_s=0.1)
    show = robot.show(greeter=_greeter(gap_s=30.0), step=["step"])
    show.select("g")
    show.resume()
    _until(lambda: any("greet_invite ended" in line for line in robot.said))
    show.hold("w")
    show.step_once()
    _until(lambda: "motion step" in robot.events, timeout=2.0)
    show.quit.set()


def test_a_held_t_starts_no_step_also_across_ready_and_after_w() -> None:
    """Review P61-R2-1: a held t's repeats (each within 1 s of the last) start nothing; a press
    after 1 s quiet starts one step."""
    robot = _Robot()
    show = robot.show(step=["step"])
    console = ShowConsole("http://127.0.0.1:1/mcp", show, out=robot.said.append)
    master, slave = pty.openpty()
    os.write(master, b"t")  # held since before READY
    reader = threading.Thread(target=run, args=(console, slave), daemon=True)
    try:
        reader.start()
        _until(lambda: any("typed before READY is dropped" in text for text in robot.said))
        for n in range(10):
            os.write(master, b"w" if n == 5 else b"t")
            time.sleep(0.1)
        time.sleep(0.5)
        assert robot.events == [] and show._step_n == 0
        time.sleep(0.6)  # 1 s quiet since the last t
        os.write(master, b"t")
        _until(lambda: "motion step" in robot.events)
        time.sleep(0.3)
        assert robot.events == ["motion step"]
    finally:
        os.write(master, b"q")
        reader.join(5.0)
        show.quit.set()
        os.close(master)
        os.close(slave)


@pytest.mark.parametrize("key", ["s", "t"])
def test_a_start_key_that_arrived_before_the_confirmation_is_dropped(key: str) -> None:
    """Review P61-R2-2: the key arrived while the link was not confirmed; its dispatch came
    after the confirmation. It starts nothing."""
    robot, link = _Robot(), _Link()
    link.ready_at = time.monotonic()
    show = robot.show(link=link, step=["step"])
    console = ShowConsole("http://127.0.0.1:1/mcp", show, out=robot.said.append)
    console.key_at = link.ready_at - 0.1
    assert console.press(key) is None
    time.sleep(0.4)
    show.quit.set()
    assert robot.events == [] and any("press the key again" in text for text in robot.said)


@pytest.mark.parametrize("granted", [False, True])
def test_a_step_taken_away_during_its_claim_does_not_cancel_a_newer_ending(
    monkeypatch: pytest.MonkeyPatch, granted: bool
) -> None:
    """Review P61-R2-3: t, its claim waits, e; then the claim is refused (or granted while the
    stream is down). The old step does not cancel the ending."""
    monkeypatch.setattr(sonic_show, "UP_WAIT_S", 0.3)
    robot, link = _Robot(), _Link()
    robot.stream.up.clear()
    claiming, go_on = threading.Event(), threading.Event()
    claim = link.claim

    def slow_claim(who: str) -> str | None:
        if not claiming.is_set():
            claiming.set()
            go_on.wait(5.0)
            return None if granted else "the player said no"
        return claim(who)

    link.claim = slow_claim  # type: ignore[method-assign]
    show = robot.show(link=link, step=["step"], closing=("closing_talk", "14_closing"))
    show.step_once()
    assert claiming.wait(2.0)
    show.finish()
    go_on.set()
    _until(lambda: any("THE SHOW IS OVER" in line for line in robot.said), timeout=3.0)
    show.quit.set()
    assert not any("ending (e) is cancelled" in line for line in robot.said), robot.said
    assert robot.events == []


def test_quit_ends_the_rest_after_an_act_at_once() -> None:
    """Review P61-R2-4: the gap's wait looks at quit within its poll."""
    robot = _Robot(dance_s=0.1)
    show = Show(
        ACTS, robot.start, robot.speak, robot.stream, robot.said.append, gap_s=30.0, music=False
    )
    loop = threading.Thread(target=show.run, daemon=True)
    loop.start()
    show.resume()
    _until(lambda: any("bad_hit ended" in line for line in robot.said))
    time.sleep(0.1)
    show.quit.set()
    loop.join(1.0)
    assert not loop.is_alive()


def test_a_second_t_within_1_s_is_dropped() -> None:
    robot = _Robot()
    show = robot.show(step=["step"])
    console = ShowConsole("http://127.0.0.1:1/mcp", show, out=robot.said.append)
    console.press("t")
    console.press("t")
    assert any("held key" in text for text in robot.said)
    _until(lambda: any("step ended" in line for line in robot.said))
    time.sleep(0.3)
    show.quit.set()
    assert robot.events == ["motion step"]


def _live_console(
    show: Show, said: list[str], block: str = ""
) -> tuple[ShowConsole, threading.Event, threading.Event]:
    """A console whose output of a line that starts with `block` (if given) waits for
    `release`; `live` is set when run() reads fresh keys (check() starts after the drains)."""
    release, live = threading.Event(), threading.Event()

    def out(text: str) -> None:
        said.append(text)
        if block and text.startswith(block):
            release.wait(30.0)

    console = ShowConsole("http://127.0.0.1:1/mcp", show, out=out)
    show.say = console.say  # as main(): one output for the keys' replies and the loop's lines
    console.check = live.set  # type: ignore[method-assign]
    return console, release, live


def test_an_act_failure_while_the_reply_of_t_blocks_takes_the_step_away() -> None:
    """Review P61-R5-1: the act stops unclean while the reply to t blocks; no step starts
    after it, also once the reply is out."""
    robot = _Robot(dance_s=0.3, result="bad_hit stopped")
    show = robot.show(step=["step"])
    console, release, _ = _live_console(show, robot.said, "t: ")
    show.resume()
    _until(lambda: "dance bad_hit" in robot.events)
    threading.Thread(target=console.press, args=("t",), daemon=True).start()
    try:
        _until(lambda: show._step_n == 1)
        # The act stops unclean: the loop holds (its line waits behind the blocked reply).
        _until(lambda: not show.go.is_set() and show._step_n == 0, timeout=2.0)
        release.set()
        _until(lambda: any("did not end clean" in text for text in robot.said))
        time.sleep(0.5)
        assert "motion step" not in robot.events, robot.events
    finally:
        release.set()
        show.quit.set()


def test_t_in_the_gap_plays_before_the_next_greeter_act_also_while_its_reply_blocks() -> None:
    """Review P61-R5-3: the loop sees the step at once, not after the reply."""
    robot = _Robot(dance_s=0.1)
    show = robot.show(greeter=_greeter(gap_s=1.0), step=["step"])
    console, release, _ = _live_console(show, robot.said, "t: ")
    show.select("g")
    show.resume()
    _until(lambda: any("greet_invite ended" in line for line in robot.said))
    threading.Thread(target=console.press, args=("t",), daemon=True).start()
    try:
        _until(lambda: "motion step" in robot.events, timeout=2.0)
        motions = [e for e in robot.events if e.startswith("motion")]
        assert motions[:2] == ["motion greet_invite", "motion step"], robot.events
    finally:
        release.set()
        show.quit.set()


def test_w_then_t_in_one_read_plays_the_step() -> None:
    robot = _Robot()
    show = robot.show(step=["step"])
    console, _, live = _live_console(show, robot.said)
    master, slave = pty.openpty()
    reader = threading.Thread(target=run, args=(console, slave), daemon=True)
    try:
        reader.start()
        assert live.wait(5.0)
        os.write(master, b"wt")
        _until(lambda: "motion step" in robot.events)
    finally:
        os.write(master, b"q")
        reader.join(5.0)
        show.quit.set()
        os.close(master)
        os.close(slave)


def test_e_between_the_loops_look_and_its_snapshot_is_not_cancelled_by_the_old_step(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Review P61-R3-2: the loop sees a step, then e takes it away before the snapshot; the
    old step's stream time-out does not cancel the ending."""
    monkeypatch.setattr(sonic_show, "UP_WAIT_S", 0.3)
    robot = _Robot()
    robot.stream.up.clear()
    show = Show(
        ACTS,
        robot.start,
        robot.speak,
        robot.stream,
        robot.said.append,
        step=["step"],
        closing=("closing_talk", "14_closing"),
    )
    show.step_once()

    class Racy(threading.Event):
        """The loop's first look sees the step; e comes right after it."""

        def __init__(self) -> None:
            super().__init__()
            self.fired = False
            self.set()

        def is_set(self) -> bool:
            if not self.fired:
                self.fired = True
                show.finish()
                return True
            return super().is_set()

    show.step = Racy()
    loop = threading.Thread(target=show.run, daemon=True)
    loop.start()
    try:
        _until(lambda: any("THE SHOW IS OVER" in line for line in robot.said), timeout=3.0)
        assert not any("ending (e) is cancelled" in line for line in robot.said), robot.said
        assert robot.events == []
    finally:
        show.quit.set()
        loop.join(2.0)


def test_t_during_the_two_robot_dance_is_refused_at_once_also_while_its_reply_blocks() -> None:
    """Review P61-R5-2: the claim comes at once (refused), not after the reply; the step does
    not play after the dance."""
    robot, link = _Robot(), _Link()
    link.why = "a two-robot dance is prepared or runs"
    show = robot.show(link=link, step=["step"])
    console, release, _ = _live_console(show, robot.said, "t: ")
    threading.Thread(target=console.press, args=("t",), daemon=True).start()
    try:
        _until(lambda: "claim show" in link.log, timeout=2.0)
        _until(lambda: show._step_n == 0, timeout=2.0)
        link.why = None  # the dance is over
        release.set()
        time.sleep(0.6)
        assert robot.events == []
    finally:
        release.set()
        show.quit.set()


def test_t_while_the_closing_starts_and_is_then_refused_starts_no_step() -> None:
    """Review P61-R7-1: the closing's start holds _order; t comes meanwhile; the closing is
    refused and its hold clears the ending. The t was refused at once: no step."""
    robot = _Robot()
    starting, refuse = threading.Event(), threading.Event()
    start = robot.start

    def slow_closing(motion: str, music: bool = True) -> str:
        if motion != "closing_talk":
            return start(motion, music)
        starting.set()
        refuse.wait(5.0)
        return "Unknown motion 'closing_talk'; nothing started."

    robot.start = slow_closing  # type: ignore[method-assign]
    show = robot.show(step=["step"], closing=("closing_talk", "14_closing"))
    show.finish()
    assert starting.wait(2.0)
    press = threading.Thread(target=show.step_once, daemon=True)
    press.start()
    press.join(2.0)  # refused at once, while the closing's start still holds _order
    assert not press.is_alive() and "t does nothing while the show ends" in robot.said[-1]
    refuse.set()
    _until(lambda: any("closing_talk not started" in line for line in robot.said))
    time.sleep(0.5)
    show.quit.set()
    assert "motion step" not in robot.events and show._step_n == 0, robot.events


def test_s_right_after_t_does_not_start_an_act_before_the_step() -> None:
    """Review P61-R8-1: the loop looks for a step (none), then t and s are handled before it
    looks at go: the step plays first, the act after it."""
    robot = _Robot()
    show = Show(ACTS, robot.start, robot.speak, robot.stream, robot.said.append, step=["step"])

    class Late(threading.Event):
        """The loop's first look finds no step; t and s come right after it."""

        def __init__(self) -> None:
            super().__init__()
            self.looked = False

        def is_set(self) -> bool:
            if not self.looked:
                self.looked = True
                was = super().is_set()
                show.step_once()
                show.resume()
                return was
            return super().is_set()

    show.step = Late()
    loop = threading.Thread(target=show.run, daemon=True)
    loop.start()
    try:
        _until(lambda: "dance bad_hit" in robot.events)
        assert robot.events.index("motion step") < robot.events.index("dance bad_hit")
    finally:
        show.quit.set()
        loop.join(2.0)


@pytest.mark.parametrize(
    "first, then", [(b"\x1b[8;30;120", b"t"), (b"\x1bt", b"t")], ids=["split-csi", "alt-t-held"]
)
def test_a_t_that_ends_an_escape_sequence_or_follows_alt_t_starts_no_step(
    first: bytes, then: bytes
) -> None:
    """Review P61-F-1: the end of a slow CSI sequence, and a t held after Alt+t, are no t."""
    robot = _Robot()
    show = robot.show(step=["step"])
    console, _, live = _live_console(show, robot.said)
    master, slave = pty.openpty()
    reader = threading.Thread(target=run, args=(console, slave), daemon=True)
    try:
        reader.start()
        assert live.wait(5.0)
        os.write(master, first)
        for _ in range(8):  # 1.2 s of a held key's repeats
            time.sleep(0.15)
            os.write(master, then)
        time.sleep(0.5)
        assert robot.events == [] and show._step_n == 0
    finally:
        os.write(master, b"q")
        reader.join(5.0)
        show.quit.set()
        os.close(master)
        os.close(slave)


def test_a_step_asked_for_while_an_act_waits_for_the_stream_plays_before_the_act() -> None:
    """Review P61-F-2: s (the act waits for the stream), then w, t, s: the step plays first."""
    robot = _Robot()
    robot.stream.up.clear()
    show = robot.show(step=["step"])
    show.resume()
    time.sleep(0.3)  # the loop waits for the stream, for the act
    show.hold("w")
    show.step_once()
    show.resume()
    robot.stream.up.set()
    try:
        _until(lambda: "dance bad_hit" in robot.events)
        assert robot.events.index("motion step") < robot.events.index("line 12_bad"), robot.events
    finally:
        show.quit.set()


def test_the_walk_keys_are_refused_while_a_step_is_asked_for() -> None:
    """Review P61-F-3: a step waits for the stream; 8 does not walk meanwhile."""
    robot = _Robot()
    robot.stream.up.clear()
    show = robot.show(step=["step"])
    console = ShowConsole("http://127.0.0.1:1/mcp", show, out=robot.said.append)
    show.step_once()
    try:
        assert console.press("8") is None and not console.walking
        assert any("wait for the step motion" in text for text in robot.said)
    finally:
        show.quit.set()


def test_t_during_an_acts_line_plays_after_the_act_and_the_line_plays_once() -> None:
    """Review P61-F2-1: once its line has started, the act plays; the step comes after it."""
    robot = _Robot()
    speaking, done = threading.Event(), threading.Event()
    speak = robot.speak

    def slow_line(line: str) -> str | None:
        result = speak(line)
        speaking.set()
        done.wait(5.0)
        return result

    robot.speak = slow_line  # type: ignore[method-assign]
    show = robot.show(step=["step"])
    show.resume()
    try:
        assert speaking.wait(2.0)
        show.step_once()
        done.set()
        _until(lambda: "motion step" in robot.events)
        assert robot.events[:3] == ["line 12_bad", "dance bad_hit", "motion step"], robot.events
    finally:
        done.set()
        show.quit.set()


def test_w_during_a_playing_step_keeps_the_walk_keys_refused_until_it_ends() -> None:
    """Review P61-F2-2: w takes the steps asked for away, not the one that plays."""
    robot = _Robot(dance_s=1.0)
    show = robot.show(step=["step"])
    console = ShowConsole("http://127.0.0.1:1/mcp", show, out=robot.said.append)
    show.step_once()
    try:
        _until(lambda: "motion step" in robot.events)
        show.hold("w")
        assert not show.step.is_set()
        assert console.press("8") is None and not console.walking
        assert any("wait for the step motion" in text for text in robot.said)
        _until(lambda: any("step ended" in line for line in robot.said), timeout=3.0)
        assert not show.step_on
    finally:
        show.quit.set()
