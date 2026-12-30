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

"""The show console's link: the robot's own show and the two-robot dance never overlap.

The races are made at their exact point (a hook at the read or write in question), not by chance."""

from __future__ import annotations

from collections.abc import Callable, Iterator
from pathlib import Path
import subprocess
import threading
import time
from typing import Any

import pytest

from dimos.robot.unitree.g1.sonic_motion_player import SYNC_BUSY, SonicMotionExecutor
from dimos.robot.unitree.g1.sonic_show import speaker
from dimos.robot.unitree.g1.sonic_show_link import USE, WAITING, Link, ShowClient, ShowServer
from dimos.robot.unitree.g1.sonic_test_support import wait_until
from dimos.robot.unitree.g1.test_sonic_motion_player import (
    FAST,
    FakeDeploy,
    _free_port,
    _make_kit,
)
from dimos.robot.unitree.g1.test_sonic_motion_sync_executor import (
    _keep_alive,
    _last,
    _new_id,
    _prepare_commit,
)


class Player:
    """The player's decision, without a player."""

    def __init__(self) -> None:
        self.port = _free_port()
        self.no: dict[str, str] = {}  # want -> why not
        self.asked: list[str] = []
        self.before: Callable[[Link, str], None] = lambda link, want: None
        self.server = ShowServer(self.port, self.decide)

    def decide(self, link: Link, want: str) -> str | None:
        self.before(link, want)
        self.asked.append(want)
        if want in self.no:
            return self.no[want]
        link.state = want
        return None

    def state(self) -> str | None:
        link = self.server.current()
        return None if link is None else link.state


@pytest.fixture
def player() -> Iterator[Player]:
    p = Player()
    yield p
    p.server.close()


@pytest.fixture
def connect() -> Iterator[Callable[..., ShowClient]]:
    clients: list[ShowClient] = []

    def make(port: int, **kwargs: Any) -> ShowClient:
        client = ShowClient(port, **({"say": lambda text: None} | kwargs))
        clients.append(client)
        client.start()
        return client

    yield make
    for client in clients:
        client.close()


def test_the_console_waits_until_every_part_of_it_has_ended(player: Player, connect: Any) -> None:
    client = connect(player.port)
    wait_until(lambda: player.state() == WAITING)
    assert client.claim("show") is None and player.state() == USE
    client.add("line 1")
    client.free("show")
    time.sleep(0.5)
    assert player.state() == USE  # the line still plays
    client.free("line 1")
    wait_until(lambda: player.state() == WAITING)


def test_ready_is_said_again_after_each_show_part(player: Player, connect: Any) -> None:
    said: list[str] = []
    ready = lambda: sum(text.startswith("READY") for text in said)  # noqa: E731
    client = connect(player.port, say=said.append)
    for n in (1, 2, 3):
        wait_until(lambda: ready() == n)  # noqa: B023
        time.sleep(0.5)
        assert ready() == n  # once
        assert client.claim("show") is None
        client.free("show")


def test_a_refused_waiting_is_asked_again_but_never_after_a_new_claim(
    player: Player, connect: Any
) -> None:
    client = connect(player.port)
    wait_until(lambda: player.state() == WAITING)
    assert client.claim("show") is None
    player.no[WAITING] = "bad_hit still runs"
    client.free("show")
    wait_until(lambda: player.asked.count(WAITING) >= 3)  # asked again and again
    assert client.claim("show") is None  # s meanwhile
    player.no.clear()
    asked = len(player.asked)
    time.sleep(0.5)
    assert player.state() == USE and len(player.asked) == asked


def test_nothing_is_claimed_before_the_first_waiting(player: Player, connect: Any) -> None:
    player.no[WAITING] = "bad_hit still runs"  # the dance of a console before this one
    client = connect(player.port)
    wait_until(lambda: len(player.asked) >= 2)
    assert "not confirmed" in (client.claim("show") or "")
    assert USE not in player.asked


def test_a_voice_line_holds_the_robot_after_its_console_died(player: Player, connect: Any) -> None:
    first = connect(player.port)
    wait_until(lambda: player.state() == WAITING)
    assert first.claim("show") is None
    with first.held() as fd:
        assert fd is not None
        line = subprocess.Popen(["sleep", "1.5"], pass_fds=(fd,))
    first.close()  # the console's own end is gone; the line plays on
    second = connect(player.port)
    time.sleep(0.6)
    assert player.state() == USE and second.claim("show") is not None
    line.wait()
    wait_until(lambda: player.state() == WAITING)  # the second console's
    assert second.claim("show") is None


def test_no_line_starts_on_a_lost_connection(player: Player, connect: Any, tmp_path: Path) -> None:
    client = connect(player.port)
    wait_until(lambda: player.state() == WAITING)
    speak = speaker(f"touch {tmp_path / 'spoken'}", str(tmp_path), 50, client)
    assert "lost" in (speak("x") or "")  # not claimed
    assert client.claim("show") is None
    with client._lock:  # the follower has not looked yet: the state still says "use"
        player.server.close()
        assert client.state == USE
        reader = threading.Thread(target=lambda: said.append(speak("x")))
        said: list[str | None] = []
        reader.start()
    reader.join(5.0)
    assert said == ["the link to the player was lost"] and not (tmp_path / "spoken").exists()


def test_a_lost_link_is_told_first_also_when_output_fails(player: Player, connect: Any) -> None:
    events: list[str] = []

    def say(text: str) -> None:
        raise BrokenPipeError  # the console's terminal went away

    client = connect(player.port, say=say, on_lost=lambda: events.append("lost"))
    wait_until(lambda: player.state() == WAITING)
    assert client.claim("walk 1") is None
    reconnect = client._connect
    client._connect = lambda: (events.append("connect"), reconnect())  # type: ignore[method-assign]
    player.server.close()
    wait_until(lambda: "lost" in events)
    assert events[0] == "lost"  # before any new connection
    assert client._thread.is_alive()  # it goes on (connecting again)


def test_a_late_answer_ends_the_connection(player: Player, connect: Any) -> None:
    client = connect(player.port, reply_timeout_s=0.3)
    wait_until(lambda: player.state() == WAITING)
    go, alive = threading.Event(), []

    def slow(link: Link, want: str) -> None:
        if want == USE:
            go.wait(5.0)
            alive.append(link.alive())

    player.before = slow
    assert client.claim("show") == "the player did not answer"
    go.set()
    wait_until(lambda: len(alive) == 1)
    assert alive == [False]  # the player can see that the request is void
    wait_until(lambda: player.state() == WAITING)  # connected again


def test_the_console_is_told_when_the_player_goes(player: Player, connect: Any) -> None:
    lost = threading.Event()
    client = connect(player.port, on_lost=lost.set)
    wait_until(lambda: player.state() == WAITING)
    player.server.close()
    assert lost.wait(2.0) and client.claim("show") is not None


# ------------------------------------------------------------- with the real Executor


class Hooked(SonicMotionExecutor):
    """The executor with a hook at each read and after each write of the prepared run."""

    on_read: Callable[[], None] | None = None
    on_written: Callable[[], None] | None = None

    @property
    def _pending(self) -> Any:
        hook, self.on_read = self.on_read, None
        if hook is not None:
            hook()
        return self.__dict__.get("pending")

    @_pending.setter
    def _pending(self, run: Any) -> None:
        self.__dict__["pending"] = run
        hook, self.on_written = self.on_written, None
        if hook is not None:
            hook()


@pytest.fixture
def robot(tmp_path: Path) -> Iterator[tuple[Hooked, int]]:
    deploy, port = FakeDeploy(), _free_port()
    executor = Hooked(
        kit_dir=_make_kit(tmp_path),
        reference_port=deploy.reference_port,
        feedback_endpoint=deploy.endpoint,
        show_port=port,
        **FAST,
    )
    executor.start()
    try:
        wait_until(executor._fresh)
        time.sleep(0.2)
        wait_until(lambda: executor._engage().startswith("Engaged"))
        yield executor, port
    finally:
        executor.stop()
        deploy.close()


def _waiting(executor: SonicMotionExecutor) -> bool:
    return executor._show_status()["state"] == "SHOW_WAITING"


def _prepare(executor: SonicMotionExecutor) -> dict[str, Any]:
    return executor.sync_prepare(_new_id(), "wave", False, time.time() + 2.0)


def test_the_show_and_the_two_robot_dance_take_turns(
    robot: tuple[Hooked, int], connect: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    executor, port = robot
    streams: list[str] = []
    monkeypatch.setattr(executor, "_on_rebind", lambda: streams.append("rebind"))
    monkeypatch.setattr(executor, "_detach_result", lambda run: streams.append("detach"))
    monkeypatch.setattr(executor, "_deliver_result", lambda key, text: streams.append("deliver"))
    refused = _prepare(executor)
    assert not refused["ok"] and "no show console" in refused["text"]
    console = connect(port)
    wait_until(lambda: _waiting(executor))
    assert console.claim("show") is None
    refused = _prepare(executor)
    assert not refused["ok"] and "uses the robot" in refused["text"]
    console.free("show")
    wait_until(lambda: _waiting(executor))

    run_id, _ = _prepare_commit(executor, lead=1.6)
    assert "two-robot dance" in (console.claim("show") or "")  # prepared
    _keep_alive(executor, run_id, lambda: executor._run is not None)
    assert "two-robot dance" in (console.claim("show") or "")  # runs
    assert executor._play("wave", False) == (SYNC_BUSY, None)
    executor.stop_motion()
    assert _last(executor)["end_reason"] == "stopped_by_request"
    assert streams == []  # nothing of it reached the show console's MCP stream
    assert console.claim("show") is None  # the show goes on


@pytest.mark.parametrize("key", ["stop_motion", "pause_motion", "freeze_motion"])
@pytest.mark.parametrize("when", ["before", "after"])
def test_a_stop_while_the_robot_prepares_leaves_no_reservation(
    robot: tuple[Hooked, int], connect: Any, monkeypatch: pytest.MonkeyPatch, key: str, when: str
) -> None:
    executor, port = robot
    connect(port)
    wait_until(lambda: _waiting(executor))
    pressed: list[threading.Thread] = []

    def press() -> None:
        mark = executor._stop_mark
        pressed.append(threading.Thread(target=getattr(executor, key)))
        pressed[0].start()
        wait_until(lambda: executor._stop_mark is not mark)

    if when == "before":  # just before the reservation becomes public: nothing to stop yet
        prepare = executor._slot.prepare

        def then_press(*args: Any, **kwargs: Any) -> Any:
            verdict = prepare(*args, **kwargs)
            press()
            pressed[0].join(5.0)  # it has answered "No motion is running."
            return verdict

        monkeypatch.setattr(executor._slot, "prepare", then_press)
    else:  # public, but prepare has not looked at the mark again
        executor.on_written = press
    reply = _prepare(executor)
    pressed[0].join(5.0)
    assert not reply["ok"] and "a stop came" in reply["text"], reply
    assert executor._pending is None and executor._slot.state == "empty"
    monkeypatch.undo()
    assert _prepare(executor)["ok"]  # a new start, asked for after the stop


def test_a_stop_is_kept_when_the_transmit_thread_stalls_as_the_hold_begins(
    robot: tuple[Hooked, int], connect: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The stop comes when the transmit thread has looked for one and not yet made the run the
    running one, and stays there longer than stop_motion waits."""
    executor, port = robot
    connect(port)
    wait_until(lambda: _waiting(executor))
    started, go = threading.Event(), threading.Event()
    session = executor._new_session
    stopped: list[str] = []

    def stall(player: Any) -> Any:
        started.set()
        go.wait(5.0)
        return session(player)

    run_id, _ = _prepare_commit(executor, lead=1.6)
    monkeypatch.setattr(executor, "_new_session", stall)  # _install_pending makes it again

    def press() -> None:
        started.wait(5.0)
        stopped.append(executor.stop_motion())
        go.set()

    thread = threading.Thread(target=press)
    thread.start()
    poses: list[bool] = []
    while thread.is_alive() or executor._run is not None or executor._pending is not None:
        if not go.is_set() and not started.is_set():
            executor.sync_release(run_id)  # waits for _lock: not during the stall
        run = executor._run
        poses.append(run is not None and run.session.phase == "play")
        time.sleep(0.02)
    assert stopped and "not responding" in stopped[0]
    last = _last(executor)
    assert last["end_reason"] == "stopped_by_request" and not any(poses), last


def test_a_console_lost_while_the_robot_prepares_leaves_no_reservation(
    robot: tuple[Hooked, int], connect: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    executor, port = robot
    console = connect(port)
    wait_until(lambda: _waiting(executor))
    prepare = executor._slot.prepare

    def then_lose(*args: Any, **kwargs: Any) -> Any:
        console.close()
        return prepare(*args, **kwargs)

    monkeypatch.setattr(executor._slot, "prepare", then_lose)
    reply = _prepare(executor)
    assert not reply["ok"] and "console went away" in reply["text"], reply
    assert executor._pending is None and executor._slot.state == "empty"


@pytest.mark.parametrize("ask", ["play", "status", "show", "prepare"])
def test_a_hold_that_begins_between_two_reads_is_seen(
    robot: tuple[Hooked, int], connect: Any, ask: str
) -> None:
    """The transmit thread makes the prepared run the running one just as _pending is read."""
    executor, port = robot
    connect(port)
    wait_until(lambda: _waiting(executor))
    link = executor._show.current()  # type: ignore[union-attr]
    assert link is not None
    made = executor._new_run("wave", Path(executor.config.kit_dir) / "motion" / "wave.npz", None)
    assert not isinstance(made, str)
    made.sync = True
    seen: list[Any] = []

    def look() -> None:
        with executor._lock:  # keeps the transmit thread out
            executor.on_read = lambda: setattr(executor, "_run", made)
            if ask == "play":
                seen.append(executor._play("wave", False)[0] == SYNC_BUSY)
            elif ask == "status":
                seen.append(executor._status()["state"] != "idle")
            elif ask == "show":
                seen.append(executor._decide_show(link, USE) is not None)
            else:
                seen.append("busy" in _prepare(executor)["text"])
            executor._run = None

    thread = threading.Thread(target=look)  # a wrong admission would wait for _lock
    thread.start()
    thread.join(5.0)
    assert seen == [True]


def test_a_dead_consoles_play_request_keeps_the_next_console_from_starting(
    robot: tuple[Hooked, int], connect: Any, monkeypatch: pytest.MonkeyPatch
) -> None:
    executor, port = robot
    first = connect(port)
    wait_until(lambda: _waiting(executor))
    assert first.claim("show") is None
    looking, go = threading.Event(), threading.Event()

    def slow() -> str:
        looking.set()
        go.wait(5.0)
        return "lo"

    monkeypatch.setattr(executor, "_music_iface", slow)
    play = threading.Thread(target=executor._play, args=("nothing_here", True))
    play.start()
    assert looking.wait(2.0)
    first.close()
    second = connect(port)
    time.sleep(0.6)
    assert not _waiting(executor) and second.claim("show") is not None
    go.set()
    play.join(5.0)
    wait_until(lambda: _waiting(executor))
    assert second.claim("show") is None


def test_the_players_shutdown_is_told_at_once(robot: tuple[Hooked, int], connect: Any) -> None:
    executor, port = robot
    lost = threading.Event()
    connect(port, on_lost=lost.set)
    wait_until(lambda: _waiting(executor))
    threading.Thread(target=executor.stop).start()
    assert lost.wait(2.0)
