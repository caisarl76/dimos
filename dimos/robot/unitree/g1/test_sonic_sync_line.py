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

"""The announcement of a sync run (sync-test/loop-plan.md 1-2) with the real executor and a stand-in
for the kit's music helper."""

from __future__ import annotations

from collections.abc import Callable, Iterator
import hashlib
import os
from pathlib import Path
import subprocess
import threading
import time
from typing import Any
import wave

import pytest

from dimos.robot.unitree.g1.sonic_test_support import wait_until
from dimos.robot.unitree.g1.test_sonic_motion_player import FakeDeploy, _make_kit
from dimos.robot.unitree.g1.test_sonic_motion_sync_executor import (
    _keep_alive,
    _new_id,
    _sync_executor,
)

LENGTH_S = 0.4


def _wav(path: Path, seconds: float = LENGTH_S, rate: int = 16000) -> None:
    with wave.open(str(path), "wb") as out:
        out.setnchannels(1)
        out.setsampwidth(2)
        out.setframerate(rate)
        out.writeframes(bytes(2 * int(rate * seconds)))


@pytest.fixture
def kit(tmp_path: Path) -> Path:
    kit = _make_kit(tmp_path)
    (kit / "lines").mkdir()
    _wav(kit / "lines" / "hello.wav")
    return kit


@pytest.fixture
def deploy() -> Iterator[FakeDeploy]:
    d = FakeDeploy()
    yield d
    d.close()


def _helpers(kit: Path) -> list[list[str]]:
    """The helper's calls so far: pid, interface, wav, offset, volume."""
    log = kit / "music.log"
    return [line.split() for line in log.read_text().splitlines()] if log.exists() else []


def _alive(pid: str) -> bool:
    try:
        return Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] != "Z"
    except OSError:
        return False


def _prepare(executor: Any, lead: float = 3.5, line: str = "hello") -> tuple[str, dict[str, Any]]:
    run_id = _new_id()
    return run_id, executor.sync_prepare(run_id, "wave", False, time.time() + lead, line)


def test_the_commit_starts_the_line_once_to_end_before_the_hold(
    kit: Path, deploy: FakeDeploy
) -> None:
    with _sync_executor(kit, deploy, lines_dir=kit / "lines") as (executor, _):
        run_id, reply = _prepare(executor)
        sha = hashlib.sha256((kit / "lines" / "hello.wav").read_bytes()).hexdigest()
        assert reply["ok"] and reply["conditions"]["line_sha256"] == sha
        time.sleep(0.2)
        assert not _helpers(kit)  # a prepared robot says nothing without the fleet's go
        for _ in range(3):  # a repeated commit is answered, not said again
            assert executor.sync_commit(run_id)["ok"]
        wait_until(lambda: bool(_helpers(kit)))
        now = time.monotonic()
        (call,) = _helpers(kit)
        assert executor._pending is not None and executor._pending.start_mono is not None
        hold = executor._pending.start_mono - executor.config.hold_s
        ends = now - float(call[3]) + LENGTH_S
        assert ends == pytest.approx(hold - 0.5, abs=0.15)
        assert Path(call[2]).name == "line.wav" and call[1] == "test0"
        _keep_alive(executor, run_id, lambda: executor._status()["state"] == "play")
        assert not _alive(call[0])  # this helper never ends by itself: ended before the dance
        executor.stop_run(run_id)
        _keep_alive(executor, run_id, lambda: executor._run is None)
    assert len(_helpers(kit)) == 1


@pytest.mark.parametrize("how", ["stop", "pause", "stop_run", "cancel", "lost", "module"])
def test_every_stop_ends_the_line(kit: Path, deploy: FakeDeploy, how: str) -> None:
    with _sync_executor(kit, deploy, lines_dir=kit / "lines") as (executor, _):
        run_id, _reply = _prepare(executor)
        executor.sync_commit(run_id)
        wait_until(lambda: bool(_helpers(kit)))
        pid = _helpers(kit)[0][0]
        assert _alive(pid)
        actions: dict[str, Callable[[], Any]] = {
            "stop": executor.stop_motion, "pause": executor.pause_motion,
            "stop_run": lambda: executor.stop_run(run_id),
            "cancel": lambda: executor.sync_cancel(run_id),
            "lost": lambda: None,  # no keepalives: the lease runs out
            "module": executor.stop,
        }  # fmt: skip
        actions[how]()
        wait_until(lambda: not _alive(pid), timeout=2.5)
        time.sleep(0.2)
        assert executor._run is None


@pytest.mark.parametrize("before", [True, False])
def test_a_stop_while_the_helper_is_being_made(
    kit: Path, deploy: FakeDeploy, monkeypatch: pytest.MonkeyPatch, before: bool
) -> None:
    """The stop comes before the process exists, or while it is there but not yet registered."""
    made: list[subprocess.Popen[bytes]] = []
    real = subprocess.Popen

    def slow(*a: Any, **kw: Any) -> Any:
        if before:
            time.sleep(0.4)
        made.append(real(*a, **kw))
        if not before:
            time.sleep(0.4)
        return made[-1]

    with _sync_executor(kit, deploy, lines_dir=kit / "lines") as (executor, _):
        run_id, _reply = _prepare(executor)
        monkeypatch.setattr(subprocess, "Popen", slow)
        commit = threading.Thread(target=executor.sync_commit, args=(run_id,))
        commit.start()
        time.sleep(0.15)
        executor.stop_motion()
        commit.join(3.0)
        assert made and executor._line_end is None
        wait_until(lambda: not _alive(str(made[0].pid)))
        assert not _helpers(kit)  # the music helper itself never ran


def test_a_helper_that_ignores_the_request_is_gone_before_the_dance(
    kit: Path, deploy: FakeDeploy
) -> None:
    helper = kit / "music_helper" / "build" / "dance_music"
    helper.write_text(
        f'#!/bin/sh\ntrap \'\' TERM\necho "$$ $*" >> "{kit / "music.log"}"\n'
        "while :; do sleep 0.1; done\n"
    )
    # As at the event, the hold is longer than _LINE_CLEAR_S.
    with _sync_executor(kit, deploy, lines_dir=kit / "lines", hold_s=1.5) as (executor, _):
        run_id, _reply = _prepare(executor, lead=4.0)
        executor.sync_commit(run_id)
        _keep_alive(executor, run_id, lambda: executor._status()["state"] == "play")
        assert not _alive(_helpers(kit)[0][0])
        executor.stop_run(run_id)
        _keep_alive(executor, run_id, lambda: executor._run is None)


@pytest.mark.parametrize("bad", ["missing", "long", "rate", "text", "no folder"])
def test_a_line_that_cannot_be_said_prepares_nothing(
    kit: Path, deploy: FakeDeploy, bad: str
) -> None:
    lines = kit / "lines"
    if bad == "long":
        _wav(lines / "bad.wav", seconds=2.5)  # the hold begins in 3 s, the start-up takes 1 s
    elif bad == "rate":
        _wav(lines / "bad.wav", rate=48000)
    elif bad == "text":
        (lines / "bad.wav").write_text("no wav")
    with _sync_executor(kit, deploy, lines_dir=None if bad == "no folder" else lines) as (ex, _):
        _run, reply = _prepare(ex, line="hello" if bad == "no folder" else "bad")
        assert not reply["ok"] and ex._pending is None
        assert not _helpers(kit)


def test_stops_and_pauses_are_counted_also_with_no_motion(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy) as (executor, _):
        assert executor._status()["stops"] == 0
        assert executor.stop_motion() == "No motion is running."
        assert executor.pause_motion() == "No motion is running."
        assert executor._local_pause() == "No motion is running."
        assert executor._status()["stops"] == 3
        run_id, reply = _prepare(executor, line="")
        assert reply["stops"] == 3 and reply["conditions"]["line_sha256"] is None
        executor.stop_run(run_id)  # the fleet's own stop is no operator stop here
        assert executor._status()["stops"] == 3


def test_the_line_leaves_no_file(kit: Path, deploy: FakeDeploy) -> None:
    with _sync_executor(kit, deploy, lines_dir=kit / "lines") as (executor, _):
        run_id, _reply = _prepare(executor)
        executor.sync_commit(run_id)
        wait_until(lambda: bool(_helpers(kit)))
        said = _helpers(kit)[0][2]
        assert os.path.exists(said)
        executor.stop_motion()
        wait_until(lambda: not os.path.exists(said))


def test_ending_the_line_makes_no_thread(
    kit: Path, deploy: FakeDeploy, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The transmit thread drops a prepared run: it must only signal."""
    with _sync_executor(kit, deploy, lines_dir=kit / "lines") as (executor, _):
        run_id, _reply = _prepare(executor)
        executor.sync_commit(run_id)
        wait_until(lambda: bool(_helpers(kit)))
        starts: list[str] = []
        real = threading.Thread.start

        def start(thread: threading.Thread) -> None:
            starts.append(thread.name)
            real(thread)

        monkeypatch.setattr(threading.Thread, "start", start)
        executor._drop_asked = (run_id, "stopped_by_request")
        wait_until(lambda: executor._pending is None)
        wait_until(lambda: not _alive(_helpers(kit)[0][0]))
        assert starts == []


def test_the_module_stop_leaves_no_helper(kit: Path, deploy: FakeDeploy) -> None:
    """Codex review: a helper that ignores the request must not outlive the module."""
    helper = kit / "music_helper" / "build" / "dance_music"
    helper.write_text(
        f'#!/bin/sh\ntrap \'\' TERM\necho "$$ $*" >> "{kit / "music.log"}"\n'
        "while :; do sleep 0.1; done\n"
    )
    with _sync_executor(kit, deploy, lines_dir=kit / "lines") as (executor, _):
        run_id, _reply = _prepare(executor)
        executor.sync_commit(run_id)
        wait_until(lambda: bool(_helpers(kit)))
        executor.stop()
        wait_until(lambda: not _alive(_helpers(kit)[0][0]), timeout=0.3)
