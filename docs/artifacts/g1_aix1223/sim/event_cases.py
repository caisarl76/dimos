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

"""Event two-robot sync, process-level offline sim (event sync plan Task 5). Run by
run-event-sync.sh inside a network namespace with only lo.

Per robot: the controller stand-in built from that robot's deploy source (222: the handover
controller sonic-telemetry-20261001 (or e182107 with SRC_222); 224: a9d20b2), an Executor process with the event
endpoint (event_executor.py). The coordinator (EventFleet) runs here, or in a child process for
the coordinator-kill case. Both robots share this host's clock, so the true start skew is known:
robot i really starts at (start sent - injected clock offset + its start error).

    event_cases.py --standin-224 B --standin-222 B --out D [--cases a,b]
"""

from __future__ import annotations

import argparse
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import pty
import shutil
import signal
import subprocess
import sys
import threading
import time
from typing import Any
import wave

import requests

import dimos
from dimos.robot.unitree.g1.demo_event_sync import Console
from dimos.robot.unitree.g1.event_sync import EventFleet
from dimos.robot.unitree.g1.sonic_show_link import SHOW_PORT

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
# 224's bad_hit (b2f795506d45) and 222's robot-checked Dex3 version (48d3a49e14a7, kit222 of the
# Dex3 dance check): same frames and rate, other arm motion; 222 plays it with closed fists.
MOTIONS = {
    "224": REPO / "dimos/robot/unitree/g1/test_data/motion_player/bad_hit.npz",
    "222": Path(os.environ.get("KIT_222", "/mnt/data/jihun/g1-dex3-dance-check/kit222"))
    / "motion/bad_hit_dex3.npz",
}
NAMES = {"224": "bad_hit", "222": "bad_hit_dex3"}
HANDS = {"224": "open", "222": "fist"}
BASE = {"224": 18600, "222": 18620}  # +0 reference, +1 feedback, +2 event, +3 local
ROBOTS = ("224", "222")
HELPER = '#!/bin/sh\necho "$(date +%s.%N) $*" >> "{log}"\nexec sleep 120\n'


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _sh(*cmd: str) -> None:
    subprocess.run(cmd, check=True, capture_output=True)


class Stack:
    def __init__(self, out: Path, standins: dict[str, Path], correct_clock: bool,
                 offsets: dict[str, float] | None = None,
                 switches: dict[str, dict[str, Any]] | None = None,
                 show: bool = False) -> None:  # fmt: skip
        self.out = out
        self.procs: dict[str, subprocess.Popen[bytes]] = {}
        self.offsets = offsets or {}
        out.mkdir(parents=True, exist_ok=True)
        pairs: dict[str, Any] = {"bad": {}}
        for robot in ROBOTS:
            d = out / robot
            kit = d / "kit"
            (kit / "motion").mkdir(parents=True)
            (kit / "music").mkdir()
            (kit / "music_helper" / "build").mkdir(parents=True)
            shutil.copy(MOTIONS[robot], kit / "motion" / f"{NAMES[robot]}.npz")
            helper = kit / "music_helper" / "build" / "dance_music"
            helper.write_text(HELPER.format(log=d / "music.log"))
            helper.chmod(0o755)
            music = None
            if robot == "224":
                wav = kit / "music" / f"{NAMES[robot]}_x1.wav"
                wav.write_bytes(b"RIFF" + bytes(64))
                music = _sha(wav)
            pairs["bad"][robot] = {"motion": NAMES[robot],
                                   "motion_sha256": _sha(kit / "motion" / f"{NAMES[robot]}.npz"),
                                   "music_sha256": music, "hand_pose": HANDS[robot]}  # fmt: skip
            sw = {**(switches or {}).get(robot, {})}
            if robot in self.offsets:
                sw["clock_offset_s"] = self.offsets[robot]
            (d / "switches.json").write_text(json.dumps(sw))
            p = BASE[robot]
            cmd = [str(standins[robot]), "--port", str(p), "--feedback-port", str(p + 1),
                   "--reserve", "46", "--log", str(d / "standin.log")]  # fmt: skip
            if robot == "222":
                cmd += ["--harness-planner-hold", "1"]
            self._spawn(f"standin_{robot}", cmd, d)
        if show:
            self._loop_pairs(pairs)
        self.pairs = out / "pairs.json"
        self.pairs.write_text(json.dumps(pairs))
        env = {**os.environ, "PYTHONPATH": str(REPO)}
        for robot in ROBOTS:
            p, d = BASE[robot], out / robot
            if show and robot == "224":
                self._show_player(d, p, env)
                continue
            cmd = [sys.executable, str(HERE / "event_executor.py"), "--kit", str(d / "kit"),
                   "--port", str(p), "--feedback-port", str(p + 1), "--event-port", str(p + 2),
                   "--local-port", str(p + 3), "--switches", str(d / "switches.json")]  # fmt: skip
            if robot == "222":  # Dex3 hands: its _dex3 motions play only with fists
                cmd += ["--hand-pose", "fist"]
            self._spawn(f"executor_{robot}", cmd, d, env)
        for robot in ROBOTS:
            if not (show and robot == "224"):
                self.wait_event(f"executor_{robot}", "engaged", 30)
        self.urls = {r: f"http://127.0.0.1:{BASE[r] + 2}" for r in ROBOTS}
        self.correct_clock = correct_clock
        self.fleet = EventFleet(urls=self.urls, pairs_file=self.pairs, correct_clock=correct_clock,
                                show_robot="224" if show else None,
                                lost_give_up_s=3.0)  # fmt: skip
        self.fleet.start()
        if show:
            self._engage_show_player(env)

    def _loop_pairs(self, pairs: dict[str, Any]) -> None:
        from dimos.robot.unitree.g1.test_sonic_motion_player import _write_motion

        d = self.out / "224"
        with wave.open(str(d / "line_bad.wav"), "wb") as w:
            w.setparams((1, 2, 16000, 0, "NONE", ""))
            w.writeframes(bytes(2 * 16000 * 3))
        pairs["bad"]["224"] |= {"line": "line_bad", "line_sha256": _sha(d / "line_bad.wav")}
        pairs["clap"] = {}
        for robot in ROBOTS:
            clap = self.out / robot / "kit" / "motion" / "clap.npz"
            _write_motion(clap)
            pairs["clap"][robot] = {"motion": "clap", "motion_sha256": _sha(clap),
                                    "music_sha256": None, "hand_pose": HANDS[robot]}  # fmt: skip

        # The closing: the show's own motion and line, played as that motion's music; 222 stands.
        show_kit = Path(os.environ.get("KIT_224", "/mnt/data/jihun/aix-1223-show-kit"))
        voice = Path(
            os.environ.get("CLOSING_WAV", "/home/jihun/aix-1223/lines/one_voice/14_closing.wav")
        )
        motion, music = (
            d / "kit" / "motion" / "closing_talk.npz",
            d / "kit" / "music" / "closing_talk_x1.wav",
        )
        shutil.copy(show_kit / "motion" / "closing_talk.npz", motion)
        shutil.copy(voice, music)
        pairs["bye"] = {"222": None, "224": {"motion": "closing_talk", "motion_sha256": _sha(motion),
                                             "music_sha256": _sha(music), "hand_pose": "open"}}  # fmt: skip

    # 224 as at the show: the real blueprint (its MCP server too) and the real show console.

    def _show_player(self, d: Path, p: int, env: dict[str, str]) -> None:
        sys.path.insert(0, str(REPO))
        from dimos.robot.unitree.g1.test_sonic_motion_player import _write_motion

        _write_motion(d / "kit" / "motion" / "wave.npz")  # the show's act: a short motion
        (d / "fake_audio.py").write_text(
            "import sys, time\n"
            f"log = open({str(d / 'voice.log')!r}, 'a', buffering=1)\n"
            "log.write(f'start {time.monotonic()}\\n'); time.sleep(2.0)\n"
            "log.write(f'end {time.monotonic()}\\n')\n"
        )
        options = {"lines-dir": d, "kit-dir": d / "kit", "reference-port": p, "event-bind": "127.0.0.1",
                   "feedback-endpoint": f"tcp://127.0.0.1:{p + 1}", "event-port": p + 2,
                   "event-allowed-ip": "127.0.0.1", "show-port": SHOW_PORT}  # fmt: skip
        cmd = [sys.executable, "-m", "dimos.cli.entry", "--viewer", "none", "run",
               "unitree-g1-sonic-dance", "--mcpserver.host=127.0.0.1",
               "--sonicdancepage.host=127.0.0.1",
               *(f"--sonicmotionplayer.{k}={v}" for k, v in options.items())]  # fmt: skip
        env["XDG_STATE_HOME"] = str(d / "state")  # not the user's run registry
        self._spawn("executor_224", cmd, d, env)

    def _engage_show_player(self, env: dict[str, str]) -> None:
        if self.wait(lambda: bool((self.status("224") or {}).get("feedback_fresh")), 60) is None:
            raise TimeoutError("224's blueprint did not start")
        code = ("from dimos.porcelain.dimos import Dimos\na = Dimos.connect()\n"
                "try:\n    print(a.SonicMotionPlayer.engage())\nfinally:\n    a.stop()")  # fmt: skip
        end = time.monotonic() + 30
        while not (self.status("224") or {}).get("approved") and time.monotonic() < end:
            subprocess.run([sys.executable, "-c", code], env=env, cwd=REPO, timeout=30,
                           capture_output=True)  # fmt: skip

    def show_console(self, name: str) -> Callable[[str], None]:
        """Start a show console on its own terminal; returns what presses a key there."""
        d = self.out / "224"
        master, slave = pty.openpty()
        cmd = [sys.executable, "-m", "dimos.robot.unitree.g1.sonic_show", "wave:line", "--no-music",
               "--sync", "--duration-s", "600", "--lines-dir", str(d),
               "--voice-command", f"{sys.executable} {d / 'fake_audio.py'}"]  # fmt: skip
        self.procs[name] = subprocess.Popen(
            cmd, stdin=slave, stdout=(d / f"{name}.out").open("wb"), stderr=subprocess.STDOUT,
            env={**os.environ, "PYTHONPATH": str(REPO), "PYTHONUNBUFFERED": "1"}, cwd=REPO,
        )  # fmt: skip
        os.close(slave)
        return lambda key: (os.write(master, key.encode()), None)[1]

    def show_text(self, name: str) -> str:
        return (self.out / "224" / f"{name}.out").read_text(errors="replace")

    def show_state(self) -> str | None:
        return ((self.status("224") or {}).get("show") or {}).get("state")

    def _spawn(self, name: str, cmd: list[str], d: Path, env: dict[str, str] | None = None) -> None:
        self.procs[name] = subprocess.Popen(
            cmd, stdout=(d / f"{name}.out").open("wb"), stderr=subprocess.STDOUT, env=env,
            cwd=REPO,
        )  # fmt: skip

    def events(self, name: str) -> list[dict[str, Any]]:
        robot = name.split("_")[-1]
        out = []
        for line in (self.out / robot / f"{name}.out").read_text(errors="replace").splitlines():
            if line.startswith("{"):
                try:
                    out.append(json.loads(line))
                except ValueError:
                    pass
        return out

    def wait_event(self, name: str, event: str, timeout: float) -> dict[str, Any]:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for e in self.events(name):
                if e.get("event") == event:
                    if event == "engaged" and not str(e.get("text", "")).startswith("Engaged"):
                        raise RuntimeError(f"{name} did not engage: {e}")
                    return e
            time.sleep(0.1)
        raise TimeoutError(f"{name}: no {event}")

    def status(self, robot: str) -> dict[str, Any] | None:
        try:
            body: dict[str, Any] = requests.get(self.urls[robot] + "/status", timeout=1.0).json()
            return body
        except Exception:
            return None

    def wait(self, cond: Callable[[], bool], timeout: float, poll: float = 0.02) -> float | None:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if cond():
                return time.monotonic() - t0
            time.sleep(poll)
        return None

    def playing(self, robot: str) -> bool:
        s = self.status(robot)
        return bool(s and s.get("state") == "play")

    def stopping(self, robot: str) -> bool:
        s = self.status(robot)
        return bool(
            s
            and (s.get("leaving") or s.get("state") in ("returning", "settle", "handback", "idle"))
        )

    def done(self, timeout: float = 25.0) -> dict[str, Any]:
        self.wait(lambda: self.fleet.event_report()["phase"] == "done", timeout, 0.1)
        return self.fleet.event_report()

    def true_skew(self, report: dict[str, Any]) -> float | None:
        starts, errors = report.get("starts_sent_wall_s") or {}, report.get("start_error_s") or {}
        if set(starts) != set(ROBOTS) or set(errors) != set(ROBOTS):
            return None
        real = {r: starts[r] - self.offsets.get(r, 0.0) + errors[r] for r in ROBOTS}
        return float(abs(real["224"] - real["222"]))

    def streamed_after(self, robot: str, t0: float) -> bool:
        for line in (self.out / robot / "standin.log").read_text(errors="replace").splitlines():
            f = line.split()
            if len(f) > 3 and float(f[0]) >= t0 and f[2] == "streamed":
                return True
        return False

    def stop_times(
        self, robots: tuple[str, ...], t0: float, timeout: float
    ) -> dict[str, float | None]:
        """Seconds from the fault at t0 until each robot is stopping, measured for all robots at
        the same time (one poller per robot), so one robot's wait does not delay another's
        (review R18). None: not stopping within `timeout` of t0."""

        def one(robot: str) -> float | None:
            while time.monotonic() - t0 < timeout:
                if self.stopping(robot):
                    return time.monotonic() - t0
                time.sleep(0.01)
            return None

        with ThreadPoolExecutor(len(robots)) as pool:
            return dict(zip(robots, pool.map(one, robots), strict=True))

    def kill(self, name: str, sig: int = signal.SIGKILL) -> None:
        self.procs[name].send_signal(sig)

    def close(self) -> None:
        self.fleet.stop()
        for name, proc in self.procs.items():
            if proc.poll() is None:
                proc.send_signal(signal.SIGTERM if name.startswith("executor") else signal.SIGKILL)
        for proc in self.procs.values():
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                proc.kill()


@contextmanager
def stack(out: Path, standins: dict[str, Path], name: str, **kw: Any) -> Any:
    d = out / name
    shutil.rmtree(d, ignore_errors=True)
    s = Stack(d, standins, **kw)
    try:
        yield s
    finally:
        s.close()


def _both_play(s: Stack) -> None:
    """Both robots in play (the start is about 6 s after the reply), or the case fails."""
    if s.wait(lambda: all(s.playing(r) for r in ROBOTS), 12.0) is None:
        raise RuntimeError(f"not both playing: {s.fleet.event_report()}")


def _play_then_stop(s: Stack, song: str = "bad", play_s: float = 1.5) -> dict[str, Any]:
    reply = s.fleet.play_song(song)
    if "starts in" not in reply:
        return {"reply": reply, "pass": False}
    if s.wait(lambda: all(s.playing(r) for r in ROBOTS), 12.0) is None:
        return {"reply": reply, "pass": False, "error": "not both playing"}
    time.sleep(play_s)
    s.fleet.stop_motion_all()
    report = s.done()
    return {"reply": reply, "report": report, "true_skew_s": s.true_skew(report)}


# ------------------------------------------------------------------ cases


def case_start_x10(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    runs = []
    with stack(out, st, "start_x10", correct_clock=False) as s:
        for _ in range(10):
            r = _play_then_stop(s)
            rep = r.get("report") or {}
            runs.append({"reply": r["reply"][:80], "results": rep.get("results"),
                         "skew_s": rep.get("skew_s"), "skew": rep.get("skew"),
                         "true_skew_s": r.get("true_skew_s")})  # fmt: skip
            time.sleep(1.0)
    ok = [x for x in runs if x["results"] == {"224": "confirmed", "222": "confirmed"}]
    true = [x["true_skew_s"] for x in runs if x["true_skew_s"] is not None]
    return {"runs": runs, "true_skew_max_s": max(true) if true else None,
            "pass": len(ok) == 10 and len(true) == 10 and max(true) <= 0.020}  # fmt: skip


def case_clock_refuse(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    with stack(out, st, "clock_refuse", correct_clock=False, offsets={"224": 0.2}) as s:
        t0 = time.monotonic()
        reply = s.fleet.play_song("bad")
        time.sleep(4.0)
        moved = any(s.streamed_after(r, t0) for r in ROBOTS)
    return {"reply": reply, "moved": moved, "pass": "Clock check failed" in reply and not moved}


def _netem(delay: str, jitter: str) -> Callable[[], None]:
    """Delay both robots' event endpoint traffic (Wi-Fi), not the PC2-local ZMQ; the undo."""
    _sh("tc", "qdisc", "add", "dev", "lo", "root", "handle", "1:", "prio", "bands", "4")
    _sh("tc", "qdisc", "add", "dev", "lo", "parent", "1:4", "handle", "40:", "netem",
        "delay", delay, jitter)  # fmt: skip
    for r in ROBOTS:
        for side in ("dport", "sport"):
            _sh("tc", "filter", "add", "dev", "lo", "parent", "1:", "protocol", "ip", "prio",
                "1", "u32", "match", "ip", side, str(BASE[r] + 2), "0xffff", "flowid", "1:4")  # fmt: skip
    return lambda: _sh("tc", "qdisc", "del", "dev", "lo", "root")


def case_clock_refuse_heavy_delay(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    """20 +- 10 ms each way: the clock estimate goes over 50 ms, so the start is refused."""
    with stack(out, st, "clock_refuse_heavy_delay", correct_clock=True,
               offsets={"224": 0.2, "222": -0.1}) as s:  # fmt: skip
        undo = _netem("20ms", "10ms")
        try:
            t0 = time.monotonic()
            reply = s.fleet.play_song("bad")
            time.sleep(4.0)
            moved = any(s.streamed_after(r, t0) for r in ROBOTS)
        finally:
            undo()
    return {"reply": reply[:200], "moved": moved,
            "pass": "Clock check failed" in reply and not moved}  # fmt: skip


def case_clock_corrected_netem(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    """5 +- 3 ms each way (a usual Wi-Fi), clocks off by +200 / -100 ms, corrected."""
    with stack(out, st, "clock_corrected_netem", correct_clock=True,
               offsets={"224": 0.2, "222": -0.1}) as s:  # fmt: skip
        undo = _netem("5ms", "3ms")
        try:
            r = _play_then_stop(s)
        finally:
            undo()
    rep = r.get("report") or {}
    true = r.get("true_skew_s")
    return {"reply": r["reply"][:200], "clock": rep.get("clock"), "skew_s": rep.get("skew_s"),
            "skew": rep.get("skew"), "true_skew_s": true, "results": rep.get("results"),
            "pass": true is not None and true <= 0.050 and rep.get("skew") != "fail"
            and rep.get("results") == {"224": "confirmed", "222": "confirmed"}}  # fmt: skip


def case_local_stop(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    with stack(out, st, "local_stop", correct_clock=False) as s:
        reply = s.fleet.play_song("bad")
        _both_play(s)
        time.sleep(1.0)
        requests.post(f"http://127.0.0.1:{BASE['222'] + 3}/stop", timeout=2)
        latency = s.wait(lambda: s.stopping("224"), 3.0)
        report = s.done()
    return {"reply": reply[:80], "propagation_s": latency, "results": report.get("results"),
            "why": report.get("why"),
            "pass": latency is not None and latency <= 1.0
            and report.get("results") == {"224": "confirmed", "222": "confirmed"}}  # fmt: skip


def _no_play(s: Stack, fault: Callable[[], None] | None, until: float) -> dict[str, Any]:
    """Start a run, inject `fault` right after the reply, and watch that neither robot ever
    reports play until `until` s after the planned start; then the stand-ins' frames."""
    t0 = time.monotonic()
    reply = s.fleet.play_song("bad")
    if "starts in" not in reply:
        return {"reply": reply, "pass": False}
    if fault is not None:
        fault()
    states: dict[str, set[str]] = {r: set() for r in ROBOTS}
    end = time.monotonic() + s.fleet.config.lead_s + until
    while time.monotonic() < end:
        for r in ROBOTS:
            states[r].add(str((s.status(r) or {}).get("state")))
        time.sleep(0.02)
    report = s.done()
    lasts = {r: (s.status(r) or {}).get("last") or {} for r in ROBOTS}
    return {"reply": reply[:80], "states": {r: sorted(v) for r, v in states.items()},
            "held": {r: s.streamed_after(r, t0) for r in ROBOTS},
            "results": report.get("results"), "why": report.get("why"),
            "end_reason": {r: x.get("end_reason") for r, x in lasts.items()},
            "confirmed": {r: x.get("confirmed") for r, x in lasts.items()},
            # start_error_s is set by a robot's first play window, also between two reads
            "played": sorted(r for r in ROBOTS if "play" in states[r]
                             or lasts[r].get("start_error_s") is not None)}  # fmt: skip


def case_release_lost_222(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    """222 holds but every release call to it fails: neither robot plays."""
    with stack(out, st, "release_lost_222", correct_clock=False,
               switches={"222": {"drop_release": True}}) as s:  # fmt: skip
        r = _no_play(s, None, 2.0)
    r["pass"] = bool(r.get("played") == [] and r["held"]["224"] and r["confirmed"]["224"])
    return r


def case_not_ready_at_hold_222(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    """222's deploy dies after the commit: 222 drops out at its hold; 224, alone, never plays."""
    with stack(out, st, "not_ready_at_hold_222", correct_clock=False) as s:
        r = _no_play(s, lambda: s.kill("standin_222"), 2.0)
    r["pass"] = bool(r.get("played") == [] and r["confirmed"]["224"])
    return r


def case_coordinator_stalls_before_release(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    """The coordinator's judgement fails after the commits (the polls go on for 0.3 s): no
    release, then no lease. Neither robot plays."""

    def broken(now: float) -> None:
        raise RuntimeError("coordinator broken (injected)")

    with stack(out, st, "coordinator_stalls_before_release", correct_clock=False) as s:
        good = s.fleet._coordinate_once

        def fault() -> None:
            s.wait(lambda: any((s.status(r) or {}).get("state") == "hold" for r in ROBOTS), 8.0)
            s.fleet._coordinate_once = broken
            s.wait(lambda: all((s.status(r) or {}).get("state") == "idle" for r in ROBOTS), 8.0)
            s.fleet._coordinate_once = good

        r = _no_play(s, fault, 0.5)
    r["pass"] = bool(r.get("played") == [] and all(r["confirmed"].values()))
    return r


def case_prepare_fail(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    with stack(out, st, "prepare_fail", correct_clock=False) as s:
        (s.out / "222" / "kit" / "motion" / "bad_hit_dex3.npz").unlink()
        t0 = time.monotonic()
        reply = s.fleet.play_song("bad")
        time.sleep(5.0)
        moved = any(s.streamed_after(r, t0) for r in ROBOTS)
        idle = all((s.status(r) or {}).get("state") == "idle" for r in ROBOTS)
    return {"reply": reply[:200], "moved": moved,
            "pass": "Nothing started" in reply and not moved and idle}  # fmt: skip


def case_commit_fail(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    with stack(out, st, "commit_fail", correct_clock=False,
               switches={"222": {"drop_commit": True}}) as s:  # fmt: skip
        t0 = time.monotonic()
        reply = s.fleet.play_song("bad")
        time.sleep(6.0)
        moved = any(s.streamed_after(r, t0) for r in ROBOTS)
    return {"reply": reply[:200], "moved": moved, "pass": "Commit failed" in reply and not moved}


def case_coordinator_kill(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    with stack(out, st, "coordinator_kill", correct_clock=False) as s:
        s.fleet.stop()  # the run comes from a child coordinator instead
        code = (
            "import sys, time\n"
            "from pathlib import Path\n"
            "from dimos.robot.unitree.g1.event_sync import EventFleet\n"
            f"f = EventFleet(urls={s.urls!r}, pairs_file=Path({str(s.pairs)!r}), show_robot=None,"
            ")\n"
            "f.start(); print(f.play_song('bad'), flush=True); time.sleep(600)\n"
        )
        child = subprocess.Popen([sys.executable, "-c", code], cwd=REPO,
                                 env={**os.environ, "PYTHONPATH": str(REPO)},
                                 stdout=(s.out / "coordinator.out").open("wb"),
                                 stderr=subprocess.STDOUT)  # fmt: skip
        try:
            both = s.wait(lambda: all(s.playing(r) for r in ROBOTS), 15.0)
            time.sleep(1.0)
            t0 = time.monotonic()
            child.kill()
            stops = s.stop_times(ROBOTS, t0, 4.0)
            s.wait(lambda: all((s.status(r) or {}).get("state") == "idle" for r in ROBOTS), 15.0)
            lasts = {r: (s.status(r) or {}).get("last") for r in ROBOTS}
        finally:
            child.kill()
            child.wait()
    ok = both is not None and all(v is not None and v <= 2.0 for v in stops.values())
    confirmed = all(isinstance(v, dict) and v.get("confirmed") for v in lasts.values())
    return {"stop_after_kill_s": stops, "lasts": lasts, "t0": t0, "pass": ok and confirmed}


def case_wifi_cut_222(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    with stack(out, st, "wifi_cut_222", correct_clock=False) as s:
        s.fleet.play_song("bad")
        _both_play(s)
        time.sleep(1.0)
        port = str(BASE["222"] + 2)
        rules = [["INPUT", "-p", "tcp", "--dport", port], ["INPUT", "-p", "tcp", "--sport", port]]
        t0 = time.monotonic()
        for rule in rules:
            _sh("iptables", "-I", *rule, "-j", "DROP")
        stop224 = s.stop_times(("224",), t0, 3.0)["224"]
        time.sleep(max(0.0, 1.5 - (time.monotonic() - t0)))
        for rule in rules:
            _sh("iptables", "-D", *rule, "-j", "DROP")
        report = s.done(30.0)
        last222 = (s.status("222") or {}).get("last") or {}
    return {"stop_224_s": stop224, "results": report.get("results"), "why": report.get("why"),
            "end_222": last222.get("end_reason"),
            "pass": stop224 is not None and stop224 <= 1.5
            and last222.get("end_reason") not in (None, "completed")}  # fmt: skip


def case_executor_kill_222(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    with stack(out, st, "executor_kill_222", correct_clock=False) as s:
        s.fleet.play_song("bad")
        _both_play(s)
        time.sleep(1.0)
        t0 = time.monotonic()
        s.kill("executor_222")
        stop224 = s.stop_times(("224",), t0, 3.0)["224"]
        report = s.done(30.0)
    return {"stop_224_s": stop224, "results": report.get("results"),
            "pass": stop224 is not None and stop224 <= 1.5
            and (report.get("results") or {}).get("222") == "unknown"
            and (report.get("results") or {}).get("224") == "confirmed"}  # fmt: skip


def case_pose_input_lost_222(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    """222's pose input fails in the play (commands and feedback go on): its reference frame
    stops following the windows. 222 leaves by the play check; the fleet stops 224 (review
    Codex 12/18). The stand-in fakes only the feedback of that fault (SIGUSR1)."""
    with stack(out, st, "pose_input_lost_222", correct_clock=False) as s:
        s.fleet.play_song("bad")
        _both_play(s)
        time.sleep(1.0)
        t0 = time.monotonic()
        s.kill("standin_222", signal.SIGUSR1)
        stops = s.stop_times(ROBOTS, t0, 5.0)
        report = s.done(30.0)
    ends = report.get("end_reasons") or {}
    return {"stop_s": stops, "results": report.get("results"), "end_reasons": ends,
            "pass": stops["222"] is not None and stops["222"] <= 2.0
            and stops["224"] is not None and stops["224"] - stops["222"] <= 0.5
            and ends.get("222") == "reference_not_followed"}  # fmt: skip


def case_deploy_kill_222(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    with stack(out, st, "deploy_kill_222", correct_clock=False) as s:
        s.fleet.play_song("bad")
        _both_play(s)
        time.sleep(1.0)
        t0 = time.monotonic()
        s.kill("standin_222")
        stops = s.stop_times(ROBOTS, t0, 10.0)
        report = s.done(40.0)
        again = s.fleet.play_song("bad")
    res = report.get("results") or {}
    stop224 = stops["224"]
    return {"stop_s": stops, "results": res, "end_reasons": report.get("end_reasons"),
            "next_start": again[:200],
            # Review R19: the other robot must stop too (the user's rule), within 1.5 s.
            "pass": stop224 is not None and stop224 <= 1.5
            and res.get("222") in ("failed", "unknown") and res.get("224") == "confirmed"
            and "Nothing started" in again}  # fmt: skip


def case_show_224(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    """The whole show order with 224's real blueprint and show console: the show, w, the
    two-robot dance from the workstation, p at 224, s; then a console killed during its line."""
    got: dict[str, Any] = {}
    with stack(out, st, "show_224", correct_clock=False, show=True) as s:
        voice = s.out / "224" / "voice.log"
        lines = lambda what: voice.read_text().count(what) if voice.exists() else 0  # noqa: E731
        waiting = lambda: s.show_state() == "SHOW_WAITING"  # noqa: E731
        key = s.show_console("console_a")
        got["ready"] = s.wait(waiting, 20) is not None
        key("s")
        got["line"] = s.wait(lambda: lines("start") == 1, 5) is not None
        got["start_in_the_line"] = s.fleet.play_song("bad")
        s.wait(lambda: s.playing("224"), 10)
        got["start_in_the_show_dance"] = s.fleet.play_song("bad")
        key("w")
        got["waiting_after_w"] = s.wait(waiting, 15) is not None
        got["idle_then"] = (s.status("224") or {}).get("state")
        time.sleep(0.5)  # the console's own thread says it
        got["ready_said"] = s.show_text("console_a").count("READY for the two-robot dance")
        before = lines("start")
        got["start"] = s.fleet.play_song("bad")
        for k in ("s", "e", "8"):  # in the reservation, the hold and the play
            key(k)
            time.sleep(0.7)
        _both_play(s)
        for k in ("s", "e", "8"):
            key(k)
            time.sleep(0.5)
        got["lines_in_the_sync_dance"] = lines("start") - before
        t0 = time.monotonic()
        key("p")
        got["stopping_after_p_s"] = s.stop_times(ROBOTS, t0, 5.0)
        got["report"] = s.done()
        time.sleep(3.0)
        got["lines_before_s"] = lines("start") - before
        got["state_before_s"] = s.show_state()
        key("s")
        got["show_goes_on"] = s.wait(lambda: lines("start") == before + 1, 5) is not None
        # The console dies while its line is heard; a new one is started at once.
        s.kill("console_a")
        s.show_console("console_b")
        got["b_ready_after_line_end"] = s.wait(waiting, 20) is not None and lines("end") == lines(
            "start"
        )
        s.kill("console_b")
        time.sleep(0.5)
        got["start_without_a_console"] = s.fleet.play_song("bad")
        text = s.show_text("console_a")
        got["refusals_said"] = text.count("a two-robot dance is prepared or runs")
        got["sync_result_in_console"] = "bad_hit" in text
    stops = got["stopping_after_p_s"]
    got["pass"] = bool(
        all(got[k] for k in ("ready", "line", "waiting_after_w", "show_goes_on",
                             "b_ready_after_line_end"))
        and "starts in" in got["start"] and got["idle_then"] == "idle"
        and all(got[k].endswith("Nothing started.")
                for k in ("start_in_the_line", "start_in_the_show_dance", "start_without_a_console"))
        and got["lines_in_the_sync_dance"] == got["lines_before_s"] == 0
        and got["ready_said"] == 2  # at the start and after w
        and got["state_before_s"] == "SHOW_WAITING"
        and all(v is not None and v < 1.0 for v in stops.values())
        and got["refusals_said"] >= 4 and not got["sync_result_in_console"]
    )  # fmt: skip
    return got


def case_loop(out: Path, st: dict[str, Path]) -> dict[str, Any]:
    """The two-robot show with 224's real blueprint and show console, once: line, dance, applause,
    224's closing, the end. Then again, with i at 224 between two acts, when nothing runs."""
    got: dict[str, Any] = {}
    with stack(out, st, "loop", correct_clock=False, show=True) as s:
        key = s.show_console("console_a")
        s.wait(lambda: s.show_state() == "SHOW_WAITING", 20)
        said: list[tuple[float, str]] = []
        console = Console(
            s.fleet, lambda x: said.append((time.monotonic(), x)), ["bad"], "clap", "bye"
        )
        sound = s.out / "224" / "music.log"
        sounds = lambda: sound.read_text().splitlines() if sound.exists() else []  # noqa: E731
        s.wait(lambda: s.fleet.stop_counts() is not None, 5)
        t0 = time.monotonic()
        marks: list[tuple[float, str, str, str]] = []

        def watch() -> None:
            old = ""
            while console.loop is not None and time.monotonic() - t0 < 220:
                a, b = s.status("224") or {}, s.status("222") or {}
                new = f"{a.get('state')} {a.get('name')} {b.get('state')} {b.get('name')}"
                if new != old:
                    marks.append((round(time.monotonic() - t0, 2), *new.split(" ", 2)))
                    old = new
                time.sleep(0.05)

        threading.Thread(target=watch, daemon=True).start()
        console.key("l")
        # line and music, applause (quiet), the closing's voice; then nothing by itself
        got["show_over"] = s.wait(lambda: not console.loop.going(), 110, 0.05) is not None  # type: ignore[union-attr]
        got["last_said"] = said[-1][1]
        time.sleep(3.0)
        got["sounds_once"] = len(sounds())
        console.key("l")
        got["second_dance"] = s.wait(lambda: len(sounds()) >= 5, 40, 0.05) is not None
        got["sounds"] = [f"{x.split()[2].rsplit('/', 1)[-1]} {x.split()[3]}" for x in sounds()]
        s.wait(lambda: s.fleet.event_report()["phase"] == "done", 60, 0.01)
        key("i")  # 224's console, in the gap before the applause
        got["loop_waits"] = s.wait(lambda: not console.loop.going(), 15) is not None  # type: ignore[union-attr]
        time.sleep(3.0)
        got["idle_after_i"] = [(s.status(r) or {}).get("state") for r in ROBOTS]
        got["222_sounds"] = (s.out / "222" / "music.log").exists()
        got["marks"] = marks
        got["said"] = [(round(t - t0, 2), x) for t, x in said]
        console.close()
    got["pass"] = bool(
        got["show_over"] and "THE SHOW IS OVER" in got["last_said"] and got["sounds_once"] == 3
        and got["second_dance"] and got["loop_waits"] and got["idle_after_i"] == ["idle", "idle"]
        and not got["222_sounds"]
        and [x.split()[0] for x in got["sounds"][:5]]
        == ["line.wav", "music.wav", "music.wav", "line.wav", "music.wav"]
        and any("pressed at the robot" in x for _, x in got["said"])
    )  # fmt: skip
    return got


CASES = {
    "loop": case_loop,
    "show_224": case_show_224,
    "start_x10": case_start_x10,
    "clock_refuse": case_clock_refuse,
    "clock_corrected_netem": case_clock_corrected_netem,
    "clock_refuse_heavy_delay": case_clock_refuse_heavy_delay,
    "local_stop": case_local_stop,
    "prepare_fail": case_prepare_fail,
    "commit_fail": case_commit_fail,
    "coordinator_kill": case_coordinator_kill,
    "wifi_cut_222": case_wifi_cut_222,
    "executor_kill_222": case_executor_kill_222,
    "deploy_kill_222": case_deploy_kill_222,
    "pose_input_lost_222": case_pose_input_lost_222,
    "release_lost_222": case_release_lost_222,
    "not_ready_at_hold_222": case_not_ready_at_hold_222,
    "coordinator_stalls_before_release": case_coordinator_stalls_before_release,
}


def main() -> None:
    a = argparse.ArgumentParser()
    a.add_argument("--standin-224", type=Path, required=True)
    a.add_argument("--standin-222", type=Path, required=True)
    a.add_argument("--out", type=Path, required=True)
    a.add_argument("--cases", default="")
    args = a.parse_args()
    code = Path(dimos.__file__).resolve().parent.parent
    if code != REPO:  # review R16
        raise SystemExit(f"importing dimos from {code}, not this checkout {REPO}")
    st = {"224": args.standin_224, "222": args.standin_222}
    args.out.mkdir(parents=True, exist_ok=True)
    path = args.out / "results.json"
    results: dict[str, Any] = json.loads(path.read_text()) if args.cases and path.exists() else {}
    for name, case in CASES.items():
        if args.cases and name not in args.cases.split(","):
            continue
        try:
            results[name] = case(args.out, st)
        except Exception as error:
            results[name] = {"pass": False, "error": f"{type(error).__name__}: {error}"}
        print(f"{name}: {'PASS' if results[name].get('pass') else 'FAIL'}", flush=True)
        path.write_text(json.dumps(results, indent=2, default=str) + "\n")


if __name__ == "__main__":
    main()
