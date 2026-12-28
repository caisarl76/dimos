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

"""The key console process: the only sender to the SONIC deploy.

    python -m dimos.robot.unitree.g1.handover.console --session-dir DIR [--slow 4] [--countdown 60]
        [--deploy tcp://127.0.0.1:5556] [--feedback tcp://127.0.0.1:5557] [--runtime-dir DIR] [--listen-only]
        [--restart]

Run it under `console_loop.sh` in tmux; the loop passes `--restart` after an abnormal exit. One 50 Hz loop:
keys first, then deploy feedback, then relay messages; `ConsoleCore.tick`; the packets go out; the status is
published right after. Disk (send log, events, verdicts, console_state.json, manifest) and the terminal output run on
their own threads, so the stop key never waits on them.

Keys: SPACE stop, `e` engage, `a` accept the newest module session, `l` / `+` / `h` recovery (lower now, 60 s
more, hold), `s` success or `1`-`8` failure reason for the oldest reserved trial without a verdict, `q` quit (the
design's quit rule; otherwise `yes` + Enter). Ctrl-C is `q`. Exit codes: 0 quit, 2 the deploy port is in use,
3 another console holds the relay folder, 1 an error (the loop restarts the console).
"""

import argparse
from collections import deque
from collections.abc import Callable, Sequence
from functools import partial
import json
import os
from pathlib import Path
import queue
import select
import struct
import sys
import termios
import threading
import time
import tty
from typing import Any
import uuid

import numpy as np

from dimos.robot.unitree.g1.handover.console_core import Action, ConsoleCore, Feedback
from dimos.robot.unitree.g1.handover.console_parts import load_console_state, save_console_state
from dimos.robot.unitree.g1.handover.deploy_link import (
    FEEDBACK_ENDPOINT,
    REFERENCE_ENDPOINT,
    DeployLink,
    FeedbackReceiver,
    PortInUse,
)
from dimos.robot.unitree.g1.handover.loop_motion import load_ready_pose
from dimos.robot.unitree.g1.handover.manifest import write_manifest
from dimos.robot.unitree.g1.handover.planner_hold import planner_active
from dimos.robot.unitree.g1.handover.relay import (
    MODES,
    SEND_LATE_S,
    ConsoleEnd,
    ConsoleLock,
    ConsoleRunning,
    Control,
    Frame,
    Hello,
    Status,
    runtime_dir,
)

TICK_S = 0.02
FLUSH_S = 0.2
SCORE_WAIT_S = 10.0
BIND_RETRY_S = 1.0
WORD_TIMEOUT_S = 20.0
EXIT_PORT_IN_USE = 2
EXIT_LOCKED = 3
SEND_LOG = "console_send.bin"
EVENTS_LOG = "console_events.jsonl"
RESULTS = "results.jsonl"
NO_RECORD = "no record"
# verbatim lerobot eval_session.DEFAULT_FAILURE_REASONS (runner d3abce5 harness/g1/verdict.py)
FAILURE_REASONS = (
    "did not reach the object",
    "grasp failed / missed",
    "dropped the object",
    "wrong object / target",
    "collision (table, knocked over)",
    "stalled / froze",
    "safety stop (watchdog)",
    "other",
)
CORE_KEYS = " eal+h"
SCORE_KEYS = "s12345678"

# ---- send log: one fixed-size record per packet -----------------------------------------------------------------

# console run id (16 bytes, ASCII, zero padded), tick, monotonic time, seq (executed_seq, -1 none), packet kind,
# state flags, mode (index in relay.MODES), pad, token 64, hands 14, planner upper body 17, planner hands 14 (left 7,
# right 7), hold measured 17 (float32), hold feedback index (-1 none). Little endian.
RECORD = struct.Struct("<16sQdqBBBx64f14f17f14f17fq")
KIND_POSE, KIND_PLANNER, KIND_MODE_PLANNER, KIND_MODE_POSE, KIND_ENGAGE = 1, 2, 3, 4, 5
FLAG_DRIVING, FLAG_FROZEN, FLAG_RECOVERY, FLAG_RESTART, FLAG_NEW_FRAME = 1, 2, 4, 8, 16
_Z64: tuple[float, ...] = (0.0,) * 64
_Z17: tuple[float, ...] = (0.0,) * 17
_Z14: tuple[float, ...] = (0.0,) * 14


def pack_record(
    run: str, tick: int, t: float, seq: int | None, action: Action, flags: int, mode: str
) -> bytes:
    token, hands, upper, planner_hands, measured, index = _Z64, _Z14, _Z17, _Z14, _Z17, -1
    if action[0] == "pose":
        kind, token, hands = KIND_POSE, action[1], action[2]
    elif action[0] == "planner":
        hold = action[2]
        kind, upper, measured, index = (
            KIND_PLANNER,
            hold.upper_body,
            hold.measured,
            hold.feedback_index,
        )
        planner_hands = hold.left_hand + hold.right_hand
    elif action[0] == "mode":
        kind = KIND_MODE_PLANNER if action[1] else KIND_MODE_POSE
    else:
        kind = KIND_ENGAGE
    return RECORD.pack(
        run.encode()[:16],
        tick,
        t,
        -1 if seq is None else seq,
        kind,
        flags,
        MODES.index(mode),
        *token,
        *hands,
        *upper,
        *planner_hands,
        *measured,
        index,
    )


def read_send_log(path: Path | str) -> list[dict[str, Any]]:
    """The records of a send log (a cut last record is skipped)."""
    data = Path(path).read_bytes()
    out = []
    for offset in range(0, len(data) - RECORD.size + 1, RECORD.size):
        v = RECORD.unpack_from(data, offset)
        out.append(
            {
                "run": v[0].rstrip(b"\0").decode(),
                "tick": v[1],
                "t": v[2],
                "seq": v[3],
                "kind": v[4],
                "flags": v[5],
                "mode": MODES[v[6]],
                "token": np.asarray(v[7:71], np.float32),
                "hands": np.asarray(v[71:85], np.float32),
                "upper": np.asarray(v[85:102], np.float32),
                "planner_hands": np.asarray(v[102:116], np.float32),
                "measured": np.asarray(v[116:133], np.float32),
                "feedback_index": v[133],
            }
        )
    return out


# ---- disk writer thread -----------------------------------------------------------------------------------------


class DiskWriter:
    """Send log, events, console_state.json and the manifest, on one thread; files are flushed every 0.2 s."""

    def __init__(self, session_dir: Path, runtime: Path) -> None:
        self.session_dir, self.runtime = session_dir, runtime
        self._queue: queue.SimpleQueue[tuple[str, Any]] = queue.SimpleQueue()
        self._thread = threading.Thread(target=self._run, name="console-disk", daemon=True)
        self._thread.start()

    def record(self, data: bytes) -> None:
        self._queue.put(("send", data))

    def event(self, kind: str, **fields: Any) -> None:
        self._queue.put(
            ("event", {"t": time.monotonic(), "wall": time.time(), "kind": kind, **fields})
        )

    def state(self, state: dict[str, Any]) -> None:
        self._queue.put(("state", state))

    def manifest(self, settings: dict[str, Any]) -> None:
        self._queue.put(("manifest", settings))

    def close(self, timeout: float = 5.0) -> None:
        self._queue.put(("stop", None))
        self._thread.join(timeout)

    def _run(self) -> None:
        self.session_dir.mkdir(parents=True, exist_ok=True)
        with (
            open(self.session_dir / SEND_LOG, "ab") as send,
            open(self.session_dir / EVENTS_LOG, "a") as events,
        ):
            flushed = time.monotonic()
            while True:
                try:
                    kind, item = self._queue.get(
                        timeout=max(0.0, flushed + FLUSH_S - time.monotonic())
                    )
                except queue.Empty:
                    kind, item = "", None
                try:
                    if kind == "send":
                        send.write(item)
                    elif kind == "event":
                        events.write(json.dumps(item, default=str) + "\n")
                    elif kind == "state":
                        save_console_state(self.runtime, item)
                    elif kind == "manifest":
                        write_manifest(self.session_dir, "console", item)
                except OSError as exc:
                    print(f"console disk writer: {exc}", file=sys.stderr, flush=True)
                if kind == "stop" or time.monotonic() - flushed >= FLUSH_S:
                    send.flush()
                    events.flush()
                    flushed = time.monotonic()
                if kind == "stop":
                    return


# ---- scoring ----------------------------------------------------------------------------------------------------


def _reserved(session_dir: Path) -> set[int]:
    """Trials with a complete `trial_start` marker, or with trial files."""
    trials = set()
    for path in session_dir.glob("trial_*_evidence.jsonl"):
        try:
            with open(path) as f:
                first = json.loads(f.readline())
        except (OSError, ValueError):
            continue
        if isinstance(first, dict) and first.get("kind") == "trial_start":
            trials.add(int(path.name.split("_")[1]))
    for path in session_dir.glob("trial_*.npz"):
        number = path.name.split("_")[1].split(".")[0]
        if number.isdigit():
            trials.add(int(number))
    return trials


def _scored(session_dir: Path) -> set[int]:
    path = session_dir / RESULTS
    if not path.exists():
        return set()
    out = set()
    for line in path.read_text().splitlines():
        try:
            out.add(int(json.loads(line)["trial"]))
        except (ValueError, KeyError, TypeError):
            continue
    return out


def oldest_unscored(session_dir: Path) -> int | None:
    pending = _reserved(session_dir) - _scored(session_dir)
    return min(pending) if pending else None


def verdict_line(session_dir: Path, trial: int, verdict: str, reason: str) -> dict[str, Any] | None:
    """The runner's results.jsonl line (`verdict.append_verdict`), or None while the trial's files are missing."""
    base = session_dir / f"trial_{trial:03d}"
    try:
        with np.load(f"{base}.npz") as z:
            episode_end = str(z["episode_end"])
            wall_start, wall_stop = float(z["wall_start"]), float(z["wall_stop"])
            model = (str(z["model"]) if "model" in z.files else "") or None
        with np.load(f"{base}_frames.npz") as f:
            frames = len(f["offsets"]) - 1
    except (OSError, KeyError, ValueError):
        return None
    return {
        "trial": trial,
        "verdict": verdict,
        "reason": reason if verdict == "fail" else "",
        "note": "",
        "episode_end": episode_end,
        "wall_start": wall_start,
        "wall_stop": wall_stop,
        "frames": frames,
        "model": model,
    }


class Scorer:
    """One key, one verdict, for the oldest reserved trial without a verdict. Waits up to `wait_s` for the trial's
    files; then a failure is written as "no record" and a success is refused. Runs on its own thread."""

    def __init__(
        self,
        session_dir: Path,
        out: Callable[[str], None],
        wait_s: float = SCORE_WAIT_S,
        poll_s: float = 0.05,
    ) -> None:
        self.session_dir, self.out, self.wait_s, self.poll_s = session_dir, out, wait_s, poll_s
        self._queue: queue.SimpleQueue[str | None] = queue.SimpleQueue()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="console-scorer", daemon=True)
        self._thread.start()

    def score(self, key: str) -> None:
        self._queue.put(key)

    def close(self, timeout: float = 2.0) -> None:
        self._stop.set()
        self._queue.put(None)
        self._thread.join(timeout)

    def _run(self) -> None:
        while not self._stop.is_set():
            key = self._queue.get()
            if key is None:
                return
            try:
                self._score(key)
            except OSError as exc:
                self.out(f"score not written: {exc}")

    def _score(self, key: str) -> None:
        trial = oldest_unscored(self.session_dir)
        if trial is None:
            self.out(f"{key}: no reserved trial without a verdict")
            return
        verdict, reason = ("success", "") if key == "s" else ("fail", FAILURE_REASONS[int(key) - 1])
        deadline = time.monotonic() + self.wait_s
        line = verdict_line(self.session_dir, trial, verdict, reason)
        while line is None and time.monotonic() < deadline and not self._stop.is_set():
            self._stop.wait(self.poll_s)
            line = verdict_line(self.session_dir, trial, verdict, reason)
        if line is None:
            if self._stop.is_set():
                return
            if verdict == "success":
                self.out(
                    f"trial {trial}: {NO_RECORD} after {self.wait_s:g} s: only a failure (1-8)"
                )
                return
            line = {
                "trial": trial,
                "verdict": "fail",
                "reason": reason,
                "note": "",
                "episode_end": NO_RECORD,
                "wall_start": None,
                "wall_stop": None,
                "frames": 0,
                "model": None,
            }
        with open(self.session_dir / RESULTS, "a") as f:
            f.write(json.dumps(line) + "\n")
            f.flush()
            os.fsync(f.fileno())
        self.out(f"trial {trial}: {line['verdict']} {line['reason']}".rstrip())


# ---- the console --------------------------------------------------------------------------------------------------


KEY_READ = 4096  # bytes read per look: the whole input buffer of a Linux terminal


class Console:
    """One 50 Hz step at a time (`step`), or the timed loop (`run`). The I/O objects are injected for tests."""

    def __init__(
        self,
        *,
        core: ConsoleCore | None,
        link: Any,
        receiver: Any,
        relay: Any,
        writer: DiskWriter,
        scorer: Scorer | None,
        out: Callable[[str], None],
        run_id: str,
    ) -> None:
        self.core, self.link, self.receiver, self.relay = core, link, receiver, relay
        self.writer, self.scorer, self.out, self.run_id = writer, scorer, out, run_id
        self.keys: queue.SimpleQueue[str] = queue.SimpleQueue()
        self._early: deque[str] = deque()  # keys read ahead of a tick (`_space_typed`)
        self.key_fd: int | None = (
            None  # the terminal: read by the tick itself, no reader thread to schedule
        )
        self.quit = False
        self._word: str | None = None  # the word typed + Enter we wait for
        self._buffer = ""
        self._word_since = 0.0
        self._declined: str | None = None
        self._state: dict[str, Any] | None = None
        self._shown: tuple[Any, ...] | None = None
        self._executed: int | None = None
        self._listen_count = 0
        self._listen_at = 0.0

    # ---- keys ---------------------------------------------------------------------------------------------------

    def _ask(self, word: str, now: float, prompt: str) -> None:
        self._word, self._buffer, self._word_since = word, "", now
        self.out(prompt)

    def _quit_key(self, now: float) -> None:
        check = "ok" if self.core is None else self.core.quit_check(now)
        self.writer.event("quit_key", check=check)
        if check == "ok":
            self.quit = True
        elif check == "refused":
            self._ask(
                "yes", now, "quit refused: a switch is pending or the console restarted < 5.5 s ago"
            )
        else:
            self._ask("yes", now, "quit: the robot may be in POSE; type yes + Enter to quit")

    def _submit(self, now: float, line: str, words: list[str]) -> None:
        word, self._word = self._word, None
        self.writer.event("word", word=word, line=line)
        if word == "yes":
            if line != "yes":
                self.out("quit cancelled")
            elif self.core is not None and self.core.quit_check(now) == "refused":
                self.out("quit refused: a switch is pending or the console restarted < 5.5 s ago")
            else:
                self.quit = True
        else:
            words.append(line)

    def _pull(self) -> int:
        """Move what the terminal holds now to the key queue, without waiting: one read of at most `KEY_READ` bytes,
        which is all a terminal can hold (so a SPACE behind held or pasted keys is seen in the same look). An error
        that passes (the read would block, a signal) is tried again at the next look. A closed or invalid terminal
        ends the reads, and the operator has no keys any more: the stop key is put in for them and they are told.
        Returns the bytes read."""
        if self.key_fd is None:
            return 0
        try:
            if not select.select([self.key_fd], [], [], 0)[0]:
                return 0
            data = os.read(self.key_fd, KEY_READ)
        except (BlockingIOError, InterruptedError):
            return 0
        except (OSError, ValueError):
            data = b""
        if not data:
            self.key_fd = None
            self.keys.put(" ")
            self.out(
                "KEYBOARD LOST: stop key put in; no more keys are read. End with O in the SONIC terminal"
            )
        for ch in data.decode("utf-8", errors="ignore"):
            self.keys.put(ch)
        return len(data)

    def _read_keys(self, now: float) -> tuple[str, list[str]]:
        """Drain the key queue; in word mode letters go to the typed line, SPACE is always the stop key."""
        keys, words = "", list[str]()
        self._pull()
        if self.core is not None:
            wanted = self.core.wanted_word
            if wanted is None:
                self._declined = None
            elif self._word is None and self._declined != wanted:
                self._ask(wanted, now, f"type {wanted} + Enter (Esc cancels)")
        if self._word is not None and now - self._word_since > WORD_TIMEOUT_S:
            self._declined = self._word
            self._word = None
            self.out("typed word timed out")
        while True:
            try:
                ch = self._early.popleft() if self._early else self.keys.get_nowait()
            except queue.Empty:
                return keys, words
            if ch == " ":
                keys += " "
                if self._word is not None:
                    self._declined, self._word = self._word, None
                self.writer.event("key", key="SPACE")
                continue
            if self._word is not None:
                if ch in "\r\n":
                    self._submit(now, self._buffer.strip(), words)
                elif ch in "\x7f\b":
                    self._buffer = self._buffer[:-1]
                elif ch == "\x1b":
                    self._declined, self._word = self._word, None
                    self.out("cancelled")
                elif ch.isprintable():
                    self._buffer += ch
                continue
            if ch in "q\x03":
                self.writer.event("key", key="q")
                self._quit_key(now)
            elif ch in CORE_KEYS and self.core is not None:
                keys += ch
                self.writer.event("key", key=ch)
            elif ch in SCORE_KEYS and self.scorer is not None:
                self.writer.event("key", key=ch)
                self.scorer.score(ch)

    # ---- one tick -----------------------------------------------------------------------------------------------

    def step(self, now: float | None = None) -> bool:
        """One tick; False when the console should quit. `now` None (the timed loop): the clock is read here.

        The order: first the reads (they can take time), then the keys typed up to now, then the clock, then one
        step of the core. So a SPACE typed while a read was slow is in the same decision as the frame that read
        brought, and the core decides on the time after the reads: a read slower than the stall limit makes this
        tick a console stall for the core (it holds; the frame and its mode request are not executed)."""
        feedback: list[Feedback] = self.receiver.poll()
        messages: list[Hello | Control | Frame] = self.relay.recv()
        keys, words = self._read_keys(time.monotonic() if now is None else now)
        if self.quit:  # approved by the state before this tick: nothing more is executed
            return False
        decided = time.monotonic()
        if now is None:
            now = decided
        if self.core is None:
            self._listen(now, feedback, messages)
            return not self.quit
        actions = self._write(self.core.tick(now, keys, feedback, messages, words=words), decided)
        status = self.core.status()
        self.relay.publish(status)  # right after the packets
        self._log(now, actions, status)
        return not self.quit

    def _write(self, actions: list[Action], decided: float) -> list[Action]:
        """Writes this tick's packets to the deploy link, and returns the ones written. The one guard of every write
        that can move the robot (pose packet, planner hold, mode command): the link asks `go` after it has encoded
        the packet, right before its socket write. When more than `SEND_LATE_S` passed since the clock of this tick
        (`decided`), the decision is old: the write is refused, nothing more is written in this tick, and the core
        takes the whole decision back (`refused`). Before the first mode command of a switch `go` also looks at the
        keys typed since this tick's read: with a SPACE the command is refused."""
        assert self.core is not None
        why: list[float | None] = []

        def go(first_mode: bool) -> bool:
            space = (
                first_mode and self._space_typed()
            )  # the drain first: the clock is read after it
            late = time.monotonic() - decided
            if late > SEND_LATE_S:
                why.append(late)
            elif space:
                why.append(None)
            return not why

        for i, action in enumerate(actions):
            if action[0] == "pose":
                written = self.link.send_pose(action[1], action[2], partial(go, False))
            elif action[0] == "planner":
                written = self.link.send_planner(action[1], partial(go, False))
            elif action[0] == "mode":
                written = self.link.send_mode(action[1], partial(go, self.core.issuing))
            else:
                self.link.send_engage()  # the operator's key; its own confirmation rule
                written = True
            if not written:
                self.core.refused(actions[:i], why[0])
                return actions[:i]
        return actions

    def _space_typed(self) -> bool:
        """The keys typed since this tick's read, kept in order for the next tick's read. A look that filled the read
        (a terminal gives at most `KEY_READ - 1` bytes) may have a SPACE behind it: it counts as one."""
        full = self._pull() >= KEY_READ - 1
        while True:
            try:
                self._early.append(self.keys.get_nowait())
            except queue.Empty:
                return full or " " in self._early

    def _log(self, now: float, actions: list[Action], status: Status) -> None:
        assert self.core is not None
        driving, frozen, recovery, restart = self.core.flags(now)
        flags = (
            FLAG_DRIVING * driving
            + FLAG_FROZEN * frozen
            + FLAG_RECOVERY * recovery
            + FLAG_RESTART * restart
            + FLAG_NEW_FRAME * (status.executed_seq != self._executed)
        )
        self._executed = status.executed_seq
        for action in actions:
            self.writer.record(
                pack_record(
                    self.run_id, status.tick, now, status.executed_seq, action, flags, status.mode
                )
            )
        for line in self.core.events():
            self.writer.event("console", text=line)
            self.out(line)
        shown = (
            status.mode,
            status.engaged,
            status.accepted,
            status.freeze_id,
            status.recovery,
            status.fault,
            tuple(status.waiting),
        )
        if shown != self._shown:
            self._shown = shown
            self.writer.event(
                "status",
                **{
                    k: v
                    for k, v in zip(
                        (
                            "mode",
                            "engaged",
                            "accepted",
                            "freeze_id",
                            "recovery",
                            "fault",
                            "waiting",
                        ),
                        shown,
                        strict=True,
                    )
                },
            )
            self.out(
                f"[{status.mode}{' engaged' if status.engaged else ''}] session {status.accepted or '-'}"
                f" | freeze {status.freeze_id or '-'} ({status.freeze_cause or '-'})"
                f"{' | RECOVERY' if status.recovery else ''}{' | fault: ' + status.fault if status.fault else ''}"
                f"{' | waiting: ' + ', '.join(status.waiting) if status.waiting else ''}"
            )
        state = self.core.saved_state()
        if state != self._state:
            self._state = state
            self.writer.state(state)

    def _listen(self, now: float, feedback: Sequence[Feedback], messages: Sequence[Any]) -> None:
        """--listen-only: nothing is sent and no status is published; feedback and relay messages are logged."""
        self._listen_count += len(feedback)
        if feedback and now - self._listen_at >= 1.0:
            msg = feedback[-1][0]
            line = (
                f"feedback: {self._listen_count} messages, index {msg.get('index')}, "
                f"planner_reference_active {int(planner_active(msg))}"
            )
            self._listen_at, self._listen_count = now, 0
            self.writer.event("listen", text=line)
            self.out(line)
        for message in messages:
            line = f"relay: {type(message).__name__} session {message.session}" + (
                f" seq {message.seq}" if isinstance(message, Frame) else ""
            )
            self.writer.event("listen", text=line)
            self.out(line)

    def run(self) -> None:
        next_t = time.monotonic()
        while self.step():
            next_t += TICK_S
            delay = next_t - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.monotonic()


# ---- process ------------------------------------------------------------------------------------------------------


class Printer:
    """Terminal output on its own thread: a slow terminal never stalls the loop."""

    def __init__(self) -> None:
        self._queue: queue.SimpleQueue[str | None] = queue.SimpleQueue()
        self._thread = threading.Thread(target=self._run, name="console-print", daemon=True)
        self._thread.start()

    def __call__(self, line: str) -> None:
        self._queue.put(line)

    def close(self) -> None:
        self._queue.put(None)
        self._thread.join(1.0)

    def _run(self) -> None:
        while (line := self._queue.get()) is not None:
            sys.stdout.write(f"{time.strftime('%H:%M:%S')} {line}\r\n")
            sys.stdout.flush()


def _open_link(endpoint: str) -> DeployLink | None:
    """Bind the deploy port; a restarted console retries for up to 1 s (the killed one's socket may still close)."""
    link = DeployLink(endpoint)
    deadline = time.monotonic() + BIND_RETRY_S
    while True:
        try:
            link.open()
            return link
        except PortInUse:
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.1)


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(prog="python -m dimos.robot.unitree.g1.handover.console")
    parser.add_argument("--session-dir", required=True, type=Path)
    parser.add_argument("--slow", type=int, default=4)  # the user, 2026-12-21 (was 3)
    parser.add_argument("--countdown", type=float, default=60.0)
    parser.add_argument("--deploy", default=REFERENCE_ENDPOINT)
    parser.add_argument("--feedback", default=FEEDBACK_ENDPOINT)
    parser.add_argument("--runtime-dir", type=Path, default=None)
    parser.add_argument("--listen-only", action="store_true")
    parser.add_argument(
        "--restart", action="store_true", help="set by console_loop.sh after an abnormal exit"
    )
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    if args.runtime_dir is not None:
        runtime = Path(args.runtime_dir)
        runtime.mkdir(mode=0o700, parents=True, exist_ok=True)
    else:
        runtime = runtime_dir()
    lock = ConsoleLock(runtime)
    try:
        lock.acquire()
    except ConsoleRunning as exc:
        print(f"console: {exc}", file=sys.stderr, flush=True)
        return EXIT_LOCKED
    link = None
    if not args.listen_only:
        link = _open_link(args.deploy)
        if link is None:
            print(f"console: port {args.deploy} is in use", file=sys.stderr, flush=True)
            lock.release()
            return EXIT_PORT_IN_USE
    run_id = uuid.uuid4().hex[:12]
    session_dir = Path(args.session_dir).resolve()
    relay = ConsoleEnd(runtime)
    receiver = FeedbackReceiver(args.feedback)
    writer = DiskWriter(session_dir, runtime)
    printer = Printer()
    settings = {**vars(args), "run_id": run_id, "session_dir": str(session_dir)}
    writer.manifest(settings)
    writer.event("start", **{k: str(v) for k, v in settings.items()})
    core = None
    if not args.listen_only:
        core = ConsoleCore(
            console_id=run_id,
            ready=load_ready_pose(),
            slow=args.slow,
            countdown_s=args.countdown,
            restart=args.restart,
            saved_state=load_console_state(runtime),
            session_dir=str(session_dir),
        )
    scorer = None if args.listen_only else Scorer(session_dir, printer)
    console = Console(
        core=core,
        link=link,
        receiver=receiver,
        relay=relay,
        writer=writer,
        scorer=scorer,
        out=printer,
        run_id=run_id,
    )
    stdin = sys.stdin.fileno()
    saved_tty = None
    if os.isatty(stdin):
        saved_tty = termios.tcgetattr(stdin)
        tty.setcbreak(stdin)
        mode = termios.tcgetattr(stdin)
        mode[3] &= ~termios.ISIG  # Ctrl-C arrives as a key: it follows the quit rule
        termios.tcsetattr(stdin, termios.TCSANOW, mode)
    console.key_fd = stdin
    printer(
        f"console {run_id}{' (restarted)' if args.restart else ''}"
        f"{' LISTEN ONLY' if args.listen_only else ''}: session {session_dir}"
    )
    try:
        console.run()
    finally:
        if saved_tty is not None:
            termios.tcsetattr(stdin, termios.TCSADRAIN, saved_tty)
        writer.event("quit")
        if scorer is not None:
            scorer.close()
        writer.close()
        printer.close()
        receiver.close()
        relay.close()
        if link is not None:
            link.close()
        lock.release()
    return 0


if __name__ == "__main__":
    sys.exit(main())
