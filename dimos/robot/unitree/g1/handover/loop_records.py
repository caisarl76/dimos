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

# Ported from GR00T-WholeBodyControl gear_sonic/utils/inference/loop_records.py at 6a92e49 (Apache-2.0).

"""Trial recorder for the autonomous handover loop, in the layout of lerobot a6e267c6 eval_session.py
(`_save_npz`, `write_trial`): trial_NNN.npz (50 Hz log) and trial_NNN_frames.npz (camera JPEGs).

tick/frame only append to lists; close() hands them to one background writer thread and returns at once, so the
50 Hz control loop never waits on disk. This module never writes results.jsonl (the scorer does, on the verdict).
"""

import json
import logging
import math
import os
from pathlib import Path
import queue
import re
import threading
from typing import Any

import numpy as np

from dimos.robot.unitree.g1.handover.evidence import EvidenceLog

logger = logging.getLogger(__name__)

_LOG_KEYS = ("wall", "t_ep", "phase", "frame", "token", "hands", "chunk_t0", "state")
_DTYPES = {
    "wall": np.float64,
    "t_ep": np.float64,
    "frame": np.int64,
    "token": np.float32,
    "hands": np.float32,
    "chunk_t0": np.float64,
    "state": np.float32,
}


def _save_npz(path: Path, compress: bool = True, **arrays: Any) -> None:
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "wb") as f:
        (np.savez_compressed if compress else np.savez)(f, **arrays)
    os.replace(tmp, path)  # atomic: a crash never leaves a half-written trial


def _write_trial(
    session_dir: Path, trial: int, log: dict[str, Any], frames: list[Any], extra: dict[str, Any]
) -> None:
    session_dir.mkdir(parents=True, exist_ok=True)
    wall = np.asarray(log["wall"], np.float64)
    episode = wall[np.asarray(log["phase"]) == "episode"]
    wall_start, wall_stop = (
        (float(episode[0]), float(episode[-1])) if len(episode) else (math.nan, math.nan)
    )
    n = len(wall)
    arrays: dict[str, Any] = {k: np.asarray(log[k], _DTYPES.get(k)) for k in _LOG_KEYS}
    if not n:  # an empty log would lose the column widths
        arrays["token"], arrays["hands"], arrays["state"] = (
            np.zeros((0, w), np.float32) for w in (64, 14, 28)
        )
    base = f"trial_{trial:03d}"
    _save_npz(
        session_dir / f"{base}.npz",
        **arrays,
        joint_ref=np.full((n, 31), np.nan, np.float32),
        **extra,
        wall_start=wall_start,
        wall_stop=wall_stop,
    )
    blobs = [b for _, _, b in frames]
    _save_npz(
        session_dir / f"{base}_frames.npz",
        compress=False,  # JPEG bytes are already compressed
        jpeg=np.frombuffer(b"".join(blobs), np.uint8),
        offsets=np.cumsum([0] + [len(b) for b in blobs]).astype(np.int64),
        t_recv=np.array([t for t, _, _ in frames], np.float64),
        names=np.array([nm for _, nm, _ in frames], dtype=str),
    )


class TrialWriter:
    """One lazily started daemon thread writing queued trials. A failed write is logged, kept in `errors`, and
    does not stop the thread."""

    errors: list[BaseException] = []
    _queue: "queue.Queue[Any]" = queue.Queue()
    _cond = threading.Condition()
    _outstanding = 0
    _pending: set[tuple[Path, int]] = set()
    _thread: threading.Thread | None = None

    @classmethod
    def submit(
        cls,
        session_dir: Path,
        trial: int,
        log: dict[str, Any],
        frames: list[Any],
        extra: dict[str, Any],
    ) -> None:
        with cls._cond:
            cls._outstanding += 1
            cls._pending.add((session_dir, trial))
            if cls._thread is None:
                cls._thread = threading.Thread(target=cls._run, name="trial-writer", daemon=True)
                cls._thread.start()
        cls._queue.put((session_dir, trial, log, frames, extra))

    @classmethod
    def _run(cls) -> None:
        while True:
            session_dir, trial, log, frames, extra = cls._queue.get()
            try:
                _write_trial(session_dir, trial, log, frames, extra)
                with cls._cond:
                    cls._pending.discard((session_dir, trial))
            except BaseException as e:
                logger.exception("trial %03d write to %s failed", trial, session_dir)
                cls.errors.append(e)
            with cls._cond:  # a failed trial stays pending: its number is never reused (R12)
                cls._outstanding -= 1
                cls._cond.notify_all()

    @classmethod
    def flush(cls, timeout_s: float) -> bool:
        """True once every queued write is done (or has failed), False on timeout."""
        with cls._cond:
            return cls._cond.wait_for(lambda: cls._outstanding == 0, timeout_s)


def next_trial(session_dir: Path) -> int:
    """One past the highest trial number in session_dir (either of its files) or still being written there.
    The highest, not a count: with trials 0 and 2 on disk a count gives 2 and would let trial 2 be overwritten.
    Either file: the log is written before the frames, so a write cut between them leaves the log alone."""
    session_dir = Path(session_dir).resolve()
    with (
        TrialWriter._cond
    ):  # invariant: a trial is counted by one of its files or by pending, never by neither
        done = {
            int(m[1])
            for p in session_dir.glob("trial_*.npz")  # one snapshot, taken under the lock
            if (m := re.fullmatch(r"trial_(\d+)(?:_frames)?\.npz", p.name))
        }
        queued = {t for d, t in TrialWriter._pending if d == session_dir}
        return max(done | queued, default=-1) + 1


class TrialRecorder:
    def __init__(self, session_dir: Path, trial: int, args: dict[str, Any], model: str) -> None:
        self.session_dir, self.trial, self.args, self.model = (
            Path(session_dir).resolve(),
            trial,
            args,
            model,
        )
        self._log: dict[str, list[Any]] | None = {k: [] for k in _LOG_KEYS}
        self._frames: list[tuple[float, str, bytes]] = []

    def tick(
        self,
        wall: float,
        t_ep: float,
        phase: str,
        frame: int,
        token: Any,
        hands: Any,
        chunk_t0: float,
        state28: Any,
    ) -> None:
        if self._log is None:
            raise RuntimeError(f"trial {self.trial} already closed")
        # copy the arrays: the caller may reuse its buffers
        row = (
            wall,
            t_ep,
            phase,
            frame,
            np.array(token),
            np.array(hands),
            chunk_t0,
            np.array(state28),
        )
        for k, v in zip(_LOG_KEYS, row, strict=False):
            self._log[k].append(v)

    def frame(self, t_recv: float, name: str, jpeg: bytes) -> None:
        if self._log is None:
            raise RuntimeError(f"trial {self.trial} already closed")
        self._frames.append((t_recv, name, jpeg))

    def close(self, episode_end: str) -> None:
        if self._log is None:
            raise RuntimeError(f"trial {self.trial} already closed")
        log, frames, self._log, self._frames = self._log, self._frames, None, []
        extra = {"episode_end": episode_end, "args": json.dumps(self.args), "model": self.model}
        TrialWriter.submit(self.session_dir, self.trial, log, frames, extra)


_reserve_lock = threading.Lock()
_TRIAL_FILE = re.compile(r"trial_(\d+)(?:_frames|_raw)?\.npz|trial_(\d+)_evidence\.jsonl")


def _highest_trial(session_dir: Path) -> int:
    """The highest trial number among trial files, evidence files (not their .tmp), results.jsonl rows and
    pending writes; -1 if none."""
    numbers = {
        int(m[1] or m[2])
        for p in session_dir.glob("trial_*")
        if (m := _TRIAL_FILE.fullmatch(p.name))
    }
    results = session_dir / "results.jsonl"
    if results.exists():
        for line in results.read_text().splitlines():
            try:
                numbers.add(int(json.loads(line)["trial"]))
            except (ValueError, KeyError, TypeError):  # a cut last line
                continue
    with TrialWriter._cond:
        numbers |= {t for d, t in TrialWriter._pending if d == session_dir}
    return max(numbers, default=-1)


def reserve_trial(session_dir: Path, evidence: EvidenceLog, wall: float) -> int:
    """Picks the next trial number and makes it durable with one marker: the trial_start line of
    trial_NNN_evidence.jsonl (temporary file, fsync, rename: complete or absent). Call from a worker thread."""
    session_dir = Path(session_dir).resolve()
    with _reserve_lock:
        trial = _highest_trial(session_dir) + 1
        evidence.mark(trial, wall)
    return trial


class RawRecorder:
    """trial_NNN_raw.npz for a later full replay: every feedback message and every policy request/result.
    Open from the reservation to the end of to_ready; separate from TrialRecorder, which closes at the episode end."""

    def __init__(self, session_dir: Path, trial: int) -> None:
        self.path = Path(session_dir).resolve() / f"trial_{trial:03d}_raw.npz"
        self._lock = threading.Lock()
        self._feedback: list[tuple[float, bytes]] = []
        self._policy: list[tuple[int, float, float, float, bool, Any]] = []

    def feedback(self, t: float, raw: bytes) -> None:
        with self._lock:
            self._feedback.append((t, bytes(raw)))

    def policy(
        self,
        epoch: int,
        requested_at: float,
        captured_at: float,
        received_at: float | None,
        rows: Any,
        accepted: bool,
    ) -> None:
        nan = math.nan if received_at is None else received_at
        try:
            kept = None if rows is None else np.array(rows, np.float64)
        except (
            TypeError,
            ValueError,
        ):  # an invalid result that is no array of numbers: recorded as no rows
            kept = np.empty((0, 78))
        with self._lock:
            self._policy.append((epoch, requested_at, captured_at, nan, accepted, kept))

    def close(self) -> None:
        with self._lock:
            feedback, policy = self._feedback, self._policy
            self._feedback, self._policy = [], []
        blobs = [raw for _, raw in feedback]
        kept = [p[5] for p in policy if p[5] is not None]
        counts = [0 if p[5] is None else len(p[5]) for p in policy]
        _save_npz(
            self.path,
            compress=False,
            feedback_t=np.array([t for t, _ in feedback], np.float64),
            feedback=np.frombuffer(b"".join(blobs), np.uint8),
            feedback_offsets=np.cumsum([0] + [len(b) for b in blobs]).astype(np.int64),
            policy_epoch=np.array([p[0] for p in policy], np.int64),
            policy_requested_at=np.array([p[1] for p in policy], np.float64),
            policy_captured_at=np.array([p[2] for p in policy], np.float64),
            policy_received_at=np.array([p[3] for p in policy], np.float64),
            policy_accepted=np.array([p[4] for p in policy], bool),
            policy_rows=np.concatenate(kept) if kept else np.zeros((0, 0)),
            policy_offsets=np.cumsum([0, *counts]).astype(np.int64),
        )
