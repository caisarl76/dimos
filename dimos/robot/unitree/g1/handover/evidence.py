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

# Ported from VoLoAgent vlm_orchestrator/harness/g1/loop.py at d3abce5 (Apache-2.0).

"""trial_NNN_evidence.jsonl and evidence/trial_NNN/*.jpg, as the December runner wrote them.

New here: the first line of trial_NNN_evidence.jsonl is the `trial_start` marker, written atomically by `mark`
(`loop_records.reserve_trial` calls it). Events of a trial without a marker (re-arm decisions) wait in memory
and go to the file right after the marker.
"""

import hashlib
import json
import os
from pathlib import Path
import threading
import time
from typing import Any


def _line(kind: str, wall: float | None, fields: dict[str, Any]) -> str:
    row = {"kind": kind, "at": time.monotonic(), "wall": time.time() if wall is None else wall}
    return json.dumps({**row, **fields}, default=str) + "\n"


class EvidenceLog:
    def __init__(self, session_dir: Path | str) -> None:
        self.dir = Path(session_dir)
        self._lock = threading.Lock()
        self._marked: set[int] = set()
        self._waiting: dict[int, list[str]] = {}

    def _path(self, trial: int) -> Path:
        return self.dir / f"trial_{trial:03d}_evidence.jsonl"

    def _append(self, trial: int, lines: list[str]) -> None:
        with open(self._path(trial), "a") as f:
            f.write("".join(lines))

    def event(self, trial: int, kind: str, **fields: Any) -> None:
        line = _line(kind, None, fields)
        with self._lock:
            if trial in self._marked or self._path(trial).exists():
                self._append(trial, [line])
            else:
                self._waiting.setdefault(trial, []).append(line)

    def mark(self, trial: int, wall: float) -> None:
        """Writes the trial_start line as the whole file (temporary file, fsync, rename), then the waiting events."""
        path = self._path(trial)
        tmp = path.with_name(path.name + ".tmp")
        with self._lock:
            self.dir.mkdir(parents=True, exist_ok=True)
            with open(tmp, "w") as f:
                f.write(_line("trial_start", wall, {}))
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, path)
            fd = os.open(self.dir, os.O_RDONLY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)
            self._marked.add(trial)
            self._append(trial, self._waiting.pop(trial, []))

    def flush_unmarked(self) -> None:
        """Writes the events of trials that never got a marker (a session that ended). The summary reader skips
        such files."""
        with self._lock:
            self.dir.mkdir(parents=True, exist_ok=True)
            for trial, lines in self._waiting.items():
                self._append(trial, lines)
            self._waiting.clear()

    def frame(self, trial: int, frame_id: str, jpeg: bytes) -> str:
        rel = f"evidence/trial_{trial:03d}/{hashlib.sha256(frame_id.encode()).hexdigest()}.jpg"
        (self.dir / rel).parent.mkdir(parents=True, exist_ok=True)
        (self.dir / rel).write_bytes(jpeg)
        return rel
