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

"""Startup manifest: the settings in force, the ready-pose hash and the source commits, one file per process."""

import hashlib
import json
from pathlib import Path
import subprocess
from typing import Any, Literal

from dimos.robot.unitree.g1.handover.loop_motion import READY_POSE_PATH

INSTALL_ROOT = Path(__file__).resolve().parents[5]
SOURCE_COMMITS = {"native": "6a92e49", "runner": "d3abce5", "deploy": "e182107"}


def code_commit() -> str:
    """`SOURCE_COMMIT` at the install root (a PC2 install has no git), else `git rev-parse HEAD`."""
    marker = INSTALL_ROOT / "SOURCE_COMMIT"
    if marker.is_file():
        return marker.read_text().strip()
    try:
        out = subprocess.run(
            ["git", "-C", str(INSTALL_ROOT), "rev-parse", "HEAD"],
            check=True,
            capture_output=True,
            text=True,
            timeout=10,
        )
    except (OSError, subprocess.SubprocessError):
        return "unknown"
    return out.stdout.strip()


def write_manifest(
    session_dir: Path, role: Literal["module", "console"], settings: dict[str, Any]
) -> Path:
    session_dir = Path(session_dir)
    session_dir.mkdir(parents=True, exist_ok=True)
    manifest = {
        "role": role,
        "settings": settings,
        "ready_pose": READY_POSE_PATH.name,
        "ready_pose_sha256": hashlib.sha256(READY_POSE_PATH.read_bytes()).hexdigest(),
        "source_commits": SOURCE_COMMITS,
        "code_commit": code_commit(),
    }
    path = session_dir / f"manifest_{role}.json"
    path.write_text(json.dumps(manifest, indent=2, default=str) + "\n")
    return path
