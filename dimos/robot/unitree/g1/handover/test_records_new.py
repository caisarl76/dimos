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

import hashlib
import itertools
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from dimos.robot.unitree.g1.handover import manifest
from dimos.robot.unitree.g1.handover.evidence import EvidenceLog
from dimos.robot.unitree.g1.handover.loop_records import RawRecorder, TrialWriter, reserve_trial
from dimos.robot.unitree.g1.handover.test_loop_control import Rig

SUMMARY = Path("/home/jihun/aix-1223/222-bottle/summarize_session.py")


def _lines(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def test_reserve_counts_evidence_files_and_verdicts(tmp_path):
    ev = EvidenceLog(tmp_path)
    assert reserve_trial(tmp_path, ev, 1.0) == 0
    assert reserve_trial(tmp_path, ev, 2.0) == 1
    (tmp_path / "trial_004_evidence.jsonl").write_text(
        "{}\n"
    )  # an evidence file from another process
    assert reserve_trial(tmp_path, ev, 3.0) == 5
    (tmp_path / "results.jsonl").write_text(json.dumps({"trial": 8}) + "\n{cut")  # a cut last line
    assert reserve_trial(tmp_path, ev, 4.0) == 9
    (tmp_path / "trial_011_raw.npz").write_bytes(b"")
    assert reserve_trial(tmp_path, ev, 5.0) == 12


def test_reserve_counts_pending_writes(tmp_path, monkeypatch):
    monkeypatch.setattr(TrialWriter, "_pending", {(tmp_path.resolve(), 6)})
    assert reserve_trial(tmp_path, EvidenceLog(tmp_path), 1.0) == 7


def test_marker_is_atomic(tmp_path, monkeypatch):
    ev = EvidenceLog(tmp_path)

    def crash(*a, **k):
        raise OSError("crash before the rename")

    with monkeypatch.context() as m:
        m.setattr(os, "replace", crash)
        with pytest.raises(OSError):
            reserve_trial(tmp_path, ev, 1.0)
    assert [p.name for p in tmp_path.iterdir()] == ["trial_000_evidence.jsonl.tmp"]
    assert reserve_trial(tmp_path, ev, 2.0) == 0  # the number is free
    assert not list(tmp_path.glob("*.tmp"))
    assert [row["kind"] for row in _lines(tmp_path / "trial_000_evidence.jsonl")] == ["trial_start"]


def test_pretrial_evidence_written_after_marker(tmp_path):
    ev = EvidenceLog(tmp_path)
    ev.event(0, "rearm_begin", step="bottle")
    ev.event(0, "rearm_decision", outcome="yes")
    assert not (tmp_path / "trial_000_evidence.jsonl").exists()
    assert reserve_trial(tmp_path, ev, 5.0) == 0
    rows = _lines(tmp_path / "trial_000_evidence.jsonl")
    assert [r["kind"] for r in rows] == ["trial_start", "rearm_begin", "rearm_decision"]
    assert rows[0]["wall"] == 5.0
    ev.event(0, "trial_end", reason="x")
    assert _lines(tmp_path / "trial_000_evidence.jsonl")[-1]["kind"] == "trial_end"


def test_reserved_number_not_reused_after_crash(tmp_path):
    for i in range(3):
        reserve_trial(tmp_path, EvidenceLog(tmp_path), float(i))
    assert (
        reserve_trial(tmp_path, EvidenceLog(tmp_path), 9.0) == 3
    )  # a new process: fresh EvidenceLog
    assert reserve_trial(tmp_path, EvidenceLog(tmp_path), 9.0) == 4


def test_controller_trial_accepts_reserved_number(tmp_path):
    for i in (0, 1):
        (tmp_path / f"trial_{i:03d}.npz").write_bytes(b"")
    n = reserve_trial(tmp_path, EvidenceLog(tmp_path), 1.0)
    assert n == 2
    rig = Rig().ready()
    rig.loop.trial(n, str(tmp_path), rig.now)
    assert rig.loop.stage == "hold_rest"
    rig.loop.freeze("operator stop", rig.now)
    assert TrialWriter.flush(10)


def _raw_fill(rec):
    rec.feedback(1.0, b"abc")
    rec.feedback(1.02, b"")
    rec.feedback(1.04, b"\x00\xff")
    rec.policy(100, 1.0, 0.99, 1.1, np.arange(6.0).reshape(2, 3), True)
    rec.policy(101, 1.4, 1.39, None, None, False)
    rec.policy(102, 1.8, 1.79, 1.9, np.ones((1, 3)), False)


def test_raw_file_round_trip(tmp_path):
    rec = RawRecorder(tmp_path, 3)
    _raw_fill(rec)
    rec.close()
    z = np.load(tmp_path / "trial_003_raw.npz")
    assert set(z.files) == {
        "feedback_t", "feedback", "feedback_offsets", "policy_epoch", "policy_requested_at",
        "policy_captured_at", "policy_received_at", "policy_accepted", "policy_rows", "policy_offsets",
    }  # fmt: skip
    raw, off = z["feedback"].tobytes(), z["feedback_offsets"]
    assert z["feedback"].dtype == np.uint8
    assert [raw[a:b] for a, b in itertools.pairwise(off)] == [b"abc", b"", b"\x00\xff"]
    assert z["feedback_t"].tolist() == [1.0, 1.02, 1.04]
    assert z["policy_epoch"].tolist() == [100, 101, 102]
    assert z["policy_accepted"].tolist() == [True, False, False]
    assert np.isnan(z["policy_received_at"][1]) and z["policy_received_at"][2] == 1.9
    assert z["policy_offsets"].tolist() == [0, 2, 2, 3]
    assert z["policy_rows"].shape == (3, 3) and z["policy_rows"][1].tolist() == [3.0, 4.0, 5.0]
    assert not list(tmp_path.glob("*.tmp"))


def test_raw_recorder_covers_await_take(tmp_path):
    """The raw recorder stays open past the episode end that closes the TrialRecorder, up to the end of to_ready."""
    n = reserve_trial(tmp_path, EvidenceLog(tmp_path), 1.0)
    raw = RawRecorder(tmp_path, n)
    rig = Rig().ready()
    rig.loop.trial(n, str(tmp_path), rig.now)
    rig.until("episode")
    rig.rows = lambda epoch: None
    seen = []
    while rig.loop.stage != "await_take":
        rig.step()
        raw.feedback(rig.now, b"f")
        seen.append(rig.loop.stage)
    assert "episode" in seen
    ended = len(seen)
    rig.step(10)
    for _ in range(
        10
    ):  # await_take: the episode recorder is closed, the raw one still takes messages
        raw.feedback(rig.now, b"g")
    rig.loop.to_ready(rig.now)
    rig.until("ready")
    raw.close()
    z = np.load(tmp_path / f"trial_{n:03d}_raw.npz")
    assert len(z["feedback_t"]) == ended + 10
    assert TrialWriter.flush(10)


def test_manifest_reads_source_commit_without_git(tmp_path, monkeypatch):
    root = tmp_path / "install"
    root.mkdir()
    (root / "SOURCE_COMMIT").write_text("abc1234\n")
    monkeypatch.setattr(manifest, "INSTALL_ROOT", root)

    def no_git(*a, **k):
        raise AssertionError("git must not run")

    monkeypatch.setattr(subprocess, "run", no_git)
    path = manifest.write_manifest(tmp_path / "s", "console", {"fps": 50})
    data = json.loads(path.read_text())
    assert path.name == "manifest_console.json"
    assert data["code_commit"] == "abc1234" and data["settings"] == {"fps": 50}
    assert data["ready_pose_sha256"] == (
        "f5312f385ecbe4ec4679f40d08c9f6d631c691cba89fe398dece542b4ea640ee"
    )
    assert data["source_commits"] == {"native": "6a92e49", "runner": "d3abce5", "deploy": "e182107"}
    assert (
        hashlib.sha256(manifest.READY_POSE_PATH.read_bytes()).hexdigest()
        == data["ready_pose_sha256"]
    )


def test_manifest_falls_back_to_git(tmp_path):
    assert len(manifest.code_commit()) >= 7
    assert manifest.write_manifest(tmp_path, "module", {}).name == "manifest_module.json"


def test_evidence_file_names_match_runner(tmp_path):
    ev = EvidenceLog(tmp_path)
    rel = ev.frame(7, "bd1f:1796711808.4093554", b"\xff\xd8jpeg")
    digest = hashlib.sha256(b"bd1f:1796711808.4093554").hexdigest()
    assert rel == f"evidence/trial_007/{digest}.jpg"
    assert (tmp_path / rel).read_bytes() == b"\xff\xd8jpeg"
    reserve_trial(tmp_path, ev, 1.0)
    ev.event(0, "gate", prompt="p")
    row = _lines(tmp_path / "trial_000_evidence.jsonl")[1]
    assert list(row) == ["kind", "at", "wall", "prompt"]
    ev.event(9, "session_end", cause="x")
    ev.flush_unmarked()
    assert _lines(tmp_path / "trial_009_evidence.jsonl")[0]["kind"] == "session_end"


@pytest.mark.skipif(not SUMMARY.exists(), reason="summarize_session.py missing")
def test_summary_reader_reads_trial(tmp_path):
    ev = EvidenceLog(tmp_path)
    ev.event(0, "rearm_decision", outcome="yes", frame_id="x:100.0")
    assert reserve_trial(tmp_path, ev, 101.0) == 0
    ev.event(0, "trial_end", reason="handover complete")
    ev.event(0, "taken_confirmed", by="torque")
    assert reserve_trial(tmp_path, ev, 130.0) == 1  # only the reservation
    ev.event(2, "rearm_begin", step="bottle")  # waiting, never written: no marker
    (tmp_path / "trial_002_evidence.jsonl.tmp").write_text("x")  # a crash leftover
    rows = [
        {"trial": 0, "verdict": "success", "reason": "", "wall_start": 102.0, "wall_stop": 110.0},
        {"trial": 1, "verdict": "failure", "reason": "no record"},
    ]
    (tmp_path / "results.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    out = subprocess.run(
        [sys.executable, "-I", str(SUMMARY), str(tmp_path)], capture_output=True, text=True
    )
    assert out.returncode == 0, out.stderr
    table = [line for line in out.stdout.splitlines() if line.startswith("| ")]
    assert any(line.startswith("| 0 | success") for line in table), out.stdout
    assert any(line.startswith("| 1 | failure (no record)") for line in table), out.stdout
