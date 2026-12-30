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

"""The simulation harness only signals a fleet worker of its own stack (C4 review R1)."""

from __future__ import annotations

from pathlib import Path

import pytest

from dimos.robot.unitree.g1.demo_fleet_dance_sim import DeployLog, select_fleet_pid

SINCE = 1000.0


def test_the_one_worker_of_this_stack_is_picked() -> None:
    assert select_fleet_pid([42], {42: 1001.0, 43: 1001.0}, SINCE) == 42


def test_a_pid_from_another_run_is_never_picked() -> None:
    """An old log line names a live pid that is not in this stack's workstation tree."""
    with pytest.raises(LookupError):
        select_fleet_pid([7], {42: 1001.0}, SINCE)


def test_a_reused_pid_that_started_before_the_stack_is_never_picked() -> None:
    with pytest.raises(LookupError):
        select_fleet_pid([42], {42: 999.0}, SINCE)


def test_two_candidates_are_refused() -> None:
    with pytest.raises(LookupError, match=r"\[42, 43\]"):
        select_fleet_pid([42, 43], {42: 1001.0, 43: 1002.0}, SINCE)


def test_first_play_window_is_the_hold_end_not_the_first_pose_change(tmp_path: Path) -> None:
    """C4 review R3: the play window that still holds the start pose is the first play."""
    log = tmp_path / "deploy.log"
    lines = [f"{10.0 + 0.02 * f:.6f} pose frame={500 + f} j0_sum=1.5880" for f in range(101)]
    lines.append(f"{10.0 + 0.02 * 101:.6f} pose frame=601 j0_sum=1.5881")
    log.write_text("\n".join(lines) + "\n")
    deploy = DeployLog(log)
    assert deploy.first_play_window(0.0) == pytest.approx(12.0)  # frame 600
    assert deploy.first_pose_change(0.0) == pytest.approx(12.02)  # frame 601
