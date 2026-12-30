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

"""A synthetic check of `analyze.echo_steps` (no run data). SIMULATION FIXTURE ONLY.

UV_CACHE_DIR=/mnt/data/jihun/uv-cache uv run --no-sync pytest docs/artifacts/g1_bottle_handover_sim/test_analyze.py
"""

import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from analyze import (  # type: ignore[import-not-found]
    Run,
    covered_verdict,
    echo_steps,
    echo_verdict,
    hold_rule,
)


def test_echo_rule_covers_the_planner_to_pose_pair():
    """Codex branch review 1, finding 13: a jump of the echoed token exactly at the POSE entry (the last PLANNER
    message to the first POSE message) is judged by the 0.10 rule."""
    index = [10, 11, 12, 13, 15, 16]
    active = [True, True, False, False, False, True]
    tokens = [
        [0.0] * 64,
        [0.3] * 64,  # PLANNER to PLANNER: the planner moves its own token, not judged
        [0.425] * 64,  # PLANNER to POSE: 0.125 at the POSE entry, judged
        [0.45] * 64,  # POSE to POSE, judged
        [0.9] * 64,  # an index is missing between: not judged
        [0.0] * 64,  # POSE to PLANNER (hand-back): not judged
    ]
    steps, missing, gaps, entries = echo_steps(index, active, tokens)
    assert steps == pytest.approx([0.125, 0.025]) and (missing, gaps, entries) == (0, 1, 1)
    assert echo_verdict(steps, missing, entries, True) is False  # "at most two slew steps" is false
    assert echo_verdict(*echo_steps(index[2:4], active[2:4], tokens[2:4])[:2], 0, False) is True


def test_echo_rule_is_inconclusive_without_the_entry_pair():
    """Codex branch review 2, finding 10: indices 10 PLANNER, 12 POSE, 13 POSE. The entry step (10 to 12) was not
    recorded: the verdict is inconclusive, not true. A recorded violation stays false."""
    index, active = [10, 12, 13], [True, False, False]
    tokens = [[0.0] * 64, [0.5] * 64, [0.525] * 64]
    steps, missing, gaps, entries = echo_steps(index, active, tokens)
    assert steps == pytest.approx([0.025]) and (missing, gaps, entries) == (1, 0, 0)
    assert echo_verdict(steps, missing, entries, True) is None
    assert echo_verdict([0.025, 0.125], 1, 0, True) is False
    assert echo_verdict([], 0, 0, False) is None


_SWEEP = """
import subprocess, sys, time
sys.path.insert(0, sys.argv[1])
import run_sim
assert run_sim.isolated()
bystander = subprocess.Popen(["sleep", "30"], start_new_session=True)  # in the namespace, not started by the run
leader = subprocess.Popen(
    ["sh", "-c", "sleep 30 & echo $!; sleep 0.2"], start_new_session=True, stdout=subprocess.PIPE
)
orphan = leader.stdout.readline().decode().strip()
leader.wait()
swept = [line.split()[0] for line in run_sim.sweep_namespace({leader.pid})]
print(swept == [orphan], bystander.poll() is None)
bystander.kill()
"""


def test_sweep_kills_only_what_the_run_started():
    """Codex branch review 2, suspicion (simulation cleanup): in a namespace with only `lo`, a process that the run
    did not start is left alone; an orphan of a launched program is killed. No simulation is started."""
    here = str(Path(__file__).resolve().parent)
    command = ["unshare", "--user", "--map-root-user", "--net", sys.executable, "-c", _SWEEP, here]
    env = {
        **os.environ,
        "HANDOVER_SIM_START_NETNS": os.readlink("/proc/self/ns/net"),
    }  # as `start` sets it
    done = subprocess.run(command, capture_output=True, text=True, timeout=120, env=env)
    if done.returncode != 0 and "unshare" in done.stderr:
        pytest.skip(f"no user namespace here: {done.stderr.strip()[:80]}")
    assert done.stdout.split()[-2:] == ["True", "True"], done.stderr[-400:]


def test_echo_rule_needs_the_entry_pair_when_the_window_has_a_pose_entry():
    """Codex branch review 3, finding H: the recording starts in POSE (indices 12, 13), so the entry pair is not
    there at all. A window that includes the POSE entry is inconclusive; a window chosen inside POSE is judged."""
    steps, missing, gaps, entries = echo_steps([12, 13], [False, False], [[0.5] * 64, [0.525] * 64])
    assert (missing, gaps, entries) == (0, 0, 0)
    assert echo_verdict(steps, missing, entries, entry_expected=True) is None
    assert echo_verdict(steps, missing, entries, entry_expected=False) is True
    assert (
        echo_verdict([0.125], 0, 0, entry_expected=True) is False
    )  # a recorded violation stays false


def test_motion_rule_is_inconclusive_when_the_recording_ends_before_its_deadline():
    """Codex branch review 6, finding 4: the hand-back motion rule looks until PLANNER confirmed + 5 s. A recording
    that ends before that cannot pass it: inconclusive. A full recording is judged."""
    assert covered_verdict(0.01, 12.0, 15.0, 0.1) is None
    assert covered_verdict(0.01, 15.0, 15.0, 0.1) is True
    assert covered_verdict(0.2, 15.0, 15.0, 0.1) is False
    assert covered_verdict(None, 15.0, 15.0, 0.1) is None


def test_restart_window_rules_are_inconclusive_on_a_truncated_recording():
    """Codex branch review 8, finding 6: the window ends at 16 s and the physics data ends at 11 s. The hold rules
    (pelvis, arm speed) cannot pass: inconclusive. With data until 16 s they are judged."""
    for until, verdict in ((11.0, "inconclusive"), (16.0, "true")):
        run = Run.__new__(Run)
        t = np.arange(0.0, until + 1e-9, 0.5)
        run.sim_t = run.ph_t = t
        run.arm, run.hand, run.pelvis = (
            np.zeros((len(t), 14)),
            np.zeros((len(t), 14)),
            np.full(len(t), 0.75),
        )
        rules = hold_rule(run, 10.0, 16.0, "restart window")
        assert [r["verdict"] for r in rules[:2]] == [verdict, verdict], until
