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

from pathlib import Path
import shutil
import tempfile

import pytest

from dimos.robot.unitree.g1.handover.loop_records import TrialWriter


@pytest.fixture(scope="session", autouse=True)
def _trial_writer_thread(tmp_path_factory):
    """TrialWriter keeps one daemon thread for the whole process; start it before the per-test thread check."""
    log: dict = {
        k: [] for k in ("wall", "t_ep", "phase", "frame", "token", "hands", "chunk_t0", "state")
    }
    TrialWriter.submit(tmp_path_factory.mktemp("warmup"), 0, log, [], {})
    assert TrialWriter.flush(10)


@pytest.fixture
def short_dir():
    """A short folder for ipc sockets (the ipc path limit is about 100 characters)."""
    path = tempfile.mkdtemp(prefix="g1h-", dir="/tmp")
    yield Path(path)
    shutil.rmtree(path, ignore_errors=True)
