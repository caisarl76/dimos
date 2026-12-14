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

"""Worst-case shutdown measurement for unitree-g1-sonic-dance (workstation, fake deploy, no robot).

The dance blueprint, with SonicMotionPlayer replaced by a subclass whose sends fail from the 5th
planner command of a handback on (so the module's 3 s send-failure bound is used), as the module
tests inject it. With --no-fail the sends never fail. The subclass also appends marks (wall time,
event, fields) to --marks: its worker pid, the play start, and the row where the stop was applied.
SIGTERM shuts down as `dimos run` does (coordinator.shutdown()).

    python -m dimos.robot.unitree.g1.demo_sonic_fake_deploy --log /tmp/fake.log &
    python -m dimos.robot.unitree.g1.tool_sonic_failing_player --kit-dir KIT --marks /tmp/marks
    python -c "from dimos.porcelain.dimos import Dimos; a=Dimos.connect(); \\
        print(a.FailingSendPlayer.engage()); a.stop()"
"""

from __future__ import annotations

import argparse
import os
import signal
import time
from typing import Any

from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.robot.unitree.g1.sonic_dance_page import SonicDancePage
from dimos.robot.unitree.g1.sonic_motion_player import (
    SonicMotionPlayer,
    SonicMotionPlayerConfig,
    _Run,
    logger,
)
from dimos.robot.unitree.g1.sonic_reference import encode_command

PLANNER_COMMAND = encode_command(start=True, stop=False, planner=True)
POSE_MODE_COMMAND = encode_command(start=True, stop=False, planner=False)


class FailingSendPlayerConfig(SonicMotionPlayerConfig):
    fail_sends: bool = True
    marks: str = ""


class FailingSendPlayer(SonicMotionPlayer):
    config: FailingSendPlayerConfig

    def __init__(self, **kwargs: Any) -> None:
        self._pose_mode_seen = False
        self._planner_attempts = 0
        self._played: _Run | None = None  # the run whose play start was marked
        super().__init__(**kwargs)

    def _mark(self, text: str) -> None:
        if self.config.marks:
            with open(self.config.marks, "a") as f:
                f.write(f"{time.time():.3f} {text}\n")

    @rpc
    def start(self) -> None:
        super().start()
        self._mark(f"worker_pid {os.getpid()}")

    def _send(self, message: bytes) -> bool:
        # As the module tests' _flaky_handback(module, 5, 0): after pose mode, every send fails
        # from the 5th planner-command attempt on. Each run starts with pose-mode commands.
        if message == POSE_MODE_COMMAND:
            self._pose_mode_seen, self._planner_attempts = True, 0
        if self._pose_mode_seen and message == PLANNER_COMMAND:
            self._planner_attempts += 1
        if self.config.fail_sends and self._planner_attempts >= 5:
            if not self._send_failing:
                logger.error("Send to the SONIC deploy failed (injected by the demo)")
                self._mark(f"send_failing_from planner_attempt {self._planner_attempts}")
            self._send_failing = True
            return False
        return super()._send(message)

    def _run_tick(self, run: _Run) -> Any:
        out = super()._run_tick(run)
        if self._played is not run and run.player.state == "play":
            self._played = run
            self._mark(f"play_start row {run.player.cursor:.1f}")
        return out

    def _apply_stop(self, run: _Run) -> None:
        before, paused = run.stop_said, run.pause_done
        super()._apply_stop(run)
        if run.pause_done > paused:
            self._mark(f"pause_applied row {run.player.cursor:.1f} said {run.pause_said!r}")
        if before is None and run.stop_said is not None:
            self._mark(f"stop_applied row {run.player.cursor:.1f} said {run.stop_said!r}")


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument("--kit-dir", required=True)
    p.add_argument("--marks", default="")
    p.add_argument("--no-fail", action="store_true")
    a = p.parse_args()
    blueprint = autoconnect(
        FailingSendPlayer.blueprint(kit_dir=a.kit_dir, marks=a.marks, fail_sends=not a.no_fail),
        McpServer.blueprint(),
        SonicDancePage.blueprint(),
    )
    coordinator = ModuleCoordinator.build(blueprint)
    signal.signal(signal.SIGTERM, lambda *_: coordinator.shutdown())  # as `dimos run`
    coordinator.loop()


if __name__ == "__main__":
    main()
