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

"""Toy modules for test_fleet_rpc_reach.py: one workstation module that calls the module of one
type in each robot namespace (fleet motion design 6.1, step P0.5).

The way: one optional Spec slot per robot on the workstation module, each remapped by the
blueprint to that robot's instance name (`g1_<id>/echo`). The coordinator then injects a
cross-Host proxy per slot, and owns its lifetime.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import threading
import time
from typing import Any, Protocol

from dimos.agents.annotation import skill
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.spec.utils import Spec

SLOTS = 2


class EchoConfig(ModuleConfig):
    namespace: str = ""
    marker_dir: str = ""


class Echo(Module):
    """Stands in for a robot's hosted module."""

    config: EchoConfig

    def _mark(self, name: str, text: str = "") -> None:
        (Path(self.config.marker_dir) / f"{self.config.namespace}.{name}").write_text(text)

    @rpc
    def start(self) -> None:
        super().start()
        self._mark("pid", str(os.getpid()))

    @rpc
    def who(self) -> str:
        return self.config.namespace

    @rpc
    def tag(self, token: str) -> str:
        """Answers with the caller's own token, so a reply can be matched to its request."""
        return f"tag:{self.config.namespace}:{token}"

    @rpc
    def slow(self, seconds: float) -> str:
        self._mark("slow_started")
        time.sleep(seconds)
        self._mark("slow_done")
        return f"slow:{self.config.namespace}"


class EchoSpec(Spec, Protocol):
    def who(self) -> str: ...
    def tag(self, token: str) -> str: ...
    def slow(self, seconds: float) -> str: ...


class CallerConfig(ModuleConfig):
    robot_ids: list[str] = []  # slot i belongs to robot_ids[i]


class Caller(Module):
    """Stands in for the workstation fleet module."""

    config: CallerConfig
    _echo_0: EchoSpec | None = None
    _echo_1: EchoSpec | None = None

    def reach(self, robot_id: str) -> Any:
        """The proxy of `robot_id`'s module; raises for an unknown robot or an empty slot."""
        proxy = getattr(self, f"_echo_{self.config.robot_ids.index(robot_id)}")
        if proxy is None:
            raise LookupError(f"robot {robot_id} has no module in its slot")
        return proxy

    @skill
    def ask(
        self,
        robot_id: str,
        method: str,
        seconds: float = 0.0,
        timeout: float = 5.0,
        token: str = "",
    ) -> str:
        """Call `method` on one robot's module; the reply is JSON with the result and the time.

        Args:
            robot_id: The robot, for example "222".
            method: "who", "tag" or "slow".
            seconds: The argument of "slow".
            timeout: The call's timeout in seconds.
            token: The argument of "tag".
        """
        proxy = self.reach(robot_id)
        args: tuple[Any, ...] = {"slow": (seconds,), "tag": (token,)}.get(method, ())
        t0 = time.monotonic()
        try:
            # call_sync directly: a per-call timeout, and its callback is removed here (the
            # proxy's own __call__ keeps one entry per call, too many for a 10 Hz poll).
            result, unsubscribe = proxy.rpc.call_sync(
                f"{proxy.remote_name}/{method}", (args, {}), rpc_timeout=timeout
            )
            unsubscribe()
            reply: dict[str, Any] = {"result": result}
        except Exception as error:
            reply = {"error": type(error).__name__}
        return json.dumps({**reply, "elapsed_s": time.monotonic() - t0})

    @skill
    def ask_many(self, robot_id: str, n: int, seconds: float, timeout: float) -> str:
        """Call "slow" n times with a short timeout, then "who" n times; report what is left.

        Args:
            robot_id: The robot.
            n: Calls of each kind.
            seconds: The argument of "slow".
            timeout: The timeout of each "slow" call.
        """
        proxy = self.reach(robot_id)
        rpc = proxy.rpc

        def pending() -> int:
            return len(rpc._pending)  # ZenohRPC: one entry per call waiting for its answer

        before = (pending(), threading.active_count())
        timeouts = 0
        for _ in range(n):
            try:
                _, unsubscribe = rpc.call_sync(
                    f"{proxy.remote_name}/slow", ((seconds,), {}), rpc_timeout=timeout
                )
                unsubscribe()
            except TimeoutError:
                timeouts += 1
        time.sleep(seconds + 0.5)  # every late answer has come back by now
        for _ in range(n):
            _, unsubscribe = rpc.call_sync(f"{proxy.remote_name}/who", ((), {}), rpc_timeout=5.0)
            unsubscribe()
        after = (pending(), threading.active_count())
        return json.dumps(
            {
                "timeouts": timeouts,
                "pending_before": before[0],
                "pending_after": after[0],
                "threads_before": before[1],
                "threads_after": after[1],
            }
        )
