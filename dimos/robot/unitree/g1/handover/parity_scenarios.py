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

"""Scenarios that drive a LoopController through its whole state machine with generated feedback, for the
side-by-side check of this port against the original (gear_sonic at 6a92e49).

This module imports neither implementation (numpy only): ``run_scenario`` gets a factory
``make_controller(hooks) -> (controller, flush)``, so the same adapter feeds the port and the original. The factory
builds the commander, the ready pose and the stream; the controller exposes ``ready``. ``pack`` turns a trace into the
arrays stored in the golden files: an 8-byte BLAKE2b digest per tick of the float32 bytes of token and hands, integer
codes (with their tables) for the labels, stages, phases and reasons, and the full values of every 50th tick.
"""

from collections.abc import Callable
from dataclasses import dataclass
import hashlib
from pathlib import Path
import tempfile
from typing import Any

import numpy as np

TICK = 0.02
PLANNER = np.full(64, -0.2, np.float32)
PART_TICKS = 500
FULL_EVERY = 50
FIELDS = ("label", "stage", "phase", "trial_end_reason", "freeze_reason", "guard", "take", "hook")


@dataclass(frozen=True)
class Scenario:
    name: str
    ops: tuple[tuple[Any, ...], ...]


class _Hooks:
    """The three LoopController hooks; ``now`` lists what was called since the last tick."""

    def __init__(self) -> None:
        self.requests: list[int] = []
        self.now: list[str] = []

    def switch_to_pose(self) -> None:
        self.now.append("pose")

    def switch_to_planner(self) -> None:
        self.now.append("planner")

    def request_policy_chunk(self) -> int:
        self.requests.append(100 + len(self.requests))
        self.now.append("chunk")
        return self.requests[-1]


class _Rig:
    def __init__(self, make_controller: Callable[[Any], Any], session_dir: Path) -> None:
        self.hooks = _Hooks()
        self.loop, self.flush = make_controller(self.hooks)
        self.session_dir = str(session_dir)
        self.i = 0
        self.right = 0.0
        self.state_age = self.camera_age = 0.0
        self.torque = None
        self.answer_after: int | None = 1
        self.rows = "ok"
        self.echo = True
        self.arm = "path"
        self.bad_state = False
        self.ramp = 0.0
        self.sent: list[Any] = []
        self.asked: dict[int, tuple[float, int]] = {}
        self.answered: set[int] = set()
        self.verdict: Any = None
        self.trace: dict[str, list[Any]] = {k: [] for k in ("token", "hands", *FIELDS)}

    @property
    def now(self) -> float:
        return self.i * TICK

    def feedback(self) -> dict[str, Any]:
        body = np.zeros(29)
        body[15:] = 0.1 * np.sin(0.01 * self.i + np.arange(14))
        if self.arm == "jump":
            body[18] += 0.5 * (self.i % 2)
        elif self.arm == "ramp":
            body[23] += self.ramp
        if self.bad_state:
            body = np.zeros(5)
        token = self.sent[-1] if self.sent else PLANNER
        msg = dict(
            index=self.i,
            body_q=body,
            left_hand_q=np.zeros(7),
            right_hand_q=np.full(7, self.right),
            token_state=token if self.echo else np.full(64, 0.123),
        )
        if self.torque is not None:
            tau = np.zeros(29)
            tau[[22, 25, 28]] = (-8.0, -5.0, 1.0) if self.torque == "load" else (-5.4, -3.3, 0.0)
            msg["motor_torque"] = tau
        return msg

    def chunk(self, epoch: int) -> Any:
        if self.rows == "none":
            return None
        if self.rows == "bad":
            return np.zeros((40, 77), np.float32)
        ready, k = self.loop.ready, np.arange(40)[:, None]
        rows = np.zeros((40, 78), np.float32)
        rows[:, :64] = np.clip(ready.token + 0.02 * np.sin(k / 5 + (epoch - 100) * 0.3), -1.2, 1.2)
        rows[:, 64:] = ready.hands + 0.02 * np.cos(k / 7)
        return rows

    def step(self, n: int = 1) -> None:
        for _ in range(n):
            self.i += 1
            if self.arm == "ramp":
                self.ramp += 0.004
            self.verdict = None
            guards = self.loop._guards
            if guards is not None and "check" not in vars(guards):
                check = guards.check

                def spy(*args: Any, _check: Any = check) -> Any:
                    self.verdict = _check(*args)
                    return self.verdict

                guards.check = spy
            token, hands, label = self.loop.tick(
                self.now, self.feedback(), self.state_age, self.camera_age
            )
            self.sent.append(token)
            loop = self.loop
            take = int(loop.take_detected) + 2 * int(loop.take_hand_empty)
            row = dict(
                label=label,
                stage=loop.stage,
                phase=loop.phase,
                trial_end_reason=loop.trial_end_reason,
                freeze_reason=loop.reason,
                guard=None if self.verdict is None else ":".join(self.verdict),
                take=take,
                hook="+".join(self.hooks.now),
            )
            self.hooks.now.clear()
            self.trace["token"].append(np.asarray(token, np.float32).copy())
            self.trace["hands"].append(np.asarray(hands, np.float32).copy())
            for k, v in row.items():
                self.trace[k].append(v)
            for epoch in self.hooks.requests:
                self.asked.setdefault(epoch, (self.now, self.i))
            if self.answer_after is not None:
                for epoch, (at, i) in self.asked.items():
                    if epoch not in self.answered and self.i - i >= self.answer_after:
                        self.answered.add(epoch)
                        loop.accept_chunk(epoch, at, self.chunk(epoch))

    def until(self, stage: str, limit: int = 2000) -> None:
        for _ in range(limit):
            if self.loop.stage == stage or self.loop.phase == stage:
                return
            self.step()
        raise AssertionError(f"{stage} not reached; at {self.loop.phase}/{self.loop.stage}")

    def run(self, op: tuple[Any, ...]) -> None:
        name, args = op[0], op[1:]
        loop = self.loop
        if name == "step":
            self.step(*args)
        elif name == "until":
            self.until(*args)
        elif name == "set":
            setattr(self, args[0], args[1])
        elif name == "take_over":
            loop.take_over(self.feedback(), self.now)
        elif name == "trial":
            loop.trial(args[0], self.session_dir, self.now)
        elif name in ("raise_", "to_ready", "end", "resume"):
            getattr(loop, name)(self.now)
        elif name == "freeze":
            loop.freeze(args[0], self.now)
        else:
            raise ValueError(f"unknown op {op}")


def run_scenario(make_controller: Callable[[Any], Any], scenario: Scenario) -> dict[str, list[Any]]:
    """Per-tick ``token``, ``hands`` (float32 lists), ``label``, ``stage``, ``phase``, ``trial_end_reason``,
    ``freeze_reason``, ``guard`` (the verdict ``EpisodeGuards.check`` returned that tick), ``take`` (0..3) and
    ``hook`` (the hooks called that tick)."""
    with tempfile.TemporaryDirectory() as tmp:
        rig = _Rig(make_controller, Path(tmp))
        for op in scenario.ops:
            rig.run(op)
        rig.flush()
    return rig.trace


def _digest(token: Any, hands: Any) -> bytes:
    h = hashlib.blake2b(digest_size=8)
    h.update(np.asarray(token, np.float32).tobytes())
    h.update(np.asarray(hands, np.float32).tobytes())
    return h.digest()


def pack(trace: dict[str, list[Any]], start: int, stop: int) -> dict[str, Any]:
    """The arrays of ticks [start, stop): digests, codes with tables, and the full values every FULL_EVERY ticks."""
    sel = range(start, min(stop, len(trace["token"])))
    out: dict[str, Any] = dict(
        digest=np.frombuffer(
            b"".join(_digest(trace["token"][t], trace["hands"][t]) for t in sel), np.uint64
        ).copy()
    )
    for f in FIELDS:
        values = ["" if trace[f][t] is None else str(trace[f][t]) for t in sel]
        table = sorted(set(values))
        out[f"table_{f}"] = np.array(table, dtype=str)
        out[f"code_{f}"] = np.array([table.index(v) for v in values], np.int16)
    full = [t for t in sel if t % FULL_EVERY == 0]
    out["full_token"] = np.array([trace["token"][t] for t in full], np.float32).reshape(-1, 64)
    out["full_hands"] = np.array([trace["hands"][t] for t in full], np.float32).reshape(-1, 14)
    return out


def unpack_field(packed: Any, field: str) -> list[str]:
    table = packed[f"table_{field}"]
    return [str(table[c]) for c in packed[f"code_{field}"]]


# --- the scenarios ----------------------------------------------------------------------------------------------

_READY = (("take_over",), ("step", 50), ("raise_",), ("until", "ready"))
_EPISODE = (("trial", 0), ("until", "episode"))
_HANDOVER = (
    ("step", 25),
    ("set", "right", 0.3),
    ("step", 30),
    ("set", "right", 0.0),
    ("until", "await_take"),
)
_TAIL = (("step", 80),)


def _freeze_resume(*prefix: tuple[Any, ...]) -> tuple[tuple[Any, ...], ...]:
    return (*prefix, ("freeze", "operator stop"), ("step", 10), ("resume",), *_TAIL)


def _guard(*setup: tuple[Any, ...]) -> tuple[tuple[Any, ...], ...]:
    return (*_READY, *_EPISODE, ("step", 20), *setup, ("step", 150))


def _scenarios() -> dict[str, Scenario]:
    s: dict[str, tuple[tuple[Any, ...], ...]] = {}
    session = (
        *_READY,
        ("trial", 0),
        ("until", "episode"),
        ("set", "torque", "load"),
        *_HANDOVER,
        ("step", 20),
        ("set", "torque", "unload"),
        ("step", 120),
        ("to_ready",),
        ("until", "ready"),
        ("set", "torque", None),
        ("trial", 1),
        ("until", "episode"),
        *_HANDOVER,
        ("step", 30),
        ("to_ready",),
        ("until", "ready"),
        ("end",),
        ("until", "COMPLETED"),
    )
    s["full_session"] = session
    s["guard_cap"] = (*_READY, *_EPISODE, ("step", 1520))
    s["guard_chunk_age"] = _guard(("set", "answer_after", None))
    s["guard_state_age"] = _guard(("set", "state_age", 0.3))
    s["guard_camera_age"] = _guard(("set", "camera_age", 0.6))
    s["guard_echo"] = _guard(("set", "echo", False))
    s["guard_speed"] = _guard(("set", "arm", "jump"))
    s["guard_range"] = _guard(("set", "arm", "ramp"))
    s["failed_first_chunk"] = (*_READY, ("set", "rows", "none"), *_EPISODE[:1], ("step", 200))
    s["malformed_first_chunk"] = (*_READY, ("set", "rows", "bad"), *_EPISODE[:1], ("step", 200))
    s["failed_replan_chunk"] = _guard(("set", "rows", "none"))
    s["malformed_replan_chunk"] = _guard(("set", "rows", "bad"))
    s["malformed_state"] = _guard(("set", "bad_state", True))
    s["freeze_stance_before_switch"] = (
        ("take_over",),
        ("step", 20),
        ("freeze", "operator stop"),
        ("step", 5),
        ("resume",),
        ("take_over",),
        ("step", 60),
    )
    s["freeze_stance_after_switch"] = _freeze_resume(("take_over",), ("step", 55))
    s["freeze_raise"] = _freeze_resume(*_READY[:3], ("step", 100))
    s["freeze_ready"] = _freeze_resume(*_READY)
    s["freeze_hold_rest"] = _freeze_resume(*_READY, ("trial", 0), ("step", 20))
    s["freeze_first_chunk"] = (
        *_READY,
        ("set", "answer_after", None),
        ("trial", 0),
        ("until", "first_chunk"),
        ("step", 10),
        ("freeze", "operator stop"),
        ("step", 10),
        ("set", "answer_after", 1),
        ("resume",),
        *_TAIL,
    )
    s["freeze_blend_in"] = _freeze_resume(
        *_READY, *_EPISODE[:1], ("until", "blend_in"), ("step", 10)
    )
    s["freeze_episode"] = _freeze_resume(*_READY, *_EPISODE, ("step", 30))
    s["freeze_await_take"] = _freeze_resume(
        *_READY,
        *_EPISODE,
        ("set", "torque", "load"),
        *_HANDOVER,
        ("step", 20),
        ("set", "torque", "unload"),
        ("step", 40),
    )
    s["freeze_to_ready"] = _freeze_resume(
        *_READY, *_EPISODE, *_HANDOVER, ("to_ready",), ("step", 20)
    )
    s["freeze_lower"] = _freeze_resume(*_READY, ("end",), ("step", 100))
    s["freeze_handback"] = (
        *_READY,
        ("end",),
        ("until", "handback"),
        ("step", 30),
        ("freeze", "operator stop"),
        ("step", 10),
        ("resume",),
        ("until", "COMPLETED"),
    )
    return {name: Scenario(name, ops) for name, ops in s.items()}


SCENARIOS: dict[str, Scenario] = _scenarios()
