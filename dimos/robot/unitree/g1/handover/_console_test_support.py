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

"""Test support for `ConsoleCore`: the `FakeDeploy` driven tick by tick without threads or sockets.

Each `Rig.tick` runs one deploy tick (its feedback goes to the console), one console tick, and delivers the console's
actions to the deploy's subscriber callbacks, encoded by `DeployLink` (the same bytes as on the wire).
"""

from collections.abc import Callable, Iterable
from typing import Any

import msgpack  # type: ignore[import-untyped]
import numpy as np

from dimos.robot.unitree.g1.handover.console_core import Action, ConsoleCore
from dimos.robot.unitree.g1.handover.deploy_link import DeployLink
from dimos.robot.unitree.g1.handover.loop_motion import load_ready_pose
from dimos.robot.unitree.g1.handover.planner_hold import PlannerHold, measured_hold
from dimos.robot.unitree.g1.handover.relay import Control, Frame, Hello, PosePacket, Snapshot
from dimos.robot.unitree.g1.handover.testing import PLANNER_TOKEN, FakeDeploy

READY = load_ready_pose()
TICK = 0.02
ZERO14 = (0.0,) * 14


class _Pub:
    def __init__(self) -> None:
        self.sent: list[bytes] = []

    def send(self, data: bytes, flags: int = 0) -> None:
        self.sent.append(bytes(data))


class _Wire(DeployLink):
    def __init__(self, sim: "SimDeploy") -> None:
        super().__init__("inproc://unused")
        self.sim = sim

    def _send(self, data: bytes) -> None:
        self.sim.deliver(data)


class SimDeploy:
    def __init__(self, **kw: Any) -> None:
        self.deploy = FakeDeploy(0, 0, **kw)
        self.link = _Wire(self)
        self.now = 0.0

    def deliver(self, data: bytes) -> None:
        d = self.deploy
        for topic, handler in (
            (b"command", d._on_command),
            (b"planner", d._on_planner),
            (b"pose", d._on_pose),
        ):
            if data.startswith(topic):
                handler(data, self.now)
                return
        raise AssertionError(f"unknown topic {data[:10]!r}")

    def step(self, now: float) -> list[tuple[dict[str, Any], bytes, float]]:
        self.now = now
        self.deploy._process_inbox(now)
        pub = _Pub()
        self.deploy._tick(now, pub)
        prefix = b"g1_debug"
        return [
            (msgpack.unpackb(raw[len(prefix) :], raw=False), raw, now)
            for raw in pub.sent
            if raw.startswith(prefix)
        ]

    def apply(self, actions: Iterable[Action], now: float) -> None:
        self.now = now
        for action in actions:
            if action[0] == "pose":
                self.link.send_pose(action[1], action[2])
            elif action[0] == "mode":
                self.link.send_mode(action[1])
            elif action[0] == "engage":
                self.link.send_engage()
            else:
                self.link.send_planner(action[1])

    def commands(self) -> list[dict[str, Any]]:
        return [f for _, kind, f in self.deploy.received if kind == "command"]

    def push_arm(self, rad: float, seconds: float) -> None:
        self.deploy._push_offset, self.deploy._push_until = rad, self.now + seconds


def snap(
    stage: str | None = "stance",
    *,
    phase: str = "LOOP_HOLD",
    cursor: tuple[str, int, int] | None = None,
    frozen_stage: str | None = None,
    trial_no: int | None = None,
) -> Snapshot:
    return Snapshot(phase, stage, frozen_stage, cursor, PLANNER_TOKEN, ZERO14, trial_no)


def pose(value: float | Iterable[float], hands: Iterable[float] = ZERO14) -> PosePacket:
    token = (
        tuple(float(v) for v in value)
        if not isinstance(value, int | float)
        else (float(value),) * 64
    )
    return PosePacket(tuple(np.asarray(token, np.float32).tolist()), tuple(float(h) for h in hands))


PLANNER_POSE = pose(PLANNER_TOKEN)


class Mod:
    """A scripted module session. With `drive` set it sends one frame per status in lockstep, like the module."""

    def __init__(self, rig: "Rig", session: str = "m1", run_started: float = 1.0) -> None:
        self.rig, self.session, self.run_started = rig, session, run_started
        self.seq = 0
        self.keepalive = True
        self.drive: tuple[PosePacket, Snapshot] | None = None
        self.alive = False
        self.console_run = rig.core.status().console_run

    def hello(self, snapshot: Snapshot | None = None) -> Hello:
        return Hello(self.console_run, self.session, self.run_started, snapshot)

    def frame(
        self,
        pose_packet: PosePacket | None = None,
        *,
        seq: int | None = None,
        hold: PlannerHold | None = None,
        mode: Any = None,
        freeze: str | None = None,
        snapshot: Snapshot | None = None,
    ) -> Frame:
        if seq is None:
            self.seq += 1
            seq = self.seq
        return Frame(
            self.console_run,
            self.session,
            seq,
            snapshot or snap(),
            pose_packet,
            hold,
            mode,
            freeze,
        )

    def ctl(self, **kw: Any) -> Control:
        return Control(self.console_run, self.session, **kw)

    def release(self, cancel_seq: int | None = None, freeze_id: str | None = None) -> Control:
        fid = freeze_id or self.rig.core.status().freeze_id
        assert fid is not None
        return self.ctl(release=(fid, cancel_seq))

    def accept(self, snapshot: Snapshot | None = None) -> None:
        self.rig.tick(msgs=[self.hello(snapshot)])
        self.rig.tick("a", msgs=[self.hello(snapshot)])
        assert self.rig.core.status().accepted == self.session, self.rig.events
        self.alive = True

    def auto(self, tick_no: int) -> list[Hello | Control | Frame]:
        if not self.alive:
            return []
        out: list[Hello | Control | Frame] = []
        status = self.rig.core.status()
        if self.drive is not None and self.seq in (status.executed_seq, status.dropped_seq):
            target, last = self.drive[0], status.last_packet
            if status.mode == "pose" and isinstance(
                last, PosePacket
            ):  # as the module: one slew step per frame
                delta = np.asarray(target.token, np.float32) - np.asarray(last.token, np.float32)
                if np.abs(delta).max() > 0.05:
                    token = np.asarray(last.token, np.float32) + np.clip(delta, -0.05, 0.05)
                    target = PosePacket(tuple(token.astype(np.float32).tolist()), target.hands)
            out.append(self.frame(target, snapshot=self.drive[1]))
        if self.keepalive and tick_no % 10 == 0:
            out.append(self.ctl(keepalive=True))
        return out


class Rig:
    def __init__(
        self,
        core: dict[str, Any] | None = None,
        deploy: dict[str, Any] | None = None,
        console_id: str = "c1",
        sim: SimDeploy | None = None,
        t0: float = 100.0,
    ) -> None:
        self.sim = sim or SimDeploy(**(deploy or {}))
        self.core = ConsoleCore(console_id=console_id, ready=READY, **(core or {}))
        self.t = t0
        self.n = 0
        self.feedback_on = True
        self.fb: dict[str, Any] | None = None
        self.mods: list[Mod] = []
        self.log: list[tuple[float, list[Action]]] = []
        self.events: list[str] = []

    def mod(self, session: str = "m1", run_started: float = 1.0) -> Mod:
        m = Mod(self, session, run_started)
        self.mods.append(m)
        return m

    def tick(
        self,
        keys: str = "",
        msgs: Iterable[Hello | Control | Frame] = (),
        words: Iterable[str] = (),
    ) -> list[Action]:
        self.n += 1
        self.t = round(self.t + TICK, 6)
        feedback = self.sim.step(self.t)
        if feedback:
            self.fb = feedback[-1][0]
        messages = list(msgs)
        for m in self.mods:
            messages += m.auto(self.n)
        actions = self.core.tick(
            self.t, keys, feedback if self.feedback_on else [], messages, words=list(words)
        )
        self.sim.apply(actions, self.t)
        self.log.append((self.t, actions))
        self.events += self.core.events()
        return actions

    def run(self, seconds: float, **kw: Any) -> list[list[Action]]:
        return [self.tick(**kw) for _ in range(round(seconds / TICK))]

    def until(self, cond: Callable[[], bool], limit: int = 500, **kw: Any) -> list[Action]:
        for _ in range(limit):
            actions = self.tick(**kw)
            if cond():
                return actions
        raise AssertionError(f"condition not met in {limit} ticks; events: {self.events[-10:]}")

    def engage(self) -> None:
        assert self.tick("e") == [("engage",)]
        self.until(lambda: self.core.status().mode == "planner")

    def hold(self) -> PlannerHold:
        assert self.fb is not None
        return measured_hold(self.fb)

    def to_pose(self, m: Mod, token: PosePacket = PLANNER_POSE) -> None:
        """The take-over's switch frame (planner token), then driving at `token` in stance."""
        self.tick(msgs=[m.frame(PLANNER_POSE, mode="pose", snapshot=snap("stance"))])
        self.until(lambda: self.core.status().mode == "pose")
        m.drive = (token, snap("stance"))

    def ready_in_pose(self, *, accept: bool = True) -> Mod:
        self.engage()
        m = self.mod()
        if accept:
            m.accept()
            self.to_pose(m)
        return m


def kinds(actions: Iterable[Action]) -> list[str]:
    return [a[0] for a in actions]


def poses(actions: Iterable[Action]) -> list[tuple[float, ...]]:
    return [a[1] for a in actions if a[0] == "pose"]
