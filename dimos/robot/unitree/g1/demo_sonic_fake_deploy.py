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

"""A fake stock SONIC deploy for a workstation smoke test of unitree-g1-sonic-dance (no robot).

The FakeDeploy of test_sonic_motion_player.py as a process: a SUB on the module's reference PUB,
a g1_debug PUB at 50 Hz whose planner_reference_active is 0 after a pose-mode command and 1
after a planner command. --log writes one line per received message:
    <wall time s> <kind> <key fields>
--drop-after N: from the first pose window on, never report [1] again, and close the SUB after
the N-th planner command that follows a pose window (a deploy that stops reading).
--heading: g1_debug also carries base_quat_measured and reference_heading_quat (both identity),
as the robot's deploy does, so the walk skill can be tried.

    python -m dimos.robot.unitree.g1.demo_sonic_fake_deploy --log /tmp/fake.log
    python -m dimos.robot.unitree.g1.demo_sonic_fake_deploy --summarize /tmp/fake.log
"""

from __future__ import annotations

import argparse
import signal
import struct
import sys
import time
from typing import IO

import msgpack  # type: ignore[import-untyped]
import numpy as np
import zmq

LOOK = 60
_POSE_HEAD = 4 + 1280
_ROWS = LOOK + 1
_FRAME_OFF = _POSE_HEAD + _ROWS * 29 * 4 * 2 + _ROWS * 4 * 4


def _kind(packet: bytes) -> str:
    for k in ("command", "planner", "pose"):
        if packet.startswith(k.encode()):
            return k
    return "?"


def _fields(kind: str, packet: bytes) -> str:
    if kind == "command":
        start, stop, planner = packet[-3:]
        return f"start={start} stop={stop} planner={planner}"
    if kind == "pose":
        frame = int(np.frombuffer(packet[_FRAME_OFF : _FRAME_OFF + 8], "<i8")[0])
        j0 = np.frombuffer(packet[_POSE_HEAD : _POSE_HEAD + 29 * 4], "<f4")
        return f"frame={frame} j0_sum={float(j0.sum()):.4f}"
    if kind == "planner":
        mode, mx, my, _, fx, fy, _, speed, _ = struct.unpack_from("<i3f3f2f", packet, 7 + 1280)
        return (
            f"mode={mode} movement=({mx:.3f},{my:.3f}) facing=({fx:.3f},{fy:.3f}) speed={speed:g}"
        )
    return f"len={len(packet)}"


def serve(
    reference_port: int,
    feedback_port: int,
    log: IO[str],
    drop_after: int | None,
    heading: bool = False,
) -> None:
    halt = {"now": False}

    def on_signal(*_: object) -> None:
        halt["now"] = True

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    ctx = zmq.Context()
    sub: zmq.Socket[bytes] | None = ctx.socket(zmq.SUB)
    assert sub is not None
    sub.setsockopt(zmq.LINGER, 0)
    sub.setsockopt(zmq.RECONNECT_IVL, 10)
    sub.setsockopt(zmq.SUBSCRIBE, b"")
    sub.connect(f"tcp://127.0.0.1:{reference_port}")
    pub = ctx.socket(zmq.PUB)
    pub.setsockopt(zmq.LINGER, 0)
    pub.bind(f"tcp://127.0.0.1:{feedback_port}")

    def note(text: str) -> None:
        log.write(f"{time.time():.6f} {text}\n")
        log.flush()

    note(f"fake up reference_port={reference_port} feedback_port={feedback_port}")
    active, after_window, index, nxt = 0, 0, 0, 0.0
    frozen = False  # --drop-after: a pose window was seen; never [1] again
    while not halt["now"]:
        if sub is not None and sub.poll(2):
            packet = sub.recv()
            kind = _kind(packet)
            note(f"{kind} {_fields(kind, packet)}")
            if kind == "pose":
                after_window = 0
                frozen = drop_after is not None
            elif kind == "command":
                start, _, planner = packet[-3:]
                if not planner:
                    active = 0
                elif start:
                    after_window += 1
                    if not frozen:
                        active = 1
            if frozen and drop_after is not None and after_window >= drop_after:
                sub.close()
                sub = None
                note(f"SUB closed after planner command {after_window} (never confirming)")
        elif sub is None:
            time.sleep(0.002)
        now = time.monotonic()
        if now >= nxt:
            index += 1
            state: dict[str, object] = {"index": index, "planner_reference_active": [active]}
            if heading:
                state["base_quat_measured"] = [1.0, 0.0, 0.0, 0.0]
                state["reference_heading_quat"] = [1.0, 0.0, 0.0, 0.0]
            pub.send(b"g1_debug" + msgpack.packb(state))
            nxt = now + 0.02
    note("fake exiting")
    if sub is not None:
        sub.close()
    pub.close()
    ctx.term()


def summarize(path: str) -> None:
    """The ending, from a --log file: pose gaps, and everything after the last pose window."""
    rows = [ln.split(" ", 2) for ln in open(path).read().splitlines()]
    poses = [float(r[0]) for r in rows if r[1] == "pose"]
    if not poses:
        print("no pose windows")
        return
    gaps = np.diff(poses)
    print(f"pose windows: {len(poses)} over {poses[-1] - poses[0]:.3f} s")
    if len(gaps):
        print(
            f"max pose gap {gaps.max() * 1000:.1f} ms; gaps over 40 ms: {int((gaps > 0.040).sum())}"
        )
    last = poses[-1]
    for r in rows:
        if float(r[0]) >= last and r[1] != "planner":
            print(f"  last_pose+{float(r[0]) - last:7.3f} s  {r[1]} {r[2] if len(r) > 2 else ''}")


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument("--reference-port", type=int, default=5556, help="the module's PUB port")
    p.add_argument("--feedback-port", type=int, default=5557, help="g1_debug PUB bind port")
    p.add_argument("--log", default="-", help="receive log file (default stdout)")
    p.add_argument("--drop-after", type=int, default=None)
    p.add_argument("--heading", action="store_true", help="report the two heading quaternions")
    p.add_argument("--summarize", metavar="LOG", help="print a summary of a --log file and exit")
    a = p.parse_args()
    if a.summarize:
        summarize(a.summarize)
        return
    log = sys.stdout if a.log == "-" else open(a.log, "a", buffering=1)
    serve(a.reference_port, a.feedback_port, log, a.drop_after, a.heading)


if __name__ == "__main__":
    main()
