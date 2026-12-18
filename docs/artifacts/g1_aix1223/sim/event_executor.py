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

"""One robot's motion Executor with the event endpoint, as a PC2 runs it (event sync sim, plan
Task 5). Engages once the stand-in's feedback is fresh (the operator's `k`), then serves until
SIGTERM (an ordinary module stop). Prints JSON lines: started, engaged, stopped."""

import argparse
import json
from pathlib import Path
import signal
import threading
import time

import dimos
from dimos.robot.unitree.g1.sonic_motion_player import SonicMotionExecutor


def out(event: str, **kw: object) -> None:
    print(json.dumps({"t": time.monotonic(), "event": event, **kw}), flush=True)


def main() -> None:
    a = argparse.ArgumentParser()
    a.add_argument("--kit", type=Path, required=True)
    a.add_argument("--port", type=int, required=True, help="SONIC reference port (the stand-in)")
    a.add_argument("--feedback-port", type=int, required=True)
    a.add_argument("--event-port", type=int, required=True)
    a.add_argument("--local-port", type=int, required=True, help="the PC2-local key endpoint")
    a.add_argument("--switches", type=Path, required=True, help="sync test switches (JSON)")
    a.add_argument("--hand-pose", default="open", choices=["open", "fist"])
    args = a.parse_args()
    out("started", code=str(Path(dimos.__file__).parent.parent))
    ex = SonicMotionExecutor(
        kit_dir=args.kit,
        reference_port=args.port,
        feedback_endpoint=f"tcp://127.0.0.1:{args.feedback_port}",
        event_bind="127.0.0.1",
        event_port=args.event_port,
        event_allowed_ip="127.0.0.1",
        local_control_port=args.local_port,
        sync_test_switches=args.switches,
        hand_pose=args.hand_pose,
    )
    ex.start()
    deadline = time.monotonic() + 15
    while not ex._fresh() and time.monotonic() < deadline:
        time.sleep(0.05)
    time.sleep(0.3)  # ZMQ slow joiner
    text = ""
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        text = ex._engage()
        if text.startswith("Engaged"):
            break
        time.sleep(0.2)
    out("engaged", text=text)
    done = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: done.set())
    done.wait()
    ex.stop()
    out("stopped")


if __name__ == "__main__":
    main()
