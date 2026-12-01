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

"""Bounded, subscriber-only SONIC feedback check. Does not launch a controller."""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
import math
import time

from dimos.robot.unitree.g1.sonic_feedback_module import SonicFeedbackModule


def positive_seconds(value: str) -> float:
    result = float(value)
    if not math.isfinite(result) or result <= 0:
        raise argparse.ArgumentTypeError("must be a finite positive number")
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--endpoint", required=True, help="SONIC telemetry ZMQ endpoint, including port"
    )
    parser.add_argument("--seconds", type=positive_seconds, default=5.0)
    parser.add_argument("--stale-after", type=positive_seconds, default=0.2)
    args = parser.parse_args()

    module = SonicFeedbackModule(endpoint=args.endpoint, stale_after=args.stale_after)
    last = None
    interrupted = False
    try:
        module.start()
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            state = module.get_feedback()
            if state is not None:
                last = state
            time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))
    except KeyboardInterrupt:
        interrupted = True
    finally:
        status = module.get_status()
        module.stop()
    print(
        json.dumps(
            {"status": status, "last_observed_sample": asdict(last) if last else None}, indent=2
        )
    )
    if interrupted:
        return 130
    return 0 if status["state"] == "fresh" else 2


if __name__ == "__main__":
    raise SystemExit(main())
