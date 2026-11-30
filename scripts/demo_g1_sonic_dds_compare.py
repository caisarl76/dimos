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

"""Analyze a saved PC2 capture with DimOS's real SONIC decoder; no network access."""

from __future__ import annotations

import argparse
import base64
import json
import math
from pathlib import Path
from typing import Any

from dimos.robot.unitree.g1.sonic_feedback import FeedbackBuffer, decode_feedback


def compare(capture: dict[str, Any], max_gap_s: float) -> dict[str, Any]:
    """Report observed numerical agreement, never certify joint mapping or readiness."""
    if capture.get("schema") != "g1-sonic-dds-capture-v1":
        raise ValueError("Unsupported capture schema")
    if not math.isfinite(max_gap_s) or max_gap_s <= 0:
        raise ValueError("max_gap_s must be finite and positive")
    buffer = FeedbackBuffer(stale_after=max_gap_s)
    invalid = 0
    groups: dict[str, Any] = {
        name: {
            "paired_samples": 0,
            "unpaired_samples": 0,
            "max_receive_gap_s": None,
            "max_position_error_rad_by_joint": [],
            "max_velocity_error_rad_s_by_joint": [],
        }
        for name in ("body", "left_hand", "right_hand")
    }
    for row in capture["samples"]:
        try:
            state = decode_feedback(
                base64.b64decode(row["packet_base64"], validate=True),
                received_at=row["received_at"],
                received_monotonic=row["received_monotonic"],
            )
        except ValueError:
            invalid += 1
            continue
        if not buffer.accept(state):
            continue
        for name, expected in zip(groups, state.joint_states(), strict=True):
            stats = groups[name]
            other = row["dds"].get(name)
            handles = capture["dds_publication_handles"][name]
            if other is None or len(handles) != 1:
                stats["unpaired_samples"] += 1
                continue
            gap = state.received_monotonic - other["taken_monotonic"]
            if not 0 <= gap <= max_gap_s:
                stats["unpaired_samples"] += 1
                continue
            valid = all(
                isinstance(values, list)
                and len(values) == len(expected.name)
                and all(type(v) in (float, int) and math.isfinite(v) for v in values)
                for values in (other.get("q"), other.get("dq"))
            )
            if not valid:
                stats["unpaired_samples"] += 1
                continue
            stats["paired_samples"] += 1
            stats["joint_names"] = expected.name
            stats["max_receive_gap_s"] = max(stats["max_receive_gap_s"] or 0.0, gap)
            for field, values, reference in (
                ("max_position_error_rad_by_joint", expected.position, other["q"]),
                ("max_velocity_error_rad_s_by_joint", expected.velocity, other["dq"]),
            ):
                errors = [abs(a - b) for a, b in zip(values, reference, strict=True)]
                previous = stats[field] or [0.0] * len(errors)
                stats[field] = [max(a, b) for a, b in zip(errors, previous, strict=True)]
    return {
        "result": "comparison_available"
        if all(stats["paired_samples"] for stats in groups.values())
        else "insufficient_data",
        "valid_recorded_sonic_samples": buffer.accepted,
        "invalid_recorded_sonic_samples": invalid,
        "rejected_indices": buffer.rejected_indices,
        "max_allowed_receive_gap_s": max_gap_s,
        "groups": groups,
        "limitation": "Matches local read times, not sensor capture times. Numerical agreement "
        "in these poses does not prove anatomical mapping, source freshness or motion readiness.",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--max-gap", type=float, default=0.05)
    args = parser.parse_args()
    report = compare(json.loads(args.capture.read_text()), args.max_gap)
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if report["result"] == "comparison_available" else 2


if __name__ == "__main__":
    raise SystemExit(main())
