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

"""Bounded PC2 DDS timing audit; state/discovery readers only, no command writers.

Run as a standalone process. Prints a JSON trace; process exit releases DDS.
Timestamps describe publication metadata and take calls, never motor acquisition.
"""

from __future__ import annotations

import argparse
from contextlib import redirect_stdout
from dataclasses import fields
from datetime import datetime, timezone
import json
import math
import sys
import threading
import time
from typing import Any

from cyclonedds.builtin import (
    BuiltinDataReader,
    BuiltinTopicDcpsParticipant,
    BuiltinTopicDcpsPublication,
)
from cyclonedds.core import Listener
from cyclonedds.domain import DomainParticipant
from cyclonedds.qos import Policy, Qos
from cyclonedds.sub import DataReader
from cyclonedds.topic import Topic
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import HandState_, LowState_, MotorState_

from dimos.robot.unitree.g1.sonic_dds_timing import summarize_dds_timing

TOPICS = {
    "body": ("rt/lowstate", LowState_, 29),
    "left_hand": ("rt/dex3/left/state", HandState_, 7),
    "right_hand": ("rt/dex3/right/state", HandState_, 7),
}


def metadata(qos: Any) -> dict[str, Any]:
    return {
        name: value
        for name, value in qos.asdict().items()
        if name == "EntityName"
        or (
            "Property" in name
            and any(s in name.lower() for s in ("host", "process", "pid", "networkaddresses"))
        )
    }


def capture(interface: str, seconds: float, max_samples: int, read_mode: str) -> dict[str, Any]:
    # This SDK initializer constructs a domain/participant only, not robot clients.
    ChannelFactoryInitialize(0, interface)
    participant = DomainParticipant(0)
    depth, batch_size, pause = (1, 1, 0.01) if read_mode == "latest" else (256, 64, 0.001)
    qos = Qos(
        Policy.Reliability.BestEffort, Policy.Durability.Volatile, Policy.History.KeepLast(depth)
    )
    counters = {group: {"sample_lost": 0, "sample_rejected": 0} for group in TOPICS}
    lock = threading.Lock()

    def status_callback(group: str, name: str) -> Any:
        def record(_: Any, status: Any) -> None:
            with lock:
                counters[group][name] = int(status.total_count)

        return record

    readers = {
        group: DataReader(
            participant,
            Topic(participant, topic, dtype),
            qos=qos,
            listener=Listener(
                on_sample_lost=status_callback(group, "sample_lost"),
                on_sample_rejected=status_callback(group, "sample_rejected"),
            ),
        )
        for group, (topic, dtype, _) in TOPICS.items()
    }
    discovery = {
        "participants": BuiltinDataReader(participant, BuiltinTopicDcpsParticipant),
        "publications": BuiltinDataReader(participant, BuiltinTopicDcpsPublication),
    }
    identities: dict[str, dict[str, Any]] = {kind: {} for kind in discovery}
    rows: list[dict[str, Any]] = []
    discarded = 0
    started = datetime.now(timezone.utc).isoformat()
    begin = time.monotonic_ns()
    deadline = begin + int(seconds * 1e9)
    stop_reason = "duration"
    while time.monotonic_ns() < deadline:
        for kind, reader in discovery.items():
            for item in reader.take(64):
                if not item.sample_info.valid_data:
                    continue
                if kind == "publications" and item.topic_name not in {
                    v[0] for v in TOPICS.values()
                }:
                    continue
                identities[kind][str(item.key)] = {
                    "instance_handle": str(item.sample_info.instance_handle),
                    "metadata": metadata(item.qos),
                    **(
                        {"participant": str(item.participant_key), "topic": item.topic_name}
                        if kind == "publications"
                        else {}
                    ),
                }
        for group, reader in readers.items():
            wall_before, mono_before = time.time_ns(), time.monotonic_ns()
            batch = reader.take(batch_size)
            mono_after, wall_after = time.monotonic_ns(), time.time_ns()
            for state in batch:
                if len(rows) >= max_samples:
                    discarded += 1
                    continue
                info = state.sample_info
                valid = bool(info.valid_data)
                motors = state.motor_state[: TOPICS[group][2]] if valid else []
                row = {
                    "group": group,
                    "publication_handle": str(info.publication_handle),
                    "valid_data": valid,
                    "source_timestamp_ns": int(info.source_timestamp),
                    "sample_state": int(info.sample_state),
                    "view_state": int(info.view_state),
                    "instance_state": int(info.instance_state),
                    "take_before_wall_ns": wall_before,
                    "take_after_wall_ns": wall_after,
                    "take_before_monotonic_ns": mono_before,
                    "take_after_monotonic_ns": mono_after,
                    "tick": int(state.tick) if valid and group == "body" else None,
                    "motor_count": len(state.motor_state) if valid else None,
                    "q": [float(m.q) if math.isfinite(m.q) else None for m in motors],
                    "reserve": list(state.reserve) if valid else None,
                }
                rows.append(row)
        if len(rows) >= max_samples:
            stop_reason = "record_limit"
            break
        time.sleep(pause)
    duration = time.monotonic_ns() - begin
    with lock:
        captured_counters = {group: values.copy() for group, values in counters.items()}
    return {
        "schema": "g1-dds-timing-audit-v1",
        "started_utc_pc2": started,
        "requested_seconds": seconds,
        "duration_ns": duration,
        "stop_reason": stop_reason,
        "interface": interface,
        "domain": 0,
        "creates_command_writers": False,
        "qos": qos.asdict(),
        "read_mode": read_mode,
        "take_batch_size": batch_size,
        "poll_pause_seconds": pause,
        "record_limit": max_samples,
        "discarded_after_record_limit": discarded,
        "dds_status_counters": captured_counters,
        "counter_limits": "Best-effort loss/history replacement may be unreported; zero is not proof of no loss",
        "identities": identities,
        "installed_idl_fields": {
            cls.__name__: {f.name: str(f.type) for f in fields(cls)}
            for cls in (LowState_, HandState_, MotorState_)
        },
        "summary": summarize_dds_timing(rows, duration_ns=duration),
        "samples": rows,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", required=True)
    parser.add_argument("--seconds", type=float, default=8.0)
    parser.add_argument("--max-samples", type=int, default=20000)
    parser.add_argument("--read-mode", choices=("latest", "history"), default="latest")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 2 <= args.seconds <= 15:
        parser.error("seconds must be in [2, 15]")
    if not 100 <= args.max_samples <= 50000:
        parser.error("max-samples must be in [100, 50000]")
    with redirect_stdout(sys.stderr):
        report = capture(args.interface, args.seconds, args.max_samples, args.read_mode)
    print(json.dumps(report, allow_nan=False), flush=True)
    return 0 if all(g["valid_samples"] for g in report["summary"]["groups"].values()) else 2


if __name__ == "__main__":
    raise SystemExit(main())
