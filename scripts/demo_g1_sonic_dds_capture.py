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

"""Run on PC2: capture SONIC frames beside passive DDS body/hand measurements.

Only subscribers are created. Can run from SSH stdin without copying files or
installing the new DimOS adapter on PC2. JSON on stdout; library logs on stderr.
"""

from __future__ import annotations

import argparse
import base64
from contextlib import redirect_stdout
from datetime import datetime, timezone
import json
import math
import sys
import time
from typing import Any

from cyclonedds.domain import DomainParticipant
from cyclonedds.qos import Policy, Qos
from cyclonedds.sub import DataReader
from cyclonedds.topic import Topic
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import HandState_, LowState_
import zmq

TOPICS = {
    "body": ("rt/lowstate", LowState_, 29),
    "left_hand": ("rt/dex3/left/state", HandState_, 7),
    "right_hand": ("rt/dex3/right/state", HandState_, 7),
}


def capture(interface: str, endpoint: str, seconds: float) -> dict[str, Any]:
    """Capture in one process and monotonic clock domain; never publish commands."""
    ChannelFactoryInitialize(0, interface)
    participant = DomainParticipant(0)
    qos = Qos(
        Policy.Reliability.BestEffort,
        Policy.Durability.Volatile,
        Policy.History.KeepLast(1),
    )
    readers = {
        group: DataReader(participant, Topic(participant, topic, dtype), qos=qos)
        for group, (topic, dtype, _) in TOPICS.items()
    }
    latest: dict[str, Any] = {}
    counts = dict.fromkeys(TOPICS, 0)
    sources: dict[str, set[str]] = {group: set() for group in TOPICS}
    samples: list[dict[str, Any]] = []
    sonic_packets = 0
    multipart_packets = 0
    started = datetime.now(timezone.utc).isoformat()
    t0 = time.monotonic()
    deadline = t0 + seconds
    next_recording = t0
    with zmq.Context() as context, context.socket(zmq.SUB) as socket:
        socket.setsockopt(zmq.LINGER, 0)
        socket.setsockopt(zmq.CONFLATE, 1)
        socket.setsockopt(zmq.MAXMSGSIZE, 131072)
        socket.setsockopt(zmq.SUBSCRIBE, b"g1_debug")
        socket.connect(endpoint)
        while time.monotonic() < deadline:
            for group, reader in readers.items():
                for state in reader.take(16):
                    if not state.sample_info.valid_data:
                        continue
                    counts[group] += 1
                    handle = str(state.sample_info.publication_handle)
                    sources[group].add(handle)
                    size = TOPICS[group][2]
                    motors = state.motor_state[:size]
                    latest[group] = {
                        "taken_monotonic": time.monotonic(),
                        "source_timestamp_ns": state.sample_info.source_timestamp,
                        "publication_handle": handle,
                        # Nonfinite readings become null so one bad value can't void the report;
                        # the comparator skips that pair.
                        "q": [float(m.q) if math.isfinite(m.q) else None for m in motors],
                        "dq": [float(m.dq) if math.isfinite(m.dq) else None for m in motors],
                    }
            if socket.poll(2):
                parts = socket.recv_multipart()
                now = time.monotonic()
                sonic_packets += 1
                if len(parts) != 1:
                    multipart_packets += 1
                elif now >= next_recording:
                    # At most 20 rows/s; preserve wire bytes for the real decoder.
                    samples.append(
                        {
                            "received_monotonic": now,
                            "received_at": time.time(),
                            "packet_base64": base64.b64encode(parts[0]).decode("ascii"),
                            "dds": latest.copy(),
                        }
                    )
                    next_recording = now + 0.05
    return {
        "schema": "g1-sonic-dds-capture-v1",
        "started_utc_pc2": started,
        "duration_s": time.monotonic() - t0,
        "interface": interface,
        "endpoint": endpoint,
        "creates_command_writers": False,
        "sonic_packets_received": sonic_packets,
        "multipart_packets": multipart_packets,
        "dds_samples_taken": counts,
        "dds_publication_handles": {group: sorted(handles) for group, handles in sources.items()},
        "last_dds": latest,
        "samples": samples,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", required=True)
    parser.add_argument("--endpoint", required=True)
    parser.add_argument("--seconds", type=float, default=8.0)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 30:
        parser.error("--seconds must be finite and in (0, 30]")
    with redirect_stdout(sys.stderr):
        report = capture(args.interface, args.endpoint, args.seconds)
    print(json.dumps(report, allow_nan=False))


if __name__ == "__main__":
    main()
