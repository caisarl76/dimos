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

"""Simulation only (S4 (0)): count rt/lowcmd and rt/lowstate samples on one DDS domain, per writer.

Runs in the sim venv (unitree_sdk2py and cyclonedds, as the sim worker) inside the sim network
namespace, with the worker's own DDS config (interface lo). Writer identity: a sample's
``publication_handle`` is its writer's instance handle, which is also the instance handle of that
writer's DCPSPublication builtin sample; that sample names the writer's participant, and every
Cyclone participant carries its process id in the ``__Pid`` QoS property. The harness maps the
process ids to the sim pairs (demo_navigation_fleet.dds_attribution).

Writes a JSON snapshot to --output every 0.2 s until the --stop file exists:
``{"monotonic", "domain", "participants": {key: pid}, "writers": {handle: {topic, participant}},
"counts": {topic: {handle: samples}}}``.
"""

import argparse
from collections import Counter
import json
import os
from pathlib import Path
import time

from cyclonedds.builtin import (
    BuiltinDataReader,
    BuiltinTopicDcpsParticipant,
    BuiltinTopicDcpsPublication,
)
from cyclonedds.core import Policy
from cyclonedds.domain import Domain, DomainParticipant
from cyclonedds.sub import DataReader
from cyclonedds.topic import Topic
from unitree_sdk2py.core.channel_config import ChannelConfigHasInterface
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_

TOPICS = {"rt/lowcmd": LowCmd_, "rt/lowstate": LowState_}
PID = Policy.Property("__Pid", "")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=int, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--stop", type=Path, required=True)
    args = parser.parse_args()
    # As ChannelFactoryInitialize(domain, "lo") in the sim worker.
    domain = Domain(args.domain, ChannelConfigHasInterface.replace("$__IF_NAME__$", "lo"))
    participant = DomainParticipant(args.domain)
    participants = BuiltinDataReader(participant, BuiltinTopicDcpsParticipant)
    publications = BuiltinDataReader(participant, BuiltinTopicDcpsPublication)
    readers = {
        name: DataReader(participant, Topic(participant, name, kind))
        for name, kind in TOPICS.items()
    }
    pids: dict[str, int | None] = {}
    writers: dict[int, dict[str, str]] = {}
    counts: dict[str, Counter[int]] = {name: Counter() for name in TOPICS}
    next_write = 0.0
    while not args.stop.exists():
        for sample in participants.take(N=100):
            prop = sample.qos[PID]
            pids.setdefault(str(sample.key), int(prop.value) if prop is not None else None)
        for sample in publications.take(N=100):
            writers[sample.sample_info.instance_handle] = {
                "topic": sample.topic_name,
                "participant": str(sample.participant_key),
            }
        for name, reader in readers.items():
            for sample in reader.take(N=5000):
                counts[name][sample.sample_info.publication_handle] += 1
        now = time.monotonic()
        if now >= next_write:
            next_write = now + 0.2
            snapshot = {
                "monotonic": now,
                "domain": args.domain,
                "participants": pids,
                "writers": {str(h): w for h, w in writers.items()},
                "counts": {name: {str(h): n for h, n in c.items()} for name, c in counts.items()},
            }
            partial = args.output.with_suffix(".tmp")
            partial.write_text(json.dumps(snapshot))
            os.replace(partial, args.output)
        time.sleep(0.01)
    del domain


if __name__ == "__main__":
    main()
