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

"""Shared stub for the loop tests: records the hook calls of a LoopController."""


class LoopHooks:
    """Implements the three LoopController hooks and records them in ``calls``; ``requests`` holds the epochs."""

    def __init__(self) -> None:
        self.calls: list[str] = []
        self.requests: list[int] = []

    def switch_to_pose(self) -> None:
        self.calls.append("pose")

    def switch_to_planner(self) -> None:
        self.calls.append("planner")

    def request_policy_chunk(self) -> int:
        self.requests.append(100 + len(self.requests))
        self.calls.append("chunk")
        return self.requests[-1]
