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

"""Frame names for SONIC navigation modules: namespaced inside a blueprint namespace."""

from dimos.core.module import Module


def namespaced_frame(module: Module, frame: str) -> str:
    """``g1_222/odom`` for a module under namespace ``g1_222``; ``odom`` outside one."""
    prefix = module.frame_id_prefix
    return f"{prefix}/{frame}" if prefix else frame
