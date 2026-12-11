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

"""Simulation only: hooks for every Python process of the fleet sim (Hosts, fragments, workers).

On PYTHONPATH of the stand-in Hosts only (run by demo_navigation_fleet.py). Host fragments
and their workers are not re-imports of a harness entry module, so the two-host stage's
hooks come in here instead:

- SONIC_TWO_HOST_OUTPUT: the two-host DDS replay finder (the sensor sender's imports only).
- SONIC_FLEET_PIDS: each worker records ``<pid>-<module class>`` when a module is deployed
  on it, so the harness can pause one module's worker (as the two-host stage does).
"""

import importlib.machinery
import importlib.util
import os
from pathlib import Path
import sys

_TWO_HOST = Path(__file__).resolve().parents[2] / "g1_navigation_sonic_20261013"
_WORKER = "dimos.core.coordination.python_worker"


class _RecordDeployments:
    @staticmethod
    def find_spec(name, path=None, target=None):  # type: ignore[no-untyped-def]
        if name != _WORKER:
            return None
        spec = importlib.machinery.PathFinder.find_spec(name, path)
        if spec is None or spec.loader is None:
            return spec
        load = spec.loader.exec_module

        def exec_module(module):  # type: ignore[no-untyped-def]
            load(module)
            warm_up = module._start_warm_up

            def record(instance):  # type: ignore[no-untyped-def]
                pids = Path(os.environ["SONIC_FLEET_PIDS"])
                (pids / f"{os.getpid()}-{type(instance).__name__}").touch()
                warm_up(instance)

            module._start_warm_up = record

        spec.loader.exec_module = exec_module  # type: ignore[method-assign]
        return spec


if os.environ.get("SONIC_TWO_HOST_OUTPUT"):
    _spec = importlib.util.spec_from_file_location(
        "demo_navigation_dds_finder", _TWO_HOST / "demo_navigation_dds_finder.py"
    )
    assert _spec is not None and _spec.loader is not None
    _finder = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(_finder)
    _finder.install()
if os.environ.get("SONIC_FLEET_PIDS"):
    sys.meta_path.insert(0, _RecordDeployments())
