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
- SONIC_FLEET_PIDS: each worker records ``<pid>-<module class>-<namespace>`` when a module is
  deployed on it, so the harness can pause one robot's module worker (as the two-host stage does).
- SONIC_FLEET_TF_BLOCK: a folder; while ``<folder>/<namespace>`` exists, the sensor receiver of
  that namespace drops its TF publication (the base edge odom -> base_link) and keeps every other
  output (S4 (a)). No production module has this switch.
- SONIC_FLEET_COSTMAP_BLOCK: a folder; while ``<folder>/<namespace>`` exists, the CostMapper of
  that namespace drops its ``global_costmap`` output and keeps reading its input (the truth
  stand-in, which publishes a synthetic costmap). It replaces pausing the CostMapper worker: a
  frozen zenoh session fills the shared router's send queue and a blocking send to it holds
  the router up to zenoh's wait_before_close (5 s), stalling every robot (S4 Finding 2).
"""

import importlib.machinery
import importlib.util
import json
import os
from pathlib import Path
import sys
import time

_TWO_HOST = Path(__file__).resolve().parents[2] / "g1_navigation_sonic_20261013"
_WORKER = "dimos.core.coordination.python_worker"
_RECEIVER = "dimos.robot.unitree.g1.sonic_navigation_sensor_module"
_COSTMAPPER = "dimos.mapping.costmapper"


class _AfterImport:
    """Runs ``patch(module)`` right after the named module is first imported."""

    def __init__(self, name, patch):  # type: ignore[no-untyped-def]
        self.name, self.patch = name, patch

    def find_spec(self, name, path=None, target=None):  # type: ignore[no-untyped-def]
        if name != self.name:
            return None
        spec = importlib.machinery.PathFinder.find_spec(name, path)
        if spec is None or spec.loader is None:
            return spec
        load = spec.loader.exec_module

        def exec_module(module):  # type: ignore[no-untyped-def]
            load(module)
            self.patch(module)

        spec.loader.exec_module = exec_module  # type: ignore[method-assign]
        return spec


def record_deployments(module):  # type: ignore[no-untyped-def]
    warm_up = module._start_warm_up

    def record(instance):  # type: ignore[no-untyped-def]
        pids = Path(os.environ["SONIC_FLEET_PIDS"])
        (pids / f"{os.getpid()}-{type(instance).__name__}-{instance.namespace}").touch()
        warm_up(instance)

    module._start_warm_up = record


def block_tf(module, folder):  # type: ignore[no-untyped-def]
    """The receiver's base TF publish, dropped while ``folder/<namespace>`` exists."""
    receiver = module.SonicNavigationSensorReceiver
    observe = receiver.observe_lio_odometry

    def observe_lio_odometry(self, msg):  # type: ignore[no-untyped-def]
        tf = self.tf
        if not getattr(tf, "_fleet_tf_block", False):
            publish, flag = tf.publish, Path(folder) / self.namespace

            def maybe_publish(message):  # type: ignore[no-untyped-def]
                if not flag.exists():
                    publish(message)

            tf.publish = maybe_publish
            tf._fleet_tf_block = True
        observe(self, msg)

    receiver.observe_lio_odometry = observe_lio_odometry


def block_costmap(module, folder):  # type: ignore[no-untyped-def]
    """The CostMapper's global_costmap publish, dropped while ``folder/<namespace>`` exists."""
    mapper = module.CostMapper
    init = mapper.__init__

    def init_and_gate(self, **kwargs):  # type: ignore[no-untyped-def]
        init(self, **kwargs)
        out = self.global_costmap
        publish, flag = out.publish, Path(folder) / self.namespace
        record = Path(folder) / f"{self.namespace}.dropped"
        dropped = [0]

        def maybe_publish(message):  # type: ignore[no-untyped-def]
            if not flag.exists():
                publish(message)
                return
            # Evidence that the worker keeps consuming: count, time and stamp of each drop.
            dropped[0] += 1
            partial = record.with_suffix(".tmp")
            partial.write_text(
                json.dumps(
                    {"dropped": dropped[0], "monotonic": time.monotonic(), "stamp": message.ts}
                )
            )
            os.replace(partial, record)

        out.publish = maybe_publish

    mapper.__init__ = init_and_gate


if os.environ.get("SONIC_TWO_HOST_OUTPUT"):
    _spec = importlib.util.spec_from_file_location(
        "demo_navigation_dds_finder", _TWO_HOST / "demo_navigation_dds_finder.py"
    )
    assert _spec is not None and _spec.loader is not None
    _finder = importlib.util.module_from_spec(_spec)
    _spec.loader.exec_module(_finder)
    _finder.install()
if os.environ.get("SONIC_FLEET_PIDS"):
    sys.meta_path.insert(0, _AfterImport(_WORKER, record_deployments))
if os.environ.get("SONIC_FLEET_TF_BLOCK"):
    _folder = os.environ["SONIC_FLEET_TF_BLOCK"]
    sys.meta_path.insert(0, _AfterImport(_RECEIVER, lambda m: block_tf(m, _folder)))
if os.environ.get("SONIC_FLEET_COSTMAP_BLOCK"):
    _costmaps = os.environ["SONIC_FLEET_COSTMAP_BLOCK"]
    sys.meta_path.insert(0, _AfterImport(_COSTMAPPER, lambda m: block_costmap(m, _costmaps)))
