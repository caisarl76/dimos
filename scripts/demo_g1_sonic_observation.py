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

"""Bounded camera + subscriber-only SONIC observation diagnostics on PC2.

Uses no motion modules. Current g1_debug cannot unlock service observations;
its acquisition timestamps are missing. The camera/state mapping budgets here
are provisional diagnostic settings, not a commissioned hardware profile.
"""

from __future__ import annotations

import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import threading
import time
from typing import Any
from uuid import uuid4

import cv2
import numpy as np

from dimos.core.global_config import global_config
from dimos.core.transport_factory import make_transport
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.msgs.sensor_msgs.Image import Image
from dimos.protocol.service.zenohservice import LOOPBACK_LISTEN, ZenohConfig, default_session_pool
from dimos.robot.unitree.g1.sonic_feedback_module import SonicFeedbackModule
from dimos.robot.unitree.g1.sonic_observation import POLICY_JOINT_NAMES
from dimos.robot.unitree.g1.sonic_observation_module import SonicObservationModule


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--feedback-endpoint", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=10.0)
    args = parser.parse_args()
    if not np.isfinite(args.seconds) or not 2 <= args.seconds <= 30:
        parser.error("seconds must be between 2 and 30")
    configured_session = ZenohConfig()
    if (
        global_config.transport != "zenoh"
        or configured_session.connect
        or configured_session.multicast_interface != "lo"
        or configured_session.listen_endpoints != [LOOPBACK_LISTEN]
    ):
        parser.error("diagnostic requires Zenoh with loopback-only listen/interface and no peers")
    args.output.mkdir(parents=True, exist_ok=False)
    condition = threading.Condition()
    ages: list[float] = []
    last_image: Image | None = None
    first_received: float | None = None
    last_received: float | None = None
    observations: list[int] = []
    process = None
    status: dict[str, Any] = {}
    feedback_status: dict[str, Any] = {}

    def capture(image: Image) -> None:
        nonlocal last_image, first_received, last_received
        with condition:
            now = time.monotonic()
            if first_received is None:
                first_received = now
            last_received = now
            ages.append(time.time() - image.ts)
            last_image = image.copy()
            condition.notify_all()

    with ExitStack() as cleanup:
        cleanup.callback(default_session_pool.close_all)
        session = ZenohConfig(
            connect=[], listen=[LOOPBACK_LISTEN], scouting=False, scouting_interface="lo"
        )
        camera = RealSenseCamera(
            width=640,
            height=480,
            fps=15,
            frame_id="d435_link",
            frame_id_prefix=None,
            enable_color=True,
            enable_depth=True,
            align_depth_to_color=True,
            enable_pointcloud=False,
            enable_infrared=False,
            enable_imu=False,
            build_command=None,
            session=session,
        )
        cleanup.callback(camera.stop)
        feedback = SonicFeedbackModule(endpoint=args.feedback_endpoint)
        cleanup.callback(feedback.stop)
        adapter = SonicObservationModule(
            camera_frame_id="d435_color_optical_frame",
            max_skew_seconds=0.03,
            camera_timestamp_error_seconds=0.005,
            left_hand_slot_names=POLICY_JOINT_NAMES[14:21],
            right_hand_slot_names=POLICY_JOINT_NAMES[21:28],
        )
        cleanup.callback(adapter.stop)
        namespace = f"commissioning/sonic-observation/{uuid4().hex}"
        for module in (camera, feedback, adapter):
            for name in (*module.inputs, *module.outputs):
                port = getattr(module, name)
                port.transport = make_transport(
                    f"{namespace}/{type(module).__name__}/{name}", port.type
                )
        adapter.color_image.transport = camera.color_image.transport
        adapter.feedback.transport = feedback.feedback.transport
        cleanup.callback(camera.color_image.transport.subscribe(capture))
        cleanup.callback(
            adapter.observation.subscribe(lambda obs: observations.append(obs.sequence))
        )
        feedback.start()
        adapter.start()
        camera.build()
        camera.start()
        process = camera._process
        deadline = time.monotonic() + args.seconds
        with condition:
            while time.monotonic() < deadline:
                if process is not None and process.poll() is not None:
                    raise RuntimeError(f"Camera exited early: {process.returncode}")
                condition.wait(min(0.5, max(0.0, deadline - time.monotonic())))
        status = adapter.get_observation_status()
        feedback_status = feedback.get_status()

    snapshot = None
    if last_image is not None:
        snapshot = args.output / "camera.png"
        if not cv2.imwrite(str(snapshot), last_image.data[:, :, ::-1]):
            raise RuntimeError("Could not save RGB snapshot")
    report = {
        "adapter": status,
        "feedback": feedback_status,
        "rgb_frames": len(ages),
        "rgb_hz": None
        if first_received is None or last_received is None or last_received == first_received
        else (len(ages) - 1) / (last_received - first_received),
        "camera_source_age_s": None
        if not ages
        else {
            "min": float(np.min(ages)),
            "median": float(np.median(ages)),
            "max": float(np.max(ages)),
        },
        "snapshot": None if snapshot is None else snapshot.name,
        "camera_return_code": None if process is None else process.poll(),
        "service_observations": len(observations),
        "scope": "camera and subscriber-only diagnostics; no controller/task start",
        "mapping_and_skew": "provisional diagnostic settings; hardware not commissioned",
    }
    (args.output / "result.json").write_text(json.dumps(report, indent=2) + "\n")
    print("OBSERVATION_PROBE_RESULT " + json.dumps(report), flush=True)
    return (
        0
        if (
            len(ages) >= 20
            and status.get("accepted_images", 0) >= 20
            and not observations
            and report["camera_return_code"] == 0
            and status.get("state") == "waiting"
        )
        else 2
    )


if __name__ == "__main__":
    raise SystemExit(main())
