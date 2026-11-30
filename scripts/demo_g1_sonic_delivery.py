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

"""Bounded delivery-freshness probe: native camera and DDS readers only.

No service, inference, controller client or command writer is constructed.
Run with an idle camera on the same PC2 host as all receivers and the adapter.
The selected hand slot order and timing budgets remain commissioning inputs.
"""

from __future__ import annotations

import argparse
from contextlib import ExitStack
from dataclasses import asdict
import json
from pathlib import Path
import threading
import time
from typing import Any, Literal
from uuid import uuid4

import cv2
from cyclonedds.domain import DomainParticipant
from cyclonedds.qos import Policy, Qos
from cyclonedds.sub import DataReader
from cyclonedds.topic import Topic
import numpy as np
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import HandState_, LowState_

from dimos.core.global_config import global_config
from dimos.core.transport_factory import make_transport
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.protocol.service.zenohservice import LOOPBACK_LISTEN, ZenohConfig, default_session_pool
from dimos.robot.unitree.g1.sonic_delivery_observation import (
    SonicCameraDelivery,
    SonicJointDelivery,
)
from dimos.robot.unitree.g1.sonic_delivery_observation_module import SonicDeliveryObservationModule
from dimos.robot.unitree.g1.sonic_observation import SonicDeliveryStamp, SonicObservation

TOPICS: dict[Literal["body", "left_hand", "right_hand"], tuple[str, Any, int]] = {
    "body": ("rt/lowstate", LowState_, 29),
    "left_hand": ("rt/dex3/left/state", HandState_, 7),
    "right_hand": ("rt/dex3/right/state", HandState_, 7),
}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", required=True)
    parser.add_argument(
        "--left-hand-slot-names",
        required=True,
        help="seven comma-separated policy joint names in DDS slot order",
    )
    parser.add_argument(
        "--right-hand-slot-names",
        required=True,
        help="seven comma-separated policy joint names in DDS slot order",
    )
    parser.add_argument("--max-delivery-span", type=float, required=True)
    parser.add_argument("--seconds", type=float, default=8)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not np.isfinite(args.seconds) or not 2 <= args.seconds <= 30:
        parser.error("seconds must be between 2 and 30")
    session_config = ZenohConfig()
    if (
        global_config.transport != "zenoh"
        or session_config.connect
        or session_config.multicast_interface != "lo"
        or session_config.listen_endpoints != [LOOPBACK_LISTEN]
    ):
        parser.error("requires isolated loopback Zenoh with no peers")
    args.output.mkdir(parents=True, exist_ok=False)
    session_id = uuid4().hex
    lock = threading.Lock()
    counts = dict.fromkeys(("camera", *TOPICS), 0)
    camera_rejected = invalid_dds = 0
    observations: list[dict[str, Any]] = []
    last_image: Image | None = None
    callback_error: str | None = None
    camera_process = None
    final_status: dict[str, Any] = {}

    with ExitStack() as cleanup:
        cleanup.callback(default_session_pool.close_all)
        adapter = SonicDeliveryObservationModule(
            left_hand_slot_names=tuple(args.left_hand_slot_names.split(",")),
            right_hand_slot_names=tuple(args.right_hand_slot_names.split(",")),
            max_delivery_span_seconds=args.max_delivery_span,
        )
        cleanup.callback(adapter.stop)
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
            session=ZenohConfig(
                connect=[], listen=[LOOPBACK_LISTEN], scouting=False, scouting_interface="lo"
            ),
        )
        cleanup.callback(camera.stop)
        for module in (camera, adapter):
            for name in (*module.inputs, *module.outputs):
                port = getattr(module, name)
                module.set_transport(
                    name,
                    make_transport(
                        f"delivery-probe/{session_id}/{type(module).__name__}/{name}", port.type
                    ),
                )

        def on_camera(image: Image) -> None:
            nonlocal camera_rejected, last_image, callback_error
            received_at = time.monotonic()
            try:
                if image.format != ImageFormat.RGB or image.frame_id != "d435_color_optical_frame":
                    with lock:
                        camera_rejected += 1
                    return
                sample = SonicCameraDelivery(
                    image.data,
                    SonicDeliveryStamp(
                        f"native-camera/{session_id}/{image.frame_id}",
                        float(image.ts),
                        received_at,
                    ),
                )
                adapter.camera_delivery.transport.publish(sample)
                with lock:
                    counts["camera"] += 1
                    last_image = image.copy()
            except Exception as exc:
                with lock:
                    callback_error = f"{type(exc).__name__}: {exc}"

        def on_observation(obs: SonicObservation) -> None:
            with lock:
                observations.append(
                    {
                        "sequence": obs.sequence,
                        "observed_at": obs.observed_at,
                        "time_basis": obs.time_basis,
                        "adapter_output_age_s": time.monotonic() - obs.observed_at,
                        "delivery_stamps": [asdict(s) for s in obs.delivery_stamps or ()],
                    }
                )

        cleanup.callback(camera.color_image.transport.subscribe(on_camera))
        cleanup.callback(adapter.observation.subscribe(on_observation))
        # SDK initialization creates a participant/domain, never robot clients.
        ChannelFactoryInitialize(0, args.interface)
        participant = DomainParticipant(0)
        qos = Qos(
            Policy.Reliability.BestEffort, Policy.Durability.Volatile, Policy.History.KeepLast(1)
        )
        readers = {
            group: DataReader(participant, Topic(participant, topic, dtype), qos=qos)
            for group, (topic, dtype, _) in TOPICS.items()
        }
        adapter.start()
        camera.build()
        camera.start()
        camera_process = camera._process
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            if camera_process is not None and camera_process.poll() is not None:
                raise RuntimeError(f"camera exited early: {camera_process.returncode}")
            with lock:
                if callback_error is not None:
                    raise RuntimeError(callback_error)
            for group, reader in readers.items():
                batch = reader.take(1)
                received_at = time.monotonic()
                for state in batch:
                    info = state.sample_info
                    if not info.valid_data:
                        invalid_dds += 1
                        continue
                    sample = SonicJointDelivery(
                        group,
                        tuple(float(m.q) for m in state.motor_state[: TOPICS[group][2]]),
                        SonicDeliveryStamp(
                            f"dds-reader/{session_id}/{info.publication_handle}",
                            int(info.source_timestamp),
                            received_at,
                        ),
                    )
                    getattr(adapter, f"{group}_delivery").transport.publish(sample)
                    with lock:
                        counts[group] += 1
            time.sleep(0.005)
        final_status = adapter.get_observation_status()
    # Standalone process exit releases the read-only DDS participants.
    if last_image is not None and not cv2.imwrite(
        str(args.output / "camera.png"), last_image.data[:, :, ::-1]
    ):
        raise RuntimeError("could not save camera snapshot")
    report = {
        "adapter": final_status,
        "received": counts,
        "invalid_dds_samples": invalid_dds,
        "rejected_camera_frames": camera_rejected,
        "observations": observations,
        "camera_return_code": None if camera_process is None else camera_process.poll(),
        "scope": "native camera and state readers only; no service, inference or commands",
        "receiver_times": "camera Python subscription callback and DDS take completion, before forwarding",
        "source_markers": "camera source timestamp and DDS publication timestamp; not measurement identities",
        "source_ids": "native camera session and DDS publication handles scoped to this receiver session",
        "limitations": "acquisition age/skew, earlier queue delay, physical finger mapping and task readiness unverified",
    }
    (args.output / "result.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k != "observations"}, indent=2))
    return (
        0
        if observations and final_status["state"] == "fresh" and report["camera_return_code"] == 0
        else 2
    )


if __name__ == "__main__":
    raise SystemExit(main())
