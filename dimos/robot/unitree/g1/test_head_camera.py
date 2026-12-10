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

import base64
import json
import time

import cv2
import numpy as np
import pytest
import zmq

from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.robot.unitree.g1.head_camera import G1HeadCamera, decode_frame


def camera_message(rgb: np.ndarray, name: str = "egocentric") -> str:
    """What g1_head_camera_server.py sends: the RGB array JPEG-encoded as it is."""
    _, jpeg = cv2.imencode(".jpg", rgb, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
    return json.dumps(
        {"timestamps": {name: 1.0}, "images": {name: base64.b64encode(jpeg).decode("ascii")}}
    )


def red_frame() -> np.ndarray:
    rgb = np.zeros((48, 64, 3), np.uint8)
    rgb[..., 0] = 250  # red in RGB order
    return rgb


def test_decode_keeps_rgb_order() -> None:
    frame = decode_frame(camera_message(red_frame()), "egocentric")
    assert frame.shape == (48, 64, 3)
    assert frame[..., 0].mean() > 200 and frame[..., 2].mean() < 50


@pytest.mark.parametrize(
    "message",
    [
        "not json",
        json.dumps({"images": {"other": "AAAA"}}),
        json.dumps({"images": {"egocentric": "***"}}),
        json.dumps({"images": {"egocentric": base64.b64encode(b"not a jpeg").decode()}}),
        json.dumps({"images": {"egocentric": ""}}),
        json.dumps([1, 2]),
    ],
)
def test_decode_rejects_bad_messages(message: str) -> None:
    with pytest.raises(ValueError):
        decode_frame(message, "egocentric")


EMPTY_FRAME = json.dumps({"images": {"egocentric": ""}})


@pytest.mark.parametrize("bad", ["garbage", EMPTY_FRAME])
def test_module_publishes_frames_with_receive_time(bad: str) -> None:
    context = zmq.Context()
    publisher = context.socket(zmq.PUB)
    port = publisher.bind_to_random_port("tcp://127.0.0.1")
    module = G1HeadCamera(endpoint=f"tcp://127.0.0.1:{port}")
    frames: list[Image] = []
    module.color_image.subscribe(lambda image: frames.append(image))
    try:
        module.start()
        deadline = time.monotonic() + 10
        # Two frames: the second comes after a bad message the receiver has seen.
        while len(frames) < 2 and time.monotonic() < deadline:
            publisher.send_string(bad)  # dropped, the stream goes on
            time.sleep(0.05)  # the latest-frame socket would otherwise skip it
            publisher.send_string(camera_message(red_frame()))
            time.sleep(0.05)
        assert len(frames) >= 2
        image = frames[0]
        assert image.format == ImageFormat.RGB and image.frame_id == "head_camera"
        assert image.data.shape == (48, 64, 3)
        # Server stamp 1.0 is ignored: the frame carries the receive time.
        assert abs(image.ts - time.time()) < 5
    finally:
        module.stop()
        publisher.close(linger=0)
        context.term()
