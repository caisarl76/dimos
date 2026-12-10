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

"""Head camera of the G1: frames from pc2's ``g1_head_camera_server.py`` as ``color_image``.

That server is a separate process on pc2 (it only opens the camera). It sends ZMQ PUB
text messages: JSON ``{"timestamps": {name: t}, "images": {name: base64 JPEG}}``. The
JPEG holds the RGB array as is, so the decoded array is RGB without conversion. A
message can hold more streams (``<name>_ir``); this module takes one.

Frames get the receive time: the pc2 clock is not synchronised with the workstation
(990 s apart on 2026-12-03), and consumers judge freshness by ``ts``. There is no
depth and no camera_info on this link.
"""

from __future__ import annotations

import asyncio
import base64
import binascii
from collections.abc import AsyncIterator
from contextlib import suppress
import json

import numpy as np
from pydantic import Field
import zmq
import zmq.asyncio

from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import Out
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# One 640x480 quality-80 frame is about 100 kB of base64; two streams fit with room.
MAX_MESSAGE_BYTES = 4_000_000


def decode_frame(message: str, name: str) -> np.ndarray:
    """The RGB array of stream ``name``; ValueError for anything else."""
    import cv2

    try:
        encoded = json.loads(message)["images"][name]
        jpeg = np.frombuffer(base64.b64decode(encoded, validate=True), np.uint8)
    except (ValueError, KeyError, TypeError, binascii.Error) as exc:
        raise ValueError(f"no stream {name!r} in the camera message: {exc!r}") from exc
    if jpeg.size == 0:
        raise ValueError(f"stream {name!r} is empty")
    try:
        frame = cv2.imdecode(jpeg, cv2.IMREAD_COLOR)
    except cv2.error as exc:
        raise ValueError(f"stream {name!r} is not a JPEG image: {exc}") from exc
    if frame is None:
        raise ValueError(f"stream {name!r} is not a JPEG image")
    return frame


class G1HeadCameraConfig(ModuleConfig):
    # Required: where the camera server publishes, e.g. tcp://127.0.0.1:5555 on pc2.
    endpoint: str = Field(min_length=1)
    # The server's --name.
    stream: str = "egocentric"


class G1HeadCamera(Module):
    """Read-only: one SUB socket, no camera device, no robot command."""

    config: G1HeadCameraConfig
    color_image: Out[Image]

    async def main(self) -> AsyncIterator[None]:
        with zmq.asyncio.Context() as context, context.socket(zmq.SUB) as socket:
            socket.setsockopt(zmq.LINGER, 0)
            socket.setsockopt(zmq.CONFLATE, 1)  # always the latest frame
            socket.setsockopt(zmq.MAXMSGSIZE, MAX_MESSAGE_BYTES)
            socket.setsockopt_string(zmq.SUBSCRIBE, "")
            socket.connect(self.config.endpoint)
            task = asyncio.create_task(self._receive(socket))
            try:
                yield
            finally:
                task.cancel()
                with suppress(asyncio.CancelledError):
                    await task

    async def _receive(self, socket: zmq.asyncio.Socket) -> None:
        invalid = 0
        while True:
            message = await socket.recv_string()
            try:
                frame = decode_frame(message, self.config.stream)
            except ValueError as exc:
                invalid += 1
                if invalid in (1, 100) or invalid % 1000 == 0:
                    logger.warning("head camera message dropped", count=invalid, error=str(exc))
                continue
            self.color_image.publish(
                Image.from_numpy(frame, format=ImageFormat.RGB, frame_id="head_camera")
            )
