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

# Ported from GR00T-WholeBodyControl at 6a92e49 (Apache-2.0): gear_sonic/camera/sensor_server.py (ImageMessageSchema.deserialize)
# and gear_sonic/utils/inference/observation_snapshot.py (SensorFreshness, ObservationSnapshotCache).

"""Camera message decode and fresh JPEG snapshots of the ego view."""

import base64
from dataclasses import dataclass
import io
import math
import threading
from typing import Any
import uuid

import cv2
import msgpack  # type: ignore[import-untyped]
import numpy as np
from numpy.typing import NDArray
from PIL import Image

CAMERA_MAX_AGE_S = 0.5


def decode_camera_message(
    raw: bytes, key: str = "ego_view"
) -> tuple[float, NDArray[np.uint8]] | None:
    """(timestamp, RGB frame) of one msgpack camera message, or None.

    A raw JPEG (bytes) is turned from BGR to RGB; a base64 JPEG (str) is used as decoded, as the original did (it
    stays in cv2's BGR order). Any other encoding of the key gives None."""
    try:
        data = msgpack.unpackb(raw, raw=False)
        stamp = float(data["timestamps"][key])
        value = data["images"][key]
        if isinstance(value, bytes | bytearray):
            bgr = cv2.imdecode(np.frombuffer(value, dtype=np.uint8), cv2.IMREAD_COLOR)
            frame = None if bgr is None else bgr[..., ::-1]
        elif isinstance(value, str):
            frame = cv2.imdecode(
                np.frombuffer(base64.b64decode(value), dtype=np.uint8), cv2.IMREAD_COLOR
            )
        else:
            return None
    except (msgpack.UnpackException, ValueError, TypeError, KeyError, AttributeError, cv2.error):
        return None
    if frame is None or not math.isfinite(stamp):
        return None
    return stamp, np.ascontiguousarray(frame)


@dataclass(frozen=True)
class Snapshot:
    frame_id: str
    received_at: float
    jpeg: bytes
    rgb: NDArray[np.uint8]


class CameraSnapshots:
    """A repeated timestamp keeps the first receive time. The first timestamp that goes back is rejected and clears
    the cached frame; a new generation (a new frame id prefix) starts with the next advancing timestamp."""

    def __init__(self, max_age_s: float = CAMERA_MAX_AGE_S) -> None:
        self.max_age_s = max_age_s
        self._timestamp: float | None = None
        self._received_at: float | None = None
        self._generation = uuid.uuid4().hex
        self._snapshot: Snapshot | None = None
        self._lock = threading.Lock()

    def drop(self) -> None:
        """A message that could not be decoded: the cached frame is no longer fresh evidence."""
        with self._lock:
            self._received_at = None
            self._snapshot = None

    def ingest(self, timestamp: float, rgb: NDArray[np.uint8], now: float) -> None:
        with self._lock:
            self._snapshot = self._ingest(timestamp, rgb, now)

    def _ingest(self, stamp: float, rgb: NDArray[np.uint8], now: float) -> Snapshot | None:
        if not math.isfinite(stamp):
            self._received_at = None
            return None
        if self._timestamp is not None and stamp < self._timestamp:
            self._generation = uuid.uuid4().hex
            self._timestamp, self._received_at = stamp, None
            return None
        if self._timestamp != stamp:
            self._timestamp, self._received_at = stamp, now
        if self._received_at is None or not 0 <= now - self._received_at <= self.max_age_s:
            return None
        frame_id = f"{self._generation}:{self._timestamp}"
        if self._snapshot is not None and self._snapshot.frame_id == frame_id:
            return self._snapshot
        try:
            array: Any = np.asarray(rgb)
            if array.ndim != 3 or array.shape[2] != 3 or array.dtype != np.uint8:
                raise ValueError("Invalid RGB frame")
            stream = io.BytesIO()
            Image.fromarray(array).save(stream, format="JPEG", quality=85)
        except (TypeError, ValueError, OSError):
            return None
        return Snapshot(frame_id, self._received_at, stream.getvalue(), array.copy())

    def latest(self, now: float) -> Snapshot | None:
        snapshot = (
            self._snapshot
        )  # one reference read: no lock, so no reader ever waits for the ingesting thread
        if snapshot is None or max(0.0, now - snapshot.received_at) > self.max_age_s:
            return None
        return snapshot
