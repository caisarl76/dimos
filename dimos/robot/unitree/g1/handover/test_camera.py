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
import io
import threading

import cv2
import msgpack  # type: ignore[import-untyped]
import numpy as np
from PIL import Image

from dimos.robot.unitree.g1.handover.camera import CameraSnapshots, decode_camera_message


def jpeg_of(bgr_color=(10, 100, 200)) -> bytes:
    """A flat image whose BGR color is `bgr_color` (cv2 order), as the camera server would encode it."""
    frame = np.zeros((16, 24, 3), np.uint8)
    frame[:] = bgr_color
    return cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 95])[1].tobytes()


def message(payload, stamp=5.0, key="ego_view") -> bytes:
    packed = msgpack.packb(
        {"timestamps": {key: stamp}, "images": {key: payload}}, use_bin_type=True
    )
    assert isinstance(packed, bytes)
    return packed


def rgb(h=16, w=24, value=7) -> np.ndarray:
    return np.full((h, w, 3), value, np.uint8)


def test_raw_jpeg_flipped_to_rgb():
    stamp, frame = decode_camera_message(message(jpeg_of((10, 100, 200)), 5.5))
    assert stamp == 5.5 and frame.shape == (16, 24, 3) and frame.dtype == np.uint8
    assert np.abs(frame[8, 12].astype(int) - (200, 100, 10)).max() <= 3  # BGR on the wire, RGB here
    assert frame.flags["C_CONTIGUOUS"]


def test_base64_jpeg_not_flipped():
    text = base64.b64encode(jpeg_of((10, 100, 200))).decode()
    stamp, frame = decode_camera_message(message(text))
    assert (
        np.abs(frame[8, 12].astype(int) - (10, 100, 200)).max() <= 3
    )  # used as decoded, as the original did


def test_other_encodings_and_bad_messages_give_none():
    assert decode_camera_message(message({"nd": True})) is None
    assert decode_camera_message(message(jpeg_of(), key="head")) is None
    assert decode_camera_message(message(b"not a jpeg")) is None
    assert decode_camera_message(message(jpeg_of(), stamp=float("nan"))) is None
    assert decode_camera_message(b"\xc1garbage") is None
    assert decode_camera_message(message(jpeg_of(), key="head"), key="head") is not None


def test_repeated_timestamp_keeps_first_receive_time():
    cam = CameraSnapshots()
    cam.ingest(5.0, rgb(), now=100.0)
    first = cam.latest(100.0)
    cam.ingest(5.0, rgb(), now=100.3)
    again = cam.latest(100.3)
    assert first is not None and again is first and again.received_at == 100.0
    assert again.frame_id.endswith(":5.0") and again.rgb.shape == (16, 24, 3)
    assert cam.latest(100.51) is None  # the age counts from the first receive time
    cam.ingest(5.0, rgb(), now=100.52)
    assert cam.latest(100.52) is None


def test_backwards_timestamp_rejected_then_new_generation():
    cam = CameraSnapshots()
    cam.ingest(5.0, rgb(), now=1.0)
    old = cam.latest(1.0)
    cam.ingest(4.0, rgb(), now=1.1)  # goes back: rejected, the cached frame is cleared
    assert cam.latest(1.1) is None
    cam.ingest(4.0, rgb(), now=1.2)  # the same stamp again is still not an advance
    assert cam.latest(1.2) is None
    cam.ingest(4.5, rgb(), now=1.3)
    new = cam.latest(1.3)
    assert old is not None and new is not None
    assert (
        new.frame_id.endswith(":4.5") and new.frame_id.split(":")[0] != old.frame_id.split(":")[0]
    )


def test_old_frame_not_returned():
    cam = CameraSnapshots()
    cam.ingest(1.0, rgb(), now=10.0)
    assert cam.latest(10.5) is not None
    assert cam.latest(10.6) is None
    cam.ingest(2.0, rgb(), now=20.0)
    cam.ingest(3.0, rgb(), now=30.0)  # a first-time stamp is always received "now"
    assert cam.latest(30.0) is not None


def test_invalid_frame_and_drop_clear_the_snapshot():
    cam = CameraSnapshots()
    cam.ingest(1.0, rgb(), now=1.0)
    cam.ingest(2.0, np.zeros((4, 4), np.uint8), now=1.1)
    assert cam.latest(1.1) is None
    cam.ingest(3.0, rgb(), now=1.2)
    assert cam.latest(1.2) is not None
    cam.drop()
    assert cam.latest(1.2) is None


def test_jpeg_is_quality_85_of_the_frame():
    frame = np.random.default_rng(0).integers(0, 255, (16, 24, 3), dtype=np.uint8)
    cam = CameraSnapshots()
    cam.ingest(1.0, frame, now=1.0)
    snap = cam.latest(1.0)
    stream = io.BytesIO()
    Image.fromarray(frame).save(stream, format="JPEG", quality=85)
    assert snap is not None and snap.jpeg == stream.getvalue()


def test_latest_never_waits_for_the_ingesting_thread():
    """Codex branch review 8, finding 1: the ingestion holds its lock during the JPEG encoding. A reader (the status
    skill on the control thread) does not wait for it: it gets the newest finished snapshot."""
    cache = CameraSnapshots()
    cache.ingest(1.0, np.zeros((4, 4, 3), np.uint8), 10.0)
    done = threading.Event()

    def read() -> None:
        assert cache.latest(10.1) is not None
        done.set()

    with cache._lock:  # an ingestion in progress
        threading.Thread(target=read, daemon=True).start()
        assert done.wait(1.0)
