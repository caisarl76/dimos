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

"""Fakes for tests without a robot: the SONIC deploy, the policy server, the camera and the VLM server.

Everything binds or connects on 127.0.0.1 with ports the caller chooses. Each fake has `start()` and `stop()` (and is a
context manager); `stop()` joins the thread and closes the sockets (linger 0).

`FakeDeploy` copies the deploy `e182107` where the design relies on it (`zmq_manager.hpp`, `zmq_endpoint_interface.hpp`,
`output_interface.hpp`, `zmq_output_handler.hpp`):

- Three subscribers on the reference port, as the deploy has: `command`, `planner` and `pose`. They deliver
  independently, so a command and a pose packet sent one after the other can be seen in either order.
- Mode-only commands: a command for the mode that is already active does nothing. `start` and `stop` flags are OR-ed in
  the callback; `stop` ends control. Control starts with the first `start` flag; before that only `robot_config`
  is published on the feedback port, no `g1_debug` state.
- POSE entry (`PrepareManagedStream`): the previous source (planner) keeps the reference until a usable pose packet. A
  packet buffered before the command counts only when it is strictly younger than 100 ms at that moment; any valid v4
  packet received while the hand-off is pending completes it. No packet in `handoff_limit_s` (5 s): control stops with
  `stop_reason = "pose_handoff_timeout"`.
- PLANNER entry: arm and hand targets are cleared; the planner initializes (`planner_init_s`) without needing a planner
  packet; until then the previous source keeps the reference, `planner_reference_active` is 0 and
  `reference_heading_quat` is empty. Not ready in `planner_limit_s` (5 s): stop with `"planner_init_timeout"`. A planner
  message is applied once, and only while it is younger than 1 s counted from its processing time. A hold with
  `harness_planner_hold_enabled` is kept after its message expires. In POSE a planner message is only buffered
  (unverified against the real deploy: whether it also moves the arms there is a MuJoCo check).
- Feedback (`g1_debug` + msgpack, every 20 ms), the fields the consumers read: `index`, `ros_timestamp`, `base_quat`,
  `base_quat_measured`, `body_q`, `body_dq`, `body_q_measured`, `body_q_measured_motor` (motor order, 29),
  `body_q_target`, `left_hand_q`, `right_hand_q`, `left_hand_q_measured`, `right_hand_q_measured`,
  `left_hand_q_target` and `right_hand_q_target` (this tick), `last_left_hand_action` and `last_right_hand_action` (one
  tick older), `left_hand_feedback_valid` and `right_hand_feedback_valid`, `harness_planner_hold_enabled` ([1.0]),
  `token_state` (the planner token in PLANNER, the received token in POSE, zeros before any reference),
  `planner_reference_active` ([0.0] or [1.0]), `reference_heading_quat` (4 values only while the planner owns the
  reference), `motor_torque` (29), `motor_temperature` (58) and the plain extras of the real message.
  These are the fields `lerobot_sonic_policy.lerobot_state` (`body_q`, `left_hand_q`, `right_hand_q`),
  `harness_control._compatible_feedback` (`body_q_measured_motor`, `harness_planner_hold_enabled`, the measured hands and
  their valid flags, `index`) and `planner_heading_frame` (`planner_reference_active`, `reference_heading_quat`) read at 6a92e49.
- Joints: the arm command is the rest pose plus `ARM_GAIN` times the token (POSE), the held upper body (PLANNER with a
  hold) or the rest pose (PLANNER without one); the measured joints follow it by `FOLLOW` per tick.
"""

from collections.abc import Callable
import http.server
import json
import math
import threading
import time
from typing import Any

import cv2
import msgpack  # type: ignore[import-untyped]
import numpy as np
from numpy.typing import NDArray
import zmq

from dimos.robot.unitree.g1.handover.planner_hold import G1_UPPER_BODY_JOINT_INDICES

HEADER_SIZE = 1280
TICK_S = 0.02
PLANNER_USABLE_S = 1.0
FRESH_PACKET_S = 0.1
ARM_GAIN = 0.1
FOLLOW = 0.5
N_BODY = 29
FIRST_UPPER_MOTOR = 12  # waist 12-14, left arm 15-21, right arm 22-28
FIRST_ARM_MOTOR = 15
PLANNER_TOKEN: tuple[float, ...] = tuple(
    float(v) for v in (0.3 * np.cos(np.arange(64) * 0.1)).astype(np.float32)
)
HEADING_YAW = 0.3
_DTYPES = {"f32": "<f4", "f64": "<f8", "i32": "<i4", "i64": "<i8", "u8": "u1", "bool": "?"}
Floats = NDArray[np.float64]


def _unpack_packed(
    raw: bytes, topic: bytes, versions: tuple[int, ...]
) -> tuple[int, dict[str, Any]]:
    """Decode `[topic][1280-byte JSON header][fields]`; ValueError for anything the deploy would not decode."""
    start = len(topic)
    if not raw.startswith(topic) or len(raw) < start + HEADER_SIZE:
        raise ValueError("bad topic or header length")
    try:
        header = json.loads(raw[start : start + HEADER_SIZE].split(b"\0", 1)[0])
    except ValueError as exc:
        raise ValueError("bad header") from exc
    if (
        not isinstance(header, dict)
        or header.get("endian") != "le"
        or header.get("v") not in versions
        or not isinstance(header.get("fields"), list)
    ):
        raise ValueError("bad header content")
    offset = start + HEADER_SIZE
    out: dict[str, Any] = {}
    for field in header["fields"]:
        try:
            name, dtype, shape = field["name"], np.dtype(_DTYPES[field["dtype"]]), field["shape"]
            count = math.prod(shape)
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("bad field") from exc
        if (
            not isinstance(name, str)
            or name in out
            or any(type(n) is not int or n < 0 for n in shape)
        ):
            raise ValueError("bad field")
        size = count * dtype.itemsize
        if offset + size > len(raw):
            raise ValueError("truncated field")
        out[name] = np.frombuffer(raw[offset : offset + size], dtype).reshape(shape).copy()
        offset += size
    if offset != len(raw):
        raise ValueError("trailing bytes")
    return int(header["v"]), out


def _vector(parsed: dict[str, Any], name: str, size: int) -> Floats | None:
    if name not in parsed:
        return None
    value = np.asarray(parsed[name], np.float64).reshape(-1)
    if value.shape != (size,) or not np.isfinite(value).all():
        raise ValueError(f"{name}: need {size} finite values")
    return value


class _PlannerMessage:
    def __init__(
        self, t: float, upper: Floats | None, left: Floats | None, right: Floats | None
    ) -> None:
        self.t, self.upper, self.left, self.right = t, upper, left, right
        self.valid = True


class FakeDeploy:
    """A deploy that behaves like `e182107` for the mode, hand-off, limit and feedback rules the design relies on.

    `received` holds `(monotonic time, kind, fields)` for every command, planner and pose message that arrived and
    decoded (kind `"command"`, `"planner"` or `"pose"`); a message dropped on purpose is not in it. `rejected` holds
    `(time, topic, reason)` for messages that did not decode.
    """

    def __init__(
        self,
        reference_port: int,
        feedback_port: int,
        *,
        planner_init_s: float = 0.1,
        handoff_limit_s: float = 5.0,
        planner_limit_s: float = 5.0,
        config_period_s: float = 0.25,
    ) -> None:
        self.reference_port, self.feedback_port = reference_port, feedback_port
        self.planner_init_s = planner_init_s
        self.handoff_limit_s = handoff_limit_s
        self.planner_limit_s = planner_limit_s
        self.config_period_s = config_period_s
        self.received: list[tuple[float, str, dict[str, Any]]] = []
        self.rejected: list[tuple[float, str, str]] = []
        self.hand_valid = True
        self.hold_enabled = True
        self.motor_torque: list[float] = [0.0] * N_BODY
        self.subscribed_topics = (b"command", b"planner", b"pose")
        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._ready = threading.Event()
        self._error: BaseException | None = None
        self._thread: threading.Thread | None = None
        self._drop_commands = 0
        self._drop_planner = 0
        self._planner_delay = 0.0
        self._inbox: list[tuple[float, _PlannerMessage]] = []
        self._push_offset, self._push_until = 0.0, 0.0
        self.planner_token = np.array(PLANNER_TOKEN)  # the planner's live token; a test may move it
        self._reset()

    # ---- state ------------------------------------------------------------------------------------------------

    def _reset(self) -> None:
        self.stopped = False
        self.stop_reason: str | None = None
        self.mode = "planner"  # ManagedMode, default PLANNER
        self.index = 0
        self.ref_source = "none"  # who owns the reference: none, pose or planner
        self._cmd: tuple[bool, bool, bool] | None = None  # accumulated (start, stop, planner)
        self._start_flag = self._stop_flag = False
        self._started = False  # operator_state.start: control has started
        self._starting = False
        self._transition_requested = False
        self._planner_enabled = self._planner_initialized = False
        self._enabled_at = 0.0
        self._init_started: float | None = None
        self._use_stream = False
        self._handoff_pending = False
        self._handoff_started = 0.0
        self._pose_buf: dict[str, Any] | None = None
        self._pose_has_new = False
        self._pose_t: float | None = None
        self._pose_token = np.zeros(64)
        self._pose_left, self._pose_right = np.zeros(7), np.zeros(7)
        self._planner_msg: _PlannerMessage | None = None
        self._has_upper = self._has_hand = False
        self._buf_upper = np.zeros(17)
        self._buf_left, self._buf_right = np.zeros(7), np.zeros(7)
        self._q = np.zeros(N_BODY)
        self._hand_q = (np.zeros(7), np.zeros(7))
        self._prev_target = (np.zeros(7), np.zeros(7))
        self._inbox = []
        self._next_config = 0.0

    @property
    def planner_active(self) -> bool:
        return self.ref_source == "planner"

    # ---- test controls ----------------------------------------------------------------------------------------

    def restart(self) -> None:
        """The deploy process restarted: the index starts again at 0 and there is no state before the next engage."""
        with self._lock:
            self._reset()

    def drop_next_command(self) -> None:
        """The next command that arrives is lost."""
        with self._lock:
            self._drop_commands += 1

    def drop_next_planner(self, n: int = 1) -> None:
        """The next `n` planner messages that arrive are lost."""
        with self._lock:
            self._drop_planner += n

    def push_arm(self, rad: float, seconds: float) -> None:
        """The measured arm joints (motors 15-28) read `rad` more for `seconds`, then are back at the target."""
        with self._lock:
            self._push_offset, self._push_until = rad, time.monotonic() + seconds

    def delay_processing(self, seconds: float) -> None:
        """Planner messages are processed `seconds` after they arrive (their 1 s of use counts from then)."""
        with self._lock:
            self._planner_delay = seconds

    # ---- thread ------------------------------------------------------------------------------------------------

    def start(self) -> "FakeDeploy":
        self._thread = threading.Thread(target=self._run, name="fake-deploy", daemon=True)
        self._thread.start()
        if not self._ready.wait(5) or self._error is not None:
            raise RuntimeError(f"fake deploy did not start: {self._error}")
        return self

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(5)
            self._thread = None

    def __enter__(self) -> "FakeDeploy":
        return self.start()

    def __exit__(self, *exc: object) -> None:
        self.stop()

    def _run(self) -> None:
        context = zmq.Context.instance()
        sockets: dict[bytes, Any] = {}
        pub: Any = None
        try:
            for topic in self.subscribed_topics:
                sock = context.socket(zmq.SUB)
                sock.setsockopt(zmq.LINGER, 0)
                sock.setsockopt(zmq.SUBSCRIBE, topic)
                sock.connect(f"tcp://127.0.0.1:{self.reference_port}")
                sockets[topic] = sock
            pub = context.socket(zmq.PUB)
            pub.setsockopt(zmq.LINGER, 0)
            pub.bind(f"tcp://127.0.0.1:{self.feedback_port}")
        except BaseException as exc:
            self._error = exc
            self._ready.set()
            for sock in sockets.values():
                sock.close()
            if pub is not None:
                pub.close()
            return
        self._ready.set()
        poller = zmq.Poller()
        for sock in sockets.values():
            poller.register(sock, zmq.POLLIN)
        next_tick = time.monotonic() + TICK_S
        try:
            while not self._stop_event.is_set():
                wait = max(0.0, min(next_tick - time.monotonic(), 0.005))
                ready = dict(poller.poll(int(wait * 1000)))
                with self._lock:
                    now = time.monotonic()
                    for topic, sock in sockets.items():
                        if sock in ready:
                            self._drain(topic, sock, now)
                    self._process_inbox(time.monotonic())
                    if now >= next_tick:
                        self._tick(now, pub)
                        next_tick += TICK_S
                        if next_tick < now:
                            next_tick = now + TICK_S
        finally:
            for sock in sockets.values():
                sock.close()
            pub.close()

    def _drain(self, topic: bytes, sock: Any, now: float) -> None:
        while True:
            try:
                raw = sock.recv(zmq.NOBLOCK)
            except zmq.Again:
                return
            {b"command": self._on_command, b"planner": self._on_planner, b"pose": self._on_pose}[
                topic
            ](bytes(raw), now)

    # ---- callbacks (the subscriber threads of the deploy) ------------------------------------------------------

    def _reject(self, now: float, topic: str, why: str) -> None:
        self.rejected.append((now, topic, why))

    def _on_command(self, raw: bytes, now: float) -> None:
        try:
            _, fields = _unpack_packed(raw, b"command", (1,))
            start, stop, planner = (
                bool(fields[k].reshape(-1)[0]) for k in ("start", "stop", "planner")
            )
        except (ValueError, KeyError, IndexError) as exc:
            self._reject(now, "command", str(exc))
            return
        if self._drop_commands > 0:
            self._drop_commands -= 1
            return
        self.received.append((now, "command", {"start": start, "stop": stop, "planner": planner}))
        # Accumulate start/stop with OR, the mode is the newest command's.
        old = self._cmd or (False, False, planner)
        self._cmd = (old[0] or start, old[1] or stop, planner)

    def _on_planner(self, raw: bytes, now: float) -> None:
        try:
            _, fields = _unpack_packed(raw, b"planner", (1,))
            upper = _vector(fields, "upper_body_position", 17)
            left = _vector(fields, "left_hand_joints", 7)
            right = _vector(fields, "right_hand_joints", 7)
            mode = int(fields["mode"].reshape(-1)[0])
        except (ValueError, KeyError, IndexError) as exc:
            self._reject(now, "planner", str(exc))
            return
        if self._drop_planner > 0:
            self._drop_planner -= 1
            return
        self.received.append(
            (
                now,
                "planner",
                {
                    "mode": mode,
                    "upper_body_position": None if upper is None else upper.tolist(),
                    "left_hand_joints": None if left is None else left.tolist(),
                    "right_hand_joints": None if right is None else right.tolist(),
                },
            )
        )
        message = _PlannerMessage(now + self._planner_delay, upper, left, right)
        self._inbox.append((message.t, message))

    def _process_inbox(self, now: float) -> None:
        due = [m for t, m in self._inbox if t <= now]
        self._inbox = [(t, m) for t, m in self._inbox if t > now]
        for message in due:
            # The callback: write the buffers and stamp the processing time.
            if message.upper is not None:
                self._buf_upper = message.upper
            if message.left is not None:
                self._buf_left = message.left
            if message.right is not None:
                self._buf_right = message.right
            message.t = now
            self._planner_msg = message

    def _on_pose(self, raw: bytes, now: float) -> None:
        parsed: dict[str, Any] | None
        try:
            version, fields = _unpack_packed(raw, b"pose", (1, 3, 4))
            parsed = {"version": version, **fields}
            self.received.append(
                (
                    now,
                    "pose",
                    {
                        "version": version,
                        "frame_index": None
                        if "frame_index" not in fields
                        else int(fields["frame_index"].reshape(-1)[0]),
                        "token_state": fields["token_state"].reshape(-1).tolist()
                        if "token_state" in fields
                        else None,
                    },
                )
            )
        except (ValueError, KeyError, IndexError) as exc:
            self._reject(now, "pose", str(exc))
            parsed = None  # buffered all the same; it will not decode
        self._pose_buf, self._pose_has_new, self._pose_t = parsed, True, now

    # ---- the control tick ---------------------------------------------------------------------------------------

    def _stop(self, reason: str) -> None:
        self.stopped, self.stop_reason = True, reason

    def _tick(self, now: float, pub: Any) -> None:
        self._apply_command(now)
        if not self.stopped and self._stop_flag:
            self._stop("stop_command")
        if self.stopped:
            return
        if self._start_flag and not self._started:
            self._started = self._starting = True
        if not self._started:
            if now >= self._next_config:
                self._next_config = now + self.config_period_s
                pub.send(
                    b"robot_config" + msgpack.packb({"robot": "g1_fake", "fake": True}), zmq.NOBLOCK
                )
            return
        if self.mode == "planner":
            self._planner_tick(now)
        else:
            self._pose_tick(now)
        if self.stopped:
            return
        self._advance(now)
        pub.send(b"g1_debug" + msgpack.packb(self._feedback(now)), zmq.NOBLOCK)
        self.index += 1

    def _apply_command(self, now: float) -> None:
        if self._cmd is None:
            return
        start, stop, planner = self._cmd
        self._cmd = None
        self._start_flag = self._start_flag or start
        self._stop_flag = self._stop_flag or stop
        new_mode = "planner" if planner else "pose"
        if new_mode == self.mode:
            return  # a command for the active mode does nothing
        self._init_started = None
        if new_mode == "planner":
            # Targets belong to one planner session; the pose stream keeps control until the planner commits.
            self._has_upper = self._has_hand = False
            self._use_stream = self._handoff_pending = False  # SuspendManagedStream
            self._transition_requested = True
        else:
            if self.ref_source != "planner" and self._planner_enabled:
                self._planner_enabled = self._planner_initialized = (
                    False  # an abandoned initialization
                )
            fresh = (
                self._pose_t is not None
                and self._pose_has_new
                and now - self._pose_t < FRESH_PACKET_S
            )
            if not fresh:
                self._pose_has_new, self._pose_buf, self._pose_t = False, None, None
            self._use_stream, self._handoff_pending, self._handoff_started = True, True, now
            if self._planner_msg is not None:
                self._planner_msg.valid = False  # entering POSE drops the buffered planner message
            self._transition_requested = False
        self.mode = new_mode

    def _planner_tick(self, now: float) -> None:
        starting, self._starting = self._starting, False
        begin = self._transition_requested or starting
        self._transition_requested = False
        message = self._planner_msg
        if message is not None and message.valid and now - message.t < PLANNER_USABLE_S:
            self._has_upper = message.upper is not None
            self._has_hand = message.left is not None or message.right is not None
            message.valid = False  # applied once
        # Older than 1 s: the deploy resets the movement; the harness hold keeps the arm and hand targets.
        if begin:
            if not self._planner_enabled:
                self._planner_enabled, self._planner_initialized, self._enabled_at = (
                    True,
                    False,
                    now,
                )
            self._init_started = now
        if self._init_started is None:
            return
        if (
            self._planner_enabled
            and not self._planner_initialized
            and now - self._enabled_at >= self.planner_init_s
        ):
            self._planner_initialized = True
        if self._planner_initialized:
            self.ref_source = "planner"
            self._init_started = None
        elif now - self._init_started > self.planner_limit_s:
            self._stop("planner_init_timeout")

    def _pose_tick(self, now: float) -> None:
        self._starting = False
        if self._handoff_pending and now - self._handoff_started > self.handoff_limit_s:
            self._stop("pose_handoff_timeout")
            return
        if not (self._use_stream and self._pose_has_new):
            return
        self._pose_has_new = False
        parsed = self._pose_buf
        try:
            if parsed is None or parsed["version"] != 4:
                raise ValueError("not a v4 packet")
            token = _vector(parsed, "token_state", 64)
            if token is None:
                raise ValueError("no token")
            left, right = (
                _vector(parsed, "left_hand_joints", 7),
                _vector(parsed, "right_hand_joints", 7),
            )
        except (ValueError, KeyError) as exc:
            self._reject(now, "pose", f"not usable: {exc}")
            return
        if self._handoff_pending:
            self._planner_enabled = self._planner_initialized = False
            self._handoff_pending = False
        self.ref_source = "pose"
        self._pose_token = token
        if left is not None:
            self._pose_left = left
        if right is not None:
            self._pose_right = right

    # ---- joints and feedback ------------------------------------------------------------------------------------

    def _targets(self) -> tuple[Floats, Floats, Floats, Floats]:
        """(arm command for all 29 motors, token, left hand target, right hand target) of this tick."""
        command = np.zeros(N_BODY)
        if self.ref_source == "pose":
            command[FIRST_UPPER_MOTOR:] += ARM_GAIN * self._pose_token[: N_BODY - FIRST_UPPER_MOTOR]
            return command, self._pose_token, self._pose_left, self._pose_right
        zeros = np.zeros(7)
        if self.ref_source == "planner":
            if self._has_upper:
                command[G1_UPPER_BODY_JOINT_INDICES] = self._buf_upper
            left, right = (self._buf_left, self._buf_right) if self._has_hand else (zeros, zeros)
            return command, self.planner_token.copy(), left, right
        return command, np.zeros(64), zeros, zeros

    def _advance(self, now: float) -> None:
        command, self._token, self._target_left, self._target_right = self._targets()
        self._command = command
        self._q += FOLLOW * (command - self._q)
        for hand_q, target in zip(
            self._hand_q, (self._target_left, self._target_right), strict=True
        ):
            hand_q += FOLLOW * (target - hand_q)

    def _feedback(self, now: float) -> dict[str, Any]:
        measured = self._q.copy()
        if now < self._push_until:
            measured[FIRST_ARM_MOTOR:] += self._push_offset
        left_q, right_q = (h.tolist() for h in self._hand_q)
        active = self.planner_active
        quat = [math.cos(HEADING_YAW / 2), 0.0, 0.0, math.sin(HEADING_YAW / 2)]
        message = {
            "control_loop_type": "cpp",
            "index": self.index,
            "ros_timestamp": time.time(),
            "base_quat": quat,
            "base_quat_measured": quat,
            "base_ang_vel": [0.0] * 3,
            "body_torso_quat": quat,
            "body_torso_ang_vel": [0.0] * 3,
            "body_q": measured.tolist(),
            "body_dq": [0.0] * N_BODY,
            "body_q_measured": measured.tolist(),
            "body_q_measured_motor": measured.tolist(),
            "body_q_target": self._command.tolist(),
            "left_hand_q": left_q,
            "left_hand_dq": [0.0] * 7,
            "right_hand_q": right_q,
            "right_hand_dq": [0.0] * 7,
            "left_hand_q_measured": left_q,
            "right_hand_q_measured": right_q,
            "left_hand_q_target": self._target_left.tolist(),
            "right_hand_q_target": self._target_right.tolist(),
            "last_left_hand_action": self._prev_target[0].tolist(),
            "last_right_hand_action": self._prev_target[1].tolist(),
            "left_hand_feedback_age_ns": 5_000_000 if self.hand_valid else -1,
            "right_hand_feedback_age_ns": 5_000_000 if self.hand_valid else -1,
            "left_hand_feedback_valid": self.hand_valid,
            "right_hand_feedback_valid": self.hand_valid,
            "last_action": [0.0] * N_BODY,
            "token_state": self._token.tolist(),
            "motor_temperature": [30.0] * 58,
            "motor_torque": list(self.motor_torque),
            "harness_planner_hold_enabled": [1.0 if self.hold_enabled else 0.0],
            "planner_reference_active": [1.0 if active else 0.0],
            "reference_heading_quat": quat if active else [],
        }
        self._prev_target = (self._target_left.copy(), self._target_right.copy())
        return message


# ---- policy server ---------------------------------------------------------------------------------------------


class _Worker:
    """A thread that runs `_serve` until `stop()`; `start()` waits until it is ready."""

    name = "fake"

    def __init__(self) -> None:
        self._stop_event = threading.Event()
        self._ready = threading.Event()
        self._error: BaseException | None = None
        self._thread: threading.Thread | None = None

    def _serve(self) -> None:
        raise NotImplementedError

    def _close(self) -> None:
        pass

    def _run(self) -> None:
        try:
            self._serve()
        except BaseException as exc:
            self._error = exc
        finally:
            self._ready.set()

    def start(self) -> Any:
        self._thread = threading.Thread(target=self._run, name=self.name, daemon=True)
        self._thread.start()
        if not self._ready.wait(5) or self._error is not None:
            raise RuntimeError(f"{self.name} did not start: {self._error}")
        return self

    def stop(self) -> None:
        self._stop_event.set()
        self._close()
        if self._thread is not None:
            self._thread.join(5)
            self._thread = None

    def __enter__(self) -> Any:
        return self.start()

    def __exit__(self, *exc: object) -> None:
        self.stop()


class FakePolicyServer(_Worker):
    """The LeRobot SONIC policy server (ZMQ REP, msgpack): `info` and `chunk`.

    `rows(n)` gives the [T, 78] chunk for the n-th chunk request (0 based). `requests` keeps every request decoded
    (`op`, and for a chunk `states`, `task`, the JPEG bytes per key). `delay_s` is slept before each answer.
    """

    name = "fake-policy-server"

    def __init__(
        self,
        port: int,
        rows: Callable[[int], NDArray[Any]],
        model: str,
        *,
        image_key: str = "ego_view",
        image_shape: tuple[int, int, int] = (3, 48, 64),
        delay_s: float = 0.0,
    ) -> None:
        super().__init__()
        self.port, self.rows, self.model = port, rows, model
        self.image_key, self.image_shape, self.delay_s = image_key, image_shape, delay_s
        self.requests: list[dict[str, Any]] = []
        self._chunks = 0

    def _answer(self, request: Any) -> dict[str, Any]:
        op = request.get("op") if isinstance(request, dict) else None
        if op == "info":
            return {
                "image_keys": [self.image_key],
                "n_obs": 1,
                "shapes": {self.image_key: list(self.image_shape)},
                "model": self.model,
            }
        if op == "chunk":
            chunk = np.asarray(self.rows(self._chunks), np.float32)
            self._chunks += 1
            return {"chunk": chunk.tobytes(), "shape": list(chunk.shape), "latency_s": 0.01}
        return {"error": f"unknown op {op!r}"}

    def _serve(self) -> None:
        sock = zmq.Context.instance().socket(zmq.REP)
        sock.setsockopt(zmq.LINGER, 0)
        try:
            sock.bind(f"tcp://127.0.0.1:{self.port}")
            self._ready.set()
            while not self._stop_event.is_set():
                if not sock.poll(10):
                    continue
                request = msgpack.unpackb(sock.recv(), raw=False)
                self.requests.append(request)
                if self.delay_s:
                    time.sleep(self.delay_s)
                sock.send(msgpack.packb(self._answer(request), use_bin_type=True))
        finally:
            sock.close()


# ---- camera ----------------------------------------------------------------------------------------------------


class FakeCamera(_Worker):
    """The composed camera server: a PUB socket sending msgpack `{"timestamps": {key: t}, "images": {key: jpeg}}`.

    The JPEG is raw bytes (the BGR frame as cv2 writes it). The timestamp is `time.time()` and advances on every
    message. `pause()` stops the stream (the camera went silent); `resume()` goes on. `sent` counts messages.
    """

    name = "fake-camera"

    def __init__(self, port: int, key: str = "ego_view", fps: float = 30) -> None:
        super().__init__()
        self.port, self.key, self.fps = port, key, fps
        self.sent = 0
        self._paused = threading.Event()
        self._sock: Any = None

    def pause(self) -> None:
        self._paused.set()

    def resume(self) -> None:
        self._paused.clear()

    def _frame(self) -> bytes:
        image = np.zeros((48, 64, 3), np.uint8)
        image[..., 2] = 200  # BGR: a red frame
        image[:, : 1 + self.sent % 60, 1] = 255  # a green bar that grows, so frames differ
        return bytes(cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes())

    def _serve(self) -> None:
        self._sock = zmq.Context.instance().socket(zmq.PUB)
        self._sock.setsockopt(zmq.LINGER, 0)
        try:
            self._sock.bind(f"tcp://127.0.0.1:{self.port}")
            self._ready.set()
            last = 0.0
            while not self._stop_event.wait(1.0 / self.fps):
                if self._paused.is_set():
                    continue
                stamp = max(time.time(), last + 1e-6)  # strictly advancing
                last = stamp
                message = {"timestamps": {self.key: stamp}, "images": {self.key: self._frame()}}
                self._sock.send(msgpack.packb(message, use_bin_type=True), zmq.NOBLOCK)
                self.sent += 1
        finally:
            self._sock.close()


# ---- VLM -------------------------------------------------------------------------------------------------------


class FakeVlm(_Worker):
    """An OpenAI-style `/v1/chat/completions` server. `answer(messages)` gives the reply text; `requests` keeps every
    request body."""

    name = "fake-vlm"

    def __init__(self, port: int, answer: Callable[[list[Any]], str]) -> None:
        super().__init__()
        self.port, self.answer = port, answer
        self.requests: list[dict[str, Any]] = []
        self._server: http.server.HTTPServer | None = None

    def _make_handler(self) -> type[http.server.BaseHTTPRequestHandler]:
        outer = self

        class Handler(http.server.BaseHTTPRequestHandler):
            def do_POST(self) -> None:
                body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                if not self.path.endswith("/chat/completions"):
                    self.send_error(404)
                    return
                outer.requests.append(body)
                try:
                    text = outer.answer(body["messages"])
                except Exception:
                    self.send_error(500)
                    return
                reply = {
                    "id": "fake",
                    "object": "chat.completion",
                    "created": 0,
                    "model": body.get("model", "fake"),
                    "choices": [
                        {
                            "index": 0,
                            "finish_reason": "stop",
                            "message": {"role": "assistant", "content": text},
                        }
                    ],
                }
                data = json.dumps(reply).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def log_message(self, format: str, *args: Any) -> None:
                pass

        return Handler

    def _serve(self) -> None:
        self._server = http.server.HTTPServer(("127.0.0.1", self.port), self._make_handler())
        self._ready.set()
        self._server.serve_forever(poll_interval=0.02)

    def _close(self) -> None:
        if self._server is not None:
            self._server.shutdown()

    def stop(self) -> None:
        super().stop()
        if self._server is not None:
            self._server.server_close()
            self._server = None


def prime(send: Callable[[bytes], None], deploy: FakeDeploy, timeout: float = 5.0) -> None:
    """Make sure the deploy's three subscribers are connected to a PUB sender: send one invalid message on each topic
    (the deploy rejects them and changes nothing) until `deploy.rejected` has all three topics."""
    deadline = time.monotonic() + timeout
    while {topic for _, topic, _ in deploy.rejected} < {"command", "planner", "pose"}:
        if time.monotonic() > deadline:
            raise TimeoutError("the fake deploy did not connect")
        for topic in deploy.subscribed_topics:
            send(topic + b"junk")
        time.sleep(0.02)
