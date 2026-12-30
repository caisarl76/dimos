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

"""Relay messages between the DimOS module and the key console, and their sockets.

Module to console (PUSH to PULL): `Hello`, `Control`, `Frame`. Console to module (PUB to SUB, conflated): `Status`.
Every message is one msgpack map with a type tag `t`. `unpack` refuses unknown keys, missing keys, wrong types and
non-finite numbers. See the design, "Relay messages".
"""

from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
import fcntl
import math
import os
from pathlib import Path
import stat
from typing import Any, Literal

import msgpack  # type: ignore[import-untyped]
import zmq

from dimos.robot.unitree.g1.handover.planner_hold import PlannerHold

Mode = Literal["none", "planner", "pose", "pending_pose", "pending_planner"]
MODES = ("none", "planner", "pose", "pending_pose", "pending_planner")
FreezeCause = Literal["human", "guard"]
ModeRequest = Literal["pose", "planner"]
FRAME_HWM = 4
# Nothing that can move the robot is written later than this after the clock of the tick that decided it: three
# 50 Hz periods. Used by the console (pose packet, planner hold, mode command) and the module (frame).
SEND_LATE_S = 0.06


class ConsoleRunning(RuntimeError):  # noqa: N818
    """Another console already holds the lock of this relay folder."""


# ---- folder, endpoints, lock ------------------------------------------------------------------------------------


def runtime_dir() -> Path:
    """`$XDG_RUNTIME_DIR/dimos-g1-handover`, else `/tmp/dimos-g1-handover-<uid>`; made with mode 0700."""
    base = os.environ.get("XDG_RUNTIME_DIR")
    path = (
        Path(base) / "dimos-g1-handover" if base else Path(f"/tmp/dimos-g1-handover-{os.getuid()}")
    )
    path.mkdir(mode=0o700, parents=True, exist_ok=True)
    info = path.stat()
    if info.st_uid != os.getuid():
        raise PermissionError(f"{path} belongs to another user")
    if stat.S_IMODE(info.st_mode) != 0o700:
        path.chmod(0o700)
    return path


def frames_endpoint(directory: Path | str) -> str:
    return f"ipc://{directory}/frames"


def status_endpoint(directory: Path | str) -> str:
    return f"ipc://{directory}/status"


class ConsoleLock:
    """flock on `<dir>/console.lock`: one console per relay folder. The lock ends with the process."""

    def __init__(self, directory: Path | str) -> None:
        self.path = Path(directory) / "console.lock"
        self._fd: int | None = None

    def acquire(self) -> None:
        fd = os.open(self.path, os.O_RDWR | os.O_CREAT, 0o600)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            os.close(fd)
            raise ConsoleRunning(f"another console holds {self.path}") from None
        self._fd = fd

    def release(self) -> None:
        if self._fd is not None:
            os.close(self._fd)
            self._fd = None

    def __enter__(self) -> "ConsoleLock":
        self.acquire()
        return self

    def __exit__(self, *exc: object) -> None:
        self.release()


# ---- messages ---------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Snapshot:
    """What the module's controller reports **after** a frame (`LoopController.snapshot`)."""

    phase: str
    stage: str | None
    frozen_stage: str | None
    cursor: tuple[str, int, int] | None  # (label, index, length) of the commander's head segment
    planner: tuple[float, ...] | None  # planner token, 64
    stance_hands: tuple[float, ...] | None  # 14
    trial_no: int | None


@dataclass(frozen=True)
class PosePacket:
    token: tuple[float, ...]  # 64
    hands: tuple[float, ...]  # 14: left 7, right 7


HoldPacket = PlannerHold


@dataclass(frozen=True)
class Hello:
    console_run: str
    session: str
    run_started: float
    snapshot: Snapshot | None = None


@dataclass(frozen=True)
class Control:
    console_run: str
    session: str
    keepalive: bool = False
    stop_request: bool = False
    release: tuple[str, int | None] | None = None  # (freeze id, cancel_seq)
    trial_started: int | None = None


@dataclass(frozen=True)
class Frame:
    console_run: str
    session: str
    seq: int
    snapshot: Snapshot
    pose: PosePacket | None = None
    planner_hold: PlannerHold | None = None
    mode_request: ModeRequest | None = None
    freeze: str | None = None


@dataclass(frozen=True)
class Status:
    console_run: str
    tick: int
    accepted: str | None = None
    executed_seq: int | None = None
    dropped_seq: int | None = None
    last_packet: PosePacket | PlannerHold | None = None
    engaged: bool = False
    mode: Mode = "none"
    freeze_id: str | None = None
    freeze_cause: FreezeCause | None = None
    recovery: bool = False
    retired: list[str] = field(
        default_factory=list
    )  # sessions this console retired (the newest ones)
    fault: str | None = None
    waiting: list[str] = field(default_factory=list)
    session_dir: str | None = None
    start_latch: bool = False


Message = Hello | Control | Frame | Status

# ---- wire checks ------------------------------------------------------------------------------------------------


def _bad(name: str) -> ValueError:
    return ValueError(f"relay message: bad {name}")


def _is_int(v: Any) -> bool:
    return type(v) is int


def _is_num(v: Any) -> bool:
    return not isinstance(v, bool) and isinstance(v, int | float) and math.isfinite(v)


def _num(v: Any, name: str) -> float:
    if not _is_num(v):
        raise _bad(name)
    return float(v)


def _int(v: Any, name: str) -> int:
    if not _is_int(v):
        raise _bad(name)
    return int(v)


def _bool(v: Any, name: str) -> bool:
    if type(v) is not bool:
        raise _bad(name)
    return v


def _str(v: Any, name: str) -> str:
    if not isinstance(v, str):
        raise _bad(name)
    return v


def _opt(check: Callable[[Any, str], Any], v: Any, name: str) -> Any:
    return None if v is None else check(v, name)


def _vec(v: Any, name: str, size: int | None = None) -> tuple[float, ...]:
    if not isinstance(v, list | tuple) or (size is not None and len(v) != size):
        raise _bad(name)
    return tuple(_num(x, name) for x in v)


def _keys(data: Any, names: set[str]) -> Mapping[str, Any]:
    if not isinstance(data, dict) or set(data) != names | {"t"}:
        raise ValueError("relay message: unknown or missing keys")
    return data


def _snapshot_to_wire(s: Snapshot | None) -> dict[str, Any] | None:
    if s is None:
        return None
    return {
        "phase": s.phase,
        "stage": s.stage,
        "frozen_stage": s.frozen_stage,
        "cursor": None if s.cursor is None else list(s.cursor),
        "planner": None if s.planner is None else list(s.planner),
        "stance_hands": None if s.stance_hands is None else list(s.stance_hands),
        "trial_no": s.trial_no,
    }


def _snapshot_from_wire(d: Any, name: str = "snapshot") -> Snapshot | None:
    if d is None:
        return None
    names = {"phase", "stage", "frozen_stage", "cursor", "planner", "stance_hands", "trial_no"}
    if not isinstance(d, dict) or set(d) != names:
        raise _bad(name)
    cursor = d["cursor"]
    if cursor is not None:
        if not isinstance(cursor, list | tuple) or len(cursor) != 3:
            raise _bad(name)
        cursor = (_str(cursor[0], name), _int(cursor[1], name), _int(cursor[2], name))
    return Snapshot(
        phase=_str(d["phase"], name),
        stage=_opt(_str, d["stage"], name),
        frozen_stage=_opt(_str, d["frozen_stage"], name),
        cursor=cursor,
        planner=None if d["planner"] is None else _vec(d["planner"], name, 64),
        stance_hands=None if d["stance_hands"] is None else _vec(d["stance_hands"], name, 14),
        trial_no=_opt(_int, d["trial_no"], name),
    )


def _pose_to_wire(p: PosePacket | None) -> dict[str, Any] | None:
    return None if p is None else {"token": list(p.token), "hands": list(p.hands)}


def _pose_from_wire(d: Any) -> PosePacket | None:
    if d is None:
        return None
    if not isinstance(d, dict) or set(d) != {"token", "hands"}:
        raise _bad("pose")
    return PosePacket(_vec(d["token"], "token", 64), _vec(d["hands"], "hands", 14))


def _hold_to_wire(h: PlannerHold | None) -> dict[str, Any] | None:
    if h is None:
        return None
    return {
        "upper_body": list(h.upper_body),
        "left_hand": list(h.left_hand),
        "right_hand": list(h.right_hand),
        "yaw": h.yaw,
        "measured": list(h.measured),
        "feedback_index": h.feedback_index,
    }


def _hold_from_wire(d: Any) -> PlannerHold | None:
    if d is None:
        return None
    names = {"upper_body", "left_hand", "right_hand", "yaw", "measured", "feedback_index"}
    if not isinstance(d, dict) or set(d) != names:
        raise _bad("hold")
    return PlannerHold(
        upper_body=_vec(d["upper_body"], "upper_body", 17),
        left_hand=_vec(d["left_hand"], "left_hand", 7),
        right_hand=_vec(d["right_hand"], "right_hand", 7),
        yaw=_num(d["yaw"], "yaw"),
        measured=_vec(d["measured"], "measured", 17),
        feedback_index=_int(d["feedback_index"], "feedback_index"),
    )


def _packet_to_wire(p: PosePacket | PlannerHold | None) -> dict[str, Any] | None:
    if p is None:
        return None
    if isinstance(p, PosePacket):
        return {"kind": "pose", **(_pose_to_wire(p) or {})}
    return {"kind": "hold", **(_hold_to_wire(p) or {})}


def _packet_from_wire(d: Any) -> PosePacket | PlannerHold | None:
    if d is None:
        return None
    if not isinstance(d, dict):
        raise _bad("last_packet")
    body = {k: v for k, v in d.items() if k != "kind"}
    if d.get("kind") == "pose":
        return _pose_from_wire(body)
    if d.get("kind") == "hold":
        return _hold_from_wire(body)
    raise _bad("last_packet")


def _release_from_wire(v: Any) -> tuple[str, int | None] | None:
    if v is None:
        return None
    if not isinstance(v, list | tuple) or len(v) != 2:
        raise _bad("release")
    return (_str(v[0], "release"), _opt(_int, v[1], "release"))


def _one_of(v: Any, allowed: tuple[str, ...], name: str) -> Any:
    if v not in allowed:
        raise _bad(name)
    return v


def to_wire(msg: Message) -> dict[str, Any]:
    if isinstance(msg, Hello):
        return {
            "t": "hello",
            "console_run": msg.console_run,
            "session": msg.session,
            "run_started": msg.run_started,
            "snapshot": _snapshot_to_wire(msg.snapshot),
        }
    if isinstance(msg, Control):
        return {
            "t": "control",
            "console_run": msg.console_run,
            "session": msg.session,
            "keepalive": msg.keepalive,
            "stop_request": msg.stop_request,
            "release": None if msg.release is None else list(msg.release),
            "trial_started": msg.trial_started,
        }
    if isinstance(msg, Frame):
        return {
            "t": "frame",
            "console_run": msg.console_run,
            "session": msg.session,
            "seq": msg.seq,
            "snapshot": _snapshot_to_wire(msg.snapshot),
            "pose": _pose_to_wire(msg.pose),
            "planner_hold": _hold_to_wire(msg.planner_hold),
            "mode_request": msg.mode_request,
            "freeze": msg.freeze,
        }
    return {
        "t": "status",
        "console_run": msg.console_run,
        "tick": msg.tick,
        "accepted": msg.accepted,
        "executed_seq": msg.executed_seq,
        "dropped_seq": msg.dropped_seq,
        "last_packet": _packet_to_wire(msg.last_packet),
        "engaged": msg.engaged,
        "mode": msg.mode,
        "freeze_id": msg.freeze_id,
        "freeze_cause": msg.freeze_cause,
        "recovery": msg.recovery,
        "fault": msg.fault,
        "waiting": list(msg.waiting),
        "retired": list(msg.retired),
        "session_dir": msg.session_dir,
        "start_latch": msg.start_latch,
    }


def from_wire(data: Any) -> Message:
    kind = data.get("t") if isinstance(data, dict) else None
    if kind == "hello":
        d = _keys(data, {"console_run", "session", "run_started", "snapshot"})
        return Hello(
            _str(d["console_run"], "console_run"),
            _str(d["session"], "session"),
            _num(d["run_started"], "run_started"),
            _snapshot_from_wire(d["snapshot"]),
        )
    if kind == "control":
        d = _keys(
            data,
            {"console_run", "session", "keepalive", "stop_request", "release", "trial_started"},
        )
        return Control(
            _str(d["console_run"], "console_run"),
            _str(d["session"], "session"),
            _bool(d["keepalive"], "keepalive"),
            _bool(d["stop_request"], "stop_request"),
            _release_from_wire(d["release"]),
            _opt(_int, d["trial_started"], "trial_started"),
        )
    if kind == "frame":
        d = _keys(
            data,
            {
                "console_run",
                "session",
                "seq",
                "snapshot",
                "pose",
                "planner_hold",
                "mode_request",
                "freeze",
            },
        )
        snapshot = _snapshot_from_wire(d["snapshot"])
        if snapshot is None:
            raise _bad("snapshot")
        mode_request = d["mode_request"]
        if mode_request is not None:
            _one_of(mode_request, ("pose", "planner"), "mode_request")
        return Frame(
            _str(d["console_run"], "console_run"),
            _str(d["session"], "session"),
            _int(d["seq"], "seq"),
            snapshot,
            _pose_from_wire(d["pose"]),
            _hold_from_wire(d["planner_hold"]),
            mode_request,
            _opt(_str, d["freeze"], "freeze"),
        )
    if kind == "status":
        d = _keys(
            data,
            {
                "console_run",
                "tick",
                "accepted",
                "executed_seq",
                "dropped_seq",
                "last_packet",
                "engaged",
                "mode",
                "freeze_id",
                "freeze_cause",
                "recovery",
                "fault",
                "waiting",
                "retired",
                "session_dir",
                "start_latch",
            },
        )
        waiting, retired = d["waiting"], d["retired"]
        if not isinstance(waiting, list):
            raise _bad("waiting")
        if not isinstance(retired, list):
            raise _bad("retired")
        cause = d["freeze_cause"]
        if cause is not None:
            _one_of(cause, ("human", "guard"), "freeze_cause")
        return Status(
            console_run=_str(d["console_run"], "console_run"),
            tick=_int(d["tick"], "tick"),
            accepted=_opt(_str, d["accepted"], "accepted"),
            executed_seq=_opt(_int, d["executed_seq"], "executed_seq"),
            dropped_seq=_opt(_int, d["dropped_seq"], "dropped_seq"),
            last_packet=_packet_from_wire(d["last_packet"]),
            engaged=_bool(d["engaged"], "engaged"),
            mode=_one_of(d["mode"], MODES, "mode"),
            freeze_id=_opt(_str, d["freeze_id"], "freeze_id"),
            freeze_cause=cause,
            recovery=_bool(d["recovery"], "recovery"),
            fault=_opt(_str, d["fault"], "fault"),
            waiting=[_str(w, "waiting") for w in waiting],
            retired=[_str(r, "retired") for r in retired],
            session_dir=_opt(_str, d["session_dir"], "session_dir"),
            start_latch=_bool(d["start_latch"], "start_latch"),
        )
    raise ValueError("relay message: unknown type")


def pack(msg: Message) -> bytes:
    """Raises ValueError for a non-finite number or a field of the wrong type (the message is checked as unpack does)."""
    data = to_wire(msg)
    from_wire(data)
    return bytes(msgpack.packb(data, use_bin_type=True))


def unpack(data: bytes) -> Message:
    try:
        decoded = msgpack.unpackb(
            data, raw=False, strict_map_key=True, max_array_len=256, max_map_len=32
        )
    except (msgpack.UnpackException, ValueError, TypeError) as exc:
        raise ValueError("relay message: not msgpack") from exc
    return from_wire(decoded)


# ---- sockets ----------------------------------------------------------------------------------------------------


class ModuleEnd:
    """The module's sockets: `frames` PUSH (IMMEDIATE, so nothing queues for a console that is not there; high-water
    mark 4; never blocks) and `status` SUB with CONFLATE (only the newest status is kept)."""

    def __init__(self, directory: Path | str) -> None:
        context = zmq.Context.instance()
        self.frames = context.socket(zmq.PUSH)
        self.frames.setsockopt(zmq.LINGER, 0)
        self.frames.setsockopt(zmq.SNDHWM, FRAME_HWM)
        self.frames.setsockopt(zmq.IMMEDIATE, 1)
        self.frames.connect(frames_endpoint(directory))
        self.status = context.socket(zmq.SUB)
        self.status.setsockopt(zmq.LINGER, 0)
        self.status.setsockopt(zmq.CONFLATE, 1)
        self.status.setsockopt(zmq.SUBSCRIBE, b"")
        self.status.connect(status_endpoint(directory))

    def send(
        self, msg: Hello | Control | Frame, go: Callable[[], bool] | None = None
    ) -> bool | None:
        """False when the message was not sent (no console connected, or the queue is full); the caller keeps it.
        `go` is asked after the packing, right before the socket write; when it says no, nothing is written and the
        answer is None (refused)."""
        data = pack(msg)
        if go is not None and not go():
            return None
        try:
            self.frames.send(data, zmq.NOBLOCK)
        except zmq.Again:
            return False
        return True

    def recv_status(self) -> Status | None:
        try:
            data = self.status.recv(zmq.NOBLOCK)
        except zmq.Again:
            return None
        try:
            msg = unpack(data)
        except ValueError:
            return None
        return msg if isinstance(msg, Status) else None

    def close(self) -> None:
        self.frames.close()
        self.status.close()

    def __enter__(self) -> "ModuleEnd":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()


class ConsoleEnd:
    """The console's sockets: `frames` PULL and `status` PUB, both bound. Both are bound by the console only."""

    def __init__(self, directory: Path | str) -> None:
        context = zmq.Context.instance()
        self.frames = context.socket(zmq.PULL)
        self.frames.setsockopt(zmq.LINGER, 0)
        self.status = context.socket(zmq.PUB)
        self.status.setsockopt(zmq.LINGER, 0)
        self.status.setsockopt(
            zmq.CONFLATE, 1
        )  # a slow module gets the newest status, never a stale one
        self.frames.bind(frames_endpoint(directory))
        self.status.bind(status_endpoint(directory))

    def recv(self) -> list[Hello | Control | Frame]:
        """All messages waiting, in order. A message that does not pass `unpack` is dropped."""
        out: list[Hello | Control | Frame] = []
        while True:
            try:
                data = self.frames.recv(zmq.NOBLOCK)
            except zmq.Again:
                return out
            try:
                msg = unpack(data)
            except ValueError:
                continue
            if not isinstance(msg, Status):
                out.append(msg)

    def publish(self, status: Status) -> None:
        try:
            self.status.send(pack(status), zmq.NOBLOCK)
        except zmq.Again:
            pass

    def close(self) -> None:
        self.frames.close()
        self.status.close()

    def __enter__(self) -> "ConsoleEnd":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()
