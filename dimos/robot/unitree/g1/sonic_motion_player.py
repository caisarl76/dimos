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

"""Play recorded whole-body G1 motions through the stock SONIC deploy, as the dance kit does.

Two classes: SonicMotionExecutor holds all of the execution as RPCs (no skill, no operator RPC);
it runs on a robot's PC2 in the fleet blueprint, where per-robot skills on the workstation call
it. SonicMotionPlayer is the single-robot module: the Executor plus today's skills, their tool
stream, and the operator RPCs engage/disengage. Both stay in this file because the tests patch
this module's globals (STOP_TIMEOUT_S, _cut_s, encode_pose_window).

The module owns the kit's link: a ZMQ PUB the deploy reads commands and references from, and a
SUB on the deploy's g1_debug feedback. A 50 Hz transmit thread sends planner idle while engaged,
or the running motion's ticks. Each motion has a supervisor thread for its music, the feedback
watch, and the final result. `_lock` guards every session call and every change of the running
motion; only the transmit thread holds it for long (one tick). A stop request never takes it:
it is recorded in Events and times (the run's, or the module's shutdown) and the transmit thread
applies it at the top of its next tick. No call that can block outside this module (the tool
stream) is made while `_lock` or `_lifecycle` is held, and no other thread waits for `_lock`
without a bound while it holds `_lifecycle`.

With `walk_enabled` (off by default) the operator can walk the robot between motions: the walk
skill records a short request, and the transmit thread turns it into slow-walk planner messages
while no motion runs. See "Operator walking" below for its limits.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
import contextlib
from dataclasses import dataclass, field
import errno
import functools
import hashlib
import io
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import threading
import time
from typing import IO, Any, ClassVar, Literal, TypeVar
import uuid
import wave

import msgpack  # type: ignore[import-untyped]
import numpy as np
from numpy.typing import NDArray
from pydantic import Field
import zmq

from dimos.agents.annotation import current_skill_context, skill
from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.agents.mcp.tool_stream import ToolStream
from dimos.constants import WORKER_SHUTDOWN_TIMEOUT
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.hosted.heartbeat import (
    RootHeartbeatGate,
    check_hosted_expiry,
    subscribe_root_heartbeat,
)
from dimos.hosted.machine import code_revision
from dimos.hosted.protocol import is_hosted_rpc_name
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.robot.unitree.g1.imported_gestures import HAND_DEFAULT
from dimos.robot.unitree.g1.sonic_arm_reference import ISAAC_FROM_MOTOR
from dimos.robot.unitree.g1.sonic_event_endpoint import serve_event
from dimos.robot.unitree.g1.sonic_feedback import (
    TOPIC,
    SonicFeedback,
    _planner_active,
    _quaternion,
)
from dimos.robot.unitree.g1.sonic_motion_core import (
    _HANDBACK_COMMAND_TICKS,
    RATE,
    Motion,
    MotionPlayer,
    MotionSession,
    _nlerp,
    load_motion,
)
from dimos.robot.unitree.g1.sonic_motion_fleet_core import DEX3_SUFFIX
from dimos.robot.unitree.g1.sonic_motion_local_control import serve as serve_local_control
from dimos.robot.unitree.g1.sonic_motion_sync import SyncSlot, Verdict
from dimos.robot.unitree.g1.sonic_navigation import (
    NavigationLimits,
    PlannerIntent,
    PlannerIntentTracker,
    _angle,
    _yaw,
)
from dimos.robot.unitree.g1.sonic_reference import (
    encode_command,
    encode_planner_idle,
    encode_planner_motion,
    encode_pose_window,
)
from dimos.robot.unitree.g1.sonic_show_link import USE, WAITING, Link, ShowServer
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

R_OPEN = np.array([0.0, 0.724, 0.0, 0.4, 0.0, 0.4, 0.0], np.float32)
L_OPEN = -R_OPEN  # Keeps the kit's -0.0 entries: the bytes match the kit's.
TOOL = "play_motion"
_PAUSED = "A motion is paused"  # the start of play_motion's reply then
# The play check: the deploy's reference frame must equal (within FOLLOW_TOL_RAD, float32 and
# the merger's rounding) one of the first FOLLOW_AHEAD_ROWS rows of the last FOLLOW_WINDOWS pose
# windows sent: the frames from 0.5 s ago to 0.3 s ahead. The deploy holds its frame `reserve`
# (46) frames before the end of the streamed buffer, so with look 60 it is at most 14 frames
# ahead of the newest window's row 0. FOLLOW_MISS_S of misses in a row ends the run.
FOLLOW_TOL_RAD = 0.05
FOLLOW_WINDOWS = 25
FOLLOW_AHEAD_ROWS = 16
FOLLOW_MISS_S = 0.2
# the dance check runner's non-final files (<name>.candidate.npz, <name>.previous.npz)
_NOT_FINAL = (".candidate", ".previous")
FRESH_S = 0.5  # Feedback older than this counts as lost; a flag older than this is stale.
_COMMAND_REPEATS = 5
_COMMAND_GAP_S = 0.1
_MUSIC_EARLY_EXIT_S = 0.5
_POLL_S = 0.01
# A failed pose send is a run error: the return to the start pose goes on from the last pose
# that was sent. If pose sends fail for POSE_SEND_FAILURE_BOUND_S in a row, no return can be
# commanded (the socket is dead): the run hands back to the planner as a last resort.
POSE_SEND_FAILURE_BOUND_S = 0.5
# Handback timers. Both start at t_h, the first planner-command send attempt of the handback.
# - Five planner commands, five ticks apart (the session's spacing); a command counts only once
#   its send returned. If sends keep failing, the handback gives up at t_h + SEND_FAILURE_BOUND_S.
# - The confirmation window runs in parallel, to t_h + confirm_s, never after the retries. Only
#   a planner_reference_active == [1] received after the first successful planner-command send
#   and inside the window confirms; the receive thread latches it (run.confirmed).
# - So the verdict is final at t_h + max(send-failure bound or the 5th success, confirm_s): the
#   tail after the settle is at most max(SEND_FAILURE_BOUND_S, confirm_s).
_HANDBACK_COMMANDS = len(_HANDBACK_COMMAND_TICKS)
_HANDBACK_SPACING = _HANDBACK_COMMAND_TICKS[1] - _HANDBACK_COMMAND_TICKS[0]
SEND_FAILURE_BOUND_S = 3.0
# The worker that hosts this module is SIGTERMed 10 s after shutdown starts (dimos/constants.py,
# python_worker.py). stop() waits at most STOP_TIMEOUT_S, so the module logs its own result
# before the kill; the margin also covers a stop during the speed ramp-up, which waits longer
# than max_stop_wait_s. A motion whose analysed worst ending (safe_ending_s) reaches
# STOP_TIMEOUT_S is refused at admission. After a stop request or an error, the handback starts
# no later than STOP_TIMEOUT_S - max(SEND_FAILURE_BOUND_S, confirm_s) - _CUT_MARGIN_S (an
# emergency return is cut short to keep that), so the verdict comes before stop() gives up.
WORKER_KILL_S = WORKER_SHUTDOWN_TIMEOUT
_ENDING_MARGIN_S = 1.0
STOP_TIMEOUT_S = WORKER_KILL_S - _ENDING_MARGIN_S
_CUT_MARGIN_S = 0.3
# stop(), on one clock from its entry: the result by STOP_TIMEOUT_S; if it is late, the transmit
# thread goes on (a handback in progress) until the run ends, to STOP_TIMEOUT_S +
# _HANDBACK_GRACE_S at most, while it still ticks; then short bounded cleanup.
_HANDBACK_GRACE_S = 0.7
_TX_STALL_S = 0.2  # no tick for this long: the transmit thread is stuck
# play_motion and stop_motion wait at most this long for the transmit thread to take a request.
_ACCEPT_S = 0.5
_HB_LAPSED = "The root heartbeat lapsed while the motion {what}."
_DETACHED = "paused at the robot: the person there holds it; nothing changed"
# engage and disengage answer within this bound: five sends 0.1 s apart (0.4 s), the disengage's
# stream stop 0.2 s later, and a short feedback check. Whatever is not sent by then is cancelled
# and never sent later; the reply says what was sent.
OPERATOR_REPLY_S = 1.0
_NOT_PROCESSED = "Not processed: the transmit thread is not responding; nothing was sent."
_IN_FLIGHT_WAIT_S = 0.1
_DISENGAGE_TAIL_S = 0.2  # the planner stream goes on this long after the fifth stop command  # at the bound, wait this long for a send in progress to return
# Two ticks never start closer than this (a late tick may not be made up with a short gap).
_MIN_TICK_GAP_S = 0.9 / RATE
# stop() waits this long for an admission or operator call in progress (all bounded: about 2 s
# for a disengage whose lock waits all time out is the longest) before it reads the running
# motion.
_LIFECYCLE_WAIT_S = 3.0
_STOP_REPLY_WAIT_S = _ACCEPT_S  # stop_motion waits this long for the transmit thread to apply it
# The deploy's switch to the planner needs this many valid state messages in a row reporting [1]
# (no valid [0] between): to end a motion (fewer are a stray, ignored) and to confirm the return
# (counted from the first successful planner-command send). The entry check does not use it.
PLANNER_SEEN_N = 3
# Everything after the transmit thread is released shares one absolute deadline: the worker
# kill (from stop() entry) less this margin.
_SHUTDOWN_MARGIN_S = 0.1
_LINGER_MS = 100  # PUB LINGER; never longer than the time left
_LEFT_POSE_MODE = "the deploy left pose mode by itself"
SYNC_BUSY = "A synchronized run is prepared or runs on this robot; nothing started."
_T = TypeVar("_T")
# Operator walking. One walk call is in force for config.walk_burst_s at most; the deploy itself
# goes to idle 1 s after its last planner message (zmq_manager.hpp, PLANNER_TIMEOUT), which covers
# a transmit thread that died. forward/backward are (sign of vx, 0), left/right (0, sign of wz).
# A walk call carries the caller's time.monotonic() at the key press (same host): its burst counts
# from that time, and a call that arrives late, or after a later stop or walk, is refused.
_WALKS: dict[str, tuple[int, int]] = {
    "forward": (1, 0),
    "backward": (-1, 0),
    "left": (0, 1),
    "right": (0, -1),
}
# A sync run's announcement: said this long after the commit at the earliest (the helper's own
# start-up), over this long before the hold, and ended this long before the dance at the latest.
_LINE_LEAD_S = 1.0
_LINE_GAP_S = 0.5
_LINE_CLEAR_S = 1.0
_LINE_KILL_S = 0.8  # under _LINE_CLEAR_S
_SHOW_ACCEPT_S = 0.5  # the show console's request waits at most this long for the same
_WALK_ACCEPT_S = 0.2  # walk waits at most this long for a play or operator call in progress
# A walk call older than this when it arrives is refused. So is one stamped ahead of this
# process's clock: on one host time.monotonic() is one clock, so that is no key console.
_WALK_FRESH_S = 0.3
_WALK_SWITCH_S = 30.0  # a repeated walk (walk's `since`) is refused this long after its switch
# A walking message's facing is at most this far (rad) from the measured heading, checked apart
# from the tracker (its own lead is 0.2 rad). A held standing heading further off than this is
# taken again from the measured heading instead of turning the robot to it.
_WALK_FACING_MAX = 0.35
_WALK_HOLD_MAX = 0.5
_WALK_REF_JUMP = 0.02  # rad: the planner's reference heading moved (NavigationLimits' threshold)

# Who makes a run's ticks: its session; the emergency return after an error; the module's handback.
Mode = Literal["session", "emergency", "handback"]
Rows = tuple[NDArray[np.float64], NDArray[np.float64]]  # joints [29] (motor order), quat [4]


def _describe(exc: Exception) -> str:
    return f"{type(exc).__name__}: {exc}"


class SonicMotionExecutorConfig(ModuleConfig):
    kit_dir: Path = Path("~/dance/kit")
    reference_port: int = 5556  # PUB bind, tcp://*:<port>
    feedback_endpoint: str = "tcp://localhost:5557"
    speed: float = 1.0  # 1.0 or 0.5
    hold_s: float = 2.0
    ramp_s: float = 0.3
    return_s: float = 2.0
    settle_s: float = 1.0
    look: int = 60
    music_volume: int = 30  # 0..100
    music_iface: str = "auto"
    confirm_s: float = 2.0  # wait for planner_reference_active == 1 after the first planner command
    # The return after freeze_motion: longer than return_s, as a freeze can stop in any pose
    # (one foot included). A tuning knob for the hardware test.
    freeze_return_s: float = 4.0
    # Fleet mode: the run's root heartbeat must keep arriving or a motion ends (design 6.7).
    require_root_heartbeat: bool = False
    root_heartbeat_expiry_seconds: float = Field(default=1.0, gt=0, allow_inf_nan=False)
    # Sim only: while this file exists, heartbeats are ignored.
    heartbeat_drop_flag: Path | None = None
    # The local control endpoint's port on 127.0.0.1 (design 6.8); None: no endpoint.
    local_control_port: int | None = None
    # The 12/23 event's sync endpoint (event sync design 4.8): one Wi-Fi address, one client
    # (the event workstation), the sync calls only. None: no endpoint.
    event_bind: str | None = None
    event_port: int = 7793
    event_allowed_ip: str | None = None
    # The show console's link on 127.0.0.1 (sonic_show_link.py). With it, a sync run is taken only
    # while a console is connected and waiting. None: no link and no such condition.
    show_port: int | None = None
    # The folder of the announcements (<line>.wav) a sync run may ask for before its dance.
    lines_dir: Path | None = None
    # Sync runs (design 6.5-6.7): the fleet's keepalive lease, and the music start trim.
    fleet_contact_expiry_s: float = Field(default=1.0, gt=0, allow_inf_nan=False)
    music_trim_s: float = 0.0
    # Sim only: a JSON file of test switches read per call (drop_commit, drop_cancel,
    # drop_requests, drop_answers, fail_stop_run, clock_offset_s).
    sync_test_switches: Path | None = None
    # The hold before a motion blends from the robot's measured joints to the motion's start
    # pose (sonic_motion_core, ENTER_*): SONIC's planner stands the robot in another pose than
    # the kit's start pose, and commanding that pose at once makes the robot jump. Off: the
    # start pose is commanded from the first tick, as the kit's player does.
    enter_blend: bool = True
    # Operator walking between motions (the walk skill). Off: the module never sends a walking
    # message and its planner idle bytes are the kit's. The yaw-rate bound is the
    # envelope sonic_navigation commissioned (0.20 rad/s). The speed goes to 0.40 m/s (the user's
    # choice after the event, 2026-12-23; 0.30 ran on 224 at the event; SONIC's SLOW_WALK itself
    # spans 0.1-0.8 m/s): above the 0.20 m/s sonic_navigation commissioned.
    walk_enabled: bool = False
    walk_speed: float = Field(default=0.40, ge=0.10, le=0.40)  # m/s, forward and backward
    walk_yaw_rate: float = Field(default=0.20, ge=0.05, le=0.20)  # rad/s, turn in place
    # One walk call moves the robot this long at most; the keys repeat the call to keep moving.
    walk_burst_s: float = Field(default=0.8, ge=0.1, le=1.0)
    # play_motion and disengage are refused until this long after the last walking message.
    walk_settle_s: float = Field(default=2.0, ge=1.0, le=10.0)
    # The first walk after an engage or a motion is refused if the robot's measured heading is
    # further than this (rad) from the planner's reference heading: standing under the kit's idle
    # it should be near zero, so more means the feedback is not what this module takes it for.
    # A tuning knob for the hardware test.
    walk_heading_tol: float = Field(default=0.3, gt=0.0, le=0.6)
    # Hand vector of every message: "fist" for a Dex3 robot (the deploy's default hand).
    hand_pose: Literal["open", "fist"] = "open"


class SonicMotionPlayerConfig(SonicMotionExecutorConfig):
    """The single-robot module's config: the Executor's fields, unchanged."""


def _confirms(t_h: float | None, first: float | None, recv_t: float, confirm_s: float) -> bool:
    """A [1] received at recv_t confirms the return: after the first successful planner-command
    send (a [1] cached before it never counts) and inside the window, to t_h + confirm_s."""
    return t_h is not None and first is not None and first < recv_t <= t_h + confirm_s


def _ones(count: int, active: bool) -> int:
    """The count of valid [1] messages in a row after one more valid state message."""
    return count + 1 if active else 0


def _planner_seen(count: int) -> bool:
    return count >= PLANNER_SEEN_N


def _measured_joints(payload: dict[str, Any], key: str = "body_q") -> NDArray[np.float64] | None:
    """One state message's measured joint positions (body_q: 29 values, motor order), or None
    when they are missing or bad. key="body_q_target": the joints of the reference frame the
    deploy follows now (the same order)."""
    q = payload.get(key)
    if not isinstance(q, list) or len(q) != 29:
        return None
    if not all(type(v) in (int, float) for v in q):
        return None
    joints = np.asarray(q, np.float64)
    return joints if np.isfinite(joints).all() else None


def _heading_feedback(payload: dict[str, Any], active: bool, now: float) -> SonicFeedback | None:
    """One state message's heading facts for the walk tracker: the planner flag and the two
    quaternions it reads. None when either quaternion is missing or bad (no walking then)."""
    try:
        measured = _quaternion(payload, "base_quat_measured")
        reference = _quaternion(payload, "reference_heading_quat")
    except Exception:
        return None
    return SonicFeedback(
        index=0,
        source_timestamp=None,
        received_at=time.time(),
        received_monotonic=now,
        body_q=(),
        body_dq=(),
        left_hand_q=(),
        left_hand_dq=(),
        right_hand_q=(),
        right_hand_dq=(),
        base_quat_measured=measured,
        reference_heading_quat=reference,
        planner_reference_active=active,
    )


def _step_confirm(
    count: int,
    active: bool,
    recv_t: float,
    t_h: float | None,
    first: float | None,
    confirm_s: float,
) -> tuple[int, bool]:
    """One valid state message for the return confirmation: the new count of [1] in a row
    received after the first successful planner-command send, and whether it confirms (the
    PLANNER_SEEN_N-th, received inside the window)."""
    if first is None or recv_t <= first:
        return 0, False  # A [1] cached before the first send never counts.
    count = _ones(count, active)
    return count, _planner_seen(count) and _confirms(t_h, first, recv_t, confirm_s)


def _tail_s(c: SonicMotionExecutorConfig) -> float:
    """The most the ending takes after the handback starts (see the handback timers)."""
    return max(SEND_FAILURE_BOUND_S, c.confirm_s)


def _cut_s(c: SonicMotionExecutorConfig) -> float:
    """From the shutdown request (stop()) or a run's first error to its latest handback. An
    ordinary stop (stop_motion) or a motion's own end has no cut."""
    return STOP_TIMEOUT_S - _tail_s(c) - _CUT_MARGIN_S


def safe_ending_s(max_stop_wait_s: float, c: SonicMotionExecutorConfig) -> float:
    """Analysed worst time from a stop request in play to the final verdict: the stop wait, the
    ramp-down, the return and settle, pose sends failing up to their bound, the handback tail,
    and the margin that keeps the cut-short ending's verdict before stop()'s timeout."""
    return (
        max_stop_wait_s
        + c.ramp_s
        + c.return_s
        + c.settle_s
        + POSE_SEND_FAILURE_BOUND_S
        + _tail_s(c)
        + _CUT_MARGIN_S
    )


@dataclass
class _Batch:
    """One operator call's five commands, 0.1 s apart. The transmit thread takes at most one per
    tick, when it is due; `lock` makes taking and cancelling exclusive (never held over a send)."""

    command: bytes
    t0: float
    engage: bool  # the planner stream starts with the first command
    disengage: bool  # the planner stream stops 0.2 s after the fifth, if all five were sent
    lock: threading.Lock = field(default_factory=threading.Lock)
    taken: int = 0  # handed to a send
    done: int = 0  # sends that returned
    sent: int = 0  # sends that succeeded
    cancelled: bool = False  # the caller's bound passed: nothing more is taken
    finished: threading.Event = field(default_factory=threading.Event)


@dataclass
class _Run:
    """One motion from admission to its reported result."""

    name: str
    motion: Motion
    player: MotionPlayer
    session: MotionSession
    music: tuple[Path, Path, str] | None  # helper, wav, interface
    play_id: str = field(default_factory=lambda: uuid.uuid4().hex)  # this run's own id
    # Why the run left its plan, set once: when the transmit thread applies a stop, freeze or
    # pause that the session accepted (one tick after the request at most), or when a fault is
    # seen. A refused request ("already ending", "not playing yet") never sets it. Empty while
    # the run goes as planned; it is set before the ending starts, not when it finishes.
    leaving: str = ""
    # The first applied stop's reason; the end reason when no error came. Later requests never
    # replace it, so a late or repeated stop keeps the first cause.
    stop_reason: str | None = None
    # The first reason asked for a stop and for a freeze (lock-free, before they are applied).
    stop_asked: str | None = None
    freeze_asked: str | None = None
    # Lag (transmit thread): the first play window's send time, play windows sent since, the
    # lag now and its maximum.
    play_t0: float | None = None
    play_ticks: int = 0
    # Sync runs: T on the monotonic clock, the first play window's error against it, and the
    # private folder that holds the motion and music bytes that were hashed.
    sync: bool = False
    start_mono: float | None = None
    start_error_s: float | None = None
    private_dir: Path | None = None
    line: tuple[Path, Path, str] | None = None  # the announcement: helper, wav, interface
    line_length_s: float = 0.0
    line_asked: bool = False  # under _lock: the commit started it, once
    lag_s: float = 0.0
    lag_max_s: float = 0.0
    end_tracked: bool = False  # the last play window's lag was counted
    # Fields below without a note belong to the transmit thread and change under _lock.
    mode: Mode = "session"
    first_planner_t: float | None = None  # when the first planner command was sent
    error: str | None = None  # a tick failed; the run ends through the emergency path
    failed_in: str | None = None  # the session phase at the error
    posture: Literal["returned", "skipped", "none"] | None = None  # what the error path did
    last_sent: Rows | None = None  # row 0 of the last pose window that was sent
    pose_mode_t: float | None = None  # when the first pose-mode command was sent
    # Play check (_check_followed): pose windows sent lately, and since when the deploy's
    # reference frame matches none of them.
    sent_windows: deque[NDArray[np.float64]] = field(
        default_factory=lambda: deque(maxlen=FOLLOW_WINDOWS)
    )
    miss_t0: float | None = None
    checked_t: float = -math.inf  # receive time of the last feedback the check looked at
    target_seen: bool = False  # the deploy reported its frame since this run was made
    made_t: float = field(default_factory=time.monotonic)
    not_followed: bool = False  # the check ended the run: a fault, not a clean ending
    pose_fail_t0: float | None = None  # the first of the pose sends failing now in a row
    pose_gave_up: bool = False  # pose sends failed past their bound: handed back
    emergency_from: Rows | None = None  # the emergency return's first row
    emergency_sent: int = 0  # emergency return windows sent: the blend's progress
    emergency_tried: int = 0  # emergency return windows made (sent or not)
    error_t: float | None = None  # the first error: an error ending's deadline starts
    cut_short: bool = False  # the ending hit its deadline: handed back from the commanded pose
    cut_in: str | None = None  # where the ending was cut (session phase, or "emergency")
    # A stop request, recorded lock-free (stop_motion, the watch, the supervisor); the transmit
    # thread applies it at its next tick.
    stop_requested: threading.Event = field(default_factory=threading.Event)
    stop_said: str | None = None  # transmit thread: the session's answer to the request
    # Pause requests, recorded lock-free (pause_motion counts them up); the transmit thread
    # answers each one (pause_said, then pause_done) at its next tick.
    pause_asks: int = 0
    pause_done: int = 0
    pause_said: str | None = None
    # A freeze request, recorded lock-free (freeze_motion); applied before a pause or stop.
    freeze_requested: threading.Event = field(default_factory=threading.Event)
    freeze_said: str | None = None
    left_in: str | None = None  # what the switch to the planner by the deploy stopped, and where
    ret_sent: int = 0  # the session's start-pose return windows sent
    planner_failed: bool = False  # a planner-command send failed in the handback
    fleet_stop: str | None = None  # a run-scoped fleet stop, applied unless paused at the robot
    fleet_said: str | None = None  # the transmit thread's answer to it
    hb_lapses: int = 0  # the root heartbeat's lapse count at admission (review R5-3)
    handback_late: bool = False  # the handback's deadline passed with no failed send (slow ticks)
    confirm_ones: int = 0  # receive thread: [1] in a row after the first successful send
    stray_warned: bool = False  # receive thread: a stray [1] during the motion was logged
    played: bool = False  # the session reached its first play tick
    pose_mode_missed: bool = False  # no fresh explicit pose-mode flag after the hold
    left_pose_mode: bool = False  # a fresh explicit [1] after pose-mode entry: handed back
    handback_t0: float | None = None  # t_h
    commands_ok: int = 0  # planner commands sent in the handback
    since_command: int = _HANDBACK_SPACING  # handback ticks since the last one
    send_failed: bool = False  # the handback gave up: its commands could not be sent
    max_gap_s: float = 0.0  # transmit thread: largest gap between two ticks' sends
    confirmed: bool = False  # receive thread: a [1] inside the confirmation window (latched)
    lost: str | None = None  # supervisor: no valid deploy state before the end (the link's state)
    supervisor_error: str | None = None  # supervisor: it failed and stopped the motion
    music_proc: subprocess.Popen[bytes] | None = None
    music_out: IO[bytes] | None = None
    ended: threading.Event = field(default_factory=threading.Event)  # last planner command sent
    # The result was logged (set before the tool stream, which may block): stop() waits on this.
    reported: threading.Event = field(default_factory=threading.Event)
    reported_t: float | None = None  # when the result was logged
    reporting: bool = False  # under _lifecycle: its stream was detached; no same-tool rebind


def _line_length(data: bytes) -> float:
    """Seconds of an announcement; ValueError when the music helper cannot play it."""
    try:
        with wave.open(io.BytesIO(data)) as wav:
            form = (wav.getframerate(), wav.getnchannels(), wav.getsampwidth())
            if form != (16000, 1, 2):
                raise ValueError(f"the line must be 16 kHz mono 16 bit, not {form}")
            return float(wav.getnframes() / 16000)
    except (wave.Error, EOFError) as error:
        raise ValueError(f"the line is no wav file ({error})") from error


def _mind_line(proc: subprocess.Popen[bytes], end: threading.Event) -> None:
    """An announcement helper's own thread: once `end` is set the helper is asked to end (it then
    stops the speaker) and killed after _LINE_KILL_S, so its last act never comes after the
    dance's music has started."""
    end.wait()
    proc.terminate()
    try:
        proc.wait(_LINE_KILL_S)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()


def _leave(run: _Run, reason: str) -> None:
    """Record why the run left its plan, once (the first reason stays). No lock."""
    if not run.leaving:
        run.leaving = reason


def _refused(text: str) -> dict[str, Any]:
    return {"ok": False, "text": text, "conditions": None}


def _applied(run: _Run, reason: str) -> None:
    """A stop or freeze the session accepted: the first one marks the run and names its end."""
    _leave(run, reason)
    if run.stop_reason is None:
        run.stop_reason = reason


_PHASE_STATE = {
    "hold": "hold",
    "play": "play",
    "pausing": "pausing",
    "paused": "paused",
    "stopping": "stopping",
    "ret": "returning",
    "settle": "settle",
}


def _state(run: _Run | None) -> str:
    """The status state of design 6.3, read without a lock (a read may be one tick old)."""
    if run is None:
        return "idle"
    if run.ended.is_set() or run.reported.is_set():
        return "ended"
    if run.mode == "emergency":
        return "returning"
    if run.mode == "handback":
        return "handback"
    return _PHASE_STATE.get(run.session.phase, "handback")


def _end_reason(run: _Run) -> str:
    """Why a finished run ended (design 6.3): an error first, then the stop's reason."""
    if run.left_pose_mode:
        return "left_pose_mode"
    if run.lost:
        return "feedback_lost"
    if run.not_followed:
        return "reference_not_followed"
    if run.pose_gave_up or run.send_failed or run.error == "pose send failed":
        return "send_failed"
    if run.error or run.supervisor_error or run.pose_mode_missed:
        return "error"
    if run.stop_reason:
        return run.stop_reason
    # Unclean endings _verdict also refuses: never "completed" (review R5-9).
    if run.handback_late:
        return "handback_late"
    if run.cut_short:
        return "cut_short"
    return "completed"


class SonicMotionExecutor(Module):
    """Plays recorded whole-body motions (dances) through the stock SONIC deploy, kit-style.

    RPCs only. Five hooks, no-ops here, let SonicMotionPlayer attach its tool stream:
    _on_rebind, _on_started, _on_start_failed (admission), _detach_result and _deliver_result
    (the result). Operator control (engage, disengage) is the plain methods _engage and
    _disengage: no RPC reaches them on this class.
    """

    config: SonicMotionExecutorConfig

    # Its own worker: the worker's 10 s kill clock covers all of a worker's modules stopped in
    # sequence, so another module's stop() would eat into this module's safe-ending budget.
    dedicated_worker: ClassVar[bool] = True

    def __init__(self, **kwargs: Any) -> None:
        self._lock = threading.Lock()  # Session calls, _run, _engaged and every send.
        # Admission, operator commands and result delivery; may block on the tool stream, so the
        # transmit thread never takes it. Order: _lifecycle, then _lock.
        self._lifecycle = threading.Lock()
        self._run: _Run | None = None
        self._engaged = False
        # The operator's music volume for the next play (the page sets it); None = the config's.
        self._volume_set: int | None = None
        # stop() has begun: set first, with no lock, so it reaches the transmit thread whatever
        # holds _lifecycle or _lock. _shutdown_t is when (a running motion's ending budget).
        self._shutdown = threading.Event()
        self._shutdown_t = math.inf
        self._stop_once = threading.Lock()  # a second stop() returns at once
        # The operator's engage holds for plays: cleared by any ending without a confirmed return.
        # (_engaged stays set: the planner stream must go on.)
        self._approved = False
        self._why = ""  # Why the operator must engage again (set by a run's verdict).
        self._tick_t = -math.inf  # When the transmit thread last finished a tick.
        self._last: dict[str, Any] | None = None  # The last run's result (get_motion_status).
        self._batch: _Batch | None = None  # The operator call's commands in progress.
        self._tick = 0  # Pose-window counter (frame_index), as the kit's: planner ticks skip it.
        self._last_send: float | None = None
        self._send_failing = False  # Log a run of failed sends once.
        # Receive thread facts. The flag: time and value of the last valid state message, whose
        # planner_reference_active parsed as [0] or [1] (one tuple, so a reader never sees a time
        # from one message and a value from another); its time is the feedback's freshness for
        # admission, pose-mode entry and the in-motion watch. _rx_t, the last g1_debug message of
        # any kind, is diagnostics only ("link up, bad data" or "link down"). The third item
        # counts the valid [1] messages in a row up to this one (0 for a [0]).
        self._rx_t = -math.inf
        self._flag: tuple[float, int | None, int] = (-math.inf, None, 0)
        # Operator walking (config.walk_enabled). _walk is the request in force: (vx, wz, until).
        # _walk_cancel is the newest stamp that is over: a walk call stamped at or before it is
        # refused. Both change only under _walk_lock, a leaf lock held for a few statements and
        # never while another lock is taken or anything blocks. _walk_t is when a request was last
        # accepted or a walking message last made (the settle time counts from it).
        # The transmit thread's, under _lock: _tracker (one per stretch of walking), _walked (a
        # walking message was made since the planner's frame last started; until then the standing
        # message is the kit's idle, byte for byte), _hold (the heading held while standing after
        # a walk: its yaw in the planner's frame, and the reference yaw it was taken at), _resnap
        # (take _hold again from the next fresh feedback) and _yaws_last (the last usable heading
        # a tick saw in this frame: what _hold falls back to when the feedback is lost or bad).
        # _walk_new asks the transmit thread to start all of that afresh: an engage, a motion, or
        # the receive thread seeing the deploy out of planner control. _heading is the receive
        # thread's last state message: its time and its heading facts (None: unusable).
        self._walk_lock = threading.Lock()
        self._walk: tuple[float, float, float] | None = None
        self._walk_cancel = -math.inf
        # When a walk was last ended by anything but its burst running out or a newer request (a
        # stop, an engage, the deploy out of planner control, a per-tick check). A walk call of a
        # switch pressed before that (`since`) is refused: the operator presses the key again.
        self._walk_over = -math.inf
        # The press (`since`; sent_at for a call without it) of the last accepted walk call and its
        # direction, when that call's burst ends, and when the press's walk ends at the latest. A
        # repeat after either, of an older press or in another direction is refused.
        self._walk_since = 0.0
        self._walk_direction = ""
        self._walk_until = -math.inf
        self._walk_stop_by = math.inf
        self._walk_t = -math.inf
        self._tracker: PlannerIntentTracker | None = None
        self._walked = False
        self._hold: tuple[float, float] | None = None
        self._resnap = False
        self._yaws_last: tuple[float, float] | None = None  # the last usable heading, this frame
        self._walk_new = False
        self._heading: tuple[float, SonicFeedback | None] = (-math.inf, None)
        # The receive thread's last measured joints (motor order), one assignment: the pose a
        # motion's hold starts its blend from.
        self._body: tuple[float, NDArray[np.float64] | None] = (-math.inf, None)
        # The deploy's reference frame joints (body_q_target) and when they came; none from a
        # deploy that does not report them (then the play check below is off).
        self._target: tuple[float, NDArray[np.float64] | None] = (-math.inf, None)
        self._window_joints: NDArray[np.float64] | None = None  # the last pose window made
        self._target_valid_t = -math.inf  # receive time of the last message with body_q_target
        self._planner_command = encode_command(start=True, stop=False, planner=True)
        self._ctx: zmq.Context[Any] | None = None
        self._pub: zmq.Socket[bytes] | None = None
        self._sub: zmq.Socket[bytes] | None = None
        self._rx_halt = threading.Event()
        self._tx_halt = threading.Event()
        self._rx: threading.Thread | None = None
        self._tx: threading.Thread | None = None
        super().__init__(**kwargs)
        c = self.config
        self._heartbeat = RootHeartbeatGate(c.root_heartbeat_expiry_seconds, c.heartbeat_drop_flag)
        self._unsubscribe_heartbeat: Any = None
        self._close_local_control: Any = None
        self._close_event: Any = None
        self._show: ShowServer | None = None
        self._plays: set[object] = set()  # the play requests being answered (see _decide_show)
        # Goes up at every stop or pause a person asks for here, also when nothing runs:
        # sync_prepare reserves nothing when it changed meanwhile, and the two-robot loop
        # (event_loop.py) starts no further act.
        self._stop_mark = 0  # operator stops and pauses, counted
        # Sync runs: the slot (pure state), the run prepared for it, its prepare reply, and the
        # hold time the transmit loop aligns one tick to (all under _lock but the reply).
        self._slot = SyncSlot(c.fleet_contact_expiry_s)
        self._pending: _Run | None = None
        self._line_end: threading.Event | None = None  # set: the announcement ends (_mind_line)
        self._line_proc: subprocess.Popen[bytes] | None = None  # the last announcement's process
        self._prepared_reply: dict[str, Any] | None = None
        self._align_to: float | None = None
        self._drop_asked: tuple[str, str] | None = None  # (run id, reason) from _stop_any
        self._revision = ""
        self._hashes: dict[tuple[str, int, int], str] = {}  # list_motion_files' display cache
        # Heartbeat counters (the receive callback and the transmit thread; single assignments).
        self._hb_t: float | None = None  # the last beat that refreshed the watch
        self._hb_max_gap_s = 0.0
        self._hb_was_fresh = False
        self._hb_expiries = 0

    # ------------------------------------------------------------------ lifecycle

    @rpc
    def start(self) -> None:
        self._check_heartbeat_config()
        self._revision = code_revision()
        if self.config.require_root_heartbeat:
            self._unsubscribe_heartbeat = subscribe_root_heartbeat(
                self.config.g.zenoh_domain, self.config.g, self._on_heartbeat
            )
        try:
            super().start()
            # Before the link and the threads: if its port is taken, nothing else exists yet.
            if self.config.local_control_port is not None:
                self._close_local_control = serve_local_control(
                    self, self.config.local_control_port
                )
            c = self.config
            if c.show_port is not None:
                self._show = ShowServer(c.show_port, self._decide_show)
            if c.event_bind is not None:
                if c.event_allowed_ip is None:
                    raise ValueError("the event endpoint needs event_allowed_ip (the workstation)")
                try:
                    self._close_event = serve_event(
                        self, c.event_bind, c.event_port, c.event_allowed_ip
                    )
                except OSError as exc:
                    if exc.errno != errno.EADDRNOTAVAIL:
                        raise  # e.g. the port is taken: another player runs
                    # No such address now (no Wi-Fi): the robot's own show goes on without it.
                    logger.error(
                        "No synchronized dances: the event endpoint cannot open",
                        address=f"{c.event_bind}:{c.event_port}",
                        error=str(exc),
                    )
        except Exception:
            self._release_start()
            raise
        try:
            self._ctx = zmq.Context()
            self._pub = self._ctx.socket(zmq.PUB)
            self._pub.setsockopt(zmq.LINGER, _LINGER_MS)
            try:
                self._pub.bind(f"tcp://*:{self.config.reference_port}")
            except zmq.ZMQError as exc:
                # One owner of the reference port per robot (design 6.9): never send without it.
                raise RuntimeError(
                    f"SONIC reference port {self.config.reference_port} is held by another "
                    f"program (navigation, greeter or another player?); nothing was sent: {exc}"
                ) from exc
            self._sub = self._ctx.socket(zmq.SUB)
            self._sub.setsockopt(zmq.LINGER, 0)
            self._sub.setsockopt(zmq.SUBSCRIBE, TOPIC)
            self._sub.connect(self.config.feedback_endpoint)
            self._rx = threading.Thread(target=self._receive, name="motion-rx", daemon=True)
            self._tx = threading.Thread(target=self._transmit, name="motion-tx", daemon=True)
            self._rx.start()
            self._tx.start()
        except BaseException:
            # E.g. a bad feedback endpoint: undo it all, so a retry finds its ports free and
            # its threads not halted (review R5-11, R6-10, R6-12). Nothing was sent: no motion
            # was admitted.
            self._rx_halt.set()
            self._tx_halt.set()
            for thread in (self._rx, self._tx):
                if thread is not None and thread.is_alive():
                    thread.join(timeout=1.0)
            for sock in (self._sub, self._pub):
                if sock is not None:
                    sock.close(linger=0)
            if self._ctx is not None:
                self._ctx.term()
            self._sub = self._pub = self._ctx = None
            self._rx = self._tx = None
            self._rx_halt.clear()
            self._tx_halt.clear()
            self._release_start()
            raise

    def _release_start(self) -> None:
        """A start that failed before the link's threads: close the endpoints, drop the
        heartbeat subscription. (Nothing was sent: the threads never ran.)"""
        if self._show is not None:
            self._show.close()
        closers = (self._close_event, self._close_local_control)
        self._close_event = self._close_local_control = None
        for close in closers:
            if close is not None:
                close()
        unsubscribe, self._unsubscribe_heartbeat = self._unsubscribe_heartbeat, None
        if unsubscribe is not None:
            unsubscribe()

    @rpc
    def stop(self) -> None:
        """Ends a running motion safely (stop target, return, settle, planner) before closing.

        Leaves the deploy engaged in the planner; never disengages.
        """
        entry = time.monotonic()
        if not self._stop_once.acquire(blocking=False):
            return
        # First, with no lock: the transmit thread applies it to any running motion at its next
        # tick, and every admission or operator call refuses from now on.
        self._shutdown_t = entry
        self._shutdown.set()
        if self._show is not None:
            self._show.close()  # The show console stops its loop now.
        # Let an admission in progress finish (it checks _shutdown under _lock before it sets
        # _run), so a motion it started is seen below. All _lifecycle holders are bounded.
        if self._lifecycle.acquire(timeout=_LIFECYCLE_WAIT_S):
            self._lifecycle.release()
        # Under _lock: a prepared run the transmit thread installs (under _lock) is either seen
        # here or sees _shutdown and is dropped (review R5-10).
        if self._lock.acquire(timeout=_ACCEPT_S):
            try:
                run = self._run
            finally:
                self._lock.release()
        else:
            run = self._run
        if run is not None:
            logger.info("Module stop: ending the running motion", motion=run.name)
            if not run.reported.wait(max(0.0, entry + STOP_TIMEOUT_S - time.monotonic())):
                # The confirmation window closed before this (t_h <= the cut), so the receive
                # thread is done. A handback in progress keeps the transmit thread sending.
                self._rx_halt.set()
                while (
                    not run.ended.is_set()
                    and time.monotonic() < entry + STOP_TIMEOUT_S + _HANDBACK_GRACE_S
                    and time.monotonic() - self._tick_t < _TX_STALL_S
                ):
                    time.sleep(_POLL_S)
                if not run.reported.is_set():
                    seen = "return confirmed" if run.confirmed else "return not confirmed"
                    logger.error(
                        "Motion did not report before the stop timeout",
                        motion=run.name,
                        result=(
                            f"{run.name} did not report before the stop timeout ({run.mode});"
                            f" planner commands sent: {run.commands_ok}/{_HANDBACK_COMMANDS};"
                            f" {seen}"
                        ),
                    )
        released = time.monotonic()
        self._rx_halt.set()
        self._tx_halt.set()
        self._close(entry, released, run)
        closers = (self._close_event, self._close_local_control)
        self._close_event = self._close_local_control = None
        for close in closers:
            if close is not None:
                close()
        unsubscribe, self._unsubscribe_heartbeat = self._unsubscribe_heartbeat, None
        if unsubscribe is not None:
            unsubscribe()

    def _close(self, entry: float, released: float, run: _Run | None) -> None:
        """stop()'s cleanup, all on one deadline: entry + WORKER_SHUTDOWN_TIMEOUT - margin. A step
        that would pass it is skipped and logged; then one timeline line (times from entry)."""
        deadline = entry + WORKER_SHUTDOWN_TIMEOUT - _SHUTDOWN_MARGIN_S
        skipped: list[str] = []

        def left() -> float:
            return deadline - time.monotonic()

        self._end_line()
        if self._line_proc is not None:
            self._line_proc.kill()  # As the music below; nothing when it has ended.
        reaped: float | None = None
        proc = run.music_proc if run is not None else None
        if run is not None:
            run.music_proc = None
        if proc is not None and proc.poll() is None:
            proc.kill()  # The shutdown path: no polite wait.
            try:
                proc.wait(max(0.0, left()))
                reaped = time.monotonic()
            except subprocess.TimeoutExpired:
                skipped.append(f"music helper reap (pid {proc.pid})")
        if run is not None and run.music_out is not None:
            run.music_out.close()
            run.music_out = None
        for name, thread in (("receive", self._rx), ("transmit", self._tx)):
            if thread is None or not thread.is_alive():
                continue
            if name == "transmit" and time.monotonic() - self._tick_t >= _TX_STALL_S:
                skipped.append("transmit thread join (stuck)")  # It cannot finish; save the time.
                continue
            thread.join(timeout=max(0.0, left()))
            if thread.is_alive():
                skipped.append(f"{name} thread join")
        # A prepared run that no tick dropped (stop() halted the transmit thread first): drop
        # it here, so its private folder goes too. Nothing was sent for it.
        if self._pending is not None:
            if self._lock.acquire(timeout=max(0.0, min(_ACCEPT_S, left()))):
                try:
                    self._drop_pending("shutdown", "the motion player is shutting down")
                finally:
                    self._lock.release()
            else:
                skipped.append("prepared run cleanup")
        for sock in (self._pub, self._sub):
            if sock is not None:
                sock.close(linger=max(0, min(_LINGER_MS, int(left() * 1000))))
        if self._ctx is not None:
            if left() > 0:
                self._ctx.term()  # Bounded by the linger just set.
            else:
                skipped.append("ZMQ context term")
        closed = time.monotonic()
        self._pub = self._sub = self._ctx = None
        super().stop()
        reported = run.reported_t if run is not None else None

        def since(t: float | None) -> float | None:
            return None if t is None else round(t - entry, 3)

        log = logger.warning if skipped else logger.info
        log(
            "Module stopped",
            result_logged_s=since(reported),
            tx_halted_s=since(released),
            music_reaped_s=since(reaped),
            sockets_closed_s=since(closed),
            returned_s=since(time.monotonic()),
            skipped=skipped or None,
        )

    # ------------------------------------------------------------------ operator

    def _engage(self) -> str:
        """Operator only (not a skill): start SONIC control in the planner (standing).

        The kit's `k`: the robot moves when the deploy gets this. It does not wait for deploy
        feedback first: the real deploy publishes no g1_debug state until control starts (seen on
        the robot: only robot_config before the first start command). The reply says whether the
        deploy confirmed planner control afterwards.
        """
        if self._shutdown.is_set():
            return "Shutting down; nothing sent."
        with self._lifecycle:
            if self._shutdown.is_set():
                return "Shutting down; nothing sent."
            # _current: a prepared sync run, too. The transmit thread installs it without
            # _lifecycle, but no new one is prepared while this holds _lifecycle.
            pending, running = self._current()
            if running is not None:
                return "A motion is running; nothing sent."
            if pending is not None:
                return "A synchronized run is prepared on this robot; nothing sent."
            self._walk_end()  # An engage always ends a walk, also when nothing else is sent.
            if self._engaged and self._approved and self._in_planner():
                return "Already engaged."
            # The planner starts again and the robot may have been moved since: stand with the
            # kit's idle, hold no old heading. Before the first command of the sequence.
            self._walk_new = True
            # Engaged but the deploy does not report the planner (restarted, or the commands were
            # lost), or the last motion did not end clean and confirmed: send the sequence again.
            reasons = [] if self._in_planner() else ["the deploy did not report planner control"]
            if not self._approved:
                reasons.append(self._why or "the last motion did not end confirmed")
            again = self._engaged
            b = self._send_commands(encode_command(start=True, stop=False, planner=True), True)
            if b.taken == 0:
                return _NOT_PROCESSED
            if b.sent < _COMMAND_REPEATS:
                return f"Engage incomplete: {self._sent_text(b, 'planner')}."
            # Confirmed: planner control by the 3-in-a-row rule, waited for up to the bound.
            while not self._planner_reported() and time.monotonic() < b.t0 + OPERATOR_REPLY_S:
                time.sleep(_POLL_S)
            confirmed = self._planner_reported()
            self._approved = True
        head = f"Engaged again ({'; '.join(reasons)})" if again else "Engaged"
        if confirmed:
            return f"{head}: sent 5/5, confirmed: the deploy reports planner control."
        return (
            f"{head}: sent 5/5, not confirmed: the deploy does not report planner control yet "
            f"({self._link()}). Check that the deploy is running, then engage again."
        )

    def _disengage(self) -> str:
        """Operator only (not a skill): stop SONIC control (the kit's `k` off).

        Refused unless engaged and idle in the planner (no motion running).
        """
        if self._shutdown.is_set():
            return "Shutting down; nothing sent."
        with self._lifecycle:
            if self._shutdown.is_set():
                return "Shutting down; nothing sent."
            if not self._engaged:
                return "Not engaged; nothing sent."
            pending, running = self._current()  # As in _engage.
            if running is not None:
                return "A motion is running; stop it first. Nothing sent."
            if pending is not None:
                return "A synchronized run is prepared on this robot; stop it first. Nothing sent."
            if (wait := self._walk_wait()) > 0:
                return f"The robot is walking or just walked; wait {wait:.1f} s. Nothing sent."
            b = self._send_commands(encode_command(start=False, stop=True, planner=True))
            if b.sent == _COMMAND_REPEATS:
                # Here, not only in the transmit thread's finish tick, which a cancelled batch
                # never reaches. No lock: a stalled transmit thread may hold _lock; these are
                # single assignments, and its only other write (the finish tick) is the same.
                self._engaged = self._approved = False  # The planner idle stream stops.
        if b.taken == 0:
            return _NOT_PROCESSED
        if b.sent < _COMMAND_REPEATS:
            return (
                f"Disengage incomplete: {self._sent_text(b, 'stop')}; the module still considers"
                " SONIC engaged, so the planner stream goes on."
            )
        # The deploy's feedback has no engaged/disengaged state: there is no evidence to check.
        return (
            "Disengaged: sent 5/5 stop commands, not confirmed: the deploy's feedback does not "
            "report engagement."
        )

    def _send_commands(self, command: bytes, engage: bool = False) -> _Batch:
        """Hold _lifecycle. Hand five `command`s, 0.1 s apart, to the transmit thread and wait for
        them up to OPERATOR_REPLY_S; then cancel what was not taken (never sent later). With
        `engage` the planner stream starts with the first (as the kit's); otherwise (disengage)
        it stops 0.2 s after the fifth if all five were sent."""
        b = _Batch(command, time.monotonic(), engage, disengage=not engage)
        self._batch = b  # One assignment, no lock: the transmit thread takes it at its next tick.
        b.finished.wait(OPERATOR_REPLY_S)
        with b.lock:
            b.cancelled = True  # From here nothing more is taken.
        end = time.monotonic() + _IN_FLIGHT_WAIT_S
        while b.done < b.taken and time.monotonic() < end:
            time.sleep(_POLL_S / 5)
        return b

    def _sent_text(self, b: _Batch, what: str) -> str:
        n = _COMMAND_REPEATS
        parts = [f"sent {b.sent}/{n} {what} commands"]
        if b.done - b.sent:
            parts.append(f"{b.done - b.sent} failed to send")
        if b.taken > b.done:
            parts.append(
                f"command {b.taken} was still being sent when the transmit thread stopped "
                "responding; it may still go out"
            )
        if n - b.taken:
            parts.append(
                f"{n - b.taken} cancelled (the transmit thread did not send them within "
                f"{OPERATOR_REPLY_S:g} s; they are never sent later)"
            )
        return "; ".join(parts)

    def _planner_reported(self) -> bool:
        """Planner control by the deploy's valid, fresh feedback: PLANNER_SEEN_N [1] in a row."""
        return self._in_planner() and _planner_seen(self._flag[2])

    # ------------------------------------------------------------------ skills

    @rpc
    def list_motions(self) -> list[str]:
        """The motion names play_motion accepts: the stems of kit_dir/motion/*.npz, sorted,
        without the dance check's non-final files."""
        motion_dir = Path(self.config.kit_dir).expanduser() / "motion"
        return sorted(p.stem for p in motion_dir.glob("*.npz") if not p.stem.endswith(_NOT_FINAL))

    @rpc
    def list_music(self) -> list[str]:
        """The motions that have a music file (kit_dir/music/<name>_x<speed>.wav), sorted."""
        c = self.config
        music_dir = Path(c.kit_dir).expanduser() / "music"
        return [n for n in self.list_motions() if (music_dir / f"{n}_x{c.speed:g}.wav").is_file()]

    @rpc
    def list_motion_files(self) -> dict[str, dict[str, Any]]:
        """Per motion: frames, duration, and the SHA-256 of its motion and music files (None
        without music). For display: hashes are cached by file size and mtime, and gate nothing
        (a sync run hashes the bytes it plays at its prepare)."""
        c = self.config
        kit = Path(c.kit_dir).expanduser()
        files: dict[str, dict[str, Any]] = {}
        for name in self.list_motions():
            motion = kit / "motion" / f"{name}.npz"
            wav = kit / "music" / f"{name}_x{c.speed:g}.wav"
            try:
                loaded = load_motion(motion)
            except ValueError:
                continue
            files[name] = {
                "frames": len(loaded.level),
                "duration_s": loaded.duration_s,
                "motion_sha256": self._file_hash(motion),
                "music_sha256": self._file_hash(wav) if wav.is_file() else None,
            }
        return files

    def _file_hash(self, path: Path) -> str:
        stat = path.stat()
        key = (str(path), stat.st_size, stat.st_mtime_ns)
        cached = self._hashes.get(key)
        if cached is None:
            cached = self._hashes[key] = hashlib.sha256(path.read_bytes()).hexdigest()
        return cached

    @rpc
    def get_music_volume(self) -> int:
        """The speaker volume (0..100) the next play with music uses."""
        return self.config.music_volume if self._volume_set is None else self._volume_set

    @rpc
    def set_music_volume(self, volume: int) -> str:
        """Operator setting (not a skill): the speaker volume, 0..100, for the next play with music.

        The music helper sets the robot's speaker volume when a play starts, so a change made
        during a dance is heard from the next play.
        """
        if isinstance(volume, bool) or not isinstance(volume, int) or not 0 <= volume <= 100:
            return f"Bad volume {volume!r}: a whole number from 0 to 100. Kept {self.get_music_volume()}."
        self._volume_set = volume
        logger.info("Music volume set", volume=volume)
        when = "the next play" if self._run is None else "the next play (not the one running)"
        return f"Music volume {volume}: used from {when}."

    @rpc
    def play(self, name: str, music: bool = True) -> dict[str, Any]:
        """Start a motion; returns at once: {"ok", "text", "play_id"} (play_id None if refused)."""
        text, run = self._play(name, music)
        return {"ok": run is not None, "text": text, "play_id": run.play_id if run else None}

    def _play(self, name: str, music: bool) -> tuple[str, _Run | None]:
        """play_motion's admission and start: its reply text, and the run it started (or None)."""
        request = object()
        self._plays.add(request)  # Until it is answered, also while it waits for the interface.
        try:
            return self._admit_play(name, music)
        finally:
            self._plays.discard(request)

    def _admit_play(self, name: str, music: bool) -> tuple[str, _Run | None]:
        stop_mark = self._stop_mark  # First, as in sync_prepare: a stop while this loads wins.
        hb_mark = self._heartbeat.watch.lapses()  # Before the freshness check (review R6-5).
        if self._shutdown.is_set():
            return "The motion player is shutting down; nothing started.", None
        iface = self._music_iface() if music else ""  # Up to 2 s: never under _lifecycle.
        with self._lifecycle:
            pending, running = self._current()
            if pending is not None or (running is not None and running.sync):
                return SYNC_BUSY, None  # No tool stream belongs to it: nothing to rebind.
            if self._run is not None:
                if self._run.session.phase in ("pausing", "paused") and not self._run.reporting:
                    self._on_rebind()  # The live stream takes over this call's hold.
                    return f"{_PAUSED}; use stop_motion first. Nothing started.", None
                if self._run.reporting:  # Its stream was detached: do not rebind to it.
                    return (
                        f"{self._run.name} is reporting its result; call play_motion again in a "
                        "moment. Nothing started."
                    ), None
                self._on_rebind()  # A same-tool retry: rebind the live stream to it.
                return (
                    f"play_motion is already running ({self._run.name}); its result will follow "
                    "as a tool update. Call stop_motion to stop it."
                ), None
            refused = self._refusal(name)
            if refused is not None:
                return refused, None
            c = self.config
            kit = Path(c.kit_dir).expanduser()
            tune: tuple[Path, Path, str] | None = None
            if music:
                wav = kit / "music" / f"{name}_x{c.speed:g}.wav"
                helper = kit / "music_helper" / "build" / "dance_music"
                if not wav.is_file():
                    return (
                        f"No music file {wav}; nothing started. Play with music=False instead.",
                        None,
                    )
                if not os.access(helper, os.X_OK):
                    return f"No music helper {helper} (dance_music); nothing started.", None
                tune = (helper, wav, iface)
            made = self._new_run(name, kit / "motion" / f"{name}.npz", tune)
            if isinstance(made, str):
                return made, None
            run = made
            run.hb_lapses = hb_mark
            if not self._lock.acquire(timeout=_ACCEPT_S):
                return _NOT_PROCESSED, None
            failed: BaseException | None = None
            try:
                if self._shutdown.is_set():  # stop() began: it would not see this run.
                    return "The motion player is shutting down; nothing started.", None
                if self._stop_mark != stop_mark:  # The stop found nothing to stop yet.
                    return "A stop came while the motion loaded; nothing started.", None
                if self._hb_lapsed(hb_mark):
                    return _HB_LAPSED.replace("{what}", "loaded") + " Nothing started.", None
                # The hook takes only the tool table's own lock; it never waits on the stream.
                self._on_started()
                try:
                    threading.Thread(
                        target=self._supervise, args=(run,), name=f"motion-{name}", daemon=True
                    ).start()
                except BaseException as exc:
                    failed = exc
                else:
                    self._approved = False  # Set again only by a clean, confirmed ending.
                    self._why = "the last motion did not report a result"  # Until its verdict.
                    # The planner starts a new frame after the motion: no old heading is held.
                    self._walk_end()
                    self._walk_new = True
                    self._run = run  # The transmit thread plays it from the next tick.
                    if self._stop_mark != stop_mark:
                        # A lock-free stop (_stop_any) that read _run just before it was set:
                        # the run ends in the tick it starts (_apply_stop).
                        self._request_stop(run, "stopped_by_request")
            finally:
                self._lock.release()
        if failed is not None:  # No lock held: the hook may wait on the stream.
            self._on_start_failed()
            raise failed
        return (
            "play_motion started; a tool update reports the result. Call stop_motion to stop early."
        ), run

    def _hb_lapsed(self, mark: int) -> bool:
        """The root heartbeat expired (or lapsed and came back) since `mark` was read."""
        return self.config.require_root_heartbeat and not self._heartbeat.watch.fresh_since(mark)

    def _refusal(self, name: str) -> str | None:
        """Hold _lifecycle. Why a play of `name` cannot start now (play_motion's texts), or None."""
        if self._shutdown.is_set():
            return "The motion player is shutting down; nothing started."
        if not self._engaged:
            return "SONIC control is not engaged (the operator engages it); nothing started."
        if not self._approved:
            why = self._why or "the last motion did not end confirmed"
            return f"{why[0].upper()}{why[1:]}; the operator must engage again. Nothing started."
        if self.config.require_root_heartbeat and not self._heartbeat.watch.fresh():
            return "No fresh root heartbeat from the workstation; nothing started."
        if not self._fresh():
            return f"No fresh feedback from the SONIC deploy ({self._link()}); nothing started."
        if not self._in_planner():
            return (
                "The SONIC deploy does not report planner control right now (restarted, or "
                "the engage was lost); the operator must engage again. Nothing started."
            )
        if (wait := self._walk_wait()) > 0:  # A sync prepare too (event sync design 4.5a).
            return (
                f"The robot is walking or just walked; wait {wait:.1f} s for it to stand. "
                "Nothing started."
            )
        names = self.list_motions()
        if name not in names:
            return (
                f"Unknown motion {name!r}; available: {', '.join(names) or 'none'}. "
                "Nothing started."
            )
        c = self.config
        if DEX3_SUFFIX in name.lower() and (c.hand_pose != "fist" or c.speed != 1.0):
            return (
                f"{name} was checked with closed fists at speed 1.0 only; with open hands or "
                "another speed the hands can touch the body. Set "
                "--sonicmotionplayer.hand-pose=fist and speed 1.0; nothing started."
            )
        return None

    def _new_session(self, player: MotionPlayer) -> MotionSession:
        """A session of `player` whose hold blends from the robot's joints as they are now. Raises
        ValueError when the way into the start pose is unknown or too far. Any thread; no lock."""
        c = self.config
        body_t, body = self._body
        # A deploy that never sent joints plays without the blend, as before it existed. One that
        # did send them and stopped: the jump would come back unseen.
        if c.enter_blend and body is not None and time.monotonic() - body_t >= FRESH_S:
            raise ValueError(
                "the SONIC deploy stopped reporting the joint positions (body_q), so the way into "
                "the start pose is unknown"
            )
        session = MotionSession(
            player,
            hold_s=c.hold_s,
            settle_s=c.settle_s,
            freeze_return_s=c.freeze_return_s,
            enter_joints=body if c.enter_blend else None,
        )
        if session.enter is not None:
            logger.info(
                "Start pose: blend from the measured joints",
                blend_s=session.enter[0],
                largest_step_rad=round(session.enter[1], 3),
            )
        elif c.enter_blend:
            logger.warning("Start pose: commanded at once, no blend", why=session.no_enter)
        return session

    def _new_run(
        self, name: str, motion_path: Path, tune: tuple[Path, Path, str] | None
    ) -> _Run | str:
        """A run of the motion at `motion_path`, or why it cannot be played (play_motion's texts)."""
        c = self.config
        try:
            motion = load_motion(motion_path)
            player = MotionPlayer(
                motion, speed=c.speed, ramp_s=c.ramp_s, return_s=c.return_s, look=c.look
            )
            session = self._new_session(player)
        except ValueError as exc:
            return f"Cannot play {name}: {exc}. Nothing started."
        wait = motion.max_stop_wait_s(c.speed, c.ramp_s)
        ending = safe_ending_s(wait, c)
        if ending >= STOP_TIMEOUT_S:
            return (
                f"{name}'s stop wait is too long for a safe shutdown: a stop can wait "
                f"{wait:.2f} s for level feet, so its ending takes up to {ending:.2f} s "
                f"(limit {STOP_TIMEOUT_S:.2f} s). Nothing started."
            )
        return _Run(name, motion, player, session, tune)

    # ------------------------------------------------------------------ sync runs (design 6.5)

    @rpc
    def sync_prepare(
        self, run_id: str, name: str, music: bool, start_wall_s: float, line: str = ""
    ) -> dict[str, Any]:
        """Reserve this robot for sync run `run_id` starting at wall time `start_wall_s`.
        `line`: the announcement (<lines_dir>/<line>.wav) this robot says before its hold.

        Nothing moves. The reply carries the play conditions of what was loaded: the hashes of
        the motion and music bytes this run will use, the timing settings and the code revision.
        A retry of the same prepare gives the same reply.
        """
        stop_mark = self._stop_mark  # First: a stop from here on finds nothing to stop yet.
        hb_mark = self._heartbeat.watch.lapses()  # Before the freshness check (review R6-5).
        if self._shutdown.is_set():
            return _refused("The motion player is shutting down; nothing prepared.")
        iface = self._music_iface() if music or line else ""  # Up to 2 s: never under _lifecycle.
        with self._lifecycle:
            pending, running = self._current()
            if pending is not None and pending.play_id == run_id and self._prepared_reply:
                return self._prepared_reply
            if running is not None or pending is not None:
                busy = running.name if running is not None else f"sync run {self._slot.run_id}"
                return _refused(f"This robot is busy ({busy}); nothing prepared.")
            console = None if self._show is None else self._show.current()
            if self._show is not None and (console is None or console.state != WAITING):
                return _refused(f"{self._show_status()['why']}; nothing prepared.")
            refused = self._refusal(name)
            if refused is not None:
                return _refused(refused.replace("nothing started", "nothing prepared"))
            c = self.config
            kit = Path(c.kit_dir).expanduser()
            wav = kit / "music" / f"{name}_x{c.speed:g}.wav"
            helper = kit / "music_helper" / "build" / "dance_music"
            if music and not wav.is_file():
                return _refused(f"No music file {wav}; nothing prepared.")
            if line and c.lines_dir is None:
                return _refused("This player has no lines folder (lines_dir); nothing prepared.")
            if (music or line) and not os.access(helper, os.X_OK):
                return _refused(f"No music helper {helper} (dance_music); nothing prepared.")
            private = Path(tempfile.mkdtemp(prefix="motion-sync-"))
            try:
                motion_bytes = (kit / "motion" / f"{name}.npz").read_bytes()
                (private / "motion.npz").write_bytes(motion_bytes)
                music_bytes = wav.read_bytes() if wav.is_file() else None
                tune = None
                if music and music_bytes is not None:
                    (private / "music.wav").write_bytes(music_bytes)
                    tune = (helper, private / "music.wav", iface)
                made = self._new_run(name, private / "motion.npz", tune)
                if isinstance(made, str):
                    raise ValueError(made.replace("Nothing started", "Nothing prepared"))
                line_bytes = None
                if line and c.lines_dir is not None:
                    line_bytes = (Path(c.lines_dir).expanduser() / f"{line}.wav").read_bytes()
                    made.line_length_s = _line_length(line_bytes)
                    room = start_wall_s - self._wall() - c.hold_s
                    if made.line_length_s + _LINE_LEAD_S > room:
                        raise ValueError(
                            f"the line takes {made.line_length_s:.1f} s, but the hold begins in {room:.1f} s"
                        )
                    (private / "line.wav").write_bytes(line_bytes)
                    made.line = (helper, private / "line.wav", iface)
                with self._lock:
                    if self._shutdown.is_set():
                        # stop() began while this loaded; its cleanup may be done already, and
                        # no transmit tick would expire the reservation.
                        raise ValueError("the motion player is shutting down")
                    if self._hb_lapsed(hb_mark):
                        raise ValueError(_HB_LAPSED.replace("{what}", "prepared"))
                    made.hb_lapses = hb_mark
                    verdict = self._slot.prepare(
                        run_id, self._wall(), time.monotonic(), start_wall_s, c.hold_s, busy=False
                    )
                    if verdict.ok:
                        made.play_id, made.sync, made.private_dir = run_id, True, private
                        made.start_mono = self._slot.start_mono
                        self._pending = made
                        # After it is public: an earlier stop changed the mark, a later one
                        # finds the reservation (_stop_any).
                        gone = None
                        if self._shutdown.is_set():  # it began after the check above
                            gone = "the motion player is shutting down"
                        elif self._stop_mark != stop_mark:
                            gone = "a stop came while this robot prepared"
                        elif self._show is not None and self._show.current() is not console:
                            gone = "the show console went away while this robot prepared"
                        if gone is not None:
                            reason = "shutdown" if self._shutdown.is_set() else "stopped_by_request"
                            self._drop_pending(reason, gone)
                            verdict = Verdict(False, f"{gone}; nothing prepared.")
                if not verdict.ok:
                    raise ValueError(verdict.text)
            except (OSError, ValueError) as error:
                shutil.rmtree(private, ignore_errors=True)
                return _refused(f"Cannot prepare {name}: {error}")
            conditions = {
                "motion_sha256": hashlib.sha256(motion_bytes).hexdigest(),
                "music_sha256": (
                    None if music_bytes is None else hashlib.sha256(music_bytes).hexdigest()
                ),
                "line_sha256": (
                    None if line_bytes is None else hashlib.sha256(line_bytes).hexdigest()
                ),
                "frames": len(made.motion.level),
                "duration_s": made.motion.duration_s,
                "speed": c.speed,
                "hold_s": c.hold_s,
                "ramp_s": c.ramp_s,
                "return_s": c.return_s,
                "settle_s": c.settle_s,
                "look": c.look,
                "enter_blend": c.enter_blend,
                "hand_pose": c.hand_pose,  # per robot: a Dex3 robot plays with closed fists
                "revision": self._revision,
            }
            self._prepared_reply = {
                "ok": True,
                "text": verdict.text,
                "needs_release": True,  # this version does not play without the release
                "play_check": True,  # it ends a play whose frame stops following (reference)
                "stops": stop_mark,  # the operator stops here before this prepare
                "conditions": conditions,
            }
            logger.info("Sync run prepared", run_id=run_id, motion=name, music=music)
            return self._prepared_reply

    def _current(self) -> tuple[_Run | None, _Run | None]:
        """(the prepared sync run, the running motion). The prepared one is read first:
        _install_pending sets _run before it clears _pending, so a sync run passing from one to
        the other is seen at least once, with no lock."""
        pending = self._pending
        return pending, self._run

    def _decide_show(self, link: Link, want: str) -> str | None:
        """The show console asks for the robot (USE) or gives it back (WAITING): None when it is
        so now, else why not. Under _lifecycle, as sync_prepare: never both."""
        if not self._lifecycle.acquire(timeout=_SHOW_ACCEPT_S):
            return "the robot is busy with a start or an operator call"
        try:
            if self._shutdown.is_set():
                return "the motion player is shutting down"
            if not link.alive():
                return "the link is closed"
            pending, run = self._current()
            if pending is not None or (run is not None and run.sync):
                return "a two-robot dance is prepared or runs"
            if want == USE:
                if not link.state:
                    return "this console has not been waiting yet"
            elif run is not None:
                return f"{run.name} still runs"
            elif self._plays:  # e.g. of a console that died meanwhile
                return "a play request is being answered"
            elif self._walk_wait() > 0:
                return "the robot walks or has just walked"
            link.state = want
            return None
        finally:
            self._lifecycle.release()

    def _show_status(self) -> dict[str, str]:
        """The show console's state for the event status (event_ready reads it)."""
        if self._show is None:
            return {"state": "SHOW_UNKNOWN", "why": "this player has no show link (show_port)"}
        link = self._show.current()
        if link is None or not link.state:
            return {"state": "SHOW_UNKNOWN", "why": "no show console is connected and waiting"}
        if link.state == WAITING:
            return {"state": "SHOW_WAITING", "why": ""}
        return {"state": "SHOW_RUNNING", "why": "the show console uses the robot"}

    @rpc
    def sync_commit(self, run_id: str) -> dict[str, Any]:
        """The fleet's go for `run_id`. Without it a prepared robot cancels itself."""
        if self._switch("drop_commit"):
            raise RuntimeError("test switch: the commit was dropped")
        with self._lock:
            verdict = self._slot.commit(run_id, time.monotonic())
            run = self._pending
            if verdict.ok:
                self._align_to = self._slot.hold_begin_mono
            if not verdict.ok or run is None or run.line is None or run.line_asked:
                run = None
            else:
                run.line_asked = True
        if run is not None:
            self._start_line(run)
        return {"ok": verdict.ok, "text": verdict.text}

    @rpc
    def sync_cancel(self, run_id: str) -> dict[str, Any]:
        """Cancel `run_id`: before its hold nothing moved; in its hold or play it stops."""
        if self._switch("drop_cancel"):
            raise RuntimeError("test switch: the cancel was dropped")
        return self._wire(lambda: self._sync_cancel(run_id))

    def _sync_cancel(self, run_id: str) -> dict[str, Any]:
        with self._lock:
            if self._detached_run(run_id):
                return {"ok": True, "text": _DETACHED}
            what = self._slot.cancel(run_id)
            if what == "dropped":
                self._drop_pending("sync_cancelled", "cancelled by the fleet")
        if what == "stop":
            run = self._run
            if run is not None and run.play_id == run_id:
                return {"ok": True, "text": self._fleet_stop(run, "sync_cancelled")}
        return {"ok": True, "text": "cancelled" if what == "dropped" else "nothing to cancel"}

    @rpc
    def sync_keepalive(self, run_id: str) -> dict[str, Any]:
        """Renew the fleet contact lease of `run_id`; the status, with "renewed"."""

        def renew() -> dict[str, Any]:
            with self._lock:
                renewed = self._slot.keepalive(run_id, time.monotonic())
            return {**self._status(), "renewed": renewed}

        return self._wire(renew)

    @rpc
    def sync_release(self, run_id: str) -> dict[str, Any]:
        """The fleet's go to play `run_id`: every robot holds its start pose. Also renews the
        lease, as sync_keepalive; the status says whether this robot is released."""
        if self._switch("drop_release"):
            raise RuntimeError("test switch: the release was dropped")

        def release() -> dict[str, Any]:
            with self._lock:
                now = time.monotonic()
                renewed = self._slot.keepalive(run_id, now)
                run = self._run
                ready = run is not None and run.play_id == run_id and self._hold_ready(run)
                self._slot.release(run_id, now, ready)
            return {**self._status(), "renewed": renewed}

        return self._wire(release)

    def _switch(self, name: str) -> Any:
        """A sim test switch's value (False without the file or the key)."""
        path = self.config.sync_test_switches
        if path is None:
            return False
        try:
            return json.loads(path.read_text()).get(name, False)
        except (OSError, ValueError):
            return False

    def _sync_tick(self) -> None:
        """Hold _lock (transmit thread, top of each tick). Act on the sync slot."""
        slot = self._slot
        asked, self._drop_asked = self._drop_asked, None
        if asked is not None and self._pending is not None and self._pending.play_id == asked[0]:
            slot.cancel(asked[0])  # A person's stop before the start (_stop_any).
            self._drop_pending(asked[1], "stopped before the start")
            return
        if slot.state == "empty":
            return
        if self._shutdown.is_set() and self._pending is not None:
            self._drop_pending("shutdown", "the motion player is shutting down")
            return
        if (
            slot.state == "committed"
            and self.config.require_root_heartbeat
            and self._pending is not None
            and not self._heartbeat.watch.fresh_since(self._pending.hb_lapses)
        ):
            self._drop_pending("heartbeat_expired", "the root heartbeat expired before the start")
            return
        run = self._run
        if (
            slot.state == "started"
            and slot.released
            and run is not None
            and run.sync
            and run.mode == "session"
            and run.session.phase == "hold"
            and not run.stop_requested.is_set()
            # As in the play (_run_tick): one stray planner flag is no loss, several in a row are.
            and (not self._fresh() or (self._in_planner() and _planner_seen(self._flag[2])))
        ):  # Released, then out of pose mode before T: leave now, so the fleet stops the others.
            logger.warning("Pose mode lost in a released hold", run_id=slot.run_id)
            self._request_stop(run, "pose_mode_lost")
        action = slot.tick(time.monotonic(), 1 / RATE)
        if action == "self_cancel":
            why = (
                "the fleet did not confirm every robot's commit before the hold time"
                if slot.state == "committed"
                else "no commit came before the hold time"
            )
            self._drop_pending("sync_cancelled", why)
        elif action == "not_released":
            if self._run is not None:  # In its hold: _apply_stop hands it back this very tick.
                logger.warning("Sync run not released; it does not play", run_id=slot.run_id)
                self._request_stop(self._run, "not_released")
        elif action == "contact_lost":
            if self._pending is not None:
                self._drop_pending("fleet_lost", "the fleet's keepalives stopped before the start")
            elif self._run is not None and self._run.sync:
                logger.warning("Fleet contact lost during a sync run", run_id=slot.run_id)
                # Decided by _apply_stop after this tick's pause: a pause at the robot wins
                # (review R7-5).
                if self._run.fleet_stop is None:
                    self._run.fleet_stop = "fleet_lost"
        elif action == "begin_hold":
            self._install_pending()

    def _install_pending(self) -> None:
        """Hold _lock. The hold time came: the prepared run becomes the running one, if the
        robot is still ready; otherwise it is dropped and nothing moves.

        Order matters for the lock-free stop (_stop_any reads _pending, then _run): _run is set
        before _pending is cleared, so at every moment one of them holds this run."""
        run = self._pending
        if run is None:
            return
        why = None
        if not (self._engaged and self._approved):
            why = "not engaged or needs a new engage"
        elif not (self._fresh() and self._in_planner()):
            why = "the deploy does not report planner control"
        else:
            try:  # Again from the joints now: the prepare was seconds ago. Nothing was sent yet.
                run.session = self._new_session(run.player)
            except ValueError as exc:
                why = str(exc)
        if why is not None:
            self._drop_pending("sync_cancelled", f"not ready at the hold time ({why})")
            return
        if self._shutdown.is_set():  # stop() reads _run under _lock after it set this
            self._drop_pending("shutdown", "the motion player is shutting down")
            return
        self._approved = False  # Set again only by a clean, confirmed ending.
        self._why = "the last motion did not report a result"
        self._walk_end()  # As in _play: the planner starts a new frame after the motion.
        self._walk_new = True
        self._run = run  # First: from here a stop reaches it as a running motion.
        if self._shutdown.is_set():
            # stop() may have read _run before this (its bounded lock wait ran out while
            # _walk_end waited): nothing moved yet, so take it back (review R6-6).
            self._run = None
            self._drop_pending("shutdown", "the motion player is shutting down")
            return
        try:
            threading.Thread(
                target=self._supervise, args=(run,), name=f"motion-{run.name}", daemon=True
            ).start()
        except BaseException:
            self._run = None
            self._drop_pending("error", "the motion supervisor could not start")
            raise
        self._pending = None
        logger.info("Sync run started its hold", run_id=run.play_id, motion=run.name)

    def _drop_pending(self, reason: str, text: str) -> None:
        """Hold _lock. The prepared run is dropped before it moved; record why."""
        run, self._pending = self._pending, None
        run_id = self._slot.run_id
        if run_id is not None:
            self._slot.finish(run_id)
        self._align_to = None
        self._prepared_reply = None
        self._end_line()
        if run is None:
            return
        self._last = {
            "run_id": run.play_id,
            "name": run.name,
            "text": f"{run.name} synchronized run {run.play_id} not started: {text}",
            "end_reason": reason,
            "confirmed": False,
        }
        if run.private_dir is not None:
            shutil.rmtree(run.private_dir, ignore_errors=True)
        logger.info("Sync run dropped", run_id=run.play_id, reason=reason)

    @rpc
    def stop_motion(self) -> str:
        """Stop the running motion: it slows to a stop where both feet are level, returns to the start pose, then SONIC's planner takes over standing.

        A paused motion returns at once. The motion's tool update reports where it stopped.
        """
        return self._stop_any("stopped_by_request", self._stop)

    @rpc
    def stop_run(self, run_id: str) -> dict[str, Any]:
        """The ordinary stop, only for the run that is active now (its play_id or sync run id).

        Any other id changes nothing and is answered "not current": a late or repeated stop of
        an earlier run never stops a later one.
        """
        if self._switch("fail_stop_run"):
            raise RuntimeError("test switch: stop_run failed")
        return self._wire(lambda: self._stop_run(run_id))

    def _stop_run(self, run_id: str) -> dict[str, Any]:
        with self._lock:
            pending = self._pending
            if self._run is None and pending is not None and pending.play_id == run_id:
                if self._slot.cancel(run_id) == "dropped":
                    self._drop_pending("stopped_by_request", "stopped before the start")
                return {"ok": True, "text": "stopped before the start; nothing moved"}
        run = self._run
        if run is None or run.play_id != run_id:
            return {"ok": False, "text": "not current"}
        return {"ok": True, "text": self._fleet_stop(run, "stopped_by_request")}

    def _fleet_stop(self, run: _Run, reason: str) -> str:
        """A run-scoped stop from the fleet (stop_run, sync_cancel). The transmit thread decides
        it after the pauses of the same tick: a run paused at the robot is left alone
        (review R6-3)."""
        if run.fleet_stop is None:
            run.fleet_stop = reason
        deadline = time.monotonic() + _STOP_REPLY_WAIT_S
        while run.fleet_said is None and time.monotonic() < deadline:
            time.sleep(_POLL_S)
        if run.fleet_said is None:
            return "Stop recorded but not processed: the transmit thread is not responding."
        if run.fleet_said == _DETACHED:
            return _DETACHED
        return self._stop(run, reason)  # already requested: this waits for its answer

    def _detached_run(self, run_id: str) -> bool:
        """Hold _lock. The current sync run `run_id` was paused at the robot: the person there
        holds it, so a run-scoped fleet stop or cancel must not move it (review R5-2). The
        operator's stop_motion and the root heartbeat still end it."""
        run = self._run
        return run is not None and run.sync and run.play_id == run_id and self._slot.detached

    # The local control endpoint's actions (sonic_motion_local_control.py): the same requests as
    # the RPCs, with the local reasons. engage and disengage are _engage and _disengage.

    def _local_stop(self) -> str:
        return self._stop_any("stopped_local", self._stop)

    def _local_freeze(self) -> str:
        return self._stop_any("stopped_local", lambda run, reason: self._freeze(reason))

    def _stop_any(self, reason: str, stop: Callable[[_Run, str], str]) -> str:
        """A person's stop: the running motion, or else a sync run prepared or committed here
        (dropped before it moves; nothing was sent for it). No lock, as every stop request: a
        stalled transmit thread holds _lock; it applies the drop at its next tick, before any
        start."""
        self._stop_mark += 1  # First: a prepare that is not yet public sees it.
        pending, run = self._current()
        if run is not None:
            return stop(run, reason)
        if pending is None:
            return "No motion is running."
        # Also on the run itself: a transmit thread that is just making it the running one no
        # longer looks at _drop_asked; the run then ends in the tick it starts (_apply_stop).
        self._request_stop(pending, reason)
        self._drop_asked = (pending.play_id, reason)  # One assignment: read by the tx thread.
        deadline = time.monotonic() + _STOP_REPLY_WAIT_S
        while self._pending is pending and time.monotonic() < deadline:
            time.sleep(_POLL_S)
        started = self._run
        if started is pending:  # Its hold began first: stop it as a running motion.
            return stop(started, reason)
        if self._pending is pending:
            return (
                "Stop recorded but not processed: the transmit thread is not responding; the "
                "scheduled run cannot start before it runs again, and it is dropped then."
            )
        return f"Synchronized run {pending.play_id[:8]} dropped before the start."

    def _local_pause(self) -> str:
        self._stop_mark += 1  # As in _stop_any: no further act of a two-robot loop.
        run = self._run
        return "No motion is running." if run is None else self._pause(run)

    def _stop(self, run: _Run, reason: str) -> str:
        """stop_motion's request and reply for `run`."""
        # Answer from what the transmit thread has done, never from the request flag alone.
        first, applied = not run.stop_requested.is_set(), run.stop_said is not None
        self._request_stop(run, reason)  # Recorded first, with no lock.
        deadline = time.monotonic() + _STOP_REPLY_WAIT_S
        while run.stop_said is None and time.monotonic() < deadline:
            time.sleep(_POLL_S)
        if run.stop_said is None:
            if first:
                return (
                    "Stop recorded but not processed: the transmit thread is not responding; "
                    "nothing was sent yet. It applies when the thread runs again."
                )
            return (
                "Stop request recorded, waiting to be applied: the transmit thread has not "
                "applied it yet; nothing was sent yet."
            )
        said = "already ending" if applied else run.stop_said
        return f"{said}; the robot returns to the start pose, then SONIC's planner stands it."

    @rpc
    def freeze_motion(self) -> str:
        """Stop the running motion at once: it slows down where it is, without waiting for level feet, then returns slowly to the start pose and SONIC's planner takes over standing.

        For odd or dangerous motion. The motion's tool update reports where it stopped.
        """
        return self._stop_any("stopped_by_request", lambda run, reason: self._freeze(reason))

    def _freeze(self, reason: str) -> str:
        """freeze_motion's request and reply, with the reason it ends the run."""
        run = self._run
        if run is None:
            return "No motion is running."
        # Answer from what the transmit thread has done, never from the request flag alone.
        first, applied = not run.freeze_requested.is_set(), run.freeze_said is not None
        if run.freeze_asked is None:
            run.freeze_asked = reason
        run.freeze_requested.set()  # Recorded first, with no lock; the transmit thread applies it.
        deadline = time.monotonic() + _STOP_REPLY_WAIT_S
        while run.freeze_said is None and time.monotonic() < deadline:
            time.sleep(_POLL_S)
        said = run.freeze_said
        if said is None:
            if first:
                return (
                    "Freeze recorded but not processed: the transmit thread is not responding; "
                    "nothing was sent yet. It applies when the thread runs again."
                )
            return (
                "freeze request recorded, waiting to be applied: the transmit thread has not "
                "applied it yet; nothing was sent yet."
            )
        # The recorded verdict, not the mere existence of a reply: a freeze that was a no-op
        # ("already ending", the ordinary return goes on) stays one for every later call.
        if said == "already ending":
            return "already ending; the robot returns to the start pose."
        if applied and said.startswith(("freeze:", "returning now")):
            return (
                "freeze already applied; the robot returns to the start pose, then SONIC's "
                "planner stands it."
            )
        return f"{said}; then SONIC's planner stands it."  # A first call, or a stop in hold.

    @rpc
    def pause_motion(self) -> str:
        """Pause the running motion: it slows to a stop where both feet are level and holds that pose. Use stop_motion to return to the start pose."""
        self._stop_mark += 1  # As in _stop_any.
        pending, run = self._current()
        if pending is not None or (run is not None and run.sync and not self._slot.detached):
            # A synchronized dance cannot wait for one robot: pause is the stop, for all robots.
            return self._stop_any("stopped_by_request", self._stop)
        if run is None:
            return "No motion is running."
        return self._pause(run)

    def _pause(self, run: _Run) -> str:
        """pause_motion's request and reply for `run`."""
        run.pause_asks += 1  # Recorded first, with no lock; the transmit thread applies it.
        ask = run.pause_asks
        deadline = time.monotonic() + _STOP_REPLY_WAIT_S
        while run.pause_done < ask and time.monotonic() < deadline:
            time.sleep(_POLL_S)
        said = run.pause_said
        if run.pause_done < ask or said is None:
            return (
                "Pause recorded but not processed: the transmit thread is not responding; "
                "nothing was sent yet. It applies when the thread runs again."
            )
        if said == "not playing yet":
            return "Not playing yet (the robot holds the start pose); nothing paused."
        if said == "already ending":
            return "already ending; nothing paused."
        return said  # The session's own answer for the state at the call.

    # ------------------------------------------------------------------ operator walking

    def _walk_end(self, stamp: float | None = None) -> None:
        """End the walk request in force; walk calls stamped up to `stamp` (default: now) are
        over. Any thread; takes only the leaf lock."""
        with self._walk_lock:
            now = time.monotonic()
            self._walk_cancel = max(self._walk_cancel, now if stamp is None else stamp)
            self._walk_over = now
            self._walk = None

    def _walk_wait(self) -> float:
        """Seconds until the robot counts as standing after a walk; 0 when it does. A request
        still in force counts as walking."""
        if self._walk is not None:
            return self.config.walk_settle_s
        return max(0.0, self._walk_t + self.config.walk_settle_s - time.monotonic())

    def _heading_now(self) -> SonicFeedback | None:
        """The last state message's heading facts, if it is fresh and usable."""
        t, feedback = self._heading
        return feedback if time.monotonic() - t < FRESH_S else None

    @staticmethod
    def _yaws(feedback: SonicFeedback | None) -> tuple[float, float] | None:
        """(the robot's yaw in the planner's frame, wrapped; the planner's reference yaw), from
        heading facts reported under planner control. None when they cannot be used."""
        if feedback is None or feedback.planner_reference_active is not True:
            return None
        try:
            measured = _yaw(feedback.base_quat_measured)
            reference = _yaw(feedback.reference_heading_quat)
        except ValueError:
            return None
        delta = measured - reference
        return math.atan2(math.sin(delta), math.cos(delta)), reference

    def _walk_sync(self) -> None:
        """Start the walk state afresh when asked: an engage, a motion, or the deploy out of
        planner control. Its planner then starts a new frame, and a heading held
        from the old one would turn the robot. Hold _lock (transmit thread)."""
        if self._walk_new:
            self._walked = False
            self._tracker = None
            self._hold = None
            self._yaws_last = None
            self._resnap = False
            # Last: walk() reads `_walk_new or not _walked` with no lock, and must never see
            # the old frame as walked.
            self._walk_new = False

    def _standing(self) -> bytes:
        """The planner message that stands. Hold _lock (transmit thread). The kit's idle bytes,
        until the robot has walked since the planner's frame last started. From then on, idle
        that holds the heading the robot had when it stopped: a turn moves the robot in the
        planner's frame, so the kit's fixed facing would turn it back. The held heading is taken
        again from the measured one, never turned to, when it is no longer near it: after a gap
        in the feedback, when the planner's reference heading moved, or when the robot faces
        more than _WALK_HOLD_MAX away."""
        self._walk_sync()
        if not self._walked:
            return self._idle
        self._tracker = None  # The next walk starts from the heading the robot then has.
        yaws = self._yaws(self._heading_now())
        if yaws is None:
            self._resnap = True
            if self._hold is None:  # Walking ended on lost or bad feedback: the last heading.
                self._hold = self._yaws_last
        elif (
            self._hold is None
            or self._resnap
            or _angle(yaws[1], self._hold[1]) >= _WALK_REF_JUMP
            or _angle(yaws[0], self._hold[0]) > _WALK_HOLD_MAX
        ):
            self._hold, self._resnap = yaws, False
        if yaws is not None:
            self._yaws_last = yaws
        if self._hold is None:  # Not reached: a walking tick always leaves _yaws_last.
            return self._idle
        facing = (math.cos(self._hold[0]), math.sin(self._hold[0]), 0.0)
        return encode_planner_motion(0, (0.0, 0.0, 0.0), facing, -1.0, *self._hands)

    def _planner_message(self) -> bytes:
        """The planner message of a tick with no motion: the walk request in force, else
        standing. Hold _lock (transmit thread). Each tick checks the request again: its burst
        time, the shutdown, the operator's approval, fresh planner feedback with a heading, and
        that the facing it would send is near the measured heading."""
        self._walk_sync()
        request = self._walk
        if request is None:
            return self._standing()
        vx, wz, until = request
        now = time.monotonic()
        feedback = self._heading_now()
        yaws = self._yaws(feedback)
        intent: PlannerIntent | None = None
        why = ""
        if now >= until:
            pass  # The burst is over: the ordinary end.
        elif self._shutdown.is_set():
            why = "shutting down"
        elif not self._approved:
            why = "the operator must engage again"
        elif feedback is None or yaws is None or not self._planner_reported():
            why = f"no fresh planner feedback with a heading ({self._link()})"
        else:
            self._yaws_last = yaws
            if self._tracker is None:
                self._tracker = PlannerIntentTracker(NavigationLimits())
            try:
                # The tracker (sonic_navigation's, limit 0.20 m/s) gives the mode, the direction
                # and the facing; these do not depend on how fast. The speed sent is the
                # request's own (walk_speed, bounded by the config and by the encoder).
                top = self._tracker.limits.max_walk_speed
                intent = self._tracker.update(
                    Twist(
                        Vector3(math.copysign(min(abs(vx), top), vx), 0.0, 0.0),
                        Vector3(0.0, 0.0, wz),
                    ),
                    feedback,
                )
            except ValueError as exc:
                why = f"refused: {exc}"
            if intent is not None:
                off = _angle(math.atan2(intent.facing[1], intent.facing[0]), yaws[0])
                if off > _WALK_FACING_MAX:
                    intent = None
                    why = f"the facing to send is {off:.2f} rad from the measured heading"
        if intent is None:
            with self._walk_lock:
                # The burst ran out: a newer request stays. A failed check ends that one too, as it
                # may be a repeat of the same press; repeats after it are refused (_walk_over).
                if why:
                    self._walk_over = time.monotonic()
                if why or self._walk is request:
                    self._walk = None
            if why:
                logger.warning("Walk ended", why=why)
            return self._standing()
        self._walk_t = now
        self._walked = True
        self._hold = None  # Taken when the robot next stands.
        speed = abs(vx) if intent.mode == 1 else -1.0  # Idle: unset, as the kit's.
        return encode_planner_motion(
            intent.mode, intent.movement, intent.facing, speed, *self._hands
        )

    # ------------------------------------------------------------------ threads

    def _request_stop(self, run: _Run, reason: str) -> None:
        """Ask the run to end. No lock: the transmit thread applies it at its next tick."""
        if run.stop_asked is None:
            run.stop_asked = reason
        run.stop_requested.set()

    def _apply_stop(self, run: _Run) -> None:
        """Hold _lock (transmit thread, top of each tick). Applies a recorded stop request or the
        module's shutdown to the run, once; and answers each recorded pause request."""
        if run.freeze_said is None and run.freeze_requested.is_set():
            # First: a freeze overrides a pause or stop recorded in the same tick.
            said = run.session.request_freeze() if run.mode == "session" else "already ending"
            if said != "already ending":
                _applied(run, run.freeze_asked or "stopped_by_request")
            run.freeze_said = said  # Last: freeze_motion answers once this is set.
        if run.pause_done < run.pause_asks:
            ask = run.pause_asks
            run.pause_said = (
                run.session.request_pause() if run.mode == "session" else "already ending"
            )
            if run.mode == "session" and run.session.phase in ("pausing", "paused"):
                _leave(run, "paused")  # Only a pause the session took; a refused one is no mark.
                if run.sync:
                    self._slot.detach()  # Only the local pause reaches here for a sync member.
            run.pause_done = ask  # After the answer: pause_motion reads it once this is set.
        if run.fleet_stop is not None and run.fleet_said is None:
            # After this tick's pause: a local pause wins over the fleet's stop.
            if run.sync and self._slot.detached:
                run.fleet_said = _DETACHED
            else:
                self._request_stop(run, run.fleet_stop)
                run.fleet_said = "stop"
        if run.stop_said is not None:
            return
        if not (run.stop_requested.is_set() or self._shutdown.is_set()):
            return
        said = run.session.request_stop() if run.mode == "session" else "already ending"
        if said != "already ending":
            reason = run.stop_asked or "stopped_by_request"
            _applied(run, reason if run.stop_requested.is_set() else "shutdown")
        run.stop_said = said  # Last: stop_motion answers once this is set.

    def _deadline(self, run: _Run) -> float:
        """When the ending must hand back: the cut after the shutdown request (stop()) or the
        run's first error, whichever is first. An ordinary stop or end has none (inf)."""
        starts = [run.error_t] if run.error_t is not None else []
        if self._shutdown.is_set():
            starts.append(self._shutdown_t)
        return min(starts) + _cut_s(self.config) if starts else math.inf

    def _fresh(self) -> bool:
        """A valid deploy state (an explicit [0] or [1]) arrived less than FRESH_S ago."""
        return time.monotonic() - self._flag[0] < FRESH_S

    def _link(self) -> str:
        """Diagnostics only: tells "link up, bad data" from "link down"."""
        if time.monotonic() - self._rx_t < FRESH_S:
            return "packets were still arriving, none with a valid state"
        return "no packets were arriving"

    def _flag_is(self, value: int, after: float = -math.inf) -> bool:
        """The last explicit flag is `value`, fresh, and was received after `after`."""
        t, flag, _ = self._flag
        return flag == value and t > after and time.monotonic() - t < FRESH_S

    def _in_planner(self) -> bool:
        """The deploy reports planner_reference_active == [1], explicitly and freshly."""
        return self._flag_is(1)

    def _receive(self) -> None:
        sub = self._sub
        assert sub is not None
        while not self._rx_halt.is_set():
            if not sub.poll(100):
                continue
            packet = sub.recv()
            now = time.monotonic()  # Taken first: decoding must not make a message look newer.
            if not packet.startswith(TOPIC):
                continue
            self._rx_t = now
            try:  # sonic_feedback's rule: one int or float (not bool) equal to 0 or 1.
                payload = msgpack.unpackb(packet[len(TOPIC) :], raw=False)
                active = _planner_active(payload)
            except Exception:
                continue  # Undecodable, no flag or a bad one: the deploy is alive, nothing more.
            self._flag = (now, int(active), _ones(self._flag[2], active))
            if (joints := _measured_joints(payload)) is not None:
                self._body = (now, joints)
            # Every message: a deploy that reported its frame and stops reporting it counts.
            target = _measured_joints(payload, "body_q_target")
            self._target = (now, target)
            if target is not None:  # latched here: a later message without it may overwrite it
                self._target_valid_t = now
            if self.config.walk_enabled:
                # The deploy out of planner control: its planner starts a new frame. Latched
                # here, as the transmit thread sees only the last message.
                if not active:
                    self._walk_end()
                    self._walk_new = True
                self._heading = (now, _heading_feedback(payload, active, now))
            run = self._run
            if run is None:
                continue
            # Lock-free reads: the transmit thread sets t_h and first_planner_t under _lock, each
            # one assignment. A [1] read before first_planner_t is visible does not count.
            run.confirm_ones, ok = _step_confirm(
                run.confirm_ones,
                active,
                now,
                run.handback_t0,
                run.first_planner_t,
                self.config.confirm_s,
            )
            if ok:
                run.confirmed = True  # Latched at the PLANNER_SEEN_N-th [1] in a row.
            if active and run.mode != "handback" and run.played and not run.stray_warned:
                run.stray_warned = True
                logger.warning(
                    f"A planner flag arrived during the motion; it ends the motion only after"
                    f" {PLANNER_SEEN_N} in a row",
                    motion=run.name,
                )

    def _transmit(self) -> None:
        nxt = time.monotonic()
        while not self._tx_halt.is_set():
            start = time.monotonic()
            with self._lock:
                try:
                    self._send_tick()
                except Exception as exc:  # Never die silently: a running motion still ends safely.
                    if self._run is not None:
                        self._fail(self._run, _describe(exc), exc)
                    else:
                        logger.exception("Transmit tick failed")
            now = self._tick_t = time.monotonic()
            nxt += 1 / RATE
            if nxt < now:
                # Behind (a stall or slow ticks): drop the missed ticks, never catch up. The
                # motion runs late; it never runs faster than 50 Hz on the wire.
                nxt = now + 1 / RATE
            nxt = max(nxt, start + _MIN_TICK_GAP_S)  # Never a short gap to make up a late tick.
            align = self._align_to
            if align is not None and nxt < align < nxt + 2.0:
                # Once per sync run: delay one tick by less than a tick so that a tick falls on
                # the hold time (the gap stays between one and two ticks).
                nxt += (align - nxt) % (1 / RATE)
                self._align_to = None
            time.sleep(max(0.0, nxt - now))

    def _send_tick(self) -> None:
        """One 50 Hz tick: queued commands, then the run's tick or planner idle. Hold _lock."""
        self._count_heartbeat()
        self._sync_tick()
        run = self._run
        msgs: list[tuple[str, bytes]] = []
        batch = self._take_command(msgs)
        row0: Rows | None = None
        if run is not None:
            self._apply_stop(run)
            more, row0 = self._run_tick(run)
            msgs += more
        elif self._engaged:
            msgs.append(("idle", self._planner_message()))
        if not msgs:
            return
        now = time.monotonic()
        if run is not None and self._last_send is not None:
            run.max_gap_s = max(run.max_gap_s, now - self._last_send)
        self._last_send = now
        sent: dict[str, bool] = {}
        for kind, m in msgs:
            ok = self._send(m)
            sent[kind] = ok or sent.get(kind, False)
            if kind == "queued" and batch is not None:
                batch.sent += ok
                batch.done += 1
        if run is not None and sent.get("command") and run.pose_mode_t is None:
            run.pose_mode_t = time.monotonic()  # After the send: only later flags count.
        if run is not None and "pose" in sent:
            if sent["pose"]:
                self._check_followed(run, now)
                self._track_lag(run, now)
                self._tick += 1
                run.last_sent = row0
                run.pose_fail_t0 = None
                run.emergency_sent += run.mode == "emergency"
                run.ret_sent += run.mode == "session" and run.session.phase == "ret"
            else:
                self._pose_send_failed(run, now)
        if run is None or run.mode != "handback":
            return
        if sent.get("planner") is False:
            run.planner_failed = True
        if sent.get("planner"):
            run.commands_ok += 1
            # This tick counts as one: the next command goes out _HANDBACK_SPACING ticks later.
            run.since_command = 1
            if run.first_planner_t is None:
                run.first_planner_t = time.monotonic()  # After the send: a cached 1 never counts.
        else:
            run.since_command += 1
        if run.commands_ok >= _HANDBACK_COMMANDS:
            run.ended.set()
        elif not run.ended.is_set() and now - (run.handback_t0 or now) >= SEND_FAILURE_BOUND_S:
            if run.planner_failed:
                logger.error("Planner commands could not be sent; giving up", motion=run.name)
                run.send_failed = True
            else:
                logger.error("Handback deadline passed (slow ticks); giving up", motion=run.name)
                run.handback_late = True
            run.ended.set()

    def _take_command(self, msgs: list[tuple[str, bytes]]) -> _Batch | None:
        """Hold _lock. Take the operator call's next command if it is due (one per tick, never
        after the call cancelled), and finish the call once all are done. Returns the batch if a
        command was taken this tick."""
        b = self._batch
        if b is None:
            return None
        now = time.monotonic()
        with b.lock:
            # Never cleared here (the caller may already have handed over a new batch): a
            # cancelled or finished batch is just ignored.
            if b.cancelled or b.finished.is_set():
                return None
            if b.taken < _COMMAND_REPEATS:
                if now < b.t0 + b.taken * _COMMAND_GAP_S:
                    return None
                b.taken += 1
                msgs.append(("queued", b.command))
                if b.engage:
                    self._engaged = True  # The planner stream starts with the commands.
                return b
            last = b.t0 + (_COMMAND_REPEATS - 1) * _COMMAND_GAP_S
            if b.done < b.taken or now < last + (_DISENGAGE_TAIL_S if b.disengage else 0.0):
                return None
            if b.disengage and b.sent == _COMMAND_REPEATS:
                self._engaged = self._approved = False
            b.finished.set()
        return None

    def _pose_send_failed(self, run: _Run, now: float) -> None:
        """A pose window was not sent. Hold _lock. A run error: from the session, return to the
        start pose from the last pose sent; past POSE_SEND_FAILURE_BOUND_S of failures in a row,
        hand back to the planner (no return can be commanded over a dead socket)."""
        if run.pose_fail_t0 is None:
            run.pose_fail_t0 = now
        if run.mode == "session":
            self._fail(run, "pose send failed")
        elif run.mode == "emergency" and now - run.pose_fail_t0 >= POSE_SEND_FAILURE_BOUND_S:
            logger.error("Pose windows could not be sent; handing back", motion=run.name)
            run.pose_gave_up = True
            self._begin_handback(run)

    def _send(self, message: bytes) -> bool:
        assert self._pub is not None
        try:
            self._pub.send(message)
        except Exception:
            if not self._send_failing:
                logger.exception("Send to the SONIC deploy failed")
            self._send_failing = True
            return False
        self._send_failing = False
        return True

    def _run_tick(self, run: _Run) -> tuple[list[tuple[str, bytes]], Rows | None]:
        """The run's messages for this tick and the row 0 of its pose window. Hold _lock.

        The session plays the motion; on an error the emergency return takes over; the module's
        own handback sends the planner commands and counts only the ones that were sent.
        """
        advanced = False
        _, _, ones = self._flag
        if (
            run.mode in ("session", "emergency")
            and run.played
            and not run.pose_mode_missed
            and self._in_planner()
            and _planner_seen(ones)
        ):
            self._left_pose_mode(run)
        if run.mode == "session" and time.monotonic() >= self._deadline(run):
            # Worker shutdown with slow ticks: the session's ending, counted in ticks, would pass
            # the shutdown deadline. (An ordinary stop is never cut.)
            logger.error("Motion ending cut short by the shutdown deadline", motion=run.name)
            run.cut_short = True
            run.cut_in = run.session.phase
            self._begin_handback(run)
        if run.mode == "session":
            try:
                t = run.session.advance(self._tick)
                advanced = True
                if run.session.phase == "play" and not run.played:
                    run.played = True
                    if run.pose_mode_t is None or not self._flag_is(0, after=run.pose_mode_t):
                        # No fresh, explicit 0 since the first pose-mode command: no evidence
                        # the robot left the planner. Do not play; hand back as usual.
                        logger.error("Pose mode was not confirmed; not playing", motion=run.name)
                        run.pose_mode_missed = True
                        self._begin_handback(run)
                if run.mode == "session" and run.session.phase not in ("handback", "done"):
                    msgs = [
                        ("command", encode_command(start=s, stop=False, planner=p))
                        for s, p in t.commands
                    ]
                    if t.pose is None:
                        return [*msgs, ("idle", self._standing())], None
                    window = self._pose_window(*t.pose)
                    return [*msgs, ("pose", window)], (t.pose[0][0], t.pose[1][0])
                if run.mode == "session":
                    self._begin_handback(run)  # Its commands are the module's to send and count.
            except Exception as exc:
                self._fail(run, _describe(exc), exc)
        if run.mode == "emergency":
            try:
                emergency = self._emergency_tick(run)
                if emergency is not None:
                    return emergency
                self._begin_handback(run)
            except Exception as exc:
                self._fail(run, _describe(exc), exc)
        if (
            not advanced
            and run.error is None
            and not run.pose_mode_missed
            and run.session.phase == "handback"
        ):
            run.session.advance(self._tick)  # Only for its outcome; it sends no pose here.
        msgs = [("idle", self._standing())]
        if (
            not run.ended.is_set()
            and run.commands_ok < _HANDBACK_COMMANDS
            and run.since_command >= _HANDBACK_SPACING
        ):
            msgs.insert(0, ("planner", self._planner_command))
        return msgs, None

    def _left_pose_mode(self, run: _Run) -> None:
        """A fresh explicit [1] after pose-mode entry: the robot is under the planner already.
        Hold _lock. A run error; no more pose windows, no return blend: straight to the handback."""
        logger.error("The deploy left pose mode by itself; handing back", motion=run.name)
        _leave(run, "left_pose_mode")
        if run.mode == "emergency":
            c = self.config
            total = math.ceil(c.return_s * RATE) + round(c.settle_s * RATE) + 1
            lead, where = (
                "return stopped",
                f"start-pose return ({run.emergency_sent} of {total} windows sent)",
            )
        else:
            # The blend's end row included; the run's own return length (a freeze's is longer).
            m = math.ceil(run.session.return_s_used * RATE) + 1
            windows = f"({run.ret_sent} of {m} return windows sent)"
            lead, where = {
                "play": ("no return blend", "dance"),
                "stopping": ("no return blend", "slowdown"),
                "pausing": ("no return blend", "pause slowdown"),
                "paused": ("no return blend", "pause"),
                "ret": (f"return stopped {windows}", "start-pose return"),
                "settle": (f"return complete {windows}", "settle"),
            }.get(run.session.phase, ("no return blend", run.session.phase))
        run.left_in = f"{lead}: the deploy switched to the planner during the {where}"
        if run.error is None:
            run.error = _LEFT_POSE_MODE
            run.failed_in = run.session.phase
        if run.error_t is None:
            run.error_t = time.monotonic()
        run.left_pose_mode = True
        self._begin_handback(run)

    def _begin_handback(self, run: _Run) -> None:
        run.mode = "handback"
        run.handback_t0 = time.monotonic()
        run.since_command = _HANDBACK_SPACING

    def _fail(self, run: _Run, error: str, exc: Exception | None = None) -> None:
        """A run's tick failed. Hold _lock. From the session: return to the start pose at once from
        the last sent pose; if that fails too, or nothing was sent: straight to the handback."""
        logger.error(
            "Motion tick failed", motion=run.name, mode=run.mode, error=error, exc_info=exc
        )
        _leave(run, "error")
        if run.error is None:
            run.error = error
            run.failed_in = run.session.phase
        if run.error_t is None:
            run.error_t = time.monotonic()
        if run.mode == "session" and run.last_sent is not None:
            run.mode = "emergency"
            run.emergency_from = run.last_sent
            run.posture = "returned"
        elif run.mode in ("session", "emergency"):
            run.posture = "skipped" if run.last_sent is not None else "none"
            self._begin_handback(run)

    def _emergency_tick(self, run: _Run) -> tuple[list[tuple[str, bytes]], Rows] | None:
        """The kit's immediate return (no pause): blend from the last sent row 0 to the start pose
        with the session's smoothstep over return_s, hold it settle_s, then None (hand back).
        The blend moves on only with windows that were sent."""
        assert run.emergency_from is not None
        c = self.config
        span = c.return_s * RATE
        k = run.emergency_sent
        if k > math.ceil(span) + round(c.settle_s * RATE):
            return None
        if time.monotonic() >= self._deadline(run):
            # A second fault late in the ending: the shutdown budget is spent. Hand back from
            # the pose commanded last instead of finishing the return.
            logger.error("Emergency return cut short by the ending's budget", motion=run.name)
            run.cut_short = True
            run.cut_in = "emergency"
            return None
        j0, u0 = run.emergency_from
        jm, qm = run.motion.joints[0], run.motion.quat[0]
        joints, quats = [], []
        for j in range(c.look + 1):
            s = min(1.0, (k + j) / span)
            s = s * s * (3 - 2 * s)
            joints.append((1 - s) * j0 + s * jm)
            quats.append(_nlerp(u0, qm, s))
        rows_j, rows_q = np.array(joints), np.array(quats)
        window = self._pose_window(rows_j, rows_q)
        run.emergency_tried += 1
        return [("pose", window)], (rows_j[0], rows_q[0])

    def _pose_window(self, joints: NDArray[np.float64], quat: NDArray[np.float64]) -> bytes:
        self._window_joints = joints
        velocity = np.gradient(joints, 1.0 / RATE, axis=0)
        return encode_pose_window(
            joints[:, ISAAC_FROM_MOTOR],
            velocity[:, ISAAC_FROM_MOTOR],
            quat,
            np.arange(self._tick, self._tick + len(joints)),
            *self._hands,
        )

    # Computed from the config on first use, not set in __init__: the RPC services are served
    # by the base constructor, so an early tick must not find them missing.
    @functools.cached_property
    def _idle(self) -> bytes:
        return encode_planner_idle(*self._hands)

    @functools.cached_property
    def _hands(self) -> tuple[list[float], list[float]]:
        if self.config.hand_pose == "fist":
            return list(HAND_DEFAULT["left"]), list(HAND_DEFAULT["right"])
        return L_OPEN.tolist(), R_OPEN.tolist()

    def _supervise(self, run: _Run) -> None:
        """Music, feedback watch and the result of one motion; then releases it."""
        text = f"{run.name} failed: the motion supervisor stopped"
        try:
            try:
                self._watch(run)
            except Exception as exc:
                # Without the watch nothing guards the motion: end it safely, report as usual.
                logger.exception("Motion supervisor failed; stopping the motion", motion=run.name)
                run.supervisor_error = f"{type(exc).__name__}: {exc}"
                self._stop_music(run)
                self._request_stop(run, "error")
                while not run.ended.wait(_POLL_S) and not self._tx_halt.is_set():
                    pass  # Never release the motion before the transmit thread has handed back.
            text = self._verdict(run)
        except Exception:
            logger.exception("Motion result failed", motion=run.name)
        try:
            self._last = {
                "run_id": run.play_id,
                "name": run.name,
                "text": text,
                "end_reason": _end_reason(run),
                "confirmed": run.confirmed,
                "start_error_s": run.start_error_s,  # the event's skew report (design 4.4)
                "lag_max_s": run.lag_max_s,  # the fleet's lag stop reads it after the end too
            }
        except Exception:
            logger.exception("Motion end reason failed", motion=run.name)
        finally:
            try:
                self._end_line()
                self._stop_music(run)
                logger.info(
                    "Motion result",
                    tool=TOOL,
                    result=text,
                    sync=run.sync,
                    play_check=run.target_seen,  # the deploy reported its frame in this run
                )
                run.reported_t = time.monotonic()
                run.reported.set()  # stop() waits on this, never on the tool stream below.
                with self._lifecycle:
                    run.reporting = True  # A same-tool retry no longer rebinds the stream.
                    # A sync run has no tool stream: its result goes to the fleet's status.
                    key = None if run.sync else self._detach_result(run)
                with self._lock:
                    if self._run is run:
                        self._run = None  # The motion is over: operator calls work again.
                    if run.sync:
                        self._slot.finish(run.play_id)
                        self._prepared_reply = None
                if run.private_dir is not None:
                    shutil.rmtree(run.private_dir, ignore_errors=True)
                # Only this run's own (detached) stream from here: a new run has its own.
                if not run.sync:
                    self._deliver_result(key, text)  # May block: no lock held.
            finally:
                run.reported.set()

    @rpc
    def get_motion_status(self) -> dict[str, Any]:
        """One read of the executor's state (fleet motion design 6.3). It changes nothing."""
        return self._wire(self._status)

    def _wire(self, work: Callable[[], _T]) -> _T:
        """An RPC from the fleet, with the sim fault switches: drop_requests refuses before the
        work (the request was lost), drop_answers does the work, then fails (the answer was)."""
        if self._switch("drop_requests"):
            raise RuntimeError("test switch: the request was dropped")
        out = work()
        if self._switch("drop_answers"):
            raise RuntimeError("test switch: the answer was dropped")
        return out

    def _check_followed(self, run: _Run, now: float) -> None:
        """Play only: the deploy's reference frame (body_q_target) must be one of the frames sent
        from 0.5 s back to 0.3 s ahead. Counted per new feedback message, by its receive time:
        frames that match none for FOLLOW_MISS_S in a row (or, from a deploy that reported its
        frame in this run, messages without it) end the run as a fault (reference_not_followed):
        the deploy stopped taking pose windows, e.g. its pose input failed while commands and the
        planner flag still work. In a sync run the fleet then stops the others. Off for a deploy
        that never reports body_q_target. Transmit thread, under _lock."""
        t_target, target = self._target
        if self._target_valid_t > run.made_t:  # this deploy reports its frame
            run.target_seen = True
        if run.mode != "session" or run.session.phase != "play" or run.stop_requested.is_set():
            run.sent_windows.clear()
            run.miss_t0 = None
            return
        if self._window_joints is not None:
            run.sent_windows.append(self._window_joints[:FOLLOW_AHEAD_ROWS])
        if run.play_t0 is None or t_target <= max(run.play_t0, run.checked_t):
            return  # no feedback message since the last look
        run.checked_t = t_target
        if target is None:
            if not run.target_seen:
                return  # a deploy that does not report its frame: no check
            followed = False
        else:
            rows = np.concatenate(run.sent_windows)
            followed = bool(np.abs(rows - target).max(axis=1).min() <= FOLLOW_TOL_RAD)
        if followed:
            run.miss_t0 = None
        elif run.miss_t0 is None:
            run.miss_t0 = t_target
        elif t_target - run.miss_t0 >= FOLLOW_MISS_S:
            run.not_followed = True
            logger.error("The deploy does not follow the pose windows", motion=run.name)
            self._request_stop(run, "reference_not_followed")

    def _hold_ready(self, run: _Run) -> bool:
        """`run` holds its start pose and the deploy reports pose mode since its first command."""
        return (
            run.mode == "session"
            and run.session.phase == "hold"
            and not run.stop_requested.is_set()
            and run.pose_mode_t is not None
            and self._flag_is(0, after=run.pose_mode_t)
        )

    def _status(self) -> dict[str, Any]:
        """get_motion_status without the switches (the local endpoint's read)."""
        pending, run = self._current()
        slot = self._slot
        sync = (run is not None and run.sync) or pending is not None
        status: dict[str, Any] = {
            "state": _state(run) if run is not None or pending is None else slot.state,
            "run_id": None,
            "name": None,
            "music": None,
            "motion_time_s": None,
            "engaged": self._engaged,
            "approved": self._approved,
            "why": self._why,
            "feedback_fresh": self._fresh(),
            "planner_active": self._in_planner(),
            "heartbeat_fresh": (
                self._heartbeat.watch.fresh() if self.config.require_root_heartbeat else None
            ),
            "heartbeat_max_gap_s": (
                self._hb_max_gap_s if self.config.require_root_heartbeat else None
            ),
            "heartbeat_expiries": self._hb_expiries,
            "fleet_contact_fresh": slot.contact_fresh(time.monotonic()) if sync else None,
            "detached": slot.detached if sync else False,
            "sync": sync,
            "hold_ready": False,  # holds the start pose, and the deploy reports pose mode
            "released": slot.released if sync else False,
            "start_error_s": None,
            "lag_s": 0.0,
            "lag_max_s": 0.0,
            "max_tick_gap_s": 0.0,
            "leaving": "",
            "last": self._last,
            "stops": self._stop_mark,  # operator stops and pauses here, also with no motion
            "sampled_wall_s": time.time(),
        }
        if run is not None:
            status.update(
                run_id=run.play_id,
                name=run.name,
                music=run.music is not None,
                motion_time_s=run.player.cursor / RATE,
                lag_s=run.lag_s,
                lag_max_s=run.lag_max_s,
                max_tick_gap_s=run.max_gap_s,
                leaving=run.leaving,
                start_error_s=run.start_error_s,
                hold_ready=self._hold_ready(run),
            )
        elif pending is not None:
            status.update(
                run_id=pending.play_id, name=pending.name, music=pending.music is not None
            )
        return status

    def _check_heartbeat_config(self) -> None:
        c = self.config
        if is_hosted_rpc_name(c.rpc_name):  # a Host fragment of a fleet run
            if not c.require_root_heartbeat:
                raise RuntimeError("a hosted motion executor requires require_root_heartbeat")
            check_hosted_expiry("motion executor", c.root_heartbeat_expiry_seconds)
            if c.heartbeat_drop_flag is not None and not c.g.simulation:
                raise RuntimeError("heartbeat_drop_flag is allowed only in simulation")
            if c.sync_test_switches is not None and not c.g.simulation:
                raise RuntimeError("sync_test_switches is allowed only in simulation")
        if c.require_root_heartbeat and not c.g.zenoh_domain:
            raise RuntimeError("require_root_heartbeat needs a run id (g.zenoh_domain)")

    def _on_heartbeat(self, seq: int) -> None:
        """A root heartbeat (zenoh callback): refresh the watch and record the gap."""
        before = self._heartbeat.watch.fresh()
        seen = self._heartbeat.watch.seen()
        self._heartbeat.observe(seq)
        if self._heartbeat_dropped():
            return
        now = time.monotonic()
        if self._hb_t is not None and (before or seen):
            self._hb_max_gap_s = max(self._hb_max_gap_s, now - self._hb_t)
        self._hb_t = now

    def _heartbeat_dropped(self) -> bool:
        flag = self.config.heartbeat_drop_flag
        return flag is not None and flag.exists()

    def _count_heartbeat(self) -> None:
        """Hold _lock (transmit thread). Count each change from fresh to expired."""
        if not self.config.require_root_heartbeat:
            return
        fresh = self._heartbeat.watch.fresh()
        if self._hb_was_fresh and not fresh:
            self._hb_expiries += 1
            logger.warning("Root heartbeat expired", expiries=self._hb_expiries)
        self._hb_was_fresh = fresh

    @rpc
    def clock_probe(self) -> dict[str, float]:
        """This PC2's wall and monotonic clocks, read first (the fleet's clock check, 6.6)."""
        return {"wall_s": self._wall(), "mono_s": time.monotonic()}

    def _wall(self) -> float:
        """This PC2's wall clock; in a sim, shifted by the clock_offset_s test switch everywhere
        the sync code reads it (the probe and the prepare), as a robot whose clock is off."""
        return time.time() + float(self._switch("clock_offset_s") or 0.0)

    def _track_lag(self, run: _Run, now: float) -> None:
        """Hold _lock (transmit thread, after a pose window went out). While the session plays,
        the lag is the time since the first play window less one tick per play window sent since.
        The cursor is a pure function of that count (its speed ramp included), so this is how
        late the motion runs against its own schedule; dropped ticks after a stall stay in it."""
        if run.mode != "session" or run.session.phase != "play":
            return
        if run.player.state != "play":
            # The last play window: the player stepped to "end" as it was sent (review R7-7);
            # also when it was the first one, a one-window motion (review R8-7).
            if run.player.state != "end" or run.end_tracked:
                return
            run.end_tracked = True
        if run.play_t0 is None:
            run.play_t0 = now
            if run.start_mono is not None:
                run.start_error_s = now - run.start_mono
                logger.info("Sync run first play window", start_error_ms=1000 * run.start_error_s)
            return
        run.play_ticks += 1
        run.lag_s = (now - run.play_t0) - run.play_ticks / RATE
        run.lag_max_s = max(run.lag_max_s, run.lag_s)

    # Hooks for the tool stream; SonicMotionPlayer fills them in.

    def _on_rebind(self) -> None:
        """Hold _lifecycle. A same-tool retry while a run is active (it never waits)."""

    def _on_started(self) -> None:
        """Hold _lifecycle and _lock. A run is about to start (it never waits on a stream)."""

    def _on_start_failed(self) -> None:
        """No lock held. The run did not start after _on_started."""

    def _detach_result(self, run: _Run) -> str | None:
        """Hold _lifecycle. Detach the run's result channel; the key for _deliver_result."""
        return None

    def _deliver_result(self, key: str | None, text: str) -> None:
        """No lock held; may block. The run's result text, after the run was released."""

    def _detach_stream(self, run: _Run) -> str:
        """Hold _lifecycle. Move the run's tool stream from TOOL to a key of its own, so its late
        report touches only its own stream and a new play_motion opens a fresh one. Module keys
        streams by name; this uses its table and lock (dimos/core/module.py)."""
        key = f"{TOOL}#{id(run):x}"
        with self._tools_lock:
            stream = self._tools.pop(TOOL, None)
            if stream is not None:
                self._tools[key] = stream
        return key

    def _watch(self, run: _Run) -> None:
        """Until the last planner command is sent: music while playing, stop on feedback loss."""
        check_music_at: float | None = None
        while not run.ended.wait(_POLL_S) and not self._tx_halt.is_set():
            with self._lock:
                playing = run.player.state == "play" and run.mode == "session" and not run.lost
                cursor = run.player.cursor
            if self._line_end is not None and (
                run.stop_requested.is_set()
                or run.lost
                or run.start_mono is None
                or time.monotonic() >= run.start_mono - _LINE_CLEAR_S
            ):
                self._end_line()
            if playing and run.music is not None and check_music_at is None:
                self._start_music(run, cursor)
                check_music_at = time.monotonic() + _MUSIC_EARLY_EXIT_S
            elif not playing:
                self._stop_music(run)
            if check_music_at is not None and time.monotonic() >= check_music_at:
                check_music_at = math.inf
                self._warn_if_music_exited(run)
            if (
                self.config.require_root_heartbeat
                and not self._heartbeat.watch.fresh_since(run.hb_lapses)
                and not run.stop_requested.is_set()
            ):
                logger.warning("Root heartbeat expired during a motion; ending it", motion=run.name)
                self._request_stop(run, "heartbeat_expired")
            if not run.lost and not self._fresh():
                run.lost = self._link()
                logger.warning(
                    "Deploy feedback lost during a motion; ending it",
                    motion=run.name,
                    link=run.lost,
                )
                self._stop_music(run)
                self._request_stop(run, "feedback_lost")

    def _verdict(self, run: _Run) -> str:
        """After the run ended: wait out the confirmation window (to t_h + confirm_s) and word
        the result. Only a clean, confirmed ending gives the operator's engage back to plays."""
        with self._lock:
            sent = run.first_planner_t  # the first successful planner-command send
            t_h = run.handback_t0
        if sent is not None and t_h is not None:
            deadline = t_h + self.config.confirm_s
            while not run.confirmed and time.monotonic() < deadline:
                time.sleep(_POLL_S)
        confirmed = run.confirmed  # Only the receive thread's latch counts.
        with self._lock:
            session = run.session
            outcome = f"failed: {run.error}" if run.error else session.outcome or session.ending
        if run.pose_mode_missed:
            outcome = "pose mode was not confirmed; motion not played"
        parts = [outcome or "did not finish"]
        if run.posture == "returned":
            slowing = ("play", "stopping", "pausing")
            lead = "slowdown skipped, " if run.failed_in in slowing else ""
            sent_n, tried = run.emergency_sent, run.emergency_tried
            if run.cut_short:
                parts.append(
                    f"{lead}start-pose return started ({sent_n} of {tried} return windows sent)"
                )
            elif run.pose_gave_up or sent_n == 0:
                parts.append(
                    "start-pose return command could not be sent "
                    f"({sent_n} of {tried} return windows sent)"
                )
            elif sent_n < tried:
                parts.append(f"{lead}{sent_n}/{tried} start-pose return windows sent")
            else:
                parts.append(f"{lead}start-pose return command sent")
        elif run.posture == "skipped":
            parts.append("POSTURE RETURN SKIPPED, handed to the planner from the dance pose")
        elif run.posture == "none":
            parts.append("no pose had been sent, handed to the planner")
        if run.cut_short and run.cut_in == "emergency":
            parts.append(
                "ending cut short to fit the shutdown budget: handed to the planner from the "
                "current commanded pose"
            )
        elif run.cut_short:
            # The blend's end row included; the run's own return length (a freeze's is longer).
            m = math.ceil(run.session.return_s_used * RATE) + 1
            what = {
                "ret": f"the start-pose return was shortened ({run.ret_sent} of {m} return"
                " windows sent)",
                "settle": f"the settle was shortened (the start-pose return was complete:"
                f" {run.ret_sent} of {m} return windows sent)",
            }.get(
                run.cut_in or "",
                f"the start-pose return was skipped (cut in the {run.cut_in}; 0 of {m} return"
                " windows sent)",
            )
            parts.append(
                f"shutdown deadline: {what}; handed to the planner from the current commanded pose"
            )
        if run.supervisor_error:
            parts.append(f"the motion supervisor failed ({run.supervisor_error})")
        if run.lost:
            parts.append(f"deploy feedback was lost ({run.lost})")
        if run.not_followed:
            parts.append("the deploy did not follow the pose windows (its pose input may be down)")
        if run.commands_ok < _HANDBACK_COMMANDS or run.posture == "skipped" or run.pose_gave_up:
            parts.append(f"planner commands sent: {run.commands_ok}/{_HANDBACK_COMMANDS}")
        if run.send_failed:
            parts.append("planner command send failed")
        if run.handback_late:
            parts.append("the handback deadline passed before all planner commands were sent")
        if run.left_pose_mode:
            if run.error != _LEFT_POSE_MODE:
                parts.append(_LEFT_POSE_MODE)
            parts.append(run.left_in or "the deploy switched to the planner")
        if confirmed:
            parts.append("control returned to SONIC's planner")
        elif sent is None:
            parts.append("no planner command was sent; return not confirmed")
        else:
            parts.append("planner return requested, not confirmed")
        text = f"{run.name} {'; '.join(parts)} (max tick gap {run.max_gap_s * 1000:.0f} ms)"
        clean = not (
            run.error
            or run.posture
            or run.lost
            or run.not_followed
            or run.supervisor_error
            or run.send_failed
            or run.handback_late
            or run.pose_mode_missed
            or run.cut_short
        )
        if confirmed and clean:
            self._approved = True
        elif not clean:
            self._why = "the last motion ended with an error"
        else:
            self._why = "the last motion's return to the planner was not confirmed"
        return text

    # ------------------------------------------------------------------ music

    def _music_iface(self) -> str:
        if self.config.music_iface != "auto":
            return self.config.music_iface
        try:
            out = subprocess.run(
                ["ip", "-o", "-4", "addr", "show"], capture_output=True, text=True, timeout=2.0
            ).stdout
        except (OSError, subprocess.SubprocessError):
            return "eth0"
        return next((ln.split()[1] for ln in out.splitlines() if " 192.168.123." in ln), "eth0")

    def _start_music(self, run: _Run, cursor: float) -> None:
        assert run.music is not None
        helper, wav, iface = run.music
        c = self.config
        offset = cursor / RATE / c.speed - c.ramp_s / 2 + c.music_trim_s
        cmd = [str(helper), iface, str(wav), f"{offset:.3f}", str(self.get_music_volume())]
        out: IO[bytes] | None = None
        try:
            out = tempfile.TemporaryFile()
            run.music_proc = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT)
        except OSError as exc:
            if out is not None:
                out.close()
            logger.warning("Music helper did not start; the motion plays on", error=str(exc))
            return
        run.music_out = out
        logger.info("Music started", motion=run.name, offset_s=round(offset, 3))

    def _start_line(self, run: _Run) -> None:
        """Say the committed run's announcement, so that it ends _LINE_GAP_S before the hold. The
        music helper waits out a negative start, so its own start-up cuts no words. No lock held:
        making a process takes time. The process waits for its start time on its input: a stop
        that comes before the helper is registered here leaves it silent."""
        assert run.line is not None and run.start_mono is not None
        helper, wav, iface = run.line
        gate = 'read at && exec "$1" "$2" "$3" "$at" "$4"'
        cmd = ["/bin/sh", "-c", gate, "line", str(helper), iface, str(wav)]
        try:
            proc = subprocess.Popen(
                [*cmd, str(self.get_music_volume())],
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
        except OSError as exc:
            logger.warning("The line did not start; the dance goes on", error=str(exc))
            return
        end = threading.Event()
        threading.Thread(target=_mind_line, args=(proc, end), name="line", daemon=True).start()
        assert proc.stdin is not None
        latest = run.start_mono - self.config.hold_s - run.line_length_s - _LINE_GAP_S
        with self._lock:
            stays = (
                (self._pending is run or self._run is run)
                and not run.stop_requested.is_set()
                and not self._shutdown.is_set()
            )
            if stays:
                self._line_end, self._line_proc = end, proc
                wait = max(_LINE_LEAD_S, latest - time.monotonic())
                with contextlib.suppress(OSError):  # the process is gone: nothing is said
                    proc.stdin.write(f"{-wait:.3f}\n".encode())
                    proc.stdin.flush()
        with contextlib.suppress(OSError):
            proc.stdin.close()
        if stays:
            logger.info("Line started", run_id=run.play_id, motion=run.name, in_s=round(wait, 2))
        else:
            end.set()

    def _end_line(self) -> None:
        """End the announcement, if one is there. Never waits (the transmit thread calls it)."""
        end, self._line_end = self._line_end, None
        if end is not None:
            end.set()

    def _warn_if_music_exited(self, run: _Run) -> None:
        proc, out = run.music_proc, run.music_out
        if proc is None or out is None or proc.poll() is None:
            return
        out.seek(0)
        logger.warning(
            "Music helper exited at start; the motion plays on",
            code=proc.returncode,
            output=out.read().decode(errors="replace")[-2000:],
        )

    def _stop_music(self, run: _Run) -> None:
        proc, run.music_proc = run.music_proc, None
        out, run.music_out = run.music_out, None
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(1.5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        if out is not None:
            out.close()


class SonicMotionPlayer(SonicMotionExecutor):
    """Plays recorded whole-body motions (dances) through the stock SONIC deploy, kit-style."""

    config: SonicMotionPlayerConfig

    @rpc
    def engage(self) -> str:
        """Operator only (not a skill): start SONIC control in the planner (standing).

        The kit's `k`: the robot moves when the deploy gets this. It does not wait for deploy
        feedback first: the real deploy publishes no g1_debug state until control starts (seen on
        the robot: only robot_config before the first start command). The reply says whether the
        deploy confirmed planner control afterwards.
        """
        return self._engage()

    @rpc
    def disengage(self) -> str:
        """Operator only (not a skill): stop SONIC control (the kit's `k` off).

        Refused unless engaged and idle in the planner (no motion running).
        """
        return self._disengage()

    @skill(uses=[CAP_MOVEMENT], lifecycle="background")
    def play_motion(self, name: str, music: bool = True) -> str:
        """Play a named recorded whole-body motion (a dance) on the robot, legs included.

        Requires the operator to have engaged SONIC control; this skill never starts or stops
        control. The robot holds the motion's start pose for a moment, plays the motion, then
        returns to the start pose and SONIC's planner takes over standing. Call stop_motion to
        stop early. Returns at once; a tool update reports the result.

        Args:
            name: The motion's name, as in the dance kit's motion folder (for example "bad_hit").
            music: Play the motion's music on the robot speaker.
        """
        reply = self._play(name, music)[0]
        # The MCP server leaves a background skill's capability to the skill's tool stream. A
        # refused call has no stream: it gives its hold back here, or walk stays refused until
        # the next play. Its own name on the frame: clients must not take it for a motion's end.
        # The replies below belong to a live stream, which now carries this call's token.
        if not reply.startswith((f"{TOOL} started", f"{TOOL} is already running", _PAUSED)):
            if self._has_hold():
                ToolStream(f"{TOOL}_refused").stop()
        return reply

    @skill
    def stop_motion(self) -> str:
        """Stop the running motion: it slows to a stop where both feet are level, returns to the start pose, then SONIC's planner takes over standing.

        A paused motion returns at once. The motion's tool update reports where it stopped.
        """
        return super().stop_motion()

    @skill
    def freeze_motion(self) -> str:
        """Stop the running motion at once: it slows down where it is, without waiting for level feet, then returns slowly to the start pose and SONIC's planner takes over standing.

        For odd or dangerous motion. The motion's tool update reports where it stopped.
        """
        return super().freeze_motion()

    @skill
    def pause_motion(self) -> str:
        """Pause the running motion: it slows to a stop where both feet are level and holds that pose. Use stop_motion to return to the start pose."""
        return super().pause_motion()

    @skill(uses=[CAP_MOVEMENT])
    def walk(
        self, direction: str, sent_at: float = 0.0, since: float = 0.0, max_s: float = 0.0
    ) -> str:
        """Operator teleop between motions: walk slowly or turn in place for a short burst, then stand.

        Works only when the module was started with walk_enabled, SONIC control is engaged and no
        motion runs. One call moves the robot for less than a second from sent_at; repeat it to
        keep moving. "stop" makes the robot stand at once.

        Args:
            direction: "forward", "backward", "left" (turn left), "right" (turn right) or "stop".
            sent_at: the caller's time.monotonic() at the key press, on this host. Required to
                move: a call that arrives late, or after a later stop or walk, is refused.
            since: for a caller that repeats the call to keep a walk on: its time.monotonic()
                when the operator switched this walk on. The call is refused when the walk was
                ended after that by a stop, an engage or a safety check, when it comes after the
                last call's burst has run out, and after max_s.
            max_s: required with since: the walk ends this long after it, whatever is sent (at
                most 30).
        """
        now = time.monotonic()
        if direction == "stop":
            # No gate and no lock that can be held long: a stop always applies at the next tick.
            # Calls stamped before the stop key are over; with no usable stamp, all so far.
            self._walk_end(sent_at if now - _WALK_FRESH_S <= sent_at <= now else now)
            return "Walk stopped; the robot stands."
        signs = _WALKS.get(direction)
        if signs is None:
            return (
                f"Unknown direction {direction!r}: forward, backward, left, right or stop. "
                "Nothing sent."
            )
        c = self.config
        if not c.walk_enabled:
            return "Walking is disabled (the blueprint runs without walk-enabled); nothing sent."
        if not now - _WALK_FRESH_S <= sent_at <= now:
            return (
                f"The call is {now - sent_at:.2f} s old (limit {_WALK_FRESH_S:g} s; ahead of the "
                "clock if negative) or has no sent_at; nothing sent."
            )
        if self._shutdown.is_set():
            return "Shutting down; nothing sent."
        if not self._lifecycle.acquire(timeout=_WALK_ACCEPT_S):
            return "Busy with a play or an operator call; nothing sent."
        try:
            if self._shutdown.is_set():
                return "Shutting down; nothing sent."
            pending, run = self._current()
            if run is not None:
                return "A motion is running; nothing sent."
            if pending is not None:
                return "A synchronized run is prepared on this robot; nothing sent."
            if not self._engaged:
                return "SONIC control is not engaged (the operator engages it); nothing sent."
            if not self._approved:
                why = self._why or "the last motion did not end confirmed"
                return f"{why[0].upper()}{why[1:]}; the operator must engage again. Nothing sent."
            if not self._planner_reported():
                return (
                    f"The SONIC deploy does not report planner control ({self._link()}); "
                    "nothing sent."
                )
            yaws = self._yaws(self._heading_now())
            if yaws is None:
                return (
                    "The deploy's feedback has no usable heading (base_quat_measured, "
                    "reference_heading_quat); nothing sent."
                )
            if (self._walk_new or not self._walked) and abs(yaws[0]) > c.walk_heading_tol:
                return (
                    f"The robot's heading is {abs(yaws[0]):.2f} rad from the planner's reference "
                    f"heading (limit {c.walk_heading_tol:g}); the feedback is not as expected. "
                    "Nothing sent."
                )
            with self._walk_lock:
                if sent_at <= self._walk_cancel:
                    return "A later stop or walk came first; nothing sent."
                now = time.monotonic()
                until = sent_at + c.walk_burst_s
                stop_by = math.inf
                if since:
                    if not 0 < max_s <= _WALK_SWITCH_S:  # Also a NaN.
                        return (
                            f"A walk with since needs max_s, over 0 and at most {_WALK_SWITCH_S:g} "
                            "s; nothing sent."
                        )
                    stop_by = since + max_s
                    over = False
                    if since == self._walk_since:  # A repeat: it never moves the limit back.
                        stop_by = min(stop_by, self._walk_stop_by)
                        over = now >= self._walk_until or direction != self._walk_direction
                    if (
                        over
                        or since < self._walk_since
                        or not self._walk_over < since <= sent_at < stop_by
                    ):
                        return (
                            "This walk was ended (a stop, an engage, a safety check, a late "
                            f"repeat or the {max_s:g} s limit); press the walk key again. "
                            "Nothing sent."
                        )
                    until = min(until, stop_by)
                self._walk_since = since or sent_at
                self._walk_direction = direction
                self._walk_stop_by = stop_by
                self._walk_until = until
                self._walk_cancel = sent_at
                self._walk_t = now
                self._walk = (signs[0] * c.walk_speed, signs[1] * c.walk_yaw_rate, until)
        finally:
            self._lifecycle.release()
        rate = f"{c.walk_speed:g} m/s" if signs[0] else f"{c.walk_yaw_rate:g} rad/s"
        return (
            f"Walking {direction} at {rate} for up to {c.walk_burst_s:g} s; repeat to keep moving."
        )

    @staticmethod
    def _has_hold() -> bool:
        """This call holds a capability: it came through the MCP server, not as a plain RPC."""
        return bool((current_skill_context() or {}).get("acquire_token"))

    def _on_rebind(self) -> None:
        if self._has_hold():
            self.start_tool(TOOL)

    def _on_started(self) -> None:
        # start_tool takes only the tool table's own lock; it never waits on the stream.
        self.start_tool(TOOL)

    def _on_start_failed(self) -> None:
        self.stop_tool(TOOL)

    def _detach_result(self, run: _Run) -> str | None:
        return self._detach_stream(run)

    def _deliver_result(self, key: str | None, text: str) -> None:
        assert key is not None
        try:
            self.tool_update(key, text)  # May block: no lock held.
        finally:
            self.stop_tool(key)
