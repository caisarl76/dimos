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

"""Pure playback math for recorded G1 whole-body motions at 50 Hz.

Port of the keyboard dance player: resampling, pause ramp with a level-feet
stop target, and the smoothstep return to the start pose. No I/O, no threads.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Literal
import zipfile

import numpy as np
from numpy.typing import NDArray

RATE = 50.0

PlayerState = Literal["hold", "play", "pause", "ret", "end"]


def _nlerp(q0: NDArray[np.float64], q1: NDArray[np.float64], s: float) -> NDArray[np.float64]:
    if np.dot(q0, q1) < 0:
        q1 = -q1
    q = (1 - s) * q0 + s * q1
    out: NDArray[np.float64] = q / np.linalg.norm(q)
    return out


def _stop_run(speed: float, ramp_s: float) -> int:
    """Consecutive level rows needed around a stop target."""
    return int(np.ceil(speed * ramp_s * RATE / 2)) + 2


def _stop_target(level: NDArray[np.bool_], cursor: float, run: int) -> float:
    n = len(level)
    for f in range(int(np.ceil(cursor)), n):
        if level[f : f + run].all():
            return float(f)
    return n - 1.0


@dataclass(frozen=True)
class Motion:
    joints: NDArray[np.float64]  # [N, 29] at 50 Hz, MuJoCo motor order
    quat: NDArray[np.float64]  # [N, 4] wxyz, sign-continuous
    level: NDArray[np.bool_]  # [N] both feet level
    duration_s: float  # (source frames - 1) / source fps

    def max_stop_wait_s(self, speed: float, ramp_s: float) -> float:
        """Longest wall-time wait from any row to its stop target."""
        n = len(self.level)
        run = _stop_run(speed, ramp_s)
        ok = np.array([self.level[f : f + run].all() for f in range(n)])
        target = np.empty(n)
        nxt = n - 1.0
        for f in range(n - 1, -1, -1):
            if ok[f]:
                nxt = float(f)
            target[f] = nxt
        return float((target - np.arange(n)).max() / (speed * RATE))


def load_motion(path: Path) -> Motion:
    try:
        with open(path, "rb") as f, np.load(f) as z:
            q = z["q"].astype(np.float64)
            fps = float(z["fps"])
            feet = z["feet_level"] if "feet_level" in z.files else None
    except (
        KeyError,
        IndexError,
        EOFError,
        zipfile.BadZipFile,
        OSError,
        ValueError,
        TypeError,
    ) as e:
        raise ValueError(f"bad motion file {path}: {e}") from e
    if q.ndim != 2 or q.shape[1] != 36 or len(q) < 2:
        raise ValueError(f"bad motion file {path}: q shape {q.shape}, want [N>=2, 36]")
    if not np.isfinite(q).all() or not np.isfinite(fps) or fps <= 0:
        raise ValueError(f"bad motion file {path}: non-finite q or bad fps")
    if feet is not None and feet.shape != (len(q),):
        raise ValueError(f"bad motion file {path}: feet_level shape {feet.shape}")
    duration = (len(q) - 1) / fps
    n = int(np.floor(duration * RATE)) + 1
    x = np.arange(n) / RATE * fps
    i0 = np.minimum(np.floor(x).astype(int), len(q) - 1)
    i1 = np.minimum(i0 + 1, len(q) - 1)
    fr = (x - i0)[:, None]
    joints = (1 - fr) * q[i0, 7:] + fr * q[i1, 7:]
    with np.errstate(invalid="ignore", divide="ignore"):  # zero-norm quat is rejected below
        quat = np.array(
            [
                _nlerp(q[a, 3:7], q[b, 3:7], float(s))
                for a, b, s in zip(i0, i1, fr[:, 0], strict=True)
            ]
        )
    for k in range(1, n):
        if np.dot(quat[k], quat[k - 1]) < 0:
            quat[k] = -quat[k]
    level = (
        np.ones(n, bool)
        if feet is None
        else feet[np.round(x).astype(int).clip(0, len(q) - 1)].astype(bool)
    )
    if not (np.isfinite(joints).all() and np.isfinite(quat).all()):
        raise ValueError(f"bad motion file {path}: non-finite after resampling")
    return Motion(joints=joints, quat=quat, level=level, duration_s=duration)


class MotionPlayer:
    def __init__(
        self,
        motion: Motion,
        *,
        speed: float = 1.0,
        ramp_s: float = 0.3,
        return_s: float = 2.0,
        look: int = 60,
    ) -> None:
        if not all(math.isfinite(x) and x > 0 for x in (speed, ramp_s, return_s)) or look < 1:
            raise ValueError(
                f"bad player args: speed={speed}, ramp_s={ramp_s}, return_s={return_s}, look={look}"
            )
        self._m = motion
        self._n = len(motion.joints)
        self._speed = speed
        self._ramp_s = ramp_s
        self._return_s = return_s
        self._look = look
        self.state: PlayerState = "hold"
        self.cursor = 0.0
        self.velocity = 0.0
        self._vt = 0.0
        self._stop_at: float | None = None
        self._ret: tuple[int, NDArray[np.float64], NDArray[np.float64]] | None = None
        self._ret_s = return_s  # this return's length (a freeze returns more slowly)
        self._last: tuple[NDArray[np.float64], NDArray[np.float64]] | None = None
        # The way into the start pose (enter_from): joints to start from, the hold tick the blend
        # starts at, its length in ticks; and the tick of the first window of the hold.
        self._enter: tuple[NDArray[np.float64], int, int] | None = None
        self._enter_t0: int | None = None

    def enter_from(self, joints: NDArray[np.float64], after: int, ticks: int) -> None:
        """Before play(): the hold blends from `joints` (the pose the robot has now) to the start
        pose with a smoothstep, in place of commanding the start pose at once. The blend starts
        `after` ticks into the hold and takes `ticks`. The root quaternion is the start pose's."""
        joints = np.asarray(joints, np.float64)
        if self.state != "hold" or self._enter_t0 is not None:
            raise ValueError("enter_from is for a player that has not started")
        if joints.shape != (self._m.joints.shape[1],) or not np.isfinite(joints).all():
            raise ValueError(f"bad joints to enter from: shape {joints.shape} or non-finite")
        if after < 0 or ticks < 1:
            raise ValueError(f"bad enter blend: after={after}, ticks={ticks}")
        self._enter = (joints.copy(), after, ticks)

    def _pose_at(self, c: float) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        c = min(max(c, 0.0), self._n - 1.0)
        k0 = int(c)
        k1 = min(k0 + 1, self._n - 1)
        w = c - k0
        return (1 - w) * self._m.joints[k0] + w * self._m.joints[k1], _nlerp(
            self._m.quat[k0], self._m.quat[k1], w
        )

    def _dv(self) -> float:
        return self._speed / max(1, self._ramp_s * RATE)

    def play(self) -> None:
        if self.state in ("hold", "end"):
            self.cursor = 0.0
            self.velocity = 0.0
            self._vt = self._speed
            self._stop_at = None
            self._enter = None  # The hold after a return is the start pose itself.
            self.state = "play"

    def request_pause(self, now: bool = False) -> float:
        """Set the stop target: the next level-feet stretch, or with `now` the current cursor (no
        wait for level feet). Either way step() then ramps the speed down to 0 over ramp_s."""
        if self.state != "play":
            return self.cursor if self._stop_at is None else self._stop_at
        if now:
            self._stop_at = self.cursor
        elif self._stop_at is None:
            self._stop_at = _stop_target(
                self._m.level, self.cursor, _stop_run(self._speed, self._ramp_s)
            )
        return self._stop_at

    def rest_cursor(self) -> float | None:
        """Where a requested slowdown comes to rest: the cursor at velocity 0, by the same steps
        as step(); None if the motion's end comes first. The stop target is where the ramp-down
        starts, so the rest point lies past it by the ramp's distance (about 0.14 s at speed 1,
        ramp 0.3 s): reporting the target would name a time the robot passes, not where it
        stops. Exact, as the cursor moves only with the session's ticks."""
        c, v, vt, stop, state = self.cursor, self.velocity, self._vt, self._stop_at, self.state
        dv = self._dv()
        while state in ("play", "pause"):
            if state == "play" and stop is not None and c >= stop:
                vt, stop, state = 0.0, None, "pause"
            v = min(v + dv, vt) if v < vt else max(v - dv, vt)
            c = min(c + v, self._n - 1.0)
            if state == "play" and c >= self._n - 1.0:
                return None
            if state == "pause" and v == 0.0:
                return c
        return None

    def start_return(self, tick: int, return_s: float | None = None) -> None:
        if self.state not in ("play", "pause", "end"):
            return
        j, u = self._last if self._last is not None else self._pose_at(self.cursor)
        self._ret = (tick, j.copy(), u.copy())
        self._ret_s = self._return_s if return_s is None else return_s
        self.state = "ret"
        self.velocity = 0.0
        self._stop_at = None

    def window(self, tick: int) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        dv = self._dv()
        c, v, vt, stop = self.cursor, self.velocity, self._vt, self._stop_at
        joints, quats = [], []
        for j in range(self._look + 1):
            if self.state == "ret":
                assert self._ret is not None
                s = min(1.0, (tick + j - self._ret[0]) / (self._ret_s * RATE))
                s = s * s * (3 - 2 * s)
                jm, q0 = self._pose_at(0.0)
                joints.append((1 - s) * self._ret[1] + s * jm)
                quats.append(_nlerp(self._ret[2], q0, s))
                continue
            if self.state == "hold" and self._enter is not None:
                if self._enter_t0 is None:
                    self._enter_t0 = tick
                start, after, ticks = self._enter
                s = min(1.0, max(0.0, (tick + j - self._enter_t0 - after) / ticks))
                s = s * s * (3 - 2 * s)
                jm, q0 = self._pose_at(0.0)
                joints.append((1 - s) * start + s * jm)
                quats.append(q0)
                continue
            jm, qq = self._pose_at(c)
            joints.append(jm)
            quats.append(qq)
            if self.state in ("play", "pause"):
                if stop is not None and c >= stop:
                    vt, stop = 0.0, None
                v = min(v + dv, vt) if v < vt else max(v - dv, vt)
                c = min(c + v, self._n - 1.0)
        J, U = np.array(joints), np.array(quats)
        self._last = (J[0], U[0])
        return J, U

    def step(self, tick: int) -> None:
        if self.state == "play" and self._stop_at is not None and self.cursor >= self._stop_at:
            self._vt = 0.0
            self.state = "pause"
            self._stop_at = None
        if self.state in ("play", "pause"):
            dv = self._dv()
            v = self.velocity
            self.velocity = min(v + dv, self._vt) if v < self._vt else max(v - dv, self._vt)
            self.cursor = min(self.cursor + self.velocity, self._n - 1.0)
            if self.state == "play" and self.cursor >= self._n - 1.0:
                self.state = "end"
                self.velocity = 0.0
        elif self.state == "ret":
            assert self._ret is not None
            if tick - self._ret[0] >= self._ret_s * RATE:
                self.state = "hold"
                self.cursor = 0.0
                self.velocity = 0.0


Phase = Literal[
    "hold", "play", "pausing", "paused", "stopping", "ret", "settle", "handback", "done"
]

_HOLD_COMMAND_TICKS = (10, 15, 20)
# The way into the start pose (MotionSession's enter_joints). The blend starts with the last
# pose-mode command, so the deploy follows it from its first row, and ends this long before the
# motion starts. A robot further than ENTER_MAX_RAD from the start pose, or a blend that would
# peak above ENTER_MAX_DQ (a short hold), is refused: under SONIC's planner the robot stands near
# that pose, so more means the robot is not standing or the measured joints are not what the
# code takes them for, and neither a blend nor a start pose commanded at once is safe then.
ENTER_REST_S = 0.3
ENTER_MIN_S = 0.5
ENTER_MAX_RAD = 1.0
ENTER_MAX_DQ = 2.0  # rad/s; a smoothstep over T s peaks at 1.5 * distance / T
_HANDBACK_COMMAND_TICKS = (0, 5, 10, 15, 20)


@dataclass(frozen=True)
class Tick:
    commands: tuple[tuple[bool, bool], ...]  # (start, planner) command messages, in send order
    pose: tuple[NDArray[np.float64], NDArray[np.float64]] | None  # None = send planner idle


class MotionSession:
    """Decides, tick by tick, what to send: hold, play, stop/return, settle, planner handback.

    A pause slows down exactly as a stop does (pausing), then holds the pose at the frozen
    cursor (paused) for as long as needed; a stop from there returns from that pose. There is
    no resume.

    Pure sequencing, no I/O. Pass a ``tick`` that increases by one per pose tick (it
    drives the player and the return blend). Phase timing (hold, settle, handback
    command spacing) is counted internally, so ticks without a pose, such as the
    handback, do not need to advance the passed counter.
    """

    def __init__(
        self,
        player: MotionPlayer,
        *,
        hold_s: float = 2.0,
        settle_s: float = 1.0,
        freeze_return_s: float = 4.0,
        enter_joints: NDArray[np.float64] | None = None,
    ) -> None:
        if not (math.isfinite(hold_s) and hold_s >= 0.5):
            raise ValueError(f"hold_s must be finite and >= 0.5 (got {hold_s})")
        if not (math.isfinite(settle_s) and settle_s >= 0):
            raise ValueError(f"settle_s must be finite and >= 0 (got {settle_s})")
        if not (math.isfinite(freeze_return_s) and freeze_return_s > 0):
            raise ValueError(f"freeze_return_s must be finite and > 0 (got {freeze_return_s})")
        if player.state != "hold":
            raise ValueError(f"player must be in state 'hold' (got {player.state!r})")
        self._player = player
        self._hold_ticks = round(hold_s * RATE)
        self._settle_ticks = round(settle_s * RATE)
        # The hold's way into the start pose: (blend seconds, largest joint step in rad), or why
        # there is none. With none the hold commands the start pose from its first tick.
        self.enter: tuple[float, float] | None = None
        self.no_enter = "no measured joints"
        if enter_joints is not None:
            after = _HOLD_COMMAND_TICKS[-1]
            ticks = self._hold_ticks - after - round(ENTER_REST_S * RATE)
            far = float(np.abs(np.asarray(enter_joints, np.float64) - player._m.joints[0]).max())
            short = ticks < ENTER_MIN_S * RATE
            if short and far <= ENTER_MAX_RAD:
                self.no_enter = f"hold_s {hold_s:g} leaves less than {ENTER_MIN_S:g} s for it"
            else:
                peak = math.inf if short else 1.5 * far * RATE / ticks
                if not (far <= ENTER_MAX_RAD and peak <= ENTER_MAX_DQ):  # Also a NaN.
                    raise ValueError(
                        f"a measured joint is {far:.2f} rad from the start pose (limit "
                        f"{ENTER_MAX_RAD:g}; the way there would peak at {peak:.1f} rad/s, limit "
                        f"{ENTER_MAX_DQ:g}): the robot does not stand as SONIC's planner holds "
                        "it, or the deploy's body_q is not as expected (enter_blend=false plays "
                        "without this check)"
                    )
                player.enter_from(enter_joints, after, ticks)
                self.enter = (ticks / RATE, far)
        self._n = 0  # ticks spent in the current phase
        self._base = "finished"
        self._paused_at: float | None = None  # the cursor where a pause came to rest
        self._pause_ended = False  # a pause's slowdown reached the motion's end: returning
        # A freeze (request_freeze): slow down where it is, then a slower return.
        self._freeze_return_s = freeze_return_s
        self._freeze = False
        self.return_s_used = player._return_s  # the length of the return this run makes
        self.phase: Phase = "hold"
        self.outcome: str | None = None
        # The outcome as known when the return starts (outcome is set only at the handback): a
        # run cut short during its return still says how it stopped.
        self.ending: str | None = None

    def _enter(self, phase: Phase) -> None:
        self.phase = phase
        self._n = 0

    def _return(self, tick: int) -> None:
        if self._freeze:
            self.return_s_used = self._freeze_return_s
        self._player.start_return(tick, self.return_s_used)
        # "freeze": the playback stopped at once; the body still had to come to rest.
        end = "freeze" if self._freeze else "stopped"
        if self.phase == "stopping" and self._paused_at is not None:
            self._base = f"paused at {self._paused_at / RATE:.2f} s, then {end}"
        elif self.phase == "stopping":
            self._base = f"{end} at {self._player.cursor / RATE:.2f} s"
        self.ending = self._base
        self._enter("ret")

    def request_stop(self) -> str:
        if self.phase == "hold":
            self._base = "stopped before the motion started"
            self._enter("settle")
            self._n = self._settle_ticks  # no return blend, hand back at once
            return "stopping before the motion started"
        if self.phase in ("play", "pausing"):
            self._player.request_pause()  # The pause's slowdown, if any, goes on.
            self._enter("stopping")
            return f"stopping at {self._rest_s():.2f} s"
        if self.phase == "paused":
            self._enter("stopping")  # At rest: the next tick starts the return.
            return f"returning from the pause at {self._player.cursor / RATE:.2f} s"
        return "already ending"

    def request_freeze(self) -> str:
        """Stop at once: the speed ramps down from where it is (the same ramp as a stop, with no
        wait for level feet), then a slow return (freeze_return_s), settle and handback. It
        overrides a pause or stop slowdown still waiting for level feet."""
        if self.phase == "hold":
            return self.request_stop()
        back = f"a {self._freeze_return_s:.1f} s return to the start pose"
        if self.phase in ("play", "pausing", "stopping"):
            self._player.request_pause(now=True)
            self._freeze = True
            self._enter("stopping")
            return (
                "freeze: playback starts slowing down at once, without waiting for level feet;"
                f" playback speed reaches zero at {self._rest_s():.2f} s, then {back}"
            )
        if self.phase == "paused":
            assert self._paused_at is not None
            self._freeze = True
            self._enter("stopping")  # At rest: the next tick starts the slow return.
            return f"returning now from the pause at {self._paused_at / RATE:.2f} s: {back}"
        return "already ending"

    def _rest_s(self) -> float:
        """Where the requested slowdown comes to rest, in seconds (the last frame if the motion's
        end comes first: the return then starts there)."""
        rest = self._player.rest_cursor()
        return (self._player._n - 1.0 if rest is None else rest) / RATE

    def request_pause(self) -> str:
        """Slow to the next stop target as a stop does, then hold that pose (no resume)."""
        if self.phase == "hold":
            return "not playing yet"
        if self.phase in ("play", "pausing"):
            if self.phase == "play":
                self._player.request_pause()
                self._enter("pausing")
            # No promise of a held pose: if the motion's end comes first, it returns.
            return (
                f"pause requested; slowing to a level-feet stop near {self._rest_s():.2f} s. If"
                " the motion ends first, the robot returns to the start pose instead."
            )
        if self.phase == "paused":
            assert self._paused_at is not None
            return f"paused at {self._paused_at / RATE:.2f} s; holding this pose until stop_motion"
        if self._pause_ended:
            return "the motion reached its end; returning to the start pose (not paused)"
        return "already ending"

    def advance(self, tick: int) -> Tick:
        p = self._player
        if self.phase == "hold" and self._n >= self._hold_ticks:
            p.play()
            self._enter("play")
        if self.phase == "play" and p.state == "end":
            self._return(tick)
        elif self.phase in ("stopping", "pausing") and p.state == "end":
            self._pause_ended = self.phase == "pausing"
            self._return(tick)  # The motion's end came first: the existing end path.
        elif self.phase == "stopping" and p.state == "pause" and p.velocity == 0.0:
            self._return(tick)
        elif self.phase == "pausing" and p.state == "pause" and p.velocity == 0.0:
            self._paused_at = p.cursor
            self._enter("paused")
        if self.phase == "ret" and p.state == "hold":
            self._enter("settle")
        if self.phase == "settle" and self._n >= self._settle_ticks:
            self._enter("handback")

        if self.phase == "handback":
            cmds = ((True, True),) if self._n in _HANDBACK_COMMAND_TICKS else ()
            self._n += 1
            if self._n > _HANDBACK_COMMAND_TICKS[-1]:
                self._enter("done")
                self.outcome = self._base
            return Tick(cmds, None)
        if self.phase == "done":
            return Tick((), None)

        cmds = ((True, False),) if self.phase == "hold" and self._n in _HOLD_COMMAND_TICKS else ()
        pose = p.window(tick)
        p.step(tick)
        self._n += 1
        return Tick(cmds, pose)
