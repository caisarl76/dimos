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

import copy
from itertools import pairwise
import math
from pathlib import Path
import re
from typing import Any

import numpy as np
from numpy.typing import NDArray
import pytest

from dimos.robot.unitree.g1.sonic_motion_core import (
    RATE,
    Motion,
    MotionPlayer,
    MotionSession,
    Tick,
    load_motion,
)
from dimos.robot.unitree.g1.tool_make_greeter_motions import (
    BLEND_DQ,
    CLIPS,
    build as build_greeter,
)
from dimos.robot.unitree.g1.tool_make_wave_x3 import build as build_wave_x3

DATA = Path(__file__).parent / "test_data" / "motion_player"


def _synthetic(n: int, level: np.ndarray) -> Motion:
    quat = np.tile([1.0, 0.0, 0.0, 0.0], (n, 1))
    return Motion(
        joints=np.linspace(0.0, 1.0, n)[:, None] * np.ones((n, 29)),
        quat=quat,
        level=level,
        duration_s=(n - 1) / RATE,
    )


def _brute_wait(m: Motion, speed: float, ramp_s: float) -> float:
    run = int(np.ceil(speed * ramp_s * RATE / 2)) + 2
    n = len(m.joints)
    worst = 0
    for c in range(n):
        target = next((f for f in range(c, n) if m.level[f : f + run].all()), n - 1)
        worst = max(worst, target - c)
    return worst / (speed * RATE)


def test_resample_matches_kit_first_row_and_length() -> None:
    m = load_motion(DATA / "bad_final.npz")
    z = np.load(DATA / "bad_final.npz")
    t = (len(z["q"]) - 1) / float(z["fps"])
    assert len(m.joints) == int(np.floor(t * 50)) + 1
    assert m.duration_s == pytest.approx(t)
    assert m.joints.shape[1] == 29
    np.testing.assert_allclose(m.joints[0], z["q"][0, 7:])


def test_quat_sign_is_continuous() -> None:
    q = load_motion(DATA / "bad_final.npz").quat
    assert (np.sum(q[1:] * q[:-1], axis=1) >= 0).all()


def test_missing_feet_level_counts_as_level(tmp_path: Path) -> None:
    z = np.load(DATA / "bad_final.npz")
    np.savez(tmp_path / "m.npz", q=z["q"], fps=z["fps"])
    assert load_motion(tmp_path / "m.npz").level.all()


def test_load_motion_rejects_bad_file(tmp_path: Path) -> None:
    z = np.load(DATA / "bad_final.npz")
    np.savez(tmp_path / "noq.npz", fps=z["fps"])
    np.savez(tmp_path / "nofps.npz", q=z["q"])
    np.savez(tmp_path / "shape.npz", q=z["q"][:, :20], fps=z["fps"])
    bad = z["q"].copy()
    bad[3, 10] = np.nan
    np.savez(tmp_path / "nan.npz", q=bad, fps=z["fps"])
    for name in ("noq", "nofps", "shape", "nan"):
        with pytest.raises(ValueError):
            load_motion(tmp_path / f"{name}.npz")


def _replay(
    motion_file: str,
    golden_file: str,
    pause_cursor: float,
) -> None:
    p = MotionPlayer(load_motion(DATA / motion_file))
    g = np.load(DATA / golden_file)
    tick, state, cursor = g["tick"], g["state"], g["cursor"]
    first_play = int(np.flatnonzero(state == "play")[0])
    first_ret = int(np.flatnonzero(state == "ret")[0])
    pause_i = int(np.flatnonzero(cursor == pause_cursor)[0])
    for i in range(len(tick)):
        t = int(tick[i])
        if i == first_play:
            p.play()
        if i == pause_i:
            p.request_pause()
        if i == first_ret:
            p.start_return(t)
        assert p.state == state[i], f"tick {t}"
        assert p.cursor == pytest.approx(cursor[i], abs=1e-5), f"tick {t}"
        j, u = p.window(t)
        np.testing.assert_allclose(j[0], g["joint_mj"][i], atol=1e-5, err_msg=f"tick {t}")
        np.testing.assert_allclose(u[0], g["quat"][i], atol=1e-5, err_msg=f"tick {t}")
        p.step(t)
    assert p.state == "hold"


def test_golden_play_pause_return_badfinal() -> None:
    _replay("bad_final.npz", "golden_badfinal.npz", 1140.0)


def test_golden_return_before_pause_dance2() -> None:
    # pause requested at 12.0 s, return at 12.72 s cancels it
    _replay("bad_v3.npz", "golden_dance2.npz", 600.0)


def test_pause_request_twice_keeps_target() -> None:
    p = MotionPlayer(load_motion(DATA / "bad_final.npz"))
    p.play()
    p.cursor = 1140.0
    first = p.request_pause()
    p.cursor = 1141.0
    assert p.request_pause() == first


def test_pause_state_starts_while_still_moving() -> None:
    p = MotionPlayer(load_motion(DATA / "bad_final.npz"), speed=1.0, ramp_s=0.3)
    p.play()
    for t in range(100):
        p.window(t)
        p.step(t)
    assert p.velocity == pytest.approx(1.0)
    p.request_pause()
    t = 100
    while p.state != "pause":
        p.window(t)
        p.step(t)
        t += 1
    # the kit flips to "pause" and takes the first deceleration step in the same step()
    dv = 1.0 / (0.3 * RATE)
    assert p.velocity == pytest.approx(1.0 - dv)
    for _ in range(int(0.3 * RATE) - 2):
        p.window(t)
        p.step(t)
        t += 1
    assert p.velocity > 0.0
    p.window(t)
    p.step(t)
    assert p.velocity == pytest.approx(0.0, abs=1e-9)
    assert p.state == "pause"


def test_stop_target_needs_consecutive_level_rows_catch_long() -> None:
    p = MotionPlayer(load_motion(DATA / "catch_long.npz"))
    p.play()
    p.cursor = 1054.0
    assert p.request_pause() == 1146.0


def test_max_stop_wait_values() -> None:
    assert load_motion(DATA / "bad_hit.npz").max_stop_wait_s(1.0, 0.3) == 0.0
    m = load_motion(DATA / "catch_long.npz")
    assert m.max_stop_wait_s(1.0, 0.3) == pytest.approx(1.84, abs=0.02)
    assert m.max_stop_wait_s(0.5, 0.3) == pytest.approx(_brute_wait(m, 0.5, 0.3))


def test_max_stop_wait_counts_the_final_rows() -> None:
    n = 301
    level = np.ones(n, bool)
    level[n - 80 :] = False
    m = _synthetic(n, level)
    # The kit needs `run` consecutive level rows, run = ceil(speed*ramp*50/2)+2 = 10 here.
    # The longest wait starts at row n-79-run: no run fits, so the target is the last row.
    run = 10
    assert m.max_stop_wait_s(1.0, 0.3) == pytest.approx((78 + run) / RATE)
    assert m.max_stop_wait_s(1.0, 0.3) == pytest.approx(_brute_wait(m, 1.0, 0.3))


def test_stop_target_last_frame_ends_instead_of_pausing() -> None:
    n = 201
    level = np.zeros(n, bool)
    level[:5] = True
    m = _synthetic(n, level)
    p = MotionPlayer(m)
    p.play()
    p.cursor = 10.0
    assert p.request_pause() == n - 1.0
    seen = set()
    for t in range(400):
        p.window(t)
        p.step(t)
        seen.add(p.state)
        if p.state == "end":
            break
    assert p.state == "end"
    assert "pause" not in seen
    assert p.velocity == 0.0


def test_return_from_end_reaches_hold_in_return_s() -> None:
    n = 101
    p = MotionPlayer(_synthetic(n, np.ones(n, bool)), return_s=2.0)
    p.play()
    t = 0
    while p.state != "end":
        p.window(t)
        p.step(t)
        t += 1
    p.start_return(t)
    assert str(p.state) == "ret"
    # kit: ticks ret0..ret0+100 are sent as "ret" (101 windows); hold starts after the step at ret0+100
    for k in range(101):
        assert str(p.state) == "ret"
        p.window(t + k)
        p.step(t + k)
    assert str(p.state) == "hold"
    assert p.cursor == 0.0


def test_stop_target_cleared_when_replaying_after_end() -> None:
    n = 201
    level = np.zeros(n, bool)
    level[:10] = True
    p = MotionPlayer(_synthetic(n, level))
    p.play()
    p.cursor = 10.0
    assert p.request_pause() == n - 1.0
    t = 0
    while p.state != "end":
        p.window(t)
        p.step(t)
        t += 1
    p.play()
    assert p.request_pause() == 0.0  # old target n-1 must be gone


def _check_lookahead(p: MotionPlayer, t: int) -> None:
    """window(t) row k must equal the first row of window(t+k) with no command in between."""
    j, u = p.window(t)
    q = copy.deepcopy(p)
    for k in range(61):
        jk, uk = q.window(t + k)
        np.testing.assert_allclose(j[k], jk[0], atol=1e-12, err_msg=f"tick {t} row {k}")
        np.testing.assert_allclose(u[k], uk[0], atol=1e-12, err_msg=f"tick {t} row {k}")
        q.step(t + k)


def test_lookahead_rows_match_later_first_rows() -> None:
    p = MotionPlayer(load_motion(DATA / "bad_final.npz"))
    p.play()
    t = 0
    while p.cursor < 1140.0:
        p.window(t)
        p.step(t)
        t += 1
    p.request_pause()
    for _ in range(40):  # target is ahead: cruise, then pause flip and the ramp
        _check_lookahead(p, t)
        p.window(t)
        p.step(t)
        t += 1
    while p.state != "pause":
        p.window(t)
        p.step(t)
        t += 1
    for _ in range(25):  # inside and past the pause ramp
        _check_lookahead(p, t)
        p.window(t)
        p.step(t)
        t += 1
    p.window(t)
    p.start_return(t)
    for _ in range(20):  # start of the return blend
        _check_lookahead(p, t)
        p.window(t)
        p.step(t)
        t += 1


@pytest.mark.parametrize("kind", ["empty", "truncated", "npy"])
def test_load_motion_rejects_unreadable_files(tmp_path: Path, kind: str) -> None:
    path = tmp_path / "m.npz"
    raw = (DATA / "bad_final.npz").read_bytes()
    if kind == "empty":
        path.write_bytes(b"")
    elif kind == "truncated":
        path.write_bytes(raw[: len(raw) // 2])
    else:
        np.save(tmp_path / "m.npy", np.zeros(3))
        path = tmp_path / "m.npy"
    with pytest.raises(ValueError):
        load_motion(path)


def test_quat_sign_flip_in_source_is_removed(tmp_path: Path) -> None:
    z = np.load(DATA / "bad_final.npz")
    q = z["q"].copy()
    q[200:, 3:7] *= -1
    np.savez(tmp_path / "m.npz", q=q, fps=z["fps"])
    quat = load_motion(tmp_path / "m.npz").quat
    assert (np.sum(quat[1:] * quat[:-1], axis=1) >= 0).all()
    np.testing.assert_allclose(quat, load_motion(DATA / "bad_final.npz").quat, atol=1e-9)


def test_load_motion_rejects_zero_norm_quaternion(tmp_path: Path) -> None:
    z = np.load(DATA / "bad_final.npz")
    q = z["q"].copy()
    q[5, 3:7] = 0.0
    q[6, 3:7] = 0.0
    np.savez(tmp_path / "m.npz", q=q, fps=z["fps"])
    with pytest.raises(ValueError):
        load_motion(tmp_path / "m.npz")


@pytest.mark.parametrize(
    "kw",
    [
        {"speed": 0.0},
        {"speed": -1.0},
        {"ramp_s": 0.0},
        {"return_s": 0.0},
        {"look": 0},
        *({k: v} for k in ("speed", "ramp_s", "return_s") for v in (math.nan, math.inf)),
    ],
)
def test_player_rejects_bad_args(kw: dict[str, float]) -> None:
    with pytest.raises(ValueError):
        MotionPlayer(_synthetic(10, np.ones(10, bool)), **kw)  # type: ignore[arg-type]


def _session(n: int = 150, level: NDArray[np.bool_] | None = None, **kw: Any) -> MotionSession:
    lv = np.ones(n, bool) if level is None else level
    return MotionSession(MotionPlayer(_synthetic(n, lv)), **kw)


def _run(s: MotionSession, hook=None) -> list[tuple[int, str, Tick]]:  # type: ignore[no-untyped-def]
    """Advance until done; hook(i) runs before each advance. Returns (i, phase after, tick)."""
    out: list[tuple[int, str, Tick]] = []
    for i in range(3000):
        if hook is not None:
            hook(i)
        t = s.advance(i)
        out.append((i, s.phase, t))
        if s.phase == "done":
            return out
    raise AssertionError("session never finished")


def _phases(log: list[tuple[int, str, Tick]]) -> list[str]:
    seen: list[str] = []
    for _, ph, _ in log:
        if not seen or seen[-1] != ph:
            seen.append(ph)
    return seen


def _planner_ticks(log: list[tuple[int, str, Tick]]) -> list[int]:
    return [i for i, _, t in log if (True, True) in t.commands]


def _assert_settle(
    s: MotionSession, log: list[tuple[int, str, Tick]], settle_s: float = 1.0
) -> None:
    assert sum(1 for _, ph, _ in log if ph == "settle") == round(settle_s * RATE)
    last = [t.pose for _, _, t in log if t.pose is not None][-1]
    assert last is not None
    m = s._player._m
    np.testing.assert_allclose(last[0][0], m.joints[0])
    np.testing.assert_allclose(last[1][0], m.quat[0])


def test_session_full_run_ends_with_five_planner_commands() -> None:
    s = _session()
    log = _run(s)
    ticks = _planner_ticks(log)
    assert len(ticks) == 5
    assert np.diff(ticks).tolist() == [5, 5, 5, 5]
    assert all(t.pose is None for _, ph, t in log if ph == "handback" or ph == "done")
    assert s.phase == "done"
    assert s.outcome == "finished"
    _assert_settle(s, log)
    assert s.advance(9999) == Tick((), None)


def test_session_return_starts_only_at_zero_velocity() -> None:
    s = _session(n=300)
    p = s._player
    prev: dict[str, object] = {}
    first_ret: list[tuple[float, np.ndarray, np.ndarray]] = []

    def hook(i: int) -> None:
        if i == 150:
            s.request_stop()
        prev["v"] = p.velocity
        prev["pose"] = prev.get("cur")

    for i in range(3000):
        hook(i)
        before = s.phase
        t = s.advance(i)
        if t.pose is not None:
            if s.phase == "ret" and before == "stopping":
                first_ret.append((float(prev["v"]), t.pose[0][0], prev["cur"]))  # type: ignore[arg-type]
                break
            prev["cur"] = t.pose[0][0]
    assert len(first_ret) == 1
    v, j0, last = first_ret[0]
    assert v == 0.0
    np.testing.assert_allclose(j0, last)


def test_session_stop_with_last_frame_target_still_returns() -> None:
    n = 201
    level = np.zeros(n, bool)
    level[:5] = True
    s = _session(n=n, level=level)
    log = _run(s, lambda i: s.request_stop() if i == 130 else None)
    assert _phases(log) == ["hold", "play", "stopping", "ret", "settle", "handback", "done"]
    assert str(s.outcome).startswith("stopped at")


def test_session_rejects_hold_s_under_half_second() -> None:
    with pytest.raises(ValueError):
        _session(hold_s=0.49)


@pytest.mark.parametrize(
    "kw",
    [
        {"hold_s": math.nan},
        {"hold_s": math.inf},
        {"settle_s": math.nan},
        {"settle_s": math.inf},
        {"settle_s": -0.1},
    ],
)
def test_session_rejects_bad_config(kw: dict[str, Any]) -> None:
    with pytest.raises(ValueError):
        _session(**kw)


@pytest.mark.parametrize("state", ["play", "ret"])
def test_session_rejects_player_not_in_hold(state: str) -> None:
    p = MotionPlayer(_synthetic(50, np.ones(50, bool)))
    p.play()
    if state == "ret":
        p.start_return(0)
    with pytest.raises(ValueError):
        MotionSession(p)


def test_session_hold_sends_three_pose_commands_then_plays_after_hold_s() -> None:
    s = _session()
    log = _run(s)
    cmd_ticks = [i for i, _, t in log if (True, False) in t.commands]
    assert cmd_ticks == [10, 15, 20]
    assert all(t.commands == ((True, False),) for i, _, t in log if i in cmd_ticks)
    assert all(t.pose is not None for _, ph, t in log if ph in ("hold", "play"))
    assert [ph for i, ph, _ in log if i in (98, 99, 100)] == ["hold", "hold", "play"]


def test_session_stop_mid_play_pauses_on_level_frame_then_returns() -> None:
    s = _session(n=300)
    log = _run(s, lambda i: s.request_stop() if i == 150 else None)
    assert _phases(log) == ["hold", "play", "stopping", "ret", "settle", "handback", "done"]
    assert str(s.outcome).startswith("stopped at")
    assert len(_planner_ticks(log)) == 5
    _assert_settle(s, log)


def test_session_stop_twice_is_idempotent() -> None:
    s = _session(n=300)
    msgs: list[str] = []

    def hook(i: int) -> None:
        if i in (150, 151, 152):
            msgs.append(s.request_stop())

    log = _run(s, hook)
    assert len(_planner_ticks(log)) == 5
    assert msgs[1] == msgs[2] == "already ending"
    assert msgs[0] != "already ending"
    assert str(s.outcome).startswith("stopped at")


def test_session_stop_during_hold_skips_return() -> None:
    s = _session()
    log = _run(s, lambda i: s.request_stop() if i == 30 else None)
    assert "ret" not in _phases(log)
    assert "play" not in _phases(log)
    assert s.outcome == "stopped before the motion started"
    assert len(_planner_ticks(log)) == 5


def test_session_stop_during_return_changes_nothing() -> None:
    s = _session()
    state = {"done": False}

    def hook(i: int) -> None:
        if s.phase == "ret" and not state["done"]:
            state["done"] = True
            assert s.request_stop() == "already ending"
            assert s.phase == "ret"

    log = _run(s, hook)
    assert state["done"]
    assert s.outcome == "finished"
    assert _phases(log) == ["hold", "play", "ret", "settle", "handback", "done"]


# ---------------------------------------------------------------- pause (task 4a)


def _same(a: Tick, b: Tick) -> bool:
    if a.commands != b.commands or (a.pose is None) != (b.pose is None):
        return False
    return a.pose is None or (
        b.pose is not None
        and np.array_equal(a.pose[0], b.pose[0])
        and np.array_equal(a.pose[1], b.pose[1])
    )


def _two_to_row(name: str, row: float) -> tuple[MotionSession, MotionSession, int]:
    """Two sessions on the same motion, advanced together until the cursor passes `row`."""
    m = load_motion(DATA / f"{name}.npz")
    a, b = MotionSession(MotionPlayer(m)), MotionSession(MotionPlayer(m))
    i = 0
    while not (a._player.state == "play" and a._player.cursor > row):
        assert _same(a.advance(i), b.advance(i))
        i += 1
    return a, b, i


@pytest.mark.parametrize(("name", "row"), [("bad_hit", 200.0), ("catch_long", 1053.0)])
def test_pause_slows_down_like_a_stop_then_holds_the_pause_pose(name: str, row: float) -> None:
    stop, pause, i = _two_to_row(name, row)
    said = stop.request_stop()
    t = said.removeprefix("stopping at ").removesuffix(" s")
    assert pause.request_pause() == (
        f"pause requested; slowing to a level-feet stop near {t} s. If the motion ends first,"
        " the robot returns to the start pose instead."
    )
    assert pause.phase == "pausing"
    slowdown = 0
    while True:
        ts, tp = stop.advance(i), pause.advance(i)
        i += 1
        if stop.phase == "ret":
            break
        assert _same(ts, tp), slowdown  # the slowdown rows are a stop's
        slowdown += 1
    assert pause.phase == "paused" and pause._player.velocity == 0.0
    assert tp.commands == () and tp.pose is not None
    first = tp.pose
    assert np.ptp(first[0], axis=0).max() == 0.0  # every row: the pose at the frozen cursor
    for _ in range(300):  # 6 s, longer than any deadline
        t = pause.advance(i)
        i += 1
        assert pause.phase == "paused" and pause._player.velocity == 0.0
        assert t.commands == () and t.pose is not None
        assert np.array_equal(t.pose[0], first[0]) and np.array_equal(t.pose[1], first[1])


def test_stop_after_pause_returns_from_the_pause_pose() -> None:
    s = MotionSession(MotionPlayer(load_motion(DATA / "bad_hit.npz")))
    seen = {"paused": 0, "pose": None}

    def hook(i: int) -> None:
        if s.phase == "play" and s._player.cursor > 200:
            s.request_pause()
        if s.phase == "paused":
            seen["paused"] += 1
            if seen["paused"] == 30:
                assert s.request_stop().startswith("returning from the pause at")

    log = _run(s, hook)
    paused = [t for _, ph, t in log if ph == "paused"]
    assert len(paused) == 30 and paused[-1].pose is not None
    ret = [t for _, ph, t in log if ph == "ret"]
    assert len(ret) == 101
    assert ret[0].pose is not None
    np.testing.assert_allclose(ret[0].pose[0][0], paused[-1].pose[0][0])
    _assert_settle(s, log)
    assert len(_planner_ticks(log)) == 5
    assert _phases(log) == [
        "hold",
        "play",
        "pausing",
        "paused",
        "ret",
        "settle",
        "handback",
        "done",
    ]
    assert str(s.outcome).startswith("paused at") and str(s.outcome).endswith(", then stopped")


def test_stop_during_the_pause_slowdown_is_an_ordinary_stop() -> None:
    a, b, i = _two_to_row("catch_long", 1053.0)
    said = a.request_stop()
    b.request_pause()
    assert _same(a.advance(i), b.advance(i))
    i += 1
    assert b.request_stop() == said
    assert b.phase == "stopping"
    while a.phase != "done":
        assert _same(a.advance(i), b.advance(i))
        i += 1
    assert b.phase == "done" and a.outcome == b.outcome and str(b.outcome).startswith("stopped at")


def test_pause_answers_in_each_phase() -> None:
    s = _session()
    answers: dict[str, str] = {}

    def hook(i: int) -> None:
        if s.phase == "hold" and "hold" not in answers:
            answers["hold"] = s.request_pause()
            assert s.phase == "hold"
        if s.phase == "play" and i > 110:
            answers["play"] = s.request_pause()
            answers["pausing"] = s.request_pause()
        if s.phase == "paused" and "paused" not in answers:
            answers["paused"] = s.request_pause()
            s.request_stop()
        if s.phase == "ret" and "ret" not in answers:
            answers["ret"] = s.request_pause()

    _run(s, hook)
    assert answers["hold"] == "not playing yet"
    assert answers["play"].startswith("pause requested; slowing to a level-feet stop near")
    assert answers["pausing"] == answers["play"]  # still slowing: the same answer
    assert re.fullmatch(
        r"paused at \d+\.\d\d s; holding this pose until stop_motion", answers["paused"]
    )
    assert answers["ret"] == "already ending"


def test_pause_that_reaches_the_motion_end_returns() -> None:
    s = _session(level=np.zeros(150, bool))  # never level: the stop target is the last frame
    log = _run(s, lambda i: s.request_pause() if i == 110 else None)
    assert "paused" not in _phases(log) and "ret" in _phases(log)
    assert len(_planner_ticks(log)) == 5


@pytest.mark.parametrize(
    ("name", "row"), [("bad_hit", 100.0), ("bad_hit", 333.0), ("catch_long", 1053.0)]
)
def test_the_reported_rest_time_is_the_real_one(name: str, row: float) -> None:
    """The stop target is where the slowdown starts; the replies give where it comes to rest."""
    stop, pause, i = _two_to_row(name, row)
    said_stop = stop.request_stop()
    said_pause = pause.request_pause()
    while pause.phase != "paused":
        pause.advance(i)
        i += 1
    while stop.phase != "done":
        stop.advance(i)
        i += 1
    t = said_stop.removeprefix("stopping at ").removesuffix(" s")
    assert stop.outcome == f"stopped at {t} s"
    assert f"near {t} s." in said_pause
    assert pause.request_pause() == f"paused at {t} s; holding this pose until stop_motion"
    assert pause.request_stop() == f"returning from the pause at {t} s"
    while pause.phase != "done":
        pause.advance(i)
        i += 1
    assert pause.outcome == f"paused at {t} s, then stopped"


def test_pause_a_few_ticks_before_the_end_returns_and_says_so() -> None:
    level = np.ones(150, bool)
    level[140:] = False  # not level at the end: the stop target is the last frame
    s = _session(level=level)
    answers: list[str] = []

    def hook(i: int) -> None:
        if s.phase == "play" and s._player.cursor >= 145 and not answers:
            answers.append(s.request_pause())
        if s.phase == "ret" and len(answers) == 1:
            answers.append(s.request_pause())

    log = _run(s, hook)
    assert answers[0].startswith("pause requested; slowing to a level-feet stop near")
    assert answers[0].endswith(
        "If the motion ends first, the robot returns to the start pose instead."
    )
    assert answers[1] == "the motion reached its end; returning to the start pose (not paused)"
    assert "paused" not in _phases(log)
    assert s.outcome == "finished"


# ---------------------------------------------------------------- freeze (task 4c)

RAMP_TICKS = round(0.3 * RATE)  # the default ramp_s


def _one_to(name: str, row: float, **kw: Any) -> tuple[MotionSession, int]:
    s = MotionSession(MotionPlayer(load_motion(DATA / f"{name}.npz")), **kw)
    i = 0
    while not (s._player.state == "play" and s._player.cursor > row):
        s.advance(i)
        i += 1
    return s, i


def _finish(s: MotionSession, i: int) -> list[tuple[int, str, Tick]]:
    log = []
    while s.phase != "done":
        t = s.advance(i)
        log.append((i, s.phase, t))
        i += 1
    return log


def _check_slow_return(
    s: MotionSession, slowdown: list[Tick], log: list[tuple[int, str, Tick]]
) -> None:
    """The return after a freeze: freeze_return_s * 50 + 1 windows from the rest pose, no jump,
    ending at the start pose; then the settle and five planner commands."""
    ret = [t.pose for _, ph, t in log if ph == "ret"]
    assert len(ret) == round(4.0 * RATE) + 1
    assert all(p is not None for p in ret)
    last = slowdown[-1].pose
    assert last is not None and ret[0] is not None
    np.testing.assert_array_equal(ret[0][0][0], last[0][0])  # starts where the robot is
    rows = np.array([p[0][0] for p in ret if p is not None])
    steps = np.abs(np.diff(rows, axis=0)).max(axis=1)
    assert steps[0] <= steps.max() and steps[0] < 1e-3  # the blend starts gently
    np.testing.assert_allclose(rows[-1], s._player._m.joints[0])
    _assert_settle(s, log)
    assert len(_planner_ticks(log)) == 5


@pytest.mark.parametrize(
    ("name", "row"),
    [("bad_hit", 100.0), ("bad_hit", 349.0), ("bad_hit", 600.0), ("catch_long", 1053.0)],
)
def test_freeze_ramps_down_where_it_is_then_returns_slowly(name: str, row: float) -> None:
    s, i = _one_to(name, row)
    p = s._player
    c0, v0 = p.cursor, p.velocity
    said = s.request_freeze()
    assert re.fullmatch(
        r"freeze: playback starts slowing down at once, without waiting for level feet; playback "
        r"speed reaches zero at \d+\.\d\d s, then a 4\.0 s return to the start pose",
        said,
    ), said
    slowdown: list[Tick] = []
    velocities = [v0]
    while s.phase == "stopping":
        t = s.advance(i)
        i += 1
        if s.phase == "stopping":
            slowdown.append(t)
            velocities.append(p.velocity)
    assert s.phase == "ret"
    # Velocity strictly down to 0 within the ramp; never longer than a normal ramp.
    assert all(b < a for a, b in pairwise(velocities)) and velocities[-1] == 0.0
    # A normal ramp from full speed, by the player's own steps (15 steps of 1/15 leave a float
    # residue of about 1e-16, so it takes 16): a freeze is never longer.
    normal, v, dv = 0, 1.0, p._dv()
    while v > 0:
        v, normal = max(v - dv, 0.0), normal + 1
    assert len(velocities) - 1 <= normal
    assert velocities[min(RAMP_TICKS, len(velocities) - 1)] < 1e-9  # ~0 within ramp_s * 50
    rest_c = float(said.split("reaches zero at ")[1].split(" s")[0]) * RATE
    assert rest_c - c0 <= v0 * (RAMP_TICKS + 1) / 2 + 1e-6, rest_c - c0
    print(
        f"\nfreeze {name} row {c0:.0f}: rest after {len(velocities) - 1} ticks, {rest_c - c0:.1f} rows"
    )
    log = [(i - 1, "ret", t), *_finish(s, i)]  # t: the first return window
    _check_slow_return(s, slowdown, log)
    assert s.outcome == f"freeze at {rest_c / RATE:.2f} s"


def test_freeze_at_catch_long_1054_rests_far_earlier_than_a_stop() -> None:
    stop, i = _one_to("catch_long", 1053.0)
    freeze, _ = _one_to("catch_long", 1053.0)
    said_stop, said_freeze = stop.request_stop(), freeze.request_freeze()
    t_stop = float(said_stop.removeprefix("stopping at ").removesuffix(" s"))
    t_freeze = float(said_freeze.split("reaches zero at ")[1].split(" s")[0])
    print(f"\ncatch_long row 1054: stop rests at {t_stop:.2f} s, freeze at {t_freeze:.2f} s")
    assert t_stop - t_freeze > 1.5  # the stop keeps dancing up to 1.84 s for level feet


def test_freeze_during_the_ramp_up() -> None:
    s = _session()
    log = _run(s, lambda i: s.request_freeze() if s.phase == "play" and s._n == 2 else None)
    assert _phases(log) == ["hold", "play", "stopping", "ret", "settle", "handback", "done"]
    assert sum(1 for _, ph, _ in log if ph == "ret") == round(4.0 * RATE) + 1
    assert str(s.outcome).startswith("freeze at")


def test_freeze_on_the_last_ticks_still_returns_slowly() -> None:
    s = _session()
    log = _run(
        s, lambda i: s.request_freeze() if s.phase == "play" and s._player.cursor >= 148 else None
    )
    assert "ret" in _phases(log) and len(_planner_ticks(log)) == 5
    assert sum(1 for _, ph, _ in log if ph == "ret") == round(4.0 * RATE) + 1
    assert str(s.outcome).startswith("freeze at")


@pytest.mark.parametrize("first", ["pause", "stop"])
def test_freeze_overrides_a_slowdown_waiting_for_level_feet(first: str) -> None:
    s, i = _one_to("catch_long", 1053.0)
    ref, _ = _one_to("catch_long", 1053.0)
    t_ref = float(ref.request_freeze().split("reaches zero at ")[1].split(" s")[0])
    getattr(s, f"request_{first}")()
    assert s.phase == ("pausing" if first == "pause" else "stopping")
    said = s.request_freeze()
    assert said.startswith("freeze: playback starts slowing down at once"), said
    assert float(said.split("reaches zero at ")[1].split(" s")[0]) == t_ref  # same tick, same rest
    log = _finish(s, i)
    assert "paused" not in _phases(log)
    assert sum(1 for _, ph, _ in log if ph == "ret") == round(4.0 * RATE) + 1
    assert s.outcome == f"freeze at {t_ref:.2f} s"


def test_freeze_while_paused_returns_slowly_from_the_held_pose() -> None:
    s, i = _one_to("bad_hit", 200.0)
    s.request_pause()
    while s.phase != "paused":
        s.advance(i)
        i += 1
    t = f"{s._paused_at / RATE:.2f}"
    assert (
        s.request_freeze()
        == f"returning now from the pause at {t} s: a 4.0 s return to the start pose"
    )
    log = _finish(s, i)
    assert sum(1 for _, ph, _ in log if ph == "ret") == round(4.0 * RATE) + 1
    assert s.outcome == f"paused at {t} s, then freeze"


def test_freeze_in_hold_and_twice() -> None:
    s = _session()
    assert s.request_freeze() == "stopping before the motion started"
    log = _run(s)
    assert "play" not in _phases(log) and "ret" not in _phases(log)
    s2, i = _one_to("bad_hit", 100.0)
    assert s2.request_freeze().startswith("freeze: playback starts")
    assert s2.request_freeze().startswith(
        "freeze: playback starts"
    )  # still slowing: the same answer
    while s2.phase == "stopping":
        s2.advance(i)
        i += 1
    assert s2.request_freeze() == "already ending"


@pytest.mark.parametrize("value", [0.0, -1.0, math.inf, math.nan])
def test_session_rejects_bad_freeze_return(value: float) -> None:
    with pytest.raises(ValueError):
        _session(freeze_return_s=value)


def test_wave_x3_fixture_matches_its_generator_and_never_waits_to_stop():
    stored = np.load(DATA / "wave_x3.npz")
    assert np.array_equal(stored["q"], build_wave_x3().astype(np.float32))
    motion = load_motion(DATA / "wave_x3.npz")
    assert motion.level.all() and motion.max_stop_wait_s(1.0, 0.3) == 0.0
    assert np.allclose(motion.joints[0], motion.joints[-1])
    assert np.allclose(motion.joints[0], load_motion(DATA / "bad_hit.npz").joints[0], atol=1e-6)


@pytest.mark.parametrize("name", list(CLIPS))
def test_greeter_motions_move_only_the_arms_from_and_back_to_the_kit_start_pose(
    name: str, tmp_path: Path
) -> None:
    q = build_greeter(name)
    base = np.load(DATA / "bad_hit.npz")["q"][0].astype(np.float64)
    assert np.array_equal(q[0], base) and np.array_equal(q[-1], base)
    assert np.array_equal(q[:, :22], np.tile(base[:22], (len(q), 1)))  # root, legs and waist
    speed = np.abs(np.diff(q[:, 7:], axis=0)).max(axis=1) * RATE
    assert speed.max() < 7.5  # sonic_arm_skill's ceiling for a clip
    # The approach and the way back (each at least 1 s) stay under the blend limit.
    assert speed[:49].max() <= BLEND_DQ + 1e-9 and speed[-49:].max() <= BLEND_DQ + 1e-9
    path = tmp_path / f"{name}.npz"
    np.savez(path, q=q.astype(np.float32), fps=np.float64(RATE), feet_level=np.ones(len(q), bool))
    motion = load_motion(path)
    assert motion.level.all() and motion.max_stop_wait_s(1.0, 0.3) == 0.0


def _hold_rows(log: list[tuple[int, str, Tick]], ticks: int = 100) -> NDArray[np.float64]:
    """Row 0 of each of the hold's pose windows."""
    rows = []
    for i, _, t in log[:ticks]:
        assert t.pose is not None, i
        rows.append(t.pose[0][0])
    return np.array(rows)


def test_the_hold_blends_from_the_measured_joints_to_the_start_pose() -> None:
    m = _synthetic(150, np.ones(150, bool))
    start = m.joints[0]
    measured = start + np.linspace(-0.4, 0.4, 29)
    s = MotionSession(MotionPlayer(m), enter_joints=measured)
    assert s.enter == pytest.approx((1.3, 0.4))
    log = _run(s)
    rows = _hold_rows(log)
    assert np.allclose(rows[:21], measured)  # the measured pose until the last pose-mode command
    assert np.allclose(rows[85:], start)  # the start pose itself 0.3 s before the motion
    speed = np.abs(np.diff(rows, axis=0)).max(axis=1) * RATE
    assert speed.max() <= 1.5 * 0.4 / 1.3 + 1e-9  # a smoothstep: no step, a low peak speed
    assert (np.diff(np.abs(rows - start).max(axis=1)) <= 1e-12).all()  # only ever closer
    for i in (0, 20, 50, 84):  # each window looks ahead along the same path
        t = log[i][2]
        assert t.pose is not None
        joints, quat = t.pose
        ahead = min(60, 99 - i)
        assert np.allclose(joints[: ahead + 1], rows[i : i + ahead + 1])
        assert np.array_equal(quat, np.tile(m.quat[0], (61, 1)))  # the start pose's root
    # From the first tick of the motion on, the run is the one without a blend.
    plain = _run(MotionSession(MotionPlayer(m)))
    assert len(log) == len(plain)
    for (_, phase, t), (_, plain_phase, plain_t) in zip(log[100:], plain[100:], strict=True):
        assert phase == plain_phase and t.commands == plain_t.commands
        assert (t.pose is None) == (plain_t.pose is None)
        if t.pose is not None and plain_t.pose is not None:
            assert np.array_equal(t.pose[0], plain_t.pose[0])
    assert [t.commands for _, _, t in log[:100]] == [t.commands for _, _, t in plain[:100]]


def test_a_hold_too_short_for_a_blend_is_the_start_pose_as_before() -> None:
    m = _synthetic(150, np.ones(150, bool))
    s = MotionSession(MotionPlayer(m), hold_s=1.0, enter_joints=m.joints[0] + 0.2)
    assert s.enter is None and "leaves less than" in s.no_enter
    plain = MotionSession(MotionPlayer(m), hold_s=1.0)
    assert plain.enter is None and plain.no_enter == "no measured joints"
    for (_, _, t), (_, _, plain_t) in zip(_run(s), _run(plain), strict=True):
        assert t.commands == plain_t.commands and (t.pose is None) == (plain_t.pose is None)
        if t.pose is not None and plain_t.pose is not None:
            assert np.array_equal(t.pose[0], plain_t.pose[0])


@pytest.mark.parametrize(
    ("offset", "hold_s"),
    [
        (1.2, 2.0),  # not the pose of a robot that stands under the planner
        (math.nan, 2.0),
        (1.2, 1.0),  # also when the hold is too short for any blend
        (0.8, 1.2),  # 0.5 s for 0.8 rad: a peak of 2.4 rad/s
    ],
)
def test_a_start_too_far_or_too_fast_from_the_measured_pose_is_refused(
    offset: float, hold_s: float
) -> None:
    m = _synthetic(150, np.ones(150, bool))
    with pytest.raises(ValueError, match="from the start pose"):
        MotionSession(MotionPlayer(m), hold_s=hold_s, enter_joints=m.joints[0] + offset)
    assert MotionSession(MotionPlayer(m), hold_s=1.2, enter_joints=m.joints[0] + 0.6).enter


def test_a_stop_in_the_blend_hands_back_and_a_started_player_takes_no_blend() -> None:
    m = _synthetic(150, np.ones(150, bool))
    s = MotionSession(MotionPlayer(m), enter_joints=m.joints[0] + 0.3)
    log = _run(s, hook=lambda i: s.request_stop() if i == 40 else None)
    assert s.outcome == "stopped before the motion started"
    assert all(t.pose is None for i, _, t in log if i >= 40)  # the planner takes over at once
    p = MotionPlayer(m)
    with pytest.raises(ValueError):
        p.enter_from(np.zeros(28), 20, 65)
    with pytest.raises(ValueError):
        p.enter_from(np.zeros(29), 20, 0)
    p.window(0)
    p.play()
    with pytest.raises(ValueError):
        p.enter_from(np.zeros(29), 20, 65)
