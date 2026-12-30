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

"""Dance fix on made-up motions and runs (kinematic, no physics run)."""

from __future__ import annotations

from collections.abc import Callable
import json
import math
import os
from pathlib import Path
import tracemalloc
from typing import Any, NamedTuple

import numpy as np
from numpy.typing import NDArray
import pytest

from dimos.robot.unitree.g1 import sonic_dance_fix
from dimos.robot.unitree.g1.sonic_arm_reference import MOTOR_NAMES
from dimos.robot.unitree.g1.sonic_dance_contacts import (
    DIST_MAX,
    HAND_KINDS,
    KINDS,
    Stretch,
    _step_cursor,
    gaps,
    stretches,
)
from dimos.robot.unitree.g1.sonic_dance_fix import (
    BLEND_S,
    CHANGE_VEL_CAP,
    FixResult,
    _Measure,
    fix_motion,
    write_fixed,
)
from dimos.robot.unitree.g1.sonic_dance_sim import (
    DEFAULT_HAND,
    DEX3,
    DanceRobot,
    hand_target,
    load_run,
)
from dimos.robot.unitree.g1.sonic_motion_core import MotionPlayer, load_motion

needs_scenes = pytest.mark.skipif(
    not Path(os.environ.get("GEAR_SONIC_SCENE", "/nonexistent")).is_file()
    or not Path(os.environ.get("GEAR_SONIC_SCENE_29DOF", "/nonexistent")).is_file(),
    reason="GEAR_SONIC_SCENE and GEAR_SONIC_SCENE_29DOF must point at the scene files",
)

# the real recordings: G1_DANCE_DATA is the root that holds g1-dex3-dance-check/
RECORDINGS = Path(os.environ.get("G1_DANCE_DATA", "/nonexistent")) / "g1-dex3-dance-check/_fix"
ORIGIN_MOTION = Path(__file__).parent / "test_data" / "motion_player" / "bad_hit.npz"
needs_recordings = pytest.mark.skipif(
    not (RECORDINGS / "bad_hit_dex3_closed_m30_o10_r0.npz").is_file()
    or not (RECORDINGS / "bad_hit_dex3_closed_m30_o10_r0_run.npz").is_file()
    or not ORIGIN_MOTION.is_file(),
    reason="G1_DANCE_DATA must hold g1-dex3-dance-check/_fix with the real bad_hit recordings",
)

MARGIN = 0.02
ELBOW = 25  # the right elbow, motor index; the right hand goes into the torso above about 1.0 rad
RIGHT_KINDS = ("right_hand-body", "right_hand-hip")  # the made-up contact is with the hip link
HAND_COLS = [KINDS.index(k) for k in HAND_KINDS]
ARM = slice(22, 36)  # arm columns of q [N, 36]
# searched once: both gaps are below 0.01 m, the right hand between the hip and the left hand
BETWEEN = [0.29, -0.14, -0.92, 1.69, 0, 0, 0, 0.82, 0.08, 0.45, 0.76, 0, 0, 0]
# the arms crossed in front of the body: about 0.58 rad are needed for a 0.09 m margin, more for 0.099
CROSSED = [0.3, -0.5, 0, 1.6, 0, 0, 0, 0.3, 0.5, 0, 1.6, 0, 0, 0]


@pytest.fixture(scope="module")
def robot() -> DanceRobot:
    return DanceRobot(DEFAULT_HAND)


@pytest.fixture(scope="module")
def robot_dex3() -> DanceRobot:
    return DanceRobot(DEX3)


def elbow_profile(
    n: int, spans: list[tuple[int, int, float]], ramp: int = 6
) -> NDArray[np.float64]:
    """Right elbow angle per frame: each span (f0, f1, value) is a plateau with linear ramps."""
    e = np.zeros(n)
    for f0, f1, v in spans:
        x = [f0 - ramp, f0, f1, f1 + ramp]
        e = np.maximum(e, np.interp(np.arange(n), x, [0, v, v, 0]))
    return e


def motion(robot: DanceRobot, elbow: NDArray[np.float64], arms: list[float] | None = None) -> Any:
    """q [N, 36] float32: the standing pose with the right elbow of `elbow`, or, with `arms`
    (14 values), both arms fixed to them (then only the length of `elbow` is used)."""
    q = np.zeros((len(elbow), 36), np.float32)
    q[:, :7] = robot.m.qpos0[:7]
    if arms is None:
        q[:, 7 + ELBOW] = elbow
    else:
        q[:, ARM] = arms
    return q


def write_motion(
    path: Path, q: Any, fps: float, *, feet: bool = True, meta: str | None = None
) -> Path:
    extra: dict[str, Any] = {}
    if feet:
        extra["feet_level"] = np.ones(len(q), bool)
    if meta is not None:
        extra["meta"] = np.array(meta)
    np.savez(path, q=q, fps=np.array(fps), hand=np.zeros((len(q), 7), np.float32), **extra)
    return path


def base_qpos(robot: DanceRobot, n: int) -> NDArray[np.float64]:
    """n standing poses; the Dex3 fingers hold the fist."""
    qpos = np.tile(robot.m.qpos0, (n, 1))
    for side, qadr in robot.finger_qadr.items():
        qpos[:, qadr] = hand_target(robot.profile, side)
    return qpos


def make_run(
    robot: DanceRobot,
    src: Path,
    fps: float,
    *,
    hold: int = 0,
    hold_elbow: float | None = None,
    ret: int = 0,
    ret_elbow: float | None = None,
    settle: int = 0,
    settle_arms: list[float] | None = None,
    planner: int = 0,
    planner_elbow: float | None = None,
    accel: bool = False,
) -> dict[str, NDArray[Any]]:
    """A run dict from the motion's own joints on the standing root pose, with the poses of the
    player's interpolation: `hold` ticks at frame 0, the play ticks (cursor = 50 Hz row; the tick
    index, or with `accel` the player's speed ramp), `ret` ticks at the last frame, `settle` ticks
    and `planner` ticks at frame 0 (with `settle_arms` / `planner_elbow` in place)."""
    m = load_motion(src)
    player = MotionPlayer(m)
    last = len(m.joints) - 1
    if accel:
        cum = np.concatenate([[0.0], np.cumsum(np.minimum(np.arange(1, 1000), 15) / 15)])
        play_c = np.append(cum[cum < last], float(last))
    else:
        play_c = np.arange(0, last + 1, dtype=np.float64)
    phase = np.array(
        ["hold"] * hold
        + ["play"] * len(play_c)
        + ["ret"] * ret
        + ["settle"] * settle
        + ["planner"] * planner
    )
    cursor = np.full(len(phase), np.nan)
    cursor[hold : hold + len(play_c)] = play_c
    n = 4 * len(phase)
    c_step = _step_cursor(cursor, n)
    tick = np.arange(n) // 4
    motors = np.tile(m.joints[0], (n, 1))
    for s in np.flatnonzero(phase[tick] == "play"):
        motors[s] = player._pose_at(float(c_step[s]))[0]
    motors[phase[tick] == "ret"] = m.joints[-1]
    qadr = robot.qadr
    qpos = base_qpos(robot, n)
    qpos[:, :7] = np.load(src)["q"][0, :7]
    qpos[:, qadr] = motors
    for name, elbow in (("hold", hold_elbow), ("ret", ret_elbow), ("planner", planner_elbow)):
        if elbow is not None:
            qpos[phase[tick] == name, qadr[ELBOW]] = elbow
    if settle_arms is not None:
        qpos[np.ix_(phase[tick] == "settle", qadr[15:29])] = settle_arms
    return {
        "phase": phase,
        "session_phase": phase,
        "cursor": cursor,
        "qpos200": qpos,
        "contacts200": np.array(["[]"] * n, dtype="<U2"),
        "fps": np.array(fps),
    }


def player_arms(path: Path, cursors: NDArray[Any]) -> NDArray[np.float64]:
    """The 14 arm joints the player gives at each 50 Hz row cursor of the motion file."""
    player = MotionPlayer(load_motion(path))
    return np.array([player._pose_at(float(c))[0][15:29] for c in cursors])


def player_clearance(
    robot: DanceRobot,
    src: Path,
    dst: Path,
    run: dict[str, NDArray[Any]],
    before: int | None = None,
) -> float:
    """The smallest hand distance over the play steps of the run (with `before`: those before
    that step) with the change from `src` to `dst` added the way the player does it (two-stage
    interpolation, its own code)."""
    n = len(run["qpos200"])
    cursor = _step_cursor(run["cursor"], n)
    steps = np.flatnonzero(np.repeat(run["phase"], 4) == "play")
    steps = steps if before is None else steps[steps < before]
    qpos = run["qpos200"][steps].copy()
    qpos[:, robot.qadr[15:29]] += player_arms(dst, cursor[steps]) - player_arms(src, cursor[steps])
    return float(gaps(robot, qpos).dist[:, HAND_COLS].min())


def gaps_of(robot: DanceRobot, q: Any) -> NDArray[np.float64]:
    """The kinematic hand distances [N, K] of a motion's frames (root and legs from the file)."""
    qf = np.asarray(q, np.float64)
    qpos = base_qpos(robot, len(qf))
    qpos[:, :7] = qf[:, :7]
    qpos[:, robot.qadr] = qf[:, 7:]
    return np.asarray(gaps(robot, qpos).dist[:, HAND_COLS])


class Case(NamedTuple):
    src: Path
    q: Any
    run: dict[str, NDArray[Any]]
    found: list[Stretch]
    fps: float


def make_case(
    robot: DanceRobot,
    tmp_path: Path,
    fps: float,
    elbow: NDArray[np.float64],
    *,
    margin: float = MARGIN,
    arms: list[float] | None = None,
    name: str = "src",
    **run_kw: Any,
) -> Case:
    q = motion(robot, elbow, arms)
    src = write_motion(tmp_path / f"{name}.npz", q, fps)
    return case_of(robot, src, fps, margin, **run_kw)


def case_of(robot: DanceRobot, src: Path, fps: float, margin: float, **run_kw: Any) -> Case:
    run = make_run(robot, src, fps, **run_kw)
    found = stretches(gaps(robot, run["qpos200"]), run, robot, margin=margin)
    return Case(src, np.load(src)["q"], run, found, fps)


def standard(
    robot: DanceRobot, tmp_path: Path, fps: float = 30.0, v: float = 1.15, margin: float = MARGIN
) -> Case:
    """6 s, the right elbow bends the hand into the hip from 2 s to 4 s (0.3 s ramps)."""
    n = round(6 * fps) + 1
    spans = [(round(2 * fps), round(4 * fps), v)]
    return make_case(robot, tmp_path, fps, elbow_profile(n, spans, round(0.3 * fps)), margin=margin)


def solve(robot: DanceRobot, c: Case, margin: float = MARGIN, **kw: Any) -> FixResult:
    return fix_motion(c.src, c.run, c.found, robot, margin=margin, **kw)


def src64(c: Case) -> Any:
    return np.asarray(np.load(c.src)["q"], np.float64)


def right_hand(c: Case) -> list[Stretch]:
    return [s for s in c.found if s.kind in RIGHT_KINDS]


@needs_scenes
def test_made_up_contact_is_gone_after_the_fix(robot: DanceRobot, tmp_path: Path) -> None:
    c = standard(robot, tmp_path)
    assert gaps_of(robot, c.q).min() < MARGIN  # made-up contact
    res = solve(robot, c)
    assert res.not_fixed == []
    assert gaps_of(robot, res.q).min() >= MARGIN - 1e-4
    assert res.changed_frames > 0 and 0 < res.max_change_rad <= sonic_dance_fix.MAX_CHANGE


@needs_scenes
def test_only_arm_columns_change(robot: DanceRobot, tmp_path: Path) -> None:
    c = standard(robot, tmp_path)
    res = solve(robot, c)
    dst = tmp_path / "dst.npz"
    write_fixed(c.src, dst, res.q, {})
    a, b = np.load(c.src), np.load(dst)
    assert sorted(a.files) == sorted(b.files)
    assert np.array_equal(a["q"][:, :22], b["q"][:, :22])
    assert not np.array_equal(a["q"][:, ARM], b["q"][:, ARM])
    assert b["q"].dtype == a["q"].dtype
    for k in ("fps", "feet_level", "hand"):
        assert a[k].tobytes() == b[k].tobytes()


@needs_scenes
def test_write_fixed_refuses_a_leg_change(robot: DanceRobot, tmp_path: Path) -> None:
    c = standard(robot, tmp_path)
    res = solve(robot, c)
    bad = res.q.copy()
    bad[5, 10] += 0.01
    with pytest.raises(ValueError):
        write_fixed(c.src, tmp_path / "dst.npz", bad, {})
    with pytest.raises(ValueError):
        write_fixed(c.src, tmp_path / "dst.npz", res.q[:-1], {})


def test_write_fixed_compares_the_other_columns_bytewise(tmp_path: Path) -> None:
    q = np.zeros((20, 36), np.float32)
    src = write_motion(tmp_path / "src.npz", q, 30.0)
    signed = q.astype(np.float64)
    signed[3, 5] = -0.0  # equal to +0.0, but not the same bytes
    with pytest.raises(ValueError):
        write_fixed(src, tmp_path / "dst.npz", signed, {})
    ok = q.astype(np.float64)
    ok[:, 30] = 0.25
    write_fixed(src, tmp_path / "dst.npz", ok, {})
    out = np.load(tmp_path / "dst.npz")["q"]
    assert out[:, :22].tobytes() == q[:, :22].tobytes() and out.dtype == q.dtype


@needs_scenes
@pytest.mark.parametrize("fps", [30.0, 50.0])
def test_change_blends_to_zero_outside_the_stretch(
    robot: DanceRobot, tmp_path: Path, fps: float
) -> None:
    c = standard(robot, tmp_path, fps)
    res = solve(robot, c)
    assert res.not_fixed == []
    s64 = src64(c)
    nb = math.ceil(BLEND_S * fps)
    near = np.zeros(len(s64), bool)
    for s in right_hand(c):
        near[max(s.frame0 - nb - 1, 0) : s.frame1 + nb + 2] = True
    assert (res.q[~near, 22:] == s64[~near, 22:]).all()
    change = res.q[:, ARM] - s64[:, ARM]
    assert np.abs(np.gradient(change, 1 / fps, axis=0)).max() <= CHANGE_VEL_CAP + 1e-9


@needs_scenes
def test_change_returns_to_zero_when_the_contact_is_over(robot: DanceRobot, tmp_path: Path) -> None:
    fps = 30.0
    c = make_case(robot, tmp_path, fps, elbow_profile(241, [(30, 70, 1.15)], 9))
    f0, f1 = right_hand(c)[0].frame0, 220  # a stretch that is much longer than the contact
    steps = [round(f * 50 / fps * 4) for f in (f0, f1)]
    long = Stretch(
        "right_hand-hip",
        steps[0],
        steps[1],
        "play",
        f0,
        f1,
        ("right_wrist_yaw_link", "right_hip_roll_link"),
        -0.05,
        False,
        False,
    )
    res = fix_motion(c.src, c.run, [long], robot, margin=MARGIN)
    assert res.not_fixed == []
    mag = np.abs(res.q[:, ARM] - src64(c)[:, ARM]).max(axis=1)
    assert mag.max() > 0.05
    assert mag[150 : f1 + 1].max() < 0.2 * mag.max()


@needs_scenes
def test_two_close_stretches_are_solved_as_one(robot: DanceRobot, tmp_path: Path) -> None:
    fps = 30.0
    c = make_case(robot, tmp_path, fps, elbow_profile(180, [(60, 90, 1.15), (103, 133, 1.15)], 6))
    two = right_hand(c)
    assert len(two) == 2 and (two[1].step0 - two[0].step1) / 200 >= 0.2
    res = solve(robot, c)
    assert res.not_fixed == [] and len(res.intervals) == 1
    dst = tmp_path / "fixed.npz"
    write_fixed(c.src, dst, res.q, {})
    assert player_clearance(robot, c.src, dst, c.run) >= MARGIN - 1e-4
    change = res.q[:, ARM] - src64(c)[:, ARM]
    assert np.abs(np.gradient(change, 1 / fps, axis=0)).max() <= CHANGE_VEL_CAP + 1e-9
    jr = robot.m.jnt_range[robot.m.dof_jntid[robot.vadr[15:29]]]
    assert (res.q[:, ARM] >= jr[:, 0]).all() and (res.q[:, ARM] <= jr[:, 1]).all()


def test_file_without_feet_level_or_with_meta(tmp_path: Path) -> None:
    q = np.zeros((20, 36), np.float32)
    new = q.copy().astype(np.float64)
    new[:, 30] += 0.1
    bare = write_motion(tmp_path / "bare.npz", q, 30.0, feet=False)
    with_meta = write_motion(tmp_path / "meta.npz", q, 30.0, meta=json.dumps({"name": "x"}))
    note = {"margin": 0.05, "profile": "dex3"}
    for src in (bare, with_meta):
        dst = tmp_path / f"out_{src.name}"
        write_fixed(src, dst, new, note)
        a, b = np.load(src), np.load(dst)
        assert sorted(a.files) == sorted(b.files)
        assert np.allclose(b["q"][:, 30], 0.1)
    meta = json.loads(str(np.load(tmp_path / "out_meta.npz")["meta"]))
    assert meta["name"] == "x" and meta["fix"]["margin"] == 0.05 and "source_sha256" in meta["fix"]


@needs_scenes
def test_start_pose_stretch_is_fixed_at_frame_zero(robot: DanceRobot, tmp_path: Path) -> None:
    n = 181
    c = make_case(robot, tmp_path, 30.0, elbow_profile(n, [(0, 40, 1.3)]), hold=150, hold_elbow=1.3)
    assert any(s.phase == "hold" for s in c.found)
    res = solve(robot, c)
    assert res.not_fixed == []
    assert res.touches_start_or_end and not np.array_equal(res.q[0, ARM], src64(c)[0, ARM])


@needs_scenes
def test_contact_only_in_hold_is_fixed_with_the_hold_pose(
    robot: DanceRobot, tmp_path: Path
) -> None:
    # the simulated hold pose sags toward the body; every play pose, the first one included, is clear
    c = make_case(robot, tmp_path, 30.0, np.zeros(181), hold=150, hold_elbow=1.3)
    hold = [s for s in c.found if s.phase == "hold" and s.kind in HAND_KINDS]
    assert hold and not [s for s in c.found if s.phase == "play" and s.kind in HAND_KINDS]
    res = solve(robot, c)
    assert res.not_fixed == [] and res.touches_start_or_end
    qpos = c.run["qpos200"][hold[0].step0 : hold[0].step1 + 1].copy()
    qpos[:, robot.qadr[15:29]] += res.q[0, ARM] - src64(c)[0, ARM]
    assert gaps(robot, qpos).dist[:, HAND_COLS].min() >= MARGIN - 1e-4


@needs_scenes
def test_return_phase_stretch_is_reported_not_fixed(robot: DanceRobot, tmp_path: Path) -> None:
    c = make_case(robot, tmp_path, 30.0, np.zeros(181), ret=100, ret_elbow=1.3)
    res = solve(robot, c)
    assert [why for _, why in res.not_fixed] == ["return phase"]
    assert res.changed_frames == 0


@needs_scenes
def test_fix_does_not_push_into_another_contact(robot: DanceRobot, tmp_path: Path) -> None:
    c = make_case(robot, tmp_path, 30.0, np.zeros(61), arms=BETWEEN)
    kinds = {s.kind for s in c.found}
    assert "left_hand-right_hand" in kinds and kinds & set(RIGHT_KINDS)
    res = solve(robot, c)
    if res.not_fixed:  # a failed interval is rolled back, whole
        assert np.array_equal(res.q, src64(c))
        assert {id(s) for s, _ in res.not_fixed} <= {id(s) for s in c.found}
    else:
        assert gaps_of(robot, res.q).min() >= MARGIN - 1e-4


@needs_scenes
def test_failed_fix_is_rolled_back(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    c = make_case(robot, tmp_path, 30.0, elbow_profile(61, [(20, 40, 1.5)], 1))
    monkeypatch.setattr(sonic_dance_fix, "MAX_CHANGE", 0.05)
    res = solve(robot, c)
    assert {id(s) for s, _ in res.not_fixed} == {id(s) for s in right_hand(c)}
    assert {why for _, why in res.not_fixed} == {"change above 0.6 rad"}
    assert np.array_equal(res.q, src64(c)) and res.changed_frames == 0


@needs_scenes
def test_crossed_arms_at_90_mm_are_fixed(robot: DanceRobot, tmp_path: Path) -> None:
    # a constant pose reaches 91.2 mm of clearance with 0.55 rad: feasible under the real limit
    c = make_case(robot, tmp_path, 30.0, np.zeros(31), arms=CROSSED, margin=0.09)
    res = solve(robot, c, 0.09)
    assert res.not_fixed == [] and 0.3 < res.max_change_rad <= 0.6
    assert gaps_of(robot, res.q).min() >= 0.09 - 1e-4


@needs_scenes
def test_margin_beyond_the_size_limit_is_reported_not_fixed(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # By construction: every arm joint may move 1 mrad. A hand point of an arm 0.7 m long moves
    # at most 0.7 m * 1 mrad per joint, 14 joints, and the other hand moves too: 2 * 14 * 0.7 *
    # 0.001 = 20 mm. The crossed arms start at 2 mm; a 50 mm margin is out of reach.
    limit, margin = 0.001, 0.05
    c = make_case(robot, tmp_path, 30.0, np.zeros(11), arms=CROSSED, margin=margin)
    assert c.found and gaps_of(robot, c.q).min() + 2 * 14 * 0.7 * limit < margin
    monkeypatch.setattr(sonic_dance_fix, "MAX_CHANGE", limit)
    res = solve(robot, c, margin)
    assert res.not_fixed and {why for _, why in res.not_fixed} <= {
        "change above 0.6 rad",
        "joint range",
        "margin",
    }
    assert np.array_equal(res.q, src64(c))


@needs_scenes
def test_contact_between_two_frames_is_fixed(robot: DanceRobot, tmp_path: Path) -> None:
    fps = 30.0
    c = make_case(robot, tmp_path, fps, np.zeros(121))
    run = c.run
    sf = _step_cursor(run["cursor"], len(run["qpos200"])) * fps / 50
    between = np.flatnonzero((sf >= 60.35) & (sf <= 60.65))  # not the step nearest to 60 or 61
    run["qpos200"][between, robot.qadr[ELBOW]] = 1.4
    found = stretches(gaps(robot, run["qpos200"]), run, robot, margin=MARGIN)
    assert [s for s in found if s.kind in RIGHT_KINDS]
    res = fix_motion(c.src, run, found, robot, margin=MARGIN)
    assert res.changed_frames > 0 and res.not_fixed == []
    dst = tmp_path / "fixed.npz"
    write_fixed(c.src, dst, res.q, {})
    assert player_clearance(robot, c.src, dst, run) >= MARGIN - 1e-4


def test_interp_matches_the_players_two_stage_interpolation(tmp_path: Path) -> None:
    rng = np.random.default_rng(0)
    q = np.zeros((40, 36), np.float32)
    q[:, 3] = 1.0
    q[:, 22:] = rng.normal(size=(40, 14))
    src = write_motion(tmp_path / "src.npz", q, 30.0)
    cursors = np.append(rng.uniform(0, 64, 30), [3.0 + 2 / 3, 0.0, 64.0, 70.0])
    idx, wt = sonic_dance_fix._Interp(40, 30.0).support(cursors)
    assert idx.shape == (34, 4) and wt.shape == (34, 4)  # four frames and weights per cursor
    got = (wt[:, :, None] * q[:, 22:].astype(np.float64)[idx]).sum(axis=1)
    assert got == pytest.approx(player_arms(src, cursors), abs=1e-6)
    direct = np.array([np.interp(c * 30.0 / 50, np.arange(40), q[:, 22]) for c in cursors[:30]])
    assert np.abs(direct - got[:30, 0]).max() > 1e-3  # the single-stage formula is a different one


@needs_scenes
def test_fix_clears_under_the_players_interpolation(robot: DanceRobot, tmp_path: Path) -> None:
    # the speed ramp of the player puts a tick at cursor 3.6667 (between source frames 2 and 3 at
    # 30 fps); the contact lies in that tick only
    n = 121
    src = write_motion(tmp_path / "src.npz", motion(robot, np.zeros(n)), 30.0)
    run = make_run(robot, src, 30.0, accel=True)
    steps = np.arange(40, 44)
    assert np.allclose(
        _step_cursor(run["cursor"], len(run["qpos200"]))[steps][0], 3.6667, atol=1e-3
    )
    run["qpos200"][steps, robot.qadr[ELBOW]] = 1.35
    margin = 0.03
    found = stretches(gaps(robot, run["qpos200"]), run, robot, margin=margin)
    assert [s for s in found if s.kind in RIGHT_KINDS]
    res = fix_motion(src, run, found, robot, margin=margin)
    assert res.not_fixed == []
    dst = tmp_path / "fixed.npz"
    write_fixed(src, dst, res.q, {})
    assert player_clearance(robot, src, dst, run) >= margin - 1e-4


@needs_scenes
@pytest.mark.parametrize("fps", [30.0, 50.0])
def test_neighbour_frame_step_is_limited(robot: DanceRobot, tmp_path: Path, fps: float) -> None:
    c = standard(robot, tmp_path, fps)
    res = solve(robot, c)
    change = res.q[:, ARM] - src64(c)[:, ARM]
    assert np.abs(change).max() > 0
    assert np.abs(np.diff(change, axis=0)).max() * fps <= CHANGE_VEL_CAP + 1e-9


@needs_scenes
def test_a_longer_blend_that_reaches_the_next_stretch_joins_them(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # two contacts about 22 frames apart: 0.3 s blends (9 frames each) do not meet. A controlled
    # solve gives an edge change of 0.55 rad, whose blend is 0.41 s (13 frames each): they meet,
    # and the joined interval must be solved again
    c = make_case(robot, tmp_path, 30.0, elbow_profile(180, [(30, 50, 1.15), (74, 94, 1.15)], 6))
    two = right_hand(c)
    assert len(two) == 2 and 18 < two[1].frame0 - two[0].frame1 < 26
    calls: list[tuple[int, int]] = []

    def controlled(self: Any, g: Any) -> None:
        calls.append((g.first, g.last))
        g.dq = np.zeros((g.last - g.first + 1, 14))
        g.dq[0, 0] = g.dq[-1, 0] = 0.55
        g.unresolved = g.at_range = False
        g.blend = self._ramp(g, g.dq)
        g.chq = self.quantized(self.change_of(g))

    monkeypatch.setattr(sonic_dance_fix._Fixer, "solve", controlled)
    res = solve(robot, c)
    assert len(calls) == 3 and calls[2] == (calls[0][0], calls[1][1])
    assert len(res.intervals) == 1 and res.intervals[0] == calls[2]


@needs_scenes
def test_changes_above_review_level_are_listed(robot: DanceRobot, tmp_path: Path) -> None:
    big = standard(robot, tmp_path, v=1.6, margin=0.09)
    res = solve(robot, big, margin=0.09)
    assert res.not_fixed == []
    change = np.abs(res.q[:, ARM] - src64(big)[:, ARM])
    want = {
        (MOTOR_NAMES[15 + j], int(change[:, j].argmax()), float(change[:, j].max()))
        for j in range(14)
        if change[:, j].max() > sonic_dance_fix.REVIEW_CHANGE
    }
    assert want and {(j, f) for j, f, _ in res.review} == {(j, f) for j, f, _ in want}
    assert sorted(v for _, _, v in res.review) == pytest.approx(sorted(v for _, _, v in want))
    small = standard(robot, tmp_path, v=1.1)
    assert solve(robot, small).review == []


@needs_scenes
def test_peak_speeds_are_reported(robot: DanceRobot, tmp_path: Path) -> None:
    res = solve(robot, standard(robot, tmp_path))
    assert set(res.peak_speed_before) == set(res.peak_speed_after)
    assert len(res.peak_speed_after) == 14 and "right_elbow" in res.peak_speed_after
    assert res.peak_speed_before["right_elbow"] > 0


@needs_scenes
def test_measure_agrees_with_gaps(robot: DanceRobot, tmp_path: Path) -> None:
    src = write_motion(tmp_path / "m.npz", motion(robot, np.linspace(0, 1.6, 17), BETWEEN), 30.0)
    qpos = make_run(robot, src, 30.0)["qpos200"][::25]
    dist, bodies, _ = _Measure(robot)(qpos)
    g = gaps(robot, qpos)
    assert np.array_equal(dist, g.dist[:, HAND_COLS])
    assert np.array_equal(bodies, g.bodies[:, HAND_COLS])


# the arms of a settle pose that is clear of a 0.03 m margin, but that a frame-0 hip correction of
# the right arm pushes into the left hand (searched for the Dex3 fist)
SETTLE = [1.42, 0.45, 0.57, 0.28, 0, 0, 0, 0.37, -0.05, 0.98, 1.57, 0, 0, 0]


@needs_scenes
def test_dex3_fix_clears_and_frame_zero_rechecks_a_clear_settle_pose(
    robot_dex3: DanceRobot, tmp_path: Path
) -> None:
    margin = 0.03
    spans = elbow_profile(91, [(0, 40, 1.3)], 9)
    plain = make_case(robot_dex3, tmp_path, 30.0, spans, margin=margin, name="plain")
    res0 = solve(robot_dex3, plain, margin)
    assert res0.not_fixed == [] and res0.touches_start_or_end
    naive = res0.q[0, ARM] - src64(plain)[0, ARM]
    c = make_case(
        robot_dex3, tmp_path, 30.0, spans, margin=margin, settle=100, settle_arms=SETTLE, name="s"
    )
    settle = np.flatnonzero(np.repeat(c.run["phase"], 4) == "settle")
    before = gaps(robot_dex3, c.run["qpos200"][settle]).dist[:, HAND_COLS].min()
    moved = c.run["qpos200"][settle].copy()
    moved[:, robot_dex3.qadr[15:29]] += naive
    assert before >= margin and gaps(robot_dex3, moved).dist[:, HAND_COLS].min() < margin
    assert not [s for s in c.found if s.phase == "settle"]  # clear before the fix
    res = solve(robot_dex3, c, margin)
    if res.not_fixed:
        assert {why for _, why in res.not_fixed} == {"margin"}
        assert np.array_equal(res.q, src64(c))
    else:
        after = c.run["qpos200"][settle].copy()
        after[:, robot_dex3.qadr[15:29]] += res.q[0, ARM] - src64(c)[0, ARM]
        assert gaps(robot_dex3, after).dist[:, HAND_COLS].min() >= margin - 1e-4


@needs_scenes
def test_dex3_idle_samples_are_ignored(robot_dex3: DanceRobot, tmp_path: Path) -> None:
    c = make_case(
        robot_dex3, tmp_path, 30.0, np.zeros(61), margin=0.03, planner=100, planner_elbow=1.3
    )
    idle = [s for s in c.found if s.kind in HAND_KINDS and s.idle]
    assert idle and all(s.phase == "idle" for s in idle)
    res = solve(robot_dex3, c, 0.03)
    assert res.not_fixed == [] and res.changed_frames == 0
    assert np.array_equal(res.q, src64(c))


@needs_scenes
def test_dex3_correction_is_small_for_a_shallow_contact(
    robot_dex3: DanceRobot, tmp_path: Path
) -> None:
    # the right elbow in steps 120-149 sags into the hip link by up to 1.10 rad; the isolated
    # solution of the worst pose, spread over the span, passes every check at 0.044 rad
    n, margin = 91, 0.03
    src = write_motion(tmp_path / "src.npz", motion(robot_dex3, np.zeros(n)), 30.0)
    run = make_run(robot_dex3, src, 30.0)
    steps = np.arange(120, 150)
    run["qpos200"][steps, robot_dex3.qadr[ELBOW]] = np.maximum(1.01, 1.10 - 0.02 * abs(steps - 133))
    found = stretches(gaps(robot_dex3, run["qpos200"]), run, robot_dex3, margin=margin)
    assert [s for s in found if s.kind in RIGHT_KINDS]
    res = fix_motion(src, run, found, robot_dex3, margin=margin)
    assert res.not_fixed == []
    assert res.max_change_rad <= 0.09
    dst = tmp_path / "fixed.npz"
    write_fixed(src, dst, res.q, {})
    assert player_clearance(robot_dex3, src, dst, run) >= margin - 1e-4


@needs_scenes
def test_bounds_and_result_stay_inside_the_range_after_rounding(
    robot: DanceRobot, tmp_path: Path
) -> None:
    c = standard(robot, tmp_path)
    fx = sonic_dance_fix._Fixer(c.src, c.run, robot, MARGIN)
    lo, hi = fx.jr[:, 0], fx.jr[:, 1]
    assert (lo.astype(np.float32).astype(np.float64) < lo).any()  # plain rounding leaves the range
    assert (fx.jr_q[:, 0] >= lo).all() and (fx.jr_q[:, 1] <= hi).all()
    assert (fx.jr_q.astype(np.float32).astype(np.float64) == fx.jr_q).all()
    res = solve(robot, c)
    assert np.array_equal(res.q.astype(np.float32).astype(np.float64), res.q)
    assert (res.q[:, ARM] >= lo).all() and (res.q[:, ARM] <= hi).all()


@needs_scenes
def test_unrelated_source_range_violation_does_not_reject(
    robot: DanceRobot, tmp_path: Path
) -> None:
    n = 181
    q = motion(robot, elbow_profile(n, [(60, 120, 1.15)], 9))
    q[175, 29] = 3.2  # right shoulder pitch, range -3.09 .. 2.67, far from the contact
    src = write_motion(tmp_path / "src.npz", q, 30.0)
    c = case_of(robot, src, 30.0, MARGIN)
    res = solve(robot, c)
    assert res.not_fixed == []
    assert [(j, f) for j, f, _ in res.source_range] == [("right_shoulder_pitch", 175)]
    assert res.source_range[0][2] == pytest.approx(3.2, abs=1e-5)
    assert np.array_equal(res.q[175], src64(c)[175])


@needs_scenes
@pytest.mark.parametrize("bad", [0.0, -0.01, float("nan"), float("inf"), DIST_MAX, 0.2])
def test_unsupported_margins_are_refused(robot: DanceRobot, tmp_path: Path, bad: float) -> None:
    c = make_case(robot, tmp_path, 30.0, np.zeros(31))
    with pytest.raises(ValueError):
        fix_motion(c.src, c.run, [], robot, margin=bad)
    fix_motion(c.src, c.run, [], robot, margin=DIST_MAX - 1e-3)  # just below the limit is fine


TENT = 1 - np.abs(np.arange(61) - 30) / 30  # a 61-frame change: 0 at both ends, 1 at frame 30


def round_two(
    robot: DanceRobot, tmp_path: Path, m1: float, m2: float, motion_arms: Any, **kw: Any
) -> tuple[Case, Case, FixResult]:
    """Round 1 at m1 on a made-up motion, written to a file; the case of that file judged at m2."""
    n = 61 if motion_arms is not None else 181
    first = make_case(
        robot,
        tmp_path,
        30.0,
        np.zeros(n) if motion_arms is not None else elbow_profile(n, [(60, 120, 1.15)], 9),
        margin=m1,
        arms=motion_arms,
        name="r0",
    )
    res1 = solve(robot, first, m1)
    assert res1.not_fixed == []
    r1 = tmp_path / "r1.npz"
    write_fixed(first.src, r1, res1.q, {})
    second = case_of(robot, r1, 30.0, m2)
    return first, second, res1


@needs_scenes
def test_origin_measures_the_total_change_and_keeps_it_inside_the_limit(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    first, second, _ = round_two(robot, tmp_path, 0.07, 0.075, CROSSED)
    step = solve(robot, second, 0.075)
    total = solve(robot, second, 0.075, origin=first.src)
    assert step.not_fixed == [] and total.not_fixed == []
    own = np.abs(step.q[:, ARM] - src64(second)[:, ARM]).max()
    assert total.max_change_rad > own and total.max_change_rad > 0.45
    assert total.max_change_rad == pytest.approx(
        np.abs(total.q[:, ARM] - src64(first)[:, ARM]).max()
    )
    # a lower size limit, just above round 1's change (0.511 rad against the origin): without the
    # origin a small step ends at 0.515 rad; with it the solve finds another way inside the limit
    monkeypatch.setattr(sonic_dance_fix, "MAX_CHANGE", 0.512)
    third = case_of(robot, second.src, 30.0, 0.09)
    size = {}
    for origin in (None, first.src):
        res = solve(robot, third, 0.09, origin=origin)
        assert res.not_fixed == []
        assert np.abs(res.q[:, ARM] - src64(third)[:, ARM]).max() < 0.1  # this round alone
        size[origin] = np.abs(res.q[:, ARM] - src64(first)[:, ARM]).max()
    assert size[first.src] <= 0.512 < size[None]


@needs_scenes
def test_origin_keeps_the_total_speed_inside_the_limit(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # a speed limit just above the ramp of round 1 (1.69 rad/s): this round's change alone is inside
    # it either way, the total only when the origin is given (2.43 rad/s without, 1.53 with)
    first, second, _ = round_two(robot, tmp_path, 0.02, 0.04, None)
    monkeypatch.setattr(sonic_dance_fix, "CHANGE_VEL_CAP", 1.7)
    speed = {}
    for origin in (None, first.src):
        res = solve(robot, second, 0.04, origin=origin)
        assert res.not_fixed == []
        total = res.q[:, ARM] - src64(first)[:, ARM]
        speed[origin] = np.abs(np.diff(total, axis=0)).max() * 30.0
    assert speed[first.src] <= 1.7 < speed[None]


@needs_scenes
def test_origin_must_match_the_source(robot: DanceRobot, tmp_path: Path) -> None:
    c = make_case(robot, tmp_path, 30.0, np.zeros(31))
    q = np.load(c.src)["q"]
    bad_shape = write_motion(tmp_path / "shape.npz", q[:-1], 30.0)
    bad_fps = write_motion(tmp_path / "fps.npz", q, 50.0)
    close_fps = write_motion(tmp_path / "close.npz", q, 30.00000001)  # load_motion: more rows
    leg = q.copy()
    leg[4, 10] = 0.5
    bad_leg = write_motion(tmp_path / "leg.npz", leg, 30.0)
    signed = q.copy()
    signed[2, 8] = -0.0
    bad_zero = write_motion(tmp_path / "zero.npz", signed, 30.0)
    bad_type = write_motion(tmp_path / "type.npz", q.astype(np.float64), 30.0)
    for origin in (bad_shape, bad_fps, close_fps, bad_leg, bad_zero, bad_type):
        with pytest.raises(ValueError):
            fix_motion(c.src, c.run, [], robot, margin=MARGIN, origin=origin)
    arm_only = q.copy()
    arm_only[:, 30] = 0.3  # an arm column may differ: that is the point of origin
    ok = write_motion(tmp_path / "ok.npz", arm_only, 30.0)
    fix_motion(c.src, c.run, [], robot, margin=MARGIN, origin=ok)


@needs_scenes
def test_origin_none_is_the_call_without_it(robot: DanceRobot, tmp_path: Path) -> None:
    c = make_case(robot, tmp_path, 30.0, elbow_profile(61, [(20, 40, 1.15)], 9))
    a = solve(robot, c)
    b = solve(robot, c, origin=None)
    assert np.array_equal(a.q, b.q) and a.not_fixed == b.not_fixed
    assert a.max_change_rad == b.max_change_rad and a.review == b.review
    assert a.changed_frames == b.changed_frames and a.intervals == b.intervals


# right arm poses found by a random search (Dex3): the fist is clear and the open hand is not, and
# the reverse
FIST_ONLY = [0.67, 0.59, 0.32, 0.25, 0, 0, 0, 0.77, -0.54, 0.39, 0.42, 0, 0, 0]  # fist 17 mm
OPEN_ONLY = [-1.0, -0.02, 0.24, 1.96, 0, 0, 0, -0.88, -0.15, 0.8, 1.11, 0, 0, 0]  # open 16 mm


def hold_case(robot: DanceRobot, tmp_path: Path, margin: float, elbow: float = 0.65) -> Case:
    """31 standing frames at 30 fps, 26 hold ticks with the right elbow bent to `elbow`."""
    return make_case(
        robot, tmp_path, 30.0, np.zeros(31), margin=margin, hold=26, hold_elbow=elbow, name="hold"
    )


def hold_clearance(robot: DanceRobot, c: Case, q: Any) -> float:
    """The smallest hand distance over the hold steps with the frame-0 change of `q` added."""
    hold = np.flatnonzero(np.repeat(c.run["phase"], 4) == "hold")
    qpos = c.run["qpos200"][hold].copy()
    qpos[:, robot.qadr[15:29]] += np.asarray(q)[0, ARM] - src64(c)[0, ARM]
    return float(gaps(robot, qpos).dist[:, HAND_COLS].min())


@needs_scenes
def test_hold_stretch_is_never_reported_fixed_without_a_clear_hold(
    robot_dex3: DanceRobot, tmp_path: Path
) -> None:
    # the hold steps are 93.6 mm apart; a margin of 99 mm asks for more than the solve may reach
    c = hold_case(robot_dex3, tmp_path, 0.099)
    assert [s for s in c.found if s.phase == "hold" and s.kind in HAND_KINDS]
    res = solve(robot_dex3, c, 0.099)
    if res.not_fixed:
        assert np.array_equal(res.q, src64(c))
        assert all(s.phase == "hold" for s, _ in res.not_fixed)
    else:
        assert res.changed_frames > 0
        assert hold_clearance(robot_dex3, c, res.q) >= 0.099 - 1e-4


@needs_scenes
def test_failed_solve_that_changes_nothing_fails_the_hold_stretch(
    robot_dex3: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    c = hold_case(robot_dex3, tmp_path, 0.099)

    def nothing(self: Any, g: Any) -> None:
        g.dq = np.zeros((g.last - g.first + 1, 14))
        g.unresolved, g.at_range, g.at_max, g.blend = True, False, False, self.nb
        g.chq = self.quantized(self.change_of(g))

    monkeypatch.setattr(sonic_dance_fix._Fixer, "solve", nothing)
    res = solve(robot_dex3, c, 0.099)
    assert res.changed_frames == 0
    assert {why for _, why in res.not_fixed} == {"margin"}
    assert {s.phase for s, _ in res.not_fixed} == {"hold"}


@needs_scenes
@pytest.mark.parametrize("fps", [30.0, 50.0, 60.0, 120.0])
def test_validated_steps_are_the_steps_the_player_changes(
    robot: DanceRobot, tmp_path: Path, fps: float
) -> None:
    # a change of one source frame: every step whose player pose moves must be a validated step
    n = round(2 * fps) + 1
    src = write_motion(tmp_path / "src.npz", motion(robot, np.zeros(n)), fps)
    run = make_run(robot, src, fps, accel=True)
    frame = n // 2
    moved = motion(robot, np.zeros(n))
    moved[frame, 22:] += 0.1
    other = write_motion(tmp_path / "moved.npz", moved, fps)
    cursor = _step_cursor(run["cursor"], len(run["qpos200"]))
    play = np.flatnonzero(np.repeat(run["phase"], 4) == "play")
    delta = np.abs(player_arms(other, cursor[play]) - player_arms(src, cursor[play])).max(axis=1)
    fx = sonic_dance_fix._Fixer(src, run, robot, MARGIN)
    ch = np.zeros((n, 14))
    ch[frame] = 0.1
    assert set(play[delta > 1e-12]) and set(play[delta > 1e-12]) <= set(fx.touched(ch))


@needs_scenes
def test_step_that_only_the_resampling_reaches_is_validated(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # 60 fps: the step before frame 31 still takes a share of frames 31 and 32 through the player's
    # 50 Hz rows. Only that step sags toward the hip; a change of frames 31-40 pushes it in.
    monkeypatch.setattr(sonic_dance_fix, "MAX_CHANGE", 5.0)
    monkeypatch.setattr(sonic_dance_fix, "CHANGE_VEL_CAP", 1e9)
    c = make_case(robot, tmp_path, 60.0, np.zeros(121), margin=MARGIN, name="z")
    fx = sonic_dance_fix._Fixer(c.src, c.run, robot, MARGIN)
    ch = np.zeros((121, 14))
    ch[31:41, 25 - 15] = 0.8  # right elbow
    idx, wt = fx.support()
    changed = np.asarray(ch.any(axis=1))
    share = (wt * changed[idx]).sum(axis=1)
    early = np.flatnonzero((fx.frame_of <= 30) & (fx.label == "play") & (share > 0.15))
    assert len(early)
    step = int(early[np.argmax(share[early])])
    c.run["qpos200"][step, robot.qadr[ELBOW]] = 0.9
    fx = sonic_dance_fix._Fixer(c.src, c.run, robot, MARGIN)
    g = sonic_dance_fix._Group(32, 40, 1, [], [], [])
    assert fx.failure(g, ch) == "margin"


@needs_scenes
@needs_recordings
def test_real_round_one_subset_clears_with_origin(robot_dex3: DanceRobot) -> None:
    src = RECORDINGS / "bad_hit_dex3_closed_m30_o10_r0.npz"
    run = load_run(RECORDINGS / "bad_hit_dex3_closed_m30_o10_r0_run.npz")
    origin = ORIGIN_MOTION
    found = [
        s
        for s in stretches(gaps(robot_dex3, run["qpos200"]), run, robot_dex3, margin=0.04)
        if s.kind in HAND_KINDS and not s.idle and 36 <= s.frame0 and s.frame1 <= 84
    ]
    assert len(found) == 5  # the hip stretches the round-1 solver gave up on
    res = fix_motion(src, run, found, robot_dex3, margin=0.04, origin=origin)
    assert res.not_fixed == []


@needs_scenes
def test_solve_frame_keeps_the_clear_iterate_when_the_updates_cycle(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    c = make_case(robot, tmp_path, 30.0, np.zeros(31), name="cyc")
    fx = sonic_dance_fix._Fixer(c.src, c.run, robot, MARGIN)
    poses = c.run["qpos200"][:1].copy()
    poses[0, robot.qadr[ELBOW]] = 1.15  # in the hip
    calls = {"n": 0}
    real = sonic_dance_fix._min_norm

    def cycling(a: Any, rhs: Any) -> Any:
        calls["n"] += 1
        return real(a, rhs) if calls["n"] % 2 else np.zeros(14)  # every other update goes back

    monkeypatch.setattr(sonic_dance_fix, "_min_norm", cycling)
    dq, ok, _, _ = fx._solve_frame(
        poses, fx.q[0, ARM], fx.prior[0], np.zeros(14), np.zeros((1, 14)), np.ones(1)
    )
    assert calls["n"] > 3
    q = poses.copy()
    q[:, robot.qadr[15:29]] += dq
    assert ok and gaps(robot, q).dist[:, HAND_COLS].min() >= MARGIN


@needs_scenes
def test_nothing_to_fix_builds_no_interpolation_data(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    def refuse(*a: Any, **k: Any) -> None:
        raise AssertionError("interpolation data built without a stretch to fix")

    monkeypatch.setattr(sonic_dance_fix._Interp, "__init__", refuse)
    c = make_case(robot, tmp_path, 30.0, np.zeros(31))
    res = fix_motion(c.src, c.run, [], robot, margin=MARGIN)
    assert res.changed_frames == 0 and res.not_fixed == []


@needs_scenes
def test_interpolation_data_is_four_frames_per_step(robot: DanceRobot, tmp_path: Path) -> None:
    c = make_case(robot, tmp_path, 30.0, np.zeros(121))
    fx = sonic_dance_fix._Fixer(c.src, c.run, robot, MARGIN)
    idx, wt = fx.support()
    n = len(c.run["qpos200"])
    assert idx.shape == (n, 4) and wt.shape == (n, 4)
    play = np.repeat(c.run["phase"], 4) == "play"
    assert wt[play].sum(axis=1) == pytest.approx(1.0)


@needs_scenes
def test_end_to_end_clearance_needs_the_players_interpolation(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # A contact in the acceleration ramp of the player (cursor 3.6667, between source frames 2 and
    # 3 at 30 fps). The change is controlled: a sharp-edged bump of the right elbow over the group's frames, tuned
    # with the player's own interpolation to leave 0.5 mm less (and more) than the margin. A fix
    # that measured with another interpolation (the reviewer's case: 0.031145 where the player has
    # 0.029669) would accept the first and could reject the second.
    monkeypatch.setattr(sonic_dance_fix, "MAX_CHANGE", 5.0)
    monkeypatch.setattr(sonic_dance_fix, "CHANGE_VEL_CAP", 1e9)
    n, margin = 121, 0.02
    src = write_motion(tmp_path / "src.npz", motion(robot, np.full(n, 0.9)), 30.0)
    run = make_run(robot, src, 30.0, accel=True)
    run["qpos200"][np.arange(40, 44), robot.qadr[ELBOW]] = 1.35
    found = stretches(gaps(robot, run["qpos200"]), run, robot, margin=margin)
    fx = sonic_dance_fix._Fixer(src, run, robot, margin)
    s0 = next(s for s in found if s.kind in HAND_KINDS)
    first, last = int(fx.frame_of[s0.step0]), int(fx.frame_of[s0.step1])
    dst = tmp_path / "fixed.npz"

    def controlled(self: Any, g: Any, amp: float) -> None:
        g.dq = np.zeros((g.last - g.first + 1, 14))
        g.dq[:, ELBOW - 15] = amp
        g.unresolved, g.at_range, g.at_max, g.blend = False, False, False, 1
        g.chq = self.quantized(self.change_of(g))

    def clearance(amp: float) -> float:
        g = sonic_dance_fix._Group(first, last, 1, [s0], [], [])
        controlled(fx, g, amp)
        write_fixed(src, dst, src64_of(src) + np.pad(fx.change_of(g), ((0, 0), (22, 0))), {})
        return player_clearance(robot, src, dst, run)

    def amplitude_for(target: float) -> float:
        lo, hi = -1.5, 0.0  # more negative: elbow straighter, farther from the hip
        for _ in range(30):
            mid = (lo + hi) / 2
            lo, hi = (lo, mid) if clearance(mid) < target else (mid, hi)
        return (lo + hi) / 2

    def verdict(amp: float) -> list[tuple[Stretch, str]]:
        monkeypatch.setattr(
            sonic_dance_fix._Fixer, "solve", lambda self, g: controlled(self, g, amp)
        )
        return fix_motion(src, run, found, robot, margin=margin).not_fixed

    assert verdict(amplitude_for(margin + 5e-4)) == []
    assert verdict(amplitude_for(margin - 5e-4)) != []


@needs_scenes
def test_float32_verdict_decides_the_range(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    c = standard(robot, tmp_path)
    fx = sonic_dance_fix._Fixer(c.src, c.run, robot, MARGIN)
    j = int(np.flatnonzero(fx.jr[:, 0].astype(np.float32).astype(np.float64) < fx.jr[:, 0])[0])
    lo = float(fx.jr[j, 0])

    def at_the_bound(self: Any, g: Any) -> None:
        g.dq = np.zeros((g.last - g.first + 1, 14))
        g.dq[:, j] = lo - self.q[g.first : g.last + 1, 22 + j]  # float64: exactly at the range
        g.unresolved, g.at_range, g.at_max, g.blend = False, False, False, self.nb
        g.chq = self.quantized(self.change_of(g))

    monkeypatch.setattr(sonic_dance_fix._Fixer, "solve", at_the_bound)
    res = solve(robot, c)
    assert res.not_fixed and {why for _, why in res.not_fixed} == {"joint range"}
    assert np.array_equal(res.q, src64(c))


@needs_scenes
def test_dex3_fist_decides_what_is_a_contact(robot_dex3: DanceRobot, tmp_path: Path) -> None:
    margin = 0.03
    fist = make_case(robot_dex3, tmp_path, 30.0, np.zeros(31), arms=FIST_ONLY, margin=margin)
    assert [s for s in fist.found if s.kind in HAND_KINDS]  # a contact only the fist has
    res = solve(robot_dex3, fist, margin)
    assert res.not_fixed == [] and res.changed_frames > 0
    qpos = base_qpos(robot_dex3, len(res.q))
    qpos[:, 7:] = 0
    qpos[:, robot_dex3.qadr] = res.q[:, 7:]
    qpos[:, :7] = res.q[:, :7]
    assert gaps(robot_dex3, qpos).dist[:, HAND_COLS].min() >= margin - 1e-4  # still the fist
    open_only = make_case(
        robot_dex3, tmp_path, 30.0, np.zeros(31), arms=OPEN_ONLY, margin=margin, name="o"
    )
    assert not [s for s in open_only.found if s.kind in HAND_KINDS]  # the open hand would touch
    assert solve(robot_dex3, open_only, margin).changed_frames == 0


def ramp_group(fx: Any, joint: int, height: float) -> tuple[Any, NDArray[np.float64]]:
    g = sonic_dance_fix._Group(20, 40, 9, [], [], [])
    g.dq = np.zeros((21, 14))
    g.dq[:, joint] = height
    g.blend = 9
    return g, fx.change_of(g)


@needs_scenes
def test_origin_sums_two_ramps_each_under_the_speed_cap(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(sonic_dance_fix, "CHANGE_VEL_CAP", 1.5)  # one 0.2 rad ramp: 1.0 rad/s
    src0 = write_motion(tmp_path / "src0.npz", motion(robot, np.zeros(61)), 30.0)
    run = make_run(robot, src0, 30.0)
    fx0 = sonic_dance_fix._Fixer(src0, run, robot, MARGIN)
    g, ch = ramp_group(fx0, 4, 0.2)
    assert fx0.failure(g, ch) is None
    r1 = tmp_path / "r1.npz"
    write_fixed(src0, r1, src64_of(src0) + np.pad(ch, ((0, 0), (22, 0))), {})
    with_origin = sonic_dance_fix._Fixer(r1, run, robot, MARGIN, src0)
    assert with_origin.failure(g, with_origin.quantized(ch)) == "change speed"
    alone = sonic_dance_fix._Fixer(r1, run, robot, MARGIN)  # no origin: this round alone
    assert alone.failure(g, alone.quantized(ch)) is None


def src64_of(path: Path) -> NDArray[np.float64]:
    return np.asarray(np.load(path)["q"], np.float64)


@needs_scenes
def test_origin_sums_two_jumps_each_under_the_speed_cap(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # one frame jump of 0.02 rad is 0.6 rad/s as a neighbour difference and 0.3 rad/s as a central
    # difference; two of them on top of each other are 1.2 and 0.6, with the cap at 1.0
    monkeypatch.setattr(sonic_dance_fix, "CHANGE_VEL_CAP", 1.0)
    src0 = write_motion(tmp_path / "src0.npz", motion(robot, np.zeros(61)), 30.0)
    run = make_run(robot, src0, 30.0)
    jump = np.zeros((61, 14))
    jump[30:, 4] = 0.02
    r1 = tmp_path / "r1.npz"
    write_fixed(src0, r1, src64_of(src0) + np.pad(jump, ((0, 0), (22, 0))), {})
    g = sonic_dance_fix._Group(20, 40, 9, [], [], [])
    with_origin = sonic_dance_fix._Fixer(r1, run, robot, MARGIN, src0)
    assert with_origin.failure(g, with_origin.quantized(jump)) == "change speed"
    alone = sonic_dance_fix._Fixer(r1, run, robot, MARGIN)
    assert alone.failure(g, alone.quantized(jump)) is None


@needs_scenes
def test_solve_frame_pulls_the_correction_back_toward_the_origin(
    robot: DanceRobot, tmp_path: Path
) -> None:
    c = make_case(robot, tmp_path, 30.0, np.zeros(31))
    fx = sonic_dance_fix._Fixer(c.src, c.run, robot, MARGIN)
    prior = np.full(14, 0.1)
    dq, ok, _, _ = fx._solve_frame(
        c.run["qpos200"][:1], fx.q[0, ARM], prior, np.zeros(14), np.zeros((1, 14)), np.ones(1)
    )
    assert ok and dq == pytest.approx(-prior, abs=2e-3)  # nothing is close: all the way back


@needs_scenes
def test_origin_shrinks_an_earlier_change_that_is_larger_than_needed(
    robot: DanceRobot, tmp_path: Path
) -> None:
    # round 1 cleared 0.04 m around the contact; the round-2 judge asks for 0.02 m only, and the
    # hand sags near frame 85. The change against the origin must fall below round 1's.
    n = 181
    first = make_case(
        robot, tmp_path, 30.0, elbow_profile(n, [(60, 120, 1.15)], 9), margin=0.04, name="r0"
    )
    res1 = solve(robot, first, 0.04)
    assert res1.not_fixed == []
    r1 = tmp_path / "r1.npz"
    write_fixed(first.src, r1, res1.q, {})
    run = make_run(robot, r1, 30.0)
    sag = (run["phase"].repeat(4) == "play") & (np.abs(fx_frames(run, 30.0) - 85) <= 2)
    run["qpos200"][sag, robot.qadr[ELBOW]] += 0.3
    found = stretches(gaps(robot, run["qpos200"]), run, robot, margin=0.02)
    assert [s for s in found if s.kind in RIGHT_KINDS]
    long = Stretch(
        "right_hand-hip",
        int(np.flatnonzero(fx_frames(run, 30.0) >= 62)[0]),
        int(np.flatnonzero(fx_frames(run, 30.0) >= 108)[0]),
        "play",
        62,
        108,
        ("right_wrist_yaw_link", "right_hip_roll_link"),
        0.01,
        False,
        False,
    )
    res = fix_motion(r1, run, [long, *right_hand_of(found)], robot, margin=0.02, origin=first.src)
    assert res.not_fixed == []
    prior = np.abs(res1.q[:, ARM] - src64(first)[:, ARM])[:, ELBOW - 15]
    total = np.abs(res.q[:, ARM] - src64(first)[:, ARM])[:, ELBOW - 15]
    assert total[66] < prior[66] - 0.01


def fx_frames(run: dict[str, NDArray[Any]], fps: float) -> NDArray[np.float64]:
    """The source frame of every physics step (NaN outside play)."""
    return np.asarray(_step_cursor(run["cursor"], len(run["qpos200"])) * fps / 50)


def right_hand_of(found: list[Stretch]) -> list[Stretch]:
    return [s for s in found if s.kind in RIGHT_KINDS]


@needs_scenes
def test_origin_fields_are_measured_against_the_origin(robot: DanceRobot, tmp_path: Path) -> None:
    # nothing to fix: the result is src, and everything reported is about src against the origin
    origin = write_motion(
        tmp_path / "origin.npz", motion(robot, elbow_profile(61, [(20, 40, 1.0)], 3)), 30.0
    )
    q = np.load(origin)["q"].copy()
    q[:, 7 + ELBOW] *= 0.8  # the earlier rounds' change: 0.2 rad at the plateau
    src = write_motion(tmp_path / "src.npz", q, 30.0)
    run = make_run(robot, src, 30.0)
    res = fix_motion(src, run, [], robot, margin=MARGIN, origin=origin)
    o, s = src64_of(origin), src64_of(src)
    against = np.abs(s[:, ARM] - o[:, ARM])
    assert res.changed_frames == int((against.max(axis=1) > 1e-12).sum()) > 0
    assert res.max_change_joint == MOTOR_NAMES[ELBOW]
    assert res.max_change_rad == pytest.approx(0.2, abs=1e-6)
    assert res.review == []
    before = np.abs(np.gradient(o[:, ARM], 1 / 30.0, axis=0)).max(axis=0)
    after = np.abs(np.gradient(s[:, ARM], 1 / 30.0, axis=0)).max(axis=0)
    assert before[ELBOW - 15] != pytest.approx(after[ELBOW - 15])
    for i, name in enumerate(MOTOR_NAMES[15:29]):
        assert res.peak_speed_before[name] == pytest.approx(before[i])
        assert res.peak_speed_after[name] == pytest.approx(after[i])
    assert not res.touches_start_or_end


def elbow_with_gap(robot: DanceRobot, gap: float) -> float:
    """The right elbow angle (rad) at which the standing hand is `gap` m from the hip."""
    lo, hi = 0.5, 1.3  # the gap falls as the elbow bends
    for _ in range(40):
        mid = (lo + hi) / 2
        qpos = base_qpos(robot, 1)
        qpos[0, robot.qadr[ELBOW]] = mid
        lo, hi = (mid, hi) if gaps(robot, qpos).dist[0, HAND_COLS].min() > gap else (lo, mid)
    return (lo + hi) / 2


@needs_scenes
def test_groups_whose_ramps_share_a_player_step_are_solved_together(
    robot: DanceRobot, tmp_path: Path
) -> None:
    # 120 fps: the ramps of two groups, (3, 3) and (76, 76), are 36 frames wide and end one frame
    # apart; the player's 50 Hz rows make steps 65-67 take a share of both
    margin = 0.03
    e0 = elbow_with_gap(robot, 0.0305)  # a standing hand 0.5 mm over the margin
    src = write_motion(tmp_path / "src.npz", motion(robot, np.full(121, e0)), 120.0)
    run = make_run(robot, src, 120.0)
    run["qpos200"][[5, 127], robot.qadr[ELBOW]] = 1.35
    found = stretches(gaps(robot, run["qpos200"]), run, robot, margin=margin)
    assert len([s for s in found if s.kind in RIGHT_KINDS]) == 2
    res = fix_motion(src, run, found, robot, margin=margin)
    dst = tmp_path / "fixed.npz"
    write_fixed(src, dst, res.q, {})
    assert res.not_fixed == [] and len(res.intervals) == 1
    assert player_clearance(robot, src, dst, run) >= margin - 1e-6


def interacting_pair(
    robot: DanceRobot,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    bumps: tuple[float, float] = (0.003, 0.003),
) -> tuple[Path, dict[str, NDArray[Any]], list[Stretch]]:
    """(src, run, found) at margin 0.03 and 120 fps: two one-step contacts whose groups, (3, 3) and
    (76, 76), stay two (the merge looks at source frames only), and a solve that adds `bumps` rad of
    right elbow at frame 38 (first group) or 41 (second). Step 66 takes a share of both frames and
    stands 0.25 mm over the margin: 30.09 and 30.04 mm with one change, 29.88 mm with both."""
    src = write_motion(
        tmp_path / "src.npz", motion(robot, np.full(121, elbow_with_gap(robot, 0.0305))), 120.0
    )
    run = make_run(robot, src, 120.0)
    run["qpos200"][[5, 127], robot.qadr[ELBOW]] = 1.35
    run["qpos200"][66, robot.qadr[ELBOW]] = elbow_with_gap(robot, 0.03025)
    found = stretches(gaps(robot, run["qpos200"]), run, robot, margin=0.03)
    merge = sonic_dance_fix._merge
    monkeypatch.setattr(sonic_dance_fix, "_merge", lambda gs, fx=None: merge(gs, None))
    real = sonic_dance_fix._Fixer.solve

    def with_a_bump(self: Any, g: Any) -> None:
        real(self, g)
        bump = np.zeros((self.n_frames, 14))
        frame, height = (38, bumps[0]) if g.first == 3 else (41, bumps[1])
        bump[frame, ELBOW - 15] = height
        g.chq = self.quantized(g.chq + bump)

    monkeypatch.setattr(sonic_dance_fix._Fixer, "solve", with_a_bump)
    return src, run, found


@needs_scenes
def test_combined_check_rolls_back_groups_that_interact_anyway(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # the safety net: with the merge that only looks at source frames (the round-2 rule) the two
    # groups of the test above stay two. Step 66 takes 0.3 of frame 38 (the last changed frame of
    # the first ramp) and 0.4 of frame 41 (the first of the second) and stands 0.25 mm over the
    # margin. Each solve gets 0.003 rad more right elbow at its frame: either change alone leaves
    # step 66 clear (30.09 and 30.04 mm), their sum does not (29.88 mm). The second must go.
    margin = 0.03
    src, run, found = interacting_pair(robot, tmp_path, monkeypatch)
    first, second = sorted(right_hand_of(found), key=lambda s: s.step0)
    for alone in (first, second):  # each change passes every check when it is the only one
        assert fix_motion(src, run, [alone], robot, margin=margin).not_fixed == []
    res = fix_motion(src, run, found, robot, margin=margin)
    assert res.intervals == [(3, 3), (76, 76)]
    assert res.not_fixed == [(second, "margin")]
    assert np.array_equal(res.q[39:], src64_of(src)[39:])  # the second change is not in the result
    assert not np.array_equal(res.q[:39], src64_of(src)[:39])  # the first is
    dst = tmp_path / "fixed.npz"
    write_fixed(src, dst, res.q, {})
    assert player_clearance(robot, src, dst, run, before=second.step0) >= margin


@needs_scenes
def test_candidate_is_ranked_after_the_float32_conversion(
    robot: DanceRobot, tmp_path: Path
) -> None:
    # the reviewer's case: the float64 gap was 30.000000243 mm and the stored one 29.999999757 mm
    c = make_case(robot, tmp_path, 30.0, np.zeros(61), margin=0.03, name="q32")
    c.run["qpos200"][200, robot.qadr[ELBOW]] = 1.35
    found = stretches(gaps(robot, c.run["qpos200"]), c.run, robot, margin=0.03)
    res = fix_motion(c.src, c.run, found, robot, margin=0.03)
    assert res.not_fixed == []
    dst = tmp_path / "fixed.npz"
    write_fixed(c.src, dst, res.q, {})
    assert player_clearance(robot, c.src, dst, c.run) >= 0.03


def coarse(self: Any, ch: NDArray[np.float64]) -> NDArray[np.float64]:
    """In place of `_Fixer.quantized`: a store with a 0.004 rad grid."""
    base = self.q[:, ARM]
    return np.asarray(np.round((base + ch) / 0.004) * 0.004 - base)


@needs_scenes
def test_selected_candidate_is_the_stored_representation(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # a coarse store (0.004 rad grid) makes the rounding visible: the clearance the solve reports,
    # and the change it hands back, must be those of the rounded change
    monkeypatch.setattr(sonic_dance_fix._Fixer, "quantized", coarse)
    c = standard(robot, tmp_path)
    fx = sonic_dance_fix._Fixer(c.src, c.run, robot, MARGIN)
    s = right_hand(c)[0]
    g = sonic_dance_fix._Group(
        int(fx.frame_of[s.step0]), int(fx.frame_of[s.step1]), fx.nb, [s], [], []
    )
    fx.solve(g)
    assert g.chq is not None and g.dq is not None
    assert np.array_equal(g.chq, coarse(fx, fx.change_of(g)))
    steps = fx.check_steps(g, g.chq)
    qpos = c.run["qpos200"][steps].copy()
    qpos[:, robot.qadr[15:29]] += fx.apply(steps, g.chq)
    assert g.best_gap == pytest.approx(float(gaps(robot, qpos).dist[:, HAND_COLS].min()))
    assert g.unresolved == (g.best_gap < MARGIN)


@needs_scenes
def test_a_candidate_that_fails_as_stored_is_solved_again(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # the reviewer's case: a 0.004 rad store and one contact step that needs 0.005 rad less right
    # elbow. The first proposal, -0.0055 rad, clears the margin as it is, but it is stored as
    # -0.004, which does not; the next proposal, -0.008, clears it as stored. A solve that selects
    # its candidate before the rounding stops at the first one and reports "margin". (The
    # reviewer's -0.0051 clears by 0.02 mm, too near the 0.01 mm tolerance of the distance.)
    monkeypatch.setattr(sonic_dance_fix._Fixer, "quantized", coarse)
    margin, step = 0.03, 120  # step 120 is on frame 30 at 50 fps: it gets frame 30's change only
    c = make_case(robot, tmp_path, 50.0, np.zeros(61), margin=margin, name="grid")
    c.run["qpos200"][step, robot.qadr[ELBOW]] = elbow_with_gap(robot, margin) + 0.005

    def gap(change: float) -> float:
        qpos = c.run["qpos200"][[step]].copy()
        qpos[0, robot.qadr[ELBOW]] += change
        return float(gaps(robot, qpos).dist[:, HAND_COLS].min())

    assert gap(-0.004) < margin - 1e-4 and gap(-0.0055) > margin + 5e-5 and gap(-0.008) > margin
    proposals = iter([-0.0055])

    def scripted(self: Any, *a: Any) -> Any:
        dq = np.zeros(14)
        dq[ELBOW - 15] = next(proposals, -0.008)
        return dq, True, False, False

    monkeypatch.setattr(sonic_dance_fix._Fixer, "_solve_frame", scripted)
    found = stretches(gaps(robot, c.run["qpos200"]), c.run, robot, margin=margin)
    assert [(s.step0, s.step1) for s in right_hand_of(found)] == [(step, step)]
    res = fix_motion(c.src, c.run, found, robot, margin=margin)
    assert res.not_fixed == []
    assert res.q[30, 7 + ELBOW] == pytest.approx(-0.008)


def test_min_norm_box_releases_a_bound_it_hit_too_early() -> None:
    a = np.array([[0.2, 0.2, 0.1], [0.2, -0.2, 0.0]])
    c = np.array([0.108, 0.010])
    lo, hi = np.array([-1.0, -1.0, -1.0]), np.array([0.2, 0.2, 0.599999])
    y = sonic_dance_fix._min_norm_box(a, c, lo, hi)
    assert (a @ y >= c - 1e-6).all() and (y >= lo).all() and (y <= hi + 1e-9).all()
    assert np.linalg.norm(y) <= np.linalg.norm([0.2, 0.14, 0.41]) + 1e-6


@needs_scenes
def test_violation_goes_to_the_frame_that_carries_its_weight(
    robot: DanceRobot, tmp_path: Path
) -> None:
    # 120 fps: step 2 takes its weight from frames 0 and 2 and none from frame 1, the frame
    # nearest to it
    margin = 0.03
    src = write_motion(tmp_path / "src.npz", motion(robot, np.zeros(61)), 120.0)
    run = make_run(robot, src, 120.0)
    run["qpos200"][[0, 2, 4], robot.qadr[ELBOW]] = [1.08, 1.35, 1.08]
    found = stretches(gaps(robot, run["qpos200"]), run, robot, margin=margin)
    assert [s for s in found if s.kind in RIGHT_KINDS]
    res = fix_motion(src, run, found, robot, margin=margin)
    assert res.not_fixed == []
    dst = tmp_path / "fixed.npz"
    write_fixed(src, dst, res.q, {})
    assert player_clearance(robot, src, dst, run) >= margin - 1e-6


@needs_scenes
def test_limit_flags_belong_to_the_selected_candidate(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # every frame solve claims to have stopped at MAX_CHANGE; the selected 0.1 rad change is far
    # from it, so the group must not say so
    c = standard(robot, tmp_path)
    orig = sonic_dance_fix._Fixer._solve_frame

    def claims_max(self: Any, *a: Any) -> Any:
        dq, ok, at_range, _ = orig(self, *a)
        return dq, ok, at_range, True

    monkeypatch.setattr(sonic_dance_fix._Fixer, "_solve_frame", claims_max)
    fx = sonic_dance_fix._Fixer(c.src, c.run, robot, MARGIN)
    s = right_hand(c)[0]
    g = sonic_dance_fix._Group(
        int(fx.frame_of[s.step0]), int(fx.frame_of[s.step1]), fx.nb, [s], [], []
    )
    fx.solve(g)
    assert g.dq is not None and not g.unresolved and np.abs(g.dq).max() < 0.3
    assert not g.at_max and not g.at_range


# speed: the total against the origin, both formulas, both ends of the window


def two_round_fixer(
    robot: DanceRobot,
    tmp_path: Path,
    prior: NDArray[np.float64],
    cap: float,
    monkeypatch: pytest.MonkeyPatch,
    fps: float = 30.0,
) -> tuple[Any, Any]:
    """(with origin, without): a Fixer on src = origin + `prior` (arm columns, [61, 14])."""
    monkeypatch.setattr(sonic_dance_fix, "CHANGE_VEL_CAP", cap)
    origin = write_motion(tmp_path / "origin.npz", motion(robot, np.zeros(61)), fps)
    run = make_run(robot, origin, fps)
    src = tmp_path / "src.npz"
    write_fixed(origin, src, src64_of(origin) + np.pad(prior, ((0, 0), (22, 0))), {})
    return (
        sonic_dance_fix._Fixer(src, run, robot, MARGIN, origin),
        sonic_dance_fix._Fixer(src, run, robot, MARGIN),
    )


@needs_scenes
@pytest.mark.parametrize("end", ["start", "end"])
def test_a_correction_that_reverses_an_earlier_one_is_not_a_fast_change(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, end: str
) -> None:
    # prior +0.1 rad, this round -0.1 rad: the total against the origin does not move at all,
    # while this round alone jumps 0.1 rad (1.5 rad/s central, 3 rad/s adjacent) at the edge
    rows = slice(0, 30) if end == "start" else slice(30, 61)
    prior = np.zeros((61, 14))
    prior[rows, 4] = 0.1
    with_origin, _ = two_round_fixer(robot, tmp_path, prior, 1.0, monkeypatch)
    chq = np.zeros((61, 14))
    chq[rows, 4] = -0.1
    g = sonic_dance_fix._Group(rows.start, rows.stop - 1, 9, [], [], [])
    assert with_origin.failure(g, with_origin.quantized(chq)) is None


@needs_scenes
def test_a_jump_just_after_the_window_is_a_fast_change(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # the change spans frames 20-30; the window ends at 31; the earlier rounds jump 0.1 rad at
    # frame 32: 3 rad/s between frames 31 and 32, 1.5 rad/s as a central difference at 31
    prior = np.zeros((61, 14))
    prior[32:, 4] = 0.1
    with_origin, _ = two_round_fixer(robot, tmp_path, prior, 2.0, monkeypatch)
    chq = np.zeros((61, 14))
    chq[20:31, 5] = 0.01
    g = sonic_dance_fix._Group(20, 30, 9, [], [], [])
    assert with_origin.failure(g, with_origin.quantized(chq)) == "change speed"


@needs_scenes
def test_origin_only_change_is_listed_for_review(robot: DanceRobot, tmp_path: Path) -> None:
    origin = write_motion(tmp_path / "origin.npz", motion(robot, np.zeros(61)), 30.0)
    q = np.load(origin)["q"].copy()
    q[:, 7 + ELBOW] = 0.4 * TENT  # earlier rounds: 0.4 rad, above the review level of 0.3
    src = write_motion(tmp_path / "src.npz", q, 30.0)
    res = fix_motion(src, make_run(robot, src, 30.0), [], robot, margin=MARGIN, origin=origin)
    assert res.review[0][0] == MOTOR_NAMES[ELBOW]
    assert res.review[0][2] == pytest.approx(0.4, abs=1e-6)
    assert res.changed_frames == 59 and res.max_change_joint == MOTOR_NAMES[ELBOW]


# weak tests the reviewer named


@needs_scenes
@needs_recordings
def test_real_late_hip_stretches_need_the_outer_refinement(robot_dex3: DanceRobot) -> None:
    # without the refinement rounds the four stretches of frames 740-830 stay unresolved
    src = RECORDINGS / "bad_hit_dex3_closed_m30_o10_r0.npz"
    run = load_run(RECORDINGS / "bad_hit_dex3_closed_m30_o10_r0_run.npz")
    found = [
        s
        for s in stretches(gaps(robot_dex3, run["qpos200"]), run, robot_dex3, margin=0.04)
        if s.kind in HAND_KINDS and not s.idle and 740 <= s.frame0 and s.frame1 <= 830
    ]
    assert len(found) == 4
    res = fix_motion(src, run, found, robot_dex3, margin=0.04, origin=ORIGIN_MOTION)
    assert res.not_fixed == []


def peak_bytes(work: Callable[[], Any]) -> tuple[Any, int]:
    """(what `work` returns, the most bytes it held at one time on top of what was held before).
    A tracing session of the caller stays on (only its peak is reset)."""
    was_on = tracemalloc.is_tracing()
    if not was_on:
        tracemalloc.start()
    try:
        tracemalloc.reset_peak()
        before = tracemalloc.get_traced_memory()[0]
        out = work()
        return out, tracemalloc.get_traced_memory()[1] - before
    finally:
        if not was_on:
            tracemalloc.stop()


def test_interpolation_data_stays_small_for_a_long_motion() -> None:
    # a dense frames-by-rows matrix for 6000 frames would take 500 MB
    n, fps = 6000, 30.0
    cursor = np.linspace(0, (n - 1) / fps * 50, 40000)
    (idx, wt), peak = peak_bytes(lambda: sonic_dance_fix._Interp(n, fps).support(cursor))
    assert idx.shape == (40000, 4) and wt.shape == (40000, 4)
    assert peak < 20 * 1024 * 1024


@needs_scenes
def test_step_support_of_the_fixer_stays_small_for_a_long_motion(
    robot: DanceRobot, tmp_path: Path
) -> None:
    # 6000 frames at 30 fps are about 10000 rows and 40000 physics steps: a dense steps-by-frames
    # matrix would take 1.9 GB
    n, fps = 6000, 30.0
    src = write_motion(tmp_path / "long.npz", motion(robot, np.zeros(n)), fps)
    rows = len(load_motion(src).joints)
    run = {  # every tick plays its own row; `make_run` would also build 40000 poses
        "phase": np.array(["play"] * rows),
        "cursor": np.arange(rows, dtype=np.float64),
        "qpos200": base_qpos(robot, 4 * rows),
        "fps": np.array(fps),
    }
    fx = sonic_dance_fix._Fixer(src, run, robot, MARGIN)
    (idx, wt), peak = peak_bytes(fx.support)
    assert rows > 9990 and idx.shape == (4 * rows, 4) and wt.shape == (4 * rows, 4)
    assert peak < 20 * 1024 * 1024


@needs_scenes
@pytest.mark.parametrize("fps", [30.0, 50.0])
def test_an_earlier_fast_change_in_a_hole_of_the_interval_is_refused(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, fps: float
) -> None:
    # the interval 21-39 changes its two end frames by 0.01 rad and nothing between them; the
    # earlier rounds left a 0.1 rad spike at frame 30: 3 rad/s to its neighbours at 30 fps, 5 rad/s
    # at 50 fps. The frames between two changed frames belong to the interval and are checked.
    prior = np.zeros((61, 14))
    prior[30, 4] = 0.1
    with_origin, alone = two_round_fixer(robot, tmp_path, prior, 2.0, monkeypatch, fps)
    chq = np.zeros((61, 14))
    chq[[21, 39], 5] = 0.01
    g = sonic_dance_fix._Group(21, 39, 9, [], [], [])
    assert with_origin.failure(g, with_origin.quantized(chq)) == "change speed"
    assert alone.failure(g, alone.quantized(chq)) is None  # no origin: the spike is the motion's

    # a file with such a spike does not get that far: it is refused as a source
    origin, src = tmp_path / "origin.npz", tmp_path / "src.npz"
    with pytest.raises(ValueError, match="at frame 30 is above the change speed limit"):
        fix_motion(src, make_run(robot, origin, fps), [], robot, margin=MARGIN, origin=origin)


@needs_scenes
@pytest.mark.parametrize(("fps", "frames"), [(30.0, (24, 43)), (50.0, (24, 55))])
def test_ramps_that_meet_only_where_both_are_zero_stay_two_intervals(
    robot: DanceRobot, tmp_path: Path, fps: float, frames: tuple[int, int]
) -> None:
    # two one-step contacts; their 0.3 s ramps end on neighbouring frames, and a ramp is zero at
    # its last frame, so no player step takes a change from both. The right shoulder roll is at
    # its range four frames after the second contact: the second ramp cannot be stored there. The
    # first contact must still be fixed.
    margin = 0.03
    q = motion(robot, np.zeros(101))
    q[frames[1] + 4, 7 + 23] = -2.25  # the range is -2.2515 .. 1.5882
    src = write_motion(tmp_path / "src.npz", q, fps)
    run = make_run(robot, src, fps)
    run["qpos200"][[round(f * 50 / fps * 4) for f in frames], robot.qadr[ELBOW]] = 1.35
    found = stretches(gaps(robot, run["qpos200"]), run, robot, margin=margin)
    first, second = sorted(right_hand_of(found), key=lambda s: s.step0)
    assert (first.frame0, first.frame1) == (frames[0], frames[0])
    assert (second.frame0, second.frame1) == (frames[1], frames[1])
    res = fix_motion(src, run, found, robot, margin=margin)
    assert res.intervals == [(frames[0], frames[0]), (frames[1], frames[1])]
    assert res.not_fixed == [(second, "joint range")]
    dst = tmp_path / "fixed.npz"
    write_fixed(src, dst, res.q, {})
    assert player_clearance(robot, src, dst, run, before=second.step0) >= margin
    assert np.array_equal(res.q[frames[1] :], src64_of(src)[frames[1] :])  # the second: as it was


def test_min_norm_box_takes_joints_whose_two_bounds_are_equal() -> None:
    # no y in the box gives y0 + y1 >= 1 and y0 + y1 <= -1, so the bounded least-squares fit
    # decides. y0 may not move: the fit of the others is about what y0 leaves of the target
    # (y0 + y1 = 0 is the closest to both rows)
    a = np.array([[1.0, 1.0, 0.0], [-1.0, -1.0, 0.0]])
    c = np.array([1.0, 1.0])
    lo, hi = np.array([0.2, -0.5, -0.5]), np.array([0.2, 0.5, 0.5])
    y = sonic_dance_fix._min_norm_box(a, c, lo, hi)
    assert y[0] == 0.2 and y[1:] == pytest.approx([-0.2, 0.0], abs=1e-4)
    fixed = np.array([0.1, -0.2, 0.3])  # no joint may move
    assert np.array_equal(sonic_dance_fix._min_norm_box(a, c, fixed, fixed), fixed)


def test_min_norm_box_goes_on_when_the_first_solver_gives_up(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    def gives_up(*a: Any, **k: Any) -> Any:
        raise RuntimeError("Maximum number of iterations reached.")  # what SciPy's nnls raises

    monkeypatch.setattr(sonic_dance_fix, "nnls", gives_up)
    a = np.array([[0.2, 0.2, 0.1], [0.2, -0.2, 0.0]])
    c = np.array([0.108, 0.010])
    lo, hi = np.array([-1.0, -1.0, -1.0]), np.array([0.2, 0.2, 0.599999])
    y = sonic_dance_fix._min_norm_box(a, c, lo, hi)
    assert (a @ y >= c - 1e-6).all() and (y >= lo).all() and (y <= hi + 1e-9).all()


@needs_scenes
@pytest.mark.parametrize("fps", [30.0, 50.0])
def test_a_joint_that_may_not_move_does_not_stop_the_fix(
    robot: DanceRobot, tmp_path: Path, fps: float
) -> None:
    # the left wrist roll of the source is below its range (it may not go further out) and 0.6 rad
    # from the origin (it may not come back in): its two bounds are equal. A 99 mm margin takes
    # the frame solves to the size limit and into the bounded least-squares fit (about 50 times),
    # which must take such a joint. The reviewer's case has 11 frames; 3 frames take the same path.
    margin = 0.099
    q = motion(robot, np.zeros(3), CROSSED)
    q[:, 26] = -1.98  # the range is -1.9722 .. 1.9722
    src = write_motion(tmp_path / "src.npz", q, fps)
    q[:, 26] = -2.58
    origin = write_motion(tmp_path / "origin.npz", q, fps)
    c = case_of(robot, src, fps, margin)
    fx = sonic_dance_fix._Fixer(src, c.run, robot, margin, origin)
    lo, hi, _, _ = fx._bounds(fx.q[0, ARM], fx.prior[0])
    assert lo[4] == hi[4] == 0.0 and (hi > lo).sum() == 13
    res = solve(robot, c, margin, origin=origin)  # round 3: ValueError from lsq_linear
    hand = [s for s in c.found if s.kind in HAND_KINDS]
    if res.not_fixed:  # an interval that is not solved is rolled back, whole
        assert {id(s) for s, _ in res.not_fixed} == {id(s) for s in hand}
        assert np.array_equal(res.q, src64(c))
    else:
        assert gaps_of(robot, res.q).min() >= margin - 1e-4
    assert np.array_equal(res.q[:, 26], src64(c)[:, 26])  # the joint that may not move


@needs_scenes
@pytest.mark.parametrize("frame", [0, 60])
def test_a_reversal_at_the_first_or_last_frame_is_measured_against_the_origin(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, frame: int
) -> None:
    # earlier rounds +0.05 rad, this round -0.10 rad, at one end frame of the motion: the total
    # against the origin is -0.05 rad there, 1.5 rad/s to its neighbour at 30 fps. This round
    # alone is a 3 rad/s step, and at an end frame the gradient is one-sided: as large as the step
    prior = np.zeros((61, 14))
    prior[frame, 4] = 0.05
    with_origin, _ = two_round_fixer(robot, tmp_path, prior, 2.0, monkeypatch)
    chq = np.zeros((61, 14))
    chq[frame, 4] = -0.10
    stored = with_origin.quantized(chq)
    g = sonic_dance_fix._Group(frame, frame, 9, [], [], [])
    assert with_origin.failure(g, stored) is None
    total = with_origin.prior + stored
    assert with_origin._speed(total, np.ones(61, bool)) == pytest.approx(1.5, abs=1e-5)


@needs_scenes
@pytest.mark.parametrize("bad", [0.0, -0.01, float("nan"), float("inf"), 0.0201, 0.05])
def test_unsupported_accept_margins_are_refused(
    robot: DanceRobot, tmp_path: Path, bad: float
) -> None:
    c = make_case(robot, tmp_path, 30.0, np.zeros(31))
    with pytest.raises(ValueError):  # not finite, not positive, or above the solve margin
        fix_motion(c.src, c.run, [], robot, margin=MARGIN, accept_margin=bad)
    fix_motion(c.src, c.run, [], robot, margin=MARGIN, accept_margin=MARGIN)  # equal is fine


@needs_scenes
def test_new_options_at_their_defaults_are_the_call_without_them(
    robot: DanceRobot, tmp_path: Path
) -> None:
    c = make_case(robot, tmp_path, 30.0, elbow_profile(61, [(20, 40, 1.15)], 9))
    plain = solve(robot, c)
    assert plain.not_fixed == [] and plain.changed_frames > 0 and plain.below_aim == []
    for kw in (
        {"accept_margin": None, "pull_back": True},
        {"accept_margin": MARGIN},  # the floor at the solve margin
        {"pull_back": False},  # no origin: there is nothing to pull back to
        {"pull_back": False, "origin": c.src},  # the origin is the source
    ):
        other = solve(robot, c, **kw)
        assert other.q.tobytes() == plain.q.tobytes(), kw
        assert other.not_fixed == plain.not_fixed and other.intervals == plain.intervals
        assert other.below_aim == [] and other.max_change_rad == plain.max_change_rad


def one_step_contact(
    robot: DanceRobot, src: Path, margin: float
) -> tuple[dict[str, NDArray[Any]], Stretch]:
    """(run, stretch) of a 61-frame motion at 50 fps: only step 120 has the right hand 10 mm from
    the hip. That step lies on frame 30, so it gets the change of frame 30 and nothing else."""
    run = make_run(robot, src, 50.0)
    run["qpos200"][120, robot.qadr[ELBOW]] = elbow_with_gap(robot, 0.010)
    found = right_hand_of(stretches(gaps(robot, run["qpos200"]), run, robot, margin=margin))
    assert [(s.step0, s.step1) for s in found] == [(120, 120)]
    return run, found[0]


def elbow_to(robot: DanceRobot, gap: float) -> float:
    """The right elbow change that takes the contact step of `one_step_contact` to `gap`."""
    return elbow_with_gap(robot, gap) - elbow_with_gap(robot, 0.010)


@needs_scenes
def test_a_best_candidate_between_the_accept_floor_and_the_margin_is_taken(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # solve margin 40 mm, floor 30 mm. Every frame solve proposes the same right elbow change, so
    # the best candidate of the real refinement ends where that change puts the hand: at 35 mm
    # (taken with the floor only), at 25 mm (never taken), at 45 mm (taken, and not listed)
    margin, floor = 0.04, 0.03
    src = write_motion(tmp_path / "src.npz", motion(robot, np.zeros(61)), 50.0)
    run, s = one_step_contact(robot, src, margin)

    def proposing(change: float) -> None:
        def scripted(self: Any, *a: Any) -> Any:
            dq = np.zeros(14)
            dq[ELBOW - 15] = change
            return dq, False, False, False

        monkeypatch.setattr(sonic_dance_fix._Fixer, "_solve_frame", scripted)

    proposing(elbow_to(robot, 0.035))
    old = fix_motion(src, run, [s], robot, margin=margin)
    assert old.not_fixed == [(s, "margin")] and old.below_aim == []
    assert np.array_equal(old.q, src64_of(src))
    new = fix_motion(src, run, [s], robot, margin=margin, accept_margin=floor)
    assert new.not_fixed == [] and new.intervals == [(30, 30)]
    [(first, last, reached)] = new.below_aim
    assert (first, last) == (30, 30) and reached == pytest.approx(0.035, abs=2e-4)
    assert new.q[30, 7 + ELBOW] == pytest.approx(elbow_to(robot, 0.035), abs=1e-6)
    dst = tmp_path / "fixed.npz"
    write_fixed(src, dst, new.q, {})
    assert player_clearance(robot, src, dst, run) == pytest.approx(reached, abs=1e-6)
    proposing(elbow_to(robot, 0.025))
    low = fix_motion(src, run, [s], robot, margin=margin, accept_margin=floor)
    assert low.not_fixed == [(s, "margin")] and low.below_aim == []
    assert np.array_equal(low.q, src64_of(src))
    proposing(elbow_to(robot, 0.045))
    clear = fix_motion(src, run, [s], robot, margin=margin, accept_margin=floor)
    assert clear.not_fixed == [] and clear.below_aim == [] and clear.changed_frames > 0


@needs_scenes
@pytest.mark.parametrize("pull_back", [True, False])
@pytest.mark.parametrize(
    ("limit", "value", "why"),
    [("MAX_CHANGE", 0.2, "change above 0.6 rad"), ("CHANGE_VEL_CAP", 1.0, "change speed")],
)
def test_a_candidate_at_the_floor_that_breaks_a_limit_against_the_origin_is_dropped(
    robot: DanceRobot,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    pull_back: bool,
    limit: str,
    value: float,
    why: str,
) -> None:
    # the earlier rounds and this round each give the right elbow the same 0.13 rad bump with
    # 0.3 s ramps (0.65 rad/s): one of them is inside a 0.2 rad size limit and a 1.0 rad/s speed
    # limit, the two together (0.26 rad, 1.3 rad/s against the origin) are not. The hand ends at
    # 35 mm, above the floor: without an origin the interval is taken, with it the limit decides
    margin, floor = 0.04, 0.03
    change = elbow_to(robot, 0.035)
    origin = write_motion(tmp_path / "origin.npz", motion(robot, np.zeros(61)), 50.0)

    def bump(self: Any, g: Any) -> None:
        g.dq = np.zeros((g.last - g.first + 1, 14))
        g.dq[:, ELBOW - 15] = change
        g.unresolved, g.at_range, g.at_max, g.blend = True, False, False, 15
        g.chq = self.quantized(self.change_of(g))

    g = sonic_dance_fix._Group(30, 30, 15, [], [], [])
    fx = sonic_dance_fix._Fixer(origin, make_run(robot, origin, 50.0), robot, margin)
    bump(fx, g)
    assert g.chq is not None
    src = tmp_path / "src.npz"
    write_fixed(origin, src, src64_of(origin) + np.pad(g.chq, ((0, 0), (22, 0))), {})
    run, s = one_step_contact(robot, src, margin)
    monkeypatch.setattr(sonic_dance_fix._Fixer, "solve", bump)
    monkeypatch.setattr(sonic_dance_fix, limit, value)
    alone = fix_motion(src, run, [s], robot, margin=margin, accept_margin=floor)
    assert alone.not_fixed == [] and [b[:2] for b in alone.below_aim] == [(30, 30)]
    assert floor < alone.below_aim[0][2] < margin
    res = fix_motion(
        src, run, [s], robot, margin=margin, accept_margin=floor, origin=origin, pull_back=pull_back
    )
    assert res.not_fixed == [(s, why)] and res.below_aim == []
    assert np.array_equal(res.q, src64_of(src))


@needs_scenes
def test_combined_check_uses_the_accept_floor(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # the two changes of `interacting_pair` leave step 66 at 29.88 mm, each alone above the 30 mm
    # margin. A floor of 29.5 mm takes both and lists both with the gap of the sum (the second
    # change lowers the gap of the first, which was taken before it); a floor of 29.95 mm still
    # rolls the second back, and the first keeps its own 30.09 mm
    margin = 0.03
    src, run, found = interacting_pair(robot, tmp_path, monkeypatch)
    _, second = sorted(right_hand_of(found), key=lambda s: s.step0)
    res = fix_motion(src, run, found, robot, margin=margin, accept_margin=0.0295)
    assert res.not_fixed == [] and res.intervals == [(3, 3), (76, 76)]
    assert [b[:2] for b in res.below_aim] == [(3, 3), (76, 76)]
    dst = tmp_path / "fixed.npz"
    write_fixed(src, dst, res.q, {})
    clearance = player_clearance(robot, src, dst, run)
    assert 0.0295 <= clearance < margin
    assert [b[2] for b in res.below_aim] == pytest.approx([clearance] * 2, abs=1e-6)
    high = fix_motion(src, run, found, robot, margin=margin, accept_margin=0.02995)
    assert high.not_fixed == [(second, "margin")] and high.below_aim == []
    assert np.array_equal(high.q[39:], src64_of(src)[39:])


def earlier_bump(
    robot: DanceRobot, tmp_path: Path, height: float, fps: float = 30.0
) -> tuple[Path, Path, dict[str, NDArray[Any]]]:
    """(origin, src, run of src): the earlier rounds gave the right elbow `height` rad over frames
    21-39 with 9-frame ramps (0.5 rad/s for 0.1 rad at 30 fps); the arms are down, far from all."""
    origin = write_motion(tmp_path / "origin.npz", motion(robot, np.zeros(61)), fps)
    fx = sonic_dance_fix._Fixer(origin, make_run(robot, origin, fps), robot, MARGIN)
    g = sonic_dance_fix._Group(21, 39, 9, [], [], [])
    g.dq = np.zeros((19, 14))
    g.dq[:, ELBOW - 15] = height
    src = tmp_path / "src.npz"
    write_fixed(origin, src, src64_of(origin) + np.pad(fx.change_of(g), ((0, 0), (22, 0))), {})
    return origin, src, make_run(robot, src, fps)


@needs_scenes
def test_without_pull_back_a_clear_frame_keeps_the_earlier_change(
    robot: DanceRobot, tmp_path: Path
) -> None:
    # round 2 of a closed loop: the earlier change is -0.1 rad of right elbow around frame 30. In
    # the run the hand is 35 mm from the hip at frames 27 and 33 only (steps 180 and 220); the two
    # stretches join to the interval 27-33, whose frames 28-32 are clear. With the pull-back those
    # frames go back toward the origin as fast as the speed limit lets them; without it they keep
    # what the earlier rounds gave them. Both results clear the margin and keep every limit.
    margin = 0.04
    origin, src, run = earlier_bump(robot, tmp_path, -0.1)
    run["qpos200"][[180, 220], robot.qadr[ELBOW]] = elbow_with_gap(robot, 0.035)
    found = right_hand_of(stretches(gaps(robot, run["qpos200"]), run, robot, margin=margin))
    assert [(s.frame0, s.frame1) for s in found] == [(27, 27), (33, 33)]
    earlier = (src64_of(src) - src64_of(origin))[:, 7 + ELBOW]
    assert earlier[30] == pytest.approx(-0.1, abs=1e-6)
    total = {}
    for pull_back in (True, False):
        res = fix_motion(src, run, found, robot, margin=margin, origin=origin, pull_back=pull_back)
        assert res.not_fixed == [] and res.intervals == [(27, 33)]
        dst = tmp_path / f"fixed{int(pull_back)}.npz"
        write_fixed(src, dst, res.q, {})
        assert player_clearance(robot, src, dst, run) >= margin
        change = res.q[:, ARM] - src64_of(origin)[:, ARM]
        assert np.abs(change).max() <= sonic_dance_fix.MAX_CHANGE
        assert np.abs(np.diff(change, axis=0)).max() * 30.0 <= CHANGE_VEL_CAP + 1e-9
        assert res.max_change_rad == pytest.approx(np.abs(change).max())  # against the origin
        total[pull_back] = change[:, ELBOW - 15]
    assert total[True][30] > earlier[30] + 0.04  # given back: 0.04 rad or more of the 0.1
    assert total[False][28:33] == pytest.approx(earlier[28:33], abs=1e-6)  # kept
    assert (total[False][[27, 33]] < earlier[[27, 33]] - 0.005).all()  # the contacts get more


@needs_scenes
def test_without_pull_back_the_limits_are_still_measured_against_the_origin(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # the earlier rounds: -0.2 rad of right elbow with 9-frame ramps, 1.0 rad/s. This round's
    # change is the same bump again: alone it is inside a 0.3 rad size limit and a 1.5 rad/s speed
    # limit; on top of the earlier one (0.4 rad, 2.0 rad/s against the origin) it is not
    origin, src, run = earlier_bump(robot, tmp_path, -0.2)
    g = sonic_dance_fix._Group(21, 39, 9, [], [], [])
    g.dq = np.zeros((19, 14))
    g.dq[:, ELBOW - 15] = -0.2
    for limit, value, why in (
        ("CHANGE_VEL_CAP", 1.5, "change speed"),
        ("MAX_CHANGE", 0.3, "change above 0.6 rad"),
    ):
        with monkeypatch.context() as patch:
            patch.setattr(sonic_dance_fix, limit, value)
            kept = sonic_dance_fix._Fixer(src, run, robot, MARGIN, origin, pull_back=False)
            assert kept.failure(g, kept.quantized(kept.change_of(g))) == why
            alone = sonic_dance_fix._Fixer(src, run, robot, MARGIN, pull_back=False)
            assert alone.failure(g, alone.quantized(alone.change_of(g))) is None
    # the frame solve: a hand deep in the hip asks for much less elbow, and the size limit (here
    # 0.25 rad) leaves 0.05 rad after the earlier 0.2: the elbow stops there, against the origin
    monkeypatch.setattr(sonic_dance_fix, "MAX_CHANGE", 0.25)
    fx = sonic_dance_fix._Fixer(src, run, robot, MARGIN, origin, pull_back=False)
    prior = fx.prior[30]
    assert prior[ELBOW - 15] == pytest.approx(-0.2, abs=1e-6)
    pose = run["qpos200"][[int(fx.steps_of[30][0])]].copy()
    pose[0, robot.qadr[ELBOW]] = 1.3
    dq, _, _, at_max = fx._solve_frame(
        pose, fx.q[30, ARM], prior, np.zeros(14), np.zeros((1, 14)), np.ones(1)
    )
    assert at_max and dq[ELBOW - 15] == pytest.approx(-0.05, abs=1e-5)
    assert np.abs(dq + prior).max() <= 0.25
    assert fx._active(dq[None], 30) == (False, True)  # the same limit, seen by the reason


@needs_scenes
def test_without_pull_back_the_speed_shaping_is_still_about_the_origin(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # the earlier change ramps from 0 to -0.2 rad over frames 12-21 (1.0 rad/s). This round wants
    # 0.3 rad more at frame 21 only: the envelope must step the total, not this round's change
    # alone, by at most 0.9 * cap / fps (the earlier ramp on top of that slope is 0.09 rad a frame)
    origin, src, run = earlier_bump(robot, tmp_path, -0.2)
    fx = sonic_dance_fix._Fixer(src, run, robot, MARGIN, origin, pull_back=False)
    dq = np.zeros((10, 14))
    dq[-1, ELBOW - 15] = -0.3
    total = fx.prior[12:22] + fx._envelope(dq, 12)
    assert total[-1, ELBOW - 15] == pytest.approx(-0.5, abs=1e-6)
    assert np.abs(np.diff(total, axis=0)).max() <= 0.9 * CHANGE_VEL_CAP / 30.0 + 1e-9
    # the ramp: the same bump again is 1.0 rad/s alone and 2.0 rad/s on top of the earlier one, so
    # under a 1.5 rad/s cap the 9-frame ramp is long enough alone and must be longer with the origin
    monkeypatch.setattr(sonic_dance_fix, "CHANGE_VEL_CAP", 1.5)
    again = np.zeros((19, 14))
    again[:, ELBOW - 15] = -0.2
    alone = sonic_dance_fix._Fixer(src, run, robot, MARGIN, pull_back=False)
    assert alone._ramp(sonic_dance_fix._Group(21, 39, 9, [], [], []), again) == 9
    assert fx._ramp(sonic_dance_fix._Group(21, 39, 9, [], [], []), again) > 9


@needs_scenes
def test_solve_frame_without_pull_back_leaves_a_clear_pose_alone(
    robot: DanceRobot, tmp_path: Path
) -> None:
    # the counterpart of test_solve_frame_pulls_the_correction_back_toward_the_origin
    c = make_case(robot, tmp_path, 30.0, np.zeros(31))
    fx = sonic_dance_fix._Fixer(c.src, c.run, robot, MARGIN, pull_back=False)
    prior = np.full(14, 0.1)
    dq, ok, _, _ = fx._solve_frame(
        c.run["qpos200"][:1], fx.q[0, ARM], prior, np.zeros(14), np.zeros((1, 14)), np.ones(1)
    )
    assert ok and np.array_equal(dq, np.zeros(14))  # nothing is close: nothing changes


@needs_scenes
def test_below_aim_keeps_an_intervals_own_gap_when_the_sum_is_better(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # the first change takes the hand away from the hip, the second toward it. At the step they
    # share the sum is over the 30 mm margin; at the next steps, which only the second reaches, the
    # hand is at 29.62 mm. The list keeps the smaller of the two, which is the clearance of the
    # result; the first interval (clear alone and in the sum) is not listed
    src, run, found = interacting_pair(robot, tmp_path, monkeypatch, bumps=(-0.006, 0.006))
    res = fix_motion(src, run, found, robot, margin=0.03, accept_margin=0.0295)
    assert res.not_fixed == []
    dst = tmp_path / "fixed.npz"
    write_fixed(src, dst, res.q, {})
    [(first, last, reached)] = res.below_aim
    assert (first, last) == (76, 76) and reached == pytest.approx(0.02962, abs=2e-5)
    assert player_clearance(robot, src, dst, run) == pytest.approx(reached, abs=1e-6)


@needs_scenes
@pytest.mark.parametrize(
    ("elbow", "earlier", "why"),
    [
        (0.0, 0.61 * TENT, "0.6 rad"),  # 1.0 rad/s
        (0.0, 0.1 * (TENT == 1), "speed"),  # one frame: 5 rad/s
        (2.09, 0.01 * TENT, "joint range"),  # the range ends at 2.0944; the origin is inside
        (2.10, 0.01 * TENT, "joint range"),  # the origin is outside, the source further
    ],
)
def test_a_source_that_breaks_a_limit_against_the_origin_is_refused(
    robot: DanceRobot, tmp_path: Path, elbow: float, earlier: NDArray[np.float64], why: str
) -> None:
    origin = write_motion(tmp_path / "origin.npz", motion(robot, np.full(61, elbow)), 50.0)
    q = src64_of(origin)
    q[:, 7 + ELBOW] += earlier
    src = tmp_path / "src.npz"
    write_fixed(origin, src, q, {})
    run = make_run(robot, src, 50.0)
    with pytest.raises(ValueError, match=rf"right_elbow at frame 30 .*{why}"):
        fix_motion(src, run, [], robot, margin=MARGIN, origin=origin)
    fix_motion(src, run, [], robot, margin=MARGIN)  # no origin: nothing to compare with
    fix_motion(origin, run, [], robot, margin=MARGIN, origin=origin)  # outside as the origin is


@needs_scenes
@pytest.mark.parametrize(("limit", "value"), [("MAX_CHANGE", 0.05), ("CHANGE_VEL_CAP", 0.25)])
def test_a_file_the_fixer_wrote_at_a_limit_is_accepted_as_the_next_source(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, limit: str, value: float
) -> None:
    # a real solve whose change ends at the (lowered) size or speed limit and is taken at the floor
    monkeypatch.setattr(sonic_dance_fix, limit, value)
    origin = write_motion(tmp_path / "origin.npz", motion(robot, np.zeros(61)), 50.0)
    run, s = one_step_contact(robot, origin, 0.04)
    one = fix_motion(origin, run, [s], robot, margin=0.04, accept_margin=0.015, origin=origin)
    assert one.not_fixed == []
    change = one.q[:, ARM] - src64_of(origin)[:, ARM]
    size, speed = np.abs(change).max(), np.abs(np.diff(change, axis=0)).max() * 50.0
    assert 0.97 * value < (size if limit == "MAX_CHANGE" else speed) <= value + 1e-9
    r0 = tmp_path / "r0.npz"
    write_fixed(origin, r0, one.q, {})
    two = fix_motion(r0, make_run(robot, r0, 50.0), [], robot, margin=0.04, origin=origin)
    assert np.array_equal(two.q, one.q)


def finite_pair(robot: DanceRobot, tmp_path: Path) -> tuple[Path, Path, dict[str, NDArray[Any]]]:
    """(origin, src, run of src): src has 0.75 rad more right elbow than the origin everywhere."""
    origin = write_motion(tmp_path / "origin.npz", motion(robot, np.zeros(61)), 50.0)
    q = src64_of(origin)
    q[:, 7 + ELBOW] += 0.75
    src = tmp_path / "src.npz"
    write_fixed(origin, src, q, {})
    return origin, src, make_run(robot, src, 50.0)


@needs_scenes
def test_a_nan_in_an_unrelated_origin_joint_does_not_hide_a_change_above_the_limit(
    robot: DanceRobot, tmp_path: Path
) -> None:
    origin, src, run = finite_pair(robot, tmp_path)
    with pytest.raises(ValueError, match="0.6 rad"):  # the 0.75 rad elbow change is seen
        fix_motion(src, run, [], robot, margin=MARGIN, origin=origin)
    bad = src64_of(origin)
    bad[10, 22] = np.nan  # the left shoulder pitch at frame 10
    nan_origin = write_motion(tmp_path / "nan_origin.npz", bad.astype(np.float32), 50.0)
    with pytest.raises(ValueError, match="finite"):
        fix_motion(src, run, [], robot, margin=MARGIN, origin=nan_origin)


@needs_scenes
@pytest.mark.parametrize("where", ["source", "origin"])
def test_a_non_finite_value_in_the_source_or_the_origin_is_refused(
    robot: DanceRobot, tmp_path: Path, where: str
) -> None:
    origin, src, run = finite_pair(robot, tmp_path)
    q = src64_of(origin if where == "origin" else src)
    q[30, 23] = np.inf
    bad = write_motion(tmp_path / "bad.npz", q.astype(np.float32), 50.0)
    pair = (src, bad) if where == "origin" else (bad, origin)
    with pytest.raises(ValueError, match=rf"{where}.*finite"):
        fix_motion(pair[0], run, [], robot, margin=MARGIN, origin=pair[1])


@needs_scenes
@pytest.mark.parametrize("fps", [float("nan"), float("inf"), 0.0, -50.0])
@pytest.mark.parametrize("where", ["source", "origin"])
def test_a_frame_rate_that_is_not_finite_and_above_zero_is_refused(
    robot: DanceRobot, tmp_path: Path, where: str, fps: float
) -> None:
    origin, src, run = finite_pair(robot, tmp_path)
    good = src64_of(src if where == "source" else origin).astype(np.float32)
    bad = write_motion(tmp_path / "bad.npz", good, fps)
    pair = (bad, origin) if where == "source" else (src, bad)
    with pytest.raises(ValueError, match=rf"{where}.*fps.*finite"):
        fix_motion(pair[0], run, [], robot, margin=MARGIN, origin=pair[1])


@needs_scenes
def test_touching_the_start_is_measured_against_the_origin(
    robot: DanceRobot, tmp_path: Path
) -> None:
    # an earlier round changed frame 0 and the last frame; this call changes nothing
    origin = write_motion(
        tmp_path / "origin.npz", motion(robot, elbow_profile(61, [(20, 40, 1.0)], 3)), 30.0
    )
    q = np.load(origin)["q"].copy()
    q[0, 7 + ELBOW] += 0.05
    src = write_motion(tmp_path / "src.npz", q, 30.0)
    run = make_run(robot, src, 30.0)
    res = fix_motion(src, run, [], robot, margin=MARGIN, origin=origin)
    assert res.touches_start_or_end
    q = np.load(origin)["q"].copy()
    q[30, 7 + ELBOW] += 0.05  # only in the middle
    src = write_motion(tmp_path / "src.npz", q, 30.0)
    res = fix_motion(src, make_run(robot, src, 30.0), [], robot, margin=MARGIN, origin=origin)
    assert not res.touches_start_or_end


@needs_scenes
def test_source_range_is_about_the_original_motion(robot: DanceRobot, tmp_path: Path) -> None:
    q = motion(robot, elbow_profile(181, [(60, 120, 1.15)], 9))
    q[170:, 29] = 2.75  # outside the range of the right shoulder pitch (..2.67), in the original
    origin = write_motion(tmp_path / "origin.npz", q, 30.0)
    qs = np.load(origin)["q"].copy()
    qs[170:, 29] -= 0.02 * np.arange(1, 12)  # rounds moved most of it back into the range
    src = write_motion(tmp_path / "src.npz", qs, 30.0)
    res = fix_motion(src, make_run(robot, src, 30.0), [], robot, margin=MARGIN, origin=origin)
    assert [(j, f) for j, f, _ in res.source_range] == [
        ("right_shoulder_pitch", f) for f in range(170, 181)
    ]
    assert res.source_range[5][2] == pytest.approx(2.75, abs=1e-5)  # the value of the origin


@needs_scenes
def test_below_aim_lists_an_interval_whose_own_minimum_alone_is_below_the_aim(
    robot: DanceRobot, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # steps 67-70 stand 2 mm over the margin in the run; the second change brings them to 29.81 mm
    # alone, the first interval's change takes them back to 30.17 mm in the sum. Only the interval's
    # own minimum is below the aim: the list keeps it, though the result's clearance is higher
    src, run, found = interacting_pair(robot, tmp_path, monkeypatch, bumps=(-0.006, 0.006))
    run["qpos200"][67:71, robot.qadr[ELBOW]] = elbow_with_gap(robot, 0.032)
    res = fix_motion(src, run, found, robot, margin=0.03, accept_margin=0.0295)
    assert res.not_fixed == []
    dst = tmp_path / "fixed.npz"
    write_fixed(src, dst, res.q, {})
    [(first, last, reached)] = res.below_aim
    assert (first, last) == (76, 76) and reached == pytest.approx(0.02981, abs=2e-5)
    assert player_clearance(robot, src, dst, run) == pytest.approx(0.03017, abs=2e-5)
