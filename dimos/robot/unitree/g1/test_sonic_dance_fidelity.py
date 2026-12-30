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

from collections.abc import Callable
import os
from pathlib import Path
from typing import Any

import msgpack  # type: ignore[import-untyped]
import mujoco
import numpy as np
from numpy.typing import NDArray
import pytest

from dimos.robot.unitree.g1.sonic_arm_reference import MOTOR_NAMES
import dimos.robot.unitree.g1.sonic_dance_fidelity as module
from dimos.robot.unitree.g1.sonic_dance_fidelity import (
    COVERAGE_MIN,
    FINGERTIP_PATH_RMS_M,
    FIRST_FINGERTIP_MAX_M,
    _markdown,
    _sim_steps,
    fidelity,
    fingertips,
    load_states,
    min_margin,
    motion_fps,
    record_span,
    resolve_fps,
    wrist_poses,
)
from dimos.robot.unitree.g1.sonic_dance_sim import DEFAULT_HAND, DEX3_OPEN, DanceRobot, hand_target
from dimos.robot.unitree.g1.sonic_sim_peer import DEFAULT

_SCENE = os.environ.get("GEAR_SONIC_SCENE", "")
_SCENE29 = os.environ.get("GEAR_SONIC_SCENE_29DOF", "")
needs_scene = pytest.mark.skipif(
    not (Path(_SCENE).is_file() and Path(_SCENE29).is_file()),
    reason="GEAR_SONIC_SCENE and GEAR_SONIC_SCENE_29DOF must point at existing files",
)
N_HOLD, N_PLAY, N_TAIL = 50, 1700, 50  # ticks; the play is 34 s
J = {n: i for i, n in enumerate(MOTOR_NAMES)}


@pytest.fixture(scope="module")
def robot() -> DanceRobot:
    return DanceRobot(DEFAULT_HAND)


@pytest.fixture(scope="module")
def dex3() -> DanceRobot:
    return DanceRobot(DEX3_OPEN)


def make_run(
    robot: DanceRobot,
    qfun: Callable[[NDArray[np.float64]], NDArray[np.float64]],
    n_play: int = N_PLAY,
    n_tail: int = N_TAIL,
    tick_t: NDArray[np.float64] | None = None,
) -> tuple[dict[str, NDArray[Any]], NDArray[np.float64]]:
    """A run whose joints follow qfun(t): hold, play, a tail; with the 200 Hz record (four steps
    per tick, the state before each step, evenly spaced inside a tick); `cmd_wall` of the commanded
    ticks. `tick_t` gives the tick times (seconds from the epoch offset 1.8e9); default 20 ms."""
    n = N_HOLD + n_play + n_tail
    t = np.asarray(np.arange(n) * 0.02 if tick_t is None else tick_t, np.float64)
    ext = np.append(t, t[-1] + (t[-1] - t[-2]))
    steps = np.interp(np.arange(4 * n) / 4.0, np.arange(n + 1), ext)
    qpos200 = np.zeros((4 * n, robot.m.nq))
    qpos200[:, robot.qadr] = qfun(steps)
    phase = np.array(["hold"] * N_HOLD + ["play"] * n_play + ["ret"] * n_tail)
    cursor = np.where(phase == "play", np.arange(n) - N_HOLD, np.nan).astype(np.float64)
    run: dict[str, NDArray[Any]] = {
        "q": qfun(t),
        "qpos200": qpos200,
        "phase": np.concatenate([phase, np.array(["planner"] * 100)]),
        "cursor": np.concatenate([cursor, np.full(100, np.nan)]),
        "tilt_deg": np.full(n + 100, 2.0),
        "pelvis_z": np.full(n + 100, 0.79),
        "warnings": np.array(0),
    }
    return run, np.asarray(1.8e9 + t, np.float64)


def moving(t: NDArray[np.float64]) -> NDArray[np.float64]:
    q = np.tile(DEFAULT, (len(t), 1))
    for j in range(15, 29):
        q[:, j] += 0.3 * np.sin(2 * np.pi * t / (3.0 + 0.1 * j) + j)
    return q


def still(t: NDArray[np.float64]) -> NDArray[np.float64]:
    return np.tile(DEFAULT, (len(t), 1))


def synthetic_run(robot: DanceRobot) -> tuple[dict[str, NDArray[Any]], NDArray[np.float64]]:
    return make_run(robot, moving)


def states_of(
    run: dict[str, NDArray[Any]], wall: NDArray[np.float64], delay: float = 0.0
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    return wall + delay, run["q"][: len(wall)].copy()


def play_slice(run: dict[str, NDArray[Any]]) -> slice:
    idx = np.flatnonzero(run["phase"] == "play")
    return slice(int(idx[0]), int(idx[-1]) + 1)


@needs_scene
def test_identical_trajectories_have_zero_error(robot: DanceRobot, dex3: DanceRobot) -> None:
    run, wall = synthetic_run(robot)
    fid = fidelity(run, wall, states_of(run, wall), robot, dex3)
    assert fid["lag_s"] == 0
    assert fid["coverage"] == 1.0
    assert fid["passed"] is True and fid["accepted"] is None
    for side in ("left", "right"):
        assert fid["wrist_pos_max_m"][side] == pytest.approx(0, abs=1e-9)
        assert fid["wrist_rot_max_deg"][side] == pytest.approx(0, abs=1e-6)
        assert fid["fingertip_max_m"][side] == pytest.approx(0, abs=1e-9)
        assert fid["fingertip_path_max_m"][side] < 2e-3
    assert fid["first_limit_failed"] is False
    assert fid["hand_to_hand_max_m"] == pytest.approx(0, abs=1e-9)
    assert max(fid["joint_rms_rad"].values()) == 0


@needs_scene
def test_known_joint_offset_is_measured(robot: DanceRobot, dex3: DanceRobot) -> None:
    run, wall = synthetic_run(robot)
    t, q = states_of(run, wall)
    q[:, J["left_elbow"]] += 0.1
    fid = fidelity(run, wall, (t, q), robot, dex3)
    sl = play_slice(run)
    p_sim, _ = wrist_poses(robot, run["q"][: len(wall)][sl])
    p_meas, _ = wrist_poses(robot, q[sl])
    assert fid["wrist_pos_max_m"]["left"] == pytest.approx(
        np.linalg.norm(p_sim[:, 0] - p_meas[:, 0], axis=1).max(), abs=1e-3
    )
    assert fid["wrist_pos_max_m"]["left"] > 0.01
    assert fid["wrist_pos_max_m"]["right"] == pytest.approx(0, abs=1e-9)
    assert fid["joint_rms_rad"]["left_elbow"] == pytest.approx(0.1, abs=1e-6)


@needs_scene
def test_wrist_rotation_shows_in_the_fingertips(robot: DanceRobot, dex3: DanceRobot) -> None:
    run, wall = synthetic_run(robot)
    t, q = states_of(run, wall)
    q[:, J["left_wrist_yaw"]] += np.radians(10)
    fid = fidelity(run, wall, (t, q), robot, dex3)
    assert fid["wrist_pos_max_m"]["left"] < 0.002
    assert fid["wrist_rot_max_deg"]["left"] == pytest.approx(10, abs=0.1)
    assert fid["fingertip_max_m"]["left"] > 0.015
    assert fid["fingertip_max_m"]["right"] == pytest.approx(0, abs=1e-9)
    assert fid["passed"] is (max(fid["fingertip_path_rms_m"].values()) <= FINGERTIP_PATH_RMS_M)


@needs_scene
def test_hand_to_hand_error(robot: DanceRobot, dex3: DanceRobot) -> None:
    run, wall = synthetic_run(robot)
    t, q = states_of(run, wall)
    q[:, J["left_shoulder_roll"]] += 0.05
    q[:, J["right_shoulder_roll"]] -= 0.05
    fid = fidelity(run, wall, (t, q), robot, dex3)
    assert fid["hand_to_hand_max_m"] > max(fid["wrist_pos_max_m"].values())


@needs_scene
def test_lag_is_found_and_reported(robot: DanceRobot, dex3: DanceRobot) -> None:
    run, wall = synthetic_run(robot)
    fid = fidelity(run, wall, states_of(run, wall, delay=0.06), robot, dex3)
    assert fid["lag_s"] == pytest.approx(0.06, abs=0.02)


def remove_seconds(
    states: tuple[NDArray[np.float64], NDArray[np.float64]], start: float, length: float
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    t, q = states
    keep = (t < start) | (t >= start + length)
    return t[keep], q[keep]


@needs_scene
def test_gaps_are_counted_not_interpolated_over(robot: DanceRobot, dex3: DanceRobot) -> None:
    run, wall = synthetic_run(robot)
    states = remove_seconds(states_of(run, wall), wall[N_HOLD] + 10.0, 0.5)
    fid = fidelity(run, wall, states, robot, dex3)
    assert fid["coverage"] == pytest.approx(1 - 25 / N_PLAY, abs=0.01)
    assert fid["longest_gap_s"] == pytest.approx(0.5, abs=0.04)
    states = remove_seconds(states_of(run, wall), wall[N_HOLD] + 10.0, 3.0)
    fid = fidelity(run, wall, states, robot, dex3)
    assert fid["coverage"] < COVERAGE_MIN
    assert fid["passed"] is False


@needs_scene
def test_fall_fails_the_gate(robot: DanceRobot, dex3: DanceRobot) -> None:
    run, wall = synthetic_run(robot)
    run["tilt_deg"][100] = 25.0
    fid = fidelity(run, wall, states_of(run, wall), robot, dex3)
    assert fid["fell"] is True and fid["passed"] is False


@needs_scene
def test_one_long_gap_fails_even_with_enough_coverage(robot: DanceRobot, dex3: DanceRobot) -> None:
    run, wall = synthetic_run(robot)
    states = remove_seconds(states_of(run, wall), wall[N_HOLD] + 10.0, 0.5)
    fid = fidelity(run, wall, states, robot, dex3)
    assert fid["coverage"] > COVERAGE_MIN
    assert fid["longest_gap_s"] > 0.2
    assert fid["passed"] is False


@needs_scene
def test_warnings_fail_the_gate(robot: DanceRobot, dex3: DanceRobot) -> None:
    run, wall = synthetic_run(robot)
    run["warnings"] = np.array(1)
    fid = fidelity(run, wall, states_of(run, wall), robot, dex3)
    assert fid["warnings"] == 1 and fid["passed"] is False


@needs_scene
def test_fingertip_points_are_the_far_ends(dex3: DanceRobot) -> None:
    m = dex3.m
    d = mujoco.MjData(m)
    q = np.tile(DEFAULT, (1, 1))
    tips = fingertips(dex3, q)  # [1, 2, 3, 3] in the torso frame
    assert tips.shape == (1, 2, 3, 3)
    d.qpos[:] = 0
    d.qpos[3] = 1
    d.qpos[dex3.qadr] = DEFAULT
    for side in ("left", "right"):
        for f in range(3):
            link = f"{side}_hand_{('thumb_2', 'middle_1', 'index_1')[f]}_link"
            b = dex3.body_names.index(link)
            for k, qa in enumerate(dex3.finger_qadr[side]):
                d.qpos[qa] = hand_target(DEX3_OPEN, side)[k]
            mujoco.mj_kinematics(m, d)  # type: ignore[attr-defined]
            torso = d.xmat[dex3.torso].reshape(3, 3)
            tip_world = d.xpos[dex3.torso] + torso @ tips[0, int(side == "right"), f]
            r = np.linalg.norm(tip_world - d.xpos[b])
            assert 0.03 < r < 0.07, (link, r)
            for g in range(m.ngeom):
                if m.geom_bodyid[g] != b or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
                    continue
                if not (m.geom_contype[g] or m.geom_conaffinity[g]):
                    continue
                adr, num = m.mesh_vertadr[m.geom_dataid[g]], m.mesh_vertnum[m.geom_dataid[g]]
                world = (
                    d.geom_xpos[g] + m.mesh_vert[adr : adr + num] @ d.geom_xmat[g].reshape(3, 3).T
                )
                assert np.linalg.norm(world - d.xpos[b], axis=1).max() <= r + 1e-9


def test_min_margin() -> None:
    fid = {"fingertip_path_p99_m": {"left": 0.044, "right": 0.019}}
    assert min_margin(fid) == pytest.approx(0.054)
    assert min_margin({"fingertip_path_p99_m": {"left": 0.004, "right": 0.002}}) == 0.05


@needs_scene
def test_a_time_offset_is_not_a_path_error(robot: DanceRobot, dex3: DanceRobot) -> None:
    def fast(t: NDArray[np.float64]) -> NDArray[np.float64]:
        q = moving(t)
        u = np.clip((t - 9.0) / 0.1, 0, 1)  # a 0.6 rad move of the left elbow in 0.1 s
        q[:, J["left_elbow"]] += 0.6 * u * u * (3 - 2 * u)
        return q

    run, wall = make_run(robot, fast)
    t = wall - wall[0]
    shifted = np.where((t > 8.5) & (t < 9.5), t - 0.02, t)  # 1 s of the states lags the sim 20 ms
    fid = fidelity(run, wall, (wall, fast(shifted)), robot, dex3)
    assert fid["fingertip_max_m"]["left"] > 0.02
    assert fid["fingertip_path_max_m"]["left"] < 0.003
    assert fid["first_limit_failed"] is True


@needs_scene
def test_a_spatial_offset_is_the_path_error(robot: DanceRobot, dex3: DanceRobot) -> None:
    run, wall = make_run(robot, still)
    t, q = wall, still(wall)
    q[:, J["left_elbow"]] += 0.1
    fid = fidelity(run, wall, (t, q), robot, dex3)
    expected = np.linalg.norm(fingertips(dex3, q[:1]) - fingertips(dex3, still(wall[:1])), axis=3)
    assert fid["fingertip_path_max_m"]["left"] == pytest.approx(expected[0, 0].max(), abs=2e-3)
    assert fid["fingertip_path_rms_m"]["left"] == pytest.approx(expected[0, 0].max(), abs=2e-3)
    assert fid["fingertip_path_max_m"]["right"] < 2e-3
    over = fid["fingertip_path_over_m"]
    assert fid["fingertip_path_samples"] > 3000 and set(over) == {"0.03", "0.04", "0.05"}
    assert over["0.03"] >= over["0.04"] >= over["0.05"]


@needs_scene
def test_the_gate_follows_the_path_rms_limit(robot: DanceRobot, dex3: DanceRobot) -> None:
    run, wall = make_run(robot, still)
    for delta, ok in ((0.02, True), (0.2, False)):
        q = still(wall)
        q[:, J["left_elbow"]] += delta
        fid = fidelity(run, wall, (wall, q), robot, dex3)
        assert (max(fid["fingertip_path_rms_m"].values()) <= FINGERTIP_PATH_RMS_M) is ok
        assert fid["passed"] is ok
        assert fid["first_limit_failed"] is (
            max(fid["fingertip_max_m"].values()) > FIRST_FINGERTIP_MAX_M
        )


def test_load_states_drops_empty_entries(tmp_path: Path) -> None:
    rec = [[2.0, {"body_q": [0.2] * 29}], [1.0, None], [3.0, {"body_q": [0.3] * 29}]]
    path = tmp_path / "s.msgpack"
    path.write_bytes(msgpack.packb(rec))
    t, q = load_states(path)
    assert t.tolist() == [2.0, 3.0] and q.shape == (2, 29) and q[1, 0] == 0.3


def test_record_span_runs_from_the_first_hold_to_50_ticks_after_the_last_play(
    tmp_path: Path,
) -> None:
    state = np.array(["hold"] * 3 + ["play"] * 4 + ["end"] * 60 + ["ret"] * 2 + ["hold"] * 4)
    n = len(state)
    path = tmp_path / "cmd.npz"
    np.savez(
        path,
        tick=np.arange(n),
        wall=100 + np.arange(n) * 0.02,
        state=state,
        cursor=np.where(state == "play", np.arange(n), np.nan),
        joint_mj=np.zeros((n, 29)),
        quat=np.tile([1.0, 0, 0, 0], (n, 1)),
    )
    c, wall, span = record_span(path, fps=30.0)
    assert span == (0, 57) and len(c.phase) == 57 and len(wall) == 57
    assert c.phase[-1] == "end" and wall[0] == 100


def fast_at(tb: float) -> Callable[[NDArray[np.float64]], NDArray[np.float64]]:
    """Moving arms plus one 0.6 rad move of the left elbow in 0.1 s, starting at tb (non-repeating)."""

    def qfun(t: NDArray[np.float64]) -> NDArray[np.float64]:
        q = moving(t)
        u = np.clip((t - tb) / 0.1, 0, 1)
        q[:, J["left_elbow"]] += 0.6 * u * u * (3 - 2 * u)
        return q

    return qfun


@needs_scene
@pytest.mark.parametrize(
    ("tb", "shift", "small"),
    [(9.0, 0.035, True), (9.0, 0.06, False), (34.0, 0.0395, True), (34.0, 0.0425, False)],
)
def test_the_path_window_is_40_ms_at_the_start_and_the_end_of_a_record(
    robot: DanceRobot, dex3: DanceRobot, tb: float, shift: float, small: bool
) -> None:
    qfun = fast_at(tb)
    run, wall = make_run(robot, qfun)
    t = wall - wall[0]  # the stamps are epoch seconds (1.8e9)
    lagged = np.where((t > tb - 0.5) & (t < tb + 0.5), t - shift, t)  # 1 s of the states lags
    fid = fidelity(run, wall, (wall, qfun(lagged)), robot, dex3)
    err = fid["fingertip_path_max_m"]["left"]
    assert (err < 0.003) if small else (err > 0.003)


def elbow_pattern_tips(dex3: DanceRobot, deltas: list[float], elbow: str) -> NDArray[np.float64]:
    """Independent of the path code: the worst-fingertip distance of one hand for each delta."""
    ref = fingertips(dex3, still(np.zeros(1)))
    out = []
    for d in deltas:
        q = still(np.zeros(1))
        q[:, J[elbow]] += d
        out.append(np.linalg.norm(fingertips(dex3, q) - ref, axis=3).max(axis=2))
    return np.array(out)[:, 0, 0 if elbow.startswith("left") else 1]


@needs_scene
def test_known_error_distributions_give_exact_statistics(
    robot: DanceRobot, dex3: DanceRobot
) -> None:
    left_d = [0.0, 0.01, 0.02, 0.04, 0.06, 0.08, 0.10, 0.12, 0.15, 0.2]
    right_d = left_d[::-1]
    # rare outliers (10 of 1700 samples, 0.6 %), a different one per hand; the period 170 divides the
    # 1700 play ticks, like the pattern period 10: every lag candidate ties on the arm rms
    k = np.arange(N_HOLD + N_PLAY + N_TAIL)
    left = np.array(left_d)[k % 10]
    right = np.array(right_d)[k % 10]
    left[(k - N_HOLD) % 170 == 0] = 0.3
    right[(k - N_HOLD) % 170 == 60] = 0.4
    run, wall = make_run(robot, still)
    q = still(wall)
    q[:, J["left_elbow"]] += left
    q[:, J["right_elbow"]] += right
    # states 5 ms off the ticks: no lag candidate is a tie, and every lag is a whole-tick shift
    fid = fidelity(run, wall, (wall + 0.005, q), robot, dex3)
    per = {
        "left": elbow_pattern_tips(dex3, sorted({*left_d, 0.3}), "left_elbow"),
        "right": elbow_pattern_tips(dex3, sorted({*right_d, 0.4}), "right_elbow"),
    }
    grid = {"left": sorted({*left_d, 0.3}), "right": sorted({*right_d, 0.4})}
    play = slice(N_HOLD, N_HOLD + N_PLAY)
    expected = np.stack(
        [
            np.array([per[side][grid[side].index(d)] for d in dd[play]])
            for side, dd in (("left", left), ("right", right))
        ],
        1,
    )
    assert fid["lag_s"] == 0
    for i, side in enumerate(("left", "right")):
        e = expected[:, i]
        assert np.percentile(e, 99) < 0.9 * e.max()  # the p99 is not the maximum
        assert fid["fingertip_path_p99_m"][side] == pytest.approx(np.percentile(e, 99), abs=1e-4)
        assert fid["fingertip_path_rms_m"][side] == pytest.approx(np.sqrt(np.mean(e**2)), abs=1e-4)
        assert fid["fingertip_path_max_m"][side] == pytest.approx(e.max(), abs=1e-4)
    assert fid["fingertip_path_samples"] == 2 * N_PLAY
    for lim, key in ((0.03, "0.03"), (0.04, "0.04"), (0.05, "0.05")):
        assert fid["fingertip_path_over_m"][key] == int((expected > lim).sum()), key


@needs_scene
def test_low_coverage_fails_the_gate_with_short_gaps(robot: DanceRobot, dex3: DanceRobot) -> None:
    run, wall = synthetic_run(robot)
    t, q = states_of(run, wall)
    fid = fidelity(run, wall, (t[::6], q[::6]), robot, dex3)  # a sample every 0.12 s
    assert fid["longest_gap_s"] < 0.2
    assert fid["coverage"] < 0.95  # the literal limit, not the module's constant
    assert fid["passed"] is False


def _bad_state_t(run: Any, wall: Any, t: Any, q: Any) -> None:
    t[10] = np.nan


def _bad_state_q(run: Any, wall: Any, t: Any, q: Any) -> None:
    q[900, J["right_elbow"]] = np.nan


def _bad_wall(run: Any, wall: Any, t: Any, q: Any) -> None:
    wall[900] = np.nan


def _bad_run_q(run: Any, wall: Any, t: Any, q: Any) -> None:
    run["q"][900, J["left_elbow"]] = np.nan


def _bad_qpos200(run: Any, wall: Any, t: Any, q: Any) -> None:
    run["qpos200"][4000, 7] = np.nan


def _bad_qpos200_hold(run: Any, wall: Any, t: Any, q: Any) -> None:
    run["qpos200"][4 * N_HOLD - 3, 7] = np.nan  # in the hold, inside the +-40 ms margin


def _bad_cursor(run: Any, wall: Any, t: Any, q: Any) -> None:
    run["cursor"][900] = np.nan


@needs_scene
@pytest.mark.parametrize(
    ("mutate", "match"),
    [
        (_bad_state_t, "state times"),
        (_bad_state_q, "state joints"),
        (_bad_wall, "command wall"),
        (_bad_run_q, "simulated joints"),
        (_bad_qpos200, "200 Hz"),
        (_bad_qpos200_hold, "200 Hz"),
        (_bad_cursor, "cursor"),
    ],
)
def test_each_non_finite_input_is_rejected_on_its_own(
    robot: DanceRobot, dex3: DanceRobot, mutate: Callable[..., None], match: str
) -> None:
    run, wall = synthetic_run(robot)
    t, q = states_of(run, wall)
    mutate(run, wall, t, q)
    with pytest.raises(ValueError, match=match):
        fidelity(run, wall, (t, q), robot, dex3)


@needs_scene
@pytest.mark.parametrize("key", ["tilt_deg", "pelvis_z"])
def test_a_nan_cannot_hide_a_fall(robot: DanceRobot, dex3: DanceRobot, key: str) -> None:
    run, wall = synthetic_run(robot)
    run[key] = run[key].copy()
    run["tilt_deg"][100:102] = [25.0, np.nan] if key == "tilt_deg" else [2.0, 2.0]
    run["pelvis_z"][100:102] = [0.4, np.nan] if key == "pelvis_z" else [0.79, 0.79]
    fid = fidelity(run, wall, states_of(run, wall), robot, dex3)
    assert fid["fell"] is True and fid["passed"] is False


@needs_scene
def test_a_non_finite_path_rms_fails_the_gate(
    robot: DanceRobot, dex3: DanceRobot, monkeypatch: pytest.MonkeyPatch
) -> None:
    run, wall = synthetic_run(robot)
    real = module._path_error

    def nan_on_the_right(*a: Any) -> Any:
        best, tau = real(*a)
        best[:, 1] = np.nan
        return best, tau

    monkeypatch.setattr(module, "_path_error", nan_on_the_right)
    assert fidelity(run, wall, states_of(run, wall), robot, dex3)["passed"] is False


def test_min_margin_rejects_non_finite_input() -> None:
    for bad in (np.nan, np.inf):
        with pytest.raises(ValueError, match="finite"):
            min_margin({"fingertip_path_p99_m": {"left": bad, "right": 0.01}})


@needs_scene
def test_no_alignment_is_an_error_not_a_pass(robot: DanceRobot, dex3: DanceRobot) -> None:
    run, wall = synthetic_run(robot)
    t, q = states_of(run, wall)
    with pytest.raises(ValueError, match="no state"):
        fidelity(run, wall, (t[:0], q[:0]), robot, dex3)
    with pytest.raises(ValueError, match="alignment"):
        fidelity(run, wall, (t + 100.0, q), robot, dex3)  # every candidate lag scores nothing


@needs_scene
def test_a_five_tick_play_with_delayed_states_is_aligned(
    robot: DanceRobot, dex3: DanceRobot
) -> None:
    """The states exist only over the play (delayed 60 ms): most lag candidates match nothing."""
    run, wall = make_run(robot, moving, n_play=5)
    play = slice(N_HOLD, N_HOLD + 5)
    t, q = states_of(run, wall, delay=0.06)
    fid = fidelity(run, wall, (t[play], q[play]), robot, dex3)
    # 0.05 s ties 0.06 s on arm rms (nearest sample either way): the smaller |lag| is selected
    assert fid["lag_s"] == pytest.approx(0.05, abs=1e-9)
    assert np.isfinite(max(fid["fingertip_path_rms_m"].values()))


def _boundary_run(
    robot: DanceRobot, qfun: Callable[[NDArray[np.float64]], NDArray[np.float64]]
) -> tuple[dict[str, NDArray[Any]], NDArray[np.float64]]:
    return make_run(robot, qfun, n_play=5)


def _elbow(t: NDArray[np.float64], value: NDArray[np.float64]) -> NDArray[np.float64]:
    q = still(t)
    q[:, J["left_elbow"]] += value
    return q


@needs_scene
@pytest.mark.parametrize("where", ["start", "end"])
def test_the_path_window_reaches_past_the_play_boundaries(
    robot: DanceRobot, dex3: DanceRobot, where: str
) -> None:
    """Play ticks 50-54 (t = 1.00 .. 1.08 s) sit 0.04 rad off the pose that the states show, and the
    exact pose is in the hold (before) or in the tail (after): two of the five samples reach it."""

    def qfun(t: NDArray[np.float64]) -> NDArray[np.float64]:
        off = (t >= 0.9975) if where == "start" else (t < 1.0975)
        return _elbow(t, np.asarray(0.3 - 0.04 * off, np.float64))

    run, wall = _boundary_run(robot, qfun)
    q = _elbow(wall, np.asarray(np.full(len(wall), 0.3), np.float64))
    fid = fidelity(run, wall, (wall, q), robot, dex3)
    tips = (
        fingertips(dex3, _elbow(wall[:1], np.array([0.3]))),
        fingertips(dex3, _elbow(wall[:1], np.array([0.26]))),
    )
    full = float(np.linalg.norm(tips[0] - tips[1], axis=3).max(axis=2)[0, 0])  # of 0.04 rad
    assert fid["lag_s"] == 0 and fid["fingertip_path_samples"] == 10
    assert fid["fingertip_path_rms_m"]["left"] == pytest.approx(full * np.sqrt(3 / 5), abs=3e-4)
    assert fid["fingertip_path_rms_m"]["left"] == pytest.approx(0.01229, abs=3e-4)
    assert fid["fingertip_path_rms_m"]["left"] <= FINGERTIP_PATH_RMS_M < full


@needs_scene
def test_the_first_limit_paragraph_follows_the_result(robot: DanceRobot, dex3: DanceRobot) -> None:
    info = {"cmd": "c.npz", "first_tick": 0, "end_tick": 10, "n_ticks": 10}
    run, wall = synthetic_run(robot)
    held = fidelity(run, wall, states_of(run, wall), robot, dex3)
    assert held["first_limit_failed"] is False
    assert "first limit FAILED" not in _markdown(held, info)
    assert "margin 0.05" not in _markdown(held, info)  # the margin floor comes from clearance.json
    assert "clearance.json" in _markdown(held, info)
    t, q = states_of(run, wall)
    q[:, J["left_elbow"]] += 0.2
    failed = fidelity(run, wall, (t, q), robot, dex3)
    assert failed["first_limit_failed"] is True
    assert "first limit FAILED" in _markdown(failed, info)


def test_the_frame_rate_comes_from_the_motion_named_in_the_log(tmp_path: Path) -> None:
    kit = tmp_path / "kit"
    (kit / "motion").mkdir(parents=True)
    (kit / "logs-224").mkdir()
    np.savez(kit / "motion/dance.npz", fps=np.array(25.0))
    log = kit / "logs-224/x_cmd.npz"
    np.savez(log, npz=np.array("motion/dance.npz"))
    assert motion_fps(log) == 25.0
    np.savez(log, npz=np.array("motion/other.npz"))
    with pytest.raises(ValueError, match="--fps"):
        motion_fps(log)
    np.savez(log, tick=np.arange(3))
    with pytest.raises(ValueError, match="--fps"):
        motion_fps(log)


def test_a_command_record_without_play_ticks_is_an_error(tmp_path: Path) -> None:
    n = 6
    path = tmp_path / "cmd.npz"
    np.savez(
        path,
        wall=np.arange(n) * 0.02,
        state=np.array(["hold"] * n),
        cursor=np.full(n, np.nan),
        joint_mj=np.zeros((n, 29)),
        quat=np.tile([1.0, 0, 0, 0], (n, 1)),
    )
    with pytest.raises(ValueError, match="play"):
        record_span(path, fps=30.0)


@needs_scene
def test_a_truncated_200_hz_record_is_an_error(robot: DanceRobot, dex3: DanceRobot) -> None:
    run, wall = synthetic_run(robot)
    run["qpos200"] = run["qpos200"][: 4 * len(wall) - 8]
    with pytest.raises(ValueError, match="200 Hz record"):
        fidelity(run, wall, states_of(run, wall), robot, dex3)


@needs_scene
def test_a_short_tick_array_is_an_error(robot: DanceRobot, dex3: DanceRobot) -> None:
    run, wall = synthetic_run(robot)
    states = states_of(run, wall)
    run["q"] = run["q"][:900]
    with pytest.raises(ValueError, match="shorter"):
        fidelity(run, wall, states, robot, dex3)


@pytest.mark.parametrize("bad", [np.nan, 0.0, -30.0, np.inf])
def test_the_frame_rate_must_be_finite_and_positive(tmp_path: Path, bad: float) -> None:
    kit = tmp_path / "kit"
    (kit / "motion").mkdir(parents=True)
    (kit / "logs-224").mkdir()
    np.savez(kit / "motion/dance.npz", fps=np.array(bad))
    log = kit / "logs-224/x_cmd.npz"
    np.savez(log, npz=np.array("motion/dance.npz"))
    with pytest.raises(ValueError, match="--fps"):
        motion_fps(log)
    with pytest.raises(ValueError, match="--fps"):
        resolve_fps(log, bad)


def test_a_motion_file_without_fps_is_a_value_error(tmp_path: Path) -> None:
    kit = tmp_path / "kit"
    (kit / "motion").mkdir(parents=True)
    (kit / "logs-224").mkdir()
    np.savez(kit / "motion/dance.npz", q=np.zeros(3))
    log = kit / "logs-224/x_cmd.npz"
    np.savez(log, npz=np.array("motion/dance.npz"))
    with pytest.raises(ValueError, match="--fps"):
        motion_fps(log)


def test_a_given_fps_is_used_without_reading_the_file(tmp_path: Path) -> None:
    log = tmp_path / "no_such_log.npz"  # neither the log nor a motion exists
    assert resolve_fps(log, 25.0) == 25.0
    kit = tmp_path / "kit"
    (kit / "motion").mkdir(parents=True)
    (kit / "logs-224").mkdir()
    np.savez(kit / "motion/dance.npz", fps=np.array(50.0))
    named = kit / "logs-224/x_cmd.npz"
    np.savez(named, npz=np.array("motion/dance.npz"))
    assert resolve_fps(named, None) == 50.0
    assert resolve_fps(named, 25.0) == 25.0


def _archive(path: Path, n: int = 8, **rows: int) -> None:
    """A command archive of n ticks (hold 3, play 5); `rows` overrides the row count of a field."""
    state = np.array((["hold"] * 3 + ["play"] * 5 + ["end"] * 4)[:n])
    np.savez(
        path,
        wall=np.arange(rows.get("wall", n)) * 0.02,
        state=state[: rows.get("state", n)],
        cursor=np.full(rows.get("cursor", n), 1.0),
        joint_mj=np.zeros((rows.get("joint_mj", n), 29)),
        quat=np.tile([1.0, 0, 0, 0], (rows.get("quat", n), 1)),
    )


@pytest.mark.parametrize("field", ["wall", "state", "cursor", "joint_mj", "quat"])
def test_a_command_archive_with_unequal_row_counts_is_an_error(tmp_path: Path, field: str) -> None:
    path = tmp_path / "cmd.npz"
    _archive(path, 12, **{field: 9})
    with pytest.raises(ValueError, match="rows"):
        record_span(path, fps=30.0)
    _archive(path, 12)
    assert len(record_span(path, fps=30.0)[1]) == 8 + 4  # the equal-length archive is fine


@needs_scene
def test_mismatched_state_arrays_are_an_error(robot: DanceRobot, dex3: DanceRobot) -> None:
    run, wall = synthetic_run(robot)
    t, q = states_of(run, wall)
    with pytest.raises(ValueError, match="rows"):
        fidelity(run, wall, (t[:150], q[:149]), robot, dex3)
    with pytest.raises(ValueError, match="29"):
        fidelity(run, wall, (t, q[:, :28]), robot, dex3)


def test_a_state_record_with_a_short_body_q_is_an_error(tmp_path: Path) -> None:
    path = tmp_path / "s.msgpack"
    path.write_bytes(msgpack.packb([[1.0, {"body_q": [0.0] * 29}], [2.0, {"body_q": [0.0] * 28}]]))
    with pytest.raises(ValueError, match="29"):
        load_states(path)


@needs_scene
def test_truncated_command_times_cannot_hide_the_end_of_the_play(
    robot: DanceRobot, dex3: DanceRobot
) -> None:
    def qfun(t: NDArray[np.float64]) -> NDArray[np.float64]:
        return _elbow(t, np.zeros(len(t)))

    run, wall = make_run(robot, qfun, n_play=50)
    t, q = wall.copy(), run["q"][: len(wall)].copy()
    q[N_HOLD + 25 :, J["left_elbow"]] += 0.2  # from halfway through the play on
    full = fidelity(run, wall, (t, q), robot, dex3)
    assert full["passed"] is False and full["fingertip_path_samples"] == 100
    with pytest.raises(ValueError, match="play ticks"):
        fidelity(run, wall[: N_HOLD + 25], (t, q), robot, dex3)
    # the extra planner ticks after the commanded ones are legitimate
    assert len(run["phase"]) == len(wall) + 100


@needs_scene
def test_the_interpolation_neighbours_outside_the_window_are_kept(
    robot: DanceRobot, dex3: DanceRobot
) -> None:
    """Irregular ticks: physics steps at -42 and -36.75 ms before the first play tick. The -40 ms
    query is read between them, not clamped to the -36.75 ms step."""
    tick_t = np.asarray(np.arange(N_HOLD + 5 + N_TAIL) * 0.02, np.float64)
    tick_t[: N_HOLD + 1] = 1.0 - (N_HOLD - np.arange(N_HOLD + 1)) * 0.021  # 21 ms hold ticks

    def qfun(t: NDArray[np.float64]) -> NDArray[np.float64]:
        # a ramp: the pose 0.3 rad is at exactly 40 ms before the first play tick
        return _elbow(t, np.asarray(0.3 + 5.0 * (t - 0.96), np.float64))

    run, wall = make_run(robot, qfun, n_play=5, tick_t=tick_t)
    assert wall[N_HOLD] - wall[N_HOLD - 2] == pytest.approx(0.042, abs=1e-6)
    sample_t = wall[N_HOLD : N_HOLD + 1]
    q = _elbow(sample_t, np.array([0.3]))
    best, _ = module._path_error(
        run, wall, np.arange(N_HOLD, N_HOLD + 5), robot, dex3, sample_t, q, 0.0
    )
    assert best[0, 0] < 5e-4  # exact match 40 ms before; clamped it would be about 6 mm


@needs_scene
def test_a_run_that_ends_inside_the_window_keeps_its_last_three_steps(
    robot: DanceRobot, dex3: DanceRobot
) -> None:
    """56 commanded ticks (one end-hold tick): the matching pose exists only in rows 221-223."""

    def qfun(t: NDArray[np.float64]) -> NDArray[np.float64]:
        return _elbow(t, np.asarray(0.3 - 0.04 * (t < 1.1025), np.float64))

    run, wall = make_run(robot, qfun, n_play=5, n_tail=1)
    q = _elbow(wall, np.asarray(np.full(len(wall), 0.3), np.float64))
    fid = fidelity(run, wall, (wall, q), robot, dex3)
    tips = (
        fingertips(dex3, _elbow(wall[:1], np.array([0.3]))),
        fingertips(dex3, _elbow(wall[:1], np.array([0.26]))),
    )
    full = float(np.linalg.norm(tips[0] - tips[1], axis=3).max(axis=2)[0, 0])
    assert len(wall) == 56 and fid["fingertip_path_samples"] == 10
    assert fid["fingertip_path_rms_m"]["left"] == pytest.approx(full * np.sqrt(4 / 5), abs=3e-4)
    assert fid["fingertip_path_rms_m"]["left"] == pytest.approx(0.014195, abs=3e-4)
    assert fid["passed"] is True


def test_a_command_clock_that_goes_backwards_is_a_value_error() -> None:
    wall = np.arange(10, dtype=np.float64) * 0.02
    wall[6] = wall[4]  # one tick stamped before the one before it
    with pytest.raises(ValueError, match="backwards"):
        _sim_steps(wall, np.arange(2, 8))
