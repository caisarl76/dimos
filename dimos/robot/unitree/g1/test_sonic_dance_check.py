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

"""The dance-check runner on stand-ins: a kinematic `play`, scripted stretches, a scripted fixer."""

from __future__ import annotations

from collections.abc import Callable
import dataclasses
import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from types import SimpleNamespace
from typing import Any, NamedTuple

import numpy as np
from numpy.typing import NDArray
import pytest

import dimos.robot.unitree.g1.sonic_dance_check as mod
from dimos.robot.unitree.g1.sonic_dance_check import (
    RefusedError,
    arm_pair_accepted,
    check_dance,
    clearance,
    fix_until_clear,
    known,
    main,
    report,
    smallest_margin,
    verdict,
)
from dimos.robot.unitree.g1.sonic_dance_contacts import HAND_KINDS, KINDS, Stretch, gaps, stretches
from dimos.robot.unitree.g1.sonic_dance_fidelity import DOCS_DIR
from dimos.robot.unitree.g1.sonic_dance_fix import FixResult, write_fixed
from dimos.robot.unitree.g1.sonic_dance_sim import (
    DEFAULT_HAND,
    DEX3,
    DEX3_OPEN,
    HANDBACK_TICKS,
    DanceRobot,
    Profile,
    common_knobs,
    hand_target,
    load_run,
    save_run,
)

needs_scene = pytest.mark.skipif(
    not Path(os.environ.get("GEAR_SONIC_SCENE", "/nonexistent")).is_file()
    or not Path(os.environ.get("GEAR_SONIC_SCENE_29DOF", "/nonexistent")).is_file(),
    reason="GEAR_SONIC_SCENE and GEAR_SONIC_SCENE_29DOF must point at the scene files",
)
MD = Path("/nonexistent-model-dir")  # the stand-ins never read it
HASHES = {"scene_43dof.xml": "aa", "model_encoder.onnx": "bb"}


def stretch(
    kind: str = "right_hand-body",
    phase: str = "play",
    frames: tuple[int, int] = (100, 120),
    bodies: tuple[str, str] = ("right_wrist_yaw_link", "torso_link"),
    gap: float = 0.02,
    real: bool = False,
    idle: bool = False,
    steps: tuple[int, int] = (0, 1),
) -> Stretch:
    return Stretch(kind, steps[0], steps[1], phase, frames[0], frames[1], bodies, gap, real, idle)


def case(valid: bool = True, *stretches: Stretch) -> dict[str, Any]:
    return {"valid": valid, "stretches": list(stretches)}


HIP: dict[str, Any] = dict(
    kind="right_hand-hip",
    phase="idle",
    frames=(-1, -1),
    bodies=("right_wrist_yaw_link", "pelvis"),
    idle=True,
)
HOLD: dict[str, Any] = dict(phase="hold", frames=(-1, -1))
THIGH = ("right_wrist_yaw_link", "right_hip_pitch_link")
HEAD = ("right_wrist_yaw_link", "head_link")


def cases(**by_case: Any) -> dict[str, dict[str, Any]]:
    out = {k: case() for k in "1234"}
    for k, v in by_case.items():
        out[k[1:]] = v
    return out


VERDICTS: list[tuple[str, dict[str, dict[str, Any]], dict[str, Any], str]] = [
    ("all clear", cases(), {"fixed": True}, "PASS"),
    ("case 2 fell", cases(c2=case(False)), {"fixed": True}, "INVALID"),
    ("case 3 has a warning", cases(c3=case(False, stretch())), {"fixed": True}, "INVALID"),
    ("case 3 keeps a play stretch", cases(c3=case(True, stretch())), {"fixed": True}, "NOT_FIXED"),
    (
        "case 3 has a stretch in ret only",
        cases(c3=case(True, stretch(phase="ret", frames=(-1, -1)))),
        {"fixed": True},
        "NOT_FIXED",
    ),
    (
        "fix reports change above 0.6 rad",
        cases(),
        {"fixed": True, "max_change_rad": 0.7},
        "NOT_FIXED",
    ),
    ("fix did not converge", cases(), {"fixed": False}, "NOT_FIXED"),
    (
        "case 4 has a hand stretch, case 1 none",
        cases(c4=case(True, stretch())),
        {"fixed": True},
        "REGRESSION",
    ),
    (
        "case 4 and case 1 have the same hold stretch",
        cases(
            c1=case(True, stretch(**HOLD)),
            c4=case(True, stretch(**HOLD)),
        ),
        {"fixed": True},
        "PASS",
    ),
    (
        "cases 1-4 all have the same idle hip stretch, nothing else",
        {k: case(True, stretch(**HIP)) for k in "1234"},
        {"fixed": True},
        "PASS",
    ),
    (
        "case 3 idle hip stretch 8 mm deeper than case 2's, nothing else",
        cases(
            c2=case(True, stretch(**HIP, gap=0.02)),
            c3=case(True, stretch(**HIP, gap=0.012)),
        ),
        {"fixed": True},
        "PASS",
    ),
    (
        "case 4 has an idle hip stretch, case 1 has none, nothing else",
        cases(c4=case(True, stretch(**HIP))),
        {"fixed": True},
        "PASS",
    ),
    (
        "case 3 has a hand-to-hand stretch in the idle window",
        cases(
            c3=case(
                True,
                stretch(
                    kind="left_hand-right_hand",
                    phase="idle",
                    frames=(-1, -1),
                    bodies=("left_wrist_yaw_link", "right_wrist_yaw_link"),
                ),
            )
        ),
        {"fixed": True},
        "NOT_FIXED",
    ),
    (
        "same kind and phase, but case 1 thigh at 3 s and case 4 head at 25 s",
        cases(
            c1=case(True, stretch(bodies=THIGH, frames=(90, 100))),
            c4=case(True, stretch(bodies=HEAD, frames=(750, 760))),
        ),
        {"fixed": True},
        "REGRESSION",
    ),
    (
        "same kind, bodies and frames, case 4 gap 8 mm smaller",
        cases(
            c1=case(True, stretch(gap=0.020)),
            c4=case(True, stretch(gap=0.012)),
        ),
        {"fixed": True},
        "REGRESSION",
    ),
    (
        "same kind, bodies and frames, case 4 has a real contact and case 1 has none",
        cases(
            c1=case(True, stretch()),
            c4=case(True, stretch(real=True)),
        ),
        {"fixed": True},
        "REGRESSION",
    ),
    (
        "same kind, bodies and frames, case 4 gap 3 mm smaller",
        cases(
            c1=case(True, stretch(gap=0.020)),
            c4=case(True, stretch(gap=0.017)),
        ),
        {"fixed": True},
        "PASS",
    ),
    (
        "frames overlap by one frame",
        cases(
            c1=case(True, stretch(frames=(100, 110))),
            c4=case(True, stretch(frames=(110, 130))),
        ),
        {"fixed": True},
        "PASS",
    ),
    (
        "frames do not overlap",
        cases(
            c1=case(True, stretch(frames=(100, 110))),
            c4=case(True, stretch(frames=(111, 130))),
        ),
        {"fixed": True},
        "REGRESSION",
    ),
]


@pytest.mark.parametrize(
    "cs, fix, expected", [v[1:] for v in VERDICTS], ids=[v[0] for v in VERDICTS]
)
def test_verdict(cs: dict[str, dict[str, Any]], fix: dict[str, Any], expected: str) -> None:
    assert verdict(cs, fix) == expected


def test_known_needs_the_same_phase_outside_play() -> None:
    hold, settle = stretch(**HOLD), stretch(phase="settle", frames=(-1, -1))
    assert known(hold, [hold])
    assert not known(hold, [settle])
    assert not known(stretch(), [hold])  # a play stretch is not a hold stretch


def test_smallest_margin_comes_from_the_clearance_result() -> None:
    assert smallest_margin({"clearance_overestimate_m": 0.044}) == pytest.approx(0.054)
    assert smallest_margin({"clearance_overestimate_m": 0.016}) == pytest.approx(0.05)


N_HOLD, N_PLAY, N_RET, N_END = 5, 10, 5, 5


def fake_run(tag: str) -> dict[str, NDArray[Any]]:
    phase = np.array(["hold"] * N_HOLD + ["play"] * N_PLAY + ["ret"] * N_RET + ["planner"] * N_END)
    n = len(phase)
    return {
        "phase": phase,
        "session_phase": phase,
        "cursor": np.where(phase == "play", np.arange(n) - N_HOLD, np.nan).astype(np.float64),
        "contacts200": np.array(["[]"] * (4 * n), dtype="<U200"),
        "qpos200": np.zeros((4 * n, 3)),
        "qpos": np.zeros((n, 3)),
        "fps": np.array(30.0),
        "tilt_deg": np.full(n, 2.0),
        "pelvis_z": np.full(n, 0.79),
        "sat": np.zeros((n, 29)),
        "warnings": np.array(0),
        "finger_err_max": np.array(0.0),
        "finger_err_free_max": np.array(0.0),
        "finger_speed_max": np.array(0.0),
        "tag": np.array(tag),
    }


class Cmd(NamedTuple):
    """What the stand-in `commanded` returns: the file, the window delay and the joints the blend
    enters from, as it was asked for them."""

    path: Path
    window_delay: int
    enter_joints: Any = None


def fake_standing(profile: Profile, *, model_dir: Path) -> NDArray[np.float64]:
    """Stand-in standing joints: one value per profile, so the test can see which one was used."""
    return np.full(
        29, 0.1 if profile.hand == "default" else 0.2 if profile.hand_pose == "fist" else 0.3
    )


class Lab:
    """Records what the runner hands to its parts; `script(hand, stem, margin)` gives the stretches."""

    def __init__(self) -> None:
        self.plays: list[tuple[str, str]] = []  # (hand pose of the profile, file stem)
        self.calls: list[dict[str, Any]] = []  # the same with the path and the window delay
        self.review: list[tuple[str, int, float]] = []
        self.not_fixed: Callable[[int], list[tuple[Stretch, str]]] = lambda k: []
        self.below_aim: Callable[[int], list[tuple[int, int, float]]] = lambda k: []
        self.fixes: list[dict[str, Any]] = []
        self.script: Callable[[str, str, float], list[Stretch]] = lambda hand, stem, m: []
        self.invalid: Callable[[str, str], bool] = lambda hand, stem: False
        self.doubt: Callable[[str, str], str | None] = lambda hand, stem: None
        self.step = 0.01

    def play(self, profile: Profile, c: Cmd, *, model_dir: Path) -> dict[str, NDArray[Any]]:
        hand = "default" if profile.hand == "default" else profile.hand_pose
        stem = "x" if c.path.name == "source.npz" else c.path.stem  # the snapshot of the dance "x"
        self.plays.append((hand, stem))
        self.calls.append(
            {
                "hand": hand,
                "path": c.path,
                "delay": c.window_delay,
                "profile": profile,
                "enter": c.enter_joints,
            }
        )
        run = fake_run(f"{hand}|{stem}")
        if self.invalid(hand, stem):
            run["warnings"] = np.array(1)
        return run

    def stretches(
        self,
        g: Any,
        run: dict[str, NDArray[Any]],
        robot: Any,
        *,
        margin: float,
        join_s: float = 0.1,
    ) -> list[Stretch]:
        hand, stem = str(run["tag"]).split("|")
        return self.script(hand, stem, margin)

    def unmeasured(
        self, g: Any, run: dict[str, NDArray[Any]], robot: Any, found: Any
    ) -> str | None:
        hand, stem = str(run["tag"]).split("|")
        return self.doubt(hand, stem)

    def fix_motion(
        self,
        src: Path,
        run: dict[str, NDArray[Any]],
        found: list[Stretch],
        robot: Any,
        *,
        margin: float,
        origin: Path | None = None,
        accept_margin: float | None = None,
        pull_back: bool = True,
    ) -> FixResult:
        self.fixes.append(
            {
                "src": src,
                "run": str(run["tag"]),
                "found": found,
                "margin": margin,
                "origin": origin,
                "accept_margin": accept_margin,
                "pull_back": pull_back,
            }
        )
        with np.load(src) as z:
            q = z["q"].astype(np.float64)
        if found:  # no stretch, no change
            q[:, 22:] += self.step
        with np.load(origin or src) as z:
            o = z["q"].astype(np.float64)
        total = float(np.abs(q[:, 22:] - o[:, 22:]).max())
        return FixResult(
            q=q,
            changed_frames=int((np.abs(q - o).max(axis=1) > 0).sum()),
            max_change_rad=total,
            max_change_joint="left_elbow" if total else "",
            review=self.review,
            peak_speed_before={},
            peak_speed_after={},
            not_fixed=self.not_fixed(len(self.fixes) - 1),
            touches_start_or_end=False,
            intervals=[],
            source_range=[],
            below_aim=self.below_aim(len(self.fixes) - 1),
        )


@pytest.fixture
def lab(monkeypatch: pytest.MonkeyPatch) -> Lab:
    lab = Lab()
    monkeypatch.setattr(
        mod,
        "commanded",
        lambda motion, *, window_delay=1, enter_joints=None: Cmd(
            motion, window_delay, enter_joints
        ),
    )
    monkeypatch.setattr(mod, "standing_joints", fake_standing)
    monkeypatch.setattr(
        mod, "DanceRobot", lambda profile: SimpleNamespace(profile=profile, body_names=[])
    )
    monkeypatch.setattr(mod, "gaps", lambda robot, q: None)
    monkeypatch.setattr(mod, "kind_min_gaps", lambda g, run: {})
    monkeypatch.setattr(mod, "stretches", lab.stretches)
    monkeypatch.setattr(mod, "unmeasured", lab.unmeasured)
    monkeypatch.setattr(mod, "fix_motion", lab.fix_motion)
    monkeypatch.setattr(mod, "model_hashes", lambda model_dir: HASHES)
    return lab


def motion_file(path: Path) -> Path:
    q = np.zeros((10, 36), np.float32)
    q[:, 3] = 1.0
    np.savez(path, q=q, fps=np.array(30.0), hand=np.array("open"))
    return path


def gate_files(tmp_path: Path, **over: Any) -> tuple[Path, Path]:
    fid = {
        "passed": True,
        "accepted": None,
        "min_margin_m": 0.043,
        "lag_s": 0.0,
        "knobs": common_knobs(DEFAULT_HAND),
        "hashes": HASHES,
    }
    clr = {
        "clearance_overestimate_m": 0.004,
        "near_m": mod.NEAR_M,
        "samples": 100,
        "kinds": {"right_hand-body": {"n": 100, "over_max_mm": 4.0}},
        "knobs": common_knobs(DEFAULT_HAND),
        "hashes": HASHES,
    }
    fid.update(over.get("fid", {}))
    f, c = tmp_path / "fidelity.json", tmp_path / "clearance.json"
    clr_over = over.get("clr", {})
    for doc, extra in ((fid, {}), (clr, clr_over)):
        doc.update(extra)
    for key in [k for k, v in fid.items() if isinstance(v, str) and v == "ABSENT"]:
        del fid[key]  # the value "ABSENT" removes a key
    f.write_text(json.dumps(fid))
    clr = {"fidelity_sha256": hashlib.sha256(f.read_bytes()).hexdigest(), **clr}
    for key in [k for k, v in clr.items() if isinstance(v, str) and v == "ABSENT"]:
        del clr[key]
    c.write_text(json.dumps(clr))
    return f, c


def run_dance(lab: Lab, tmp_path: Path, name: str = "x", **kw: Any) -> dict[str, Any]:
    f, c = gate_files(tmp_path, **kw.pop("gate", {}))
    out = tmp_path / "out"
    return check_dance(
        motion_file(tmp_path / f"{name}.npz"),
        out,
        fidelity=kw.pop("fidelity", f),
        clearance=kw.pop("clearance", c),
        margin=kw.pop("margin", None),
        model_dir=MD,
        video=False,
        play=lab.play,
        **kw,
    )


def fixed_after_two_rounds(hand: str, stem: str, margin: float) -> list[Stretch]:
    """Case 2 has a stretch; the file of round 0 still has one, round 1 (and the candidate) none."""
    if stem == "x" and hand != "default":
        return [stretch(gap=0.02)]
    if stem == "r0" and hand != "default":
        return [stretch(gap=0.025)]
    return []


def start_loop(lab: Lab, tmp_path: Path) -> tuple[Path, Path, dict[str, Any]]:
    src = motion_file(tmp_path / "x.npz")
    case2 = mod.run_case(
        src, DEX3, tmp_path / "case2", margin=0.03, model_dir=MD, video=False, play=lab.play
    )
    return src, tmp_path / "x_dex3.candidate.npz", case2


def test_each_round_fixes_the_previous_file_on_the_previous_run(lab: Lab, tmp_path: Path) -> None:
    lab.script = (
        lambda hand, stem, m: [stretch(gap=0.02)] if stem != "r2" and hand != "default" else []
    )
    src, cand, case2 = start_loop(lab, tmp_path)
    out = fix_until_clear(src, cand, tmp_path, case2, margin=0.03, model_dir=MD, play=lab.play)
    assert out["fixed"] is True and out["rounds"] == 3
    f = lab.fixes
    assert [x["src"].name for x in f] == ["x.npz", "r0.npz", "r1.npz"]
    assert [x["run"] for x in f] == ["fist|x", "fist|r0", "fist|r1"]
    assert all(x["origin"] == src for x in f)
    assert [x["margin"] for x in f] == pytest.approx([0.04, 0.04, 0.04])  # margin + over
    assert all(len(x["found"]) == 1 for x in f)
    assert cand.exists() and (tmp_path / "rounds" / "r2.npz").read_bytes() == cand.read_bytes()
    assert [r["stretches"] for r in out["per_round"]] == [1, 1, 0]
    assert out["per_round"][2]["max_change_rad"] == pytest.approx(0.03)  # against the original


def test_the_loop_judges_with_the_margin_and_solves_with_a_bigger_one(
    lab: Lab, tmp_path: Path
) -> None:
    seen: list[float] = []

    def script(hand: str, stem: str, margin: float) -> list[Stretch]:
        seen.append(margin)
        return [stretch()] if stem == "x" else []

    lab.script = script
    src, cand, case2 = start_loop(lab, tmp_path)
    seen.clear()
    fix_until_clear(src, cand, tmp_path, case2, margin=0.03, model_dir=MD, over=0.02, play=lab.play)
    assert seen == pytest.approx([0.05, 0.03])  # case 2 at 0.05 for the solve, r0 judged at 0.03


def test_a_round_without_progress_ends_the_loop(lab: Lab, tmp_path: Path) -> None:
    lab.script = lambda hand, stem, m: [stretch()] if hand != "default" else []
    lab.step = 0.0  # the fixer changes nothing
    src, cand, case2 = start_loop(lab, tmp_path)
    out = fix_until_clear(src, cand, tmp_path, case2, margin=0.03, model_dir=MD, play=lab.play)
    assert out["fixed"] is False and out["rounds"] < 8


def test_the_loop_stops_after_the_given_rounds(lab: Lab, tmp_path: Path) -> None:
    lab.script = lambda hand, stem, m: [stretch()] if hand != "default" else []
    src, cand, case2 = start_loop(lab, tmp_path)
    out = fix_until_clear(
        src, cand, tmp_path, case2, margin=0.03, model_dir=MD, rounds=3, play=lab.play
    )
    assert out["fixed"] is False and out["rounds"] == 3 and len(out["per_round"]) == 3


def test_an_already_clear_motion_is_fixed_in_round_zero(lab: Lab, tmp_path: Path) -> None:
    src, cand, case2 = start_loop(lab, tmp_path)
    out = fix_until_clear(src, cand, tmp_path, case2, margin=0.03, model_dir=MD, play=lab.play)
    assert out["fixed"] is True and out["rounds"] == 1 and out["max_change_rad"] == 0.0


def test_a_fall_ends_the_loop(lab: Lab, tmp_path: Path) -> None:
    lab.script = lambda hand, stem, m: [stretch()] if hand != "default" else []
    lab.invalid = lambda hand, stem: stem == "r0"
    src, cand, case2 = start_loop(lab, tmp_path)
    out = fix_until_clear(src, cand, tmp_path, case2, margin=0.03, model_dir=MD, play=lab.play)
    assert out["fixed"] is False and out["rounds"] == 1


def test_pass_renames_the_candidate(lab: Lab, tmp_path: Path) -> None:
    lab.script = fixed_after_two_rounds
    result = run_dance(lab, tmp_path)
    out = tmp_path / "out"
    assert result["verdict"] == "PASS"
    assert (out / "x_dex3.npz").exists() and not (out / "x_dex3.candidate.npz").exists()
    v = json.loads((out / "verdict.json").read_text())
    assert v["verdict"] == "PASS" and v["margin"] == pytest.approx(0.05)
    assert v["window_delay"] == 1 and v["knobs"] == common_knobs(DEX3) and v["hashes"] == HASHES
    assert (out / "report.md").exists() and (out / "report.json").exists()
    json.loads((out / "report.json").read_text())  # plain JSON: no arrays, no dataclasses


@pytest.mark.parametrize("bad", ["NOT_FIXED", "INVALID", "REGRESSION"])
def test_no_final_file_without_pass(lab: Lab, tmp_path: Path, bad: str) -> None:
    if bad == "NOT_FIXED":
        lab.script = lambda hand, stem, m: [stretch()] if hand != "default" else []
    elif bad == "INVALID":
        lab.script = fixed_after_two_rounds
        lab.invalid = lambda hand, stem: hand == "default" and stem != "x"  # case 4 only
    else:
        lab.script = lambda hand, stem, m: (
            [stretch()]
            if (hand != "default" and stem == "x") or (hand == "default" and stem != "x")
            else []
        )
    assert run_dance(lab, tmp_path)["verdict"] == bad
    out = tmp_path / "out"
    assert not (out / "x_dex3.npz").exists()
    assert (out / "x_dex3.candidate.npz").exists()
    assert json.loads((out / "verdict.json").read_text())["verdict"] == bad


def test_an_old_pass_file_does_not_survive_a_failed_rerun(lab: Lab, tmp_path: Path) -> None:
    lab.script = fixed_after_two_rounds
    assert run_dance(lab, tmp_path)["verdict"] == "PASS"
    old = (tmp_path / "out" / "x_dex3.npz").read_bytes()
    lab.script = lambda hand, stem, m: [stretch()] if hand != "default" else []
    assert run_dance(lab, tmp_path)["verdict"] == "NOT_FIXED"
    out = tmp_path / "out"
    assert not (out / "x_dex3.npz").exists()
    assert (out / "x_dex3.previous.npz").read_bytes() == old
    assert json.loads((out / "verdict.json").read_text())["verdict"] == "NOT_FIXED"


def test_fidelity_must_match_this_run(lab: Lab, tmp_path: Path) -> None:
    bad_knobs = {**common_knobs(DEFAULT_HAND), "kp_scale": 0.9}
    with pytest.raises(ValueError, match="knobs"):
        run_dance(lab, tmp_path, gate={"fid": {"knobs": bad_knobs}})
    with pytest.raises(RefusedError, match="hashes"):
        run_dance(lab, tmp_path, gate={"fid": {"hashes": {**HASHES, "model_encoder.onnx": "cc"}}})
    with pytest.raises(RefusedError, match="knobs"):  # the clearance result is held to the same
        run_dance(lab, tmp_path, gate={"clr": {"knobs": bad_knobs}})
    assert not lab.plays  # refused before any physics
    lab.script = fixed_after_two_rounds
    assert run_dance(lab, tmp_path)["verdict"] == "PASS"


def test_fidelity_is_required(lab: Lab, tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="fidelity"):
        run_dance(lab, tmp_path, fidelity=tmp_path / "missing.json")
    with pytest.raises(RefusedError, match="passed"):
        run_dance(lab, tmp_path, gate={"fid": {"passed": False}})
    assert not lab.plays
    lab.script = fixed_after_two_rounds
    out = run_dance(lab, tmp_path, gate={"fid": {"passed": False, "accepted": "user, 2026-12-17"}})
    assert out["verdict"] == "PASS"


def test_margin_default_comes_from_the_clearance_result(lab: Lab, tmp_path: Path) -> None:
    lab.script = fixed_after_two_rounds
    r = run_dance(lab, tmp_path, gate={"clr": {"clearance_overestimate_m": 0.044}})
    assert r["margin"] == pytest.approx(0.054)
    r = run_dance(lab, tmp_path, gate={"clr": {"clearance_overestimate_m": 0.004}})
    assert r["margin"] == pytest.approx(0.05)
    assert r["fidelity_min_margin_m"] == pytest.approx(0.043)  # for information only


def test_a_margin_below_the_clearance_minimum_is_refused(lab: Lab, tmp_path: Path) -> None:
    gate = {"clr": {"clearance_overestimate_m": 0.044}}  # the smallest margin is 0.054
    with pytest.raises(RefusedError, match="margin"):
        run_dance(lab, tmp_path, margin=0.05, gate=gate)
    lab.script = fixed_after_two_rounds
    assert run_dance(lab, tmp_path, margin=0.054, gate=gate)["margin"] == pytest.approx(0.054)


def test_the_fidelity_min_margin_does_not_bind(lab: Lab, tmp_path: Path) -> None:
    lab.script = fixed_after_two_rounds  # fidelity says 0.08, clearance allows 0.05
    r = run_dance(lab, tmp_path, margin=0.055, gate={"fid": {"min_margin_m": 0.08}})
    assert r["margin"] == pytest.approx(0.055)


def test_exit_codes(lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("GEAR_SONIC_MODEL_DIR", str(MD))
    f, c = gate_files(tmp_path)
    motion = motion_file(tmp_path / "x.npz")
    monkeypatch.setattr(mod, "play", lab.play)

    def cli(*extra: str) -> int:
        return main(
            [
                "--motion",
                str(motion),
                "--out",
                str(tmp_path / "o"),
                "--fidelity",
                str(f),
                "--clearance",
                str(c),
                "--no-video",
                *extra,
            ]
        )

    lab.script = fixed_after_two_rounds
    assert cli() == 0
    lab.script = lambda hand, stem, m: [stretch()] if hand != "default" else []
    assert cli() == 2
    lab.script = fixed_after_two_rounds
    lab.invalid = lambda hand, stem: hand == "default"
    assert cli() == 3
    lab.invalid = lambda hand, stem: False
    lab.script = lambda hand, stem, m: fixed_after_two_rounds(hand, stem, m) + (
        [stretch()] if hand == "default" and stem != "x" else []
    )
    assert cli() == 4
    assert cli("--margin", "0.03") == 5  # below the smallest allowed margin
    f.unlink()
    assert cli() == 5  # no fidelity result


def test_comparison_runs_make_the_two_tables(lab: Lab, tmp_path: Path) -> None:
    def script(hand: str, stem: str, margin: float) -> list[Stretch]:
        tip = stretch(bodies=("right_hand_index_1_link", "torso_link"), frames=(300, 310))
        if stem != "x" or hand == "default":
            return []
        return [stretch(), tip] if hand == "fist" else [stretch(), stretch(bodies=HEAD)]

    lab.script = script
    result = run_dance(lab, tmp_path, compare=True)
    out = tmp_path / "out"
    assert (out / "case2-open" / "run.npz").exists() and (out / "case2-delay2" / "run.npz").exists()
    assert ("open", "x") in lab.plays
    text = report("x", result)
    assert "fist against open hand" in text and "window delay 1 against 2" in text
    assert "only in fist" in text and "only in open" in text


def fake_result(verdict_: str = "PASS", review: list[Any] | None = None) -> dict[str, Any]:
    def c(n: int, gap: float | None, real: bool = False, *found: Stretch) -> dict[str, Any]:
        return {
            "valid": True,
            "fell": False,
            "hand_stretches": len(found),
            "idle_stretches": 0,
            "min_gap_m": gap,
            "real_contact": real,
            "max_sat": 0.12 * n,
            "stretches": list(found),
            "fps": 30.0,
            "kind_min_gap_m": {"right_hand-body": 0.041},
        }

    return {
        "verdict": verdict_,
        "margin": 0.03,
        "smallest_margin": 0.03,
        "fidelity_min_margin_m": 0.043,
        "clearance_overestimate_m": 0.016,
        "window_delay": 1,
        "cases": {
            "1": c(1, 0.041),
            "2": c(2, -0.006, True, stretch(real=True, gap=-0.006)),
            "3": c(3, None),
            "4": c(1, None),
        },
        "fix": {
            "fixed": True,
            "rounds": 2,
            "per_round": [
                {
                    "round": 0,
                    "stretches": 3,
                    "real_contacts": 1,
                    "min_gap_m": 0.007,
                    "max_change_rad": 0.12,
                    "not_fixed": [],
                },
                {
                    "round": 1,
                    "stretches": 0,
                    "real_contacts": 0,
                    "min_gap_m": None,
                    "max_change_rad": 0.19,
                    "not_fixed": [],
                },
            ],
            "changed_frames": 212,
            "n_frames": 1017,
            "max_change_rad": 0.19,
            "max_change_joint": "left_elbow",
            "max_change_frame": 300,
            "fps": 30.0,
            "review": review or [],
            "peak_speed_before": {"left_elbow": 3.1},
            "peak_speed_after": {"left_elbow": 3.4},
            "not_fixed": [],
            "below_aim": [],
        },
    }


def test_report_layout() -> None:
    text = report("bad_hit", fake_result())
    assert "1 original/default" in text and "4 fixed/default" in text
    assert "verdict: PASS" in text and "margin:" in text and "frames changed:" in text
    assert "left_elbow" in text and "0.19" in text
    assert "playback speed 1.0" in text  # the fixed motion is checked at speed 1.0 only
    assert "0.043" in text  # the fidelity minimum, for information
    # a row per round: round, stretches left, real contacts, smallest gap, largest change
    assert "| 0 | 3 | 1 | 7.0 | 0.120 |" in text
    assert "right_hand-body" in text and "41.0" in text  # smallest gap per hand kind


def test_report_lists_changes_above_review_level() -> None:
    text = report("x", fake_result(review=[("right_elbow", 412, 0.41)]))
    line = next(x for x in text.splitlines() if "right_elbow" in x and "video" in x.lower())
    assert "0.41" in line and "13.73" in line  # 412 / 30 fps
    assert "not recorded" in line  # a result without the video time

    result = fake_result(review=[("right_elbow", 412, 0.41)])
    result["fix"]["review_video_s"] = [15.9]
    line = next(x for x in report("x", result).splitlines() if "right_elbow" in x)
    assert "video of case 3 at 15.90 s" in line and "13.73 s of the dance" in line


def test_the_review_list_gives_the_position_in_the_video_of_case_3(
    lab: Lab, tmp_path: Path
) -> None:
    lab.script = fixed_after_two_rounds
    lab.review = [("right_elbow", 4, 0.41), ("left_elbow", 10_000, 0.5)]
    result = run_dance(lab, tmp_path)
    # frame 4 at 30 fps is cursor 6.67: the first play tick with cursor 7, after the hold
    assert result["fix"]["review_video_s"] == [(N_HOLD + 7) / 50, None]
    line = next(
        x for x in (tmp_path / "out" / "report.md").read_text().splitlines() if "right_elbow" in x
    )
    assert f"{(N_HOLD + 7) / 50:.2f} s" in line and "0.13 s of the dance" in line


@pytest.fixture(scope="module")
def robots() -> tuple[DanceRobot, DanceRobot]:
    return DanceRobot(DEFAULT_HAND), DanceRobot(DEX3)


def synthetic_clearance(
    robot: DanceRobot, offset: float
) -> tuple[
    dict[str, NDArray[Any]], NDArray[np.float64], tuple[NDArray[np.float64], NDArray[np.float64]]
]:
    """A run that holds one pose (right arm near the torso); the states differ by `offset` rad."""
    q = np.zeros(29)
    q[22], q[23], q[25] = -1.0, 1.2, 2.2  # 22 mm from the torso (see test_sonic_dance_contacts)
    n = 40
    run = fake_run("")
    run["phase"] = np.array(["play"] * n + ["planner"] * 5)
    run["cursor"] = np.where(run["phase"] == "play", np.arange(n + 5), np.nan).astype(np.float64)
    pose = np.array(robot.m.qpos0)
    pose[robot.qadr] = q
    run["qpos200"] = np.tile(pose, (4 * (n + 5), 1))
    wall = np.asarray(1.8e9 + np.arange(n + 5) * 0.02, np.float64)
    q_m = np.tile(q, (80, 1))
    q_m[:, 25] += offset
    return run, wall, (1.8e9 + np.linspace(0.1, 0.7, 80), q_m)


@needs_scene
def test_clearance_of_a_known_offset(robots: tuple[DanceRobot, DanceRobot]) -> None:
    robot, dex = robots
    for offset in (0.0, 0.12):
        run, wall, states = synthetic_clearance(robot, offset)
        got = clearance(run, wall, states, robot, dex)

        def gap_of(q: NDArray[np.float64]) -> float:
            pose = np.array(dex.d.qpos)
            pose[dex.qadr] = q
            for side, adr in dex.finger_qadr.items():
                pose[adr] = hand_target(DEX3, side)
            g = gaps(dex, pose[None])
            return float(g.dist[0, KINDS.index("right_hand-body")])

        base = np.zeros(29)
        base[22], base[23], base[25] = -1.0, 1.2, 2.2
        moved = base.copy()
        moved[25] += offset
        expected = max(gap_of(base) - gap_of(moved), 0.0)
        assert got["clearance_overestimate_m"] == pytest.approx(expected, abs=1e-3)
        if offset == 0.0:
            assert got["clearance_overestimate_m"] == 0.0
        else:
            assert expected > 0.003  # the offset really moves the hand


@needs_scene
@pytest.mark.skipif(os.environ.get("MUJOCO_GL") != "egl", reason="needs MUJOCO_GL=egl")
def test_render_writes_a_video(tmp_path: Path, robots: tuple[DanceRobot, DanceRobot]) -> None:
    _, dex = robots
    qpos = np.tile(np.array(dex.d.qpos), (6, 1))
    marks = np.zeros((6, 2), bool)
    marks[2:4, 1] = True
    out = tmp_path / "v.mp4"
    mod.render(dex, qpos, out, marks, [["phase play"]] * 6)
    assert out.stat().st_size > 1000


def not_clear_hands(hand: str, stem: str, margin: float) -> list[Stretch]:
    return [stretch()] if hand != "default" else []


def test_an_invalid_round_without_stretches_is_not_a_clear_round(lab: Lab, tmp_path: Path) -> None:
    lab.script = lambda hand, stem, m: [stretch()] if stem == "x" and hand != "default" else []
    lab.invalid = lambda hand, stem: stem == "r0"  # solver warning, no stretch left
    src, cand, case2 = start_loop(lab, tmp_path)
    out = fix_until_clear(src, cand, tmp_path, case2, margin=0.03, model_dir=MD, play=lab.play)
    assert out["fixed"] is False and out["rounds"] == 1 and out["per_round"][0]["valid"] is False
    # through check_dance: the replay of the candidate is valid and clear, the verdict stays INVALID
    (tmp_path / "d").mkdir()
    result = run_dance(lab, tmp_path / "d")
    assert result["verdict"] == "INVALID"
    out_dir = tmp_path / "d" / "out"
    assert not (out_dir / "x_dex3.npz").exists()
    assert json.loads((out_dir / "verdict.json").read_text())["verdict"] == "INVALID"


def test_a_refused_rerun_retires_the_old_pass(lab: Lab, tmp_path: Path) -> None:
    lab.script = fixed_after_two_rounds
    assert run_dance(lab, tmp_path)["verdict"] == "PASS"
    out = tmp_path / "out"
    old = (out / "x_dex3.npz").read_bytes()
    with pytest.raises(RefusedError):
        run_dance(lab, tmp_path, margin=0.001)
    assert not (out / "x_dex3.npz").exists() and not (out / "x_dex3.candidate.npz").exists()
    assert (out / "x_dex3.previous.npz").read_bytes() == old
    v = json.loads((out / "verdict.json").read_text())
    assert v["verdict"] == "REFUSED" and "margin" in v["reason"]
    assert not (out / "report.md").exists() and not (out / "report.json").exists()


RUN_SH = Path(__file__).resolve().parents[4] / "docs/artifacts/g1_dex3_dance_check_20261216/run.sh"
FAKE_PY = """#!/usr/bin/env bash
# a stand-in python: the exit code of each run comes from FAKE_CODES ("name=code ...", by out dir
# name; "clearance" for the clearance step); FAKE_LIE names runs whose verdict.json says PASS anyway;
# FAKE_BAD ("name:kind ...") damages the verdict.json of a run: truncated, nested, wrongdance,
# wronghash (64 hex characters), nofile (the named motion file is missing), wrongname (the PASS
# names another file, with that file's hash). "-c" runs the real
# python (the verdict check of run.sh).
[ "$1" = "-c" ] && exec python3 "$@"
[ -n "$FAKE_LOG" ] && echo call >> "$FAKE_LOG"
out=""
motion=""
name=""
for a in "$@"; do [ "$a" = "clearance" ] && name=clearance; done
while [ $# -gt 0 ]; do
  [ "$1" = "--out" ] && out=$2
  [ "$1" = "--motion" ] && motion=$(basename "$2" .npz)
  shift
done
[ "$name" = clearance ] || name=$(basename "$out")
code=0
for kv in $FAKE_CODES; do [ "${kv%%=*}" = "$name" ] && code=${kv#*=}; done
[ "$name" = clearance ] && exit "$code"
mkdir -p "$out"
if [ "$code" -le 4 ]; then
  echo "fresh $name" > "$out/report.md"; echo '{}' > "$out/report.json"
  case $code in 0) v=PASS ;; 2) v=NOT_FIXED ;; 3) v=INVALID ;; 4) v=REGRESSION ;; esac
  for l in $FAKE_LIE; do [ "$l" = "$name" ] && v=PASS; done
  echo "approved motion" > "$out/${motion}_dex3.npz"
  sha=$(sha256sum "$out/${motion}_dex3.npz" | cut -d' ' -f1)
  dance=$motion
  doc="{\\"verdict\\": \\"$v\\", \\"dance\\": \\"$dance\\", \\"file\\": \\"${motion}_dex3.npz\\", \\"sha256\\": \\"$sha\\"}"
  for kv in $FAKE_BAD; do
    [ "${kv%%:*}" = "$name" ] || continue
    case ${kv#*:} in
      truncated) doc="{\\"verdict\\": \\"$v\\"" ;;
      nested) doc="{\\"verdict\\": \\"ERROR\\", \\"dance\\": \\"$dance\\", \\"other\\": $doc}" ;;
      wrongdance) doc="{\\"verdict\\": \\"$v\\", \\"dance\\": \\"another\\", \\"file\\": \\"${motion}_dex3.npz\\", \\"sha256\\": \\"$sha\\"}" ;;
      wronghash) doc="{\\"verdict\\": \\"$v\\", \\"dance\\": \\"$dance\\", \\"file\\": \\"${motion}_dex3.npz\\", \\"sha256\\": \\"0000000000000000000000000000000000000000000000000000000000000000\\"}" ;;
      nofile) rm "$out/${motion}_dex3.npz" ;;
      wrongname)
        cp "$out/${motion}_dex3.npz" "$out/${motion}_other.npz"
        doc="{\\"verdict\\": \\"$v\\", \\"dance\\": \\"$dance\\", \\"file\\": \\"${motion}_other.npz\\", \\"sha256\\": \\"$sha\\"}" ;;
    esac
  done
  echo "$doc" > "$out/verdict.json"
fi
exit "$code"
"""


def run_sh(
    tmp_path: Path,
    codes: str,
    stale: bool = True,
    base: str = "",
    clearance: bool = True,
    lie: str = "",
    bad: str = "",
    args: tuple[str, ...] = (),
    extra_env: dict[str, str] | None = None,
) -> subprocess.CompletedProcess[str]:
    root = tmp_path / base if base else tmp_path
    root.mkdir(exist_ok=True)
    fake = root / "fakepy"
    fake.write_text(FAKE_PY)
    fake.chmod(0o755)
    art, out = root / "art", root / "out"
    art.mkdir(exist_ok=True)
    if clearance:
        (art / "clearance.json").write_text("{}")
    (art / "fidelity.json").write_text("{}")
    if stale:
        for d in ("bad_hit", "catch_long", "wave_x3"):
            for dirpath in (out / d, art / d):
                dirpath.mkdir(parents=True, exist_ok=True)
                (dirpath / "report.md").write_text("stale PASS")
                (dirpath / "report.json").write_text("stale")
                if dirpath == out / d:
                    (dirpath / "verdict.json").write_text("stale verdict")
    env = {
        **os.environ,
        "PY": str(fake),
        "OUT": str(out),
        "ART": str(art),
        "FAKE_CODES": codes,
        "FAKE_LIE": lie,
        "FAKE_BAD": bad,
        "FAKE_LOG": str(root / "calls.log"),
        **(extra_env or {}),
    }
    return subprocess.run(["bash", str(RUN_SH), *args], env=env, capture_output=True, text=True)


def test_run_sh_all_verdicts_are_results(tmp_path: Path) -> None:
    r = run_sh(tmp_path, "bad_hit=0 catch_long=2 wave_x3=3")
    assert r.returncode == 0, r.stdout + r.stderr
    for d in ("bad_hit", "catch_long", "wave_x3"):
        assert (tmp_path / "art" / d / "report.md").read_text() == f"fresh {d}\n"
    assert all(d in r.stdout for d in ("bad_hit", "catch_long", "wave_x3"))


@pytest.mark.parametrize("code", [1, 5, 137])
def test_run_sh_a_failed_run_publishes_no_report_and_fails(tmp_path: Path, code: int) -> None:
    r = run_sh(tmp_path, f"bad_hit=0 catch_long={code} wave_x3=0")
    assert r.returncode != 0
    art = tmp_path / "art"
    assert not (art / "catch_long" / "report.md").exists()  # not the stale one either
    assert (art / "bad_hit" / "report.md").read_text() == "fresh bad_hit\n"
    assert "catch_long" in r.stdout and str(code) in r.stdout


def test_run_sh_a_failed_copy_fails(tmp_path: Path) -> None:
    run_sh(tmp_path, "bad_hit=0 catch_long=0 wave_x3=0")  # makes the directories
    shutil.rmtree(tmp_path / "art" / "wave_x3")
    (tmp_path / "art" / "wave_x3").write_text("a file where the directory should be")
    r = run_sh(tmp_path, "bad_hit=0 catch_long=0 wave_x3=0", stale=False)
    assert r.returncode == 1 and "wave_x3" in r.stdout


@pytest.mark.parametrize(
    "profiles",
    [
        (DEFAULT_HAND, DEX3_OPEN),
        (DEX3, DEX3),
        (DEFAULT_HAND, DEFAULT_HAND),
        (DEX3_OPEN, DEX3),
    ],
    ids=["open hand second", "dex3 first", "default second", "open first"],
)
def test_the_runner_needs_a_default_hand_and_a_dex3_fist(
    lab: Lab, tmp_path: Path, profiles: tuple[Profile, Profile]
) -> None:
    with pytest.raises(RefusedError, match="profile"):
        run_dance(lab, tmp_path, profiles=profiles)
    assert not lab.plays
    assert not (tmp_path / "out" / "x_dex3.npz").exists()


def test_the_profiles_are_recorded(lab: Lab, tmp_path: Path) -> None:
    lab.script = fixed_after_two_rounds
    run_dance(lab, tmp_path)
    for name in ("verdict.json", "report.json"):
        doc = json.loads((tmp_path / "out" / name).read_text())
        assert [p["hand"] for p in doc["profiles"]] == ["default", "dex3"]
        assert doc["profiles"][1]["hand_pose"] == "fist"
        assert doc["profiles"][1]["hand_mass_kg"] == pytest.approx(0.71)


def test_an_exception_leaves_an_error_record_and_no_final_file(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    lab.script = fixed_after_two_rounds
    assert run_dance(lab, tmp_path)["verdict"] == "PASS"

    def boom(*a: Any, **k: Any) -> FixResult:
        raise RuntimeError("fixer exploded")

    monkeypatch.setattr(mod, "fix_motion", boom)
    with pytest.raises(RuntimeError, match="exploded"):
        run_dance(lab, tmp_path)
    out = tmp_path / "out"
    v = json.loads((out / "verdict.json").read_text())
    assert v["verdict"] == "ERROR" and "fixer exploded" in v["reason"]
    assert not (out / "x_dex3.npz").exists() and not (out / "report.md").exists()


def test_the_final_file_is_the_last_step(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    lab.script = fixed_after_two_rounds

    def boom(dance: str, result: Any) -> str:
        raise RuntimeError("report failed")

    monkeypatch.setattr(mod, "report", boom)
    with pytest.raises(RuntimeError, match="report failed"):
        run_dance(lab, tmp_path)
    out = tmp_path / "out"
    assert not (out / "x_dex3.npz").exists()
    assert json.loads((out / "verdict.json").read_text())["verdict"] == "ERROR"


@pytest.mark.parametrize("min_margin", ["ABSENT", None, "n/a"])
def test_a_fidelity_result_without_a_min_margin_still_reports(
    lab: Lab, tmp_path: Path, min_margin: Any
) -> None:
    lab.script = fixed_after_two_rounds
    result = run_dance(lab, tmp_path, gate={"fid": {"min_margin_m": min_margin}})
    assert result["verdict"] == "PASS"
    assert "not recorded" in (tmp_path / "out" / "report.md").read_text()
    assert (tmp_path / "out" / "x_dex3.npz").exists()


def test_an_invalid_run_is_not_searched_for_stretches(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    def stretches_of(
        g: Any, run: dict[str, NDArray[Any]], robot: Any, *, margin: float, join_s: float = 0.1
    ) -> list[Stretch]:
        if not np.isfinite(run["cursor"][run["phase"] == "play"]).all():
            raise ValueError("cannot convert a non-finite cursor to a frame")  # as contacts does
        return []

    monkeypatch.setattr(mod, "stretches", stretches_of)

    def nan_play(profile: Profile, c: Cmd, *, model_dir: Path) -> dict[str, NDArray[Any]]:
        run = lab.play(profile, c, model_dir=model_dir)
        if profile.hand == "default":
            run["cursor"][N_HOLD + 2] = np.nan
        return run

    f, c = gate_files(tmp_path)
    result = check_dance(
        motion_file(tmp_path / "x.npz"),
        tmp_path / "out",
        fidelity=f,
        clearance=c,
        margin=None,
        model_dir=MD,
        video=False,
        play=nan_play,
    )
    assert result["verdict"] == "INVALID"


@pytest.mark.parametrize(
    "gate, margin, match",
    [
        ({"fid": {"passed": "false"}}, None, "passed"),
        ({"fid": {"passed": 1}}, None, "passed"),
        ({"fid": {"passed": False, "accepted": ""}}, None, "passed"),
        ({"fid": {"passed": False, "accepted": 7}}, None, "passed"),
        ({"fid": {"passed": False, "accepted": "false"}}, None, "passed"),
        ({"fid": {"passed": False, "accepted": "no"}}, None, "passed"),
        ({"fid": {"passed": False, "accepted": " "}}, None, "passed"),
        ({"fid": {"passed": False, "accepted": True}}, None, "passed"),
        ({"fid": {"passed": False, "accepted": "user 2026-12-17"}}, None, "passed"),
        ({"fid": {"passed": False, "accepted": "user, 2026-12-17 and more"}}, None, "passed"),
        ({"clr": {"clearance_overestimate_m": float("nan")}}, None, "clearance"),
        ({"clr": {"clearance_overestimate_m": -0.01}}, None, "clearance"),
        ({"clr": {"clearance_overestimate_m": "0.01"}}, None, "clearance"),
        ({}, float("nan"), "margin"),
        ({}, 0.095, "margin"),  # margin + over reaches the range of the distance check
        ({}, 0.09, "margin"),  # 0.09 + 0.01 is 0.09999999999999999 in floating point
    ],
)
def test_malformed_gate_values_are_refusals(
    lab: Lab, tmp_path: Path, gate: dict[str, Any], margin: float | None, match: str
) -> None:
    with pytest.raises(RefusedError, match=match):
        run_dance(lab, tmp_path, margin=margin, gate=gate)
    assert not lab.plays


def test_unparseable_gate_files_are_refusals(lab: Lab, tmp_path: Path) -> None:
    motion = motion_file(tmp_path / "x.npz")

    def go(f: Path, c: Path) -> None:
        check_dance(
            motion, tmp_path / "o", fidelity=f, clearance=c, margin=None, model_dir=MD,
            video=False, play=lab.play,
        )  # fmt: skip

    f, c = gate_files(tmp_path)
    f.write_text("{not json")
    with pytest.raises(RefusedError, match="fidelity"):
        go(f, c)
    f, c = gate_files(tmp_path)
    c.write_text("[1, 2]")
    with pytest.raises(RefusedError, match="clearance"):
        go(f, c)
    assert not lab.plays


def test_smallest_margin_refuses_a_non_finite_overestimate() -> None:
    with pytest.raises(RefusedError):
        smallest_margin({"clearance_overestimate_m": float("nan")})


def test_contact_labels_keep_same_side_hip_and_drop_the_hand_itself() -> None:
    run = fake_run("")
    contacts = np.array(["[]"] * len(run["contacts200"]), dtype="<U400")
    contacts[4 * (N_HOLD + 1)] = json.dumps(
        [
            ["left_hand_thumb_2_link", "left_hip_pitch_link"],  # a real contact: shown
            ["left_hand_index_1_link", "left_wrist_yaw_link"],  # inside one hand: not shown
            ["left_wrist_yaw_link", "right_wrist_yaw_link"],  # hand against hand: shown
            ["torso_link", "pelvis"],  # no hand: not shown
        ]
    )
    run["contacts200"] = contacts
    _, lines = mod._marks_and_lines(run, [])
    text = "\n".join(lines[N_HOLD + 1])
    assert "left_hand_thumb_2 - left_hip_pitch" in text
    assert "left_wrist_yaw - right_wrist_yaw" in text
    assert "left_hand_index_1" not in text and "torso" not in text


def test_the_smallest_gap_is_the_measured_minimum_not_the_stretch_minimum(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(
        mod, "kind_min_gaps", lambda g, run: {"right_hand-body": 0.034, "left_hand-body": 0.05}
    )
    lab.script = (
        lambda hand, stem, m: [stretch(gap=0.02)] if stem == "x" and hand != "default" else []
    )
    src, cand, case2 = start_loop(lab, tmp_path)
    assert case2["min_gap_m"] == pytest.approx(0.034)  # with a stretch at 20 mm: the gap array wins
    out = fix_until_clear(src, cand, tmp_path, case2, margin=0.03, model_dir=MD, play=lab.play)
    assert out["fixed"] is True
    assert out["per_round"][-1]["stretches"] == 0
    assert out["per_round"][-1]["min_gap_m"] == pytest.approx(0.034)  # clear, but not "none"


def test_the_comparison_shows_both_intervals(lab: Lab, tmp_path: Path) -> None:
    def script(hand: str, stem: str, margin: float) -> list[Stretch]:
        if stem != "x" or hand == "default":
            return []
        return [stretch(frames=(100, 120))] if hand == "fist" else [stretch(frames=(110, 140))]

    lab.script = script
    text = report("x", run_dance(lab, tmp_path, compare=True))
    row = next(x for x in text.splitlines() if "3.33-4.00 s" in x and "both" in x)
    assert "3.67-4.67 s" in row and "| both |" in row  # fist 100-120 at 30 fps, open 110-140


def test_idle_stretches_are_listed_with_their_details() -> None:
    result = fake_result()
    result["cases"]["2"]["stretches"].append(stretch(**{**HIP, "gap": 0.0123}))
    text = report("x", result)
    line = next(x for x in text.splitlines() if "idle" in x and "pelvis" in x)
    assert "12.3" in line and "right_hand-hip" in line


def test_the_report_has_the_fidelity_gate_line() -> None:
    result = fake_result()
    result["fidelity"] = {
        "passed": True,
        "accepted": None,
        "cmd": "badhit_test_cmd.npz",
        "fingertip_path_rms_m": {"left": 0.0113, "right": 0.0109},
        "fingertip_path_p99_m": {"left": 0.0330, "right": 0.0321},
        "fingertip_path_max_m": {"left": 0.0563, "right": 0.0438},
    }
    text = report("bad_hit", result)
    line = next(x for x in text.splitlines() if x.startswith("fidelity gate"))
    assert "11.3" in line and "33.0" in line and "56.3" in line and "PASS" in line


@pytest.mark.parametrize("fps", [30.0, 50.0])
def test_report_times_use_the_frame_rate_of_the_dance(fps: float) -> None:
    result = fake_result(review=[("right_elbow", 412, 0.41)])
    for c in result["cases"].values():
        c["fps"] = fps
    result["fix"]["fps"] = fps
    result["cases"]["2"]["stretches"] = [stretch(frames=(300, 350))]
    text = report("x", result)
    assert f"{412 / fps:.2f} s" in text and f"{300 / fps:.2f}-{350 / fps:.2f} s" in text


def test_known_needs_the_same_kind() -> None:
    other = stretch(kind="left_hand-body", bodies=("right_wrist_yaw_link", "torso_link"))
    assert not known(stretch(), [other])


def test_known_needs_the_same_two_bodies() -> None:
    assert not known(stretch(bodies=HEAD), [stretch(bodies=THIGH)])  # same kind, same frames
    assert not known(
        stretch(bodies=("right_wrist_yaw_link", "torso_link")),
        [stretch(bodies=("torso_link", "right_wrist_yaw_link"))],
    )


def test_every_round_solves_on_the_stretches_of_the_previous_run(lab: Lab, tmp_path: Path) -> None:
    def script(hand: str, stem: str, margin: float) -> list[Stretch]:
        if hand == "default":
            return []
        k = {"x": 0, "r0": 1, "r1": 2}.get(stem, 3)
        # stretch k=0..2 differ in gap and frame; the solve (0.04) sees one more than the judge (0.03)
        extra = [stretch(gap=0.035, frames=(500 + k, 510 + k))] if margin > 0.035 else []
        return [] if k == 3 else [stretch(gap=0.001 * (k + 1), frames=(100 + k, 110 + k)), *extra]

    lab.script = script
    src, cand, case2 = start_loop(lab, tmp_path)
    out = fix_until_clear(src, cand, tmp_path, case2, margin=0.03, model_dir=MD, play=lab.play)
    assert out["fixed"] is True
    got = [[(s.min_gap_m, s.frame0) for s in x["found"]] for x in lab.fixes]
    assert got == [
        [(0.001, 100), (0.035, 500)],  # case 2 at the solve margin
        [(0.002, 101), (0.035, 501)],  # the run of round 0, not case 2's
        [(0.003, 102), (0.035, 502)],  # the run of round 1
    ]
    assert [x["margin"] for x in lab.fixes] == pytest.approx([0.04] * 3)


def test_the_cases_play_the_right_files_on_the_right_hands(lab: Lab, tmp_path: Path) -> None:
    lab.script = fixed_after_two_rounds
    run_dance(lab, tmp_path)
    out, orig = tmp_path / "out", tmp_path / "out" / "source.npz"  # the snapshot of x.npz
    calls = lab.calls
    rounds = [out / "rounds" / "r0.npz", out / "rounds" / "r1.npz"]
    cand = out / "x_dex3.candidate.npz"
    seq = [(c["hand"], c["path"]) for c in calls]
    assert seq[:2] == [("default", orig), ("fist", orig)]  # cases 1 and 2
    assert seq[2:4] == [("fist", rounds[0]), ("fist", rounds[1])]  # the rounds, on the Dex3 fist
    assert seq[4:] == [("fist", cand), ("default", cand)]  # cases 3 and 4: the fixed file
    for c in calls:  # every run blends from the standing joints of its own profile
        assert np.array_equal(c["enter"], fake_standing(c["profile"], model_dir=MD))
    assert (out / "x_dex3.npz").read_bytes() == rounds[1].read_bytes() != orig.read_bytes()


def test_the_promoted_file_is_the_last_round_not_the_original(lab: Lab, tmp_path: Path) -> None:
    lab.script = fixed_after_two_rounds
    run_dance(lab, tmp_path)
    out = tmp_path / "out"
    final = (out / "x_dex3.npz").read_bytes()
    assert final == (out / "rounds" / "r1.npz").read_bytes()
    assert final != (tmp_path / "x.npz").read_bytes()
    with np.load(out / "x_dex3.npz") as z, np.load(tmp_path / "x.npz") as o:
        assert not np.array_equal(z["q"][:, 22:], o["q"][:, 22:])
        assert np.array_equal(z["q"][:, :22], o["q"][:, :22])  # only the arm columns differ


@pytest.mark.parametrize("delay", [1, 2, 3])
def test_the_window_delay_reaches_every_case_and_the_comparison(
    lab: Lab, tmp_path: Path, delay: int
) -> None:
    lab.script = fixed_after_two_rounds
    run_dance(lab, tmp_path, window_delay=delay, compare=True)
    base = lab.calls[:-2]  # cases 1-4 and every round; the last two are the comparison runs
    assert {c["delay"] for c in base} == {delay}
    assert lab.calls[-1]["delay"] == 2 and lab.calls[-1]["path"] == tmp_path / "out" / "source.npz"
    assert lab.calls[-2]["profile"].hand_pose == "open" and lab.calls[-2]["delay"] == delay


def test_the_clearance_result_is_checked_against_the_model_files(lab: Lab, tmp_path: Path) -> None:
    with pytest.raises(RefusedError, match="hashes"):
        run_dance(lab, tmp_path, gate={"clr": {"hashes": {**HASHES, "scene_43dof.xml": "zz"}}})
    assert not lab.plays


def test_the_runner_hands_the_review_list_to_the_report(lab: Lab, tmp_path: Path) -> None:
    lab.script = fixed_after_two_rounds
    lab.review = [("right_elbow", 7, 0.41)]
    result = run_dance(lab, tmp_path)
    assert result["fix"]["review"] == [("right_elbow", 7, 0.41)]
    assert "right_elbow" in (tmp_path / "out" / "report.md").read_text()
    assert (
        json.loads((tmp_path / "out" / "report.json").read_text())["fix"]["review"][0][0]
        == "right_elbow"
    )


def test_the_default_loop_has_eight_rounds(lab: Lab, tmp_path: Path) -> None:
    lab.script = not_clear_hands
    src, cand, case2 = start_loop(lab, tmp_path)
    out = fix_until_clear(src, cand, tmp_path, case2, margin=0.03, model_dir=MD, play=lab.play)
    assert out["rounds"] == 8 and len(lab.fixes) == 8


def test_a_not_fixed_stretch_in_an_early_round_does_not_end_the_loop(
    lab: Lab, tmp_path: Path
) -> None:
    lab.script = (
        lambda hand, stem, m: [stretch()] if stem in ("x", "r0") and hand != "default" else []
    )
    lab.not_fixed = (
        lambda k: [(stretch(phase="ret", frames=(-1, -1)), "return phase")] if k == 0 else []
    )
    src, cand, case2 = start_loop(lab, tmp_path)
    out = fix_until_clear(src, cand, tmp_path, case2, margin=0.03, model_dir=MD, play=lab.play)
    assert out["fixed"] is True and out["rounds"] == 2
    assert out["per_round"][0]["not_fixed"][0]["why"] == "return phase"
    assert out["not_fixed"] == []  # the last round's list


def test_the_last_rounds_not_fixed_list_is_reported(lab: Lab, tmp_path: Path) -> None:
    lab.script = not_clear_hands
    lab.not_fixed = lambda k: [(stretch(frames=(5, 9)), "too far")]
    src, cand, case2 = start_loop(lab, tmp_path)
    out = fix_until_clear(
        src, cand, tmp_path, case2, margin=0.03, model_dir=MD, rounds=2, play=lab.play
    )
    assert out["not_fixed"][0]["why"] == "too far" and out["not_fixed"][0]["frames"] == [5, 9]
    text = report("x", {**fake_result(), "fix": {**fake_result()["fix"], **out}})
    assert "too far" in text


def moving_clearance(
    robot: DanceRobot, last_tau: float
) -> tuple[
    dict[str, NDArray[Any]], NDArray[np.float64], tuple[NDArray[np.float64], NDArray[np.float64]]
]:
    """The simulated right elbow is at 2.2 rad (22 mm from the torso) until 0.5 s, then at 1.9 rad
    (56 mm); the measured joints stay at 2.2 rad. Samples from 0.1 s to `last_tau`."""
    n = 35
    run = fake_run("")
    run["phase"] = np.array(["play"] * n + ["planner"] * 5)
    run["cursor"] = np.where(run["phase"] == "play", np.arange(n + 5), np.nan).astype(np.float64)
    poses = []
    for elbow in (2.2, 1.9):
        q = np.zeros(29)
        q[22], q[23], q[25] = -1.0, 1.2, elbow
        pose = np.array(robot.m.qpos0)
        pose[robot.qadr] = q
        poses.append(pose)
    steps = np.arange(4 * (n + 5))
    run["qpos200"] = np.where((steps < 100)[:, None], poses[0], poses[1])  # 100 steps = 0.5 s
    wall = np.asarray(1.8e9 + np.arange(n + 5) * 0.02, np.float64)
    q_m = np.tile(np.zeros(29), (60, 1))
    q_m[:, 22], q_m[:, 23], q_m[:, 25] = -1.0, 1.2, 2.2
    return run, wall, (1.8e9 + np.linspace(0.1, last_tau, 60), q_m)


def brute_force_overestimate(
    robots: tuple[DanceRobot, DanceRobot],
    run: dict[str, NDArray[Any]],
    wall: NDArray[np.float64],
    states: tuple[NDArray[np.float64], NDArray[np.float64]],
    lag: float = 0.0,
) -> float:
    """The definition, spelled out step by step."""
    robot, dex = robots
    k = KINDS.index("right_hand-body")

    def gap_rows(qpos_or_q: NDArray[np.float64], joints: bool) -> NDArray[np.float64]:
        out = np.tile(np.array(dex.d.qpos), (len(qpos_or_q), 1))
        out[:, dex.qadr] = qpos_or_q[:, robot.qadr] if not joints else qpos_or_q
        for side, adr in dex.finger_qadr.items():
            out[:, adr] = hand_target(DEX3, side)
        return gaps(dex, out).dist[:, k]

    t200 = np.arange(len(run["qpos200"])) * 0.005  # tick 0 is at wall[0]
    sim = gap_rows(run["qpos200"], False)
    tau = states[0] - lag - wall[0]
    mea = gap_rows(states[1], True)
    best = 0.0
    for t, m in zip(tau, mea, strict=True):
        if m >= 0.06 or t < 0.04 or t > t200[4 * 35 - 1] - 0.04:
            continue
        window = sim[np.abs(t200 - t) <= 0.04]
        best = max(best, float(window.min() - m))
    return best


@needs_scene
@pytest.mark.parametrize("last_tau, positive", [(0.534, False), (0.536, True)])
def test_clearance_uses_the_window_minimum_with_a_40_ms_edge(
    robots: tuple[DanceRobot, DanceRobot], last_tau: float, positive: bool
) -> None:
    robot, dex = robots
    run, wall, states = moving_clearance(robot, last_tau)
    got = clearance(run, wall, states, robot, dex)["clearance_overestimate_m"]
    want = brute_force_overestimate(robots, run, wall, states)
    assert got == pytest.approx(want, abs=1e-4)
    # the last sample's 40 ms window still holds a step of the near pose (inside) or does not (outside)
    assert (got > 0.02) is positive


@needs_scene
def test_clearance_refuses_what_it_cannot_calibrate(robots: tuple[DanceRobot, DanceRobot]) -> None:
    robot, dex = robots
    run, wall, (t_s, q_m) = moving_clearance(robot, 0.534)
    with pytest.raises(ValueError, match="overlap"):  # no sample inside the played span
        clearance(run, wall, (t_s + 100.0, q_m), robot, dex)
    with pytest.raises(ValueError, match="overlap"):  # samples cover only the start
        clearance(run, wall, (t_s[:3], q_m[:3]), robot, dex)
    bad = q_m.copy()
    bad[5, 3] = np.nan
    with pytest.raises(ValueError, match="finite"):
        clearance(run, wall, (t_s, bad), robot, dex)
    stand = np.zeros_like(q_m)  # arms at the sides: no hand within 60 mm of anything
    with pytest.raises(ValueError, match="qualifying"):
        clearance(run, wall, (t_s, stand), robot, dex)
    far = dict(run)
    pose = np.array(robot.m.qpos0)
    far["qpos200"] = np.tile(pose, (len(run["qpos200"]), 1))  # the simulated hand is out of range
    with pytest.raises(ValueError, match="saturated"):
        clearance(far, wall, (t_s, q_m), robot, dex)


def saved_run(**over: Any) -> dict[str, NDArray[Any]]:
    run = fake_run("")
    run["knobs"] = np.array(json.dumps(common_knobs(DEFAULT_HAND)))
    run["hashes"] = np.array(json.dumps(HASHES))
    run["profile"] = np.array(json.dumps(dataclasses.asdict(DEFAULT_HAND)))
    run.update({k: np.asarray(v) for k, v in over.items()})
    return run


def good_fidelity(**over: Any) -> dict[str, Any]:
    return {
        "passed": True,
        "knobs": common_knobs(DEFAULT_HAND),
        "hashes": HASHES,
        **over,
    }


def test_the_saved_run_must_match_this_setup(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(mod, "model_hashes", lambda model_dir: HASHES)
    mod.check_clearance_inputs(saved_run(), good_fidelity(), MD)  # accepted
    with pytest.raises(RefusedError, match="valid"):
        mod.check_clearance_inputs(saved_run(warnings=3), good_fidelity(), MD)
    with pytest.raises(RefusedError, match="hashes"):  # an old run against new models
        mod.check_clearance_inputs(
            saved_run(hashes=json.dumps({**HASHES, "model_decoder.onnx": "old"})),
            good_fidelity(),
            MD,
        )
    with pytest.raises(RefusedError, match="knobs"):
        mod.check_clearance_inputs(
            saved_run(knobs=json.dumps({**common_knobs(DEFAULT_HAND), "kp_scale": 0.9})),
            good_fidelity(),
            MD,
        )
    with pytest.raises(RefusedError, match="default"):
        mod.check_clearance_inputs(
            saved_run(profile=json.dumps(dataclasses.asdict(DEX3))), good_fidelity(), MD
        )
    with pytest.raises(RefusedError, match="passed"):
        mod.check_clearance_inputs(saved_run(), good_fidelity(passed=False), MD)
    with pytest.raises(RefusedError, match="hashes"):
        mod.check_clearance_inputs(saved_run(), good_fidelity(hashes={"x": "y"}), MD)
    with pytest.raises(RefusedError, match="knobs"):
        mod.check_clearance_inputs(
            saved_run(), good_fidelity(knobs={**common_knobs(DEFAULT_HAND), "kd_scale": 2.0}), MD
        )


REAL = Path(__file__).parent / "test_data/motion_player/bad_hit.npz"


@needs_scene
def test_stretches_of_a_real_motion_on_the_dex3_fist(tmp_path: Path) -> None:
    """The reference joints of bad_hit, frames 150-200 (5.0-6.7 s), put on the Dex3 fist robot
    without physics; the real gap and stretch code finds the hand-hand stretch near 5.6 s."""
    dex = DanceRobot(DEX3)
    with np.load(REAL) as z:
        q, fps = z["q"].astype(np.float64), float(z["fps"])
    ticks = np.arange(int(150 / fps * 50), int(200 / fps * 50))  # 50 Hz motion rows
    rows = ticks * fps / 50
    joints = np.stack([np.interp(rows, np.arange(len(q)), q[:, 7 + j]) for j in range(29)], 1)
    n = len(ticks)
    pose = np.tile(np.array(dex.d.qpos), (4 * n, 1))
    pose[:, dex.qadr] = np.repeat(joints, 4, axis=0)
    for side, adr in dex.finger_qadr.items():
        pose[:, adr] = hand_target(DEX3, side)
    run = fake_run("")
    run["phase"] = np.array(["play"] * n)
    run["cursor"] = ticks.astype(np.float64)
    run["qpos200"], run["qpos"] = pose, pose[::4]
    run["contacts200"] = np.array(["[]"] * (4 * n), dtype="<U10")
    for key in ("session_phase",):
        run[key] = run["phase"]
    found = stretches(gaps(dex, pose), run, dex, margin=0.03)
    hand = [s for s in found if s.kind in HAND_KINDS and not s.idle]
    assert hand, "the real motion has hand stretches in these frames"
    for s in hand:
        assert 150 <= s.frame0 <= s.frame1 <= 200
        assert s.phase == "play" and s.min_gap_m < 0.03
    assert any(s.kind == "left_hand-right_hand" and s.frame0 <= 175 <= s.frame1 + 8 for s in hand)


def test_the_verdict_names_the_dance_and_the_approved_file(lab: Lab, tmp_path: Path) -> None:
    lab.script = fixed_after_two_rounds
    run_dance(lab, tmp_path)
    out = tmp_path / "out"
    v = json.loads((out / "verdict.json").read_text())
    assert v["dance"] == "x" and v["file"] == "x_dex3.npz"
    assert v["sha256"] == hashlib.sha256((out / "x_dex3.npz").read_bytes()).hexdigest()


def test_a_second_runner_is_refused_while_the_first_holds_the_lock(
    lab: Lab, tmp_path: Path
) -> None:
    lab.script = fixed_after_two_rounds
    seen: dict[str, Any] = {}
    real_play = lab.play

    def nested(profile: Profile, c: Cmd, *, model_dir: Path) -> dict[str, NDArray[Any]]:
        if "second" not in seen:  # the first runner is in its first play: a second one starts
            out = tmp_path / "out"
            before = sorted((p.name, p.stat().st_size) for p in out.iterdir())
            try:
                check_dance(
                    c.path, out, fidelity=tmp_path / "fidelity.json",
                    clearance=tmp_path / "clearance.json", margin=None, model_dir=MD,
                    video=False, play=real_play,
                )  # fmt: skip
            except RefusedError as e:
                seen["second"] = str(e)
            seen["unchanged"] = before == sorted((p.name, p.stat().st_size) for p in out.iterdir())
            seen["verdict"] = json.loads((out / "verdict.json").read_text())["verdict"]
        return real_play(profile, c, model_dir=model_dir)

    f, c = gate_files(tmp_path)
    result = check_dance(
        motion_file(tmp_path / "x.npz"), tmp_path / "out", fidelity=f, clearance=c, margin=None,
        model_dir=MD, video=False, play=nested,
    )  # fmt: skip
    assert "lock" in seen["second"] and seen["unchanged"] and seen["verdict"] == "RUNNING"
    assert result["verdict"] == "PASS"


def test_a_candidate_replaced_behind_the_runners_back_ends_in_error(
    lab: Lab, tmp_path: Path
) -> None:
    lab.script = fixed_after_two_rounds
    real_play = lab.play

    def meddling(profile: Profile, c: Cmd, *, model_dir: Path) -> dict[str, NDArray[Any]]:
        if profile.hand == "default" and c.path.name.endswith("candidate.npz"):  # case 4
            with np.load(c.path) as z:
                arrays = {k: z[k] for k in z.files}
            arrays["q"] = arrays["q"] + np.float32(0.08)
            np.savez(c.path, **arrays)
        return real_play(profile, c, model_dir=model_dir)

    f, c = gate_files(tmp_path)
    with pytest.raises(RuntimeError, match="changed"):
        check_dance(
            motion_file(tmp_path / "x.npz"), tmp_path / "out", fidelity=f, clearance=c,
            margin=None, model_dir=MD, video=False, play=meddling,
        )  # fmt: skip
    out = tmp_path / "out"
    assert not (out / "x_dex3.npz").exists()
    assert json.loads((out / "verdict.json").read_text())["verdict"] == "ERROR"


def test_the_final_file_exists_only_after_a_verdict_that_names_its_hash(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    lab.script = fixed_after_two_rounds
    out = tmp_path / "out"
    seen: dict[str, Any] = {"report": [], "promoted": 0}
    real_report, real_replace = mod.report, Path.replace

    def watching_report(dance: str, result: Any) -> str:
        seen["report"].append((out / "x_dex3.npz").exists())  # not yet, inside the callback
        return real_report(dance, result)

    def watching_replace(self: Path, target: Any) -> Any:
        if Path(target).name == "x_dex3.npz":  # the promotion: verdict.json must be PASS already
            v = json.loads((out / "verdict.json").read_text())
            assert v["verdict"] == "PASS"
            assert v["sha256"] == hashlib.sha256(self.read_bytes()).hexdigest()
            assert (out / "report.md").read_text().startswith("#")  # both reports are complete
            assert json.loads((out / "report.json").read_text())["verdict"] == "PASS"
            seen["promoted"] += 1
        return real_replace(self, target)

    monkeypatch.setattr(mod, "report", watching_report)
    monkeypatch.setattr(Path, "replace", watching_replace)
    run_dance(lab, tmp_path)
    assert seen["report"] == [False] and seen["promoted"] == 1


def test_another_dance_in_the_directory_is_refused_and_nothing_changes(
    lab: Lab, tmp_path: Path
) -> None:
    lab.script = fixed_after_two_rounds
    run_dance(lab, tmp_path)
    out = tmp_path / "out"
    before = {p.name: p.read_bytes() for p in out.iterdir() if p.is_file()}
    with pytest.raises(RefusedError, match="dance"):
        run_dance(lab, tmp_path, name="y", margin=0.001)
    assert {p.name: p.read_bytes() for p in out.iterdir() if p.is_file()} == before
    v = json.loads((out / "verdict.json").read_text())
    assert v["verdict"] == "PASS" and v["dance"] == "x"


@pytest.mark.parametrize("stray", ["z_dex3.npz", "z_dex3.candidate.npz", "z_dex3.previous.npz"])
def test_a_file_of_another_dance_in_the_directory_is_refused(
    lab: Lab, tmp_path: Path, stray: str
) -> None:
    (tmp_path / "out").mkdir()
    (tmp_path / "out" / stray).write_bytes(b"another dance")
    with pytest.raises(RefusedError, match="dance"):
        run_dance(lab, tmp_path)
    assert not lab.plays and not (tmp_path / "out" / "verdict.json").exists()


def test_a_clearance_result_must_belong_to_the_fidelity_file_given(
    lab: Lab, tmp_path: Path
) -> None:
    with pytest.raises(RefusedError, match="fidelity"):
        run_dance(lab, tmp_path, gate={"clr": {"fidelity_sha256": "0" * 64}})
    with pytest.raises(RefusedError, match="fidelity"):
        run_dance(lab, tmp_path, gate={"clr": {"fidelity_sha256": "ABSENT"}})
    assert not lab.plays


def fake_record(n: int = 30) -> Any:
    rng = np.random.default_rng(1)
    phase = np.array(["hold"] * 5 + ["play"] * (n - 10) + ["ret"] * 5)
    return SimpleNamespace(
        phase=phase,
        cursor=np.where(phase == "play", np.arange(n) - 5.0, np.nan),
        joints=rng.normal(size=(n, 29)),
    )


def run_of(c: Any, extra: int = HANDBACK_TICKS) -> dict[str, NDArray[Any]]:
    n = len(c.phase)
    return {
        "phase": np.concatenate([c.phase, np.array(["planner"] * extra)]),
        "cursor": np.concatenate([c.cursor, np.full(extra, np.nan)]),
        "cmd_joints": np.concatenate([c.joints, np.zeros((extra, 29))]),
        "qpos200": np.zeros((4 * (n + extra), 3)),
    }


def test_the_saved_run_must_be_the_whole_commanded_record() -> None:
    c = fake_record()
    mod.check_saved_run(run_of(c), c)  # accepted
    with pytest.raises(RefusedError, match="length"):  # truncated
        mod.check_saved_run({k: v[: len(v) // 2] for k, v in run_of(c).items()}, c)
    other = run_of(c)
    other["cmd_joints"] = other["cmd_joints"] + 0.01
    with pytest.raises(RefusedError, match="commanded"):
        mod.check_saved_run(other, c)
    other = run_of(c)
    other["phase"] = other["phase"].copy()
    other["phase"][8] = "hold"
    with pytest.raises(RefusedError, match="phase"):
        mod.check_saved_run(other, c)


def test_the_record_hashes_must_be_those_of_the_fidelity_result(tmp_path: Path) -> None:
    cmd, state = tmp_path / "c.npz", tmp_path / "s.msgpack"
    cmd.write_bytes(b"cmd")
    state.write_bytes(b"state")
    h = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in (cmd, state)}
    mod.check_record_hashes({"inputs": h}, cmd, state)  # accepted
    state.write_bytes(b"another record")
    with pytest.raises(RefusedError, match="s.msgpack"):
        mod.check_record_hashes({"inputs": h}, cmd, state)
    with pytest.raises(RefusedError, match="c.npz"):
        mod.check_record_hashes({"inputs": {}}, cmd, state)


# the saved run and the 224 record: one root, with g1-dance-kit/ and g1-dex3-dance-check/ in it
DATA_ROOT = Path(os.environ.get("G1_DANCE_DATA", "/nonexistent"))
REAL_RUN = DATA_ROOT / "g1-dex3-dance-check/fidelity/default_hand_run.npz"
REAL_CMD = DATA_ROOT / "g1-dance-kit/logs-224/badhit_test_cmd.npz"
REAL_STATE = DATA_ROOT / "g1-dance-kit/logs-224/badhit_test_state.msgpack"
real_files = pytest.mark.skipif(
    not all(p.is_file() for p in (REAL_RUN, REAL_CMD, REAL_STATE)),
    reason="G1_DANCE_DATA must hold the saved default-hand run and the 224 command and state record",
)
REAL_ARGS = ["--cmd", str(REAL_CMD), "--state", str(REAL_STATE), "--run", str(REAL_RUN)]


@needs_scene
@real_files
def test_the_clearance_command_refuses_a_truncated_run(tmp_path: Path) -> None:
    run = load_run(REAL_RUN)
    n = len(run["phase"])
    cut = {
        k: v[: 800 if len(v) == n else 3200]
        for k, v in run.items()
        if np.ndim(v) > 0 and len(v) in (n, 4 * n)
    }
    cut |= {k: v for k, v in run.items() if k not in cut}
    cut_path = tmp_path / "cut.npz"
    save_run(cut_path, cut)
    out = tmp_path / "clearance.json"
    assert mod.main(["clearance", *REAL_ARGS, "--run", str(cut_path), "--out", str(out)]) == 5
    assert not out.exists()
    # the whole run is accepted by the same command (the value is the reviewed one)
    assert mod.main(["clearance", *REAL_ARGS, "--out", str(out)]) == 0
    assert json.loads(out.read_text())["clearance_overestimate_m"] == pytest.approx(0.01603)


def test_a_missing_model_dir_after_a_pass_leaves_an_error_and_no_final_file(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("GEAR_SONIC_MODEL_DIR", str(MD))
    f, c = gate_files(tmp_path)
    motion = motion_file(tmp_path / "x.npz")
    monkeypatch.setattr(mod, "play", lab.play)
    lab.script = fixed_after_two_rounds
    args = ["--motion", str(motion), "--out", str(tmp_path / "o"), "--fidelity", str(f),
            "--clearance", str(c), "--no-video"]  # fmt: skip
    assert main(args) == 0 and (tmp_path / "o" / "x_dex3.npz").exists()
    monkeypatch.delenv("GEAR_SONIC_MODEL_DIR")
    assert main(args) == 1
    v = json.loads((tmp_path / "o" / "verdict.json").read_text())
    assert v["verdict"] == "ERROR" and "GEAR_SONIC_MODEL_DIR" in v["reason"]
    assert not (tmp_path / "o" / "x_dex3.npz").exists()


@pytest.mark.parametrize("accepted", ["false", "no", "", " ", "user 2026-12-17", "2026-12-17"])
def test_clearance_generation_refuses_a_bad_acceptance(
    accepted: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(mod, "model_hashes", lambda model_dir: HASHES)
    with pytest.raises(RefusedError, match="passed"):
        mod.check_clearance_inputs(saved_run(), good_fidelity(passed=False, accepted=accepted), MD)
    mod.check_clearance_inputs(
        saved_run(), good_fidelity(passed=False, accepted="user, 2026-12-17"), MD
    )


def test_an_invalid_comparison_run_is_shown_as_invalid(lab: Lab, tmp_path: Path) -> None:
    lab.script = lambda hand, stem, m: [stretch()] if hand == "fist" and stem in ("x",) else []
    lab.invalid = lambda hand, stem: hand == "open"
    result = run_dance(lab, tmp_path, compare=True)
    assert result["verdict"] in ("PASS", "NOT_FIXED")  # the four-case verdict is its own
    text = report("x", result)
    section = text.split("fist against open hand")[1].split("## ")[0]
    assert "INVALID" in section and "only in" not in section and "| none |" not in section


def test_contact_labels_say_how_many_more_there_are() -> None:
    run = fake_run("")
    contacts = np.array(["[]"] * len(run["contacts200"]), dtype="<U600")
    pairs = [
        ["left_hand_thumb_2_link", "left_hip_roll_link"],
        ["right_hand_thumb_2_link", "right_hip_roll_link"],
        ["left_wrist_yaw_link", "torso_link"],
        ["right_wrist_yaw_link", "torso_link"],
    ]
    contacts[4 * N_HOLD] = json.dumps(pairs)
    run["contacts200"] = contacts
    _, lines = mod._marks_and_lines(run, [])
    got = lines[N_HOLD]
    assert sum(x.startswith("CONTACT") for x in got) == 3 and any("+1 more" in x for x in got)
    contacts[4 * N_HOLD] = json.dumps(pairs[:3])
    _, lines = mod._marks_and_lines(run, [])
    assert not any("more" in x for x in lines[N_HOLD])


@needs_scene
def test_clearance_takes_the_minimum_inside_the_window(
    robots: tuple[DanceRobot, DanceRobot],
) -> None:
    """The simulated elbow is near (the measured pose) on one step in sixteen and far on the
    others: every 40 ms window holds a near step, but its first, last and same-time steps are
    mostly far."""
    robot, dex = robots
    run, wall, states = moving_clearance(robot, 0.5)
    near, far = (np.array(robot.m.qpos0) for _ in range(2))
    for pose, elbow in ((near, 2.2), (far, 1.9)):
        q = np.zeros(29)
        q[22], q[23], q[25] = -1.0, 1.2, elbow
        pose[robot.qadr] = q
    steps = np.arange(len(run["qpos200"]))
    run["qpos200"] = np.where((steps % 16 == 8)[:, None], near, far)
    got = clearance(run, wall, states, robot, dex)["clearance_overestimate_m"]
    assert got == 0.0  # the window minimum is the near gap; its first sample would say 34 mm
    assert brute_force_overestimate(robots, run, wall, states) == 0.0


def test_run_sh_needs_a_fresh_verdict_that_agrees_with_the_exit_code(tmp_path: Path) -> None:
    r = run_sh(tmp_path, "bad_hit=2 catch_long=0 wave_x3=0", lie="bad_hit")
    assert r.returncode == 1  # exit code 2 (NOT_FIXED) but verdict.json says PASS
    assert not (tmp_path / "art" / "bad_hit" / "report.md").exists()
    assert (tmp_path / "art" / "catch_long" / "report.md").exists()


def test_run_sh_a_report_that_cannot_be_removed_fails_the_dance(tmp_path: Path) -> None:
    run_sh(tmp_path, "bad_hit=0 catch_long=0 wave_x3=0")
    stuck = tmp_path / "art" / "catch_long" / "report.md"
    stuck.unlink()
    stuck.mkdir()
    (stuck / "keep").write_text("a directory that rm -f cannot remove")
    r = run_sh(tmp_path, "bad_hit=0 catch_long=0 wave_x3=0", stale=False)
    assert r.returncode == 1 and "catch_long" in r.stdout


@pytest.mark.skipif(os.geteuid() == 0, reason="root can write to a read-only directory")
def test_run_sh_a_failed_copy_leaves_no_report(tmp_path: Path) -> None:
    run_sh(tmp_path, "bad_hit=0 catch_long=0 wave_x3=0")
    art = tmp_path / "art" / "wave_x3"
    for f in art.iterdir():
        f.unlink()
    art.chmod(0o500)
    try:
        r = run_sh(tmp_path, "bad_hit=0 catch_long=0 wave_x3=0", stale=False)
        assert r.returncode == 1
        assert list(art.iterdir()) == []  # neither a report nor a temporary file
    finally:
        art.chmod(0o700)


def test_run_sh_works_with_spaces_in_the_paths(tmp_path: Path) -> None:
    r = run_sh(tmp_path, "bad_hit=0 catch_long=3 wave_x3=4", base="a b")
    assert r.returncode == 0, r.stdout + r.stderr
    assert (tmp_path / "a b" / "art" / "catch_long" / "report.md").exists()


def test_run_sh_a_failed_clearance_step_stops_everything(tmp_path: Path) -> None:
    r = run_sh(tmp_path, "clearance=5", stale=False, clearance=False)
    assert r.returncode == 1 and "clearance step failed" in r.stdout
    assert not (tmp_path / "out").exists()


def test_a_failed_cleanup_never_keeps_an_old_pass(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    lab.script = fixed_after_two_rounds
    run_dance(lab, tmp_path)
    out = tmp_path / "out"
    assert json.loads((out / "verdict.json").read_text())["verdict"] == "PASS"
    real_replace, real_unlink = Path.replace, Path.unlink

    def no_replace(self: Path, target: Any) -> Any:
        if self.name == "x_dex3.npz":
            raise PermissionError("cannot retire")
        return real_replace(self, target)

    def no_unlink(self: Path, *a: Any, **k: Any) -> Any:
        if self.name == "x_dex3.npz":
            raise PermissionError("cannot delete")
        return real_unlink(self, *a, **k)

    monkeypatch.setattr(Path, "replace", no_replace)
    monkeypatch.setattr(Path, "unlink", no_unlink)
    with pytest.raises(PermissionError, match="retire"):  # the original exception is the one raised
        run_dance(lab, tmp_path)
    v = json.loads((out / "verdict.json").read_text())
    assert v["verdict"] == "ERROR" and "cannot retire" in v["reason"]
    assert not (out / "report.md").exists() and not (out / "report.json").exists()


def test_a_failed_report_removal_does_not_hide_the_error_verdict(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    lab.script = fixed_after_two_rounds
    run_dance(lab, tmp_path)
    real_unlink = Path.unlink

    def no_unlink(self: Path, *a: Any, **k: Any) -> Any:
        if self.name == "report.md":
            raise PermissionError("stuck")
        return real_unlink(self, *a, **k)

    monkeypatch.setattr(Path, "unlink", no_unlink)
    with pytest.raises(PermissionError):
        run_dance(lab, tmp_path)
    assert json.loads((tmp_path / "out" / "verdict.json").read_text())["verdict"] == "ERROR"
    assert not (tmp_path / "out" / "x_dex3.npz").exists()
    assert not (tmp_path / "out" / "report.json").exists()  # the sibling that can be removed


def test_a_candidate_replaced_after_the_pass_verdict_is_an_error(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Only the last hash check can see this: the replacement comes after the report is written."""
    lab.script = fixed_after_two_rounds
    real_write = Path.write_text

    def write(self: Path, data: str, *a: Any, **k: Any) -> Any:
        n = real_write(self, data, *a, **k)
        if self.name == "report.md":
            cand = self.parent / "x_dex3.candidate.npz"
            with np.load(cand) as z:
                arrays = {k_: z[k_] for k_ in z.files}
            arrays["q"] = arrays["q"] + np.float32(0.08)
            np.savez(cand, **arrays)
        return n

    monkeypatch.setattr(Path, "write_text", write)
    with pytest.raises(RuntimeError, match="changed"):
        run_dance(lab, tmp_path)
    out = tmp_path / "out"
    assert not (out / "x_dex3.npz").exists()
    assert json.loads((out / "verdict.json").read_text())["verdict"] == "ERROR"


def test_the_fidelity_hash_is_that_of_the_bytes_that_were_parsed(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    f, c = gate_files(tmp_path)
    alt = json.loads(f.read_text()) | {"passed": False}
    alt_bytes = json.dumps(alt).encode()
    clr = json.loads(c.read_text()) | {"fidelity_sha256": hashlib.sha256(alt_bytes).hexdigest()}
    c.write_text(json.dumps(clr))
    real = mod._read_gate

    def swapping(path: Path, what: str) -> Any:
        got = real(path, what)
        if what == "fidelity":
            path.write_bytes(alt_bytes)  # replaced after it was read
        return got

    monkeypatch.setattr(mod, "_read_gate", swapping)
    with pytest.raises(RefusedError, match="fidelity"):
        check_dance(
            motion_file(tmp_path / "x.npz"), tmp_path / "out", fidelity=f, clearance=c,
            margin=None, model_dir=MD, video=False, play=lab.play,
        )  # fmt: skip


def test_a_foreign_name_that_extends_the_dance_name_is_refused(lab: Lab, tmp_path: Path) -> None:
    (tmp_path / "out").mkdir()
    (tmp_path / "out" / "x_dex3.other_dex3.npz").write_bytes(b"the dance x_dex3.other")
    with pytest.raises(RefusedError, match="another dance"):
        run_dance(lab, tmp_path)
    assert not lab.plays


def test_a_directory_with_only_a_foreign_verdict_is_refused(lab: Lab, tmp_path: Path) -> None:
    out = tmp_path / "out"
    out.mkdir()
    (out / "verdict.json").write_text(json.dumps({"verdict": "INVALID", "dance": "z"}))
    with pytest.raises(RefusedError, match="'z'"):
        run_dance(lab, tmp_path)
    assert json.loads((out / "verdict.json").read_text())["dance"] == "z" and not lab.plays


def test_the_saved_cursor_alone_is_compared() -> None:
    c = fake_record()
    other = run_of(c)
    other["cursor"] = other["cursor"].copy()
    other["cursor"][10] += 3.0
    with pytest.raises(RefusedError, match="cursor"):
        mod.check_saved_run(other, c)


def test_the_qpos200_length_alone_is_compared() -> None:
    c = fake_record()
    other = run_of(c)
    other["qpos200"] = other["qpos200"][:-4]
    with pytest.raises(RefusedError, match="length|ticks"):
        mod.check_saved_run(other, c)


@needs_scene
@real_files
def test_the_clearance_command_checks_the_record_hashes(tmp_path: Path) -> None:
    fid = json.loads((DOCS_DIR / "fidelity.json").read_text())
    fid["inputs"]["badhit_test_cmd.npz"] = "0" * 64
    bad = tmp_path / "fidelity.json"
    bad.write_text(json.dumps(fid))
    out = tmp_path / "clearance.json"
    assert mod.main(["clearance", *REAL_ARGS, "--fidelity", str(bad), "--out", str(out)]) == 5
    assert not out.exists()


@needs_scene
@real_files
def test_the_clearance_command_refuses_evidence_that_changes_during_the_computation(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    cmd = tmp_path / "badhit_test_cmd.npz"
    shutil.copy(REAL_CMD, cmd)

    def changing(*a: Any, **k: Any) -> dict[str, Any]:
        cmd.write_bytes(cmd.read_bytes() + b"x")
        return {"clearance_overestimate_m": 0.0}

    monkeypatch.setattr(mod, "clearance", changing)
    out = tmp_path / "clearance.json"
    assert mod.main(["clearance", *REAL_ARGS, "--cmd", str(cmd), "--out", str(out)]) == 5
    assert not out.exists()


def test_run_sh_removes_nothing_in_an_output_directory(tmp_path: Path) -> None:
    r = run_sh(tmp_path, "bad_hit=5 catch_long=0 wave_x3=0")
    assert r.returncode == 1
    keep = tmp_path / "out" / "bad_hit"
    assert (keep / "report.md").read_text() == "stale PASS"
    assert (keep / "report.json").read_text() == "stale"
    assert (keep / "verdict.json").read_text() == "stale verdict"
    assert not (tmp_path / "art" / "bad_hit" / "report.md").exists()


@pytest.mark.parametrize(
    "kind", ["truncated", "nested", "wrongdance", "wronghash", "nofile", "wrongname"]
)
def test_run_sh_a_bad_verdict_json_fails_the_dance(tmp_path: Path, kind: str) -> None:
    r = run_sh(tmp_path, "bad_hit=0 catch_long=0 wave_x3=0", bad=f"catch_long:{kind}")
    assert r.returncode == 1
    assert not (tmp_path / "art" / "catch_long" / "report.md").exists()
    assert (tmp_path / "art" / "wave_x3" / "report.md").exists()


@pytest.mark.skipif(os.geteuid() == 0, reason="root can write to a read-only file")
def test_run_sh_the_second_copy_failing_leaves_no_report(tmp_path: Path) -> None:
    run_sh(tmp_path, "bad_hit=0 catch_long=0 wave_x3=0")
    art = tmp_path / "art" / "wave_x3"
    for f in art.iterdir():
        f.unlink()
    stuck = art / ".report.json.tmp"
    stuck.write_text("read only")
    stuck.chmod(0o400)
    r = run_sh(tmp_path, "bad_hit=0 catch_long=0 wave_x3=0", stale=False)
    assert r.returncode == 1
    assert not (art / "report.md").exists() and not (art / "report.json").exists()


class BrokenPipeStream:
    def write(self, s: str) -> int:
        raise BrokenPipeError("the reader has gone")


def closed_stream() -> io.StringIO:
    s = io.StringIO()
    s.close()  # print() to it raises ValueError
    return s


@pytest.mark.parametrize("stderr", [BrokenPipeStream, closed_stream])
def test_a_broken_stderr_does_not_stop_the_cleanup(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, stderr: Callable[[], Any]
) -> None:
    lab.script = fixed_after_two_rounds
    run_dance(lab, tmp_path)
    out = tmp_path / "out"
    real_replace, real_write = Path.replace, Path.write_text

    def no_replace(self: Path, target: Any) -> Any:
        if self.name == "x_dex3.npz":
            raise IsADirectoryError("cannot retire")
        return real_replace(self, target)

    def no_verdict(self: Path, *a: Any, **k: Any) -> Any:
        if self.name == "verdict.json":
            raise PermissionError("cannot write the verdict")
        return real_write(self, *a, **k)

    with monkeypatch.context() as m:
        m.setattr(Path, "replace", no_replace)
        m.setattr(Path, "write_text", no_verdict)
        m.setattr(sys, "stderr", stderr())
        with pytest.raises(IsADirectoryError, match="retire"):  # not the error of the diagnostic
            run_dance(lab, tmp_path)
    # the ERROR write failed, so verdict.json still says RUNNING (not PASS); the steps after it ran
    assert json.loads((out / "verdict.json").read_text())["verdict"] == "RUNNING"
    assert not (out / "x_dex3.npz").exists()
    assert not (out / "report.md").exists() and not (out / "report.json").exists()


@needs_scene
@real_files
def test_the_clearance_command_refuses_a_run_replaced_right_after_it_was_loaded(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    run = tmp_path / "default_hand_run.npz"
    shutil.copy(REAL_RUN, run)

    def replacing(path: Path) -> dict[str, NDArray[Any]]:
        got = load_run(path)
        path.write_bytes(b"not a run")  # and it stays like this to the end
        return got

    monkeypatch.setattr(mod, "load_run", replacing)
    monkeypatch.setattr(mod, "clearance", lambda *a, **k: {"clearance_overestimate_m": 0.0})
    out = tmp_path / "clearance.json"
    assert mod.main(["clearance", *REAL_ARGS, "--run", str(run), "--out", str(out)]) == 5
    assert not out.exists()


def test_a_cleanup_step_that_raises_another_error_does_not_stop_the_cleanup(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    lab.script = fixed_after_two_rounds
    run_dance(lab, tmp_path)
    out = tmp_path / "out"
    real_replace = Path.replace

    def no_replace(self: Path, target: Any) -> Any:
        if self.name == "x_dex3.npz":
            raise IsADirectoryError("cannot retire")
        return real_replace(self, target)

    now = mod._now
    calls: list[int] = []

    def no_time() -> str:
        calls.append(1)
        if len(calls) == 1:  # the RUNNING verdict is written before the retirement
            return now()
        raise ValueError("offset must be a timedelta strictly between ...")  # as with TZ=UTC+24

    monkeypatch.setattr(Path, "replace", no_replace)
    monkeypatch.setattr(mod, "_now", no_time)
    with pytest.raises(IsADirectoryError, match="retire"):  # not the error of the ERROR write
        run_dance(lab, tmp_path)
    # the ERROR write failed, so verdict.json still says RUNNING (not PASS); the steps after it ran
    assert json.loads((out / "verdict.json").read_text())["verdict"] == "RUNNING"
    assert not (out / "x_dex3.npz").exists()
    assert not (out / "report.md").exists() and not (out / "report.json").exists()


LWY, RWY, RWP = "left_wrist_yaw_link", "right_wrist_yaw_link", "right_wrist_pitch_link"


def bad_hit_case1() -> list[Stretch]:
    return [
        stretch(
            "left_hand-right_hand", frames=(519, 521), bodies=(LWY, RWY), gap=-0.0080, real=True
        ),
        stretch("left_hand-right_arm", frames=(519, 521), bodies=(LWY, RWP), gap=0.0035),
    ]


def bad_hit_case4(**kw: Any) -> Stretch:
    args: dict[str, Any] = dict(
        kind="left_hand-right_arm", frames=(520, 520), bodies=(LWY, RWP), gap=-0.0029, real=True
    )
    return stretch(**(args | kw))


def test_the_bad_hit_event_is_known_by_the_arm_pair_rule() -> None:
    assert known(bad_hit_case4(), bad_hit_case1())


def test_the_bad_hit_event_with_an_otherwise_clean_case_3_is_a_pass() -> None:
    cs = cases(c1=case(True, *bad_hit_case1()), c4=case(True, bad_hit_case4()))
    assert verdict(cs, {"fixed": True}) == "PASS"


def test_a_deeper_arm_pair_event_is_a_regression() -> None:
    assert not known(bad_hit_case4(gap=-0.0081), bad_hit_case1())  # deeper than -8.0 mm
    cs = cases(c1=case(True, *bad_hit_case1()), c4=case(True, bad_hit_case4(gap=-0.0081)))
    assert verdict(cs, {"fixed": True}) == "REGRESSION"


def test_the_arm_pair_rule_needs_overlapping_frames() -> None:
    assert not known(bad_hit_case4(frames=(530, 531)), bad_hit_case1())


def test_the_arm_pair_rule_needs_the_same_phase() -> None:
    assert not known(bad_hit_case4(phase="ret", frames=(-1, -1)), bad_hit_case1())


def test_a_real_contact_where_case_1_had_none_is_not_known_by_the_arm_pair_rule() -> None:
    case1 = [stretch("left_hand-right_hand", frames=(519, 521), bodies=(LWY, RWY), gap=0.002)]
    assert not known(bad_hit_case4(), case1)


def test_hand_to_body_never_uses_the_arm_pair_rule() -> None:
    s4 = stretch("right_hand-body", frames=(520, 520), bodies=(RWY, "torso_link"), gap=0.01)
    assert not known(s4, bad_hit_case1())


def test_the_report_lists_the_stretch_the_arm_pair_rule_accepted() -> None:
    result = fake_result("PASS")
    result["cases"]["1"]["stretches"] = bad_hit_case1()
    result["cases"]["4"]["stretches"] = [bad_hit_case4()]
    text = report("x", result)
    assert "accepted by a person on 2026-12-17" in text
    section = text.split("accepted by the arm-pair rule")[1].split("\n## ")[0]
    for part in ("left_hand-right_arm", RWP, "left_hand-right_hand", RWY, "-2.9", "-8.0"):
        assert part in section


def test_the_report_says_none_when_the_arm_pair_rule_accepted_nothing() -> None:
    section = report("x", fake_result("PASS")).split("accepted by the arm-pair rule")[1]
    assert "none" in section.split("\n## ")[0]


def test_run_sh_with_a_dance_name_runs_only_that_dance(tmp_path: Path) -> None:
    r = run_sh(tmp_path, "bad_hit=0 catch_long=0 wave_x3=0", args=("bad_hit",))
    assert r.returncode == 0, r.stdout + r.stderr
    assert (tmp_path / "art" / "bad_hit" / "report.md").read_text() == "fresh bad_hit\n"
    assert (tmp_path / "art" / "catch_long" / "report.md").read_text() == "stale PASS"
    assert "wave_x3" not in r.stdout


def test_run_sh_without_arguments_runs_three(tmp_path: Path) -> None:
    r = run_sh(tmp_path, "bad_hit=0 catch_long=0 wave_x3=0")
    assert r.returncode == 0
    assert all(f"fresh {d}\n" == (tmp_path / "art" / d / "report.md").read_text()
               for d in ("bad_hit", "catch_long", "wave_x3"))  # fmt: skip
    # one runner call per dance: clearance.json exists, so the clearance step is not called
    assert (tmp_path / "calls.log").read_text().splitlines() == ["call"] * 3
    assert "bad_hit_m50" not in r.stdout + r.stderr


LWP = "left_wrist_pitch_link"
HOLD_ARM: dict[str, Any] = dict(phase="hold", frames=(-1, -1))


@pytest.mark.parametrize(
    "bad", [["../x"], ["bad_hit_m50"], [""], ["bad_hit", "../x"], ["wave_x3", "nope"]]
)
def test_run_sh_refuses_other_names_before_it_removes_or_runs_anything(
    tmp_path: Path, bad: list[str]
) -> None:
    r = run_sh(tmp_path, "bad_hit=0 catch_long=0 wave_x3=0", args=tuple(bad))
    assert r.returncode == 2, r.stdout + r.stderr
    assert r.stderr.strip()
    for d in ("bad_hit", "catch_long", "wave_x3"):
        assert (tmp_path / "art" / d / "report.md").read_text() == "stale PASS"
    calls = tmp_path / "calls.log"
    assert not calls.exists() or calls.read_text() == ""
    assert not (tmp_path / "x").exists()


def test_the_arm_pair_rule_outside_play_needs_overlapping_steps() -> None:
    s1 = stretch("left_hand-right_hand", **HOLD_ARM, bodies=(LWY, RWY), gap=0.005, steps=(160, 165))
    far = stretch("left_hand-right_arm", **HOLD_ARM, bodies=(LWY, RWP), gap=0.01, steps=(12, 15))
    near = stretch("left_hand-right_arm", **HOLD_ARM, bodies=(LWY, RWP), gap=0.01, steps=(163, 170))
    assert not known(far, [s1])
    assert known(near, [s1])
    assert known(bad_hit_case4(), bad_hit_case1())  # play: frames decide, as before


def test_the_real_contact_guard_of_the_arm_pair_rule() -> None:
    case1 = [stretch("left_hand-right_hand", frames=(519, 521), bodies=(LWY, RWY), gap=-0.004)]
    s4 = bad_hit_case4()  # real contact at -2.9 mm; case 1 deeper but without contact
    assert not known(s4, case1)
    cs = cases(c1=case(True, *case1), c4=case(True, s4))
    assert verdict(cs, {"fixed": True}) == "REGRESSION"


def test_the_arm_pair_rule_only_matches_arm_to_arm_case_1_stretches() -> None:
    for kind, bodies in (
        ("right_hand-body", (RWY, "torso_link")),
        ("left_hand-hip", (LWY, "pelvis")),
    ):
        s1 = stretch(kind, frames=(519, 521), bodies=bodies, gap=-0.008, real=True)
        assert not known(bad_hit_case4(), [s1])
    other = stretch("right_hand-left_arm", frames=(520, 520), bodies=(RWY, LWP), gap=0.01)
    s1 = stretch("left_hand-right_hand", frames=(519, 521), bodies=(LWY, RWY), gap=0.002)
    assert known(other, [s1])  # a right_hand-left_arm stretch matches a left_hand-right_hand one


def exclusive_cases() -> dict[str, dict[str, Any]]:
    c1 = [
        stretch(
            "left_hand-right_hand", frames=(100, 110), bodies=(LWY, RWY), gap=-0.008, real=True
        ),
        stretch(
            "right_hand-left_arm", frames=(200, 210), bodies=(RWY, LWP), gap=0.001, steps=(800, 840)
        ),
        stretch(
            "left_hand-right_arm",
            frames=(300, 310),
            bodies=(LWY, RWP),
            gap=0.002,
            steps=(1200, 1240),
        ),
    ]
    c4 = [
        stretch(
            "left_hand-right_hand", frames=(100, 110), bodies=(LWY, RWY), gap=-0.007, real=True
        ),
        stretch(
            "left_hand-right_arm", frames=(205, 206), bodies=(LWY, RWP), gap=0.005, steps=(820, 826)
        ),
        stretch(
            "right_hand-left_arm",
            frames=(305, 306),
            bodies=(RWY, LWP),
            gap=0.010,
            steps=(1220, 1226),
        ),
    ]
    return cases(c1=case(True, *c1), c4=case(True, *c4))


def test_arm_pair_accepted_lists_only_what_the_arm_pair_rule_accepted() -> None:
    cs = exclusive_cases()
    assert all(known(s, cs["1"]["stretches"]) for s in cs["4"]["stretches"])
    got = arm_pair_accepted(cs)
    assert [(p["case4"].frame0, p["case1"].frame0) for p in got] == [(205, 200), (305, 300)]
    p = got[0]
    assert (p["case4"].step0, p["case4"].step1, p["case1"].step0, p["case1"].step1) == (
        820,
        826,
        800,
        840,
    )
    assert p["case4"].bodies == (LWY, RWP) and p["case1"].bodies == (RWY, LWP)
    assert (p["case4"].min_gap_m, p["case1"].min_gap_m) == (0.005, 0.001)
    assert arm_pair_accepted({"1": case(False)}) == []  # an invalid case 1 has no case 4 at all


def test_the_serialized_report_carries_the_arm_pair_list(lab: Lab, tmp_path: Path) -> None:
    case1, case4 = exclusive_cases()["1"]["stretches"], exclusive_cases()["4"]["stretches"]

    def script(hand: str, stem: str, margin: float) -> list[Stretch]:
        if hand == "default":
            return list(case1 if stem == "x" else case4)
        return fixed_after_two_rounds(hand, stem, margin)

    lab.script = script
    result = run_dance(lab, tmp_path)
    assert result["verdict"] == "PASS"
    doc = json.loads((tmp_path / "out" / "report.json").read_text())
    assert [(p["case4"]["frame0"], p["case1"]["frame0"]) for p in doc["arm_pair_accepted"]] == [
        (205, 200),
        (305, 300),
    ]
    assert doc["arm_pair_accepted"][0]["case4"]["step0"] == 820


def test_the_arm_pair_table_shows_phase_and_steps() -> None:
    result = fake_result("PASS")
    result["cases"]["1"]["stretches"] = [
        stretch(
            "left_hand-right_hand",
            frames=(519, 521),
            bodies=(LWY, RWY),
            gap=-0.008,
            real=True,
            steps=(3889, 3902),
        )
    ]
    result["cases"]["4"]["stretches"] = [
        stretch(
            "left_hand-right_arm",
            frames=(520, 520),
            bodies=(LWY, RWP),
            gap=-0.0029,
            real=True,
            steps=(3892, 3898),
        )
    ]
    text = report("x", result)
    section = text.split("accepted by the arm-pair rule")[1].split("\n## ")[0]
    assert "at the same time" not in section
    row = next(ln for ln in section.splitlines() if "left_hand-right_arm" in ln)
    for part in ("play", "3892-3898", "3889-3902", "520-520", "519-521"):
        assert part in row


def test_run_sh_names_are_case_sensitive_even_with_nocasematch_inherited(tmp_path: Path) -> None:
    r = run_sh(
        tmp_path,
        "bad_hit=0 catch_long=0 wave_x3=0",
        args=("bad_hit", "WAVE_X3"),
        extra_env={"BASHOPTS": "nocasematch"},
    )
    assert r.returncode == 2, r.stdout + r.stderr
    for d in ("bad_hit", "catch_long", "wave_x3"):
        assert (tmp_path / "art" / d / "report.md").read_text() == "stale PASS"
    assert not (tmp_path / "calls.log").exists()


def test_run_sh_refuses_names_before_the_clearance_step(tmp_path: Path) -> None:
    r = run_sh(
        tmp_path,
        "bad_hit=0 clearance=0",
        clearance=False,
        args=("bad_hit", "nope"),
    )
    assert r.returncode == 2, r.stdout + r.stderr
    log = tmp_path / "calls.log"
    assert not log.exists() or log.read_text() == ""  # neither the clearance step nor a dance ran
    assert not (tmp_path / "art" / "clearance.json").exists()
    for d in ("bad_hit", "catch_long"):
        assert (tmp_path / "art" / d / "report.md").read_text() == "stale PASS"
        assert (tmp_path / "art" / d / "report.json").read_text() == "stale"


def _arm_pair_rows(cs: dict[str, dict[str, Any]]) -> list[str]:
    result = fake_result("PASS")
    result["cases"]["1"]["stretches"] = cs["1"]["stretches"]
    result["cases"]["4"]["stretches"] = cs["4"]["stretches"]
    text = report("x", result)
    section = text.split("accepted by the arm-pair rule")[1].split("\n## ")[0]
    return [ln for ln in section.splitlines() if ln.startswith("| ") and "---" not in ln][1:]


def test_the_arm_pair_table_has_exactly_the_accepted_rows() -> None:
    rows = _arm_pair_rows(exclusive_cases())
    assert len(rows) == 2
    assert "| 205-206 |" in rows[0] and "| 200-210 |" in rows[0]
    assert "| 305-306 |" in rows[1] and "| 300-310 |" in rows[1]
    assert not any("| 100-110 |" in r for r in rows)  # the same-place stretch is not listed


def test_a_hold_pair_is_shown_with_steps_and_dashes_for_frames() -> None:
    c1 = stretch("left_hand-right_hand", **HOLD_ARM, bodies=(LWY, RWY), gap=0.005, steps=(160, 165))
    c4 = stretch("left_hand-right_arm", **HOLD_ARM, bodies=(LWY, RWP), gap=0.01, steps=(163, 170))
    (row,) = _arm_pair_rows(cases(c1=case(True, c1), c4=case(True, c4)))
    cells = [c.strip() for c in row.strip("|").split("|")]
    assert cells[0] == "hold" and cells[3] == "163-170" and cells[8] == "160-165"
    assert cells[4] == "-" and cells[9] == "-" and "-1--1" not in row


def test_every_round_accepts_at_the_judged_margin_and_does_not_pull_back(
    lab: Lab, tmp_path: Path
) -> None:
    lab.script = not_clear_hands
    src, cand, case2 = start_loop(lab, tmp_path)
    loop: dict[str, Any] = {"margin": 0.035, "model_dir": MD, "rounds": 3, "play": lab.play}
    fix_until_clear(src, cand, tmp_path, case2, **loop)
    assert [x["accept_margin"] for x in lab.fixes] == [0.035] * 3  # not the solve margin
    assert [x["margin"] for x in lab.fixes] == pytest.approx([0.045] * 3)
    assert [x["pull_back"] for x in lab.fixes] == [False] * 3
    lab.fixes.clear()
    fix_until_clear(src, cand, tmp_path, case2, pull_back=True, **loop)
    assert [x["pull_back"] for x in lab.fixes] == [True] * 3


@pytest.mark.parametrize("flag", [False, True])
def test_the_pull_back_flag_reaches_the_fixer_and_both_json_files(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, flag: bool
) -> None:
    monkeypatch.setenv("GEAR_SONIC_MODEL_DIR", str(MD))
    monkeypatch.setattr(mod, "play", lab.play)
    lab.script = fixed_after_two_rounds
    f, c = gate_files(tmp_path)
    args = ["--motion", str(motion_file(tmp_path / "x.npz")), "--out", str(tmp_path / "out")]
    args += ["--fidelity", str(f), "--clearance", str(c), "--margin", "0.055", "--no-video"]
    assert main([*args, "--pull-back"] if flag else args) == 0
    assert [x["pull_back"] for x in lab.fixes] == [flag] * 2
    for name in ("verdict.json", "report.json"):
        doc = json.loads((tmp_path / "out" / name).read_text())
        assert doc["pull_back"] is flag and doc["accept_margin"] == 0.055


def test_the_knobs_are_recorded_when_no_fix_round_ran(lab: Lab, tmp_path: Path) -> None:
    lab.invalid = lambda hand, stem: True
    assert run_dance(lab, tmp_path)["verdict"] == "INVALID" and lab.fixes == []
    for name in ("verdict.json", "report.json"):
        doc = json.loads((tmp_path / "out" / name).read_text())
        assert doc["pull_back"] is False and doc["accept_margin"] == pytest.approx(0.05)
    assert "below the solve aim in the last round: none" in (
        (tmp_path / "out" / "report.md").read_text()
    )


def test_below_aim_is_in_every_round_and_the_report_shows_the_last(
    lab: Lab, tmp_path: Path
) -> None:
    lab.script = fixed_after_two_rounds  # rounds 0 and 1
    lab.below_aim = lambda k: [[(7, 9, 0.0512)], [(115, 170, 0.0589), (713, 716, 0.0552)]][k]
    run_dance(lab, tmp_path)
    fix = json.loads((tmp_path / "out" / "report.json").read_text())["fix"]
    last = [{"frames": [115, 170], "gap_m": 0.0589}, {"frames": [713, 716], "gap_m": 0.0552}]
    assert [r["below_aim"] for r in fix["per_round"]] == [
        [{"frames": [7, 9], "gap_m": 0.0512}],
        last,
    ]
    assert fix["below_aim"] == last
    text = (tmp_path / "out" / "report.md").read_text()
    section = text.split("## Fix rounds")[1].split("\n## ")[0]
    assert "The solve aimed at margin + 10 mm (60.0 mm)" in section
    assert "taken between the judged margin (50.0 mm) and that aim" in section
    assert "- frames 115-170: 58.9 mm" in section and "- frames 713-716: 55.2 mm" in section
    assert "frames 7-9" not in text and "last round: none" not in section


def test_an_empty_below_aim_list_of_the_last_round_says_none(lab: Lab, tmp_path: Path) -> None:
    lab.script = fixed_after_two_rounds
    lab.below_aim = lambda k: [(7, 9, 0.0312)] if k == 0 else []
    run_dance(lab, tmp_path)
    text = (tmp_path / "out" / "report.md").read_text()
    assert "below the solve aim in the last round: none" in text and "frames 7-9" not in text


def test_the_result_is_about_the_snapshot_when_the_motion_file_is_replaced(
    lab: Lab, tmp_path: Path
) -> None:
    lab.script = fixed_after_two_rounds
    motion = motion_file(tmp_path / "x.npz")
    original = motion.read_bytes()
    replaced: list[bool] = []

    def replacing(profile: Profile, c: Cmd, *, model_dir: Path) -> dict[str, NDArray[Any]]:
        run = lab.play(profile, c, model_dir=model_dir)
        if profile.hand_pose == "fist" and not replaced:  # right after case 2
            replaced.append(True)
            with np.load(motion) as z:
                arrays = {k: z[k] for k in z.files}
            arrays["q"] = arrays["q"] + np.float32(0.05)
            np.savez(motion, **arrays)
        return run

    f, c = gate_files(tmp_path)
    out = tmp_path / "out"
    result = check_dance(
        motion, out, fidelity=f, clearance=c, margin=None, model_dir=MD, video=False, play=replacing
    )
    snapshot = out / "source.npz"
    sha = hashlib.sha256(original).hexdigest()
    assert replaced and motion.read_bytes() != original and snapshot.read_bytes() == original
    assert result["verdict"] == "PASS" and result["source_sha256"] == sha
    for name in ("verdict.json", "report.json"):
        assert json.loads((out / name).read_text())["source_sha256"] == sha
    assert [x["path"] for x in lab.calls[:2]] == [snapshot, snapshot]  # cases 1 and 2
    assert motion not in {x["path"] for x in lab.calls}
    assert all(x["origin"] == snapshot and x["src"].parent != tmp_path for x in lab.fixes)
    with np.load(out / "x_dex3.npz") as z, np.load(snapshot) as o:
        assert np.array_equal(z["q"][:, :22], o["q"][:, :22])  # the file is made from the snapshot


@pytest.mark.parametrize("inside", ["x.npz", "source.npz", "sub/../x.npz"])
def test_a_motion_inside_the_output_directory_is_refused(
    lab: Lab, tmp_path: Path, inside: str
) -> None:
    out = tmp_path / "out"
    (out / "sub").mkdir(parents=True)
    motion = motion_file(out / Path(inside).name if ".." in inside else out / inside)
    f, c = gate_files(tmp_path)
    with pytest.raises(RefusedError, match="inside"):
        check_dance(
            out / inside, out, fidelity=f, clearance=c, margin=None, model_dir=MD, video=False,
            play=lab.play,
        )  # fmt: skip
    assert motion.exists() and not lab.plays and not (out / "verdict.json").exists()


def candidate_pair(tmp_path: Path, edit: Callable[[NDArray[Any]], None] | None = None) -> Path:
    """The snapshot motion_file (tmp_path/snap.npz) and a copy of it with `edit` applied to q."""
    snap = motion_file(tmp_path / "snap.npz")
    with np.load(snap) as z:
        arrays = {k: z[k] for k in z.files}
    if edit is not None:
        edit(arrays["q"])
    np.savez(tmp_path / "cand.npz", **arrays)
    return tmp_path / "cand.npz"


def smooth_arm(q: NDArray[Any]) -> None:
    q[3:8, 25] += np.array([0.03, 0.06, 0.06, 0.06, 0.03], np.float32)


def jump(q: NDArray[Any]) -> None:
    q[5:, 25] += np.float32(0.2)  # 6 rad/s at 30 fps


def leg(q: NDArray[Any]) -> None:
    q[4, 10] += np.float32(0.01)


def nan_arm(q: NDArray[Any]) -> None:
    q[4, 30] = np.nan


def too_far(q: NDArray[Any]) -> None:
    q[:, 25] += np.float32(0.7)


@pytest.mark.parametrize(
    ("edit", "match"),
    [
        (nan_arm, "finite"),
        (leg, "arm columns"),
        (too_far, "0.6"),
        (jump, "speed"),
    ],
    ids=["a NaN in an arm column", "a leg column", "more than 0.6 rad", "faster than 2 rad/s"],
)
def test_the_stored_candidate_must_be_the_snapshot_with_a_small_arm_change(
    tmp_path: Path, edit: Callable[[NDArray[Any]], None], match: str
) -> None:
    cand = candidate_pair(tmp_path, smooth_arm)
    mod.check_candidate(tmp_path / "snap.npz", cand)  # accepted
    cand = candidate_pair(tmp_path, edit)
    with pytest.raises(RuntimeError, match=match):
        mod.check_candidate(tmp_path / "snap.npz", cand)


def test_the_stored_candidate_keeps_the_other_arrays_of_the_snapshot(tmp_path: Path) -> None:
    cand = candidate_pair(tmp_path)
    with np.load(cand) as z:
        arrays = {k: z[k] for k in z.files}
    arrays["fps"] = np.array(50.0)
    np.savez(cand, **arrays)
    with pytest.raises(RuntimeError, match="fps"):
        mod.check_candidate(tmp_path / "snap.npz", cand)


def test_a_bad_candidate_is_an_error_and_is_never_promoted(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    lab.script = fixed_after_two_rounds
    real = write_fixed

    def writing(src: Path, dst: Path, q: NDArray[Any], note: dict[str, Any]) -> None:
        real(src, dst, q, note)
        if dst.name == "r1.npz":  # the last round's file, which becomes the candidate
            with np.load(dst) as z:
                arrays = {k: z[k] for k in z.files}
            arrays["q"][3, 30] = np.nan
            np.savez(dst, **arrays)

    monkeypatch.setattr(mod, "write_fixed", writing)
    with pytest.raises(RuntimeError, match="finite"):
        run_dance(lab, tmp_path)
    out = tmp_path / "out"
    assert not (out / "x_dex3.npz").exists()
    assert json.loads((out / "verdict.json").read_text())["verdict"] == "ERROR"
    assert not (out / "report.md").exists() and not (out / "report.json").exists()


def interrupt_the_error_handler(monkeypatch: pytest.MonkeyPatch) -> None:
    real = mod._write_verdict

    def interrupted(out: Path, name: str, verdict_: str, **extra: Any) -> None:
        if verdict_ == "ERROR":
            raise KeyboardInterrupt
        real(out, name, verdict_, **extra)

    monkeypatch.setattr(mod, "_write_verdict", interrupted)


def test_the_old_pass_is_replaced_by_running_before_it_is_retired(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    lab.script = fixed_after_two_rounds
    run_dance(lab, tmp_path)
    out = tmp_path / "out"
    assert json.loads((out / "verdict.json").read_text())["verdict"] == "PASS"
    real_replace = Path.replace

    def no_replace(self: Path, target: Any) -> Any:
        if self.name == "x_dex3.npz":
            raise PermissionError("cannot retire")
        return real_replace(self, target)

    monkeypatch.setattr(Path, "replace", no_replace)
    interrupt_the_error_handler(monkeypatch)
    with pytest.raises(KeyboardInterrupt):  # the retirement fails, then the handler is interrupted
        run_dance(lab, tmp_path)
    assert json.loads((out / "verdict.json").read_text())["verdict"] == "RUNNING"


def test_a_failed_running_write_touches_nothing_else(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    lab.script = fixed_after_two_rounds
    run_dance(lab, tmp_path)
    out = tmp_path / "out"
    before = {p.name: p.read_bytes() for p in out.iterdir() if p.is_file()}

    def no_replace(src: Any, dst: Any) -> None:
        raise PermissionError("cannot write the verdict")

    monkeypatch.setattr(os, "replace", no_replace)
    with pytest.raises(PermissionError, match="verdict"):
        run_dance(lab, tmp_path)
    assert {p.name: p.read_bytes() for p in out.iterdir() if p.is_file()} == before
    assert json.loads((out / "verdict.json").read_text())["verdict"] == "PASS"  # still the old one
    assert (out / "x_dex3.npz").exists()


@pytest.mark.parametrize(
    ("clr", "match"),
    [
        ({"samples": 0}, "0 samples"),
        ({"near_m": 0.08}, "near"),
        ({"near_m": "ABSENT"}, "near"),
        ({"clearance_overestimate_m": 0.003}, "largest per-kind"),
    ],
    ids=["no samples", "another near limit", "no near limit", "overall below a kind"],
)
def test_the_gate_refuses_clearance_evidence_that_does_not_add_up(
    lab: Lab, tmp_path: Path, clr: dict[str, Any], match: str
) -> None:
    with pytest.raises(RefusedError, match=match):
        run_dance(lab, tmp_path, gate={"clr": clr})  # the kind of the default evidence says 4.0 mm
    assert not lab.plays


def test_the_gate_takes_the_clearance_evidence_of_a_real_looking_file(
    lab: Lab, tmp_path: Path
) -> None:
    lab.script = fixed_after_two_rounds
    kinds = {"left_hand-hip": {"n": 5, "over_max_mm": 16.03}, "right_hand-body": {"n": 0}}
    gate = {"clr": {"clearance_overestimate_m": 0.01603, "samples": 1696, "kinds": kinds}}
    assert run_dance(lab, tmp_path, margin=0.0503, gate=gate)["verdict"] == "PASS"


def test_a_clearance_without_a_lag_is_accepted_only_for_a_fidelity_lag_of_zero(
    lab: Lab, tmp_path: Path
) -> None:
    lab.script = fixed_after_two_rounds
    assert run_dance(lab, tmp_path)["verdict"] == "PASS"  # neither file names a lag but 0.0
    plays = len(lab.plays)
    with pytest.raises(RefusedError, match="lag"):
        run_dance(lab, tmp_path, gate={"fid": {"lag_s": 0.1}})
    with pytest.raises(RefusedError, match="lag"):  # made at another lag than the fidelity result
        run_dance(lab, tmp_path, gate={"fid": {"lag_s": 0.1}, "clr": {"lag_s": 0.05}})
    assert len(lab.plays) == plays
    gate = {"fid": {"lag_s": 0.1}, "clr": {"lag_s": 0.1}}
    assert run_dance(lab, tmp_path, gate=gate)["verdict"] == "PASS"


@needs_scene
def test_clearance_compares_the_samples_at_the_measured_time_minus_the_lag(
    robots: tuple[DanceRobot, DanceRobot],
) -> None:
    robot, dex = robots
    # the last sample at 0.634 s belongs to the simulation at 0.534 s with a lag of 0.1 s: inside
    # the window of the near pose (as test_clearance_uses_the_window_minimum_with_a_40_ms_edge)
    run, wall, states = moving_clearance(robot, 0.634)
    late = clearance(run, wall, states, robot, dex)["clearance_overestimate_m"]
    lagged = clearance(run, wall, states, robot, dex, lag=0.1)["clearance_overestimate_m"]
    assert late > 0.02 and lagged <= 0.02
    want = brute_force_overestimate(robots, run, wall, states, lag=0.1)
    assert lagged == pytest.approx(want, abs=1e-4)


@pytest.mark.parametrize("name", ["bad_hit", "bad_hit_m50", "catch_long", "wave_x3"])
def test_the_earlier_report_json_files_of_the_artifact_still_render(name: str) -> None:
    path = DOCS_DIR / name / "report.json"
    doc = json.loads(path.read_text())

    def stretch_of(d: dict[str, Any]) -> Stretch:
        return Stretch(**{**d, "bodies": tuple(d["bodies"])})

    for c in [*doc["cases"].values(), *(doc.get("comparisons") or {}).values()]:
        c["stretches"] = [stretch_of(s) for s in c["stretches"]]
    for p in doc.get("arm_pair_accepted", []):
        p["case4"], p["case1"] = stretch_of(p["case4"]), stretch_of(p["case1"])
    text = mod.report(doc["dance"], doc)
    assert text.startswith(f"# {doc['dance']}: {doc['verdict']}")
    assert "below the solve aim in the last round: not recorded" in text


def test_an_invalid_case_says_not_measured_and_not_none_or_zero(lab: Lab, tmp_path: Path) -> None:
    lab.invalid = lambda hand, stem: hand == "fist" and stem == "x"  # case 2 has a warning
    assert run_dance(lab, tmp_path)["verdict"] == "INVALID"
    out = tmp_path / "out"
    doc = json.loads((out / "report.json").read_text())
    c1, c2 = doc["cases"]["1"], doc["cases"]["2"]
    assert c1["stretches"] == [] and c1["hand_stretches"] == 0 and c1["not_measured"] is None
    assert c2["stretches"] is None and c2["not_measured"] == "1 MuJoCo warnings"
    for key in ("hand_stretches", "idle_stretches", "floor_stretches", "diag_stretches"):
        assert c2[key] is None
    for key in ("min_gap_m", "min_stretch_gap_m", "real_contact", "kind_min_gap_m"):
        assert c2[key] is None
    contacts = json.loads((out / "case2" / "contacts.json").read_text())
    assert contacts["stretches"] is None and contacts["info"]["hand_stretches"] is None
    text = (out / "report.md").read_text()
    assert "| 2 original/dex3 | not measured (1 MuJoCo warnings) | not measured" in text
    assert "### 2 original/dex3: not measured (1 MuJoCo warnings)" in text


def test_an_invalid_fix_round_says_not_measured_in_the_round_table(
    lab: Lab, tmp_path: Path
) -> None:
    lab.script = fixed_after_two_rounds
    lab.invalid = lambda hand, stem: stem == "r0"
    assert run_dance(lab, tmp_path)["verdict"] == "INVALID"
    doc = json.loads((tmp_path / "out" / "report.json").read_text())
    (r0,) = doc["fix"]["per_round"]
    assert r0["stretches"] is None and r0["real_contacts"] is None and r0["min_gap_m"] is None
    assert r0["not_measured"] == "1 MuJoCo warnings"
    nm = "not measured (1 MuJoCo warnings)"
    assert f"| 0 | {nm} | {nm} | {nm} |" in (tmp_path / "out" / "report.md").read_text()


def test_a_refused_or_failed_run_records_the_margins_it_knows(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    out = tmp_path / "out"
    with pytest.raises(RefusedError):  # refused at the gate: the margin is not settled yet
        run_dance(lab, tmp_path, gate={"fid": {"passed": False, "accepted": False}})
    v = json.loads((out / "verdict.json").read_text())
    assert v["verdict"] == "REFUSED"
    assert (v["margin"], v["accept_margin"], v["pull_back"]) == (None, None, False)

    def boom(*a: Any, **k: Any) -> FixResult:
        raise RuntimeError("fixer exploded")

    monkeypatch.setattr(mod, "fix_motion", boom)
    with pytest.raises(RuntimeError, match="exploded"):
        run_dance(lab, tmp_path, margin=0.055)
    v = json.loads((out / "verdict.json").read_text())
    assert v["verdict"] == "ERROR"
    assert (v["margin"], v["accept_margin"], v["pull_back"]) == (0.055, 0.055, False)


@pytest.mark.parametrize(
    "env",
    [{"OUT": None}, {"ART": None}, {"OUT": ""}, {"ART": ""}, {"OUT": "", "ART": None}],
    ids=["no OUT", "no ART", "empty OUT", "empty ART", "both unusable"],
)
def test_run_sh_needs_out_and_art(tmp_path: Path, env: dict[str, str | None]) -> None:
    fake = tmp_path / "fakepy"
    fake.write_text(FAKE_PY)
    fake.chmod(0o755)
    other = tmp_path / "other"
    base = {
        **os.environ,
        "PY": str(fake),
        "OUT": str(tmp_path / "out"),
        "ART": str(other),
        "FAKE_LOG": str(tmp_path / "calls.log"),
    }
    for key, value in env.items():
        if value is None:
            base.pop(key)
        else:
            base[key] = value
    r = subprocess.run(["bash", str(RUN_SH)], env=base, capture_output=True, text=True)
    assert r.returncode == 2 and "OUT and ART are required" in r.stderr, r.stderr
    assert not (tmp_path / "calls.log").exists() and not other.exists()
    assert not (tmp_path / "out").exists()


@pytest.mark.parametrize("which", ["case 1", "case 4", "a round"])
def test_a_case_the_distance_check_cannot_judge_is_invalid(
    lab: Lab, tmp_path: Path, which: str
) -> None:
    lab.script = fixed_after_two_rounds
    why = "the distance check missed a recorded contact: a / b, step 7"
    lab.doubt = {
        "case 1": lambda hand, stem: why if (hand, stem) == ("default", "x") else None,
        "case 4": lambda hand, stem: why
        if (hand, stem) == ("default", "x_dex3.candidate")
        else None,
        "a round": lambda hand, stem: why if stem == "r0" else None,
    }[which]
    result = run_dance(lab, tmp_path)
    assert result["verdict"] == "INVALID"
    cases = result["cases"]
    bad = {"case 1": cases["1"], "case 4": cases.get("4"), "a round": None}[which]
    if bad is not None:
        assert bad["valid"] is False and bad["not_measured"] == why and bad["stretches"] is None
    assert not (tmp_path / "out" / "x_dex3.npz").exists()


def test_the_candidate_is_checked_before_a_pass_is_written(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    lab.script = fixed_after_two_rounds
    written: list[str] = []
    real = mod._write_verdict

    def recording(out: Path, name: str, v: str, **kw: Any) -> None:
        written.append(v)
        real(out, name, v, **kw)

    monkeypatch.setattr(mod, "_write_verdict", recording)

    def bad(snapshot: Path, cand: Path) -> None:
        raise RuntimeError("the candidate is not the snapshot")

    monkeypatch.setattr(mod, "check_candidate", bad)
    with pytest.raises(RuntimeError, match="not the snapshot"):
        run_dance(lab, tmp_path)
    assert "PASS" not in written and written[-1] == "ERROR"
    assert not (tmp_path / "out" / "report.json").exists()


@pytest.mark.parametrize("what", ["q", "fps", "other"])
def test_a_snapshot_with_values_that_are_not_finite_is_refused(tmp_path: Path, what: str) -> None:
    snap = motion_file(tmp_path / "snap.npz")
    with np.load(snap) as z:
        arrays = {k: z[k] for k in z.files}
    if what == "q":
        arrays["q"][4, 30] = np.nan
    elif what == "fps":
        arrays["fps"] = np.array(np.nan)
    else:
        arrays["extra"] = np.array([np.inf])
    np.savez(snap, **arrays)
    cand = tmp_path / "cand.npz"
    shutil.copy(snap, cand)  # byte-equal, so only the finite check can refuse it
    with pytest.raises(RuntimeError, match="not finite"):
        mod.check_candidate(snap, cand)


def test_a_snapshot_changed_before_the_rename_is_an_error_and_no_final_file(
    lab: Lab, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    lab.script = fixed_after_two_rounds
    real = mod._write_verdict

    def swapping(out: Path, name: str, verdict_: str, **extra: Any) -> None:
        real(out, name, verdict_, **extra)
        if verdict_ == "PASS":  # after everything is written, directly before the rename
            (out / "source.npz").write_bytes(b"another motion")

    monkeypatch.setattr(mod, "_write_verdict", swapping)
    with pytest.raises(RuntimeError, match="snapshot changed"):
        run_dance(lab, tmp_path)
    assert not (tmp_path / "out" / "x_dex3.npz").exists()


def test_a_link_at_the_snapshot_path_is_replaced_not_written_through(
    lab: Lab, tmp_path: Path
) -> None:
    lab.script = fixed_after_two_rounds
    out = tmp_path / "out"
    out.mkdir()
    target = tmp_path / "elsewhere.npz"
    target.write_bytes(b"not to be touched")
    (out / "source.npz").symlink_to(target)
    assert run_dance(lab, tmp_path)["verdict"] == "PASS"
    assert target.read_bytes() == b"not to be touched"
    assert not (out / "source.npz").is_symlink()


@pytest.mark.parametrize(
    ("kinds", "overall"),
    [
        ({"a": {"n": 3, "over_max_mm": float("nan")}, "b": {"n": 3, "over_max_mm": 60.0}}, 16.03),
        ({"a": {"n": 3, "over_max_mm": True}}, 16.03),
        ({"a": {"n": 3}}, 16.03),
        ({"a": {"n": 3, "over_max_mm": "7"}}, 16.03),
        ({"a": {"n": 0}}, 16.03),
        ({}, 16.03),
    ],
    ids=["a NaN and 60 mm", "a bool", "no value", "a string", "no kind with samples", "no kind"],
)
def test_the_gate_refuses_per_kind_maxima_that_are_not_numbers(
    lab: Lab, tmp_path: Path, kinds: dict[str, Any], overall: float
) -> None:
    clr = {"clearance_overestimate_m": overall / 1000, "kinds": kinds}
    with pytest.raises(RefusedError, match="clearance result"):
        run_dance(lab, tmp_path, gate={"clr": clr})
    assert not lab.plays


@needs_scene
def test_clearance_refuses_a_distance_that_nothing_certified(
    robots: tuple[DanceRobot, DanceRobot], monkeypatch: pytest.MonkeyPatch
) -> None:
    robot, dex = robots
    run, wall, states = moving_clearance(robot, 0.634)

    def uncertified_first(r: DanceRobot, q: NDArray[Any]) -> Any:
        g = gaps(r, q)
        flags = np.zeros(g.dist.shape, np.bool_)
        flags[0, KINDS.index("right_hand-body")] = True
        return dataclasses.replace(g, uncertified=flags)

    monkeypatch.setattr(mod, "gaps", uncertified_first)
    with pytest.raises(RefusedError, match="simulated hand distance"):
        clearance(run, wall, states, robot, dex)
