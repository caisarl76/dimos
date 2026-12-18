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

"""Two robots wave together, in MuJoCo (offline, before the hardware wave test; event sync plan).

Per robot: the SONIC v1.1 encoder/decoder and a floor-standing MuJoCo G1 (physics_peer.py), the
input code of that robot's deploy (controller_standin: 222 e182107, 224 a9d20b2) and a motion
Executor with the event endpoint (event_executor.py). EventFleet starts both from the approved
table of the hardware test. 224's clock is set 0.2 s ahead and corrected, as 224 has no NTP.
Run by run-wave.sh in a network namespace with only lo.

    wave_cases.py --standin-224 B --standin-222 B --motion-224 wave_x3.npz
        --motion-222 wave_x3_dex3.npz --pairs wave-pairs.json --model-dir M --scene S --out D
"""

from __future__ import annotations

import argparse
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
from typing import Any

import event_cases as E  # noqa: N812
import numpy as np
from numpy.typing import NDArray
import requests

from dimos.robot.unitree.g1.event_sync import EventFleet
from dimos.robot.unitree.g1.sonic_arm_reference import MOTOR_NAMES

HERE = Path(__file__).resolve().parent
OFFSETS = {"224": 0.2}
FALL_Z, FALL_TILT = 0.5, 45.0  # pelvis lower or body tilted more: fallen
GROUPS = {"legs": slice(0, 12), "waist": slice(12, 15), "arms": slice(15, 29)}  # motor order
SKEW_LIMIT_S = 0.050


class WaveStack(E.Stack):
    """As E.Stack, with physics instead of the stand-in's own feedback and no music."""

    fleet: EventFleet | None  # type: ignore[assignment]

    def __init__(self, out: Path) -> None:  # starts nothing, so close() always follows start()
        self.out, self.offsets = out, OFFSETS
        self.procs: dict[str, subprocess.Popen[bytes]] = {}
        self.fleet = None

    def start(self, args: argparse.Namespace) -> None:
        out = self.out
        env = {**os.environ, "PYTHONPATH": str(E.REPO)}
        motions = {"224": args.motion_224, "222": args.motion_222}
        standins = {"224": args.standin_224, "222": args.standin_222}
        for robot in E.ROBOTS:
            d, p = out / robot, E.BASE[robot]
            (d / "kit" / "motion").mkdir(parents=True)
            shutil.copy(motions[robot], d / "kit" / "motion" / motions[robot].name)
            switches = {"clock_offset_s": OFFSETS[robot]} if robot in OFFSETS else {}
            (d / "switches.json").write_text(json.dumps(switches))
            cmd = [sys.executable, str(HERE / "physics_peer.py"),
                   "--obs-bind", f"tcp://127.0.0.1:{p + 5}", "--feedback", f"tcp://127.0.0.1:{p + 1}",
                   "--model-dir", str(args.model_dir), "--scene", str(args.scene),
                   "--log", str(d / "physics.npz"), *(["--cuda"] if args.cuda else [])]  # fmt: skip
            self._spawn(f"physics_{robot}", cmd, d, env)
        for robot in E.ROBOTS:
            log = out / robot / f"physics_{robot}.out"
            if self.wait(lambda log=log: "ready" in log.read_text(), 90, 0.1) is None:  # type: ignore[misc]
                raise TimeoutError(f"physics {robot} not ready: {log.read_text()[-300:]}")
        for robot in E.ROBOTS:
            d, p = out / robot, E.BASE[robot]
            cmd = [str(standins[robot]), "--port", str(p), "--feedback-port", "0", "--reserve", "46",
                   "--obs-endpoint", f"tcp://127.0.0.1:{p + 5}", "--log", str(d / "standin.log")]  # fmt: skip
            if robot == "222":
                cmd += ["--harness-planner-hold", "1"]
            self._spawn(f"standin_{robot}", cmd, d)
            cmd = [sys.executable, str(E.HERE / "event_executor.py"), "--kit", str(d / "kit"),
                   "--port", str(p), "--feedback-port", str(p + 1), "--event-port", str(p + 2),
                   "--local-port", str(p + 3), "--switches", str(d / "switches.json")]  # fmt: skip
            if robot == "222":  # Dex3 hands: its _dex3 motions play only with fists
                cmd += ["--hand-pose", "fist"]
            self._spawn(f"executor_{robot}", cmd, d, env)
        for robot in E.ROBOTS:
            self.wait_event(f"executor_{robot}", "engaged", 30)
        self.urls = {r: f"http://127.0.0.1:{E.BASE[r] + 2}" for r in E.ROBOTS}
        self.fleet = EventFleet(urls=self.urls, pairs_file=args.pairs, correct_clock=True,
                                show_robot=None, lost_give_up_s=3.0)  # fmt: skip
        self.fleet.start()

    def close(self) -> None:
        try:
            if self.fleet is not None:
                self.fleet.stop()
        finally:  # every child this stack started, also after a partial start
            for name, proc in self.procs.items():
                if proc.poll() is None:
                    proc.send_signal(
                        signal.SIGTERM if name.startswith("executor") else signal.SIGKILL
                    )
            for proc in self.procs.values():
                try:
                    proc.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()

    def physics_logs(self) -> dict[str, dict[str, NDArray[Any]]]:
        logs = {}
        for robot in E.ROBOTS:
            self.procs[f"physics_{robot}"].send_signal(signal.SIGTERM)
        for robot in E.ROBOTS:
            self.procs[f"physics_{robot}"].wait(timeout=20)
            with np.load(self.out / robot / "physics.npz") as z:
                logs[robot] = {k: z[k] for k in z.files}
        return logs


def realtime(t: NDArray[Any], backlog: NDArray[Any]) -> dict[str, Any]:
    """The physics kept to the wall clock while it ran the motion (pose mode): no pause, no burst
    after one, and the simulated time never more than 40 ms off the real time. The handover back
    to the planner is reported apart (handover_gap_ms): there this process computes the planner's
    idle pose on the CPU inside the tick, about 90 ms; the deploy does it in its own thread."""
    gap = np.diff(t)
    drift = np.abs((t - t[0]) - 0.02 * np.arange(len(t)))
    return {
        "max_gap_ms": round(float(gap.max()) * 1000, 1),
        "max_time_drift_ms": round(float(drift.max()) * 1000, 1),
        "backlog_ticks": int((backlog > 0).sum()),
        "realtime_ok": bool(gap.max() <= 0.040 and drift.max() <= 0.040),
    }


def waved(z: dict[str, NDArray[Any]]) -> dict[str, Any]:
    """The robot did the wave, not a still or stalled pose: the pose reference went on frame by
    frame, and each arm joint the wave moves by 0.5 rad or more was measured over at least 40 %
    of that range, its velocity following the reference's (correlation at the best lag, 0.5 s at
    most, at least 0.6). The limits reject a still or stalled robot; they do not grade the policy,
    which follows fast arm moves over about 60-80 % of their range."""
    on = np.flatnonzero(z["motion"] & (z["flag"] == 0) & ~np.isnan(z["ref_q"]).any(axis=1))
    on = on[z["t"][on] >= z["t"][on[0]] + 2.0]  # after the hold
    ref, q = z["ref_q"][on][:, GROUPS["arms"]], z["q"][on][:, GROUPS["arms"]]
    big = np.flatnonzero(np.ptp(ref, axis=0) >= 0.5)
    if big.size == 0:
        return {"waved_ok": False, "moving_joints": 0}
    ratio = np.ptp(q[:, big], axis=0) / np.ptp(ref[:, big], axis=0)
    vr, vq = np.diff(ref[:, big], axis=0), np.diff(q[:, big], axis=0)
    corr = max(
        float(np.corrcoef(vr[: len(vr) - k].ravel(), vq[k:].ravel())[0, 1]) for k in range(26)
    )
    return {
        "moving_joints": int(big.size),
        "range_ratio_min": round(float(ratio.min()), 2),
        "follow_corr": round(corr, 3),
        "held_ticks": int(z["held"][on].sum()),
        "waved_ok": bool(ratio.min() >= 0.4 and corr >= 0.6),
    }


def body_skew(
    logs: dict[str, dict[str, NDArray[Any]]], t0: float, t1: float
) -> tuple[float, float]:
    """How much later 222's simulated arms move than 224's (s): the shift that makes the
    measured arm velocities of the two robots agree best in [t0, t1]; and their correlation at
    that shift, so a weak match is not taken for a small skew. Same host clock."""
    grid = np.arange(t0 + 0.5, t1 - 0.5, 0.001)

    def arms(robot: str, shift: float) -> NDArray[np.float64]:
        t, dq = logs[robot]["t"], logs[robot]["dq"][:, GROUPS["arms"]]
        return np.stack([np.interp(grid + shift, t, dq[:, j]) for j in range(dq.shape[1])])

    ref = arms("224", 0.0)
    shifts = np.arange(-0.3, 0.3005, 0.002)
    cost = [float(np.mean((arms("222", float(s)) - ref) ** 2)) for s in shifts]
    best = float(shifts[int(np.argmin(cost))])
    return best, float(np.corrcoef(arms("222", best).ravel(), ref.ravel())[0, 1])


def measure(z: dict[str, NDArray[Any]]) -> dict[str, Any]:
    t, q, dq = z["t"], z["q"], z["dq"]
    active = z["motion"] & (z["flag"] == 0) & ~np.isnan(z["ref_q"]).any(axis=1)
    if not active.any():
        return {"moved": False}
    first = int(np.flatnonzero(active)[0])
    last = int(np.flatnonzero(active)[-1])
    ran = t >= t[first]
    err = np.abs(z["ref_q"][active] - q[active])
    step = np.abs(z["ref_q"][first] - q[max(first - 1, 0)])
    entry = (t >= t[first]) & (t < t[first] + 1.0)
    rest = (t >= t[first] - 1.5) & (t < t[first] - 0.5)
    return {
        "moved": True,
        "fell": bool(((z["pelvis_z"] < FALL_Z) | (z["tilt"] > FALL_TILT))[ran].any()),
        "max_tilt_deg": round(float(z["tilt"][ran].max()), 2),
        "min_pelvis_z_m": round(float(z["pelvis_z"][ran].min()), 3),
        "back_in_planner": int(z["flag"][-1]) == 1,
        "arm_body_contact_ticks": int((z["arm_body"][ran] > 0).sum()),
        "arm_arm_contact_ticks": int((z["arm_arm"][ran] > 0).sum()),
        "tracking_p95_rad": {g: round(float(np.percentile(err[:, j].max(axis=1), 95)), 3)
                             for g, j in GROUPS.items()},
        # The start jump: the first pose reference against the joints just before it, and the
        # fastest measured joint in the second after it (and while standing before it).
        "start_step_rad": {g: round(float(step[j].max()), 3) for g, j in GROUPS.items()},
        "start_step_joint": MOTOR_NAMES[int(np.argmax(step))],
        "start_peak_vel": {g: round(float(np.abs(dq[entry][:, j]).max()), 2)
                           for g, j in GROUPS.items()},
        "standing_peak_vel": round(float(np.abs(dq[rest]).max()), 2) if rest.any() else None,
        "wave_peak_arm_vel": round(float(np.abs(dq[active][:, GROUPS["arms"]]).max()), 2),
        **realtime(t[first : last + 1], z["backlog"][first : last + 1]),
        "handover_gap_ms": round(float(np.diff(t[last:]).max()) * 1000, 1),
    }  # fmt: skip


def run(args: argparse.Namespace, name: str, act: Callable[[WaveStack], dict[str, Any]],
        ends: dict[str, str]) -> dict[str, Any]:  # fmt: skip
    d = args.out / name
    shutil.rmtree(d, ignore_errors=True)
    s = WaveStack(d)
    try:
        s.start(args)
        assert s.fleet is not None
        time.sleep(2.0)
        reply = s.fleet.play_song("wave")
        if "starts in" not in reply or "no music" not in reply:
            return {"reply": reply, "pass": False}
        E._both_play(s)
        t0 = time.monotonic()
        extra = act(s)
        report = s.done(40.0)
        t1 = time.monotonic()
        time.sleep(2.0)
        lasts = {r: (s.status(r) or {}).get("last") for r in E.ROBOTS}
        logs = s.physics_logs()
        stands = {r: "stop=1" in (s.out / r / f"standin_{r}.out").read_text() for r in E.ROBOTS}
    finally:
        s.close()
    r: dict[str, Any] = {"reply": reply, "results": report.get("results"), "why": report.get("why"),
                         "start_skew_s": s.true_skew(report), "report_skew": report.get("skew"),
                         "clock": report.get("clock"), **extra}  # fmt: skip
    if name == "full":
        r["body_skew_s"], r["body_skew_corr"] = body_skew(logs, t0, t1 - 4.0)
        r["waved"] = {k: waved(v) for k, v in logs.items()}
    r["end_reason"] = {k: (v or {}).get("end_reason") for k, v in lasts.items()}
    r["deploy_stopped_itself"] = stands
    r["robots"] = {k: measure(v) for k, v in logs.items()}
    checks = {
        "both confirmed": r["results"] == {"224": "confirmed", "222": "confirmed"},
        "end reasons": r["end_reason"] == ends,
        "start skew": r["start_skew_s"] is not None and r["start_skew_s"] <= SKEW_LIMIT_S,
        "body skew": name != "full"
        or (abs(r["body_skew_s"]) <= SKEW_LIMIT_S and r["body_skew_corr"] >= 0.8),
        "waved": name != "full" or all(x["waved_ok"] for x in r["waved"].values()),
        "no deploy self-stop": not any(stands.values()),
        "no fall": all(x.get("fell") is False for x in r["robots"].values()),
        "back in the planner": all(x.get("back_in_planner") for x in r["robots"].values()),
        "real time": all(x.get("realtime_ok") for x in r["robots"].values()),
        "stop spread": r.get("other_stops_after_s", 0.0) is not None
        and r.get("other_stops_after_s", 0.0) <= 1.0,
    }
    r["checks"] = checks
    r["pass"] = all(checks.values())
    return r


def full(_: WaveStack) -> dict[str, Any]:
    return {}


def stop_222(s: WaveStack) -> dict[str, Any]:
    time.sleep(4.0)
    t0 = time.monotonic()  # before the request: its own wait for the stop to apply counts
    with ThreadPoolExecutor(1) as pool:
        asked = pool.submit(requests.post, f"http://127.0.0.1:{E.BASE['222'] + 3}/stop", timeout=2)
        times = s.stop_times(E.ROBOTS, t0, 3.0)
        asked.result().raise_for_status()
    return {"stop_after_s": times, "other_stops_after_s": times["224"]}


def stop_all(s: WaveStack) -> dict[str, Any]:
    time.sleep(4.0)
    assert s.fleet is not None
    t0 = time.monotonic()
    with ThreadPoolExecutor(1) as pool:
        asked = pool.submit(s.fleet.stop_motion_all)
        times = s.stop_times(E.ROBOTS, t0, 3.0)
        asked.result()
    late = [v for v in times.values() if v is not None]
    return {"stop_after_s": times, "other_stops_after_s": max(late) if len(late) == 2 else None}


def main() -> None:
    a = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    for f in (
        "standin-224",
        "standin-222",
        "motion-224",
        "motion-222",
        "pairs",
        "model-dir",
        "scene",
        "out",
    ):
        a.add_argument(f"--{f}", type=Path, required=True)
    a.add_argument("--cases", default="full,stop_222,stop_all")
    a.add_argument("--cuda", action="store_true", help="policy on the GPU (CUDA_VISIBLE_DEVICES)")
    args = a.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    cases: dict[str, tuple[Callable[[WaveStack], dict[str, Any]], dict[str, str]]] = {
        "full": (full, {"224": "completed", "222": "completed"}),
        "stop_222": (stop_222, {"224": "stopped_by_request", "222": "stopped_local"}),
        "stop_all": (stop_all, {"224": "stopped_by_request", "222": "stopped_by_request"}),
    }
    results: dict[str, Any] = {}
    for name in args.cases.split(","):
        try:
            results[name] = run(args, name, *cases[name])
        except Exception as error:
            results[name] = {"pass": False, "error": f"{type(error).__name__}: {error}"}
        print(f"{name}: {'PASS' if results[name]['pass'] else 'FAIL'}", flush=True)
        (args.out / "wave-results.json").write_text(
            json.dumps(results, indent=2, default=str) + "\n"
        )
    if not all(r["pass"] for r in results.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
