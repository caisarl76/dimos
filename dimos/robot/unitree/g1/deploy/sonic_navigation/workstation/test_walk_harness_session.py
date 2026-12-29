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

"""Whole goal cases through run_session, with the peer host and walk agent faked.

The fakes answer the same JSON ops as peer_host.py and walk_agent.py and write the
peer's telemetry file; the operator's answers are scripted.
"""

import builtins
from collections.abc import Callable
from datetime import date
import json
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest

from dimos.robot.unitree.g1.deploy.sonic_navigation.workstation import walk_harness as walk

TOKEN = f"operator-ready-{date.today():%Y%m%d}"
RES, ORIGIN, SIZE = 0.05, (-3.0, -3.0), 120


class World:
    """Shared fake state: the costmap, the robot pose and the navigation phase."""

    def __init__(self, out: Path, *, plans: bool, waypoints: list[tuple[float, float]]) -> None:
        self.out = out
        self.plans = plans
        self.waypoints = waypoints
        self.grid = np.zeros((SIZE, SIZE), dtype=np.int8)
        # Map points, floor at z=0; None: a snapshot without them.
        self.points: np.ndarray | None = np.empty((0, 3), dtype=np.float32)
        self.grid_ts = 1.0  # the cloud's is 1.0: a later grid did not come from it
        self.pose = [0.0, 0.0, 0.0]
        self.phase = "idle"
        self.ops: list[str] = []
        self.walking = False
        self.stop = threading.Event()
        threading.Thread(target=self._telemetry, daemon=True).start()

    def box(self, ahead: tuple[float, float], left: tuple[float, float]) -> None:
        rows, cols = np.indices(self.grid.shape)
        x = ORIGIN[0] + (cols + 0.5) * RES
        y = ORIGIN[1] + (rows + 0.5) * RES
        inside = (x > ahead[0]) & (x < ahead[1]) & (y > left[0]) & (y < left[1])
        self.grid[inside] = 100

    def value(self, x: float, y: float) -> int:
        return int(self.grid[int((y - ORIGIN[1]) // RES), int((x - ORIGIN[0]) // RES)])

    def _telemetry(self) -> None:
        with (self.out / "peer-telemetry.jsonl").open("a", buffering=1) as stream:
            while not self.stop.wait(0.05):
                now = time.monotonic()
                stream.write(json.dumps({"peer_monotonic": now, "odom": [*self.pose, now]}) + "\n")

    def walk_to_goal(self) -> None:
        if not self.plans:
            return  # the planner finds no path: the robot stands
        with (self.out / "peer-telemetry.jsonl").open("a", buffering=1) as stream:
            stream.write(json.dumps({"peer_monotonic": time.monotonic(), "path_poses": 20}) + "\n")
        self.walking = True

        def run() -> None:
            for wx, wy in self.waypoints:
                while self.walking and math.dist(self.pose[:2], (wx, wy)) > 0.02:
                    x, y = self.pose[:2]
                    d = math.dist((x, y), (wx, wy))
                    step = min(0.05, d)
                    self.pose[0] += step * (wx - x) / d
                    self.pose[1] += step * (wy - y) / d
                    time.sleep(0.05)

        threading.Thread(target=run, daemon=True).start()


class FakePeer:
    def __init__(self, world: World) -> None:
        self.world = world

    def read(self, timeout: float) -> dict[str, Any]:
        return {"op": "ready"}

    def call(self, op: str, timeout: float = 10.0, **fields: Any) -> dict[str, Any]:
        w = self.world
        w.ops.append(op)
        if op == "costmap":
            values = [w.value(x, y) for x, y in fields["points"]]
            rows, cols = np.indices(w.grid.shape)
            dist = np.hypot(
                ORIGIN[0] + (cols + 0.5) * RES - w.pose[0],
                ORIGIN[1] + (rows + 0.5) * RES - w.pose[1],
            )
            near = int((w.grid[dist <= 0.5] >= 100).sum())
            summary = {"robot_cell": 0, "values": values, "occupied_within_0.5m": near}
            return {"op": op, "costmap": summary}
        if op == "snapshot":
            np.savez(
                fields["path"], grid=w.grid, origin=np.array(ORIGIN), resolution=RES,
                robot=np.array([*w.pose[:2], 0.0, w.pose[2]]), cloud_ts=1.0, grid_ts=w.grid_ts,
                **({} if w.points is None else {"points": w.points}),
            )  # fmt: skip
            return {"op": op, "saved": True}
        if op == "refresh_map":
            region = {"x": w.pose[0], "y": w.pose[1], "radius": 2.5, "floor": 0.0}
            return {"op": op, "region": region}
        if op == "record_lidar":
            Path(fields["path"]).write_bytes(b"npz")
            return {"op": op, "scans": 10 * fields["seconds"], "points": 0, "poses": 0}
        return {"op": op}

    def close(self, op: str) -> None:
        self.world.stop.set()


class FakeAgent:
    def __init__(self, world: World) -> None:
        self.world = world

    def read(self, timeout: float) -> dict[str, Any]:
        return {"op": "attach", "result": True}

    def call(self, op: str, timeout: float = 10.0, **fields: Any) -> dict[str, Any]:
        w = self.world
        w.ops.append(op)
        now = time.monotonic()
        if op == "status":
            navigation = {"phase": w.phase, "pose_ready": w.phase == "idle"}
            return {"op": op, "ready": True, "feedback_fresh": True, "navigation": navigation}
        if op == "begin":
            w.phase = "active"
            return {"op": op, "result": {"phase": "active"}}
        if op == "goal":
            w.walk_to_goal()
            return {"op": op, "result": True}
        if op == "end":
            w.walking, w.phase = False, "idle"
            return {"op": op, "monotonic": now}
        if op == "since":
            rows = [
                {"monotonic": now, "feedback": True, "mode": mode, "latched": False,
                 "applied_sequence": i, "phase": "active"}
                for i, mode in enumerate((0, 1, 0))
            ]  # fmt: skip
            return {"op": op, "rows": rows}
        return {"op": op, "monotonic": now}

    def close(self, op: str) -> None:
        pass


def run(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    answers: list[str],
    *,
    prior: tuple[str, ...],
    plans: bool = True,
    waypoints: list[tuple[float, float]] | None = None,
    box: bool = False,
    hold_s: float = 0.0,
    near: Callable[[World], None] | None = None,
) -> tuple[dict[str, Any], World]:
    earlier = tmp_path / "earlier"
    earlier.mkdir()
    cases = [{"name": n, "passed": True} for n in prior]
    (earlier / "results.json").write_text(
        json.dumps({"operator_ready": TOKEN, "pc2": "223", "cases": cases})
    )
    out = tmp_path / "session"
    worlds: list[World] = []

    def child(command: list[str], *args: Any, **kwargs: Any) -> Any:
        if command[0] == "peer":
            world = World(Path(command[1]), plans=plans, waypoints=waypoints or [(1.0, 0.0)])
            if box:
                world.box((1.1, 1.3), (-0.3, 0.3))
            if near:
                near(world)
            worlds.append(world)
            time.sleep(0.15)  # a few odometry rows before the first case
            return FakePeer(world)
        return FakeAgent(worlds[0])

    def observe_link(path: Path, stop: threading.Event, latest: dict[str, Any], pc2: str) -> None:
        while not stop.wait(0.05):
            latest.update(ready=True, monotonic=time.monotonic(), settled_for_s=1.0)

    script = iter(answers)

    def scripted(prompt: str = "") -> str:
        if prompt.startswith("Session open"):
            time.sleep(hold_s)  # the operator holds the agent request open
        return next(script)  # StopIteration: the harness asked more than the script holds

    monkeypatch.setattr(walk, "peer_command", lambda out, pc2: ["peer", str(out)])
    monkeypatch.setattr(walk, "agent_command", lambda out, pc2: ["agent"])
    monkeypatch.setattr(walk, "JsonLines", child)
    monkeypatch.setattr(walk, "observe_link", observe_link)
    monkeypatch.setattr(walk, "REFRESH_SETTLE_S", 0.0)
    monkeypatch.setattr(walk, "PLAN_WAIT_S", 1.5)
    monkeypatch.setattr(builtins, "input", scripted)
    walk.run_session(
        SimpleNamespace(
            operator_ready=TOKEN,
            pc2="223",
            extrinsic_acceptance=walk.HERE / "extrinsic-acceptance-223.json",
            output=out,
            prior_session=[earlier],
            ignore_rear_occupancy=False,
        )
    )
    return json.loads((out / "results.json").read_text()), worlds[0]


CURVES = ("idle", "operator_stop", "forward_020", "curve_left_020", "curve_right_020")


def test_goal_1m_refreshes_the_map_before_the_pre_check_and_walks(tmp_path, monkeypatch) -> None:
    results, world = run(
        tmp_path, monkeypatch, ["goal_1m", "y", "walked 1 m", "y", "quit"], prior=CURVES
    )
    (record,) = results["cases"]
    assert record["passed"], record
    assert record["refresh"]["region"] is not None and record["reached_s"] is not None
    # Refresh, then the pre-check costmap, then begin and the goal.
    ops = [op for op in world.ops if op in ("refresh_map", "costmap", "begin", "goal")]
    assert ops == ["refresh_map", "costmap", "begin", "goal"]


def _near_object(world: World, *, height: float | None) -> None:
    """Occupied cells 0.2-0.3 m ahead, 0.35-0.45 m right: off the probed line ahead."""
    world.box((0.2, 0.3), (-0.45, -0.35))
    if height is not None:
        world.points = np.array([[0.25, -0.4, 0.0], [0.25, -0.4, height]], dtype=np.float32)


def test_near_cells_without_lidar_points_are_refreshed_once_then_ignored(
    tmp_path, monkeypatch
) -> None:
    results, world = run(
        tmp_path,
        monkeypatch,
        ["goal_1m", "y", "walked 1 m", "y", "quit"],
        prior=CURVES,
        near=lambda w: _near_object(w, height=None),
    )
    (record,) = results["cases"]
    assert record["passed"], record
    assert record["near_ignored"] and record["near_refresh"]["region"] is not None
    assert all(c["points"] == 0 for c in record["near_cells"]) and record["near_cells"]
    # Both checks are kept: the first under near_first, the second in the record.
    assert record["near_first"]["near_cells"] and record["snapshot"].endswith("-near.npz")
    assert not record["near_first"]["snapshot"].endswith("-near.npz")
    ops = [op for op in world.ops if op in ("refresh_map", "costmap", "begin", "goal")]
    assert ops == ["refresh_map", "costmap", "refresh_map", "costmap", "begin", "goal"]


def test_near_cells_without_snapshot_points_are_refused(tmp_path, monkeypatch) -> None:
    def no_points(world: World) -> None:
        _near_object(world, height=None)
        world.points = None

    results, world = run(
        tmp_path, monkeypatch, ["goal_1m", "y", "quit"], prior=CURVES, near=no_points
    )
    (record,) = results["cases"]
    assert "no map points" in record["error"] and "goal" not in world.ops, record


@pytest.mark.parametrize("grid_ts", [0.5, 2.0])
def test_near_cells_from_another_map_than_the_points_are_refused(
    tmp_path, monkeypatch, grid_ts
) -> None:
    def newer_grid(world: World) -> None:
        _near_object(world, height=None)
        world.grid_ts = grid_ts

    results, world = run(
        tmp_path, monkeypatch, ["goal_1m", "y", "quit"], prior=CURVES, near=newer_grid
    )
    (record,) = results["cases"]
    assert "not the ones its grid" in record["error"] and "goal" not in world.ops, record


def test_near_cells_missing_from_the_later_snapshot_are_refused(tmp_path, monkeypatch) -> None:
    """The summary counts near cells, the snapshot read after it has none: refused at
    once, not refreshed (a clear second summary would leave it unexplained)."""
    monkeypatch.setattr(walk, "near_cell_evidence", lambda *args, **kwargs: [])
    results, world = run(
        tmp_path,
        monkeypatch,
        ["goal_1m", "y", "quit"],
        prior=CURVES,
        near=lambda w: _near_object(w, height=None),
    )
    (record,) = results["cases"]
    assert "shows none" in record["error"] and "goal" not in world.ops, record
    assert world.ops.count("refresh_map") == 1, world.ops


@pytest.mark.parametrize(
    "answer, walks", [("n", True), ("y", False), ("", False), ("N", False), (" n", False)]
)
def test_near_cells_the_lidar_sees_go_to_the_operator(tmp_path, monkeypatch, answer, walks) -> None:
    script = ["goal_1m", "y", answer, *(["walked 1 m", "y"] if walks else []), "quit"]
    results, world = run(
        tmp_path, monkeypatch, script, prior=CURVES, near=lambda w: _near_object(w, height=0.7)
    )
    (record,) = results["cases"]
    assert record["near_operator_answer"] == answer and "near_refresh" not in record
    seen = [c for c in record["near_cells"] if c["points"]]
    assert seen and max(c["top_m"] for c in seen) == pytest.approx(0.7, abs=1e-3)
    assert ("goal" in world.ops) is walks
    if walks:
        assert record["near_override"] is True and record["passed"], record
    else:
        assert "seen by the lidar" in record["error"], record


def test_agent_session_opens_a_session_and_sends_no_goal_of_its_own(tmp_path, monkeypatch) -> None:
    results, world = run(
        tmp_path,
        monkeypatch,
        ["agent_session", "y", "", "agent walked", "y", "quit"],
        prior=(*CURVES, "goal_1m"),
    )
    (record,) = results["cases"]
    # The pass follows the native walk record (the fake native feedback walks), not a
    # harness goal.
    assert record["passed"] is record["native"]["walked"] and record["held_s"] >= 0.0, record
    # Same admission as a goal case; the goals are the agent's, and the session is ended.
    ops = [op for op in world.ops if op in ("refresh_map", "costmap", "begin", "goal", "end")]
    assert ops == ["refresh_map", "costmap", "begin", "end"]
    # Once the request is held (after tele_stop) nothing goes on the one-command-at-a-time
    # channel before the operator's end.
    assert world.ops[world.ops.index("end") - 1] == "tele_stop", world.ops
    # The harness never knew the agent's goals: no metrics against a goal it did not send.
    assert "goal_xy" not in record and "final_error_m" not in record, record
    assert "max_cross_track_m" not in record and record["closed_itself_s"] is None


def test_agent_session_turn_in_place_passes_without_walking(tmp_path, monkeypatch) -> None:
    """turn_in_place is an idle facing change (native mode 0), not a walk. A left and a
    right turn end where they started."""
    original = FakeAgent.call

    def call(self, op, timeout=10.0, **fields):  # type: ignore[no-untyped-def]
        if op == "end":
            for turn in (90, -90):  # the agent turned the robot left, then back right
                self.world.pose[2] += math.radians(turn)
                time.sleep(0.15)  # odometry rows of each heading
        reply = original(self, op, timeout, **fields)
        if op == "since":
            reply["rows"] = [{**row, "mode": 0} for row in reply["rows"]]
        return reply

    monkeypatch.setattr(FakeAgent, "call", call)
    results, _ = run(
        tmp_path,
        monkeypatch,
        ["agent_session", "y", "", "agent turned", "y", "quit"],
        prior=(*CURVES, "goal_1m"),
    )
    (record,) = results["cases"]
    assert not record["native"]["walked"] and record["passed"], record
    assert record["max_turn_deg"] == pytest.approx(90, abs=1)


def test_agent_session_end_does_not_wait_behind_a_stalled_status(tmp_path, monkeypatch) -> None:
    stalled = threading.Event()
    original = FakeAgent.call

    def call(self, op, timeout=10.0, **fields):  # type: ignore[no-untyped-def]
        ops = self.world.ops
        if op == "status" and "tele_stop" in ops and "end" not in ops:  # while held only
            stalled.set()
            time.sleep(timeout)  # a status RPC that hangs until the channel's read timeout
        return original(self, op, timeout, **fields)

    monkeypatch.setattr(FakeAgent, "call", call)
    results, world = run(
        tmp_path,
        monkeypatch,
        ["agent_session", "y", "", "agent walked", "y", "quit"],
        prior=(*CURVES, "goal_1m"),
        hold_s=1.2,
    )
    (record,) = results["cases"]
    # Enter after 1.2 s; the end follows at once, not after a 10 s status read.
    assert not stalled.is_set() and record["held_s"] < 2.0, record


def test_goal_without_clearance_is_refused_before_begin(tmp_path, monkeypatch) -> None:
    results, world = run(tmp_path, monkeypatch, ["goal_1m", "n", "quit"], prior=CURVES)
    (record,) = results["cases"]
    assert not record["passed"] and record["refresh"] is None
    assert record["error"] == "goal refused before begin: operator did not confirm clearance"
    assert "refresh_map" not in world.ops and "begin" not in world.ops


def test_goal_with_no_path_ends_after_the_plan_wait(tmp_path, monkeypatch) -> None:
    results, world = run(
        tmp_path,
        monkeypatch,
        ["goal_1m", "y", "stood still", "n", "quit"],
        prior=CURVES,
        plans=False,
    )
    (record,) = results["cases"]
    assert not record["passed"] and record["error"] == "the planner found no path to the goal"
    assert record["events"]["no_plan"] >= walk.PLAN_WAIT_S and record["reached_s"] is None
    assert "end" in world.ops  # the request was ended, the robot handed back


def test_goal_detour_sees_the_box_in_the_corridor_and_passes_clear(tmp_path, monkeypatch) -> None:
    results, _ = run(
        tmp_path,
        monkeypatch,
        ["goal_detour", "", "y", "went round the box", "y", "quit"],
        prior=(*CURVES, "goal_1m"),
        waypoints=[(1.2, 0.75), (2.0, 0.0)],
        box=True,
    )
    (record,) = results["cases"]
    # The fake peer publishes its plan before the goal's reply returns, as a real peer
    # may: the plan still counts (it was missed when timed from the reply).
    assert record["passed"], record
    assert "planned" in record["events"] and record["clearance_m"] >= walk.MIN_CLEARANCE_M


def test_record_lidar_records_a_window_without_moving_the_robot(tmp_path, monkeypatch) -> None:
    results, world = run(
        tmp_path, monkeypatch, ["record_lidar", "y", "stood 1 m ahead, then left", "quit"], prior=()
    )
    (record,) = results["cases"]
    assert record["passed"] and record["scans"] == 10 * walk.CASES["record_lidar"].seconds
    assert (tmp_path / "session" / record["recording"]).exists()
    assert record["note"] == "stood 1 m ahead, then left"
    assert "begin" not in world.ops and "goal" not in world.ops
