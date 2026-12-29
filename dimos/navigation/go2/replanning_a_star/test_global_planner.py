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

from concurrent.futures import ThreadPoolExecutor
from itertools import count
import math
from threading import Event
import time

import numpy as np
import pytest
from pytest_mock import MockerFixture
from reactivex import operators as ops

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.msgs.nav_msgs.Path import Path
from dimos.navigation.base import NavigationState
from dimos.navigation.go2.replanning_a_star import global_planner
from dimos.navigation.go2.replanning_a_star.global_planner import GlobalPlanner
from dimos.navigation.go2.replanning_a_star.local_planner import LocalPlanner, PlannerState


def test_find_wide_path_with_start_inside_inflation() -> None:
    """A wall observed at the last moment can be so close that its inflation
    covers the robot's own cell (the robot drove there before the costmap
    caught up). Planning must still find a way out instead of failing."""

    resolution = 0.05
    grid = np.zeros((60, 60), dtype=np.int8)
    grid[20:40, 30] = 100  # wall at x=1.5m spanning y=1.0..2.0m
    costmap = OccupancyGrid(grid=grid, resolution=resolution, origin=Pose(), frame_id="world")

    planner = GlobalPlanner(robot_width=0.3, robot_rotation_diameter=0.6)
    planner.handle_global_costmap(costmap)

    # 7 cm in front of the wall: within the inflation radius
    # (robot_width * 1.1 / 2 = 0.165m), so the start cell is engulfed.
    robot = Vector3(1.43, 1.5, 0)
    # On the other side of the wall; the path must round a wall end.
    goal = Vector3(2.75, 1.5, 0)

    path = planner._find_wide_path(goal, robot)

    assert path is not None
    assert len(path.poses) > 0


def _walled(blocked: bool) -> OccupancyGrid:
    grid = np.zeros((60, 60), dtype=np.int8)
    if blocked:
        grid[:, 30] = 100  # a wall at x=1.5 m across the whole map
    return OccupancyGrid(grid=grid, resolution=0.05, origin=Pose(), frame_id="world")


def _planner_with_goal(blocked: bool) -> tuple[GlobalPlanner, list[bool], list[int]]:
    planner = GlobalPlanner(robot_width=0.3, robot_rotation_diameter=0.6)
    reached: list[bool] = []
    paths: list[int] = []
    planner.goal_reached.subscribe(lambda b: reached.append(b.data))
    planner.path.subscribe(lambda p: paths.append(len(p.poses)))
    planner.handle_global_costmap(_walled(blocked))
    planner.handle_odom(PoseStamped(position=Vector3(0.5, 1.5, 0), frame_id="world"))
    planner.handle_goal_request(PoseStamped(position=Vector3(2.5, 1.5, 0), frame_id="world"))
    return planner, reached, paths


def test_a_goal_without_a_path_is_kept_and_planned_once_the_way_clears() -> None:
    # Someone in the way when the goal was sent made the planner give up at once.
    planner, reached, paths = _planner_with_goal(blocked=True)
    assert planner._current_goal is not None and reached == []
    assert not any(paths), "no path published while blocked"

    planner.handle_global_costmap(_walled(blocked=False))
    planner._retry_no_path(planner._plan_id)

    assert paths[-1] > 0 and reached == []
    assert planner._no_path_since is None


def test_a_goal_without_a_path_is_given_up_after_the_retry_window() -> None:
    planner, reached, _ = _planner_with_goal(blocked=True)
    assert planner._no_path_since is not None
    planner._no_path_since -= planner._no_path_retry_window

    planner._retry_no_path(planner._plan_id)

    assert reached == [False]
    assert planner._current_goal is None


def test_a_stale_retry_does_not_restart_a_replacement_goal(mocker: MockerFixture) -> None:
    # The monitor picks a retry, then a new goal gets a path before the retry runs.
    planner, reached, paths = _planner_with_goal(blocked=True)
    stale_plan_id = planner._plan_id
    planner.handle_global_costmap(_walled(blocked=False))
    planner.handle_goal_request(PoseStamped(position=Vector3(2.0, 1.5, 0), frame_id="world"))
    start = mocker.spy(planner._local_planner, "start_planning")
    published = len(paths)

    planner._retry_no_path(stale_plan_id)

    start.assert_not_called()
    assert len(paths) == published and paths[-1] > 0 and reached == []


def test_safe_goal_shift_ignores_the_height_of_the_goal(mocker: MockerFixture) -> None:
    """A goal built from odometry sits at the height of the robot's body. Snapping
    it to a costmap cell moves it a few centimetres, which deserves no warning."""

    warning = mocker.patch.object(global_planner.logger, "warning")
    grid = np.zeros((60, 60), dtype=np.int8)
    costmap = OccupancyGrid(grid=grid, resolution=0.05, origin=Pose(), frame_id="world")
    planner = GlobalPlanner(robot_width=0.3, robot_rotation_diameter=0.6)
    planner.handle_global_costmap(costmap)

    safe_goal = planner._find_safe_goal(Vector3(1.52, 1.52, 0.29))

    assert safe_goal is not None
    assert (round(safe_goal.x, 2), round(safe_goal.y, 2)) == (1.5, 1.5)
    warning.assert_not_called()


def test_replan_near_the_goal_ignores_the_height_of_the_robot() -> None:
    """Within the replan tolerance of the goal the robot has arrived, however far
    its body is above a goal on the ground."""

    planner = GlobalPlanner(robot_width=0.3, robot_rotation_diameter=0.6)
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.52]))
    planner._current_goal = PoseStamped(position=[1.3, 1.0, 0.0])

    planner._replan_path()

    assert planner.is_goal_reached()


@pytest.fixture
def planner():
    planner = GlobalPlanner(robot_width=0.3, robot_rotation_diameter=0.6)
    yield planner
    planner.stop()


@pytest.fixture
def mapped_planner(planner: GlobalPlanner, mocker: MockerFixture) -> GlobalPlanner:
    planner.handle_global_costmap(
        OccupancyGrid(
            grid=np.zeros((50, 50), dtype=np.int8),
            resolution=0.1,
            origin=Pose(),
            frame_id="world",
        )
    )
    # Exercise path planning without starting the local controller thread.
    mocker.patch.object(LocalPlanner, "start_planning")
    return planner


@pytest.mark.parametrize("distance", [0.0, 0.3], ids=["in_place", "near_goal"])
@pytest.mark.parametrize(
    "robot_degrees, goal_degrees, arrived",
    [(-15, -179, False), (179, -179, True), (-179, 179, True)],
)
def test_replan_near_goal_checks_heading(
    mapped_planner: GlobalPlanner,
    distance: float,
    robot_degrees: float,
    goal_degrees: float,
    arrived: bool,
) -> None:
    planner = mapped_planner
    planner.handle_odom(
        PoseStamped(
            position=[1.0, 1.0, 0.3],
            orientation=Quaternion.from_euler(Vector3(0, 0, math.radians(robot_degrees))),
        )
    )
    planner.handle_goal_request(
        PoseStamped(
            position=[1.0 + distance, 1.0, 0.0],
            orientation=Quaternion.from_euler(Vector3(0, 0, math.radians(goal_degrees))),
        )
    )
    outcomes: list[bool] = []

    with planner.goal_reached.subscribe(lambda msg: outcomes.append(msg.data)):
        planner._replan_path()

    assert planner.is_goal_reached() == arrived
    assert outcomes == [True] * int(arrived)
    assert planner._replan_limiter.get_attempt() == int(not arrived)


@pytest.mark.parametrize(
    "wall_column, unknown, room", [(36, False, False), (36, True, False), (40, False, True)]
)
def test_a_turn_in_place_stays_in_place_or_is_refused(
    planner: GlobalPlanner, mocker: MockerFixture, wall_column: int, unknown: bool, room: bool
) -> None:
    """The safe-goal search needs rotation_diameter/2 of clearance. Beside a wall it
    moved the goal off the robot (up to 4 m away) and the short path lost the goal
    heading, so the robot walked or did nothing instead of turning. Now a turn stays
    at the robot, and is refused without room to turn, also on unseen floor."""
    grid = np.full((60, 60), -1 if unknown else 0, dtype=np.int8)
    grid[:, wall_column] = 100  # a wall 0.3 m (36) or 0.5 m (40) beside the robot at x=1.5 m
    planner.handle_global_costmap(
        OccupancyGrid(grid=grid, resolution=0.05, origin=Pose(), frame_id="world")
    )
    start = mocker.patch.object(LocalPlanner, "start_planning")
    planner.handle_odom(PoseStamped(position=[1.5, 1.5, 0.3]))

    planner.handle_goal_request(
        PoseStamped(
            position=[1.5, 1.5, 0.3],
            orientation=Quaternion.from_euler(Vector3(0, 0, math.radians(90))),
        )
    )

    if not room:
        start.assert_not_called()
        return
    (path,) = start.call_args.args
    (end,) = path.poses
    assert math.hypot(end.position.x - 1.5, end.position.y - 1.5) < 0.05
    assert math.isclose(end.orientation.euler[2], math.radians(90), abs_tol=1e-6)


def test_a_turn_in_place_counts_an_obstacle_from_the_robot_not_its_cell(
    planner: GlobalPlanner, mocker: MockerFixture
) -> None:
    """Robot at the far corner of its cell (1.549, 1.549): the cell 6 columns over and
    2 rows up is 0.26 m away at its nearest, inside the 0.3 m clearance; a disc of
    whole cells around the robot's cell (6^2 + 2^2 > 6^2) left it out."""
    grid = np.zeros((60, 60), dtype=np.int8)
    grid[32, 36] = 100
    planner.handle_global_costmap(
        OccupancyGrid(grid=grid, resolution=0.05, origin=Pose(), frame_id="world")
    )
    planner._reset_safe_goal_clearance()
    start = mocker.patch.object(LocalPlanner, "start_planning")
    planner.handle_odom(PoseStamped(position=[1.549, 1.549, 0.3]))

    planner.handle_goal_request(
        PoseStamped(
            position=[1.549, 1.549, 0.3],
            orientation=Quaternion.from_euler(Vector3(0, 0, math.radians(90))),
        )
    )

    start.assert_not_called()
    assert planner.get_goal_cancel_reason() == "GlobalPlanner: no room to turn in place"


def test_a_base_link_turn_is_placed_at_the_planner_pose(
    planner: GlobalPlanner, mocker: MockerFixture
) -> None:
    """The peer forwards a turn in base_link: the planner, not the peer, places it,
    so a correction between the two cannot make it a walk."""
    planner.handle_global_costmap(
        OccupancyGrid(
            grid=np.zeros((60, 60), dtype=np.int8), resolution=0.05, origin=Pose(), frame_id="world"
        )
    )
    start = mocker.patch.object(LocalPlanner, "start_planning")
    planner.handle_odom(
        PoseStamped(
            position=[1.5, 1.5, 0.3],
            orientation=Quaternion.from_euler(Vector3(0, 0, math.radians(30))),
        )
    )

    planner.handle_goal_request(
        PoseStamped(
            frame_id="base_link",
            orientation=Quaternion.from_euler(Vector3(0, 0, math.radians(60))),
        )
    )

    assert planner._goal_is_turn
    (path,) = start.call_args.args
    (end,) = path.poses
    assert math.hypot(end.position.x - 1.5, end.position.y - 1.5) < 0.05
    assert math.isclose(end.orientation.euler[2], math.radians(90), abs_tol=1e-6)


def test_a_base_link_turn_without_odometry_fails_with_a_reason(planner: GlobalPlanner) -> None:
    planner.handle_goal_request(PoseStamped(frame_id="base_link"))
    assert planner.get_goal_cancel_reason() == "GlobalPlanner: missing odometry"
    assert not planner.is_goal_reached()


def test_a_turn_at_the_odometry_origin_is_planned(
    planner: GlobalPlanner, mocker: MockerFixture
) -> None:
    """A Vector3 at (0, 0, 0) is falsy: the safe-goal check must test for None."""
    planner.handle_global_costmap(
        OccupancyGrid(
            grid=np.zeros((60, 60), dtype=np.int8),
            resolution=0.05,
            origin=Pose(position=Vector3(-1.5, -1.5, 0.0)),
            frame_id="world",
        )
    )
    start = mocker.patch.object(LocalPlanner, "start_planning")
    planner.handle_odom(PoseStamped(position=[0.0, 0.0, 0.0]))

    planner.handle_goal_request(
        PoseStamped(
            frame_id="base_link",
            orientation=Quaternion.from_euler(Vector3(0, 0, math.radians(90))),
        )
    )

    assert start.call_count == 1, planner.get_goal_cancel_reason()


def test_a_turn_that_drifts_off_its_spot_fails_while_running(
    planner: GlobalPlanner, mocker: MockerFixture
) -> None:
    """No replan comes for a slow 0.3 m drift (the deviation limit is 0.9 m), and the
    final rotation checks the heading only. The monitor fails the turn."""
    planner.handle_global_costmap(
        OccupancyGrid(
            grid=np.zeros((60, 60), dtype=np.int8), resolution=0.05, origin=Pose(), frame_id="world"
        )
    )
    mocker.patch.object(LocalPlanner, "start_planning")
    mocker.patch.object(LocalPlanner, "get_distance_to_path", return_value=0.3)
    planner.handle_odom(PoseStamped(position=[1.5, 1.5, 0.3]))
    planner.handle_goal_request(
        PoseStamped(
            position=[1.5, 1.5, 0.3],
            orientation=Quaternion.from_euler(Vector3(0, 0, math.radians(90))),
        )
    )
    planner.handle_odom(PoseStamped(position=[1.8, 1.5, 0.3]))
    planner.start()

    deadline = time.monotonic() + 2.0
    while planner.get_goal_cancel_reason() is None and time.monotonic() < deadline:
        time.sleep(0.02)
    assert planner.get_goal_cancel_reason() == global_planner.MOVED_OFF_TURN
    assert not planner.is_goal_reached()

    # A late "arrived" from the local planner does not make it reached either.
    planner._current_goal = PoseStamped(position=[1.5, 1.5, 0.3])
    planner._handle_stop_message("arrived")
    assert not planner.is_goal_reached()


@pytest.mark.parametrize("moved", [0.95, 0.3])
def test_a_turn_in_place_is_cancelled_not_walked_after_the_robot_moved(
    planner: GlobalPlanner, mocker: MockerFixture, moved: float
) -> None:
    """A replan (off-path deviation, obstacle) after the robot moved past the goal
    tolerance would plan a walk back to the turn's spot. It cancels the turn instead."""
    planner.handle_global_costmap(
        OccupancyGrid(
            grid=np.zeros((60, 60), dtype=np.int8), resolution=0.05, origin=Pose(), frame_id="world"
        )
    )
    start = mocker.patch.object(LocalPlanner, "start_planning")
    planner.handle_odom(PoseStamped(position=[1.5, 1.5, 0.3]))
    planner.handle_goal_request(
        PoseStamped(
            position=[1.5, 1.5, 0.3],
            orientation=Quaternion.from_euler(Vector3(0, 0, math.radians(90))),
        )
    )
    assert start.call_count == 1

    # Moved 0.95 m (off-path replan) or 0.3 m (within the 0.5 m arrival shortcut), and
    # turned to within 10 degrees of the goal heading.
    planner.handle_odom(
        PoseStamped(
            position=[1.5 + moved, 1.5, 0.3],
            orientation=Quaternion.from_euler(Vector3(0, 0, math.radians(80))),
        )
    )
    planner._replan_path("Robot veered off track")

    assert start.call_count == 1
    assert planner.get_goal_cancel_reason() == global_planner.MOVED_OFF_TURN


@pytest.mark.parametrize(
    "state, elapsed, attempts, failure",
    [
        ("path_following", 9, 1, None),
        ("initial_rotation", 9, 0, None),
        ("final_rotation", 9, 0, None),
        ("initial_rotation", 31, 0, "GlobalPlanner: initial rotation timed out"),
        ("final_rotation", 31, 0, "GlobalPlanner: final rotation timed out"),
    ],
)
def test_stationary_robot_replans_on_path_and_times_out_during_long_turns(
    mapped_planner: GlobalPlanner,
    mocker: MockerFixture,
    state: PlannerState,
    elapsed: int,
    attempts: int,
    failure: str | None,
) -> None:
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    planner.handle_goal_request(
        PoseStamped(
            position=[1.0, 1.0, 0.3], orientation=Quaternion.from_euler(Vector3(0, 0, math.pi))
        )
    )
    planner._local_planner._change_state(state)
    # One last odometry sample. The monitor must also catch a frozen heading.
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    clock = mocker.patch.object(global_planner, "time")
    clock.perf_counter.side_effect = count(0, elapsed)
    polls = iter([False, False, True])

    def monitor_tick(timeout: float) -> bool:
        if next(polls):
            planner._stop_planner.set()
        return False

    mocker.patch.object(planner._replan_event, "wait", side_effect=monitor_tick)
    planner._thread_entrypoint()

    assert not planner.is_goal_reached()
    assert not planner.is_goal_cancelled()
    assert planner._replan_limiter.get_attempt() == attempts
    assert planner.get_goal_cancel_reason() == failure
    assert planner.get_state() == (
        NavigationState.FOLLOWING_PATH
        if attempts == 0 and failure is None
        else NavigationState.IDLE
    )


def test_first_goal_does_not_log_cancellation_but_explicit_cancel_does(mapped_planner, mocker):
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    log = mocker.patch.object(global_planner.logger, "info")
    goal = PoseStamped(position=[1.0, 2.0, 0.0])

    planner.handle_goal_request(goal)

    log.assert_any_call("Got new goal", goal=str(goal))
    assert all(call.args != ("Cancelling goal.",) for call in log.call_args_list)

    planner.cancel_goal()

    log.assert_called_with(
        "Cancelling goal.",
        but_will_try_again=False,
        arrived=False,
        reason="GlobalPlanner.cancel_goal: cancellation requested",
        failed=False,
    )


@pytest.mark.parametrize("distance", [0.3, 2.0], ids=["near", "far"])
def test_goal_before_first_costmap_fails_and_can_be_retried(
    planner: GlobalPlanner, mocker: MockerFixture, distance: float
) -> None:
    start_planning = mocker.patch.object(LocalPlanner, "start_planning")
    warning = mocker.patch.object(global_planner.logger, "warning")
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    goal = PoseStamped(position=[1.0 + distance, 1.0, 0.3], frame_id="world")
    outcomes: list[bool] = []

    with planner.goal_reached.subscribe(lambda msg: outcomes.append(msg.data)):
        planner.handle_goal_request(goal)

        assert outcomes == [False]
        assert planner.get_state() == NavigationState.IDLE
        assert not planner.is_goal_reached()
        reason = "Missing global costmap: check that lidar data is arriving and mapping is running"
        assert planner.get_goal_cancel_reason() == reason
        warning.assert_called_once_with("Cannot handle goal request.", reason=reason)
        start_planning.assert_not_called()
        # The failed goal must be cleared, not left pending until a map arrives.
        planner.cancel_goal()
        assert outcomes == [False]

        planner.handle_global_costmap(
            OccupancyGrid(
                grid=np.zeros((50, 50), dtype=np.int8),
                resolution=0.1,
                origin=Pose(),
                frame_id="world",
            )
        )
        start_planning.assert_not_called()

        planner.handle_goal_request(goal)

        assert planner.get_goal_cancel_reason() is None
        start_planning.assert_called_once()
        path = start_planning.call_args.args[0]
        assert path.poses[-1].x == pytest.approx(goal.x)
        assert path.poses[-1].y == pytest.approx(goal.y)
        assert outcomes == [False]


@pytest.mark.parametrize(
    "boundary, reason",
    [
        ("_find_safe_goal", "GlobalPlanner: no safe goal found"),
        ("_find_wide_path", "GlobalPlanner: no path found to the goal"),
    ],
)
def test_path_failure_keeps_reason_after_repeated_stop(mapped_planner, mocker, boundary, reason):
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    mocker.patch.object(planner, boundary, return_value=None)
    mocker.patch.object(planner, "_no_path_retry_window", 0.0)  # fail at once
    log = mocker.spy(global_planner.logger, "info")

    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
    planner.cancel_goal(reason="Later external stop")

    assert planner.get_state() == NavigationState.IDLE
    assert not planner.is_goal_reached()
    assert not planner.is_goal_cancelled()
    assert planner.get_goal_cancel_reason() == reason
    log.assert_any_call(
        "Cancelling goal.", but_will_try_again=False, arrived=False, reason=reason, failed=True
    )


@pytest.mark.parametrize("failed", [False, True])
def test_overlapping_stop_preserves_first_outcome(mapped_planner, mocker, failed):
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
    planner._local_planner._change_state("path_following")
    outcomes = []
    log = mocker.spy(global_planner.logger, "info")

    # A second stop arrives while the first is notifying path subscribers.
    with (
        planner.path.pipe(ops.take(1)).subscribe(
            lambda _: planner.cancel_goal(reason="Later external stop")
        ),
        planner.goal_reached.subscribe(lambda msg: outcomes.append(msg.data)),
    ):
        planner.cancel_goal(reason="Original reason", failed=failed)

    assert planner.get_goal_cancel_reason() == "Original reason"
    assert planner.is_goal_cancelled() == (not failed)
    assert outcomes == [False]
    assert planner.get_state() == NavigationState.IDLE
    log.assert_any_call(
        "Cancelling goal.",
        but_will_try_again=False,
        arrived=False,
        reason="Original reason",
        failed=failed,
    )
    assert sum(call.args == ("Cancelling goal.",) for call in log.call_args_list) == 1


def test_repeated_stop_halts_active_controller_without_replacing_outcome(
    mapped_planner: GlobalPlanner,
) -> None:
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    planner.handle_goal_request(PoseStamped(position=[3.0, 1.0, 0.3]))
    outcomes: list[bool] = []
    with planner.goal_reached.subscribe(lambda msg: outcomes.append(msg.data)):
        planner.cancel_goal(reason="Original stop")
        planner._local_planner._change_state("path_following")
        planner.cancel_goal(reason="Later stop")

    assert planner.get_state() == NavigationState.IDLE
    assert planner.get_goal_cancel_reason() == "Original stop"
    assert outcomes == [False]


@pytest.mark.parametrize("resubmit", [False, True])
@pytest.mark.parametrize("route_found", [False, True])
def test_stop_during_route_search_discards_its_result(
    mapped_planner: GlobalPlanner, mocker: MockerFixture, resubmit: bool, route_found: bool
) -> None:
    planner = mapped_planner
    planner.handle_odom(PoseStamped(position=[1.0, 1.0, 0.3]))
    goal = PoseStamped(position=[3.0, 1.0, 0.3])
    searching, resume = Event(), Event()
    find_path = planner._find_wide_path
    start = mocker.patch.object(planner._local_planner, "start_planning")

    def search(target: Vector3, position: Vector3) -> Path | None:
        if not searching.is_set():
            searching.set()
            assert resume.wait(timeout=5)
            if not route_found:
                return None
        return find_path(target, position)

    mocker.patch.object(planner, "_find_wide_path", side_effect=search)
    paths: list[Path] = []
    outcomes: list[bool] = []
    with (
        planner.path.pipe(ops.filter(lambda path: bool(path.poses))).subscribe(paths.append),
        planner.goal_reached.subscribe(lambda msg: outcomes.append(msg.data)),
        ThreadPoolExecutor(max_workers=1) as worker,
    ):
        request = worker.submit(planner.handle_goal_request, goal)
        try:
            assert searching.wait(timeout=5)
            planner.cancel_goal(reason="Operator stop")
            if resubmit:
                planner.handle_goal_request(goal)
        finally:
            resume.set()
        request.result(timeout=5)

    assert start.call_count == len(paths) == int(resubmit)
    assert planner.get_goal_cancel_reason() == (None if resubmit else "Operator stop")
    assert outcomes == [False]
