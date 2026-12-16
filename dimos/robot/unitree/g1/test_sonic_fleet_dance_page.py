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

"""The fleet dance page (fleet motion design 6.12, plan Task 11): its API calls the same fleet
methods as the MCP tools, shows the state, offers no engage/disengage/pause, binds one address."""

from __future__ import annotations

import re
import time
from typing import Any

from pydantic import ValidationError
import pytest
import requests

from dimos.robot.unitree.g1.fleet_test_support import (  # noqa: F401  (fixtures)
    DanceFleet,
    dance_fleet,
    dance_overrides,
    dance_robot_ids,
    free_port,
    three_hosts,
)
from dimos.robot.unitree.g1.sonic_fleet_dance_page import (
    PAGE,
    SonicFleetDancePage,
    SonicFleetDancePageConfig,
)
from dimos.robot.unitree.g1.test_fleet_motion_hosts import _call, _tools
from dimos.robot.unitree.g1.test_fleet_motion_sync_hosts import (
    ROBOTS,
    _ended,
    _run_done,
    _state,
    _until,
)
from dimos.robot.unitree.g1.test_sonic_motion_player import _kind

PAGE_PORT = free_port()


@pytest.fixture
def dance_extra() -> tuple[Any, ...]:
    return (SonicFleetDancePage.blueprint(host="127.0.0.1", port=PAGE_PORT),)


def _page(path: str, body: dict[str, Any] | None = None) -> requests.Response:
    url = f"http://127.0.0.1:{PAGE_PORT}{path}"
    if body is None:
        return requests.get(url, timeout=30)
    return requests.post(url, json=body, timeout=30)


def _shape(text: str) -> str:
    """A reply without its run id and measured numbers."""
    return re.sub(r"[0-9a-f]{8}|[+-]?\d+(\.\d+)?", "#", text)


def _kinds(fleet: DanceFleet, robot: str) -> set[str]:
    return {_kind(p) for _, p in fleet.deploys[robot].log}


def _one_sync_run(fleet: DanceFleet, play: Any, stop: Any) -> tuple[str, str]:
    for robot in ROBOTS:
        fleet.deploys[robot].log.clear()
    started = play()
    _until(lambda: all(_state(fleet, r) == "play" for r in ROBOTS), 20.0, 0.02)
    stopped = stop()
    for robot in ROBOTS:
        assert _ended(fleet, robot)["end_reason"] == "stopped_by_request"
    _run_done(fleet)
    return started, stopped


def test_page_and_mcp_give_the_same_result(dance_fleet: DanceFleet) -> None:
    _tools(dance_fleet.mcp_url)
    by_page = _one_sync_run(
        dance_fleet,
        lambda: _page("/api/play", {"robot": "all", "name": "wave", "music_robot": "224"}).json()[
            "reply"
        ],
        lambda: _page("/api/stop", {"robot": "all"}).json()["reply"],
    )
    page_kinds = {r: _kinds(dance_fleet, r) for r in ROBOTS}
    by_mcp = _one_sync_run(
        dance_fleet,
        lambda: _call(dance_fleet.mcp_url, "play_motion_all", name="wave", music_robot="224"),
        lambda: _call(dance_fleet.mcp_url, "stop_motion_all"),
    )
    print(f"\npage: {by_page}\nmcp:  {by_mcp}")
    assert by_page[0].startswith("Synchronized run")
    assert [_shape(t) for t in by_page] == [_shape(t) for t in by_mcp]
    assert page_kinds == {r: _kinds(dance_fleet, r) for r in ROBOTS}


def test_play_one_and_stop_one(dance_fleet: DanceFleet) -> None:
    reply = _page("/api/play", {"robot": "222", "name": "wave", "music": False}).json()["reply"]
    assert "started" in reply, reply
    _until(lambda: _state(dance_fleet, "222") == "play", 20.0, 0.02)
    assert _state(dance_fleet, "224") == "idle"
    assert "stopping" in _page("/api/stop", {"robot": "222"}).json()["reply"]
    assert _ended(dance_fleet, "222")["end_reason"] == "stopped_by_request"


def test_state_fields(dance_fleet: DanceFleet) -> None:
    state = _page("/api/fleet?refresh=1").json()
    assert set(state["robots"]) == set(ROBOTS)
    for robot in ROBOTS:
        entry = state["robots"][robot]
        assert entry["link"] == "ok"
        assert entry["status"]["engaged"] is True
        assert set(entry["motions"]) == {"wave", "lean", "flat"}
    assert state["same"] == {"flat": "yes", "lean": "yes", "wave": "yes"}
    (dance_fleet.kits["224"] / "music" / "wave_x1.wav").write_bytes(b"RIFF" + bytes(16))
    assert _page("/api/fleet?refresh=1").json()["same"]["wave"] == "no"
    assert _page("/api/fleet").json()["same"]["wave"] == "no"  # kept until the next refresh


def test_no_engage_pause_routes(dance_fleet: DanceFleet) -> None:
    for path in ("/api/engage", "/api/disengage", "/api/pause", "/engage"):
        assert _page(path, {"robot": "222"}).status_code == 404
    assert _page("/api/play", {"robot": "222"}).status_code == 400  # no name
    assert _page("/api/stop", {"robot": 222}).status_code == 400


@pytest.mark.parametrize("host", ["0.0.0.0", "::", "[::]", "", "0", "0.0", "0x0", "00"])
def test_refuses_all_interfaces(host: str) -> None:
    """ "0", "0.0" and "0x0" are also 0.0.0.0 when the server binds them."""
    with pytest.raises(ValidationError, match="binds one address"):
        SonicFleetDancePageConfig(host=host)


@pytest.mark.parametrize("host", ["127.0.0.1", "127.1", "localhost", "192.168.0.10"])
def test_takes_one_address(host: str) -> None:
    assert SonicFleetDancePageConfig(host=host).host == host


def test_run_shows_music_and_ended_members(dance_fleet: DanceFleet) -> None:
    reply = _page("/api/play", {"robot": "all", "name": "wave", "music": False})
    assert reply.json()["reply"].startswith("Synchronized run")
    _until(lambda: all(_state(dance_fleet, r) == "play" for r in ROBOTS), 20.0, 0.02)
    run = _page("/api/fleet").json()["run"]
    assert run["music"] is False and run["ended"] == {}
    _page("/api/stop", {"robot": "all"})
    _run_done(dance_fleet)
    run = _page("/api/fleet").json()["run"]
    assert run["ended"] == {r: "stopped_by_request" for r in ROBOTS}


def test_lost_robot_shows_how_old_its_status_is(dance_fleet: DanceFleet) -> None:
    _until(lambda: _page("/api/fleet").json()["robots"]["222"]["link"] == "ok", 10.0)
    dance_fleet.switch("222", drop_answers=True)
    try:
        _until(lambda: _page("/api/fleet").json()["robots"]["222"]["link"] == "lost", 5.0)
        time.sleep(1.0)
        robots = _page("/api/fleet").json()["robots"]
        assert robots["222"]["status_age_s"] >= 1.5  # lost after 0.8 s, then 1 s more
        assert robots["222"]["status"]["state"] == "idle"  # the last answer, still shown
        assert robots["224"]["link"] == "ok" and robots["224"]["status_age_s"] < 0.5
    finally:
        dance_fleet.switch("222")
    _until(lambda: _page("/api/fleet").json()["robots"]["222"]["link"] == "ok", 5.0)


def test_html_has_no_fleet_logic() -> None:
    script = PAGE.split("<script>", 1)[1]
    for word in ("sync_", "prepare", "commit", "keepalive", "engage", "pause"):
        assert word not in script.replace("engaged", ""), word
