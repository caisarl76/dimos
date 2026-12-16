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

"""The fleet dance page in a real browser: buttons send the music settings of the moment they
are pressed, and old state looks old. Needs the browser-tests group (Playwright) and Chromium,
or Google Chrome."""

from __future__ import annotations

from collections.abc import Iterator
from typing import Any

import pytest

pytest.importorskip("playwright")

from playwright.sync_api import Error, Page, Request, expect, sync_playwright

from dimos.robot.unitree.g1.fleet_test_support import (  # noqa: F401  (fixtures)
    DanceFleet,
    dance_fleet,
    dance_overrides,
    dance_robot_ids,
    three_hosts,
)
from dimos.robot.unitree.g1.test_fleet_motion_sync_hosts import (
    ROBOTS,
    _ended,
    _run_done,
    _state,
    _until,
)
from dimos.robot.unitree.g1.test_sonic_fleet_dance_page import (  # noqa: F401  (fixture)
    PAGE_PORT,
    _page,
    dance_extra,
)

pytestmark = pytest.mark.web_browser


@pytest.fixture
def page() -> Iterator[Page]:
    with sync_playwright() as p:
        try:
            browser = p.chromium.launch()
        except Error:  # no Playwright Chromium here: the installed Google Chrome
            browser = p.chromium.launch(channel="chrome")
        page = browser.new_page()
        page.on("pageerror", lambda error: print(f"page error: {error}"))
        page.on("console", lambda message: print(f"page console: {message.text}"))
        yield page
        browser.close()


def _open(page: Page) -> list[Any]:
    """Open the page; the returned list fills with the bodies the page posts."""
    sent: list[Any] = []

    def record(request: Request) -> None:
        if request.method == "POST":
            sent.append(request.post_data_json)

    page.on("request", record)
    page.goto(f"http://127.0.0.1:{PAGE_PORT}/")
    expect(page.locator("#musicrobot option")).to_have_count(len(ROBOTS))
    return sent


def _wave(page: Page, button: str) -> Any:
    return page.locator("#motions tr", has_text="wave").get_by_role(
        "button", name=button, exact=True
    )


def test_music_settings_are_read_at_the_click(dance_fleet: DanceFleet, page: Page) -> None:
    sent = _open(page)
    play_all = _wave(page, "Play all")
    # Change and press at once: no poll in between can give the button the old values.
    page.select_option("#musicrobot", "224")
    play_all.click()
    _until(lambda: len(sent) == 1, 5.0)
    assert sent[-1] == {"robot": "all", "name": "wave", "music": True, "music_robot": "224"}
    run = _page("/api/fleet").json()["run"]
    assert run["music_robot"] == "224" and run["music"] is True
    expect(page.locator("#robots tr", has_text="Robot 224")).to_contain_text("plays the music")
    page.click("#stopall")
    _run_done(dance_fleet)

    page.uncheck("#music")
    _wave(page, "Play").first.click()  # robot 222's column
    _until(lambda: len(sent) == 3, 5.0)
    assert sent[-1] == {"robot": "222", "name": "wave", "music": False}
    _until(lambda: _state(dance_fleet, "222") == "play", 20.0, 0.02)
    page.get_by_role("button", name="Stop 222").click()
    assert _ended(dance_fleet, "222")["end_reason"] == "stopped_by_request"

    play_all.click()
    _until(lambda: len(sent) == 5, 5.0)
    assert sent[-1] == {"robot": "all", "name": "wave", "music": False, "music_robot": "224"}
    expect(page.locator("#run")).to_contain_text("no music")
    _until(lambda: all(_state(dance_fleet, r) == "play" for r in ROBOTS), 20.0, 0.02)
    page.click("#stopall")
    _run_done(dance_fleet)


def test_buttons_are_not_rebuilt_by_the_poll(dance_fleet: DanceFleet, page: Page) -> None:
    _open(page)
    button = _wave(page, "Play all").element_handle()
    stop = page.get_by_role("button", name="Stop 222").element_handle()
    page.wait_for_timeout(1500)  # three polls
    assert button.evaluate("b => b.isConnected") and stop.evaluate("b => b.isConnected")


def test_old_state_looks_old(dance_fleet: DanceFleet, page: Page) -> None:
    _open(page)
    row = page.locator("#robots tr", has_text="Robot 222")
    dance_fleet.switch("222", drop_answers=True)
    try:
        expect(row).to_contain_text("link lost, last answer", timeout=5000)
        expect(row).to_contain_text("engaged: unknown")
        expect(row).to_contain_text("last answer: idle")
        expect(page.locator("#robots tr", has_text="Robot 224")).to_contain_text("link ok")
    finally:
        dance_fleet.switch("222")
    expect(row).to_contain_text("link ok", timeout=5000)

    # The page cannot reach the workstation: everything shown is marked old.
    page.route("**/api/fleet*", lambda route: route.abort())
    expect(page.locator("#lost")).to_contain_text("The page lost the workstation, last answer")
    expect(page.locator("body")).to_have_class("lost")
    page.unroute("**/api/fleet*")
    expect(page.locator("#lost")).to_have_text("", timeout=5000)
