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

"""The BottleHandover module with real threads and sockets: the fakes on free ports, the console core stepped by a
thread of this process (`_module_test_support.ConsoleThread`), skills called as the MCP server calls them."""

from collections.abc import Iterator
import json
import time
from typing import Any

import numpy as np
import pytest

from dimos.robot.unitree.g1.handover import module as handover_module
from dimos.robot.unitree.g1.handover._module_test_support import Stack, wait
from dimos.robot.unitree.g1.handover._session_test_support import CHECKPOINT
from dimos.robot.unitree.g1.handover.loop_records import TrialWriter
from dimos.robot.unitree.g1.handover.module import TOOL, _Command
from dimos.robot.unitree.g1.handover.relay import Control, Frame

LOADED = (-8.1, -5.2)


@pytest.fixture
def stack(short_dir, tool_transport) -> Iterator[Stack]:
    s = Stack(short_dir)
    s.torque(*LOADED)
    try:
        yield s.start()
    finally:
        s.close()
        assert TrialWriter.flush(10)


def frames(stack: Stack) -> list[Frame]:
    return [m for _, m in stack.console.received if isinstance(m, Frame)]


def updates(tool_transport) -> list[str]:
    out = []
    for call in tool_transport.publish.call_args_list:
        params = call.args[0].get("params", {})
        text = params.get("message") or params.get("data")
        if text:
            out.append(text)
    return out


def test_repeated_prepare_one_raise(stack, mocker):
    stop = mocker.patch.object(handover_module.ToolStream, "stop", autospec=True)
    stack.engage_accept()
    first = stack.module.prepare_bottle_handover(_mcp_context={"acquire_token": "t1"})
    second = stack.module.prepare_bottle_handover(_mcp_context={"acquire_token": "t2"})
    assert first.startswith("prepare_bottle_handover started")
    assert second.startswith("prepare_bottle_handover is already running")
    assert stop.call_count == 0 and stack.module._tools[TOOL]._acquire_token == "t2"  # rebound
    wait(lambda: stack.status().get("ready_id"), 15, "READY")
    switches = [f for f in frames(stack) if f.mode_request == "pose"]
    raises = {
        f.seq for f in frames(stack) if f.snapshot.cursor and f.snapshot.cursor[:2] == ("raise", 0)
    }
    assert len(switches) == 1 and len(raises) == 1  # one take-over, one raise
    pose_commands = [
        c for _, kind, c in stack.deploy.received if kind == "command" and not c["planner"]
    ]
    assert len(pose_commands) >= 1 and all(not c["start"] for c in pose_commands)


def test_refused_prepare_releases_only_its_token(stack, mocker):
    """As test_sonic_motion_player's test_a_refused_play_gives_its_movement_hold_back: a refused call gives back its
    own hold (on a stream named <tool>_refused); a repeat rebinds the live stream, which keeps the newest token."""
    stop = mocker.patch.object(handover_module.ToolStream, "stop", autospec=True)

    def prepare(token: str) -> str:
        return str(stack.module.prepare_bottle_handover(_mcp_context={"acquire_token": token}))

    assert "has not accepted" in prepare("t1")
    assert [(c.args[0].tool_name, c.args[0]._acquire_token) for c in stop.call_args_list] == [
        (f"{TOOL}_refused", "t1")
    ]
    stack.engage_accept()
    assert prepare("t2").startswith("prepare_bottle_handover started")
    assert prepare("t3").startswith("prepare_bottle_handover is already running")
    assert stop.call_count == 1 and stack.module._tools[TOOL]._acquire_token == "t3"
    assert str(stack.module.prepare_bottle_handover()).startswith(
        "prepare_bottle_handover is already running"
    )  # a plain RPC holds nothing
    assert stop.call_count == 1 and stack.module._tools[TOOL]._acquire_token == "t3"


def test_stream_closed_after_handback(stack, mocker):
    stops = mocker.spy(stack.module, "stop_tool")
    stack.engage_accept()
    ready_id = stack.ready()
    assert TOOL in stack.module._tools
    assert stack.module.finish_bottle_handover(ready_id).startswith("Lowering")
    wait(lambda: stack.status()["step"] == "idle", 15, "hand-back")
    wait(lambda: TOOL not in stack.module._tools, 2, "stream closed")
    assert stack.console.status().mode == "planner"
    assert [c.args for c in stops.call_args_list] == [(TOOL,)]


def test_events_reach_tool_stream(stack, tool_transport):
    stack.engage_accept()
    ready_id = stack.ready()
    texts = wait(lambda: [t for t in updates(tool_transport) if "arm ready" in t], 2, "update")
    assert ready_id in texts[0]
    stack.console.key(" ")
    fid = wait(lambda: stack.status()["console"]["freeze_id"], 2, "freeze")
    wait(
        lambda: any(fid in t and "frozen" in t for t in updates(tool_transport)), 2, "frozen update"
    )


def test_stop_skill_while_control_busy(stack):
    stack.engage_accept()
    stack.module._commands.put(
        _Command(lambda s, now: time.sleep(0.5))
    )  # the control thread is busy
    time.sleep(0.05)
    called = time.monotonic()
    reply = stack.module.stop_bottle_handover()
    stops = wait(
        lambda: [t for t, m in stack.console.received if isinstance(m, Control) and m.stop_request],
        1,
        "stop request at the console",
    )
    assert stops[0] - called < 0.1  # sent from the skill thread, not after the busy control tick
    assert "busy" in reply or "Stop sent" in reply
    wait(lambda: stack.console.status().freeze_cause == "human", 1, "human freeze")


def test_dimos_stop_closes_trial(stack):
    stack.engage_accept()
    ready_id = stack.ready()
    assert stack.module.start_bottle_handover(1, ready_id).startswith("Handing over 1")
    wait(lambda: stack.status()["stage"] == "episode", 15, "episode")
    stack.module.stop()
    stack.started = False
    session = stack.console.session
    wait(lambda: (session / "trial_000.npz").exists(), 10, "trial files")
    end = str(np.load(session / "trial_000.npz")["episode_end"])
    assert end == "dimos stop"
    count = len(frames(stack))
    wait(lambda: stack.console.status().recovery, 3, "the console's recovery")
    assert len(frames(stack)) == count  # no frame after the stop
    assert TOOL not in stack.module._tools


def test_retry_without_status_through_module(stack, mocker):
    stack.engage_accept()
    stack.ready()
    end = stack.module._end
    real_send = end.send
    paused = {"on": False}
    mocker.patch.object(
        end, "send", side_effect=lambda m, go=None: False if paused["on"] else real_send(m, go)
    )
    seen = len(stack.console.received)
    stack.console.paused.set()  # the console stops for 0.8 s (under its 1 s loss limit)
    paused["on"] = True  # and the module's sends fail meanwhile
    time.sleep(0.8)
    kept = len(stack.module._outbox)
    assert kept >= 3  # keepalives / Hello kept, in order
    paused["on"] = False
    stack.console.paused.clear()
    wait(lambda: len(stack.module._outbox) == 0, 2, "outbox flushed")
    time.sleep(0.3)
    after = [m for _, m in stack.console.received[seen:]]
    assert len(after) >= kept
    keepalive_runs = [m.session for m in after if isinstance(m, Control)]
    assert set(keepalive_runs) == {"m1"}
    status = stack.console.status()
    assert (
        status.accepted == "m1" and not status.recovery
    )  # not lost: the kept messages came in time
    # The module froze and said so: after 0.5 s without status, or before that for a frame it could not send in
    # time (review 8: a frame is never sent later than 60 ms after its decision).
    assert status.freeze_cause == "guard"
    reason = stack.status().get("reason") or ""
    assert "console status lost" in reason or "not sent within" in reason


def test_status_probe_asks_policy_and_vlm_without_motion(stack):
    wait(lambda: stack.module._camera.latest(time.monotonic()), 3, "a camera frame")
    data = json.loads(stack.module.bottle_handover_status(probe=True))
    assert data["accepted"] is False  # no console acceptance needed
    assert data["probe"]["served_model"] == CHECKPOINT
    assert data["probe"]["vlm"]["outcome"] == "yes"
    assert 0.0 <= data["probe"]["camera_age_s"] <= 0.5
    assert not frames(stack) and not [m for _, k, m in stack.deploy.received if k != "command"]


# ---- Codex branch review 1 (2026-12-22) -----------------------------------------------------------------------------


def test_stop_skill_says_when_the_console_drops_it(stack):
    """Finding 10: before the key `a`, and after the console retired the run (its recovery), the console drops the
    agent's stop. The skill says so and names the SPACE key; it does not say "Stop sent"."""
    wait(lambda: stack.module._status is not None, 5, "a console status")
    reply = stack.module.stop_bottle_handover()
    assert "Stop sent" not in reply and "NOT applied" in reply and "SPACE" in reply
    stack.engage_accept()
    assert stack.module.stop_bottle_handover().startswith("Stop sent")
    with stack.console.lock:
        stack.console.core._retire("test: module lost")  # as at a loss: the recovery owns the arm
    wait(lambda: stack.module._retired, 3, "the module's session retired")
    reply = stack.module.stop_bottle_handover()
    assert "Stop sent" not in reply and "NOT applied" in reply and "SPACE" in reply


def test_module_stop_after_a_retired_session_cleans_up(stack):
    """Finding 12: a session the module retired is closed a second time at the module's stop; the policy thread and
    the sockets are still closed."""
    stack.engage_accept()
    with stack.console.lock:
        stack.console.core._retire("test")
    wait(lambda: stack.module._retired, 3, "the module's session retired")
    policy = stack.module._policy
    stack.module.stop()
    stack.started = False
    assert policy._thread is None and not stack.module._retired
    assert stack.module._camera_sock.closed


def test_run_retired_before_its_acceptance_was_seen_is_renewed(stack):
    """Codex branch review 3, finding G: the console accepted and retired the module's run, and the module never saw
    the acceptance (no session). The status names the retired run: the module takes a new run id, and that one
    waits at the console."""
    wait(lambda: stack.console.status().waiting == ["m1"], 5, "the module's Hello")
    with stack.console.lock:
        stack.console.core._retired.append("m1")
        stack.console.core._waiting.clear()
    wait(lambda: stack.module._run_id != "m1", 3, "a new module run")
    assert stack.module._session is None
    wait(lambda: stack.console.status().waiting == [stack.module._run_id], 3, "the new run waits")


# ---- Codex branch review 8 ----------------------------------------------------------------------------------------


def test_decision_clock_is_read_after_a_slow_command(stack):
    """Review 8, finding 1: a skill command takes 0.25 s on the control thread. The tick after it decides on a clock
    read after the command and on feedback read after it, not on the clock of before the command."""
    stack.engage_accept()
    stack.ready()
    session = stack.module._session
    tick, calls = session.tick, []

    def spy(now, status, *args, **kw):
        calls.append((time.monotonic() - now, time.monotonic() - session.gate.latest_at))
        return tick(now, status, *args, **kw)

    session.tick = spy
    stack.module._commands.put(_Command(lambda s, now: time.sleep(0.25)))
    time.sleep(0.5)
    session.tick = tick
    assert len(calls) > 5
    assert max(late for late, _ in calls) < 0.05  # the clock of the tick is its own
    assert max(age for _, age in calls) < 0.1  # and its newest feedback was read after the command
    assert stack.status()["reason"] is None  # nothing froze: every input was fresh


def test_exception_in_the_control_tick_freezes_and_the_thread_lives(stack):
    """Review 8, class B: the session's tick raises once. The control thread lives, the loop is frozen (a guard
    freeze at the console), and the status names the cause."""
    stack.engage_accept()
    stack.ready()
    session = stack.module._session
    tick, raised = session.tick, []

    def boom(now, status, *args, **kw):
        if not raised:
            raised.append(1)
            raise TypeError("junk value")
        return tick(now, status, *args, **kw)

    session.tick = boom
    wait(lambda: stack.console.status().freeze_cause == "guard", 2, "guard freeze at the console")
    status = stack.status()
    assert "TypeError: junk value" in status["module_fault"]
    assert any("module fault: TypeError" in line for line in stack.console.lines)
    control = next(t for t in stack.module._threads if "control" in t.name)
    assert control.is_alive()
    assert stack.status()["step"] is not None  # commands are still answered


def test_camera_receipt_time_is_taken_before_the_decoding(stack, mocker):
    """Review 9, finding 4: the JPEG decoding of an image takes 0.15 s. The age of the image counts from its
    receipt, not from the end of the decoding."""
    wait(lambda: stack.module._camera.latest(time.monotonic()), 3, "a camera frame")
    decode, started, given = handover_module.decode_camera_message, [], []

    def slow(raw: bytes) -> Any:
        started.append(time.monotonic())
        time.sleep(0.15)
        return decode(raw)

    ingest = stack.module._camera.ingest
    mocker.patch.object(handover_module, "decode_camera_message", slow)
    mocker.patch.object(
        stack.module._camera,
        "ingest",
        side_effect=lambda stamp, rgb, now: (
            given.append((started[-1], now)),
            ingest(stamp, rgb, now),
        ),
    )
    wait(lambda: len(given) >= 2, 5, "two decoded images")
    assert all(now <= at for at, now in given)
