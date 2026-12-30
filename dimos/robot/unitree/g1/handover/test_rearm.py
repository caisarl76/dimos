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

import io
import json
from pathlib import Path
import threading
from typing import Any

import httpx
from openai import OpenAI
from PIL import Image
import pytest

from dimos.robot.unitree.g1.handover import rearm
from dimos.robot.unitree.g1.handover.camera import CameraSnapshots, Snapshot, decode_camera_message
from dimos.robot.unitree.g1.handover.rearm import (
    EMPTY_PROMPT,
    PROMPT,
    TAKEN_PROMPT,
    RearmMonitor,
    image_url,
    make_vlm_call,
)

DATA = Path(__file__).parent / "test_data"
SESSION = Path(
    "/mnt/data/jihun/g1_eval_sessions/g1_handover_loop_robot_20261208_pr21/sessions/pr21-1208-r1"
)
YES = '{"bottle_upright_on_case": true, "hand_at_bottle": false}'
NO = '{"bottle_upright_on_case": false, "hand_at_bottle": false}'
EMPTY_YES = '{"object_on_case": false}'


def snap(frame_id="g:1.0", received_at=100.0) -> Snapshot:
    stream = io.BytesIO()
    frame = Image.new("RGB", (24, 16), (20, 120, 220))
    frame.save(stream, format="JPEG", quality=85)
    return Snapshot(frame_id, received_at, stream.getvalue(), None)  # type: ignore[arg-type]


class Vlm:
    """Scripted VLM: replies in order; the prompt (text part) of every call is recorded."""

    def __init__(self, *replies: Any) -> None:
        self.replies = list(replies)
        self.prompts: list[str] = []

    def __call__(self, system: str, content: list[Any]) -> str:
        assert system == "" and content[0]["type"] == "image_url" and content[1]["type"] == "text"
        self.prompts.append(content[1]["text"])
        reply = self.replies.pop(0)
        if isinstance(reply, Exception):
            raise reply
        return reply  # type: ignore[no-any-return]


def monitor(vlm, step, now=lambda: 100.0, **kwargs):
    mon = RearmMonitor(vlm, now, **kwargs)
    mon.begin(step)
    return mon


def test_two_distinct_yes_complete():
    mon = monitor(Vlm(YES, YES), "bottle")
    first = mon.check(snap("g:1"))
    second = mon.check(snap("g:2"))
    assert (first.outcome, first.complete, first.reason) == ("yes", False, "bottle")
    assert (second.outcome, second.complete) == ("yes", True)
    assert first.frame_id == "g:1" and first.step == "bottle"
    assert first.answers["upright_check"]["parsed"] == {
        "bottle_upright_on_case": True,
        "hand_at_bottle": False,
    }


def test_repeated_frame_keeps_streak():
    vlm = Vlm(YES, YES)
    mon = monitor(vlm, "bottle")
    assert mon.check(snap("g:1")).complete is False
    again = mon.check(snap("g:1"))
    assert (again.outcome, again.reason) == ("unknown", "repeated_frame") and len(vlm.prompts) == 1
    assert mon.check(snap("g:2")).complete is True  # the streak of the first yes is still 1


def test_stale_frame_is_unknown_without_a_call():
    vlm = Vlm()
    mon = monitor(vlm, "bottle", now=lambda: 100.6)
    assert mon.check(snap(received_at=100.0)).reason == "stale_frame" and not vlm.prompts


def test_empty_step_second_prompt_only_after_yes():
    vlm = Vlm('{"bottle_upright_on_case": true, "hand_at_bottle": false}')
    mon = monitor(vlm, "empty")
    assert mon.check(snap("g:1")).outcome == "no" and vlm.prompts == [
        PROMPT
    ]  # a bottle stands: one call
    vlm.replies, vlm.prompts = [NO, EMPTY_YES], []
    done = mon.check(snap("g:2"))
    assert done.outcome == "yes" and vlm.prompts == [PROMPT, EMPTY_PROMPT]
    assert set(done.answers) == {"upright_check", "object_on_case"}
    vlm.replies, vlm.prompts = [NO, '{"object_on_case": true}'], []
    assert mon.check(snap("g:3")).outcome == "no" and len(vlm.prompts) == 2  # a loose object: no


def test_malformed_reply_unknown_and_resets():
    vlm = Vlm(
        YES,
        "I cannot tell",
        YES,
        '{"bottle_upright_on_case": "yes", "hand_at_bottle": false}',
        "[1]",
        YES,
        YES,
    )
    mon = monitor(vlm, "bottle")
    assert mon.check(snap("g:1")).outcome == "yes"
    bad = mon.check(snap("g:2"))
    assert (bad.outcome, bad.reason) == ("unknown", "upright_check: malformed_reply")
    assert bad.answers["upright_check"] == {"raw": None, "parsed": None}
    assert mon.check(snap("g:3")).complete is False  # the streak started again
    assert (
        mon.check(snap("g:4")).reason == "upright_check: malformed_reply"
    )  # a string is not a bool
    assert mon.check(snap("g:5")).outcome == "unknown"  # not a JSON object
    assert mon.check(snap("g:6")).complete is False
    assert mon.check(snap("g:7")).complete is True


def test_reply_in_code_fence_parses():
    fenced = f"Here you go:\n```json\n{YES}\n```"
    done = monitor(Vlm(fenced), "bottle").check(snap())
    assert done.outcome == "yes" and done.answers["upright_check"]["raw"] == fenced


def test_vlm_error_is_failure():
    done = monitor(Vlm(RuntimeError("boom")), "bottle").check(snap())
    assert done.outcome == "failure" and done.reason == "upright_check: RuntimeError: boom"


def test_timeout_is_failure():
    release = threading.Event()

    def stuck(system, content):
        release.wait(5)
        return YES

    mon = monitor(stuck, "bottle", monitor_deadline_s=0.2)
    done = mon.check(snap("g:1"))
    assert done.outcome == "failure" and "TimeoutError" in done.reason and "deadline" in done.reason
    again = mon.check(snap("g:2"))  # the first call still runs: no second call is started
    assert again.outcome == "failure" and "still running" in again.reason
    release.set()
    assert mon._call_thread is not None
    mon._call_thread.join(5)


def test_expired_decision_is_failure():
    times = iter(
        [100.0, 100.0, 111.0]
    )  # stale check, deadline of the first call, deadline of the second

    def clock():
        return next(times, 111.0)

    mon = monitor(Vlm(NO, EMPTY_YES), "empty", now=clock, camera_max_age_s=60.0)
    done = mon.check(snap(received_at=100.0))  # the second prompt is asked after the expiry
    assert done.outcome == "failure"
    assert done.reason == "object_on_case: TimeoutError: Image decision expired"
    assert mon._call_thread is not None
    mon._call_thread.join(5)


def test_taken_yes_only_when_false():
    vlm = Vlm(
        '{"bottle_on_robot_hand": false}',
        '{"bottle_on_robot_hand": true}',
        '{"bottle_on_robot_hand": 0}',
    )
    mon = monitor(vlm, "taken")
    assert mon.check(snap("g:1")).outcome == "yes" and vlm.prompts == [TAKEN_PROMPT]
    assert mon.check(snap("g:2")).outcome == "no"
    assert mon.check(snap("g:3")).outcome == "unknown"  # 0 is not False


def test_begin_validates_and_resets():
    mon = RearmMonitor(Vlm(), lambda: 100.0)
    with pytest.raises(RuntimeError):
        mon.check(snap())
    with pytest.raises(ValueError):
        mon.begin("lower")  # type: ignore[arg-type]


def test_make_vlm_call_refuses_reasoning_models():
    for model in ("openai/gpt-5.2", "vendor/claude-opus-4-8", "x/o3"):
        with pytest.raises(ValueError):
            make_vlm_call("http://vlm.test/v1", model)
    make_vlm_call("http://vlm.test/v1", "Qwen/Qwen3-VL-2B")


def test_image_url_is_q90_of_the_q85_decode():
    url = image_url(snap())
    assert url.startswith("data:image/jpeg;base64,")


def test_request_body_matches_runner(monkeypatch):
    golden = json.loads((DATA / "vlm_request_golden.json").read_text())
    bodies: list[Any] = []
    replies: list[str] = []

    def handler(request: httpx.Request) -> httpx.Response:
        bodies.append(json.loads(request.content))
        message = {"role": "assistant", "content": replies.pop(0)}
        return httpx.Response(
            200,
            json={
                "id": "x",
                "object": "chat.completion",
                "created": 0,
                "model": "m",
                "choices": [{"index": 0, "finish_reason": "stop", "message": message}],
            },
        )

    def factory(**kwargs):
        assert kwargs["max_retries"] == 0
        return OpenAI(**kwargs, http_client=httpx.Client(transport=httpx.MockTransport(handler)))

    monkeypatch.setattr(rearm, "OpenAI", factory)
    messages = {c["name"]: bytes.fromhex(c["message_hex"]) for c in golden["cameras"]}
    for case in golden["cases"]:
        stamp, frame = decode_camera_message(messages[case["camera"]])
        cam = CameraSnapshots()
        cam.ingest(stamp, frame, golden["now"])
        snapshot = cam.latest(golden["now"])
        mon = RearmMonitor(
            make_vlm_call(golden["base_url"], golden["model"]), lambda: golden["now"]
        )
        mon.begin(case["step"])
        bodies.clear()
        replies[:] = case["replies"]
        decision = mon.check(snapshot)
        assert bodies == case["bodies"], (case["camera"], case["step"])
        got = {
            "outcome": decision.outcome,
            "reason": decision.reason,
            "complete": decision.complete,
        }
        assert got == case["decision"]
        assert not replies


@pytest.mark.skipif(not SESSION.exists(), reason="December session folder missing")
def test_saved_replies_give_saved_decisions():
    decisions = 0
    for path in sorted(SESSION.glob("trial_*_evidence.jsonl")):
        mon = None
        for line in path.read_text().splitlines():
            event = json.loads(line)
            if event["kind"] in ("rearm_begin", "taken_begin"):
                mon = monitor(Vlm(), event["step"])
            elif event["kind"] in ("rearm_decision", "taken_decision"):
                assert mon is not None
                saved = event["answers"]
                assert event["outcome"] != "failure"
                vlm = Vlm(*[saved[name]["raw"] for name in saved])
                mon.vlm_call = vlm
                got = mon.check(snap(event["frame_id"]))
                assert (got.outcome, got.reason, got.complete) == (
                    event["outcome"],
                    event["reason"],
                    event["complete"],
                ), (path.name, event["frame_id"])
                assert not vlm.replies
                decisions += 1
    assert decisions >= 50
