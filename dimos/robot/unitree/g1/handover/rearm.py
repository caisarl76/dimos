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

# Ported from VoLoAgent at d3abce5 (Apache-2.0): vlm_orchestrator/harness/g1/rearm_monitor.py (prompts, RearmMonitor),
# monitor.py (_bounded_call), cli.py (_vlm_call) and vlm/api.py (encode_image_b64, parse_json, is_reasoning_model).

"""VLM checks around a trial: before it, the case is empty, then a bottle stands upright with no hand ("empty",
"bottle"); after it, the bottle is off the robot's hand ("taken") before the arm returns to ready."""

import base64
from collections.abc import Callable
from dataclasses import dataclass
import io
import json
import queue
import re
import threading
from typing import Any, Literal, cast

import numpy as np
from openai import OpenAI
from PIL import Image

from dimos.robot.unitree.g1.handover.camera import Snapshot

# Verbatim PROMPT of docs/artifacts/g1_vlm_upright_check_20261026/upright_check.py (17/17). Adding case_empty to
# it degraded the upright answers, so the empty case is asked separately with EMPTY_PROMPT. A bare "case_empty"
# question answered false on all 17 frames (the lid's handle and labels); naming them as part of the case
# separated the 17 frames (2026-10-26, Qwen3-VL-2B on the local server).
PROMPT = (
    "You see the head camera of a humanoid robot looking down at a black case. Answer only with JSON "
    '{"bottle_upright_on_case": true|false, "hand_at_bottle": true|false}. bottle_upright_on_case is true only if a '
    "drink bottle stands upright on top of the black case (not lying down, not held, not on the floor). "
    "hand_at_bottle is true if any robot or human hand touches or holds a bottle."
)
EMPTY_PROMPT = (
    "You see the head camera of a humanoid robot looking down at a black case. The case has a built-in carrying "
    "handle and white labels on its lid; they are part of the case. Answer only with JSON "
    '{"object_on_case": true|false}. object_on_case is true if a bottle or any other loose object stands or lies '
    "on top of the black case."
)
# Tested on candidate-A trial frames (on-hand 16/17 true, empty-reach 27/30 false). Offer-pose hold frames
# (2026-10-27, docs/artifacts/g1_vlm_size_eval_20261027): the bottle at the image edge reads as "not on hand", so the
# loop never acts on this answer alone.
TAKEN_PROMPT = (
    'You see the head camera of a humanoid robot. Answer only with JSON {"bottle_on_robot_hand": true|false}. '
    "bottle_on_robot_hand is true if a drink bottle rests on or is held by the robot's own hand (the black and silver "
    "metal gripper), including while a person touches it; false if the robot's hand is empty or not visible."
)

# Models that reject `temperature` (OpenAI reasoning models and Claude Opus 4.7+): the request here has no other
# parameter set, so such a model is refused instead of sending a request the original never sent.
_NO_TEMPERATURE_RE = re.compile(
    r"/(gpt-5(?:\.\d+)?|o[134]|(?:bedrock-)?claude-opus-4-(?:[7-9]|\d\d))(?:[-/]|$)"
)


class _DecidedError(Exception):
    def __init__(self, decision: "RearmDecision") -> None:
        super().__init__(decision.reason)
        self.decision = decision


@dataclass(frozen=True)
class RearmDecision:
    outcome: Literal["yes", "no", "unknown", "failure"]
    reason: str
    frame_id: str
    step: str
    complete: bool = False  # second "yes" from a distinct frame
    answers: dict[str, Any] | None = (
        None  # {"upright_check": {"raw", "parsed"}, ...} for the evidence log
    )


def parse_json(text: str) -> dict[str, Any]:
    """JSON from a VLM reply: plain, in a markdown code fence, or between the first and last brace."""
    try:
        return cast("dict[str, Any]", json.loads(text))
    except json.JSONDecodeError:
        pass
    m = re.search(r"```(?:json)?\s*\n?(.*?)\n?\s*```", text, re.DOTALL)
    if m:
        try:
            return cast("dict[str, Any]", json.loads(m.group(1)))
        except json.JSONDecodeError:
            pass
    m = re.search(r"\{.*\}", text, re.DOTALL)
    if m:
        try:
            return cast("dict[str, Any]", json.loads(m.group(0)))
        except json.JSONDecodeError:
            pass
    raise ValueError(f"Cannot parse JSON from: {text[:200]}")


def image_url(snapshot: Snapshot) -> str:
    """The q85 snapshot JPEG decoded and encoded again at quality 90, as a base64 data URL (as the original)."""
    with Image.open(io.BytesIO(snapshot.jpeg)) as image:
        array = np.asarray(image.convert("RGB"))
    buf = io.BytesIO()
    Image.fromarray(array.astype(np.uint8)).save(buf, format="JPEG", quality=90)
    return f"data:image/jpeg;base64,{base64.b64encode(buf.getvalue()).decode('utf-8')}"


def make_vlm_call(
    base_url: str, model: str, api_key: str = "local", timeout_s: float = 10.0
) -> Callable[[str, list[Any]], str]:
    """The VLM call of the original runner: OpenAI client, no retries, system text as given, temperature 0.
    `model` must be a non-reasoning model."""
    if _NO_TEMPERATURE_RE.search(model):
        raise ValueError(f"{model} rejects temperature; use a non-reasoning model")
    api = OpenAI(api_key=api_key, base_url=base_url, timeout=timeout_s, max_retries=0)

    def vlm_call(system: str, content: list[Any]) -> str:
        response = api.chat.completions.create(
            model=model,
            messages=[
                {"role": "system", "content": system},
                {"role": "user", "content": content},
            ],
            temperature=0.0,
        )
        return cast("str", response.choices[0].message.content)

    return vlm_call


class RearmMonitor:
    """Sends the current frame only. A call runs on a daemon thread and is bounded by `monitor_deadline_s` and by
    the decision expiry (frame receive time + `decision_expiry_s`). A ValueError from the VLM call is labelled
    "unknown" (malformed_reply), not "failure". `check` is made for a worker thread."""

    def __init__(
        self,
        vlm_call: Callable[[str, list[Any]], str],
        now_fn: Callable[[], float],
        camera_max_age_s: float = 0.5,
        monitor_deadline_s: float = 10.0,
        decision_expiry_s: float = 10.0,
    ) -> None:
        self.vlm_call, self.now = vlm_call, now_fn
        self.camera_max_age_s = camera_max_age_s
        self.monitor_deadline_s = monitor_deadline_s
        self.decision_expiry_s = decision_expiry_s
        self.step: str | None = None
        self.streak = 0
        self.seen: set[str] = set()
        self._last_raw: str | None = None
        self._call_thread: threading.Thread | None = None
        self._call_deadline = 0.0
        # Held for a whole check and for begin, so a result of an earlier step never updates a later one.
        self._session_lock = threading.Lock()

    def begin(self, step: Literal["empty", "bottle", "taken"]) -> None:
        if step not in ("empty", "bottle", "taken"):
            raise ValueError(f"Unknown re-arm step: {step!r}")
        with self._session_lock:
            self.step, self.streak, self.seen = step, 0, set()

    def check(self, snapshot: Snapshot) -> RearmDecision:
        with self._session_lock:
            return self._check(snapshot)

    def _bounded_call(self, system: str, content: list[Any]) -> str:
        if self._call_thread is not None and self._call_thread.is_alive():
            raise TimeoutError("Previous VLM call still running")
        replies: queue.Queue[tuple[Any, BaseException | None]] = queue.Queue(maxsize=1)

        def call() -> None:
            try:
                replies.put((self.vlm_call(system, content), None))
            except Exception as exc:
                replies.put((None, exc))

        self._call_thread = threading.Thread(target=call, daemon=True)
        self._call_thread.start()
        remaining = min(self.monitor_deadline_s, self._call_deadline - self.now())
        if remaining <= 0:
            raise TimeoutError("Image decision expired")
        try:
            raw, error = replies.get(timeout=remaining)
        except queue.Empty as exc:
            raise TimeoutError("VLM call deadline exceeded") from exc
        self._call_thread.join(
            timeout=1.0
        )  # it has replied; let it exit so a back-to-back call is not refused
        if error:
            raise error
        if not isinstance(raw, str) or not isinstance(parse_json(raw), dict):
            raise ValueError("VLM response must be a JSON object")
        return raw

    def _check(self, snapshot: Snapshot) -> RearmDecision:
        answers: dict[str, Any] = {}
        step = self.step

        def out(outcome: Any, reason: str, complete: bool = False) -> RearmDecision:
            return RearmDecision(outcome, reason, snapshot.frame_id, str(step), complete, answers)

        def ask(name: str, url: str, prompt: str, fields: tuple[str, ...]) -> tuple[Any, ...]:
            """The parsed values, or _DecidedError with the failing decision; a failure resets the streak."""
            content = [  # image first, as in the validated upright_check run
                {"type": "image_url", "image_url": {"url": url}},
                {"type": "text", "text": prompt},
            ]
            self._last_raw = None
            try:
                raw = self._bounded_call("", content)
            except ValueError:  # the reply is not a JSON object
                self.streak = 0
                answers[name] = {"raw": self._last_raw, "parsed": None}
                raise _DecidedError(out("unknown", f"{name}: malformed_reply"))
            except Exception as exc:  # timeout or VLM error
                self.streak = 0
                raise _DecidedError(out("failure", f"{name}: {type(exc).__name__}: {exc}")) from exc
            answers[name] = {"raw": raw, "parsed": None}
            try:
                parsed = json.loads(raw[raw.index("{") : raw.rindex("}") + 1])
                values = tuple(parsed[k] for k in fields)
                if not all(isinstance(v, bool) for v in values):
                    raise ValueError
            except (ValueError, KeyError, TypeError):
                self.streak = 0
                raise _DecidedError(out("unknown", f"{name}: malformed_reply"))
            answers[name]["parsed"] = parsed
            return values

        if step is None:
            raise RuntimeError("Monitor step not started")
        if self.now() - snapshot.received_at > self.camera_max_age_s:
            return out("unknown", "stale_frame")
        if snapshot.frame_id in self.seen:  # not a new answer: leave the streak alone
            return out("unknown", "repeated_frame")
        self.seen.add(snapshot.frame_id)
        self._call_deadline = snapshot.received_at + self.decision_expiry_s
        try:
            url = image_url(snapshot)
        except (ValueError, OSError, TypeError):
            self.streak = 0
            return out("unknown", "invalid_image")
        try:
            if step == "taken":  # one call; yes iff bottle_on_robot_hand is exactly False
                ok = ask("taken", url, TAKEN_PROMPT, ("bottle_on_robot_hand",))[0] is False
            else:
                upright, hand = ask(
                    "upright_check", url, PROMPT, ("bottle_upright_on_case", "hand_at_bottle")
                )
                ok = (upright and not hand) if step == "bottle" else (not upright and not hand)
                if ok and step == "empty":  # an obvious "no" above costs a single call
                    ok = not ask("object_on_case", url, EMPTY_PROMPT, ("object_on_case",))[0]
        except _DecidedError as done:
            return done.decision
        if ok:
            self.streak += 1
            return out("yes", step, self.streak >= 2)
        self.streak = 0
        return out("no", step)
