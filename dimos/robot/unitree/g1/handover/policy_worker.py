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

# Ported from GR00T-WholeBodyControl at 6a92e49 (Apache-2.0): gear_sonic/scripts/run_vla_inference.py
# (_inference_worker_loop, prepare_worker_observation, run_policy_inference_and_process, the loop's [T, 78] rows)
# and gear_sonic/utils/inference/harness_control.py (validate_native_action).

"""The policy worker: one thread, one request in flight, as the native inference worker.

`request(epoch)` queues a request; a newer epoch replaces one the thread has not started. The thread builds the
observation when it starts the request (native: `prepare_obs_fn` runs on the worker), from `observe()`: the newest
deploy feedback and camera snapshot, or None when either is not fresh. The result is `(epoch, captured_at, rows)`:
`rows` is the `[T, 78]` chunk (token 64, left hand 7, right hand 7), None for a failed inference (the native worker
reports its exceptions as None), or an empty `[0, 78]` array for a malformed action (`accept_chunk` freezes on it).
"""

from collections.abc import Callable
from concurrent.futures import CancelledError, Future
import os
import queue
import threading
import time
from typing import Any

import numpy as np
from numpy.typing import NDArray
import zmq

from dimos.robot.unitree.g1.handover.lerobot_sonic_policy import (
    LeRobotSonicPolicyClient,
    MalformedReplyError,
    lerobot_state,
)
from dimos.robot.unitree.g1.handover.loop_control import usable_chunk
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

TOKEN_BOUND = 1.25
# The absence of an answer: a failed inference. Every other exception in a request is the invalid result.
NO_ANSWER = (OSError, zmq.ZMQError)
PREWARM_DEADLINE_S = 10.0
# One deadline for an inference and the identity check after it. The value is the chunk-age guard's limit
# (`EpisodeGuards.max_chunk_age_s`): an older result is old motion. A slower server needs both values raised.
RESULT_DEADLINE_S = 1.0
ACTION_KEYS = ("motion_token", "left_hand_joints", "right_hand_joints")

Result = tuple[int, float, NDArray[np.float32] | None]


def validate_native_action(action: Any) -> bool:
    """Native `harness_control.validate_native_action`: finite [1, 40, 64], [1, 40, 7], [1, 40, 7], token within 1.25."""
    try:
        for key, width in [("motion_token", 64), ("left_hand_joints", 7), ("right_hand_joints", 7)]:
            array = np.asarray(action[key])
            if array.shape != (1, 40, width) or not np.isfinite(array).all():
                return False
        return bool(np.max(np.abs(action["motion_token"])) <= TOKEN_BOUND)
    except (ValueError, TypeError, KeyError):
        return False


def action_rows(action: Any) -> NDArray[np.float32]:
    """The loop's rows from an action dict (native lines 1353-1377); a malformed action gives [0, 78]."""
    try:
        rows: NDArray[np.float32] = np.concatenate(
            [np.asarray(action[key], np.float32)[0] for key in ACTION_KEYS], axis=1
        )
        return rows
    except (IndexError, KeyError, TypeError, ValueError):
        return np.empty((0, 78), np.float32)


class PolicyWorker:
    """See the module docstring. `client` makes the policy client (its constructor asks the server's `info`); it is
    called on the thread that first needs it, again after a failed connect, and by `probe`.

    `observe()` returns `{"feedback": g1_debug dict, "snapshot": camera.Snapshot}` or None."""

    def __init__(
        self,
        client: Callable[[], LeRobotSonicPolicyClient],
        prompt: str,
        right_order: Any,
        observe: Callable[[], dict[str, Any] | None],
        now: Callable[[], float] = time.monotonic,
        deadline_s: float = RESULT_DEADLINE_S,
    ) -> None:
        self._connect, self.prompt, self._deadline_s = client, prompt, deadline_s
        self.right_order = np.asarray(right_order)
        self._observe, self._now = observe, now
        self._client: LeRobotSonicPolicyClient | None = None
        self._lock = (
            threading.Lock()
        )  # one request on the policy socket at a time (requests, prewarm, probe)
        self._queue: queue.Queue[int] = queue.Queue(maxsize=1)
        # work on the live client that another thread asks for (prewarm, reconnect): the worker thread runs it
        self._jobs: queue.Queue[tuple[Callable[[], Any], Future[Any]]] = queue.Queue()
        self._results: list[Result] = []
        self._results_lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.served_model: str | None = None
        self.last_error: str | None = None
        self._pinned: str | None = None
        self._malformed: str | None = None  # why the last answer was malformed (set by `_ask`)

    def pin(self, model: str) -> None:
        """The session's checkpoint. An inference is used, and a prewarm is good, only when the server says right
        after it that it serves `model`."""
        self._pinned = model

    def start(self) -> "PolicyWorker":
        self._thread = threading.Thread(target=self._run, name="handover-policy", daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(15)
            self._thread = None
        with self._lock:
            if self._client is not None:
                self._client.close()
                self._client = None

    # ---- requests ----------------------------------------------------------------------------------------------

    def request(self, epoch: int) -> None:
        """Queue `epoch`; a request not yet started is replaced (native `request_policy_chunk`)."""
        try:
            self._queue.get_nowait()
        except queue.Empty:
            pass
        self._queue.put_nowait(epoch)

    def results(self) -> list[Result]:
        with self._results_lock:
            out, self._results = self._results, []
        return out

    def _on_owner(self, fn: Callable[[], Any]) -> Future[Any]:
        """Runs `fn` on the worker thread, the only user of the live client and the only writer of `served_model`.
        Before `start` and after `stop` there is no worker: the caller runs it."""
        future: Future[Any] = Future()
        if self._thread is None:
            self._job(fn, future)
        else:
            self._jobs.put((fn, future))
        return future

    @staticmethod
    def _job(fn: Callable[[], Any], future: Future[Any]) -> None:
        try:
            future.set_result(fn())
        except Exception as exc:
            future.set_exception(exc)

    def _run_jobs(self, run: bool = True) -> None:
        while True:
            try:
                fn, future = self._jobs.get_nowait()
            except queue.Empty:
                return
            if run:
                self._job(fn, future)
            else:
                future.cancel()  # the worker stops: a waiting caller returns

    def _run(self) -> None:
        while not self._stop.is_set():
            self._run_jobs()
            try:
                epoch = self._queue.get(timeout=0.1)
            except queue.Empty:
                continue
            started = self._now()
            try:
                result = self._result(epoch, started)
            except (
                Exception
            ) as exc:  # fail-closed: the thread lives, and the controller freezes on this result
                logger.exception("Handover policy worker failed in an unexpected way")
                self.last_error = f"unexpected {type(exc).__name__}: {exc}"
                result = (epoch, started, action_rows({}))
            with self._results_lock:
                self._results.append(result)
        self._run_jobs(run=False)

    def _result(self, epoch: int, started: float) -> Result:
        observation = self._observe()  # built when the request starts, not when it was queued
        if observation is None:
            return (epoch, started, None)
        captured = float(observation["snapshot"].received_at)
        action = self._infer(observation)
        return (epoch, captured, None if action is None else action_rows(action))

    def _lerobot(self, observation: dict[str, Any]) -> dict[str, Any]:
        return {
            "lerobot": {
                "state": lerobot_state(observation["feedback"], self.right_order),
                "image": observation["snapshot"].rgb,
                "task": self.prompt,
            }
        }

    def _reconnect(self) -> None:
        with self._lock:
            if self._client is not None:
                self._client.close()
                self._client = None
            self._client_locked()

    def _client_locked(self) -> LeRobotSonicPolicyClient:
        if self._client is None:
            self._client = self._connect()
            self.served_model = self._client.model
        return self._client

    def _ask(self, inputs: dict[str, Any], identity: bool, deadline_at: float | None = None) -> Any:
        """One inference on the live client. `identity`: the server's identity is asked right after it (one more
        `info` request) and written to `served_model`; the identity read at connect can be old, because the socket
        connects again by itself to a server that was started again. `deadline_at` (on `time.monotonic`, the
        client's clock): each socket wait ends there (TimeoutError). A first connect, or one after a failure, still
        waits for the client's own timeout."""
        with self._lock:
            client = self._client_locked()
            malformed = None
            try:
                action, _info = client.get_action(inputs, deadline_at)
            except MalformedReplyError as exc:
                # An answer came and it is wrong: the invalid result ({}: no rows), not a missing answer. The
                # identity is still asked.
                action, malformed = {}, f"malformed policy reply: {exc}"
            if identity:
                try:
                    self.served_model = client.served(deadline_at)
                except (
                    MalformedReplyError
                ) as exc:  # an identity answer came and it is wrong: the same
                    action, malformed = {}, malformed or f"malformed identity reply: {exc}"
                except Exception:
                    if malformed is None:
                        raise  # no identity answer: the action is not used (a failed inference)
        self._malformed = malformed
        return action

    def _wrong_model(self) -> str | None:
        """Says so when the server does not serve the pinned checkpoint (by the identity asked last)."""
        pinned, served = self._pinned, self.served_model
        if pinned is None or (
            isinstance(served, str)
            and served
            and os.path.normpath(served) == os.path.normpath(pinned)
        ):
            return None
        return f"the policy server serves {served!r}, not the checkpoint {pinned!r}"

    def _infer(self, observation: dict[str, Any]) -> Any:
        """`_answer`, fail-closed. A missing answer (a timeout, a socket error) is None: a failed inference. Any other
        exception of the request, the decode or the identity check is not expected: it is logged with its traceback
        and becomes the invalid result ({}), so the controller freezes."""
        try:
            return self._answer(observation)
        except NO_ANSWER as exc:
            self.last_error = f"{type(exc).__name__}: {exc}"
            return None
        except Exception as exc:
            logger.exception("Handover policy request failed in an unexpected way")
            self.last_error = f"unexpected {type(exc).__name__}: {exc}"
            return {}

    def _answer(self, observation: dict[str, Any]) -> Any:
        """The action dict, or None (native `run_policy_inference_and_process`: any error, or a token above 1.25).
        An action of a server that does not serve the pinned checkpoint is not used: the result is malformed on
        purpose, so `accept_chunk` freezes (a failed inference would keep playing the last chunk)."""
        started = self._now()
        action = self._ask(
            self._lerobot(observation), self._pinned is not None, started + self._deadline_s
        )
        took = self._now() - started
        # An answer that came and is wrong freezes, also when it is late: first the checkpoint, then the form.
        if (wrong := self._wrong_model()) is not None:
            self.last_error = wrong
            return {}
        try:
            if np.abs(np.asarray(action["motion_token"])).max() > TOKEN_BOUND:
                self.last_error = "action token above 1.25"  # the native rule: a failed inference
                return None
            malformed = not usable_chunk(action_rows(action), 0.0)
        except (KeyError, TypeError, ValueError):
            malformed = True
        if malformed:  # the rows are not a finite [T, 78] (or [0, 78]): accept_chunk freezes
            self.last_error = self._malformed or "malformed policy action"
            return action
        if took > self._deadline_s:  # a late result is never a chunk
            self.last_error = (
                f"inference and identity check took {took:.2f} s (deadline {self._deadline_s:g} s)"
            )
            return None
        self.last_error = None
        return action

    # ---- prewarm and probe (blocking: call them from a worker thread) -------------------------------------------

    def prewarm(
        self, observation: dict[str, Any] | None, deadline_s: float = PREWARM_DEADLINE_S
    ) -> bool:
        """One request on `observation`; True when the action passes `validate_native_action` within the deadline.
        The request itself runs on the worker thread (between two policy requests); this call waits for it."""
        if observation is None:
            return False
        try:
            return (
                self._on_owner(lambda: self._prewarm(observation, deadline_s)).result(
                    max(deadline_s, 0.0) + PREWARM_DEADLINE_S
                )
                is True
            )
        except (
            Exception,
            CancelledError,
        ) as exc:  # cancelled at stop, or the worker did not answer in time
            self.last_error = f"prewarm: {type(exc).__name__}"
            return False

    def _prewarm(self, observation: dict[str, Any], deadline_s: float) -> bool:
        started = self._now()
        try:
            action = self._ask(
                self._lerobot(observation), True
            )  # the session compares this identity
        except Exception as exc:
            self.last_error = f"{type(exc).__name__}: {exc}"
            return False
        if (wrong := self._wrong_model()) is not None:
            self.last_error = wrong
            return False
        return validate_native_action(action) and self._now() - started <= deadline_s

    def probe(self) -> str | None:
        """Asks the server's `info` again; the served model, or None when it does not answer. It uses a client of
        its own and not the lock: a slow answer (the constructor can block for its timeout) never holds back the
        worker's request on the live client. It does not write `served_model`: when the answer differs, the worker
        thread connects its live client again and reads the identity itself."""
        try:
            client = self._connect()
            try:
                model = client.model
            finally:
                client.close()
            if model != self.served_model:
                self._on_owner(self._reconnect)
            return None if model is None else str(model)
        except Exception as exc:
            self.last_error = f"{type(exc).__name__}: {exc}"
            return None
