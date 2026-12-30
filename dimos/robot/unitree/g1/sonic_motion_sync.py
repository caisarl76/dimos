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

"""One robot's side of a synchronized run (fleet motion design 6.5, 6.7): pure state, no I/O.

    empty --prepare--> prepared --commit--> committed --(hold time)--> started --finish--> empty
                          |                    |
                          +---- no commit by the hold time, cancel, contact lost: dropped

The hold begins only if the fleet renewed the lease after the commit (`confirmed`): the fleet
sends that first keepalive only once every member's commit succeeded. A committed member that
never gets it drops the run at the hold time, so a failed commit elsewhere never starts it.
What this cannot rule out: the fleet confirmed, then its cancel was lost less than
`contact_expiry_s` before the hold time. That member begins the hold, and stops by the lease
within `contact_expiry_s` of the last keepalive (still in the hold, or early in the play).

The play needs one more go, the release: the fleet sends it only once every member reports that it
holds its start pose in pose mode. A started member without it RELEASE_BY_S before T never plays
(tick says `not_released`); the executor stops it from its hold. What this cannot rule out: a member
was released, then lost contact, while another was not: it stops by the lease, so it can play alone
for at most `contact_expiry_s` after its last keepalive.

The executor holds one SyncSlot, calls it under its own lock, and acts on what tick() returns.
Times are the executor's monotonic clock; the shared start time T arrives as wall time and is
turned into monotonic time once, at prepare, so a later wall-clock step does not move it.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Literal

REMEMBERED = 16  # ended or cancelled run ids refused afterwards
MIN_HOLD_LEAD_S = 1.0  # T - hold_s must be at least this far after the prepare
MAX_LEAD_S = 30.0  # T at most this far after the prepare
RELEASE_BY_S = 0.1  # the release must be here this long before T

SlotState = Literal["empty", "prepared", "committed", "started"]
Action = Literal["none", "self_cancel", "contact_lost", "begin_hold", "not_released"]


@dataclass(frozen=True)
class Verdict:
    ok: bool
    text: str


class SyncSlot:
    def __init__(self, contact_expiry_s: float = 1.0) -> None:
        self.contact_expiry_s = contact_expiry_s
        self.state: SlotState = "empty"
        self.run_id: str | None = None
        self.start_mono = 0.0  # T on the monotonic clock
        self.hold_begin_mono = 0.0  # T - hold_s
        self.detached = False
        self._prepared: Verdict | None = None
        self._committed: Verdict | None = None
        self._keepalive_t = 0.0
        self.confirmed = False  # a keepalive came after the commit
        self.released = False  # the fleet's go for the play itself
        self._refused = False  # T came too near without it: a later release changes nothing
        self._lost_said = False
        self._ended: deque[str] = deque(maxlen=REMEMBERED)

    def prepare(
        self,
        run_id: str,
        now_wall: float,
        now_mono: float,
        start_wall: float,
        hold_s: float,
        busy: bool,
    ) -> Verdict:
        """Reserve the slot for `run_id` starting at wall time `start_wall`; nothing moves."""
        if run_id in self._ended:
            return Verdict(False, f"Run {run_id} already ended or was cancelled.")
        if self.state != "empty":
            if run_id == self.run_id and self._prepared is not None:
                return self._prepared  # a retry: the same answer, nothing changes
            return Verdict(False, f"Another synchronized run is prepared ({self.run_id}).")
        if busy:
            return Verdict(False, "A motion is running on this robot.")
        if not all(math.isfinite(v) for v in (now_wall, now_mono, start_wall, hold_s)):
            return Verdict(False, "Start time, clock or hold is not a finite number.")
        lead = start_wall - now_wall
        if lead - hold_s < MIN_HOLD_LEAD_S:
            return Verdict(
                False,
                f"Start time too close: the hold would begin in {lead - hold_s:.2f} s "
                f"(at least {MIN_HOLD_LEAD_S:g} s).",
            )
        if lead > MAX_LEAD_S:
            return Verdict(
                False, f"Start time too far: {lead:.1f} s away (at most {MAX_LEAD_S:g} s)."
            )
        self.state, self.run_id, self.detached = "prepared", run_id, False
        self.start_mono = now_mono + lead
        self.hold_begin_mono = self.start_mono - hold_s
        self._lost_said = self.released = self._refused = False
        self._committed = None
        self._prepared = Verdict(True, f"Prepared {run_id}: start in {lead:.2f} s.")
        return self._prepared

    def commit(self, run_id: str, now_mono: float) -> Verdict:
        """The fleet's go. Without it a prepared slot cancels itself at the hold time."""
        if self.state == "empty" or run_id != self.run_id:
            if run_id in self._ended:
                return Verdict(False, f"Run {run_id} already ended or was cancelled.")
            return Verdict(False, f"Run {run_id} is not prepared here.")
        if self._committed is not None:
            return self._committed
        if now_mono >= self.hold_begin_mono:
            return Verdict(False, f"Too late to commit {run_id}: the hold time has passed.")
        self.state = "committed"
        self._keepalive_t = now_mono  # the lease runs from the commit; the start needs more
        self.confirmed = False
        self._committed = Verdict(True, f"Committed {run_id}.")
        return self._committed

    def cancel(self, run_id: str) -> Literal["dropped", "stop", "none"]:
        """`dropped`: nothing had moved; `stop`: the run started, the executor stops it."""
        if self.state == "empty" or run_id != self.run_id:
            return "none"
        if self.state == "started":
            return "stop"
        self.finish(run_id)
        return "dropped"

    def keepalive(self, run_id: str, now_mono: float) -> bool:
        """Renew the fleet contact lease; only for this run while the fleet still holds it."""
        if run_id != self.run_id or self.state not in ("committed", "started") or self.detached:
            return False
        if not self.contact_fresh(now_mono):
            return False  # an expired lease stays expired: the next tick says contact_lost
        self._keepalive_t = now_mono
        self.confirmed = True
        return True

    def release(self, run_id: str, now_mono: float, ready: bool) -> bool:
        """Every member holds its start pose: `run_id` may play. True when released (now or
        before). Nothing changes before this member's hold, after the limit, when this member is
        not `ready` itself (holding in pose mode) or when its lease has expired."""
        if run_id != self.run_id or self.state != "started" or self.detached:
            return False
        if ready and self.contact_fresh(now_mono) and now_mono < self.start_mono - RELEASE_BY_S:
            self.released = True
        return self.released

    def contact_fresh(self, now_mono: float) -> bool | None:
        """None when the lease does not apply (no committed run, or detached)."""
        if self.state not in ("committed", "started") or self.detached:
            return None
        return now_mono - self._keepalive_t <= self.contact_expiry_s

    def tick(self, now_mono: float, tick_s: float) -> Action:
        """What the executor must do now. `begin_hold` fires on the tick nearest the hold time."""
        due = now_mono >= self.hold_begin_mono - tick_s / 2
        if self.state == "prepared" and due:
            return "self_cancel"
        if self.contact_fresh(now_mono) is False and not self._lost_said:
            self._lost_said = True
            return "contact_lost"
        if self.state == "committed" and due:
            if not self.confirmed:
                return "self_cancel"  # the fleet never confirmed every commit
            self.state = "started"
            return "begin_hold"
        if (
            self.state == "started"
            and not (self.released or self._refused)
            and now_mono >= self.start_mono - RELEASE_BY_S
        ):
            self._refused = True
            return "not_released"
        return "none"

    def detach(self) -> None:
        """The person at the robot took it (a local pause): no lease from now on."""
        self.detached = True

    def finish(self, run_id: str) -> None:
        """The run ended or was dropped: remember its id, free the slot."""
        if run_id not in self._ended:
            self._ended.append(run_id)
        if run_id == self.run_id:
            self.state, self.run_id = "empty", None
            self._prepared = self._committed = None
            self.detached = self.released = False
