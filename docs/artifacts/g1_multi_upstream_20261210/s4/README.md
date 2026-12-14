# S4 evidence: two-robot fleet sim on h100

**Verdict run:** `h100-s4-fleet-03`, at commit `a0d86855a4`, with the planner fix `e38fc8b18b`.
- Cases (0) and (a)-(d) pass, 5/5, exit 0.
- (e), the LLM tool-choice check, was **not run**. genon answers every OpenAI model with
  HTTP 502 `upstream_auth_failed` (upstream 403, and later 402).

**Setup** (`../run-fleet.sh <run> 222,224`):
- image `jihun/dimos-a2-sim:20261210b`, GPU 3 (`--gpus device=3`), container `--rm`;
- container cpuset `48-55,144-151,32-39,128-135`;
- inside the container, each sim pair (sim worker, native controller, its stand-in Host with its
  fragment) is pinned with `taskset`: 222 on `48-55,144-151`, 224 on `32-39,128-135`;
- the root, the workstation Host, the harness and the DDS recorders share the 32 CPUs.

The pinned CPU masks were read once the processes were running, and they are stored under
`runs.a.robots.<id>.affinity`. Before every run the pre-run checks in `prechecks/` were
recorded: no container cpuset overlaps ours, our CPUs are less than 20 % busy, and GPU 3
has room.

## Scope of this result: truth pose is injected

For the goal cases the harness replaces part of the perception chain with MuJoCo truth:
- it **ends PointLIO's native process** (SIGTERM);
- it **drops the CostMapper's output** with a fleet-site hook. Production CostMapper code is unchanged. The hook is installed only when the sim harness puts fleet-site on `PYTHONPATH` and sets `SONIC_FLEET_COSTMAP_BLOCK`. The hook itself does not check `simulation`, so the guarantee is limited to the sim harness environment (normal hardware entry points have no such path). The CostMapper keeps
  running and reading its input; the hook counted 642 and 636 dropped outputs.
- it publishes a truth pose, a truth cloud and a synthetic costmap in each robot's namespace
  frames.

So S4 shows per-robot routing, namespacing, DDS-domain separation, TF separation and stop
isolation **while the truth pose is injected**. It does not show the full perception chain
(PointLIO and CostMapper) for two robots at once.

## Verdict run `h100-s4-fleet-03`

| Case | Result | Measured |
|---|---|---|
| (0) DDS isolation | PASS | Domain 1 recorder: 4127 lowcmd and 4115 lowstate, all from 222's pair (worker and controller PIDs). Domain 2 recorder: 4104 lowcmd and 4096 lowstate, all from 224's pair. Samples from any other writer: 0. While 222 walked (226 walk packets, 0.73 m), each recorder still counted its own pair (about 790 samples per topic). |
| (a) TF isolation | PASS | Base TF edges in the 2 s window: 222: 19, 224: 0. 224, 9 rows: `base_tf` invalid, all other inputs valid, not ready, fault `stale:base_tf`. 222, 10 rows: ready. 224's own `base_tf` entry: valid at −0.87 s; **stale** at +0.40 s after the block (age 0.479 s, above the 0.35 s budget); valid again at +3.57 s, which is 0.05 s after the restore at +3.52 s (age 0.036 s). Link ready 0.02 s after the restore. |
| (b) Two goals | PASS | `g1_222__walk_to(1.0, 0)`: arrived in 4.75 s, error 0.095 m. `g1_224__walk_to(0, 0.5)` (90° to the left): arrived in 7.84 s, error before the end request 0.292 m (limit 0.3 m). Both settled, neither latched. `reached_s` is the first time the pelvis XY was inside the 0.3 m goal radius (first-entry rule, already in place at `e38fc8b18b`); `final_error_m` is the sample taken before `operator_end()`. 224 entered at 7.84 s, and the error before the end request was 0.29157 m with the planner still in `following_path`. (b) passes by the first-entry criterion; 0.292 m is not a settled stop-position error. |
| (c) Stop one | PASS | `g1_222__stop_walking` → 222: last walk packet −0.008 s, `end` command +0.005 s, 0 planner packets from +2 s to the next begin (5.9 s checked). 224 kept walking: 139 walk packets in [−0.5, +2.5] s, largest gap 0.029 s, pelvis moved 0.67 m. |
| (d) One sim down | PASS | 224's sim pair stopped → 222 kept walking: 140 walk packets, largest gap 0.055 s, moved 0.58 m. 224: last walk +0.009 s, `end` +0.030 s, fault `subscriptions_lost` at +0.077 s, idle until the end of the run (5.2 s checked). |
| Extra: `two_goals_diagonal` | PASS (not part of the verdict) | 222 (1.0, 0): 5.70 s, 0.091 m. 224 (1.0, 0.5): 9.93 s, 0.121 m. |

## Status of (e)

(e) was **not run**: genon answers every OpenAI model with HTTP 502 `upstream_auth_failed`
(earlier also 402). S4 stays **open** until (e) passes 5/5. The verdict commit `a0d86855a4` and
the evidence commit `0770f47760` are frozen.

## Earlier runs and the stall (Finding 2)

`h100-s4-fleet-01` and `-02` ran on the first harness:
- fleet-01 aborted in (b) after a stall of about 10 s;
- fleet-02: (a) failed on a stall of 0.55 s, and (b) failed because 224's 90° goal was rejected
  before the planner fix.

The `h100-s4-diag-*` runs are diagnostics only:

| Run | What it showed |
|---|---|
| tf-01..05 | The stall does not come from the TF block. It follows only the first walk after the truth stand-in starts. |
| ev-01, ev-02 | A session end alone, or a recorder stop alone, does not stall. |
| trig-01 | **Cause.** The old stand-in paused (SIGSTOP) each robot's CostMapper worker and `pointlio_native`. These are live zenoh sessions on the shared workstation router. In `ss.jsonl` the router's Send-Q to exactly those four sockets grows to about 2.5 MB. The router then closes them, and its Recv-Q from all live clients grows: it stops reading, and both robots stall. |
| 0a-01 | After the stand-in fix: no stall. Router Send-Q at most 94 KB (it was 7.4 MB). No PointLIO sockets. (0) and (a) pass. |
| fault-01 | Fault injection after the verdict run, below. |

The fix is in `test(g1): fleet truth stand-in pauses no zenoh session`. No SIGSTOP of a zenoh
session remains in the S4 harness, apart from the deliberate fault injection below.

The zenoh setting involved is not set anywhere in dimos, so zenoh's default applies:
`transport/link/tx/queue/congestion_control/block/wait_before_close = 5000000` µs (5 s), with
`lease` 10 s. A message with BLOCK congestion control sent to a link whose queue is full waits
up to 5 s. While it waits, the router does not read its other links. Then the link is closed.

## Fault injection `h100-s4-diag-fault-01` (diagnostic)

Both robots walked 3 m. 224's CostMapper worker (a live zenoh session) was SIGSTOPped for 30 s.
- The router's Send-Q to that socket filled to 2.55 MB by +5.9 s. The link was gone by +12.3 s,
  consistent with the 10 s lease.
- The router's Recv-Q stayed at 0: there was **no stall**.
- For 222:
  - root heartbeats at its stand-in Host's router: 379 received, largest gap 0.159 s;
  - root heartbeats at the harness: largest gap 0.147 s;
  - no pc2 fault;
  - walk packets 44-48 per second until it arrived (2.87 m; last walk packet +15.58 s, idle
    +15.60 s);
  - inputs: largest gap 0.16 s.

So one frozen session that only receives data is dropped at its lease without a stall. The
stall needs a BLOCK-class send toward a full link, as in fleet-01 and fleet-02 and in trig-01.
In fleet-01 that kind of stall lasted about 10 s. After the shared-router stall, a
heartbeat-expiry fault (`root heartbeat expired`, monotonic 23059201.670) and an `end` were
observed on a **new request** of 222. This does **not** show that the stall stopped a walking
robot: 222's last non-zero walk reference was at monotonic 23059186.503 (r222 references file of
`s4-fleet-01`), and that request was already `disarmed` at 23059187.686 (r222 execution status
file); the expiry at 23059201.670 belongs to a different `request_id`. These three values are the
external reviewer's reading of the raw files under `s4/s4-fleet-01/` on h100; the raw files are
not in this directory. fault-01 (max heartbeat gap 0.159 s, 222 kept walking) is not a case of a
stall stopping a walk, and it did not reproduce a stall.

## Files

- Per run: `results.json`, `manifest.json`, `hosts.json`, `marks.jsonl` (harness steps),
  `runner.log`.
- In Git LFS: `root-a.log`, `load.jsonl`, and `ss.jsonl` (TCP sockets per process every
  0.25 s).
- `raw/` (Git LFS): each robot's reference-port packets, pc2 execution samples, relayed inputs
  and peer readiness rows, plus the costmap switch's drop counters.
- `llm-choice/`: the provider failure of the only plumbing try.
- Not committed (in `~/g1-fleet-evidence/s4/`): Host state folders, physics logs, and the
  py-spy and Host-thread dumps of the diagnostic runs.
