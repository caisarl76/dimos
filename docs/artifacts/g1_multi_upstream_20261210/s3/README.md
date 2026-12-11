# S3 evidence: one-robot fleet sim on h100

`run-fleet.sh <run> 222` on h100 (GPU 4, `--cpuset-cpus 88-95,184-191`, 16 CPUs), image
`jihun/dimos-a2-sim:20261210b` (`sha256:e39d0d7e3ffcde8540871a877d44b8f7563cf7d7b3dc8b43bd80c89e12eec47f`),
controller binary sha256 `87aaac59adb0cf47…` (DDS domain patch), DDS domain 1, sim ports 18556/18557.
Harness: `../demo_navigation_fleet.py` (`../run_fleet.sh`, `../hosts-sim.json`).

| Run | Code | Result |
|---|---|---|
| `h100-s3-fleet-01` | 7861c1d7c4 | 8/9; `pc2_only_stop` failed on a harness window (below) |
| `h100-s3-fleet-02` | 1c0b1f9091 | 9/9, exit 0 |

`s3-fleet-01`: the (g) check judged relayed inputs up to the first status sample that showed the
expiry. That sample is read after the pc2 declared it, so it took in the pc2's own
`cancellation_pending` input (seen in `s3-fleet-02`, `peer_inputs_around_expiry`). 1c0b1f9091
ends the window at the last status sample before the expiry; the peer's own readiness stayed
ready through the drop in both runs.

Files per run: `results.json` (cases with evidence, CPU load), `manifest.json`, `hosts.json`
(the run's hosts file), `runner.log`, `root-{a,b}.log` (root `dimos run` of each Host set),
`host-{a,b}-<host>.jsonl` (each Host's own structured log: the (f) times). The full run folders
(physics, references, inputs, execution samples) stay in `~/g1-fleet-evidence/s3/`.

Idle after each stop, run 02: verified after the run by the task review from the raw files in
`h100-s3-fleet-02/raw/` (`references.jsonl`: time and planner mode of each packet at the
reference port; `execution-*.jsonl`: the pc2 status samples). From the event to the next operator
begin (or to the end of the run's Host set), planner packets per stop:

| Stop | Mode 1 (last after the event) | Mode 0 (last) | Any planner packet from +2.0 s on |
|---|---|---|---|
| (g) drop | 47 (0.98 s) | 0 | 0, up to 4.4 s |
| (e) SIGSTOP | 43 (0.90 s) | 0 | 0, up to 5.0 s |
| (c) root SIGKILL | 45 (0.95 s) | 0 | 0, up to 35.2 s |
| (d) root + workstation Host | 9 (0.18 s) | 34 (0.89 s) | 0, up to 4.1 s |

The run-02 harness only counted mode-1 packets. From S4 on, the harness logs every planner field
and the `end` command. Each stop case then requires idle from the limit to the next begin: no
planner packet, or only IDLE packets (mode 0, zero movement and speed) holding one heading
(facing within 0.02 rad). A turn in place, which is mode 0 with a moving facing, fails.

Robot IPs: give the root `ROBOT_IPS=` in its own environment only. A `--robot-ips` flag on the
root command line is pinned into every hosted fragment. The fragments' zenoh sessions then also
dial `<robot ip>:7447` (`zenohservice._default_connect_endpoints`), and a client-mode start fails
("zenoh client mode needs a reachable router").
