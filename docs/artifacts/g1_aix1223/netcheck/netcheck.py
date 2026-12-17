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

"""Read-only Wi-Fi and clock check for the 12/18 rehearsal (event sync review, Part A item 4).

Run on the workstation. Per PC2: ping round trips (min, median, p95, max), loss, the longest
run of lost pings (does a 1 s lease survive this Wi-Fi?), the PC2 clock minus the workstation
clock (one SSH session that only prints `date`; offset from the shortest round trip, +- half of
it), and read-only clock sync status (timedatectl, chronyc tracking if chrony is there). It
starts, stops and changes nothing on the PC2s.

    python netcheck.py --host 224=unitree@192.168.0.224 --host 222=unitree@192.168.0.222 \\
        --seconds 120 --out ~/aix-1223/netcheck-1218.json

--shell replaces the ssh command (an offline self-check uses "sh -c"). Every PC2 step has a
time limit (review R25): a PC2 that does not answer is marked unmeasured and the others go on.
A ping that cannot run is an error, not 100 % loss (review R26). Ping output goes to files, so
a long run never fills a pipe and holds a ping up (review R27). Ping loss is a guide to the
Wi-Fi only; how the 1 s HTTP lease behaves needs its own check.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import queue
import re
import shlex
import statistics
import subprocess
import tempfile
import threading
import time
from typing import Any

_RTT = re.compile(r"icmp_seq=(\d+) .*time=([\d.]+) ms")
_LOST = re.compile(r"no answer yet for icmp_seq=(\d+)")
_TOOK = re.compile(r"packets transmitted, .* time (\d+)ms")
STATUS_CMD = (
    "timedatectl show -p NTP -p NTPSynchronized -p TimeUSec 2>&1; "
    "echo '--- chrony'; (command -v chronyc >/dev/null && chronyc -n tracking 2>&1) "
    "|| echo 'chronyc not installed'"
)
# No password prompt, a 5 s connect limit, and a dead link noticed within ~6 s (review R25).
SSH = "ssh -o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=2 -o ServerAliveCountMax=3 {target}"


def ping_stats(
    lines: list[str], count: int, interval_s: float, exit_code: int = 0, stderr: str = ""
) -> dict[str, Any]:
    """From `ping -O` output: round-trip stats (ms), loss, and the longest run of lost pings.
    ping exits 0 with answers and 1 with none; anything else, or output with no ping lines at
    all, is a failed command, reported as an error and not as loss (review R26)."""
    rtt: dict[int, float] = {}
    seen = 0
    for line in lines:
        m = _RTT.search(line)
        if m:
            rtt[int(m[1])] = float(m[2])
        seen += bool(m or _LOST.search(line))
    if exit_code not in (0, 1) or not seen:
        return {"error": f"ping exit {exit_code}, {seen} ping lines: {stderr.strip()[:200]}"}
    got = sorted(rtt.values())
    took = next((int(m[1]) / 1000 for m in map(_TOOK.search, lines) if m), None)
    longest = run = 0
    for seq in range(1, count + 1):
        run = 0 if seq in rtt else run + 1
        longest = max(longest, run)
    out: dict[str, Any] = {
        "exit_code": exit_code,
        "ping_took_s": took,  # ping's own count of its run; ~ count x interval unless held up
        "sent": count,
        "received": len(got),
        "loss": 1 - len(got) / count if count else None,
        "longest_loss_s": longest * interval_s,
    }
    if got:
        out.update(
            min_ms=got[0],
            median_ms=statistics.median(got),
            p95_ms=got[min(len(got) - 1, int(0.95 * len(got)))],
            max_ms=got[-1],
        )
    return out


def clock_offset(
    shell: list[str], samples: int, answer_s: float = 2.0, total_s: float = 30.0
) -> dict[str, Any]:
    """PC2 wall clock minus this one: a shell that prints `date +%s.%N` per line read. Each
    answer may take answer_s (the first, which pays for the login, 3x that) and the whole check
    total_s; past either it ends with what it has. The shell is always killed at the end."""
    proc = subprocess.Popen(
        [*shell, "while read x; do date +%s.%N; done"],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    assert proc.stdin and proc.stdout
    lines: queue.Queue[str] = queue.Queue()
    stream = proc.stdout

    def pump() -> None:
        for line in stream:
            lines.put(line)

    threading.Thread(target=pump, daemon=True).start()
    end = time.monotonic() + total_s
    best: tuple[float, float] | None = None  # (round trip, offset)
    got, why = 0, ""

    def ask(limit: float) -> str:
        assert proc.stdin
        proc.stdin.write("x\n")
        proc.stdin.flush()
        return lines.get(timeout=max(0.0, min(limit, end - time.monotonic())))

    try:
        ask(3 * answer_s)  # the first answer pays for the login; not used
        for _ in range(samples):
            t0, m0 = time.time(), time.monotonic()
            remote = float(ask(answer_s))
            t1, m1 = time.time(), time.monotonic()
            got += 1
            if best is None or m1 - m0 < best[0]:
                best = (m1 - m0, remote - (t0 + t1) / 2)
            time.sleep(0.05)
    except queue.Empty:
        why = "no answer in time"
    except (OSError, ValueError) as error:  # the shell ended, or printed something else
        why = f"{type(error).__name__}: {error}"
    finally:
        proc.kill()
        _, err = proc.communicate(timeout=5)
    out: dict[str, Any] = {"samples": got, "tried": samples}
    if why:
        out["stopped"] = f"{why}; {err.strip()[:200]}".strip("; ")
    if best is None:
        out["error"] = out.pop("stopped", "no answers")
    else:
        out.update(offset_ms=best[1] * 1000, uncertainty_ms=best[0] / 2 * 1000)
    return out


def main() -> None:
    a = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    a.add_argument("--host", action="append", required=True, help="NAME=user@IP")
    a.add_argument("--seconds", type=float, default=120.0)
    a.add_argument(
        "--interval", type=float, default=0.2, help="ping interval (>= 0.2 s unprivileged)"
    )
    a.add_argument("--clock-samples", type=int, default=50)
    a.add_argument("--shell", default=SSH, help="how to run a command on the PC2")
    a.add_argument("--out", type=Path, required=True)
    a.add_argument(
        "--note", action="append", default=[], help="what is going on (robot states, condition)"
    )
    args = a.parse_args()
    hosts = dict(h.split("=", 1) for h in args.host)
    count = max(1, int(args.seconds / args.interval))
    # Not ping -w: with it, ping sends until `count` answers come, which hides the loss. ping -c
    # ends after `count` sends plus at most ~10 s for late answers; past that it is killed.
    deadline = args.seconds + 20
    t_start = time.monotonic()
    logs = {name: (tempfile.TemporaryFile("w+"), tempfile.TemporaryFile("w+")) for name in hosts}
    pings = {
        name: subprocess.Popen(
            ["ping", "-n", "-O", "-i", str(args.interval), "-c", str(count),
             target.rsplit("@", 1)[-1]],
            stdin=subprocess.DEVNULL,  # a child never reads this terminal
            stdout=logs[name][0],
            stderr=logs[name][1],
        )
        for name, target in hosts.items()
    }  # fmt: skip
    result: dict[str, Any] = {
        "at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "notes": args.note,
        "requested_s": args.seconds,
        "interval_s": args.interval,
        "workstation_net": {  # read-only, this machine only
            cmd: subprocess.run(cmd.split(), capture_output=True, text=True, timeout=5).stdout
            for cmd in ("ip -br addr", "ip route")
        },
        "robots": {},
    }
    try:
        for name, target in hosts.items():  # the clock checks run while the pings run
            shell = shlex.split(args.shell.format(target=target))
            entry: dict[str, Any] = {"target": target}
            try:
                entry["clock"] = clock_offset(shell, args.clock_samples)
            except Exception as error:
                entry["clock"] = {"error": f"{type(error).__name__}: {error}"}
            try:  # on its own: a failed clock check does not skip it
                entry["sync_status"] = subprocess.run(
                    [*shell, STATUS_CMD],
                    stdin=subprocess.DEVNULL,
                    capture_output=True,
                    text=True,
                    timeout=20,
                ).stdout
            except Exception as error:
                entry["sync_status"] = f"error: {type(error).__name__}: {error}"
            result["robots"][name] = entry
        for name, proc in pings.items():
            try:
                proc.wait(timeout=max(1.0, deadline - (time.monotonic() - t_start)))
            except subprocess.TimeoutExpired:
                result["robots"][name]["ping"] = {"error": "ping did not end in time"}
                continue
            for f in logs[name]:
                f.seek(0)
            out, err = (f.read() for f in logs[name])
            result["robots"][name]["ping"] = ping_stats(
                out.splitlines(), count, args.interval, proc.returncode, err
            )
    finally:  # nothing this tool started stays running
        for proc in pings.values():
            if proc.poll() is None:
                proc.kill()
                proc.wait()
        for files in logs.values():
            for f in files:
                f.close()
    result["took_s"] = time.monotonic() - t_start
    offsets = {n: e["clock"].get("offset_ms") for n, e in result["robots"].items()}
    known = [v for v in offsets.values() if v is not None]
    if len(known) >= 2:
        result["pc2_offset_spread_ms"] = max(known) - min(known)
    args.out.expanduser().write_text(json.dumps(result, indent=1) + "\n")
    for name, e in result["robots"].items():
        p, c = e["ping"], e["clock"]
        ping = (
            f"ping ERROR {p['error']}" if "error" in p else
            f"rtt min/med/p95/max {p.get('min_ms')}/{p.get('median_ms')}/{p.get('p95_ms')}"
            f"/{p.get('max_ms')} ms, loss {p['loss']:.1%}, longest loss {p['longest_loss_s']:.1f} s"
        )  # fmt: skip
        clock = (
            f"clock ERROR {c['error']}" if "error" in c else
            f"clock {c['offset_ms']:+.1f} ms +- {c['uncertainty_ms']:.1f} ({c['samples']}/{c['tried']})"
        )  # fmt: skip
        print(f"{name}: {ping}; {clock}")
    print(f"PC2 clock spread: {result.get('pc2_offset_spread_ms')} ms -> {args.out}")


if __name__ == "__main__":
    main()
