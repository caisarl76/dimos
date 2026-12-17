# 12/18 rehearsal Wi-Fi and clock check (read-only)

`netcheck.py` runs on the workstation. Per PC2 it measures:

- ping round trips (min, median, p95, max), loss, and the longest run of lost pings
- the PC2 clock minus the workstation clock (one SSH session that only prints `date`)
- read-only clock sync status (`timedatectl`, `chronyc tracking` if chrony is installed)

It starts, stops and changes nothing on the PC2s: no settings, packages, deploys, and no SONIC
start or stop. Running it needs the user's approval (SSH to the PC2s at the venue).

Limits so it never holds up the rehearsal (review R25): ssh runs with `BatchMode=yes` (no
password prompt; key login only), a 5 s connect limit and a dead link noticed in about 6 s. Each
clock answer may take 2 s (the first 6 s), the clock check 30 s, the status read 20 s, the pings
the run time plus 20 s. A PC2 that misses a limit is written down as not measured (or as measured
up to that point, with `stopped`); the other PC2 is still measured. Every process the tool
started is killed at the end, and no child reads the terminal.

Ping (review R26): `exit_code` 0 or 1 with ping lines is a measurement; anything else, or no ping
lines, is `error` and never counted as loss. Ping loss is a guide to the Wi-Fi only; how the
1.0 s HTTP lease and keepalive behave on that Wi-Fi needs its own check.

    python3 netcheck.py --host 224=<user>@192.168.0.224 --host 222=<user>@192.168.0.222 \
        --seconds 120 --out ~/aix-1223/netcheck-1218.json

What the numbers decide (event sync design 4.3, 4.6):

| number | used for |
|---|---|
| RTT min, p95 | clock estimate (half the shortest round trip per robot); 20 / 50 ms limits |
| longest loss run | whether the 1.0 s fleet lease and the 0.3 s x 3 link-lost rule hold on this Wi-Fi |
| PC2 clock spread | whether "synced clocks assumed" works, or `--correct-clock` is needed |
| chrony / NTP status | whether to set up chrony on the PC2s later |

Offline self-check: `bash selfcheck.sh OUT.json` (own user and network namespace, lo with 3 ms
delay and 10 % loss, a fake ssh). Four hosts: one that answers, one that never answers, one that
stops after 5 answers, one name ping cannot resolve. 2026-12-17: PASS in 30 s. Answering host:
RTT 6.0 ms, loss 18-24 %, clock +0.2 +- 0.2 ms (20/20); never-answering host: clock "no answer
in time", status timed out, ping still measured; stopping host: 5/20 samples kept, `stopped`
noted; bad name: ping `error` (exit 2), its clock still measured. It shows the tool works; the
numbers are not field data.
