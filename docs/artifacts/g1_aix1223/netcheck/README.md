# 12/18 rehearsal Wi-Fi and clock check (read-only)

`netcheck.py` runs on the workstation. Per PC2 it measures:

- ping round trips (min, median, p95, max), loss, and the longest run of lost pings
- the PC2 clock minus the workstation clock (one SSH session that only prints `date`)
- read-only clock sync status (`timedatectl`, `chronyc tracking` if chrony is installed)

It starts, stops and changes nothing on the PC2s: no settings, packages, deploys, and no SONIC
start or stop. Approved for the 12/18 rehearsal (review, 12/17) within this scope only: ping from
the workstation to 222 and 224; over SSH, `date`, `timedatectl show` and `chronyc -n tracking`;
results saved on the workstation. Not in scope: any setting or time-sync change, packages, file
copies, SONIC start or stop, robot motion commands.

At the venue (`--note` goes into the result file; write the network and each robot's state):

    # 0: key login works (exit 0), else every clock check fails fast with "no answer"
    ssh -o BatchMode=yes -o ConnectTimeout=5 unitree@192.168.0.224 true; echo $?
    ssh -o BatchMode=yes -o ConnectTimeout=5 unitree@192.168.0.222 true; echo $?
    # A: robots waiting (the base measurement)
    python3 netcheck.py --host 224=unitree@192.168.0.224 --host 222=unitree@192.168.0.222 \
        --seconds 120 --note "A: robots waiting; event router; 224 <state>, 222 <state>" \
        --out ~/aix-1223/netcheck-1218-A.json
    # B: only if the rehearsal lead agrees it does not disturb the rehearsal
    python3 netcheck.py ... --seconds 120 --note "B: during <what>; 224 <state>, 222 <state>" \
        --out ~/aix-1223/netcheck-1218-B.json

Use the IP form (`unitree@IP`), not the ssh aliases (`pc2_1`, `pc2_222`): ping takes the part after
`@`, and it cannot resolve an ssh alias. If key login fails, `--shell "ssh -o ConnectTimeout=5
-o ServerAliveInterval=2 -o ServerAliveCountMax=3 {target}"` drops BatchMode, and ssh then asks
for the password on the terminal, once per PC2 for the clock check (within the 6 s first-answer
limit) and once for the status read. Key login avoids this; setting it up is a change on the
PC2 and is not in the approved scope.

The file also keeps the start time, the requested and the actual run time (`took_s`, and per
ping `ping_took_s` from ping's own summary), and this workstation's `ip -br addr` and `ip route`.

Limits so it never holds up the rehearsal (review R25): ssh runs with `BatchMode=yes` (no
password prompt; key login only), a 5 s connect limit and a dead link noticed in about 6 s. Each
clock answer may take 2 s (the first 6 s), the clock check 30 s, the status read 20 s, the pings
the run time plus 20 s. A PC2 that misses a limit is written down as not measured (or as measured
up to that point, with `stopped`); the other PC2 is still measured. Every process the tool
started is killed at the end, and no child reads the terminal.

Ping (review R26): `exit_code` 0 or 1 with ping lines is a measurement; anything else, or no ping
lines, is `error` and never counted as loss. Ping loss is a guide to the Wi-Fi only; how the
1.0 s HTTP lease and keepalive behave on that Wi-Fi needs its own check.

What the numbers decide (event sync design 4.3, 4.6):

| number | used for |
|---|---|
| RTT min, p95 | clock estimate (half the shortest round trip per robot); 20 / 50 ms limits |
| longest loss run | whether the 1.0 s fleet lease and the 0.3 s x 3 link-lost rule hold on this Wi-Fi |
| PC2 clock spread | whether "synced clocks assumed" works, or `--correct-clock` is needed |
| chrony / NTP status | whether to set up chrony on the PC2s later |

Offline self-check: `bash selfcheck.sh OUT.json` (own user and network namespace, lo with 3 ms
delay and 10 % loss, a fake ssh). Four hosts: one that answers, one that never answers, one that
stops after 5 answers, one name ping cannot resolve. 2026-12-17: PASS in 151 s (the short run about 30 s). Answering host:
RTT 6.0 ms, loss 18-24 %, clock +0.2 +- 0.2 ms (20/20); never-answering host: clock "no answer
in time", status timed out, ping still measured; stopping host: 5/20 samples kept, `stopped`
noted; bad name: ping `error` (exit 2), its clock still measured. Then two 120 s runs at once (0.2 s and 0.05 s interval, two hosts each) check that every ping
takes its own 120 s (review R27); in the self-check, under the 10 % loss, all four took
120.7-120.8 s.

Review R27, 2026-12-17: on this workstation a new pipe holds only 8 KB (the user's pipe pages are
over `fs.pipe-user-pages-soft`), and 120 s of ping output is about 36 KB. The version before R27
read the second ping only after the first ended: in a 120 s, two-host run its second ping blocked
and was reported "did not end in time" (at 0.2 s and at 0.05 s); the run took 140 s. With the
output in files both pings took 119.9 s (0.2 s) and 120.3 s (0.05 s), 600/600 and 2400/2400.
It shows the tool works; the numbers are not field data.
