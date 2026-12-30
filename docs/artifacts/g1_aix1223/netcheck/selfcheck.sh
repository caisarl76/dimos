#!/usr/bin/env bash
# Offline self-check of netcheck.py (reviews R25, R26). Runs in its own user and network
# namespace (lo only, 3 ms delay, 10 % loss); nothing leaves the workstation.
#   bash selfcheck.sh OUT.json
# Fake "ssh" by target name: ok = answers; stuck = never answers; half = 5 answers, then
# silent; nohost = a name ping cannot resolve (an error, not loss). Then two 120 s runs with
# two hosts (0.2 s and 0.05 s ping interval) at the same time: each ping must take its own
# 120 s, not wait for the other (review R27; at 0.05 s a ping writes more than a pipe holds).
# About 2.5 min in all.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
if [ -z "${NETCHECK_INNER:-}" ]; then
  NETCHECK_INNER=1 exec unshare --user --map-root-user --net bash "$here/selfcheck.sh" "$(realpath -m "$1")"
fi
out=$1
export PYTHONDONTWRITEBYTECODE=1
ip link set lo up
tc qdisc add dev lo root netem delay 3ms loss 10%
fake=$(mktemp)
trap 'rm -f "$fake"' EXIT
cat >"$fake" <<'SH'
#!/usr/bin/env bash
case "$1" in
  stuck@*) exec sleep 600 ;;
  half@*) n=0; while read -r x; do n=$((n + 1)); [ "$n" -gt 6 ] && exec sleep 600; date +%s.%N; done ;;
  *) exec sh -c "$2" ;;
esac
SH
chmod +x "$fake"
python3 "$here/netcheck.py" --seconds 10 --clock-samples 20 --shell "$fake {target}" \
  --host ok=x@127.0.0.1 --host stuck=stuck@127.0.0.2 --host half=half@127.0.0.3 \
  --host nohost=x@no.such.host.invalid --out "$out" </dev/null
python3 - "$out" "$here" <<'PY'
import json, sys
r = json.load(open(sys.argv[1]))["robots"]
assert "offset_ms" in r["ok"]["clock"] and r["ok"]["clock"]["samples"] == 20, r["ok"]
assert "loss" in r["ok"]["ping"] and r["ok"]["ping"]["exit_code"] == 0, r["ok"]["ping"]
assert r["stuck"]["clock"]["error"].startswith("no answer in time"), r["stuck"]
assert r["stuck"]["sync_status"].startswith("error: TimeoutExpired"), r["stuck"]
assert r["half"]["clock"]["samples"] == 5 and "offset_ms" in r["half"]["clock"], r["half"]
assert r["half"]["clock"]["stopped"].startswith("no answer in time"), r["half"]
assert "error" in r["nohost"]["ping"] and "loss" not in r["nohost"]["ping"], r["nohost"]
assert "offset_ms" in r["nohost"]["clock"], r["nohost"]  # the other checks still ran
assert r["ok"]["ping"]["loss"] > 0.05, r["ok"]["ping"]  # netem drops ~19 %; ping -w would hide it
sys.path.insert(0, sys.argv[2])
from netcheck import ping_stats
seq = ["64 bytes from x: icmp_seq=1 ttl=64 time=6.0 ms", "no answer yet for icmp_seq=2",
       "no answer yet for icmp_seq=3", "64 bytes from x: icmp_seq=4 ttl=64 time=7.0 ms"]
assert ping_stats(seq, 4, 0.2, 0)["loss"] == 0.5
assert ping_stats(seq[1:3], 2, 0.2, 1)["loss"] == 1.0  # exit 1 with lost lines: real loss
assert "error" in ping_stats([], 5, 0.2, 2, "unknown host")  # could not run: not loss
assert "error" in ping_stats(["garbage"], 5, 0.2, 0)  # no ping lines: not loss
print("short run PASS")
PY
for i in 0.2 0.05; do
  python3 "$here/netcheck.py" --seconds 120 --interval "$i" --clock-samples 20 --shell "sh -c" \
    --host a=x@127.0.0.1 --host b=x@127.0.0.2 --note "selfcheck interval $i" \
    --out "$out.120s-$i.json" </dev/null >/dev/null &
done
wait
python3 - "$out" <<'PY'
import json, sys
for i in ("0.2", "0.05"):
    r = json.load(open(f"{sys.argv[1]}.120s-{i}.json"))
    assert r["notes"] == [f"selfcheck interval {i}"] and r["requested_s"] == 120, r
    assert "ip -br addr" in r["workstation_net"] and r["took_s"] < 145, r["took_s"]
    for name in ("a", "b"):
        took = r["robots"][name]["ping"]["ping_took_s"]
        assert took is not None and abs(took - 120) < 3, (i, name, took)
    print(f"120 s at {i} s: ping took", [r["robots"][n]["ping"]["ping_took_s"] for n in "ab"], "s")
print("selfcheck PASS")
PY
