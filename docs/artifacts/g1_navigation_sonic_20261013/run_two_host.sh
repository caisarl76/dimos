#!/usr/bin/env bash
# Two-host MuJoCo regression, isolated in a private user + network namespace.
# Usage: run_two_host.sh <run-name>   -> two-host-sim/<run-name>/ and <run-name>.runner.log
# Needs build/sonic-navigation-runtime (native controller + assets), the PointLIO and
# ray-map result/bin links, and a quiet host (one sim at a time).
# SONIC_SIM_GPU picks the GPU index (default 1); SONIC_SIM_DDS_DOMAIN the DDS domain of the
# simulator and controller (default 0; non-zero needs a runtime built with native-dds-domain.patch).
set -uo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../.." && pwd)
groot=${GROOT:-/home/jihun/work/GR00T-WholeBodyControl}
out="$here/two-host-sim/$1"
mkdir -p "$(dirname "$out")"
HOST_NETNS=$(readlink /proc/self/ns/net)
export HOST_NETNS ROOT="$root" GROOT="$groot"
timeout --signal=TERM --kill-after=30s 900 unshare --user --map-root-user --net /bin/bash -c '
    set -euo pipefail
    ip link set lo up
    ulimit -l 524288  # 512 MiB per process: 2.4x the 216 MiB measured with peer host SHM on (frontier-v2-shm, 1 s samples); 64 MiB dropped global_map
    cd "$ROOT"
    export PYTHONPATH="$ROOT:$GROOT"
    export PYTHONDONTWRITEBYTECODE=1
    exec .venv/bin/python -u docs/artifacts/g1_navigation_sonic_20261013/demo_navigation_sim.py --stage two-host --output "$1" --groot "$GROOT" --host-netns "$HOST_NETNS" --gpu "${SONIC_SIM_GPU:-1}" --reference-port 18556 --feedback-port 18557 --pacing absolute --dds-domain "${SONIC_SIM_DDS_DOMAIN:-0}"
' two-host "$out" > "${out}.runner.log" 2>&1
rc=$?
echo "exit $rc" >> "${out}.runner.log"
exit $rc
