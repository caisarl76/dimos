#!/usr/bin/env bash
# Fleet sim (S3/S4), isolated in a private user + network namespace with lo only.
# Usage: run_fleet.sh [--robots 222[,224]] <run-name>
#   -> $FLEET_SIM_OUT/<run-name>/ (default: fleet-sim/ next to this script) and <run-name>.runner.log
# FLEET_CPUS_<id> (e.g. FLEET_CPUS_224=80-87,176-183): robot <id>'s sim worker, controller and
# stand-in Host run under taskset on that CPU list; unset: not pinned. The root, the
# workstation Host, the harness and the DDS recorders are never pinned.
# FLEET_ARGS: extra harness flags, e.g. --diagnose-tf.
# In the namespace: the sim pair of each robot (MuJoCo worker + native controller on its DDS
# domain), one stand-in Host per robot plus the workstation Host, the root `dimos run`, and
# the harness (demo_navigation_fleet.py). Needs build/sonic-navigation-runtime with the DDS
# domain patch and the PointLIO / ray-map binaries, as run_two_host.sh.
# SONIC_SIM_GPU picks the GPU index (default 1).
set -uo pipefail
robots=222
if [[ ${1:-} == --robots ]]; then robots=$2; shift 2; fi
[[ $# -eq 1 && "$robots" =~ ^[0-9]+(,[0-9]+)*$ ]] || { echo "Usage: run_fleet.sh [--robots 222[,224]] <run-name>" >&2; exit 2; }
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../.." && pwd)
groot=${GROOT:-/home/jihun/work/GR00T-WholeBodyControl}
out="${FLEET_SIM_OUT:-$here/fleet-sim}/$1"
mkdir -p "$(dirname "$out")"
HOST_NETNS=$(readlink /proc/self/ns/net)
cpus=""
for id in ${robots//,/ }; do
    var="FLEET_CPUS_$id"
    [[ -n ${!var:-} ]] && cpus+=" --cpus $id=${!var}"
done
export HOST_NETNS ROOT="$root" GROOT="$groot" ROBOTS="$robots" CPUS="$cpus" FLEET_ARGS="${FLEET_ARGS:-}"
timeout --signal=TERM --kill-after=30s 1800 unshare --user --map-root-user --net /bin/bash -c '
    set -euo pipefail
    ip link set lo up
    ulimit -l 524288  # as run_two_host.sh
    cd "$ROOT"
    export PYTHONPATH="$ROOT:$GROOT"
    export PYTHONDONTWRITEBYTECODE=1 NO_PROXY=127.0.0.1,localhost no_proxy=127.0.0.1,localhost
    exec .venv/bin/python -u docs/artifacts/g1_multi_upstream_20261210/demo_navigation_fleet.py --robots "$ROBOTS" --output "$1" --groot "$GROOT" --host-netns "$HOST_NETNS" --gpu "${SONIC_SIM_GPU:-1}" $CPUS $FLEET_ARGS
' fleet "$out" > "${out}.runner.log" 2>&1
rc=$?
echo "exit $rc" >> "${out}.runner.log"
exit $rc
