#!/bin/bash
# Fleet dance process-level simulation (plan Task 10, C4) on this workstation, in its own user
# and network namespace (loopback only, multicast on): no robot, no LAN, no other session's DDS.
# The harness signals only processes it started (see demo_fleet_dance_sim.py).
# Usage: run-fleet-dance.sh <run-name> [case,case,...]
# Exit 0 only if every case passed; nonzero on a failed case, an unknown case or the timeout
# (FLEET_SIM_TIMEOUT seconds, default 3600).
# Output: docs/artifacts/g1_fleet_motion_20261214/<run-name>/ (results.json, runner.log; the
# per-case stacks/ folder with the raw logs is not for the repo).
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
name=${1:?run name}; cases=${2:-}
out=$here/$name
mkdir -p "$out"
timeout --signal=TERM --kill-after=120s "${FLEET_SIM_TIMEOUT:-3600}" \
  unshare --user --map-root-user --net /bin/bash -c '
  set -e
  ip link set lo up; ip link set lo multicast on; ip route add 224.0.0.0/4 dev lo
  cd "$1"
  exec .venv/bin/python -u -m dimos.robot.unitree.g1.demo_fleet_dance_sim --out "$2" ${3:+--cases "$3"}
' _ "$repo" "$out" "$cases" 2>&1 | tee "$out/runner.log"
