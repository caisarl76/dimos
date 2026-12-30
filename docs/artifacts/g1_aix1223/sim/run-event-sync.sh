#!/usr/bin/env bash
# Event two-robot sync, offline process sim (event sync plan Task 5).
# Builds the controller stand-in from each robot's deploy source. 224 = a9d20b2 (the base of 224's
# deploy), read from the GR00T repo with git archive (nothing in that repo changes). 222 = the
# controller 222 dances with (~/GR00T-WholeBodyControl-sonic-telemetry-20261001, not a git
# checkout): a read-only copy in SRC_222. SRC_222=e182107 builds the bottle deploy instead
# (-DHARNESS_BUILD). Then runs event_cases.py in a user + network
# namespace with only lo (no LAN, no other session's traffic; iptables and tc act only there).
#   run-event-sync.sh <scratch dir> <out dir> [case,case,...]
set -euo pipefail
scratch=${1:?scratch dir}; out=${2:?out dir}; cases=${3:-}
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../../.." && pwd)
groot=${GROOT:-/home/jihun/work/GR00T-WholeBodyControl}
py=${PYTHON:-/home/jihun/work/dimos-g1-fleet-motion/.venv/bin/python}
deploy=gear_sonic_deploy/src/g1/g1_deploy_onnx_ref
mkdir -p "$scratch" "$out"
: > "$out/standins.new"
src_222=${SRC_222:-/mnt/data/jihun/g1-aix1223/sonic-telemetry-20261001-src}
for robot in 222 224; do
  rev=$([ $robot = 222 ] && echo "$src_222" || echo a9d20b2)
  # Always built: a binary left from another source would run silently (Codex review 12/18).
  flag=""
  if [ -d "$rev" ]; then
    inc="$rev/g1_deploy_onnx_ref"
  else
    src="$scratch/src-$rev" && rm -rf "$src" && mkdir -p "$src"
    git -C "$groot" archive "$rev" "$deploy" | tar -x -C "$src"
    inc="$src/$deploy"
    [ "$rev" = e182107 ] && flag=-DHARNESS_BUILD
  fi
  g++ -std=c++20 -O1 $flag -I "$inc/include" "$here/controller_standin.cpp" \
    "$inc/src/cnpy.cpp" -o "$scratch/standin_$robot" -lzmq -lz -lpthread
  # The binary's hash too: a changed stand-in or source under the same name is another build.
  echo "stand-in $robot built from $rev${flag:+ ($flag)} sha256 $(sha256sum < "$scratch/standin_$robot" | cut -c1-16)" \
    | tee -a "$out/standins.new"
done
# Results of earlier runs stay for the cases not run now: drop them when the controllers changed.
if ! cmp -s "$out/standins.new" "$out/standins.txt"; then rm -f "$out/results.json"; fi
mv "$out/standins.new" "$out/standins.txt"
unshare --user --map-root-user --net /bin/bash -c '
  set -e; ip link set lo up; ip link set lo multicast on; ip route add 224.0.0.0/4 dev lo
  cd "$1" && PYTHONPATH="$1" exec "$2" -u "$3/event_cases.py" --standin-224 "$4/standin_224" \
    --standin-222 "$4/standin_222" --out "$5" ${6:+--cases "$6"}
' _ "$repo" "$py" "$here" "$scratch" "$out" "$cases" 2>&1 | tee "$out/run.log"
