#!/usr/bin/env bash
# Two robots wave together in MuJoCo, started by the event coordinator (wave_cases.py), offline in
# a user + network namespace with only lo. Needs the stand-ins that run-event-sync.sh built.
#   run-wave.sh <scratch dir with standin_222, standin_224> <out dir> <approved table (JSON)>
#               <wave_x3_dex3.npz> <GEAR-SONIC snapshot dir> <scene_43dof.xml> [case,case]
set -euo pipefail
scratch=${1:?}; out=${2:?}; pairs=${3:?}; dex3=${4:?}; model=${5:?}; scene=${6:?}; cases=${7:-full,stop_222,stop_all}
here=$(cd "$(dirname "$0")" && pwd)
repo=${REPO:-$(cd "$here/../../../.." && pwd)}
py=${PYTHON:-/home/jihun/work/dimos-g1-fleet-motion/.venv/bin/python}
# The policy runs on GPU ${CUDA_VISIBLE_DEVICES:-0}: on the CPU two robots at once take about 20 ms
# a tick, the whole 50 Hz budget. One math thread per process for the rest, or the two 50 Hz physics loops fall behind real time.
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
mkdir -p "$out"
unshare --user --map-root-user --net /bin/bash -c '
  set -e; ip link set lo up; ip link set lo multicast on; ip route add 224.0.0.0/4 dev lo
  cd "$1" && PYTHONPATH="$1:$1/docs/artifacts/g1_aix1223/sim" exec "$2" -u "$3/wave_cases.py" \
    --standin-224 "$4/standin_224" --standin-222 "$4/standin_222" --out "$5" --pairs "$6" \
    --motion-224 "$1/dimos/robot/unitree/g1/test_data/motion_player/wave_x3.npz" \
    --motion-222 "$7" --model-dir "$8" --scene "$9" --cases "${10}" --cuda
' _ "$repo" "$py" "$here" "$scratch" "$out" "$pairs" "$dex3" "$model" "$scene" "$cases" 2>&1 | tee "$out/wave-run.log"
