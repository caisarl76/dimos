#!/bin/bash
# h100 launcher, sibling of /mnt/data01/jhkim/dimos_a2/run.sh (same docker flags; run.sh untouched).
# Usage: run-fleet.sh <run-name> [robots]   -> one fleet sim run on GPU 4 in a container.
# Output: /home/jihun/g1-fleet-evidence/s3/<run-name>/ (one robot) or .../s4/<run-name>/ (two)
# in the container (outside the synced worktree mirror, which the sync script mirrors with
# --delete).
# CPUs: 16 per sim pair. CPUS_222 (default 88-95,184-191) and, for 222,224, CPUS_224 (default
# 80-87,176-183, proposed; confirm with the user before an S4 run). The container gets the union;
# each pair (sim worker, controller, its stand-in Host) is pinned to its own set inside it.
B=/mnt/data01/jhkim/dimos_a2/fs
M=${M:-/home/jihun/work/dimos-g1-multi-upstream}
G=/home/jihun/work/GR00T-WholeBodyControl
name=$1; robots=${2:-222}; shift $(( $# < 2 ? $# : 2 ))
CPUS_222=${CPUS_222:-88-95,184-191}
CPUS_224=${CPUS_224:-80-87,176-183}
case $robots in
  222) O=/home/jihun/g1-fleet-evidence/s3; cpuset=$CPUS_222; pin=(-e FLEET_CPUS_222=$CPUS_222) ;;
  222,224) O=/home/jihun/g1-fleet-evidence/s4; cpuset=$CPUS_222,$CPUS_224
    pin=(-e FLEET_CPUS_222=$CPUS_222 -e FLEET_CPUS_224=$CPUS_224) ;;
  *) echo "robots: 222 or 222,224" >&2; exit 2 ;;
esac
exec docker run --rm --name dimos-a2-$name --privileged --gpus device=4 \
  --user $(id -u):$(id -g) -e HOME=/tmp/home -e SONIC_SIM_GPU=0 -e SONIC_SIM_PROFILE=h100 -e GROOT=$G -e FLEET_SIM_OUT=$O "${pin[@]}" -e LD_LIBRARY_PATH=/home/jihun/TensorRT/TensorRT-10.13.0.35/targets/x86_64-linux-gnu/lib:/opt/onnxruntime/lib \
  --shm-size 8g --ulimit memlock=-1:-1 --cpuset-cpus $cpuset \
  -v $B/home/jihun:/home/jihun -v $B/opt/onnxruntime:/opt/onnxruntime:ro \
  -w $M "$@" ${IMG:-jihun/dimos-a2-sim:20261210b} \
  bash -c "set -e; mkdir -p /tmp/home $O
    uv pip install -q --python /opt/venv/dimos/bin/python --no-deps -e $M
    uv pip install -q --python /opt/venv/sim/bin/python --no-deps -e $G/external_dependencies/unitree_sdk2_python
    echo $G > /opt/venv/sim/lib/python3.10/site-packages/groot.pth
    set +e
    docs/artifacts/g1_multi_upstream_20261210/run_fleet.sh --robots $robots $name; rc=\$?
    tail -4 $O/$name.runner.log; exit \$rc"
