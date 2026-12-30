# Dependency manifest on h100_174 (2026-12-21)

The same suite as `env.md`, run on the server `h100_174` (host `mncsvr12`) on GPU 2 only, in docker. Everything
not listed here is the workstation's file, byte for byte. The server folder is
`/mnt/data01/jhkim/g1_bottle_handover_sim/` (its `README.md` has the commands); the workstation side is
`/mnt/data/jihun/g1_bottle_handover_sim/h174/` (`sync.sh env`, `sync.sh code`).

## Host and containers

- 8 x H100 80GB HBM3, driver 580.126.09 (workstation: 580.196.07). Only GPU 2 (`GPU-bda6d4e6…`) is used.
- Image `jihun/g1-handover-sim:20261221` = `jihun/dimos-a2-sim:20261208` (Ubuntu 24.04, glibc 2.39, CUDA 13.0
  runtime `libcudart.so.13.0.96` as on the workstation) + `socat` 1.8.0.0 (workstation 1.7.4.1), `tmux`, `strace`.
- Every container: `--gpus device=2`, never `--privileged` (a privileged container sees all 8 GPUs; CUDA and EGL
  device 0 is then host GPU 0). `unshare --user --map-root-user --net` and `nsenter` need only
  `--security-opt seccomp=unconfined --security-opt apparmor=unconfined`.
- Containers run as the server user (uid 3007, no passwd entry): `USER=jihun`, `LOGNAME=jihun`, `HOME=/tmp/home`.
- `LD_LIBRARY_PATH=/home/jihun/TensorRT/TensorRT-10.13.0.35/lib` (TensorRT loads `libnvinfer_builder_resource` by
  name), as on the workstation.
- Workstation absolute paths are kept: `B/fs/home/jihun` is mounted at `/home/jihun`, `B/fs/mnt/data/jihun` at
  `/mnt/data/jihun`, `B/fs/mnt/data/cache/huggingface` at `/mnt/data/cache/huggingface` (read-only),
  `B/fs/opt/onnxruntime` at `/opt/onnxruntime` (read-only).
- CPUs: sim container 88-95,184-191 (16 threads, NUMA node 1); policy server 40-43,136-139 (NUMA node 0, the GPU 2
  side). The first gate runs (`h174-smoke-01`, `h174-normal-01..03`) used sim 88-93,184-189 and policy
  94-95,190-191.

## Policy server

- Container `jihun-g1-handover-policy`, `sonic_policy_server.py --policy-path
  /mnt/data/jihun/g1_models/wbt_groot_handover261015_he_full/pretrained_model --port 5572 --backbone-dtype
  bfloat16 --noise-scale 0`, `HF_HUB_OFFLINE=1`. Port 5572 lives in the container's own network namespace; the sim
  container joins it (`--network container:jihun-g1-handover-policy`), so `run_sim.py --policy-port 5572` works
  unchanged. GPU memory after ready: 10021 MiB.
- lerobot `82cf60880` (`src`, `examples/g1_dex3_training`), its `.venv` (CPython 3.13.13, torch 2.11.0+cu128,
  transformers 5.5.4) and the venv's base interpreter (`/mnt/data/jihun/miniforge3`: `bin/python3.13`, stdlib,
  `lib/*.so*`): copies of the workstation's.
- Checkpoint `model.safetensors` sha256 `f785a6ea3c576b95efc4b947a33edf6817247296a669eb29f02dfcff32e46049`
  (equal on both machines).
- Hugging Face cache: only `hub/models--nvidia--GR00T-N1.7-3B` (revision `2fc962b9…`) and
  `hub/models--nvidia--Cosmos-Reason2-2B` (revision `9ce19a19…`). `strace -e trace=%file` of the server start shows
  that the load opens only these two. They were seeded from the server's `/mnt/data01/jhkim/huggingface` (same
  revisions) and then made equal to the workstation's with `rsync --delete` (equal file lists and sizes).

## Deploy and models

- `/mnt/data/jihun/gr00t-e182107`: a copy of the deploy worktree. Binary sha256 `b73be2fd…97b7` (equal). Its `.git`
  is a stub whose `HEAD` is `e182107bb70e03e3dbf5d8651a73dffe34111abf` (no objects); `run_sim.py` only reads
  `git rev-parse HEAD` there.
- TensorRT 10.13.0.35: only `libnvinfer`, `libnvinfer_builder_resource`, `libnvonnxparser`, `libnvinfer_plugin`.
  ONNX Runtime 1.16.3 (`/opt/onnxruntime`).
- `models/`: the 108 non-`.trt` files pass `sha256sum -c models.sha256`. The three TensorRT engines were built on
  GPU 2 by the deploy itself (it builds a missing `.trt` next to its ONNX file; build log on the server,
  `engines/deploy.log`):

  | File | sha256 (H100 build) |
  |---|---|
  | `policy/sonic_v1_1/policy_model_decoder.trt` | `4bbe33d39b307672e69ac88508a9292596e95cba1bfe10bc99a193d95135f961` |
  | `policy/sonic_v1_1/encoder_model_encoder.trt` | `0040b293ebc954b49777ae47ab2c8c21da4f5ca3e8aacfae4428dfd07a1eebf6` |
  | `planner/target_vel/V2/planner_planner_sonic.trt` | `2acffd71cf1025f9a7303e2874ce28f7bd9253cf273e2d12312bb4142c8819c3` |

## Simulator Python

`/home/jihun/work/GR00T-WholeBodyControl/.venv_sim` (exact copy), its base CPython 3.10.20
(`~/.local/share/uv/python/cpython-3.10.20-linux-x86_64-gnu`), `external_dependencies/unitree_sdk2_python` and
`/home/jihun/work/.enpire-runtime/g1-bottle-sim-20261006`: copies. `gear_sonic` comes from `PYTHONPATH=GROOT` as on
the workstation. MuJoCo EGL renders on the H100 (`NVIDIA H100 80GB HBM3/PCIe/SSE2`).

## DimOS side

- Python: the image's `/opt/venv/dimos` (CPython 3.12.13). Every package both venvs have has the same version as in
  the workstation `.venv`; the image has 10 more (edgetam-dimos, iopath, lap, polars, polars-runtime-32,
  portalocker, timm, ultralytics, ultralytics-thop, unitree-sdk2py-dimos). `dimos` comes from `PYTHONPATH` (the
  worktree copy), not an editable install.
- Code: `sync.sh code` puts a shallow git checkout of the worktree's HEAD (`d5a3cff3a4`) on the server plus every
  changed and untracked, not ignored file; LFS files stay pointers (none is read by the suite). After the sync,
  `git rev-parse HEAD` and the `git status --porcelain` file set are the same on both machines (9 lines).
