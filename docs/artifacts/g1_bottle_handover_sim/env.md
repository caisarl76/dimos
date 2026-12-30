# Dependency manifest (pinned 2026-12-18)

## Deploy (SONIC) `e182107`

- Worktree: `/mnt/data/jihun/gr00t-e182107`. It is a detached worktree of `/home/jihun/work/GR00T-WholeBodyControl`,
  made with `git -C /home/jihun/work/GR00T-WholeBodyControl worktree add --detach /mnt/data/jihun/gr00t-e182107 e182107`.
- LFS:
  - `git lfs pull --include='gear_sonic_deploy/thirdparty/**,gear_sonic/data/robot_model/**'` did nothing, because
    the repository config has `lfs.fetchexclude = *`.
  - All 75 objects were already in the local store. So
    `git lfs checkout 'gear_sonic_deploy/thirdparty/**' 'gear_sonic/data/robot_model/**'` was used. It needs no
    network and changes no config.
- Build: `cd gear_sonic_deploy && source scripts/setup_env.sh && just build` (Release). The log is
  `/mnt/data/jihun/g1_bottle_handover_sim/build-logs/just-build.log`.
  - TensorRT `/home/jihun/TensorRT/TensorRT-10.13.0.35`
  - ONNX Runtime `/opt/onnxruntime`
  - `/usr/bin/c++`
  - NVIDIA driver 580.196.07, 2 × RTX 3060 12 GB
- Binary: `gear_sonic_deploy/target/release/g1_deploy_onnx_ref`, sha256
  `b73be2fde5e691dee4525d5b731e74e2c6f59a2b69e64907798504ac2dd297b7`. `run_sim.py` refuses any other build.
  The hash depends on the build paths. The original's binary (`679c566a…`, built from a different tree) is not
  comparable.

## Model and reference files

Source: `/home/jihun/work/GR00T-WholeBodyControl/gear_sonic_deploy/`, as in the original. They are byte copies
(`cp -a`) under `/mnt/data/jihun/g1_bottle_handover_sim/models/`, with the same relative paths.

Why copies: the deploy writes a new `<prefix><model>.trt` next to the ONNX file when the cached engine's hash does
not match. With copies, the read-only repository is never written. In the smoke runs, every cache hash matched, and
nothing was rewritten.

| File | sha256 |
|---|---|
| `policy/sonic_v1_1/model_decoder.onnx` | `34bae8570d4a4421a5391a5c2befd745d4a02d182ec539e5f9da44c091c67509` |
| `policy/sonic_v1_1/model_encoder.onnx` | `fb97de22819b2057b41459802128d91723d91a25f0ad73e7bfc41a9cf8365bae` |
| `policy/sonic_v1_1/observation_config.yaml` | `4a67713b310932e50aca81f19188c8d76013148e98b15c8b5bbea995f12e59f0` |
| `policy/sonic_v1_1/policy_model_decoder.trt` | `95493343b352ccac34ecf12b8c52aa079f179d247f4382424dedbb3bb8bad1f4` |
| `policy/sonic_v1_1/encoder_model_encoder.trt` | `6d94a4075318a61724132431e4911ce8eadbde294b8eee89b00c58a5fa00f3b3` |
| `planner/target_vel/V2/planner_sonic.onnx` | `39b553e197f62f077975ba38512bc04781a3fc37c2af7c6756e04629f760edea` |
| `planner/target_vel/V2/planner_planner_sonic.trt` | `761cc7bd4418142258c7a45c6c46bf7d4ae6ef9f61b883d84df229c8ad98b7b8` |
| `reference/example/` (104 files) | sha256 of the sorted `sha256sum` lines: `6e7d396e53e6dc2613f7ce780b186ad972fde36cc0a3f27f28b4c746a11b301d` |

The full list is in `/mnt/data/jihun/g1_bottle_handover_sim/models.sha256` (111 lines). Check it with
`cd /mnt/data/jihun/g1_bottle_handover_sim/models && sha256sum -c ../models.sha256`.

## Simulator Python

- Interpreter: `/home/jihun/work/GR00T-WholeBodyControl/.venv_sim/bin/python`, the one the original used.
  It is CPython 3.10.20.
- The DimOS venv cannot replace it: it has no unitree_sdk2py, and its mujoco is 3.10.0, not the original's 3.8.1.
- Packages:

  | Package | Version |
  |---|---|
  | mujoco | 3.8.1 |
  | numpy | 1.26.4 |
  | pyzmq | 27.1.0 |
  | cyclonedds | 0.10.2 |
  | unitree_sdk2py | 1.0.1 |
  | pyopengl | 3.1.10 |
  | scipy | 1.15.3 |
  | torch | 2.12.0 |
  | msgpack | 1.1.2 |

  The full `pip freeze` (217 lines) is `/mnt/data/jihun/g1_bottle_handover_sim/venv_sim-freeze.txt`, sha256
  `6bca98583e972c75933eeed2bd6125bc7a57129e0c9e24f29cef5d529a83f11c`.
- `gear_sonic` comes from `PYTHONPATH=/mnt/data/jihun/gr00t-e182107`, not from the venv's own install.
  - The original took it from the native worktree `g1-harness-native` (`e8f7fce`).
  - `git diff e8f7fce e182107` shows no change under `gear_sonic/data/robot_model`, `gear_sonic/utils/mujoco_sim`
    or `gear_sonic/scripts/run_sim_loop.py`.
- `PYTHONDONTWRITEBYTECODE=1`, `MUJOCO_GL=egl`, `CUDA_VISIBLE_DEVICES=--gpu`. As in the original,
  `__EGL_VENDOR_LIBRARY_DIRS` is unset and `/snap/` paths are dropped from `LD_LIBRARY_PATH`.
- External runtime, read in place (`ENPIRE_RUNTIME` in `loop_sim_worker.py`):
  `/home/jihun/work/.enpire-runtime/g1-bottle-sim-20261006/`

  | File | sha256 |
  |---|---|
  | `grounded_startup.py` | `4c8395d6e9c6a4a48155b3b1f2eecf0921dd3575fc4d8d37e7ff24c59c707634` |
  | `scene_fixture.py` | `f4034cf9a998abf86777f8a81248939a43c02726e37f9f72ef010f2b47552ba5` |

## DimOS side

- The worktree `.venv`: CPython 3.12.13, msgpack 1.1.2, pyzmq 27.1.0, requests 2.32.5.
- It runs `run_sim.py`, the oracle, the recorder, the module process and the console.

## Tools

- socat 1.7.4.1
- util-linux 2.37.2 (`unshare`, `nsenter`)
- iproute2 `ip`
- `nvidia-smi`

Nothing needs sudo.

## Copied files (VoLoAgent `d3abce5`, `docs/artifacts/...`)

| Here | Source | Changes |
|---|---|---|
| `loop_sim_worker.py` | `g1_handover_20261026_autonomous_loop_sim/` | `remove-case-N`; `physics.bin.gz`; imports from this folder; listed in its docstring |
| `scene_s10.py` | `g1_handover_20261026_autonomous_loop_sim/` | none |
| `oracle_vlm_server.py` | `g1_handover_20261026_autonomous_loop_sim/` | answers `bottle_on_robot_hand` (TAKEN_PROMPT): true for `in_hand` and `on_palm` |
| `d435i_head.json` | `g1_handover_20261026_autonomous_loop_sim/` | none: byte for byte, JSON has no comment line |
| `geometry.py` | `g1_handover_20261013_lift/` | none |
| `scene.py` | `g1_handover_20261012_acceptance/` | the hard-coded `NATIVE` path is the `--native` option (the `native` argument), and `__main__` was added |

The copied `.py` files have the DimOS license header, then `# Ported from VoLoAgent <path> at d3abce5 (Apache-2.0).`,
then `# ruff: noqa` and `# fmt: off`. Their code is unchanged except for the changes listed above. Ruff's lint and
format rules would rewrite the original style, so ruff skips these files. They run on Python 3.10, in the
simulator venv.
