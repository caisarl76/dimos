# S0 evidence: fork main 3832d343fe + upstream 2e3d6a9508

## Local suites

| Check | Baseline (87f33d2e35 = fork main code + docs) | Merge (53e68ac978) |
|---|---|---|
| Fast suite | 27 failed, 8 errors, 11367 passed | 27 failed, 8 errors, 11406 passed |
| Failing ids | `baseline-failed.txt` (35) | `merge-failed.txt` (35), identical set |
| G1 suite (`dimos/robot/unitree/g1`) | — | 1269 passed, 4 skipped, exit 0 |

Removed on 2026-12-12: `baseline-junit.xml`, `baseline-pytest.log`, `merge-junit.xml` and
`merge-pytest.log`. pytest printed an API key from the workstation environment into them. The
failing ids stay in `baseline-failed.txt` and `merge-failed.txt`.

The merge adds 0 new failures. The 35 failures on both sides fall in three groups:

- LFS-backed tests: "Failed to pull LFS file" (the worktree has no LFS objects). Environment.
- Four `experimental/gateway/tests/test_watchers.py` tests time out because the workstation user is
  at the inotify instance limit (`fs.inotify.max_user_instances` = 128; `watchfiles.RustNotify`
  raises "OS file watch limit reached"). Environment.
- `test_docs_use_current_branding`: NOT environment. Our own design and plan docs (already in
  87f33d2e35) wrote "DimOS" in four places; the expected form is "dimOS". Fixed in 1fbee93f5b;
  rerun of that test alone: 1 passed (`branding-rerun.txt`, `branding-junit.xml`).

## h100 two-host sim, 101 cases

| Run | Code | Image (digest) | Result | memlock |
|---|---|---|---|---|
| `h100-s0-base-01` | 87f33d2e35 | `jihun/dimos-a2-sim:20261208` (`sha256:3c01437e73a4…`) | 101/101, exit 0 | 512 MiB |
| `h100-s0-base-02` | 87f33d2e35 | `jihun/dimos-a2-sim:20261210b` (`sha256:e39d0d7e3ffc…`) | 101/101, exit 0 | 512 MiB |
| `h100-s0-merge2-01` | 53e68ac978 | `jihun/dimos-a2-sim:20261210b` (`sha256:e39d0d7e3ffc…`) | 101/101, exit 0 | 512 MiB |

- `s0-base-02` vs `s0-merge2-01` is the same-image comparison: same digest, code is the only change.
- Full digests: 20261208 = `sha256:3c01437e73a4b38d97c7986e0cc389f2f77af32e666b1690516707ebe6d9dcbc`,
  20261210b = `sha256:e39d0d7e3ffcde8540871a877d44b8f7563cf7d7b3dc8b43bd80c89e12eec47f`
  (recipe `h100-image-20261210b.Dockerfile`: 20261208 + 5 packages the merge changed + libusb-1.0-0).
- `production_source_sha256` in `manifest.json` is identical for base-01 and base-02. Merge differs
  only in `sonic_navigation_sensor_module.py` (dimos_lcm -> dimos.msgs.raw import).
- `s0-base-02` ran from a second worktree (`dimos-g1-multi-merge` checked out at 87f33d2e35, natives
  rebuilt there), so its `peer_native_sha256` differs from base-01; the native source is the same.
- memlock: in all three runs, started with 512 MiB memlock, the A* motion stage passed and no zenoh
  ShmProvider errors were observed in `peer.log`. This shows 512 MiB was sufficient here; it does
  not prove a lower limit fails on this base.
- h100: GPU 4, cpuset 88-95,184-191, `run.sh` with `M=<worktree>`.

The first S0 attempt on fork main 53f9d6d53e is kept on `jihun/chore/g1-multi-upstream-s0-stale`.
