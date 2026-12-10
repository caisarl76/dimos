# S0 evidence: fork main 3832d343fe + upstream 2e3d6a9508

| Check | Baseline (87f33d2e35 = fork main code) | Merge (53e68ac978) |
|---|---|---|
| Fast suite | 27 failed, 8 errors, 11367 passed | 27 failed, 8 errors, 11406 passed |
| Failing ids | `baseline-failed.txt` (35) | `merge-failed.txt` (35), identical set |
| G1 suite (`dimos/robot/unitree/g1`) | — | 1269 passed, exit 0 |
| h100 two-host sim, 101 cases | 101/101, exit 0 (image 20261208) | 101/101, exit 0 (image 20261210b) |
| Sim process memlock | 512 MiB | 512 MiB |
| zenoh ShmProvider errors in peer.log | 0 | 0 |

Known failures (both sides): LFS-backed tests ("Failed to pull LFS file": the worktree has no LFS
objects), `test_docs_use_current_branding`, and four `experimental/gateway/tests/test_watchers.py`
tests that time out because the workstation user is at the inotify instance limit
(`fs.inotify.max_user_instances` = 128; `watchfiles.RustNotify` raises "OS file watch limit reached").

h100: GPU 4, cpuset 88-95,184-191, `run.sh` with `M=<worktree>`; image 20261210b recipe in
`h100-image-20261210b.Dockerfile` (20261208 + 5 packages the merge changed + libusb-1.0-0).
The first S0 attempt on fork main 53f9d6d53e is kept on `jihun/chore/g1-multi-upstream-s0-stale`.
