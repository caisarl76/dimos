# h100 two-host sim at the baseline (fork main 3832d343fe + docs)

- Worktree HEAD synced: 87f33d2e35 (code = fork main 3832d343fe; later docs-only commit 35d5d206b3).
- Run: s0-base-01, image jihun/dimos-a2-sim:20261208, run.sh (GPU 4, cpuset 88-95,184-191).
- Result: 101 cases, 0 failed, run_two_host exit 0. No zenoh ShmProvider errors in peer.log.
- memlock of the sim processes: 512 MiB (h100-memlock-s0-base-01.txt).
- Results dir on h100: /mnt/data01/jhkim/dimos_a2/fs/home/jihun/work/dimos-g1-multi-upstream/docs/artifacts/g1_navigation_sonic_20261013/two-host-sim/s0-base-01/
