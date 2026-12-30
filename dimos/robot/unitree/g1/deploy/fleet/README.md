# G1 fleet Host runtime

- `host_start.sh` (pc2): runs the same refusals as `launch.sh graph` (`pc2/checks.sh`), then starts this robot's
  Host in a container: `host_start.sh --robot <id> --lan-iface <name> --workstation <ip>:<port>`.
- `Dockerfile.host`: the Host image, built on the image from `pc2/Dockerfile.base`, with the `unitree-dds` and `sonic-feedback` extras; `CMD dimos host start -f`. The build needs `--build-arg DIMOS_REVISION=<the workstation checkout's code_revision()>` (the image has no `.git`; the root refuses a Host whose revision differs). The build command is in the file's header.
- `stand_in_hosts.sh`: one workstation Host plus stand-in Hosts as processes on loopback (tests, rehearsals).

Environment: `FLEET_HOST_IMAGE` (required, Host image), `FLEET_HOST_ROOT` (XDG dirs; default: the script's
folder), `SONIC_NAV_TASK_ROOT` / `SONIC_NAV_VERIFY_ROOT` as for `launch.sh`.

LAN-only rule: a Host listens on `127.0.0.1` and, on pc2, on one named LAN interface (`iface/<name>`). Never `0.0.0.0`.

The hardware session procedure is added in a later task.
