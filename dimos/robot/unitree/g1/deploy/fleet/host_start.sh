#!/usr/bin/env bash
# pc2: start this robot's dimos Host in a container (operator script; the user runs it).
#   host_start.sh --robot <id> --lan-iface <name> --workstation <ip>:<port>
# Runs the same refusals launch.sh runs before `graph`: package hashes, accepted mount, no
# SONIC controller this task does not own, no existing graph or Host container. Like `graph`
# it runs no readiness probe (SONIC is already running then).
# The Host listens on loopback and the LAN interface only, never 0.0.0.0.
# Environment:
#   FLEET_HOST_IMAGE   Host image (built from Dockerfile.host). Required.
#   FLEET_HOST_ROOT    folder for the Host's XDG state/runtime dirs (default: this script's folder)
#   SONIC_NAV_TASK_ROOT, SONIC_NAV_VERIFY_ROOT   as launch.sh (default: the shared 222/223 install)
#   SONIC_PROC_ROOT, SONIC_SYSFS_ROOT   overrides exist only for the offline test
set -euo pipefail

usage() { echo 'Usage: host_start.sh --robot <id> --lan-iface <name> --workstation <ip>:<port>' >&2; exit 2; }
iface_ok() { local LC_ALL=C; [[ "$1" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]]; }  # one plain name, ASCII only
robot="" iface="" workstation=""
while (($#)); do
    case "$1" in
        --robot) (($# >= 2)) || usage; robot=$2; shift 2 ;;
        --lan-iface) (($# >= 2)) || usage; iface=$2; shift 2 ;;
        --workstation) (($# >= 2)) || usage; workstation=$2; shift 2 ;;
        *) usage ;;
    esac
done
[[ "$robot" =~ ^[0-9]+$ ]] || usage
iface_ok "$iface" || usage  # no commas, no endpoints
[[ "$workstation" =~ ^[0-9]{1,3}(\.[0-9]{1,3}){3}:[0-9]+$ && "${workstation%:*}" != 0.0.0.0 ]] || usage
: "${FLEET_HOST_IMAGE:?FLEET_HOST_IMAGE is required}"

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="${FLEET_HOST_ROOT:-$here}"
verify_root="${SONIC_NAV_VERIFY_ROOT:-/home/unitree/dimos-navigation-verify-20261009}"
task="${SONIC_NAV_TASK_ROOT:-$verify_root/sonic-navigation-20261013}"
proc_root="${SONIC_PROC_ROOT:-/proc}"
sysfs_root="${SONIC_SYSFS_ROOT:-/sys}"
package="$task/package"
source_dir="$task/native/gear_sonic_deploy"
graph_container=dimos-g1-sonic-navigation-graph-20261013
host_container="dimos-g1-fleet-host-$robot"
source "$package/checks.sh"
source "$package/host.env"
[[ " $(hostname -I) " == *" $PC2_HOST_IP "* ]] \
    || { echo "payload is for $PC2_HOST_IP, not this host ($(hostname -I))" >&2; exit 1; }
[[ "$robot" == "$PC2_HOST_ID" ]] \
    || { echo "Host for robot $robot, but this install and host are robot $PC2_HOST_ID ($PC2_HOST_IP)" >&2; exit 1; }
[[ -e "$sysfs_root/class/net/$iface" ]] || { echo "No network interface $iface on this host" >&2; exit 1; }
# The payload's IP must be an IPv4 address of this LAN interface (whole address, not a prefix).
iface_addrs=$(ip -4 -o addr show dev "$iface" 2> /dev/null | awk '{split($4, a, "/"); print a[1]}' || true)
[[ " $(echo $iface_addrs) " == *" $PC2_HOST_IP "* ]] \
    || { echo "$PC2_HOST_IP is not an address of interface $iface (has: $(echo $iface_addrs))" >&2; exit 1; }

verify_package
refuse_unaccepted_mount
refuse_foreign_controllers
refuse_existing_container "$graph_container"
refuse_existing_container "$host_container" Host

mkdir -p "$root/xdg/state" "$root/xdg/run"
echo "Starting the Host g1-$robot (LAN iface $iface, workstation $workstation); state: $root/xdg"
exec docker run --rm --init --name "$host_container" --network host --user 1000:1000 \
    --cpus 2 --memory 4g --cap-drop ALL --security-opt no-new-privileges \
    --mount "type=bind,source=$root/xdg,target=/xdg" \
    --env XDG_STATE_HOME=/xdg/state --env XDG_RUNTIME_DIR=/xdg/run \
    --env XDG_CACHE_HOME=/tmp/cache --env XDG_CONFIG_HOME=/tmp/config --env HOME=/tmp \
    --env "HOST__NAME=g1-$robot" --env "HOST__TAGS=g1,robot=$robot" \
    --env "HOST__LISTEN=tcp/127.0.0.1:7447,iface/$iface" \
    --env "HOST__CONNECT=tcp/$workstation" --env HOST__SINGLE_RUN=true \
    "$FLEET_HOST_IMAGE"
