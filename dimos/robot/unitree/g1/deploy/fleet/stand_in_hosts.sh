#!/usr/bin/env bash
# Stand-in Hosts as processes (no containers, no robots), for tests and rehearsals.
#   stand_in_hosts.sh --robots 222,224 [--base-port 7450]
#       One workstation Host plus one stand-in Host per robot, all on loopback. Each Host
#       has its own XDG_STATE_HOME/XDG_RUNTIME_DIR under $STAND_IN_ROOT (default: a new
#       temp dir). Prints the env for the root (the workstation Host's), then runs until
#       Ctrl-C or SIGTERM, when it stops every Host it started.
#   stand_in_hosts.sh --workstation-only --lan-iface <name> [--base-port 7450]
#       Only the workstation Host, listening on loopback and that LAN interface (never 0.0.0.0).
set -euo pipefail

iface_ok() { local LC_ALL=C; [[ "$1" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]]; }  # one plain name, ASCII only
usage() { echo 'Usage: stand_in_hosts.sh --robots <id,id,...> | --workstation-only --lan-iface <name> [--base-port N]' >&2; exit 2; }
robots="" iface="" only=false port=7450
while (($#)); do
    case "$1" in
        --robots) (($# >= 2)) || usage; robots=$2; shift 2 ;;
        --lan-iface) (($# >= 2)) || usage; iface=$2; shift 2 ;;
        --base-port) (($# >= 2)) || usage; port=$2; shift 2 ;;
        --workstation-only) only=true; shift ;;
        *) usage ;;
    esac
done
[[ "$port" =~ ^[0-9]+$ ]] || usage
if [[ $only == true ]]; then iface_ok "$iface" && [[ -z "$robots" ]] || usage; else [[ "$robots" =~ ^[0-9]+(,[0-9]+)*$ ]] || usage; fi

run_root="${STAND_IN_ROOT:-$(mktemp -d)}"
pids=()
stop_hosts() {  # TERM, give the Hosts 5 s to stop, then KILL
    local pid i alive
    for pid in "${pids[@]}"; do kill "$pid" 2> /dev/null || true; done
    for i in {1..50}; do
        alive=false
        for pid in "${pids[@]}"; do ! kill -0 "$pid" 2> /dev/null || alive=true; done
        [[ $alive == true ]] || return 0
        sleep 0.1
    done
    for pid in "${pids[@]}"; do kill -9 "$pid" 2> /dev/null || true; done
}
trap stop_hosts EXIT
trap 'exit 130' INT TERM

start_host() {  # $1 name, $2 listen, $3 connect ("" for the workstation), $4 single-run, $5 root dir
    mkdir -p "$5/state" "$5/run"
    chmod 700 "$5/run"
    env XDG_STATE_HOME="$5/state" XDG_RUNTIME_DIR="$5/run" HOST__NAME="$1" HOST__LISTEN="$2" \
        HOST__CONNECT="$3" HOST__SINGLE_RUN="$4" HOST__AUTODISCOVERY=false \
        dimos host start -f > "$5/host.log" 2>&1 &
    pids+=($!)
}

ws_listen="tcp/127.0.0.1:$port"
[[ $only == true ]] && ws_listen="$ws_listen,iface/$iface"
start_host workstation "$ws_listen" "" false "$run_root/workstation"
if [[ $only == false ]]; then
    n=1
    for id in ${robots//,/ }; do
        start_host "g1-$id" "tcp/127.0.0.1:$((port + n))" "tcp/127.0.0.1:$port" true "$run_root/g1-$id"
        n=$((n + 1))
    done
fi

# Startup check: every Host must stay up for 2 s before we report ready.
for _ in {1..20}; do
    for pid in "${pids[@]}"; do
        if ! kill -0 "$pid" 2> /dev/null; then
            code=0
            wait "$pid" || code=$?
            echo "A Host failed to start (exit $code); see $run_root/*/host.log" >&2
            exit $((code == 0 ? 1 : code))
        fi
    done
    sleep 0.1
done

echo "Hosts running; logs and state under $run_root"
echo "Env for the root (workstation Host):"
printf 'export XDG_STATE_HOME=%q XDG_RUNTIME_DIR=%q\n' "$run_root/workstation/state" "$run_root/workstation/run"
printf 'export HOST__NAME=workstation HOST__LISTEN=%q HOST__AUTODISCOVERY=false\n' "$ws_listen"
code=0
wait -n || code=$?  # returns when the first Host exits; Ctrl-C/TERM run the trap instead
echo "A Host exited (exit $code); stopping the rest" >&2
exit $((code == 0 ? 1 : code))
