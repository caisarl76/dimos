#!/usr/bin/env bash
# Attach a monitor or the agent to a running `run_two_host.sh <run-name> --agentic` simulator.
# Usage: monitor_two_host.sh <run-name> monitor <log path>
#        monitor_two_host.sh <run-name> agent
#        monitor_two_host.sh <run-name> agent-llm   (real model: OPENAI_API_KEY, OPENAI_BASE_URL set)
#        monitor_two_host.sh <run-name> ask "<text>"
# Joins the simulator's private user + network namespace with nsenter; the pid, netns and ports
# come from two-host-sim/<run-name>/manifest.json. No process-name search: the launcher's own
# command line contains the same text.
set -uo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../.." && pwd)
die() { echo "monitor_two_host: $*" >&2; exit 1; }
[ $# -ge 2 ] || die "usage: $0 <run-name> monitor <log path> | agent | agent-llm | ask \"<text>\""
run=$1 mode=$2 arg=${3:-}
manifest="$here/two-host-sim/$run/manifest.json"
[ -f "$manifest" ] || die "no manifest at $manifest"
read -r pid netns router mcp camera_router < <(python3 -c '
import json, sys
m = json.load(open(sys.argv[1]))
ports = m.get("ports", {})
# A --camera run: color_image is on the pc2 router, so the monitor also joins that one.
camera = "tcp/127.0.0.1:%s" % ports["router_pc2"] if m.get("camera") else ""
print(m.get("pid", ""), m.get("netns", ""), ports.get("router_peer", ""), m.get("mcp_url", ""), camera)
' "$manifest") || die "cannot read $manifest"
[ -n "$mcp" ] || die "manifest has no mcp_url: run $run was not started with --agentic"
[ -n "$pid" ] && [ -n "$router" ] && [ -n "$netns" ] || die "manifest lacks pid, netns or ports.router_peer"
[ -d "/proc/$pid" ] || die "simulator pid $pid is gone (run finished or stale manifest)"
[ "$(readlink "/proc/$pid/ns/net")" = "$netns" ] || die "pid $pid is not in the manifest netns (reused pid?)"
case $mode in
    monitor) [ -n "$arg" ] || die "monitor needs a log path" ;;
    ask) [ -n "$arg" ] || die "ask needs a message" ;;
    agent) ;;
    agent-llm) [ -n "${OPENAI_API_KEY:-}" ] && [ -n "${OPENAI_BASE_URL:-}" ] \
        || die "agent-llm needs OPENAI_API_KEY and OPENAI_BASE_URL in the environment" ;;
    *) die "mode must be monitor, agent, agent-llm or ask" ;;
esac
if [ "$mode" = agent-llm ]; then
    # The namespace has no route to the model, so the agent runs here, outside it, and
    # reaches the router and MCP server inside through Unix sockets (demo_netns_bridge.py).
    mcp_port=${mcp##*:}; mcp_port=${mcp_port%%/*}
    sock=$(mktemp -d /tmp/nsb.XXXX)  # short: Unix socket paths are limited to ~107 bytes
    trap 'kill $(jobs -p) 2>/dev/null; rm -rf "$sock"' EXIT
    deadline=$((SECONDS + 180)) bridges=""  # the same 3 minutes as the other modes
    alive() {  # stop with the reason: simulator gone, a bridge side gone, or out of time
        [ -d "/proc/$pid" ] || die "simulator pid $pid is gone"
        for b in $bridges; do
            kill -0 "$b" 2>/dev/null || die "netns bridge pid $b exited (see its error above)"
        done
        (( SECONDS < deadline )) || die "the selected simulator was not ready within 3 minutes"
    }
    bridge_up() { until [ -s "$1" ]; do alive; sleep 0.2; done; }  # its port line: all bound
    nsenter --target "$pid" --user --net --preserve-credentials "$root/.venv/bin/python" \
        "$here/demo_netns_bridge.py" inside "$sock" "$router" "$mcp_port" > "$sock/inside" &
    bridges=$!
    bridge_up "$sock/inside"
    # Free host ports, picked per run: a port that another run holds is never used.
    "$root/.venv/bin/python" "$here/demo_netns_bridge.py" outside "$sock" "$router" "$mcp_port" \
        > "$sock/outside" &
    bridges="$bridges $!"
    bridge_up "$sock/outside"
    read -r router_here mcp_here < "$sock/outside"
    mcp_here="http://127.0.0.1:$mcp_here/${mcp#*://*/}"
    # The manifest comes before the peer graph, and the harness starts MCP before the peer
    # router. Check the router inside the namespace: the host-side port is the bridge's own.
    until nsenter --target "$pid" --user --net --preserve-credentials \
            /bin/bash -c "exec 3<>/dev/tcp/127.0.0.1/$router" 2>/dev/null \
        && [ "$(curl -s -m 2 -o /dev/null -w '%{http_code}' "$mcp_here")" != 000 ]; do
        alive
        sleep 1
    done
    cd "$root"
    ZENOH_MODE=client ZENOH_CONNECT="tcp/127.0.0.1:$router_here" ZENOH_SCOUTING=false \
        ZENOH_MULTICAST=false AGENT__MCP_SERVER_URL="$mcp_here" PYTHONPATH="$root" \
        PYTHONDONTWRITEBYTECODE=1 .venv/bin/dimos run unitree-g1-sonic-navigation-agent \
        --agent.trace-dir "logs/llm-trace/h174-$run"
    exit $?
fi
# The simulator writes walk_agent-style native rows here (the native guard line).
NATIVE_LOG="$here/two-host-sim/$run/native-sampler.jsonl"
export MODE="$mode" ARG="$arg" ROOT="$root" ROUTER="$router" MCP="$mcp" SIM_PID="$pid" NATIVE_LOG
export CAMERA_ROUTER="$camera_router"
exec nsenter --target "$pid" --user --net --preserve-credentials /bin/bash -c '
    set -euo pipefail
    cd "$ROOT"
    # Same shared-memory limit as run_two_host.sh (16 MiB zenoh SHM pool per session).
    ulimit -l 1048576
    # The namespace has only lo, so multicast scouting is not relied on: every Zenoh session
    # here (agent, ask, the monitor agent bus) is a client of the sim peer router.
    export ZENOH_MODE=client ZENOH_CONNECT="tcp/127.0.0.1:$ROUTER" ZENOH_SCOUTING=false ZENOH_MULTICAST=false
    export PYTHONPATH="$ROOT" PYTHONDONTWRITEBYTECODE=1
    deadline=$((SECONDS + 180))
    until (exec 3<>"/dev/tcp/127.0.0.1/$ROUTER") 2>/dev/null; do
        if [[ ! -d /proc/$SIM_PID ]] || (( SECONDS >= deadline )); then
            echo "The selected simulator did not start its peer router." >&2
            exit 1
        fi
        sleep 1
    done
    case $MODE in
    monitor)
        exec .venv/bin/python -m dimos.robot.unitree.g1.agent_monitor --profile sonic \
            --router "tcp/127.0.0.1:$ROUTER" --mcp-url "$MCP" --native-log "$NATIVE_LOG" \
            --log "$ARG" ${CAMERA_ROUTER:+--camera-router "$CAMERA_ROUTER"} ;;
    ask)
        # Not `dimos agent-send`: that goes through the pc2 McpServer, which publishes on the
        # pc2 router. The agent listens on the peer router, so publish there directly.
        exec .venv/bin/python -c "
import sys, time
from dimos.core.transport_factory import make_transport
t = make_transport(\"/human_input\")
if hasattr(t, \"start\"):
    t.start()
time.sleep(1.0)
t.publish(sys.argv[1])
time.sleep(1.0)
" "$ARG" ;;
    agent)
        # Scripted model stub: the namespace has no route to a real model.
        stub_port=$(python3 -c "import socket; s = socket.socket(); s.bind((\"127.0.0.1\", 0)); print(s.getsockname()[1])")
        export OPENAI_BASE_URL="http://127.0.0.1:$stub_port/v1" OPENAI_API_KEY=stub AGENT__MCP_SERVER_URL="$MCP"
        .venv/bin/python "$ROOT/dimos/robot/unitree/g1/demo_slow_llm.py" --port "$stub_port" --tool navigation_status &
        stub=$!
        trap "kill $stub 2>/dev/null" EXIT
        .venv/bin/dimos run unitree-g1-sonic-navigation-agent ;;
    esac
'
