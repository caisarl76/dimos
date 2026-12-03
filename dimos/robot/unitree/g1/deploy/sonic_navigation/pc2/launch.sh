#!/usr/bin/env bash
# pc2 SONIC navigation launcher.
#   launch.sh --check-only
#       Passive: hashes, fingerprints, clocks and the DDS-reader readiness probe.
#       Starts no controller and sends no command.
#   launch.sh --commission operator-ready-YYYYMMDD native|start|graph|graph-agentic
#       Operator-only, today's date, after fresh standing/clear-area/stop readiness,
#       in this order:
#       native  - starts real SONIC motor control in this terminal (same command as the
#                 pc2-proven guarded launcher, plus --guarded-planner).
#       start   - sends the one operator start to that controller and waits for planner
#                 IDLE (as the pc2-proven start-idle-planner helper); graph must be down.
#       graph   - starts the pc2 navigation graph (sensor sender, relay, execution owner).
#       graph-agentic-camera - graph-agentic plus the head camera and the agent's observe
#                 tool. Start g1_head_camera_server.py (127.0.0.1:5555) first.
#       graph-agentic - the same graph plus the agent navigation skills, served by an MCP
#                 server on pc2's LAN address (config/pc2-graph-agentic.json) for a
#                 workstation agent. The skills act only inside a request begun here.
#       graph and graph-agentic refuse an install whose mount is not accepted
#       (torso_to_sensor null in package/config/probe.json).
#   launch.sh --mount-check <robot id> <N>
#       Passive mount capture N for the named robot (222 or 223), usually with SONIC
#       standing in planner IDLE. Refuses when the install or this host is another robot.
set -euo pipefail

verify_root=/home/unitree/dimos-navigation-verify-20261009
task="${SONIC_NAV_TASK_ROOT:-$verify_root/sonic-navigation-20261013}"
sysfs_root="${SONIC_SYSFS_ROOT:-/sys}"  # overrides exist only for the offline launcher test
proc_root="${SONIC_PROC_ROOT:-/proc}"
package="$task/package"
source_dir="$task/native/gear_sonic_deploy"
container=dimos-g1-sonic-navigation-graph-20261013
source "$package/host.env"
[[ " $(hostname -I) " == *" $PC2_HOST_IP "* ]] \
    || { echo "payload is for $PC2_HOST_IP, not this host ($(hostname -I))" >&2; exit 1; }
[[ "$DEX3_HANDS" == enabled || "$DEX3_HANDS" == disabled ]] \
    || { echo "host.env: DEX3_HANDS must be enabled or disabled, not '$DEX3_HANDS'" >&2; exit 1; }
# Run only the image this task provisioned, by ID. The tag dimos-g1-sonic-navigation:20261013
# is shared by both hosts and every attempt, so it can point at another payload's image.
image_record="$task/provision/image-inspect.json"
image=$(python3 -c 'import json, sys; print(json.load(open(sys.argv[1]))[0]["Id"])' "$image_record" 2> /dev/null) \
    || { echo "No provisioned image record: $image_record" >&2; exit 1; }
[[ "$image" =~ ^sha256:[0-9a-f]{64}$ ]] || { echo "Bad image ID in $image_record: $image" >&2; exit 1; }

foreign_controllers() {  # SONIC controllers on this host that are not this task's binary
    local pid ours
    ours=$(readlink -f "$source_dir/target/release/g1_deploy_onnx_ref")
    for pid in $(pgrep -f '(^|/)g1_deploy_onnx_ref([[:space:]]|$)' || true); do
        [[ "$(readlink -f "$proc_root/$pid/exe" 2>/dev/null)" == "$ours" ]] || echo "$pid"
    done
}

clocks_pinned() {  # unchanged rule from the pc2-proven launcher: the `sudo jetson_clocks` state
    local ok=true cpus=0 dir min max gpu="$sysfs_root/class/devfreq/17000000.gpu"
    for dir in "$sysfs_root"/devices/system/cpu/cpu[0-9]*/cpufreq; do
        [[ -r $dir/scaling_min_freq ]] || continue
        cpus=$((cpus + 1))
        min=$(<"$dir/scaling_min_freq"); max=$(<"$dir/cpuinfo_max_freq")
        [[ $min == "$max" ]] || { echo "CPU clock not pinned: ${dir%/cpufreq} min=$min hw_max=$max" >&2; ok=false; }
    done
    ((cpus > 0)) || { echo 'No CPU frequency controls found' >&2; ok=false; }
    if [[ -r $gpu/min_freq && -r $gpu/max_freq ]]; then
        min=$(<"$gpu/min_freq"); max=$(<"$gpu/max_freq")
        [[ $min == "$max" ]] || { echo "GPU clock not pinned: min=$min max=$max" >&2; ok=false; }
    else
        echo "GPU frequency controls not found: $gpu" >&2; ok=false
    fi
    [[ $ok == true ]]
}

verify_package() {
    (cd "$package" && sha256sum --check --quiet manifest.sha256)
    sha256sum --check --quiet "$verify_root/environment-before.sha256"
    sha256sum --check --quiet "$package/shared-controllers.sha256"
    sha256sum --check --quiet "$task/provision/controller.sha256"
    (cd "$source_dir" && sha256sum --check --quiet "$package/models.sha256")
}

check_only() {  # $1: blocking issues tolerated (space separated)
    verify_package
    local out="$task/checks/$(date +%Y%m%d-%H%M%S)"
    mkdir -p "$out"
    # Readers only. Host PID/network namespaces let it see existing controllers and ports.
    docker run --rm --init --network host --pid host --user 1000:1000 --cap-drop ALL \
        --security-opt no-new-privileges --cpus 2 --memory 2g \
        --mount "type=bind,source=$out,target=/verification" \
        --env XDG_STATE_HOME=/verification/state --env XDG_CACHE_HOME=/tmp/cache \
        "$image" python /opt/sonic-navigation/package/readiness_probe.py \
        --config /opt/sonic-navigation/package/config/probe.json \
        --output /verification/readiness.json || true
    if clocks_pinned; then echo 'Clocks pinned.'; fi
    python3 - "$out/readiness.json" "$1" <<'EOF'
import json, sys
report = json.load(open(sys.argv[1]))
blocking = [b for b in report["blocking"] if b not in sys.argv[2].split()]
print(json.dumps({"report": sys.argv[1], "blocking": report["blocking"], "tolerated": sys.argv[2].split()}))
sys.exit(1 if blocking else 0)
EOF
}

case "${1:-}" in
    --check-only)
        (($# == 1)) || { echo 'Usage: launch.sh --check-only' >&2; exit 2; }
        check_only ""
        echo 'Passive check complete; nothing was started.'
        ;;
    --mount-check)
        (($# == 3)) && [[ "$3" =~ ^[1-9][0-9]*$ ]] \
            || { echo 'Usage: launch.sh --mount-check <robot id> <N>' >&2; exit 2; }
        [[ "$2" == "$PC2_HOST_ID" ]] \
            || { echo "Mount check for robot $2, but this install and host are robot $PC2_HOST_ID ($PC2_HOST_IP)" >&2; exit 1; }
        verify_package
        out="$task/checks/extrinsic"
        [[ ! -e "$out/extrinsic-$3.json" ]] || { echo "Capture $3 exists: $out/extrinsic-$3.json" >&2; exit 1; }
        mkdir -p "$out"
        exec docker run --rm --init --network host --user 1000:1000 --cap-drop ALL \
            --security-opt no-new-privileges --cpus 2 --memory 2g \
            --mount "type=bind,source=$out,target=/verification" \
            --env XDG_STATE_HOME=/verification/state --env XDG_CACHE_HOME=/tmp/cache \
            "$image" python /opt/sonic-navigation/package/extrinsic_check.py \
            --output "/verification/extrinsic-$3.json" --robot "$PC2_HOST_ID" --image-id "$image"
        ;;
    --commission)
        (($# == 3)) || { echo 'Usage: launch.sh --commission operator-ready-YYYYMMDD native|start|graph|graph-agentic' >&2; exit 2; }
        [[ "$2" == "operator-ready-$(date +%Y%m%d)" ]] \
            || { echo "Commissioning needs today's token: operator-ready-$(date +%Y%m%d)" >&2; exit 2; }
        ;;
    *) echo 'Usage: launch.sh --check-only | --mount-check <robot id> <N> | --commission operator-ready-YYYYMMDD native|start|graph|graph-agentic' >&2; exit 2 ;;
esac
[[ "$1" == --commission ]] || exit 0

case "$3" in
    native)
        # The probe must find no SONIC process and free task ports; the navigation peer
        # enforces the extrinsic before any goal, so only that issue is tolerated here.
        check_only "extrinsic_uncommissioned"
        clocks_pinned || { echo 'Refusing to start: run `sudo jetson_clocks` first.' >&2; exit 1; }
        if pgrep -f '(^|/)g1_deploy_onnx_ref([[:space:]]|$)' > /dev/null; then
            echo 'Another SONIC controller is running; use the operator shutdown first.' >&2; exit 1
        fi
        logs_dir="$task/logs/native-$(date +%Y%m%d-%H%M%S)"
        sdk_lib="$source_dir/thirdparty/unitree_sdk2/thirdparty/lib/aarch64"
        export LD_LIBRARY_PATH="$sdk_lib:/usr/local/cuda/lib64:/usr/lib/aarch64-linux-gnu/nvidia:/opt/onnxruntime/lib"
        export LD_PRELOAD="$sdk_lib/libddsc.so:$sdk_lib/libddscxx.so"
        command=(
            "$source_dir/target/release/g1_deploy_onnx_ref" enP8p1s0
            "$source_dir/policy/sonic_v1_1/model_decoder.onnx" "$source_dir/reference/example/"
            --obs-config "$source_dir/policy/sonic_v1_1/observation_config.yaml"
            --encoder-file "$source_dir/policy/sonic_v1_1/model_encoder.onnx"
            --planner-file "$source_dir/planner/target_vel/V2/planner_sonic.onnx"
            --input-type zmq_manager --output-type all
            --zmq-host 127.0.0.1 --zmq-port 5556
            --reference-timeout-ms 200 --guarded-planner
        )
        [[ "$DEX3_HANDS" == disabled ]] && command+=(--disable-dex3-hands)
        command+=(--enable-csv-logs --logs-dir "$logs_dir")
        mkdir -p "$logs_dir"
        printf '%q ' "${command[@]}" > "$logs_dir/command.txt"
        echo "Starting real SONIC motor control. Native logs: $logs_dir"
        cd "$source_dir"
        exec "${command[@]}"
        ;;
    start)
        verify_package
        foreign=$(foreign_controllers)
        [[ -z "$foreign" ]] || { echo "Refusing: SONIC controller(s) not owned by this task: $foreign" >&2; exit 1; }
        pid=$(pgrep -f '(^|/)g1_deploy_onnx_ref([[:space:]]|$)' || true)
        [[ -n "$pid" ]] || { echo 'Refusing: start the native component first.' >&2; exit 1; }
        expected=$(cut -d' ' -f1 "$task/provision/controller.sha256")
        actual=$(sha256sum "$proc_root/$pid/exe" | cut -d' ' -f1)
        [[ "$actual" == "$expected" ]] || { echo "Refusing: running controller is not the provisioned binary" >&2; exit 1; }
        if docker container inspect "$container" > /dev/null 2>&1; then
            echo 'Refusing: the graph owns the reference endpoint; stop it (stop.sh) before start.' >&2; exit 1
        fi
        echo "Sending the operator start to controller PID $pid; the robot can move."
        exec docker run --rm --init --network host --user 1000:1000 --cap-drop ALL \
            --security-opt no-new-privileges --cpus 1 --memory 1g "$image" \
            python /opt/sonic-navigation/package/operator_start.py --start-idle-planner
        ;;
    graph | graph-agentic | graph-agentic-camera)
        verify_package
        # Navigation commands go through this graph: never from an install whose mount the
        # operator has not accepted. Only the installed mount; no full readiness probe here,
        # since the running SONIC controller would block it.
        # The manifest-checked file is package/config/probe.json inside the payload.
        python3 -c 'import json, sys; sys.exit(json.load(open(sys.argv[1])).get("torso_to_sensor") is None)' \
            "$package/package/config/probe.json" 2> /dev/null \
            || { echo 'Refusing: this install has no accepted mount (package/config/probe.json torso_to_sensor). Install the payload assembled after mount acceptance.' >&2; exit 1; }
        # Other controllers subscribe to 127.0.0.1:5556 by default, which the execution
        # owner binds: never start the graph beside a controller this task does not own.
        foreign=$(foreign_controllers)
        if [[ -n "$foreign" ]]; then
            echo "Refusing to start: SONIC controller(s) not owned by this task: $foreign" >&2; exit 1
        fi
        if docker container inspect "$container" > /dev/null 2>&1; then
            echo "Graph container already exists: $container" >&2; exit 1
        fi
        out="$task/runs/graph-$(date +%Y%m%d-%H%M%S)"
        mkdir -p "$out/journal"
        agentic="${3#graph}"
        agentic="${agentic#-}"  # "", agentic or agentic-camera
        echo "Starting the pc2 navigation graph${agentic:+ with agent skills}; journal and logs: $out"
        exec docker run --rm --init --name "$container" --network host --user 1000:1000 \
            --cap-drop ALL --security-opt no-new-privileges --cpus 2 --memory 4g \
            --ulimit memlock=67108864:67108864 \
            --mount "type=bind,source=$out,target=/verification" \
            --env XDG_STATE_HOME=/verification/state --env XDG_CACHE_HOME=/tmp/cache \
            --env XDG_CONFIG_HOME=/tmp/config --env HOME=/tmp \
            "$image" /opt/sonic-navigation/package/run-pc2-graph.sh ${agentic:+"$agentic"}
        ;;
    *) echo 'Component must be native, start, graph, graph-agentic or graph-agentic-camera' >&2; exit 2 ;;
esac
