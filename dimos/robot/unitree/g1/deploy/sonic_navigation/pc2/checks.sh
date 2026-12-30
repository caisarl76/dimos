#!/usr/bin/env bash
# Shared pc2 refusals, sourced by launch.sh and fleet/host_start.sh. The caller sets package,
# task, verify_root, source_dir and proc_root before calling any function.
foreign_controllers() {  # SONIC controllers on this host that are not this task's binary
    local pid ours
    ours=$(readlink -f "$source_dir/target/release/g1_deploy_onnx_ref")
    for pid in $(pgrep -f '(^|/)g1_deploy_onnx_ref([[:space:]]|$)' || true); do
        [[ "$(readlink -f "$proc_root/$pid/exe" 2>/dev/null)" == "$ours" ]] || echo "$pid"
    done
}

verify_package() {
    (cd "$package" && sha256sum --check --quiet manifest.sha256)
    sha256sum --check --quiet "$verify_root/environment-before.sha256"
    sha256sum --check --quiet "$package/shared-controllers.sha256"
    sha256sum --check --quiet "$task/provision/controller.sha256"
    (cd "$source_dir" && sha256sum --check --quiet "$package/models.sha256")
}

refuse_unaccepted_mount() {  # graph-like starts: never from an install whose mount is not accepted
    # The manifest-checked file is package/config/probe.json inside the payload.
    python3 -c 'import json, sys; sys.exit(json.load(open(sys.argv[1])).get("torso_to_sensor") is None)' \
        "$package/package/config/probe.json" 2> /dev/null \
        || { echo 'Refusing: this install has no accepted mount (package/config/probe.json torso_to_sensor). Install the payload assembled after mount acceptance.' >&2; exit 1; }
}

refuse_foreign_controllers() {
    local foreign
    foreign=$(foreign_controllers)
    if [[ -n "$foreign" ]]; then
        echo "Refusing to start: SONIC controller(s) not owned by this task: $foreign" >&2; exit 1
    fi
}

refuse_existing_container() {  # $1: container name, $2: what it is (default Graph)
    if docker container inspect "$1" > /dev/null 2>&1; then
        echo "${2:-Graph} container already exists: $1" >&2; exit 1
    fi
}
