#!/usr/bin/env bash
# Provision the SONIC navigation package on pc2 (host-specific payload). Run from <task>/package after
# copying the assembled payload there. It writes only under the task directory and
# creates one new image. It starts no controller, container service, DDS writer or
# robot command, and installs nothing on the host.
set -euo pipefail

verify_root="${SONIC_NAV_VERIFY_ROOT:-/home/unitree/dimos-navigation-verify-20261009}"
task="${SONIC_NAV_TASK_ROOT:-$verify_root/sonic-navigation-20261013}"
package="$task/package"
original="${SONIC_NAV_ORIGINAL:-/home/unitree/GR00T-WholeBodyControl}"  # read-only; override is for the offline test
image="${SONIC_NAV_IMAGE_TAG:-dimos-g1-sonic-navigation:20261013}"
log="$task/provision"

cd "$package"
source ./host.env
BASE_IMAGE="${SONIC_NAV_BASE_TAG:-$BASE_IMAGE}"  # isolated installs build their own base tag
[[ " $(hostname -I) " == *" $PC2_HOST_IP "* ]] \
    || { echo "payload is for $PC2_HOST_IP, not this host ($(hostname -I))" >&2; exit 1; }
sha256sum --check --quiet manifest.sha256  # every payload file, from assemble.py
[[ -e "$task/native" || -e "$log" ]] && { echo "Task already provisioned: $task" >&2; exit 1; }
mkdir -p "$log"

snapshot() {  # $1: before|after. Fingerprints and shared controllers must not change.
    sha256sum --check --quiet "$verify_root/environment-before.sha256" > "$log/fingerprints-$1.log" 2>&1
    (cd "$original" && sha256sum --check --quiet "$package/native-baseline.sha256") > "$log/original-source-$1.log" 2>&1
    sha256sum --check --quiet "$package/shared-controllers.sha256" > "$log/shared-controllers-$1.log" 2>&1
    ps -eo pid,user,comm,args --sort=pid > "$log/processes-$1.txt"
}
if [[ ! -e "$verify_root/environment-before.sha256" ]]; then
    mkdir -p "$verify_root"
    # Write to a temporary file and rename only after a complete snapshot: an interrupted
    # first run must not leave a partial manifest that later checks would accept.
    python3 snapshot_environments.py > "$verify_root/environment-before.sha256.tmp"
    mv "$verify_root/environment-before.sha256.tmp" "$verify_root/environment-before.sha256"
fi
snapshot before

# Native: the ported source tree, built with pc2's own JetPack toolchain and SDK libraries.
mkdir "$task/native"
tar -xf native-source.tar -C "$task/native"
(cd "$task/native" && sha256sum --check --quiet "$package/native-source.sha256")
ln -s "$original/gear_sonic_deploy/thirdparty" "$task/native/gear_sonic_deploy/thirdparty"
source_dir="$task/native/gear_sonic_deploy"
cmake -S "$source_dir" -B "$task/native-build" -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_DEPLOY_TESTS=ON -DBUILD_EXAMPLES=OFF -DBUILD_SRCS=ON > "$log/native-configure.log" 2>&1
nice -n 19 cmake --build "$task/native-build" -j 2 > "$log/native-build.log" 2>&1
sdk_lib="$source_dir/thirdparty/unitree_sdk2/thirdparty/lib/aarch64"
native_env=(LD_LIBRARY_PATH="$sdk_lib:/usr/local/cuda/lib64:/usr/lib/aarch64-linux-gnu/nvidia:/opt/onnxruntime/lib"
    SONIC_PLANNER_LEASE_CASES="$package/sonic_planner_lease_cases.json")
(cd "$source_dir" && env "${native_env[@]}" ./target/release/run_tests \
    --gtest_output="json:$log/native-tests.json" > "$log/native-tests.log" 2>&1) || true
python3 - "$log/native-tests.json" <<'EOF'
import json, sys
report = json.load(open(sys.argv[1]))
failed = sorted(f"{s['name']}.{t['name']}" for s in report["testsuites"] for t in s["testsuite"] if t.get("failures"))
# The exact FK fixture is absent on every host; any other failure blocks the package.
assert failed == ["FK.TestFKAndGlobalVelocities"], failed
print(f"native tests: {report['tests'] - len(failed)}/{report['tests']} passed; only the FK fixture test fails")
EOF
sha256sum "$source_dir/target/release/g1_deploy_onnx_ref" | tee "$log/controller.sha256"

# Models and TensorRT caches: copied from pc2's own installation, never from another device.
while read -r digest relative; do
    install -D -m 0644 "$original/gear_sonic_deploy/$relative" "$source_dir/$relative"
done < models.sha256
(cd "$source_dir" && sha256sum --check --quiet "$package/models.sha256")

# Python graph image on the small base image (built here when missing); build-only host networking.
# The base carries the hash of the Dockerfile.base it was built from; a cached base must match.
base_label=sonic-navigation.dockerfile-base-sha256
base_sha=$(sha256sum Dockerfile.base | cut -d' ' -f1)
if ! docker image inspect "$BASE_IMAGE" > /dev/null 2>&1; then
    docker build --network host --label "$base_label=$base_sha" --tag "$BASE_IMAGE" \
        --file Dockerfile.base . > "$log/base-build.log" 2>&1
fi
[[ "$(docker image inspect --format "{{index .Config.Labels \"$base_label\"}}" "$BASE_IMAGE")" == "$base_sha" ]] \
    || { echo "$BASE_IMAGE was not built from this Dockerfile.base ($base_sha)" >&2; exit 1; }
docker image inspect --format '{{.Id}}' "$BASE_IMAGE" > "$log/base-image.id"
if docker image inspect "$image" > /dev/null 2>&1; then
    echo "Refusing to replace existing image: $image" >&2; exit 1
fi
docker build --network host --build-arg "BASE_IMAGE=$BASE_IMAGE" --tag "$image" \
    --file Dockerfile . > "$log/image-build.log" 2>&1
docker run --rm --network none --cpus 2 --memory 4g --user 1000:1000 --cap-drop ALL \
    --security-opt no-new-privileges "$image" > "$log/smoke.json"
docker image inspect "$image" > "$log/image-inspect.json"

snapshot after
diff -u "$log/processes-before.txt" "$log/processes-after.txt" > "$log/processes.diff" || true
echo "Provisioned $task: fingerprints, original source and shared controllers unchanged."
echo "No controller, graph container or robot command was started."
