# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Offline host_start.sh gating and the isolated-install overrides (fake docker, proc, sysfs)."""

import json
import os
from pathlib import Path
import shutil
import subprocess
import tarfile
import time

import pytest

from dimos.robot.unitree.g1.deploy.sonic_navigation.pc2.assemble import (
    HERE,
    PACKAGE_FILES,
    load_hosts,
    render_host,
)
from dimos.robot.unitree.g1.deploy.sonic_navigation.pc2.test_sonic_navigation_pc2_launch import (  # noqa: F401
    fake_process,
    host,
)

HOST_START = Path(__file__).with_name("host_start.sh")
STAND_IN = Path(__file__).with_name("stand_in_hosts.sh")
ARGS = ("--robot", "223", "--lan-iface", "wlan0", "--workstation", "192.168.0.62:7447")
OTHER = "/home/unitree/GR00T-WholeBodyControl/gear_sonic_deploy/target/release/g1_deploy_onnx_ref"


class FakePc2:
    def __init__(self, root: Path, env: dict[str, str]) -> None:
        self.root, self.env = root, env
        task = Path(env["SONIC_NAV_TASK_ROOT"])
        shutil.copy2(HERE / "checks.sh", task / "package/checks.sh")
        self.task_binary = task / "native/gear_sonic_deploy/target/release/g1_deploy_onnx_ref"
        self.pids = ""
        ip = (
            Path(env["PATH"].split(":")[0]) / "ip"
        )  # `ip -4 -o addr show dev X`, from STUB_IP_ADDRS="if=addr ..."
        ip.write_text(
            "#!/usr/bin/env bash\ndev=${@: -1}\nfor e in $STUB_IP_ADDRS; do\n"
            '[[ "${e%%=*}" == "$dev" ]] && echo "2: $dev    inet ${e#*=}/24 brd 192.168.0.255 scope global $dev"\n'
            "done\nexit 0\n"
        )
        ip.chmod(0o755)
        (Path(env["SONIC_SYSFS_ROOT"]) / "class/net/wlan0").mkdir(parents=True)

    def controller(self, exe: str | Path) -> None:
        exe = Path(exe)
        pid = 4000 + len(self.pids.split())
        if not exe.is_absolute() or not exe.exists():
            exe = self.root / "other" / str(pid)
            exe.parent.mkdir(exist_ok=True)
            exe.write_text("")
        fake_process(self.root, pid, exe)
        self.pids = f"{self.pids} {pid}".strip()

    def run(self, *args: str, **extra: str) -> subprocess.CompletedProcess[str]:
        env = {
            **self.env,
            "STUB_SONIC_PIDS": self.pids,
            "STUB_IP_ADDRS": "wlan0=192.168.0.223 eth0=192.168.123.164",
            "FLEET_HOST_IMAGE": "host-img",
            "FLEET_HOST_ROOT": str(self.root / "fleet"),
            **extra,
        }
        return subprocess.run(
            ["bash", str(HOST_START), *args], env=env, capture_output=True, text=True
        )

    def docker_runs(self) -> list[str]:
        log = self.root / "calls.log"
        lines = log.read_text().splitlines() if log.exists() else []
        return ["host" for line in lines if line.startswith("docker run")]


@pytest.fixture
def fake_pc2(host) -> FakePc2:
    return FakePc2(*host)


def test_allowed_controller_only_starts_host(fake_pc2) -> None:
    fake_pc2.controller(exe=fake_pc2.task_binary)
    r = fake_pc2.run(*ARGS)
    assert r.returncode == 0, r.stderr
    assert fake_pc2.docker_runs() == ["host"]
    run = (fake_pc2.root / "calls.log").read_text()
    assert "HOST__LISTEN=tcp/127.0.0.1:7447,iface/wlan0" in run and "0.0.0.0" not in run
    assert "HOST__CONNECT=tcp/192.168.0.62:7447" in run and "HOST__SINGLE_RUN=true" in run
    assert "HOST__NAME=g1-223" in run and "--name dimos-g1-fleet-host-223" in run


def test_foreign_subscriber_beside_allowed_refuses(fake_pc2) -> None:
    fake_pc2.controller(exe=fake_pc2.task_binary)
    fake_pc2.controller(exe=OTHER)
    r = fake_pc2.run(*ARGS)
    assert r.returncode != 0 and "not owned by this task" in r.stderr
    assert fake_pc2.docker_runs() == []


def test_unaccepted_mount_refuses(fake_pc2) -> None:
    probe = Path(fake_pc2.env["SONIC_NAV_TASK_ROOT"]) / "package/package/config/probe.json"
    probe.write_text(json.dumps({**json.loads(probe.read_text()), "torso_to_sensor": None}))
    r = fake_pc2.run(*ARGS)
    assert r.returncode != 0 and "no accepted mount" in r.stderr and fake_pc2.docker_runs() == []


def test_existing_container_refuses(fake_pc2) -> None:
    r = fake_pc2.run(*ARGS, STUB_CONTAINER="1")  # the stub reports every container as existing
    assert r.returncode != 0 and "already exists" in r.stderr and fake_pc2.docker_runs() == []
    assert (
        "container inspect dimos-g1-sonic-navigation-graph-20261013"
        in (fake_pc2.root / "calls.log").read_text()
    )


def test_host_container_is_checked_too(fake_pc2) -> None:
    ok = fake_pc2.run(*ARGS)
    assert ok.returncode == 0
    assert "container inspect dimos-g1-fleet-host-223" in (fake_pc2.root / "calls.log").read_text()


@pytest.mark.parametrize(
    "bad",
    [
        ("--robot", "x22"),
        ("--lan-iface", ""),
        ("--lan-iface", " "),
        ("--lan-iface", "."),
        ("--lan-iface", ".."),
        ("--lan-iface", "-wlan0"),
        ("--lan-iface", "wlané"),
        ("--lan-iface", ":7447"),
        ("--lan-iface", "wlan0,tcp/0.0.0.0:7447"),
        ("--workstation", "192.168.0.62:7447,tcp/0.0.0.0:7447"),
        ("--workstation", "0.0.0.0:7447"),
        ("--workstation", "192.168.0.62"),
    ],
)
def test_bad_args_refuse(fake_pc2, bad) -> None:
    args = list(ARGS)
    args[args.index(bad[0]) + 1] = bad[1]
    r = fake_pc2.run(*args)
    assert r.returncode == 2 and fake_pc2.docker_runs() == []


def test_other_robot_or_missing_iface_refuses(fake_pc2) -> None:
    r = fake_pc2.run("--robot", "224", *ARGS[2:])  # install and host are 223
    assert r.returncode == 1 and "robot 223" in r.stderr and fake_pc2.docker_runs() == []
    r = fake_pc2.run("--robot", "223", "--lan-iface", "nope0", *ARGS[4:])
    assert r.returncode == 1 and "No network interface" in r.stderr and fake_pc2.docker_runs() == []


def test_payload_ip_must_be_on_the_chosen_iface(fake_pc2) -> None:
    other = fake_pc2.run(
        *ARGS, STUB_IP_ADDRS="wlan0=10.0.0.5 eth0=192.168.0.223"
    )  # IP on another iface
    assert other.returncode == 1 and "not an address of interface wlan0" in other.stderr
    prefix = fake_pc2.run(
        *ARGS, STUB_IP_ADDRS="wlan0=192.168.0.22 eth0=192.168.0.223"
    )  # .22 is not .223
    assert prefix.returncode == 1 and "not an address of interface wlan0" in prefix.stderr
    assert fake_pc2.docker_runs() == []
    assert fake_pc2.run(*ARGS).returncode == 0 and fake_pc2.docker_runs() == ["host"]


def test_assembled_payload_launcher_loads_checks(host, tmp_path) -> None:
    # The payload copies only PACKAGE_FILES: launch.sh must find checks.sh next to itself.
    _, env = host
    payload = tmp_path / "payload"
    payload.mkdir()
    for name in PACKAGE_FILES:
        shutil.copy2(HERE / name, payload / name)
    r = subprocess.run(
        ["bash", str(payload / "launch.sh")], env=env, capture_output=True, text=True
    )
    assert r.returncode == 2 and "checks.sh" not in r.stderr  # usage, not a missing file


def test_stand_in_hosts_script_with_fake_dimos(tmp_path) -> None:
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    (bin_dir / "dimos").write_text(
        '#!/usr/bin/env bash\necho "$HOST__NAME $HOST__LISTEN $HOST__SINGLE_RUN $XDG_STATE_HOME"\n'
        "exec sleep 30\n"
    )
    (bin_dir / "dimos").chmod(0o755)
    env = {**os.environ, "PATH": f"{bin_dir}:{os.environ['PATH']}"}
    logs: dict[str, str] = {}
    for n, mode in enumerate(
        (["--robots", "222,224"], ["--workstation-only", "--lan-iface", "wlan0"])
    ):
        root = tmp_path / f"r{n}"
        proc = subprocess.Popen(
            ["bash", str(STAND_IN), *mode],
            env={**env, "STAND_IN_ROOT": str(root)},
            stdout=subprocess.PIPE,
            text=True,
        )
        assert proc.stdout is not None
        assert "Hosts running" in proc.stdout.readline()
        want = 3 if "--robots" in mode else 1
        for _ in range(100):  # let every stub write its line before the stop
            if sum(1 for p in root.glob("*/host.log") if p.stat().st_size) >= want:
                break
            time.sleep(0.05)
        proc.terminate()
        assert proc.wait(timeout=10) == 130  # the trap ran and stopped the Hosts
        logs.update({f"{n}:{p.parent.name}": p.read_text() for p in root.glob("*/host.log")})
    assert "g1-224 tcp/127.0.0.1:7452 true" in logs["0:g1-224"]
    assert "workstation tcp/127.0.0.1:7450,iface/wlan0 false" in logs["1:workstation"]
    assert not any("0.0.0.0" in text for text in logs.values())


def stand_in(tmp_path, stub_body: str, *args: str, timeout: int = 30):
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir(exist_ok=True)
    (bin_dir / "dimos").write_text("#!/usr/bin/env bash\n" + stub_body)
    (bin_dir / "dimos").chmod(0o755)
    env = {
        **os.environ,
        "PATH": f"{bin_dir}:{os.environ['PATH']}",
        "STAND_IN_ROOT": str(tmp_path / "r"),
    }
    return subprocess.run(
        ["bash", str(STAND_IN), *args], env=env, capture_output=True, text=True, timeout=timeout
    )


def test_stand_in_hosts_fail_when_every_host_fails_to_start(tmp_path) -> None:
    r = stand_in(tmp_path, "exit 7\n", "--robots", "222,224")
    assert r.returncode == 7 and "Hosts running" not in r.stdout and "failed to start" in r.stderr


def test_stand_in_hosts_stop_the_rest_when_one_host_fails(tmp_path) -> None:
    # the stub for g1-224 exits 7 after the startup window; the others sleep and record their pid
    body = (
        'echo $$ >> "$(dirname "$0")/pids"\n'
        '[[ "$HOST__NAME" == g1-224 ]] && { sleep 3; exit 7; }\n'
        "exec sleep 60\n"
    )
    r = stand_in(tmp_path, body, "--robots", "222,224")
    assert r.returncode == 7 and "Hosts running" in r.stdout
    for pid in (tmp_path / "bin/pids").read_text().split():
        assert subprocess.run(["kill", "-0", pid], capture_output=True).returncode != 0, pid


@pytest.mark.parametrize("iface", ["", "wlan0,tcp/0.0.0.0:7447", ".", "wlané"])
def test_stand_in_hosts_refuse_bad_iface(tmp_path, iface) -> None:
    r = stand_in(
        tmp_path,
        'echo called > "$(dirname "$0")/called"\n',
        "--workstation-only",
        "--lan-iface",
        iface,
    )
    assert r.returncode == 2 and not (tmp_path / "bin/called").exists()


ISO_DOCKER = """#!/usr/bin/env bash
echo "docker $*" >> "$STUB_LOG"
tag=""
for ((i = 1; i <= $#; i++)); do [[ "${!i}" == --tag ]] && { j=$((i + 1)); tag="${!j}"; }; done
case "$1 $2" in
    "image inspect")
        if [[ "$*" == *--format* ]]; then
            [[ "$*" == *Labels* ]] && echo stub || echo "sha256:$(printf 2%.0s {1..64})"
        else
            grep -qx -- "${@: -1}" "$STUB_IMAGES" || exit 1
            echo '[{"Id": "sha256:'$(printf 2%.0s {1..64})'"}]'
        fi ;;
esac
[[ "$1" == build ]] && echo "$tag" >> "$STUB_IMAGES"
exit 0
"""
RUN_TESTS = """#!/usr/bin/env bash
path=$(printf '%s\\n' "$@" | sed -n 's/^--gtest_output=json://p')
echo '{"tests": 1, "testsuites": [{"name": "FK", "testsuite": [{"name": "TestFKAndGlobalVelocities", "failures": 1}]}]}' > "$path"
"""


def isolated_provision(tmp_path: Path, base_cached: bool) -> tuple[str, dict[str, str], Path]:
    stub = tmp_path / "stub"
    (stub / "bin").mkdir(parents=True)
    for name, body in {
        "docker": ISO_DOCKER,
        "cmake": "#!/usr/bin/env bash\nexit 0\n",
        "hostname": '#!/usr/bin/env bash\necho "192.168.0.223"\n',
        "sha256sum": '#!/usr/bin/env bash\n[[ "$1" == --check ]] || echo "stub  $1"\n',
    }.items():
        (stub / "bin" / name).write_text(body)
        (stub / "bin" / name).chmod(0o755)
    (stub / "images").write_text("iso-base\n" if base_cached else "")
    iso = tmp_path / "iso"
    verify, task = iso / "verify", iso / "verify/task"
    package = task / "package"
    shutil.copytree(HERE / "package", package / "package")
    render_host(load_hosts()["223"], package)
    for name in (*PACKAGE_FILES, "snapshot_environments.py"):
        shutil.copy2(HERE / name, package / name)
    (package / "dimos-source.tar").write_text("")
    source = tmp_path / "src/gear_sonic_deploy/target/release"
    source.mkdir(parents=True)
    (source / "run_tests").write_text(RUN_TESTS)
    (source / "run_tests").chmod(0o755)
    with tarfile.open(package / "native-source.tar", "w") as tar:
        tar.add(tmp_path / "src/gear_sonic_deploy", arcname="gear_sonic_deploy")
    (verify / "environment-before.sha256").write_text("")
    (tmp_path / "home").mkdir()
    for line in (package / "models.sha256").read_text().splitlines():  # pc2's own model files
        model = tmp_path / "orig/gear_sonic_deploy" / line.split(maxsplit=1)[1]
        model.parent.mkdir(parents=True, exist_ok=True)
        model.write_text("")
    env = {
        **os.environ,
        "PATH": f"{stub / 'bin'}:{os.environ['PATH']}",
        "HOME": str(tmp_path / "home"),
        "SONIC_NAV_VERIFY_ROOT": str(verify),
        "SONIC_NAV_TASK_ROOT": str(task),
        "SONIC_NAV_IMAGE_TAG": "iso-image:1",
        "SONIC_NAV_BASE_TAG": "iso-base",
        "SONIC_NAV_ORIGINAL": str(tmp_path / "orig"),
        "STUB_LOG": str(stub / "calls.log"),
        "STUB_IMAGES": str(stub / "images"),
    }
    return str(package), env, task


def tree(root: Path, skip: tuple[str, ...]) -> set[str]:
    return {
        str(p.relative_to(root))
        for p in root.rglob("*")
        if p.relative_to(root).parts[0] not in skip
    }


def test_isolated_roots_write_nowhere_else(tmp_path) -> None:
    package, env, task = isolated_provision(tmp_path, base_cached=True)
    before = tree(tmp_path, ("iso", "stub"))
    done = subprocess.run(
        ["bash", f"{package}/provision.sh"], env=env, capture_output=True, text=True
    )
    assert done.returncode == 0, done.stderr
    assert tree(tmp_path, ("iso", "stub")) == before
    assert (task / "provision/image-inspect.json").exists()
    calls = (tmp_path / "stub/calls.log").read_text()
    assert "--tag iso-image:1" in calls and "--tag dimos-g1-sonic-navigation" not in calls
    # launch.sh --mount-check, same roots: its capture lands under the isolated task root only
    mount = subprocess.run(
        ["bash", str(HERE / "launch.sh"), "--mount-check", "223", "1"],
        env=env,
        capture_output=True,
        text=True,
    )
    assert mount.returncode == 0, mount.stderr
    assert tree(tmp_path, ("iso", "stub")) == before
    assert (task / "checks/extrinsic").is_dir()


def test_isolated_base_without_cache_uses_isolated_tag(tmp_path) -> None:
    package, env, _ = isolated_provision(tmp_path, base_cached=False)
    done = subprocess.run(
        ["bash", f"{package}/provision.sh"], env=env, capture_output=True, text=True
    )
    assert done.returncode == 0, done.stderr
    tags = [
        line.split("--tag ")[1].split()[0]
        for line in (tmp_path / "stub/calls.log").read_text().splitlines()
        if line.startswith("docker build")
    ]
    assert tags == ["iso-base", "iso-image:1"]
