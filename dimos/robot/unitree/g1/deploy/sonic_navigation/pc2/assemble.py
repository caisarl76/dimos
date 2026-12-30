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

"""Assemble the pc2 payload reproducibly from committed inputs; write manifest.json.

Native source = pc2 baseline archive + manipulation port patch + navigation port
patch, verified at each step. DimOS source = `git archive` of a clean commit.
Run on the workstation; copy the payload directory to <task>/package on pc2.
"""

from __future__ import annotations

import argparse
import hashlib
import io
import json
from pathlib import Path
import shutil
import subprocess
import tarfile
import tempfile
from typing import Any

from dimos.robot.unitree.g1.sonic_navigation_mount import torso_to_mid360

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[6]
INPUTS = HERE / "inputs"
PORT_DIR = "gear_sonic_deploy/src/g1/g1_deploy_onnx_ref"
ENGINES = (
    "policy/sonic_v1_1/encoder_model_encoder.trt",
    "policy/sonic_v1_1/policy_model_decoder.trt",
)
BASE_IMAGE = "dimos-g1-sonic-navigation-base:20261208-cdds11"
DIMOS_PATHS = ["pyproject.toml", "uv.lock", "README.md", "LICENSE", "dimos"]
PACKAGE_FILES = [
    "Dockerfile",
    "Dockerfile.base",
    "provision.sh",
    "launch.sh",
    "checks.sh",
    "stop.sh",
    "snapshot_environments.py",
]


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def tree_hashes(root: Path) -> dict[str, str]:
    return {
        str(p.relative_to(root)): sha(p)
        for p in sorted(root.rglob("*"))
        if p.is_file()
        and not p.is_symlink()
        and not {"target", "thirdparty"} & set(p.relative_to(root).parts)
    }


def patch(directory: Path, diff: Path) -> None:
    subprocess.run(
        ["patch", "-p1", "--forward", "--no-backup-if-mismatch", "--quiet", "-i", str(diff)],
        cwd=directory,
        check=True,
    )


def sums(rows: dict[str, str]) -> str:
    return "".join(f"{digest}  {name}\n" for name, digest in sorted(rows.items()))


def load_hosts() -> dict[str, dict[str, Any]]:
    hosts: dict[str, dict[str, Any]] = json.loads((HERE / "hosts.json").read_text())
    return {key: {**profile, "id": key} for key, profile in hosts.items()}


def nominal_mount() -> list[float]:
    """The torso-to-MID360 transform the workstation peer always uses, as xyz + xyzw."""
    mount = torso_to_mid360()
    t, q = mount.translation, mount.rotation
    return [t.x, t.y, t.z, q.x, q.y, q.z, q.w]


def is_nominal_mount(given: Any) -> bool:
    """Seven finite numbers, each within 1e-9 of the nominal mount (NaN compares false)."""
    nominal = nominal_mount()
    return (
        isinstance(given, list)
        and len(given) == len(nominal)
        and all(
            isinstance(a, int | float) and abs(a - b) <= 1e-9
            for a, b in zip(given, nominal, strict=True)
        )
    )


def render_host(profile: dict[str, Any], out: Path) -> None:
    """Write the host-specific files into `out`; `out/package/config` must exist."""
    given = profile["torso_to_sensor"]
    if given is not None and not is_nominal_mount(given):
        raise ValueError(f"torso_to_sensor {given} is not the nominal mount {nominal_mount()}")
    overrides: dict[str, str] = profile["model_overrides"]
    if not set(overrides) <= set(ENGINES):
        raise ValueError(
            f"model_overrides outside ENGINES: {sorted(set(overrides) - set(ENGINES))}"
        )

    ip = profile["ip"]
    hands = "enabled" if profile["dex3_hands"] else "disabled"
    (out / "host.env").write_text(
        f"PC2_HOST_ID={profile['id']}\nPC2_HOST_IP={ip}\nGUARD_STAGE={profile['guard_stage']}\n"
        f"DEX3_HANDS={hands}\nBASE_IMAGE={BASE_IMAGE}\n"
    )
    (out / "shared-controllers.sha256").write_text(sums(profile["shared_controllers"]))
    baseline = json.loads((HERE / profile["native_baseline"]).read_text())["sha256"]
    (out / "native-baseline.sha256").write_text(sums(baseline))
    assets = json.loads((INPUTS / "assets-manifest.json").read_text())
    models = {k: v["sha256"] for k, v in assets.items()} | overrides
    (out / "models.sha256").write_text(sums(models))

    config = out / "package/config"
    for name in ("pc2-graph.json", "pc2-graph-agentic.json"):
        text = (config / name).read_text()
        text = text.replace("192.168.0.223", ip)
        text = text.replace("tcp://192.168.0.62:17103", profile["peer_endpoint"])
        text = text.replace("pc2-223", f"pc2-{profile['id']}")
        (config / name).write_text(text)
    probe = json.loads((config / "probe.json").read_text())
    probe["torso_to_sensor"] = given
    probe["dex3_hands"] = profile["dex3_hands"]
    (config / "probe.json").write_text(json.dumps(probe, indent=2) + "\n")


def deterministic_tar(root: Path, names: list[str], destination: Path) -> None:
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode="w", format=tarfile.PAX_FORMAT) as archive:
        for name in sorted(names):
            info = archive.gettarinfo(str(root / name), arcname=name)
            info.mtime, info.uid, info.gid, info.uname, info.gname = 0, 0, 0, "", ""
            with (root / name).open("rb") as stream:
                archive.addfile(info, stream)
    destination.write_bytes(buffer.getvalue())


def claim_output(output: Path) -> Path:
    """Create the payload folder `output`; return its manifest path beside it.

    Refuses when either exists: two payloads in one folder would share one manifest,
    and the second assembly would replace the first robot's provenance record.
    """
    manifest = output.parent / "manifest.json"
    for path in (output, manifest):
        if path.exists():
            raise SystemExit(f"Refusing to overwrite {path}")
    output.mkdir(parents=True)
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    hosts = load_hosts()
    parser.add_argument("--host", required=True, choices=sorted(hosts))
    parser.add_argument("--output", type=Path)
    parser.add_argument(
        "--compare-tree", type=Path, default=ROOT / "build/sonic-navigation-pc2/navigation"
    )
    args = parser.parse_args()
    profile = hosts[args.host]
    if args.output is None:
        args.output = ROOT / f"build/sonic-navigation-pc2/{args.host}/payload"
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    dirty = subprocess.run(
        ["git", "diff", "--quiet", "HEAD", "--", *DIMOS_PATHS], cwd=ROOT
    ).returncode
    if dirty:
        raise SystemExit("DimOS source differs from HEAD; commit before assembling")
    out = args.output
    manifest_path = claim_output(out)

    baseline = json.loads((INPUTS / "native-baseline.json").read_text())["sha256"]
    final = json.loads((INPUTS / "native-source-final.json").read_text())
    with tempfile.TemporaryDirectory() as scratch:
        tree = Path(scratch) / "native"
        tree.mkdir()
        with tarfile.open(INPUTS / "pc2-native-source.tar.gz") as archive:
            archive.extractall(tree, filter="data")
        assert {k: v for k, v in tree_hashes(tree).items() if k in baseline} == baseline, (
            "pc2 baseline"
        )
        patch(tree, INPUTS / "pc2-223-native.patch")
        assert {k: v for k, v in tree_hashes(tree).items() if k in final} == final, (
            "manipulation port"
        )
        patch(tree / PORT_DIR, HERE / "native-navigation-pc2.patch")
        native = tree_hashes(tree)
        if args.compare_tree.exists():
            assert native == tree_hashes(args.compare_tree), (
                "differs from the x86-verified port tree"
            )
        deterministic_tar(tree, list(native), out / "native-source.tar")

    (out / "native-source.sha256").write_text(sums(native))
    assets = json.loads((INPUTS / "assets-manifest.json").read_text())
    shutil.copy(ROOT / "dimos/robot/unitree/g1/test_data/sonic_planner_lease_cases.json", out)
    with (out / "dimos-source.tar").open("wb") as stream:
        subprocess.run(
            ["git", "archive", commit, *DIMOS_PATHS], cwd=ROOT, stdout=stream, check=True
        )
    for name in PACKAGE_FILES:
        shutil.copy2(HERE / name, out / name)
    for path in sorted((HERE / "package").rglob("*")):
        if path.is_file() and "__pycache__" not in path.parts:
            target = out / "package" / path.relative_to(HERE / "package")
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, target)
    render_host(profile, out)
    for name in ("readiness_probe.py", "walk_agent.py", "operator_start.py", "extrinsic_check.py"):
        shutil.copy2(HERE.parent / "pc2_tools" / name, out / "package")

    files = {str(p.relative_to(out)): sha(p) for p in sorted(out.rglob("*")) if p.is_file()}
    (out / "manifest.sha256").write_text(sums(files))
    manifest: dict[str, Any] = {
        "host": args.host,
        "target": f"pc2 unitree@{profile['ip']}, /home/unitree/dimos-navigation-verify-20261009/sonic-navigation-20261013",
        "dimos_source_commit": commit,
        "native": {
            "baseline": "pc2 /home/unitree/GR00T-WholeBodyControl a9d20b2 + local changes (71 files)",
            "manipulation_port_patch_sha256": sha(INPUTS / "pc2-223-native.patch"),
            "navigation_port_patch_sha256": sha(HERE / "native-navigation-pc2.patch"),
            "source_files": len(native),
            "build": "host JetPack 6.2.1 toolchain, Release, -j2 nice 19, thirdparty -> original SDK",
            "expected_tests": "all pass except FK.TestFKAndGlobalVelocities (fixture absent)",
        },
        "models": {"files": len(assets), "source": "pc2's own original install, hash-verified"},
        "shared_controllers_unchanged": profile["shared_controllers"],
        "base_image": {"tag": BASE_IMAGE, "id": "recorded on pc2 in provision/base-image.id"},
        "image": "dimos-g1-sonic-navigation:20261013",
        "payload_sha256": files,
        "inputs_sha256": {p.name: sha(p) for p in sorted(INPUTS.iterdir()) if p.is_file()},
    }
    with manifest_path.open("x") as stream:  # exclusive: another assembly may have written it
        stream.write(json.dumps(manifest, indent=2) + "\n")
    print(
        json.dumps(
            {
                "payload": str(out),
                "files": len(files),
                "commit": commit,
                "native_files": len(native),
            }
        )
    )


if __name__ == "__main__":
    main()
