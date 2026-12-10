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

"""Offline tests for assemble.render_host; none needs git or a clean HEAD."""

from __future__ import annotations

import json
from pathlib import Path
import shutil
from typing import Any

import pytest

from dimos.robot.unitree.g1.deploy.sonic_navigation.pc2.assemble import (
    HERE,
    INPUTS,
    claim_output,
    load_hosts,
    render_host,
)

TRT_222 = {
    "policy/sonic_v1_1/encoder_model_encoder.trt": "2dde6d4146d8ce03d2482f49a2a84d3c1ac664c13aaf361ee69b3feb14c4b780",
    "policy/sonic_v1_1/policy_model_decoder.trt": "faebaabfe2daeb12144a5eeaa7587d6eadf75febbfea3be9c5d5c375c8fa41e4",
}


def _render(tmp_path: Path, profile: dict[str, Any]) -> Path:
    shutil.copytree(HERE / "package", tmp_path / "package")
    render_host(profile, tmp_path)
    return tmp_path


def _json(out: Path, name: str) -> dict[str, Any]:
    data: dict[str, Any] = json.loads((out / "package/config" / name).read_text())
    return data


def test_222_payload_has_no_223_address(tmp_path: Path) -> None:
    out = _render(tmp_path, load_hosts()["222"])
    for path in out.rglob("*"):
        if path.is_file():
            assert b"192.168.0.223" not in path.read_bytes(), path
    assert "tcp://192.168.0.222:17101" in (out / "package/config/pc2-graph.json").read_text()


def test_222_graphs_use_their_own_planner_endpoint(tmp_path: Path) -> None:
    out = _render(tmp_path, load_hosts()["222"])
    for name in ("pc2-graph.json", "pc2-graph-agentic.json"):
        assert "tcp://192.168.0.62:17104" in (out / "package/config" / name).read_text()
        assert "17103" not in (out / "package/config" / name).read_text()


def test_222_host_env_enables_hands(tmp_path: Path) -> None:
    out = _render(tmp_path, load_hosts()["222"])
    env = (out / "host.env").read_text().splitlines()
    assert "DEX3_HANDS=enabled" in env
    assert "GUARD_STAGE=/home/unitree/dimos-sonic-guard-20261014" in env
    assert "PC2_HOST_IP=192.168.0.222" in env
    assert "PC2_HOST_ID=222" in env
    assert "BASE_IMAGE=dimos-g1-sonic-navigation-base:20261208-cdds11" in env
    assert _json(out, "probe.json")["dex3_hands"] is True


def test_222_models_use_its_own_engines(tmp_path: Path) -> None:
    out = _render(tmp_path, load_hosts()["222"])
    rows = {
        line.split("  ", 1)[1]: line.split("  ", 1)[0]
        for line in (out / "models.sha256").read_text().splitlines()
    }
    assets = json.loads((INPUTS / "assets-manifest.json").read_text())
    for name, digest in TRT_222.items():
        assert rows[name] == digest
    others = {k: v for k, v in rows.items() if k not in TRT_222}
    assert len(others) == 109
    assert others == {k: assets[k]["sha256"] for k in others}


def test_uncommissioned_host_renders_a_null_mount(tmp_path: Path) -> None:
    # A fixture, not the real 222 profile: it keeps this state tested after 222 is commissioned.
    out = _render(tmp_path, {**load_hosts()["222"], "torso_to_sensor": None})
    assert _json(out, "probe.json")["torso_to_sensor"] is None


def test_nonfinite_mount_refused(tmp_path: Path) -> None:
    shutil.copytree(HERE / "package", tmp_path / "package")
    for mount in (json.loads("[NaN, NaN, NaN, NaN, NaN, NaN, NaN]"), [float("inf")] * 7):
        with pytest.raises(ValueError):
            render_host({**load_hosts()["223"], "torso_to_sensor": mount}, tmp_path)


def test_non_nominal_mount_refused(tmp_path: Path) -> None:
    profile = dict(load_hosts()["223"])
    mount = list(profile["torso_to_sensor"])
    mount[2] += 0.001
    profile["torso_to_sensor"] = mount
    shutil.copytree(HERE / "package", tmp_path / "package")
    with pytest.raises(ValueError):
        render_host(profile, tmp_path)


def test_override_outside_engines_refused(tmp_path: Path) -> None:
    profile = dict(load_hosts()["222"])
    profile["model_overrides"] = {"policy/other/model.onnx": "0" * 64}
    shutil.copytree(HERE / "package", tmp_path / "package")
    with pytest.raises(ValueError):
        render_host(profile, tmp_path)


def test_223_render_matches_today(tmp_path: Path) -> None:
    out = _render(tmp_path, load_hosts()["223"])
    for name in ("pc2-graph.json", "pc2-graph-agentic.json"):
        assert (out / "package/config" / name).read_bytes() == (
            HERE / "package/config" / name
        ).read_bytes()
    today = json.loads((HERE / "package/config/probe.json").read_text())
    rendered = _json(out, "probe.json")
    assert rendered.pop("dex3_hands") is False
    assert rendered == today
    assert "DEX3_HANDS=disabled" in (out / "host.env").read_text().splitlines()


def test_payloads_beside_each_other_never_share_a_manifest(tmp_path: Path) -> None:
    # --output build/222 then --output build/223 would both write build/manifest.json.
    manifest = claim_output(tmp_path / "build/222")
    assert manifest == tmp_path / "build/manifest.json"
    manifest.write_text("{}")  # the first payload's provenance
    with pytest.raises(SystemExit, match="manifest.json"):
        claim_output(tmp_path / "build/223")
    assert not (tmp_path / "build/223").exists()
    assert manifest.read_text() == "{}"


def test_an_existing_payload_is_never_overwritten(tmp_path: Path) -> None:
    (tmp_path / "222/payload").mkdir(parents=True)
    with pytest.raises(SystemExit, match="payload"):
        claim_output(tmp_path / "222/payload")
