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

"""Writes the golden files of the parity test by running the ORIGINAL loop (GR00T-WholeBodyControl 6a92e49).

    UV_CACHE_DIR=/mnt/data/jihun/uv-cache uv run --no-sync python docs/artifacts/g1_bottle_handover/parity/demo_make_golden.py [part ...]

Parts: ``loop`` (the golden npz files above), ``planner-hold``, ``vlm-request``, ``link``, ``policy-request``. No argument runs every
part; name a part to rewrite
only its files (the other golden files stay byte for byte as they are).

The original is extracted from git into a temporary directory and put first on sys.path; the repository is never
touched. Each scenario of ``parity_scenarios`` runs through the original ``LoopController``; the trace is stored in
parts of at most 500 ticks as ``test_data/golden_<scenario>_<part>.npz`` (compressed).
"""

import base64
import importlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import types
from typing import Any

import cv2
import httpx
import msgpack
import numpy as np
from openai import OpenAI
import zmq

from dimos.robot.unitree.g1.handover import parity_scenarios as ps

ORIGINAL_REPO = "/home/jihun/work/GR00T-WholeBodyControl"
ORIGINAL_COMMIT = "6a92e49"
RUNNER_REPO = "/home/jihun/work/VoLoAgent/.worktrees/g1-harness"
RUNNER_COMMIT = "d3abce5"
OUT = Path(__file__).resolve().parents[4] / "dimos/robot/unitree/g1/handover/test_data"
MAX_BYTES = 75 * 1024
RECORDING = Path(
    "/mnt/data/jihun/g1_eval_sessions/g1_handover_loop_robot_20261208_pr21/telemetry-pr21-1208-r1.npz"
)
# Fields the recording lacks, with fixed values. Two headings (wxyz); the cases alternate between them.
HEADINGS = [
    [0.9238795325112867, 0.0, 0.0, 0.3826834323650898],
    [0.7071067811865476, 0.0, 0.0, -0.7071067811865476],
]
# (name, row of the recording): two rows with the planner reference active, two without
HOLD_CASES = [("active_a", 100), ("active_b", 17000), ("inactive_a", 8000), ("inactive_b", 12000)]


def extract(dest: str) -> None:
    archive = subprocess.run(
        [
            "git",
            "-C",
            ORIGINAL_REPO,
            "archive",
            ORIGINAL_COMMIT,
            "gear_sonic/__init__.py",
            "gear_sonic/utils",
            "gear_sonic/camera",
            "gear_sonic/data/handover",
        ],
        check=True,
        capture_output=True,
    ).stdout
    subprocess.run(["tar", "-x", "-C", dest], input=archive, check=True)


def column(z: Any, row: int, key: str) -> list[float]:
    return [float(v) for v in z[key][row]]


def make_planner_hold_golden(tmp: str) -> None:
    """test_data/golden_planner_hold.json: 4 feedback dicts from the December recording and the bytes the native
    StandingReset first command gives, turned into the reference frame by the native planner_heading_frame."""
    inference = "gear_sonic.utils.inference"
    standing = importlib.import_module(f"{inference}.standing_reset")
    heading = importlib.import_module(f"{inference}.planner_heading_frame")
    assert standing.__file__ and standing.__file__.startswith(tmp), standing.__file__
    z = np.load(RECORDING, allow_pickle=True)
    cases = []
    for k, (name, row) in enumerate(HOLD_CASES):
        feedback = {
            "index": int(z["index"][row]),
            "body_q_measured_motor": column(z, row, "body_q_measured_motor"),
            "left_hand_q": column(z, row, "left_hand_q"),
            "right_hand_q": column(z, row, "right_hand_q"),
            "left_hand_q_measured": column(z, row, "left_hand_q"),
            "right_hand_q_measured": column(z, row, "right_hand_q"),
            "left_hand_feedback_valid": True,
            "right_hand_feedback_valid": True,
            "base_quat": column(z, row, "base_quat"),
            "planner_reference_active": column(z, row, "planner_reference_active"),
            "harness_planner_hold_enabled": column(z, row, "harness_planner_hold_enabled"),
            "reference_heading_quat": HEADINGS[k % 2],
        }
        reset = standing.StandingReset(
            feedback, feedback["left_hand_q_measured"], feedback["right_hand_q_measured"]
        )
        message = heading.planner_command_in_reference_frame(reset.command, feedback).encode()
        cases.append({"name": name, "row": row, "feedback": feedback, "native_hex": message.hex()})
    OUT.mkdir(exist_ok=True)
    path = OUT / "golden_planner_hold.json"
    path.write_text(
        json.dumps(
            {
                "source": f"{ORIGINAL_REPO} {ORIGINAL_COMMIT} StandingReset first command + planner_command_in_reference_frame",
                "recording": RECORDING.name,
                "added_fields": "reference_heading_quat (two headings), hand-valid flags true, *_hand_q_measured = *_hand_q",
                "cases": cases,
            },
            indent=1,
        )
        + "\n"
    )
    assert path.stat().st_size < MAX_BYTES, path
    print(f"planner hold: {len(cases)} cases")


def test_frame() -> np.ndarray:
    """A small deterministic BGR image (as the camera server would encode it)."""
    y, x = np.mgrid[0:48, 0:64]
    frame = np.stack([x * 4, y * 5, (x + y) * 2 % 256], axis=-1).astype(np.uint8)
    frame[10:30, 20:40] = (30, 200, 90)
    return frame


def make_vlm_request_golden(tmp: str) -> None:
    """test_data/vlm_request_golden.json: for two camera messages (raw JPEG bytes, base64 JPEG) and the three
    re-arm steps, the request bodies and the decision of the runner's RearmMonitor, fed by the native snapshot
    cache. The runner's own code makes the requests; a stub HTTP transport records the bodies. The native
    sensor_server needs msgpack_numpy (not installed here): a stub with its identity decode stands in, which is
    what the real one does for a message without arrays."""
    runner = Path(tmp) / "runner"
    runner.mkdir()
    archive = subprocess.run(
        ["git", "-C", RUNNER_REPO, "archive", RUNNER_COMMIT, "vlm_orchestrator"],
        check=True,
        capture_output=True,
    ).stdout
    subprocess.run(["tar", "-x", "-C", str(runner)], input=archive, check=True)
    sys.path.insert(0, str(runner))
    stub = types.ModuleType("msgpack_numpy")
    stub.decode = lambda obj, chain=None: obj  # type: ignore[attr-defined]
    stub.encode = lambda obj, chain=None: obj  # type: ignore[attr-defined]
    sys.modules["msgpack_numpy"] = stub
    sensor = importlib.import_module("gear_sonic.camera.sensor_server")
    snapshot_mod = importlib.import_module("gear_sonic.utils.inference.observation_snapshot")
    cli = importlib.import_module("vlm_orchestrator.harness.g1.cli")
    contract = importlib.import_module("vlm_orchestrator.harness.g1.contract")
    rearm = importlib.import_module("vlm_orchestrator.harness.g1.rearm_monitor")
    registry = importlib.import_module("vlm_orchestrator.harness.g1.registry")
    assert cli.__file__ and cli.__file__.startswith(str(runner)), cli.__file__

    bodies: list[Any] = []
    replies: list[str] = []

    def handler(request: httpx.Request) -> httpx.Response:
        bodies.append(json.loads(request.content))
        message = {"role": "assistant", "content": replies.pop(0)}
        return httpx.Response(
            200,
            json={
                "id": "x",
                "object": "chat.completion",
                "created": 0,
                "model": "m",
                "choices": [{"index": 0, "finish_reason": "stop", "message": message}],
            },
        )

    def factory(**kwargs: Any) -> Any:
        return OpenAI(**kwargs, http_client=httpx.Client(transport=httpx.MockTransport(handler)))

    cli.OpenAI = factory
    base_url, model, now, stamp = "http://vlm.test/v1", "test-model", 100.0, 1234.5
    limits = registry.HarnessLimits()
    args = types.SimpleNamespace(vlm_api_key="local", vlm_base_url=base_url, vlm_model=model)
    ok_bottle = '{"bottle_upright_on_case": true, "hand_at_bottle": false}'
    empty = '{"bottle_upright_on_case": false, "hand_at_bottle": false}'
    plans = [
        ("bottle", [ok_bottle]),
        ("empty", [empty, '{"object_on_case": false}']),
        ("taken", ['{"bottle_on_robot_hand": false}']),
    ]
    jpeg = cv2.imencode(".jpg", test_frame(), [int(cv2.IMWRITE_JPEG_QUALITY), 90])[1].tobytes()
    cameras = {"raw_jpeg": jpeg, "base64_jpeg": base64.b64encode(jpeg).decode("ascii")}
    out_cameras, out_cases = [], []
    for camera, payload in cameras.items():
        packed = msgpack.packb(
            {"timestamps": {"ego_view": stamp}, "images": {"ego_view": payload}}, use_bin_type=True
        )
        out_cameras.append({"name": camera, "message_hex": packed.hex()})
        message = sensor.ImageMessageSchema.deserialize(
            msgpack.unpackb(packed, object_hook=sensor.m.decode)
        ).asdict()
        cache = snapshot_mod.ObservationSnapshotCache(None, "ego_view")
        cache.ingest(message, now)
        snap = cache.latest(now)
        snapshot = contract.ObservationSnapshot(
            runtime_id="rt",
            execution_id=None,
            inference_epoch=0,
            camera_key="ego_view",
            source_timestamp=snap["source_timestamp"],
            frame_id=snap["frame_id"],
            received_at=snap["received_at"],
            age_s=0.0,
            jpeg_rgb_b64=snap["jpeg_rgb_b64"],
        )
        for step, plan in plans:
            monitor = rearm.RearmMonitor(
                cli._vlm_call(args, types.SimpleNamespace(limits=limits)), lambda: now, limits
            )
            monitor.begin(step, None)
            bodies.clear()
            replies[:] = plan
            decision = monitor.check(snapshot)
            assert not replies, replies
            out_cases.append(
                {
                    "camera": camera,
                    "step": step,
                    "replies": plan,
                    "bodies": list(bodies),
                    "decision": {
                        "outcome": decision.outcome,
                        "reason": decision.reason,
                        "complete": decision.complete,
                    },
                }
            )
    path = OUT / "vlm_request_golden.json"
    path.write_text(
        json.dumps(
            {
                "source": f"{RUNNER_REPO} {RUNNER_COMMIT} RearmMonitor + cli._vlm_call; snapshot from native 6a92e49",
                "base_url": base_url,
                "model": model,
                "now": now,
                "timestamp": stamp,
                "cameras": out_cameras,
                "cases": out_cases,
            },
            indent=1,
        )
        + "\n"
    )
    assert path.stat().st_size < MAX_BYTES, path.stat().st_size
    print(f"vlm request: {len(out_cases)} cases")


def make_link_golden(tmp: str) -> None:
    """test_data/golden_link.json: the native bytes of two v4 pose packets (frame index 0 and 1) and of the three
    commands the deploy link may send (engage, planner mode only, pose mode only), as hex. Pose packets come from
    ``pack_pose_message`` as ``run_vla_inference.pack_pose`` calls it; commands from ``build_command_message``."""
    sender = importlib.import_module("gear_sonic.utils.teleop.zmq.zmq_planner_sender")
    assert sender.__file__ and sender.__file__.startswith(tmp), sender.__file__
    token = np.linspace(-1.0, 1.0, 64, dtype=np.float32)
    left = np.linspace(0.0, 1.0, 7, dtype=np.float32)
    right = np.linspace(1.0, 0.0, 7, dtype=np.float32)
    poses = []
    for index in (0, 1):
        data = {
            "token_state": token.reshape(1, -1),
            "frame_index": np.array([index], dtype=np.int64),
            "left_hand_joints": left.reshape(1, 7),
            "right_hand_joints": right.reshape(1, 7),
        }
        poses.append(sender.pack_pose_message(data, topic="pose", version=4).hex())
    commands = {
        "engage": sender.build_command_message(True, False, True).hex(),
        "planner_mode": sender.build_command_message(False, False, True).hex(),
        "pose_mode": sender.build_command_message(False, False, False).hex(),
    }
    OUT.mkdir(exist_ok=True)
    path = OUT / "golden_link.json"
    path.write_text(
        json.dumps(
            {
                "source": f"{ORIGINAL_REPO} {ORIGINAL_COMMIT} pack_pose_message, build_command_message",
                "token": token.tolist(),
                "left_hand": left.tolist(),
                "right_hand": right.tolist(),
                "poses_hex": poses,
                "commands_hex": commands,
            },
            indent=1,
        )
        + "\n"
    )
    assert path.stat().st_size < MAX_BYTES, path
    print("link: 2 poses, 3 commands")


POLICY_PROMPT = "pick drink bottle from the table and handover"


def make_policy_request_golden(tmp: str) -> None:
    """test_data/golden_policy_request.json: the bytes the native LeRobotSonicPolicyClient sends for one camera
    message (raw JPEG) and one state message, built as the native worker builds the observation
    (run_vla_inference.py lines 1105-1110: lerobot_state, the deserialized ego_view image, the task). A stub REP
    server answers `info` and one 40-row chunk and records the request bytes."""
    if "msgpack_numpy" not in sys.modules:
        stub = types.ModuleType("msgpack_numpy")
        stub.decode = lambda obj, chain=None: obj  # type: ignore[attr-defined]
        stub.encode = lambda obj, chain=None: obj  # type: ignore[attr-defined]
        sys.modules["msgpack_numpy"] = stub
    policy = importlib.import_module("gear_sonic.utils.inference.lerobot_sonic_policy")
    sensor = importlib.import_module("gear_sonic.camera.sensor_server")
    assert policy.__file__ and policy.__file__.startswith(tmp), policy.__file__
    jpeg = cv2.imencode(".jpg", test_frame(), [int(cv2.IMWRITE_JPEG_QUALITY), 90])[1].tobytes()
    packed = msgpack.packb(
        {"timestamps": {"ego_view": 1234.5}, "images": {"ego_view": jpeg}}, use_bin_type=True
    )
    message = sensor.ImageMessageSchema.deserialize(
        msgpack.unpackb(packed, object_hook=sensor.m.decode)
    ).asdict()
    state = {
        "body_q": [round(0.01 * k - 0.1, 6) for k in range(29)],
        "left_hand_q": [round(0.05 * k, 6) for k in range(7)],
        "right_hand_q": [round(-0.04 * k, 6) for k in range(7)],
    }
    rows = (np.arange(40 * 78, dtype=np.float32).reshape(40, 78) % 50) / 100
    info = {
        "image_keys": ["ego_view"],
        "n_obs": 1,
        "shapes": {"ego_view": [3, 48, 64]},
        "model": "m",
    }
    context = zmq.Context()
    rep = context.socket(zmq.REP)
    port = rep.bind_to_random_port("tcp://127.0.0.1")
    requests: list[bytes] = []

    def serve() -> None:
        for reply in (info, {"chunk": rows.tobytes(), "shape": [40, 78], "latency_s": 0.0}):
            requests.append(rep.recv())
            rep.send(msgpack.packb(reply, use_bin_type=True))

    thread = threading.Thread(target=serve)
    thread.start()
    client = policy.LeRobotSonicPolicyClient("127.0.0.1", port, 10000, right_order="dataset")
    observation = {
        "lerobot": {
            "state": policy.lerobot_state(state, np.arange(7)),
            "image": message["images"]["ego_view"],
            "task": POLICY_PROMPT,
        }
    }
    client.get_action(observation)
    thread.join(10)
    client.close()
    rep.close(0)
    context.term()
    path = OUT / "golden_policy_request.json"
    path.write_text(
        json.dumps(
            {
                "source": f"{ORIGINAL_REPO} {ORIGINAL_COMMIT} LeRobotSonicPolicyClient.get_action, lerobot_state, "
                "sensor_server.ImageMessageSchema.deserialize",
                "camera_message_hex": packed.hex(),
                "state": state,
                "prompt": POLICY_PROMPT,
                "info": info,
                "info_request_hex": requests[0].hex(),
                "chunk_request_hex": requests[1].hex(),
            },
            indent=1,
        )
        + "\n"
    )
    assert path.stat().st_size < MAX_BYTES, path.stat().st_size
    print("policy request: 1 case")


def main(parts: list[str]) -> None:
    with tempfile.TemporaryDirectory() as tmp:
        extract(tmp)
        sys.path.insert(0, tmp)
        if "vlm-request" in parts:
            make_vlm_request_golden(tmp)
        if "planner-hold" in parts:
            make_planner_hold_golden(tmp)
        if "link" in parts:
            make_link_golden(tmp)
        if "policy-request" in parts:
            make_policy_request_golden(tmp)
        if "loop" in parts:
            make_loop_golden(tmp)


def make_loop_golden(tmp: str) -> None:
    inference = "gear_sonic.utils.inference"
    control = importlib.import_module(f"{inference}.loop_control")
    motion = importlib.import_module(f"{inference}.loop_motion")
    policy = importlib.import_module(f"{inference}.lerobot_sonic_policy")
    assert control.__file__ and control.__file__.startswith(tmp), control.__file__

    def make_controller(hooks: Any) -> Any:
        commander = motion.PoseCommander(0.05)
        controller = control.LoopController(
            commander,
            motion.load_ready_pose(),
            hooks,
            make_stream=lambda: policy.TokenStream(
                50, blend_s=0.3, max_token_step=0.05, anchor_s=1.0
            ),
            right_order=np.arange(7),
            trial_args={"parity": True},
            model="parity-model",
        )
        return controller, lambda: importlib.import_module(
            f"{inference}.loop_records"
        ).TrialWriter.flush(10)

    OUT.mkdir(exist_ok=True)
    for old in OUT.glob("golden_*.npz"):
        old.unlink()
    for name, scenario in ps.SCENARIOS.items():
        trace = ps.run_scenario(make_controller, scenario)
        ticks = len(trace["token"])
        for part, start in enumerate(range(0, ticks, ps.PART_TICKS)):
            path = OUT / f"golden_{name}_{part}.npz"
            with open(path, "wb") as f:
                np.savez_compressed(f, **ps.pack(trace, start, start + ps.PART_TICKS))
            size = path.stat().st_size
            assert size < MAX_BYTES, f"{path} is {size} bytes"
        print(f"{name}: {ticks} ticks, {part + 1} part(s)")


if __name__ == "__main__":
    main(sys.argv[1:] or ["loop", "planner-hold", "vlm-request", "link", "policy-request"])
