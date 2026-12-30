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

"""Side-by-side video of a wave_cases.py run, both robots on one clock. The pelvis is drawn
upright: the physics log has its height and tilt angle, not its full orientation.

    render_wave.py <out dir>/<case> OUT.mp4 --scene scene_43dof.xml
"""

import argparse
from pathlib import Path
import subprocess

import mujoco  # type: ignore[import-untyped]
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from dimos.robot.unitree.g1.sonic_sim_peer import BODY_NAMES


def main() -> None:
    a = argparse.ArgumentParser()
    a.add_argument("case", type=Path)
    a.add_argument("video", type=Path)
    a.add_argument("--scene", type=Path, required=True)
    args = a.parse_args()
    logs = {r: np.load(args.case / r / "physics.npz") for r in ("224", "222")}
    model = mujoco.MjModel.from_xml_path(str(args.scene))
    data = mujoco.MjData(model)
    adr = [
        model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]
        for n in BODY_NAMES
    ]
    renderer = mujoco.Renderer(model, 480, 400)
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = [0, 0, 0.8], 2.6, 180, -8
    begin = {}
    for r, z in logs.items():
        pose = z["motion"] & (z["flag"] == 0)
        begin[r] = z["t"][np.flatnonzero(pose)[0]]
    start = min(begin.values())
    stop = (
        max(z["t"][np.flatnonzero(z["motion"] & (z["flag"] == 0))[-1]] for z in logs.values()) + 1.5
    )
    font = ImageFont.load_default(size=18)
    ff = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "800x540",
         "-r", "25", "-i", "-", "-pix_fmt", "yuv420p", "-vcodec", "libx264", str(args.video)],
        stdin=subprocess.PIPE,
    )  # fmt: skip
    assert ff.stdin
    for now in np.arange(start - 1.0, stop, 0.04):
        img = Image.new("RGB", (800, 540), (255, 255, 255))
        draw = ImageDraw.Draw(img)
        for x, (r, z) in zip((0, 400), logs.items(), strict=True):
            k = min(int(np.searchsorted(z["t"], now)), len(z["t"]) - 1)
            data.qpos[:] = 0
            data.qpos[2], data.qpos[3], data.qpos[adr] = z["pelvis_z"][k], 1, z["q"][k]
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, cam)
            img.paste(Image.fromarray(renderer.render()), (x, 60))
            mode = "planner" if z["flag"][k] == 1 else "wave (pose mode)"
            draw.text((x + 10, 32), f"{r}: {mode}", fill=(0, 0, 0), font=font)
        draw.text(
            (10, 6),
            f"MuJoCo simulation, not hardware   t = {now - start:5.2f} s",
            fill=(0, 0, 0),
            font=font,
        )
        ff.stdin.write(img.tobytes())
    ff.stdin.close()
    if ff.wait():
        raise SystemExit("ffmpeg failed")
    print(args.video)


if __name__ == "__main__":
    main()
