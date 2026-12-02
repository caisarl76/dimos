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

"""Fingerprint existing pc2 Python environments and host setup without exposing contents."""

import hashlib
from pathlib import Path

home = Path("/home/unitree")
files = {
    Path("/var/lib/dpkg/status"),
    home / ".bashrc",
    home / ".profile",
    home / "dimos/pyproject.toml",
    home / "dimos/uv.lock",
}
configs: set[Path] = set()
for pattern in ("*/pyvenv.cfg", "*/*/pyvenv.cfg", "*/*/*/pyvenv.cfg"):
    configs.update(home.glob(pattern))
for config in configs:
    files.add(config)
    for name in ("METADATA", "RECORD"):
        files.update(config.parent.glob(f"lib/python*/site-packages/*.dist-info/{name}"))
for path in sorted(files):
    if path.is_file():
        print(f"{hashlib.sha256(path.read_bytes()).hexdigest()}  {path}")
