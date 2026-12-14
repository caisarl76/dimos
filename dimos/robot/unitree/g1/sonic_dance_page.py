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

"""One web page with a Play button per motion of SonicMotionPlayer and a music volume slider.

GET / is the page, GET /motions the names and which of them have music, POST /play calls the
play_motion skill through the blueprint's McpServer, server-side (no CORS). GET and POST /volume
read and set the player's music volume for the next play. On purpose there is
no engage, disengage, pause or stop here: a person at the robot's terminal does those. Anyone who
can reach host:port can press Play.
"""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
from typing import Any, Protocol

from pydantic import Field

from dimos.agents.mcp.mcp_adapter import McpAdapter
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.spec.utils import Spec
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_PLAY_TIMEOUT_S = 10  # play_motion answers at once (it waits at most about 2.5 s)


class MotionListSpec(Spec, Protocol):
    def list_motions(self) -> list[str]: ...
    def list_music(self) -> list[str]: ...
    def get_music_volume(self) -> int: ...
    def set_music_volume(self, volume: int) -> str: ...


class McpUrlSpec(Spec, Protocol):
    def mcp_url(self) -> str: ...


class SonicDancePageConfig(ModuleConfig):
    host: str = Field(default_factory=lambda m: m["g"].listen_host)
    port: int = Field(default=7790, ge=1, le=65535)


PAGE = """<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>G1 dance</title>
<style>body{font:18px sans-serif;margin:2em}button{font-size:18px;margin:.3em}
#status{margin-top:1em;white-space:pre-wrap}</style></head>
<body><h1>G1 dance</h1>
<label><input type="checkbox" id="music" checked> music</label>
<div><label>volume <input type="range" id="vol" min="0" max="100" step="5"></label>
<span id="volnum"></span> <small>(used from the next play)</small></div>
<div id="motions">loading...</div>
<div id="status"></div>
<script>
const status = document.getElementById("status");
let withMusic = [];
async function play(name) {
  status.textContent = "sending " + name + "...";
  // A motion with no music file plays without music, whatever the checkbox says.
  const music = document.getElementById("music").checked && withMusic.includes(name);
  try {
    const r = await fetch("play", {method: "POST", headers: {"Content-Type": "application/json"},
      body: JSON.stringify({name, music})});
    status.textContent = (await r.json()).reply;
  } catch (e) { status.textContent = "error: " + e; }
}
const vol = document.getElementById("vol"), volnum = document.getElementById("volnum");
fetch("volume").then(r => r.json()).then(j => { vol.value = j.volume; volnum.textContent = j.volume; });
vol.oninput = () => { volnum.textContent = vol.value; };
vol.onchange = async () => {
  try {
    const r = await fetch("volume", {method: "POST", headers: {"Content-Type": "application/json"},
      body: JSON.stringify({volume: Number(vol.value)})});
    status.textContent = (await r.json()).reply;
  } catch (e) { status.textContent = "error: " + e; }
};
fetch("motions").then(r => r.json()).then(j => {
  const box = document.getElementById("motions");
  box.textContent = j.error || "";
  withMusic = j.music || [];
  for (const name of j.motions || []) {
    const b = document.createElement("button");
    b.textContent = "Play " + name + (withMusic.includes(name) ? "" : " (no music)");
    b.onclick = () => play(name);
    box.appendChild(b);
  }
}).catch(e => { status.textContent = "error: " + e; });
</script></body></html>
"""


class SonicDancePage(Module):
    """Serves the dance page: pick a motion, press Play."""

    config: SonicDancePageConfig
    _player: MotionListSpec
    _mcp: McpUrlSpec
    _server: ThreadingHTTPServer | None = None

    @rpc
    def start(self) -> None:
        super().start()
        page = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self) -> None:
                if self.path == "/":
                    self._send(200, PAGE.encode(), "text/html; charset=utf-8")
                elif self.path == "/motions":
                    try:
                        self._json(
                            {
                                "motions": page._player.list_motions(),
                                "music": page._player.list_music(),
                            }
                        )
                    except Exception as exc:
                        self._json({"error": f"cannot list motions: {exc}"})
                elif self.path == "/volume":
                    try:
                        self._json({"volume": page._player.get_music_volume()})
                    except Exception as exc:
                        self._json({"error": f"cannot read the volume: {exc}"})
                else:
                    self._send(404, b"not found", "text/plain")

            def do_POST(self) -> None:
                if self.path == "/volume":
                    self._volume()
                    return
                if self.path != "/play":
                    self._send(404, b"not found", "text/plain")
                    return
                try:
                    body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
                    name, music = body["name"], body.get("music", True)
                    if not isinstance(name, str) or not isinstance(music, bool):
                        raise ValueError("name must be a string and music a boolean")
                except (ValueError, KeyError, TypeError) as exc:
                    self._json({"reply": f"Bad request: {exc}"}, 400)
                    return
                logger.info(
                    "Dance page: play", motion=name, music=music, client=self.client_address[0]
                )
                try:
                    adapter = McpAdapter(page._mcp.mcp_url(), timeout=_PLAY_TIMEOUT_S)
                    reply = adapter.call_tool_text("play_motion", {"name": name, "music": music})
                except Exception as exc:
                    reply = f"Error: {exc}"
                logger.info("Dance page: reply", motion=name, reply=reply)
                self._json({"reply": reply})

            def _volume(self) -> None:
                try:
                    body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
                    volume = body["volume"]
                    if isinstance(volume, bool) or not isinstance(volume, int):
                        raise ValueError("volume must be a whole number")
                except (ValueError, KeyError, TypeError) as exc:
                    self._json({"reply": f"Bad request: {exc}"}, 400)
                    return
                logger.info("Dance page: volume", volume=volume, client=self.client_address[0])
                try:
                    reply = page._player.set_music_volume(volume)
                except Exception as exc:
                    reply = f"Error: {exc}"
                self._json({"reply": reply})

            def _json(self, obj: dict[str, Any], code: int = 200) -> None:
                self._send(code, json.dumps(obj).encode(), "application/json")

            def _send(self, code: int, data: bytes, kind: str) -> None:
                self.send_response(code)
                self.send_header("Content-Type", kind)
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def log_message(self, format: str, *args: Any) -> None:
                pass  # play requests are logged above; page loads need no log line

        self._server = ThreadingHTTPServer((self.config.host, self.config.port), Handler)
        self._server.daemon_threads = True
        threading.Thread(target=self._server.serve_forever, name="dance-page", daemon=True).start()
        logger.info("Dance page serving", host=self.config.host, port=self.config.port)

    @rpc
    def stop(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        super().stop()
