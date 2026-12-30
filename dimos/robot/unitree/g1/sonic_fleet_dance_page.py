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

"""The fleet dance page on the workstation (fleet motion design 6.12).

GET / is the page, GET /api/fleet the fleet's state (?refresh=1 reads each robot's motion files
first), POST /api/play {"robot": "<id>"|"all", "name", "music", "music_robot"} and POST
/api/stop {"robot": "<id>"|"all"}. Each handler is one call of one SonicMotionFleet method, the
same methods the MCP tools use; the page's script only shows the state and posts. On purpose
there is no engage, disengage or pause here: the person at each robot does those. The page binds
one explicit address, never all interfaces; anyone who can reach it can press Play and Stop.
"""

from __future__ import annotations

from collections.abc import Callable
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
import json
import socket
import threading
from typing import Any, Protocol
from urllib.parse import urlsplit

from pydantic import Field, field_validator

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.spec.utils import Spec
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

FLEET_PAGE_PORT = 7792  # beside the dance page's 7790 and the robots' local control port 7791


class FleetPageSpec(Spec, Protocol):
    def fleet_state(self) -> dict[str, Any]: ...
    def refresh_files(self) -> dict[str, Any]: ...
    def play_one(self, robot: str, name: str, music: bool = True) -> str: ...
    def stop_one(self, robot: str) -> str: ...
    def play_motion_all(self, name: str, music_robot: str = "", music: bool = True) -> str: ...
    def stop_motion_all(self) -> str: ...


class SonicFleetDancePageConfig(ModuleConfig):
    host: str = "127.0.0.1"
    port: int = Field(default=FLEET_PAGE_PORT, ge=1, le=65535)

    @field_validator("host")
    @classmethod
    def _one_address(cls, host: str) -> str:
        # Judge the address the server would bind: "0", "0.0" and "0x0" also mean 0.0.0.0.
        name = host.strip("[]")
        try:
            addresses = {ipaddress.ip_address(a[4][0]) for a in socket.getaddrinfo(name, None)}
        except (socket.gaierror, UnicodeError) as error:
            raise ValueError(f"the fleet page binds one address; {host!r} is not one") from error
        if any(a.is_unspecified for a in addresses):
            raise ValueError(f"the fleet page binds one address, not {host!r} (all interfaces)")
        return host


PAGE = """<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>G1 fleet dance</title>
<style>body{font:17px sans-serif;margin:1.5em}table{border-collapse:collapse;margin:.6em 0}
td,th{padding:.25em .7em;border-bottom:1px solid #ddd;text-align:left}button{font-size:16px}
#stopall{font-size:20px;background:#c22;color:#fff;padding:.3em 1em}.bad{color:#c22}
.stale{color:#999;font-style:italic}body.lost table,body.lost #run{opacity:.35}
#reply{white-space:pre-wrap;margin-top:1em}</style></head>
<body><h1>G1 fleet dance <button id="stopall">Stop all</button></h1>
<div id="lost" class="bad"></div>
<table id="robots"></table><div id="run"></div>
<div>Next run: music from robot <select id="musicrobot"></select>
<label><input type="checkbox" id="music" checked> music</label>
<button id="refresh">Read motion files</button></div>
<table id="motions"></table><div id="reply"></div>
<script>
const $ = id => document.getElementById(id);
let state = null, okAt = 0, cells = {}, robotKey = "", motionKey = "";
function cell(row, text, cls) {
  const td = row.insertCell(); set(td, text, cls); return td;
}
function set(td, text, cls) { td.textContent = text; td.className = cls || ""; }
// body is a function: the music settings are read when the button is pressed.
function button(td, text, body, path) {
  const b = document.createElement("button"); b.textContent = text;
  b.onclick = () => post(path, body()); td.appendChild(b);
}
async function post(path, body) {
  const at = new Date().toLocaleTimeString();
  $("reply").textContent = at + " sent; waiting for the reply...";
  try {
    const r = await fetch(path, {method: "POST", headers: {"Content-Type": "application/json"},
      body: JSON.stringify(body)});
    $("reply").textContent = at + " reply: " + (await r.json()).reply + (path === "api/stop" ?
      "\\nA stop is confirmed when the robot's row shows it leaving or ended." : "");
  } catch (e) { $("reply").textContent = at + " no reply from the workstation (" + e +
    "); nothing is confirmed."; }
  load();
}
function robotRows(ids) {  // built again only when the robots change
  if (ids.join() === robotKey) return; robotKey = ids.join();
  const rt = $("robots"); rt.innerHTML = ""; cells = {};
  for (const id of ids) {
    const row = rt.insertRow(); cell(row, "Robot " + id);
    cells[id] = [0, 1, 2, 3, 4, 5, 6].map(() => cell(row, ""));
    button(cell(row, ""), "Stop " + id, () => ({robot: id}), "api/stop");
  }
  const sel = $("musicrobot"), keep = sel.value; sel.innerHTML = "";
  for (const id of ids) sel.add(new Option(id, id)); if (ids.includes(keep)) sel.value = keep;
}
function showRobot(id, run) {
  const r = state.robots[id], s = r.status || {}, c = cells[id], lost = r.link !== "ok";
  const old = lost ? "stale" : "", age = r.status_age_s;
  set(c[0], (lost ? "last answer: " : "") + (s.state || "?") + (s.name ? " " + s.name : ""), old);
  set(c[1], s.motion_time_s == null ? "" : s.motion_time_s.toFixed(1) + " s", old);
  set(c[2], s.lag_s == null ? "" : "lag " + Math.round(1000 * s.lag_s) + " ms", old);
  set(c[3], lost ? "link lost, last answer " + (age == null ? "never" : age.toFixed(1) + " s ago")
    : "link ok", lost ? "bad" : "");
  set(c[4], lost ? "engaged: unknown" : s.engaged ? "engaged" : "not engaged",
    lost || !s.engaged ? "bad" : "");
  let sync = "";
  if (run && run.phase !== "done" && run.members.includes(id))
    sync = id in run.ended ? "sync run: ended (" + run.ended[id] + ")" :
      lost ? "sync run: its end not seen yet" :
      "sync run" + (run.music && run.music_robot === id ? ", plays the music" : "");
  set(c[5], sync);
  set(c[6], s.detached ? "operator took over" : s.leaving ? "leaving: " + s.leaving : "", old);
}
function motionRows(ids) {  // built again only when the motion files or marks change
  const key = JSON.stringify([ids.map(id => Object.keys(state.robots[id].motions || {}).sort()),
    state.same]);
  if (key === motionKey) return; motionKey = key;
  const mt = $("motions"); mt.innerHTML = "";
  const head = mt.insertRow(); cell(head, "Motion");
  for (const id of ids) cell(head, id); cell(head, "same");
  for (const id of ids) cell(head, "Play " + id); cell(head, "Play all");
  const names = [...new Set(ids.flatMap(id => Object.keys(state.robots[id].motions || {})))].sort();
  for (const name of names) {
    const row = mt.insertRow(); cell(row, name);
    for (const id of ids) cell(row, (state.robots[id].motions || {})[name] ? "yes" : "no");
    const same = state.same[name] || "-"; cell(row, same, same === "no" ? "bad" : "");
    for (const id of ids) {
      const td = cell(row, "");
      if ((state.robots[id].motions || {})[name])
        button(td, "Play", () => ({robot: id, name, music: $("music").checked}), "api/play");
    }
    const td = cell(row, same === "yes" ? "" : "(not the same on all robots)");
    if (same === "yes") button(td, "Play all", () => ({robot: "all", name,
      music: $("music").checked, music_robot: $("musicrobot").value}), "api/play");
  }
}
function render() {
  const ids = Object.keys(state.robots).sort(), run = state.run;
  robotRows(ids); for (const id of ids) showRobot(id, run);
  $("run").textContent = run ? "Sync run " + run.run_id.slice(0, 8) + " " + run.name + " (" +
    (run.music ? "music from robot " + run.music_robot : "no music") + "): " + run.phase +
    (run.drift_s == null ? "" : ", drift " + Math.round(1000 * run.drift_s) + " ms") +
    (run.mark ? " (" + run.mark + ")" : "") + (run.why ? ", " + run.why : "") +
    (run.alarm ? ", ALARM: " + run.alarm : "") : "";
  $("run").className = run && run.alarm ? "bad" : "";
  motionRows(ids);
}
async function load(refresh) {
  try {
    const r = await fetch("api/fleet" + (refresh ? "?refresh=1" : "")), body = await r.json();
    if (!r.ok) throw new Error(body.error || "HTTP " + r.status);
    state = body; okAt = Date.now(); render();
    document.body.classList.remove("lost"); $("lost").textContent = "";
  } catch (e) {
    document.body.classList.add("lost");
    $("lost").textContent = "The page lost the workstation" + (okAt ? ", last answer " +
      ((Date.now() - okAt) / 1000).toFixed(1) + " s ago" : "") + " (" + e +
      "). The tables below are old.";
  }
}
$("stopall").onclick = () => post("api/stop", {robot: "all"});
$("refresh").onclick = () => load(true);
load(true); setInterval(load, 500);
</script></body></html>
"""


class SonicFleetDancePage(Module):
    """Serves the fleet dance page; every action is one SonicMotionFleet call."""

    config: SonicFleetDancePageConfig
    _fleet: FleetPageSpec
    _server: ThreadingHTTPServer | None = None

    @rpc
    def start(self) -> None:
        super().start()
        fleet = self._fleet

        def play(body: dict[str, Any]) -> str:
            robot, name, music = body["robot"], body["name"], body.get("music", True)
            if not (isinstance(robot, str) and isinstance(name, str) and isinstance(music, bool)):
                raise ValueError("robot and name must be strings, music a boolean")
            if robot == "all":
                music_robot = body.get("music_robot", "")
                if not isinstance(music_robot, str):
                    raise ValueError("music_robot must be a string")
                return fleet.play_motion_all(name, music_robot, music)
            return fleet.play_one(robot, name, music)

        def stop(body: dict[str, Any]) -> str:
            robot = body["robot"]
            if not isinstance(robot, str):
                raise ValueError("robot must be a string")
            return fleet.stop_motion_all() if robot == "all" else fleet.stop_one(robot)

        actions: dict[str, Callable[[dict[str, Any]], str]] = {"/api/play": play, "/api/stop": stop}

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self) -> None:
                url = urlsplit(self.path)
                if url.path == "/":
                    self._send(200, PAGE.encode(), "text/html; charset=utf-8")
                elif url.path == "/api/fleet":
                    try:
                        refresh = url.query == "refresh=1"
                        self._json(fleet.refresh_files() if refresh else fleet.fleet_state())
                    except Exception as exc:
                        self._json({"error": f"the fleet module does not answer: {exc}"}, 503)
                else:
                    self._send(404, b"not found", "text/plain")

            def do_POST(self) -> None:
                action = actions.get(self.path)
                if action is None:
                    self._send(404, b"not found", "text/plain")
                    return
                try:
                    body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
                    if not isinstance(body, dict):
                        raise ValueError("the body must be a JSON object")
                    logger.info(
                        "Fleet page", action=self.path, body=body, client=self.client_address[0]
                    )
                    reply = action(body)
                except (ValueError, KeyError, TypeError) as exc:
                    self._json({"reply": f"Bad request: {exc}"}, 400)
                    return
                except Exception as exc:
                    reply = f"Error: {exc}"
                logger.info("Fleet page: reply", action=self.path, reply=reply)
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
                pass  # actions are logged above; page loads and polls need no log line

        self._server = ThreadingHTTPServer((self.config.host, self.config.port), Handler)
        self._server.daemon_threads = True
        threading.Thread(target=self._server.serve_forever, name="fleet-page", daemon=True).start()
        logger.info("Fleet dance page serving", host=self.config.host, port=self.config.port)

    @rpc
    def stop(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        super().stop()
