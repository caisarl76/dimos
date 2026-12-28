# Copyright 2025-2026 Dimensional Inc.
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

from pathlib import Path
import shutil
import socket
import subprocess
import sys
import tempfile
import threading

import pytest

BRIDGE = Path(__file__).resolve().parent / "demo_netns_bridge.py"

# Replies "<name>:<request>" only after the client half-closes: a bridge that drops the
# reply direction on the first EOF loses it.
SERVER = """
import socket, sys, threading
def serve(name, port):
    listener = socket.create_server(("127.0.0.1", port))
    while True:
        conn, _ = listener.accept()
        data = b""
        while chunk := conn.recv(4096):
            data += chunk
        conn.sendall(name.encode() + b":" + data)
        conn.close()
"""


def start(cmd: list[str], procs: list[subprocess.Popen[str]]) -> list[int]:
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True)
    procs.append(proc)
    line = proc.stdout.readline() if proc.stdout else ""
    assert line, f"{cmd[-4:]} printed no port line"
    return [int(p) for p in line.split()]


def ask(port: int) -> bytes:
    with socket.create_connection(("127.0.0.1", port), timeout=5.0) as s:
        s.sendall(b"req")
        s.shutdown(socket.SHUT_WR)
        reply = b""
        while chunk := s.recv(4096):
            reply += chunk
    return reply


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def run(directory: str, inside: list[str], port: int) -> bytes:
    procs: list[subprocess.Popen[str]] = []
    try:
        assert start([*inside, "inside", directory, str(port)], procs) == [port]
        (here,) = start([sys.executable, str(BRIDGE), "outside", directory, str(port)], procs)
        assert here != port  # a free host port, never the one the simulator uses
        return ask(here)
    finally:
        for proc in procs:
            proc.kill()
            proc.wait()
            if proc.stdout:
                proc.stdout.close()


def test_bridge_carries_a_reply_after_the_client_half_closes() -> None:
    port = free_port()
    server = SERVER + f"threading.Thread(target=serve, args=('sim', {port}), daemon=True).start()\n"
    inside = [
        sys.executable,
        "-c",
        server + f"sys.argv = ['b', *sys.argv[1:]]\nexec(open({str(BRIDGE)!r}).read())",
    ]
    with tempfile.TemporaryDirectory(dir="/tmp") as directory:
        assert run(directory, inside, port) == b"sim:req"


@pytest.mark.skipif(not shutil.which("unshare"), reason="needs unshare")
def test_agent_reaches_the_simulator_not_another_run_on_the_same_port() -> None:
    other = socket.create_server(("127.0.0.1", 0))  # another run's MCP on this host
    port = int(other.getsockname()[1])

    def other_run() -> None:
        while True:
            conn, _ = other.accept()
            conn.sendall(b"other")
            conn.close()

    threading.Thread(target=other_run, daemon=True).start()
    if subprocess.run(["unshare", "-rn", "true"], check=False).returncode:
        pytest.skip("user and network namespaces are not allowed here")
    # The simulator's MCP on the same port number, inside its own namespace.
    script = (
        SERVER
        + f"threading.Thread(target=serve, args=('sim', {port}), daemon=True).start()\n"
        + f"sys.argv = ['b', *sys.argv[1:]]\nexec(open({str(BRIDGE)!r}).read())"
    )
    up = 'ip link set lo up && exec "$0" -c "$@"'  # "$@" = script, then the bridge args
    inside = ["unshare", "-rn", "sh", "-c", up, sys.executable, script]
    with tempfile.TemporaryDirectory(dir="/tmp") as directory:
        assert run(directory, inside, port) == b"sim:req"
    other.close()
