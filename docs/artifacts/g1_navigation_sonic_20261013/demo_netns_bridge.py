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

"""Carry loopback TCP ports out of a network namespace through Unix sockets.

Unix socket files cross network namespaces, so a process outside the simulator's
namespace (with a route to a real LLM) can reach its router and MCP server.

    inside  (under nsenter --net): demo_netns_bridge.py inside  <dir> <port>...
        <dir>/<port>.sock -> 127.0.0.1:<port> in the namespace
    outside:                       demo_netns_bridge.py outside <dir> <port>...
        127.0.0.1:<port> here -> <dir>/<port>.sock
"""

from collections.abc import Callable
from pathlib import Path
import socket
import sys
import threading


def pump(src: socket.socket, dst: socket.socket) -> None:
    try:
        while data := src.recv(65536):
            dst.sendall(data)
    except OSError:
        pass
    finally:
        for s in (src, dst):
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass


def serve(listener: socket.socket, connect: Callable[[], socket.socket]) -> None:
    while True:
        client, _ = listener.accept()
        try:
            upstream = connect()
        except OSError:
            client.close()
            continue
        for a, b in ((client, upstream), (upstream, client)):
            threading.Thread(target=pump, args=(a, b), daemon=True).start()


def unix_to_tcp(path: Path, port: int) -> None:
    path.unlink(missing_ok=True)
    listener = socket.socket(socket.AF_UNIX)
    listener.bind(str(path))
    listener.listen(64)
    serve(listener, lambda: socket.create_connection(("127.0.0.1", port)))


def tcp_to_unix(port: int, path: Path) -> None:
    listener = socket.create_server(("127.0.0.1", port))

    def connect() -> socket.socket:
        s = socket.socket(socket.AF_UNIX)
        s.connect(str(path))
        return s

    serve(listener, connect)


def main() -> None:
    side, directory, *ports = sys.argv[1:]
    assert side in ("inside", "outside") and ports, __doc__
    for port in map(int, ports):
        path = Path(directory) / f"{port}.sock"
        args = (path, port) if side == "inside" else (port, path)
        target = unix_to_tcp if side == "inside" else tcp_to_unix
        threading.Thread(target=target, args=args, daemon=True).start()
    print(f"bridge {side} ready: {' '.join(ports)}", flush=True)
    threading.Event().wait()


if __name__ == "__main__":
    main()
