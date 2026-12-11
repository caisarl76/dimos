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
        127.0.0.1:<free port> here -> <dir>/<port>.sock

Every listener is bound before the one stdout line: the bound ports in argument order
(outside: free ports the OS picked, never a port another run holds). A bind error exits.
"""

from collections.abc import Callable
from functools import partial
from pathlib import Path
import socket
import sys
import threading


def pump(src: socket.socket, dst: socket.socket) -> None:
    try:
        while data := src.recv(65536):
            dst.sendall(data)
        dst.shutdown(socket.SHUT_WR)  # EOF one way; the other way still carries the reply
    except OSError:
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


def unix_connect(path: Path) -> socket.socket:
    s = socket.socket(socket.AF_UNIX)
    s.connect(str(path))
    return s


def main() -> None:
    side, directory, *ports = sys.argv[1:]
    assert side in ("inside", "outside") and ports, __doc__
    bound = []
    for port in map(int, ports):
        path = Path(directory) / f"{port}.sock"
        if side == "inside":
            path.unlink(missing_ok=True)
            listener = socket.socket(socket.AF_UNIX)
            listener.bind(str(path))
            listener.listen(64)
            connect = partial(socket.create_connection, ("127.0.0.1", port))
            bound.append(port)
        else:
            listener = socket.create_server(("127.0.0.1", 0))
            connect = partial(unix_connect, path)
            bound.append(listener.getsockname()[1])
        threading.Thread(target=serve, args=(listener, connect), daemon=True).start()
    print(*bound, flush=True)
    threading.Event().wait()


if __name__ == "__main__":
    main()
