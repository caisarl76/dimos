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

"""The link between a robot's show console and its motion player (two-robot sync dance).

The show console (sonic_show.py --sync) keeps one connection to 127.0.0.1:<show_port> of the player.
The connection is the console's ownership of the robot: it asks "use" before it starts anything (a
line, a dance, a walk) and "waiting" when all of that has ended. The player takes a synchronized
run only while the connection is alive and waiting, and gives "use" only while no such run is
prepared or plays; both are decided under the player's lifecycle lock, so they never both pass.

A console that dies closes its connection. The process that plays a voice line inherits it
(ShowClient.held), so after the console's death the robot stays in use until the line has ended.

Requests and replies are one line each: "use" or "waiting"; "ok" or "no <why>".
"""

from __future__ import annotations

from collections.abc import Callable, Iterator
import contextlib
import math
import os
import select
import socket
import socketserver
import threading
import time

HOST = "127.0.0.1"
SHOW_PORT = 7794
USE, WAITING = "use", "waiting"
CLOSED = "the link is closed"
REPLY_TIMEOUT_S = 2.0  # the player answers within its 0.5 s wait for the lifecycle lock
_POLL_S = 0.2


def _alive(sock: socket.socket) -> bool:
    """The other end still holds the connection (asked now, without reading anything)."""
    try:
        poll = select.poll()  # first: recv on a socket with a timeout would wait for data
        poll.register(sock, select.POLLIN)
        if not poll.poll(0):
            return True
        return sock.recv(1, socket.MSG_PEEK | socket.MSG_DONTWAIT) != b""
    except BlockingIOError:  # another thread has read it
        return True
    except (OSError, ValueError):
        return False


class Link:
    """One console's connection, as the player sees it."""

    def __init__(self, sock: socket.socket) -> None:
        self.sock = sock
        self.state = ""  # "", USE or WAITING; set only by ShowServer.decide under the lifecycle

    def alive(self) -> bool:
        return _alive(self.sock)


class ShowServer:
    """The player's end: one connection at a time. `decide(link, want)` sets link.state and
    returns None, or returns why not."""

    def __init__(self, port: int, decide: Callable[[Link, str], str | None]) -> None:
        self._lock = threading.Lock()  # a leaf: the current link and the closing
        self._link: Link | None = None  # the console whose requests count
        self._links: set[Link] = set()  # every open connection
        self._closed = False
        outer = self

        class Handler(socketserver.StreamRequestHandler):
            def handle(self) -> None:
                link = Link(self.connection)
                if not outer._open(link):
                    return
                try:
                    while want := self.rfile.readline(32).decode(errors="replace").strip():
                        if want not in (USE, WAITING):
                            why: str | None = "unknown request"
                        elif not outer._take(link):
                            why = "another show console (or its voice line) is connected"
                        else:
                            why = decide(link, want)
                        self.wfile.write(b"ok\n" if why is None else f"no {why}\n".encode())
                finally:
                    outer._gone(link)

        class Server(socketserver.ThreadingTCPServer):
            allow_reuse_address = True
            daemon_threads = True

            def handle_error(self, request: object, client_address: object) -> None:
                pass  # the console went away in the middle of a reply

        self._server = Server((HOST, port), Handler)
        self._thread = threading.Thread(
            target=self._server.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True
        )
        self._thread.start()

    def _open(self, link: Link) -> bool:
        with self._lock:
            if not self._closed:
                self._links.add(link)
            return not self._closed

    def _gone(self, link: Link) -> None:
        with self._lock:
            self._links.discard(link)
            if self._link is link:
                self._link = None

    def _take(self, link: Link) -> bool:
        """`link` is the console: it is already, or no other one is alive."""
        with self._lock:
            if self._link is not link and self._link is not None and self._link.alive():
                return False
            self._link = link
            return True

    def current(self) -> Link | None:
        """The connected console, if its connection is alive now."""
        with self._lock:
            link = self._link
        return link if link is not None and link.alive() else None

    def close(self) -> None:
        """Close the connections first, so the console knows at once; then the listener."""
        with self._lock:
            self._closed = True
            links = list(self._links)
        for link in links:
            with contextlib.suppress(OSError):
                link.sock.shutdown(socket.SHUT_RDWR)
        self._server.shutdown()
        self._server.server_close()
        self._thread.join(timeout=2.0)


class ShowClient:
    """The console's end. The parts of the console that use the robot (the loop, a voice line, a
    walk) `claim` it under a name and `free` it; while nobody does, a thread asks "waiting" until
    the player agrees. One lock orders the requests, so a late "waiting" never follows a "use"."""

    def __init__(
        self,
        port: int = SHOW_PORT,
        say: Callable[[str], None] = print,
        on_lost: Callable[[], None] = lambda: None,
        reply_timeout_s: float = REPLY_TIMEOUT_S,
    ) -> None:
        self.port, self.say, self.on_lost = port, say, on_lost
        self.reply_timeout_s = reply_timeout_s
        self.state = ""  # "": no link, or not yet waiting since it was made
        # When the player confirmed the current link (monotonic; inf: not confirmed). A key that
        # arrived before it was typed before the confirmation and starts nothing.
        self.ready_at = math.inf
        self._users: set[str] = set()
        self._sock: socket.socket | None = None
        self._lock = threading.Lock()
        self._said = ""
        self._lost = False  # a confirmed link went away; on_lost has not been told yet
        self._halt = threading.Event()
        self._thread = threading.Thread(target=self._follow, name="show-link", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def close(self) -> None:
        self._halt.set()
        if self._thread.ident is not None:  # started
            self._thread.join(timeout=2 * self.reply_timeout_s)
        with self._lock:
            self._drop()

    def claim(self, who: str) -> str | None:
        """Before `who` starts anything: None when the robot is this console's, else why not. It
        waits for the player's answer: never call it on the thread that reads the keys."""
        with self._lock:
            if self._sock is not None and not _alive(self._sock):
                self._drop()
            if not self.state:
                return "the player has not confirmed this console as waiting yet"
            if self.state != USE:
                why = self._ask(USE)
                if why is not None:
                    return why
            self._users.add(who)
            return None

    def add(self, who: str) -> None:
        """A part started by one that holds a claim (the voice line of a running act)."""
        with self._lock:
            self._users.add(who)

    def free(self, who: str) -> None:
        with self._lock:
            self._users.discard(who)

    @contextlib.contextmanager
    def held(self) -> Iterator[int | None]:
        """The connection's descriptor for a child process (pass_fds): a copy, so the connection
        lives as long as the child, whatever happens to this process. None: the robot is not
        this console's now, start nothing."""
        with self._lock:
            mine = self._owned()
            fd = os.dup(self._sock.fileno()) if mine and self._sock is not None else None
        try:
            yield fd
        finally:
            if fd is not None:
                os.close(fd)

    def owned(self) -> bool:
        """The robot is this console's now, on a live connection: a motion may start."""
        with self._lock:
            return self._owned()

    def _owned(self) -> bool:
        return self.state == USE and self._sock is not None and _alive(self._sock)

    def _follow(self) -> None:
        while not self._halt.is_set():
            with self._lock:
                if self._sock is not None and not _alive(self._sock):
                    self._drop()
                # A loss (seen here, by a claim or by a failed request) is told before the next
                # connection: no claim can succeed before that, so the notice never meets a
                # newer walk.
                lost, self._lost = self._lost, False
                if not lost:
                    if self._sock is None:
                        self._connect()
                    if self._sock is not None and not self._users and self.state != WAITING:
                        why = self._ask(WAITING)
                        if not self._lost:  # else told first, next round
                            self._note(why)
            if lost:
                # First, before any output. No lock held: it may wait for a start in flight.
                try:
                    self.on_lost()
                except Exception as exc:
                    self._say(f"the link's lost hook failed: {exc!r}")
                self._say("the link to the player was lost; connecting again")
            self._halt.wait(_POLL_S)

    def _say(self, text: str) -> None:
        """Output never stops the link's thread (a closed terminal raises BrokenPipeError)."""
        with contextlib.suppress(Exception):
            self.say(text)

    def _note(self, why: str | None) -> None:
        """Say each new answer to "waiting" once."""
        said = "waiting" if why is None else why
        if said != self._said:
            self._said = said
            self._say(
                "READY for the two-robot dance: nothing runs here; s goes on with the show"
                if why is None
                else f"not ready for the two-robot dance yet: {why}"
            )

    def _connect(self) -> None:
        try:
            self._sock = socket.create_connection((HOST, self.port), timeout=self.reply_timeout_s)
        except OSError as exc:
            self._note(f"no player at {HOST}:{self.port} ({type(exc).__name__})")

    def _ask(self, want: str) -> str | None:
        """Hold _lock. One request and its reply. No reply in time closes the connection: what the
        player still does with the request then counts for nothing there."""
        assert self._sock is not None
        try:
            self._sock.sendall(f"{want}\n".encode())
            reply = b""
            while not reply.endswith(b"\n"):
                part = self._sock.recv(256)
                if not part:
                    raise ConnectionError(reply.decode(errors="replace").strip() or CLOSED)
                reply += part
        except OSError as exc:
            self._drop()
            return f"{exc}" if isinstance(exc, ConnectionError) else "the player did not answer"
        text = reply.decode(errors="replace").strip()
        if text == "ok":
            if not self.state:
                self.ready_at = time.monotonic()
            self.state = want
            if want == USE:
                self._said = ""  # the next "waiting" is news again
            return None
        return text.removeprefix("no ")

    def _drop(self) -> None:
        """Hold _lock. Close this process's end only: no shutdown(), which would also cut the
        copy that a voice line still holds."""
        if self.state:
            self._lost, self._said, self.state = True, "", ""
        self.ready_at = math.inf
        if self._sock is not None:
            self._sock.close()
            self._sock = None
