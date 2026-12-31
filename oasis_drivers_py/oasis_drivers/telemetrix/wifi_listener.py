################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

"""Accept an outbound Telemetrix connection from a provisioned Wi-Fi board."""

import asyncio
import errno
import hmac
import queue
import secrets
import socket
import time
from pathlib import Path


class WifiStream:
    """Provide the byte and exact-length reads expected by TelemetrixAIO."""

    def __init__(self, connection: socket.socket) -> None:
        self._connection: socket.socket = connection
        self.peer: str = str(connection.getpeername()[0])

    async def read(self, size: int = 1) -> int | list[int]:
        data: bytearray = bytearray()
        while len(data) < size:
            chunk: bytes = await asyncio.get_running_loop().sock_recv(
                self._connection, size - len(data)
            )
            if not chunk:
                raise ConnectionError("Telemetrix Wi-Fi connection closed")
            data.extend(chunk)
        return data[0] if size == 1 else list(data)

    async def write(self, data: bytes) -> None:
        await asyncio.get_running_loop().sock_sendall(self._connection, data)

    async def reset_input_buffer(self) -> None:
        # TelemetrixAIO calls this immediately before closing the stream
        pass

    async def close(self) -> None:
        self._connection.close()


class WifiListener:
    """Poll from the ROS timer and hand verified connections to the bridge loop."""

    def __init__(self, address: str, port: int, key: bytes) -> None:
        if len(key) != 32:
            raise ValueError("Expected a 32-byte Telemetrix pairing key")
        self._key: bytes = key
        self._address: tuple[str, int] = (address, port)
        self._retry: float = 0
        self._server: socket.socket | None = self._listen()
        self._candidate: socket.socket | None = None
        self._deadline: float = 0
        self._expected: bytes = b""
        self._reply: bytearray = bytearray()
        self._ready: queue.Queue[socket.socket] = queue.Queue(maxsize=1)

    def _listen(self) -> socket.socket | None:
        # The driver service can start before DHCP finishes
        try:
            server: socket.socket = socket.create_server(self._address, backlog=1)
        except OSError as exc:
            if exc.errno != errno.EADDRNOTAVAIL:
                raise
            self._retry = time.monotonic() + 5
            return None
        server.setblocking(False)
        return server

    @classmethod
    def configured(cls, port: int) -> "WifiListener":
        path: Path = Path.home() / ".config" / "oasis" / f"telemetrix-{port}.key"
        config: bytes = path.read_bytes()
        return cls(socket.inet_ntoa(config[:4]), port, config[4:])

    def poll(self) -> bool:
        """Authenticate one candidate without blocking USB or the ping timer."""
        if self._server is None:
            if time.monotonic() < self._retry:
                return False
            self._server = self._listen()
            if self._server is None:
                return False
        if not self._ready.empty():
            return True
        try:
            if self._candidate is None:
                self._candidate, _ = self._server.accept()
                self._candidate.setblocking(False)
                self._candidate.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                nonce: bytes = secrets.token_bytes(32)
                self._expected = hmac.digest(self._key, nonce, "sha256")
                self._reply.clear()
                self._deadline = time.monotonic() + 2.0
                self._candidate.sendall(nonce)
            if time.monotonic() < self._deadline:
                chunk: bytes = self._candidate.recv(
                    len(self._expected) - len(self._reply)
                )
                if chunk:
                    self._reply.extend(chunk)
                    if len(self._reply) < len(self._expected):
                        return False
                    if hmac.compare_digest(self._reply, self._expected):
                        self._ready.put_nowait(self._candidate)
                        self._candidate = None
                        return True
        except BlockingIOError:
            return False
        except OSError:
            pass
        if self._candidate is not None:
            self._candidate.close()
            self._candidate = None
        return False

    def take(self) -> WifiStream | None:
        try:
            return WifiStream(self._ready.get_nowait())
        except queue.Empty:
            return None

    def close(self) -> None:
        if self._server is not None:
            self._server.close()
        if self._candidate is not None:
            self._candidate.close()
        try:
            self._ready.get_nowait().close()
        except queue.Empty:
            pass
