################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import asyncio
import os
import socket

import pytest

from oasis_drivers.serial.inherited import Transport
from oasis_drivers.serial.inherited import inherited_tty


def test_no_open_on_missing_or_foreign_activation(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    for pid in ("", str(os.getpid() + 1)):
        monkeypatch.setenv("LISTEN_PID", pid)
        monkeypatch.setenv("LISTEN_FDS", "1")
        monkeypatch.setenv("LISTEN_FDNAMES", "uno")
        with pytest.raises(RuntimeError, match="Refusing"):
            inherited_tty("not-a-device")


def test_serial_stream_does_not_close_or_replay() -> None:
    async def check() -> None:
        a, b = socket.socketpair()
        with a, b:
            wire: Transport = Transport(a.fileno())
            a.setblocking(False)
            await wire.write([4, 3, 5, 0, 0])
            assert b.recv(8) == bytes([4, 3, 5, 0, 0])
            b.sendall(bytes([2, 6]))
            assert await wire.read() == 2
            asyncio.get_running_loop().call_later(0.01, b.sendall, b"\x01")
            assert await asyncio.wait_for(wire.read(2), 1) == [6, 1]
            b.sendall(bytes([2, 6, 1]) * 250)
            for _ in range(250):
                assert await wire.read() == 2
                assert await wire.read(2) == [6, 1]
            b.sendall(bytes([2, 6, 1]))
            assert await wire.read() == 2
            await wire.close()
            with pytest.raises(ValueError):
                await wire.read(2)
            with pytest.raises(OSError):
                await wire.write([1, 6])
            b.setblocking(False)
            with pytest.raises(BlockingIOError):
                b.recv(8)

    asyncio.run(check())


@pytest.mark.parametrize("traction", [False, True])
def test_retained_board_drains_old_scans_without_restarting_them(
    traction: bool,
) -> None:
    async def check() -> None:
        a, b = socket.socketpair()
        with a, b:
            a.setblocking(False)
            b.setblocking(False)
            loop: asyncio.AbstractEventLoop = asyncio.get_running_loop()

            async def expect(data: bytes) -> None:
                buf: bytearray = bytearray()
                while len(buf) < len(data):
                    buf += await loop.sock_recv(b, len(data) - len(buf))
                assert buf == data

            async def board() -> None:
                await expect(bytes(256) + bytes([1, 15]))
                await loop.sock_sendall(b, bytes(4196))
                await expect(bytes([1, 6]))
                await loop.sock_sendall(b, bytes([2, 6, 1]))
                await expect(bytes([1, 66]))
                await loop.sock_sendall(b, bytes([5, 25, 0, 1, 2, 3]))
                await expect(bytes([4, 3, 5, 0, 0, 1, 5] if traction else [1, 5]))
                await loop.sock_sendall(b, bytes([4, 5, 5, 0, 0]))

            result, _ = await asyncio.gather(
                Transport(a.fileno()).handshake(1, traction=traction), board()
            )
            assert result == 0x010203

    asyncio.run(asyncio.wait_for(check(), 5))
