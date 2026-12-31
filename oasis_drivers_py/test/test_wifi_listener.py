################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

import asyncio
import errno
import hmac
import select
import socket
import threading
import time
from unittest.mock import AsyncMock
from unittest.mock import Mock
from unittest.mock import patch

import pytest

from oasis_drivers.telemetrix.telemetrix_bridge import TelemetrixBridge
from oasis_drivers.telemetrix.wifi_listener import WifiListener
from oasis_drivers.telemetrix.wifi_listener import WifiStream


def test_only_paired_wifi_can_replace_usb() -> None:
    key: bytes = bytes(range(32))
    listener: WifiListener = WifiListener("127.0.0.1", 0, key)
    assert listener._server is not None
    address: tuple[str, int] = listener._server.getsockname()
    try:
        assert listener.take() is None
        with socket.create_connection(address, timeout=1) as rejected:
            nonce: bytes = _challenge(listener, rejected)
            rejected.sendall(bytes(32))
            assert not listener.poll()
        assert listener.take() is None

        with socket.create_connection(address, timeout=1) as board:
            challenge: bytes = _challenge(listener, board)
            assert challenge != nonce
            digest: bytes = hmac.digest(key, challenge, "sha256")
            board.sendall(digest[:4])
            assert not listener.poll()
            board.sendall(digest[4:])
            deadline: float = time.monotonic() + 1
            while not listener.poll():
                assert time.monotonic() < deadline
                time.sleep(0.005)
            stream: WifiStream | None = listener.take()
            assert stream is not None
            assert listener.take() is None
            asyncio.run(_exchange(stream, board))
    finally:
        listener.close()


def _challenge(listener: WifiListener, peer: socket.socket) -> bytes:
    deadline: float = time.monotonic() + 1
    while not select.select([peer], [], [], 0.005)[0]:
        assert time.monotonic() < deadline
        assert not listener.poll()
    return peer.recv(32, socket.MSG_WAITALL)


async def _exchange(stream: WifiStream, board: socket.socket) -> None:
    try:
        await stream.write(bytes([1, 6]))
        assert board.recv(2, socket.MSG_WAITALL) == bytes([1, 6])
        board.sendall(bytes([2, 6]))
        assert await stream.read() == 2
        asyncio.get_running_loop().call_later(0.01, board.sendall, bytes([1]))
        assert await asyncio.wait_for(stream.read(2), 1) == [6, 1]
        board.shutdown(socket.SHUT_WR)
        with pytest.raises(ConnectionError):
            await stream.read()
    finally:
        await stream.close()


def test_listener_recovers_when_dhcp_finishes() -> None:
    with patch(
        "socket.create_server", side_effect=OSError(errno.EADDRNOTAVAIL, "not bound")
    ):
        listener: WifiListener = WifiListener("127.0.0.1", 0, bytes(32))
        assert listener._server is None
        assert not listener.poll()
    try:
        with patch("time.monotonic", return_value=listener._retry + 1):
            assert not listener.poll()
        assert listener._server is not None
    finally:
        listener.close()


@pytest.mark.parametrize(
    "wifi,miss_first", [(False, True), (True, False), (True, True)]
)
def test_uptime_retries_once_only_on_wifi(wifi: bool, miss_first: bool) -> None:
    async def check() -> None:
        bridge: TelemetrixBridge = TelemetrixBridge.__new__(TelemetrixBridge)
        bridge._loop = asyncio.get_running_loop()
        bridge._wifi = Mock(spec=WifiListener)
        bridge._uptime_lock = threading.Lock()
        bridge._uptime_waiter = None
        board: Mock = Mock()
        board.serial_port = Mock(spec=WifiStream) if wifi else object()
        bridge._board = board

        async def send(command: list[int]) -> None:
            assert command == [66]
            if not miss_first or board._send_command.await_count == 2:
                await bridge._on_uptime_report([0, 0, 0, 42])

        board._send_command = AsyncMock(side_effect=send)
        with patch.object(TelemetrixBridge, "WIFI_UPTIME_RETRY_S", 0.01):
            reply = bridge.request_uptime()
            await asyncio.sleep(0.06)
            assert board._send_command.await_count == (2 if wifi and miss_first else 1)
            if wifi:
                assert reply.result(timeout=0) == 42
            else:
                assert not reply.done()
                reply.cancel()

    asyncio.run(check())
