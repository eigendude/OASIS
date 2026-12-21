################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""A single, already configured Uno tty retained by the systemd fd store."""

import asyncio
import os
import select
import termios
import time
from typing import Sequence

from telemetrix_aio import telemetrix_aio

from oasis_drivers.telemetrix.motor_window import MotorPermit
from oasis_drivers.telemetrix.motor_window import motor_permit


def inherited_tty(port: str) -> int:
    """Accept only the named, nonblocking fd for this physical board."""
    fd: int = 3
    if (
        os.environ.get("LISTEN_PID") != str(os.getpid())
        or os.environ.get("LISTEN_FDS") != "1"
        or os.environ.get("LISTEN_FDNAMES") != "uno"
        or not os.path.samestat(os.fstat(fd), os.stat(port))
        or not os.path.samestat(os.fstat(fd), os.stat(os.environ["OASIS_UNO"]))
        or os.get_blocking(fd)
        or termios.tcgetattr(fd)[4:6] != [termios.B115200] * 2
    ):
        raise RuntimeError("Missing retained Uno. Refusing serial open")
    os.set_inheritable(fd, False)
    return fd


class Transport:
    """Telemetrix's async serial interface, without open or line control."""

    def __init__(self, fd: int) -> None:
        self.fd: int = fd
        self.buffer: bytearray = bytearray()

    async def write(self, data: Sequence[int]) -> int:
        frame: bytes = bytes(data)
        permit: MotorPermit | None = motor_permit.get()
        written: int = 0
        limit: float = time.monotonic() + 0.05
        while written < len(frame):
            try:
                if written or permit is None:
                    size: int = os.write(self.fd, frame[written:])
                else:
                    # No queue or await between the last check and submission.
                    # After the first byte, finish even a withdrawn frame.
                    with permit.fence.lock:
                        if not permit.current():
                            return 0
                        size = os.write(self.fd, frame)
                if not size:
                    raise OSError("short serial frame")
                written += size
            except (BlockingIOError, InterruptedError):
                remaining: float = limit - time.monotonic()
                if remaining > 0 and select.select([], [self.fd], [], remaining)[1]:
                    continue
                if written:
                    self.fd = -1
                raise
            except OSError:
                if written:
                    self.fd = -1
                raise
        return written

    async def read(self, size: int = 1) -> int | list[int]:
        loop: asyncio.AbstractEventLoop = asyncio.get_running_loop()
        # Drain complete USB batches without registering two readiness
        # callbacks per frame. Bound storage to one read plus one packet
        if not 1 <= size <= 255 or self.fd < 0:
            raise ValueError("invalid receive")
        while len(self.buffer) < size:
            ready: asyncio.Event = asyncio.Event()
            loop.add_reader(self.fd, ready.set)
            try:
                await ready.wait()
            finally:
                loop.remove_reader(self.fd)
            chunk: bytes = os.read(self.fd, 4096)
            if not chunk:
                raise EOFError("Uno disconnected")
            self.buffer.extend(chunk)
        result: bytearray = self.buffer[:size]
        del self.buffer[:size]
        return result[0] if size == 1 else list(result)

    async def drain(self, seconds: float) -> None:
        # A flush alone can leave unread USB buffers behind a throttled tty
        loop: asyncio.AbstractEventLoop = asyncio.get_running_loop()
        self.buffer.clear()
        end: float = loop.time() + seconds
        while loop.time() < end:
            try:
                os.read(self.fd, 4096)
            except BlockingIOError:
                pass
            await asyncio.sleep(0.005)

    async def close(self) -> None:
        # Invalidate this session only. The service owns the original fd
        self.fd = -1
        self.buffer.clear()

    async def handshake(self, board_id: int, *, traction: bool = True) -> int:
        # Wait past the independent watchdog and frame expiry. Complete
        # any partial length-prefixed packet with zeros. At a boundary
        # each zero byte is a no-op. Pace below the AVR receive capacity
        await self.drain(0.35)
        for _ in range(32):
            await self.write(bytes(8))
            await asyncio.sleep(0.008)
        await self.write([1, 15])
        await self.drain(0.30)
        await self.write([1, 6])
        if await asyncio.wait_for(self.read(3), 1) != [2, 6, board_id]:
            raise RuntimeError("unexpected Uno identity")
        await self.write([1, 66])
        reply: int | list[int] = await asyncio.wait_for(self.read(6), 1)
        if not isinstance(reply, list) or reply[:2] != [5, 25]:
            raise RuntimeError("missing Uno uptime")
        if traction:
            await self.write([4, 3, 5, 0, 0])
        await self.write([1, 5])
        if await asyncio.wait_for(self.read(5), 1) != [4, 5, 5, 0, 0]:
            raise RuntimeError("unexpected Uno firmware")
        return int.from_bytes(reply[2:], "big")


class RetainedBoard(telemetrix_aio.TelemetrixAIO):
    """Warm protocol restoration without opening the port or resetting timers."""

    async def start_aio(self) -> None:
        wire: Transport = Transport(inherited_tty(self.com_port))
        uptime: int = await wire.handshake(
            self.arduino_instance_id,
            traction=os.getenv("OASIS_STATION_DRIVER") == "bridge",
        )
        print(f"Retained Uno uptime {uptime} ms", flush=True)
        # RESET_DATA rewinds previous_millis to boot on a running Uno.
        # Clear pin subscriptions, query features, then resume reports.
        # Replay establishes fresh callbacks and output zero
        await wire.write([3, 4, 0, 0])
        await wire.write([1, 54])
        features: int | list[int] = await asyncio.wait_for(wire.read(3), 1)
        if not isinstance(features, list) or features[:2] != [2, 20]:
            raise RuntimeError("unexpected Uno features")
        self.reported_features = features[2]
        self.serial_port = wire
        # Yield once per report without adding a timer to every packet
        self.sleep_tune = 0
        self.the_task = asyncio.create_task(self._arduino_report_dispatcher())
        await wire.write([1, 17])
        await asyncio.sleep(0.25)

    async def shutdown(self) -> None:
        self.shutdown_flag = True
        if self.serial_port is not None:
            try:
                await self.serial_port.write([1, 15])
            finally:
                if self.the_task is not None:
                    self.the_task.cancel()
                    await asyncio.gather(self.the_task, return_exceptions=True)
                await self.serial_port.close()
