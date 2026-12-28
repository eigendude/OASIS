################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Admission and cancellation for the serialized Station motor writer."""

import threading
import time
from contextvars import ContextVar
from typing import NamedTuple


# Same-host maximum DDS age including time waiting for the serial loop
MAX_AGE_NS: int = 100_000_000
# A gap as long as the MCU watchdog requires a new idle observation
MAX_GAP_NS: int = 250_000_000


def writer_id(gid: object) -> bytes:
    """Decode the nested Fast DDS GID or fail closed for unknown transports."""
    if (
        isinstance(gid, dict)
        and gid.get("implementation_identifier") == "rmw_fastrtps_cpp"
    ):
        data: object = gid.get("data")
        if isinstance(data, (bytes, bytearray, list, tuple, memoryview)):
            try:
                if isinstance(data, (list, tuple)) and any(
                    type(item) is not int for item in data
                ):
                    return b""
                raw: bytes = bytes(data)
                if len(raw) == 16 and any(raw):
                    return raw
            except (TypeError, ValueError, OverflowError):
                pass
    return b""


class MotorWindow:
    """Each restored connection needs a fresh zero from its live PWM writer."""

    def __init__(self) -> None:
        self._stamp: int = 0
        self._last: int = 0
        self._writer: bytes = b""

    def restored(self, wall: int) -> None:
        """Discard all earlier publisher identities and Unix timestamps (ns)."""
        self._stamp = wall
        self._writer = b""

    def select(self, stamp: int, wall: int) -> bool:
        """Order D4 against D5 and require a new zero after every selection."""
        valid: bool = (
            type(stamp) is int
            and 0 < self._stamp < stamp <= wall
            and wall - stamp < MAX_AGE_NS
        )
        self.restored(max(wall, self._stamp))
        return valid

    def admit(
        self, duty: float, writer: bytes, stamp: int, wall: int, now: int
    ) -> int | None:
        """Return monotonic deadline in ns for nonzero duty. Always forward zero.

        A stale zero may stop but cannot arm. Only the current connection's
        writer can renew. DDS identity is a continuity check, not authentication.
        """
        if type(stamp) is not int:
            self._writer = b""
            return None
        age: int = wall - stamp
        valid: bool = (
            self._stamp > 0
            and self._stamp < stamp
            and len(writer) == 16
            and any(writer)
            and 0 <= age < MAX_AGE_NS
            and 0 <= duty <= 1
        )
        if duty == 0:
            self._writer = writer if valid else b""
        elif (
            not valid
            or not self._writer
            or self._writer != writer
            or stamp - self._stamp >= MAX_GAP_NS
            or not 0 <= now - self._last < MAX_GAP_NS
        ):
            self._writer = b""
            return None
        if valid:
            self._stamp = stamp
            self._last = now
        return now + MAX_AGE_NS - age if duty else None


class MotorFence:
    """Serialize withdrawal with the first nonblocking write of a motor frame."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.generation: int = 0

    def revoke(self) -> None:
        with self.lock:
            self.generation += 1


class MotorPermit(NamedTuple):
    """A single connection's stop generation and monotonic expiration in ns."""

    fence: MotorFence
    generation: int
    deadline_ns: int

    def current(self) -> bool:
        return (
            self.generation == self.fence.generation
            and time.monotonic_ns() < self.deadline_ns
        )


# Carry the permit through the third-party async encoder to the tty boundary
motor_permit: ContextVar[MotorPermit | None] = ContextVar("motor_permit", default=None)
