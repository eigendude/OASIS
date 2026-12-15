################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import ctypes
import math
import struct
import subprocess
from functools import cache


# Efficiency and performance CPU core sensors on the M2 family, identified by
# Stats in Modules/Sensors/values.swift (github.com/exelban/stats)
_M2_CORE_KEYS: tuple[bytes, ...] = (
    b"Tp1h",
    b"Tp1t",
    b"Tp1p",
    b"Tp1l",
    b"Tp01",
    b"Tp05",
    b"Tp09",
    b"Tp0D",
    b"Tp0X",
    b"Tp0b",
    b"Tp0f",
    b"Tp0j",
)


class _KeyData(ctypes.Structure):
    """AppleSMC user-client message for the read-key and read-key-info commands."""

    _fields_ = [
        ("key", ctypes.c_uint32),
        ("_version_and_power_limits", ctypes.c_ubyte * 24),
        ("size", ctypes.c_uint32),
        ("data_type", ctypes.c_uint32),
        ("_attributes", ctypes.c_ubyte * 4),
        ("result", ctypes.c_ubyte),
        ("_status", ctypes.c_ubyte),
        ("command", ctypes.c_ubyte),
        ("_index", ctypes.c_uint32),
        ("payload", ctypes.c_ubyte * 32),
    ]


def _call(iokit: ctypes.CDLL, connection: int, request: _KeyData) -> _KeyData | None:
    response: _KeyData = _KeyData()
    size: ctypes.c_size_t = ctypes.c_size_t(ctypes.sizeof(response))
    # AppleSMC user-client method 2 exchanges one fixed-size key message
    status: int = iokit.IOConnectCallStructMethod(
        connection,
        2,
        ctypes.byref(request),
        ctypes.sizeof(request),
        ctypes.byref(response),
        ctypes.byref(size),
    )
    if status or response.result or size.value != ctypes.sizeof(response):
        return None
    return response


class _M2CoreSensors:
    _keys: tuple[bytes, ...] = _M2_CORE_KEYS

    def __init__(self, keys: tuple[bytes, ...] = _M2_CORE_KEYS) -> None:
        self._keys: tuple[bytes, ...] = keys
        self._iokit: ctypes.CDLL = ctypes.CDLL(
            "/System/Library/Frameworks/IOKit.framework/IOKit"
        )
        self._iokit.IOServiceNameMatching.restype = ctypes.c_void_p
        self._iokit.IOServiceGetMatchingService.argtypes = (
            ctypes.c_uint32,
            ctypes.c_void_p,
        )
        self._iokit.IOConnectCallStructMethod.argtypes = (
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_void_p,
            ctypes.c_size_t,
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_size_t),
        )
        self._task: int = ctypes.c_uint32.in_dll(
            ctypes.CDLL(None), "mach_task_self_"
        ).value
        self._requests: list[_KeyData] = []

    def _find_sensors(self, connection: int) -> list[_KeyData]:
        requests: list[_KeyData] = []
        key: bytes
        for key in self._keys:
            code: int = int.from_bytes(key, "big")
            # SMC command 9 reads the size and type, 5 reads the value
            info: _KeyData | None = _call(
                self._iokit, connection, _KeyData(key=code, command=9)
            )
            if (
                info
                and info.size == 4
                and info.data_type == int.from_bytes(b"flt ", "big")
            ):
                requests.append(_KeyData(key=code, size=info.size, command=5))
        return requests

    def readings(self) -> dict[str, float]:
        match: int | None = self._iokit.IOServiceNameMatching(b"AppleSMCKeysEndpoint")
        if not match:
            return {}
        service: int = self._iokit.IOServiceGetMatchingService(0, match)
        if not service:
            return {}
        connection: ctypes.c_uint32 = ctypes.c_uint32()
        try:
            if self._iokit.IOServiceOpen(
                service, self._task, 0, ctypes.byref(connection)
            ):
                return {}
        finally:
            self._iokit.IOObjectRelease(service)

        try:
            if not self._requests:
                self._requests = self._find_sensors(connection.value)
            values: dict[str, float] = {}
            request: _KeyData
            for request in self._requests:
                reading: _KeyData | None = _call(self._iokit, connection.value, request)
                if reading:
                    value: float = struct.unpack_from("<f", reading.payload)[0]
                    if math.isfinite(value):
                        values[request.key.to_bytes(4, "big").decode("ascii")] = value
            return values
        finally:
            self._iokit.IOServiceClose(connection.value)

    def read(self) -> float | None:
        return max((v for v in self.readings().values() if v > 0), default=None)


@cache
def _fan_sensors() -> _M2CoreSensors:
    # Actual tachometer readings, distinct from target and maximum speeds
    return _M2CoreSensors((b"F0Ac", b"F1Ac"))


def read_fan_rpm() -> dict[str, float]:
    return {k: v for k, v in _fan_sensors().readings().items() if v >= 0}


@cache
def _m2_sensors() -> _M2CoreSensors | None:
    try:
        chip: bytes = subprocess.check_output(
            ["/usr/sbin/sysctl", "-n", "machdep.cpu.brand_string"],
            stderr=subprocess.DEVNULL,
            timeout=1,
        )
        if chip.split()[:2] == [b"Apple", b"M2"]:
            return _M2CoreSensors()
    except (OSError, ValueError, AttributeError, subprocess.SubprocessError):
        pass
    return None


def read_cpu_temperature() -> float | None:
    """Read the hottest mapped CPU core in Celsius when the SMC exposes one."""
    sensors: _M2CoreSensors | None = _m2_sensors()
    return sensors.read() if sensors else None
