# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Passive signed v4 observer. Keep the exact datagrams before decoding."""
from __future__ import annotations

import hashlib
import json
import struct
from dataclasses import dataclass
from functools import cache
from math import isclose
from typing import Any

from oasis_control.measurement.electrical import Meter
from oasis_control.train.feeder_assessment import Sample
from oasis_control.train.feeder_epoch import COMMISSIONED
from oasis_control.train.feeder_epoch import CommissionedEpoch
from oasis_drivers.hardware.station_meter import BANKS
from oasis_drivers.hardware.station_meter import verified_scan


# Physical startup read order and rolling audit sequence of Acs37800Device
STARTUP: tuple[int, ...] = (48, *range(11, 16), *range(27, 32), 48)
AUDIT: tuple[int, ...] = (48, 27, 31, 28, 29, 30, 11, 15, 12, 13, 14)
# Observer v4 has 24 little-endian words followed by five per transfer
HEADER: struct.Struct = struct.Struct("<24Q")
TRANSFER: struct.Struct = struct.Struct("<5Q")


@cache
def inventory() -> str:
    """Fingerprint the existing installation input, including both banks."""
    pair: dict[str, dict[str, int]] = {}
    for name, bank in zip(("station", "far"), BANKS, strict=True):
        pair[name] = {hex(a): bank[2 + (a & 15) - 11] for a in STARTUP if a != 48}
        pair[name]["0x30"] = 0
    return hashlib.sha256(
        json.dumps(pair, indent=2, sort_keys=True).encode()
    ).hexdigest()


@dataclass(frozen=True)
class Packet:
    """Original local bytes plus monotonic receipt. Includes tears and misses."""

    wire: bytes
    received_ns: int

    def decode(self, epoch: CommissionedEpoch) -> Trace:
        """Validate every attempt before using the final tuple."""
        epoch.check()
        if (
            type(self.wire) is not bytes
            or len(self.wire) < HEADER.size
            or type(self.received_ns) is not int
        ):
            raise ValueError("Incomplete observer header")
        h: tuple[int, ...] = HEADER.unpack_from(self.wire)
        (
            version,
            serial,
            stamp,
            mux,
            reader,
            seq,
            count,
            verified,
            valid,
            parent,
            adapter,
            bus,
            addr,
            begin,
            wall,
            end,
            result,
            word,
            status,
            n,
            ipr,
            riso,
            sense,
            send,
        ) = h
        if (
            version != 4
            or mux not in (1, 6)
            or not serial
            or not seq
            or (parent, bus, addr, ipr, riso, sense) != (1, 112, 96, 30, 2000000, 8200)
            or reader != epoch.reader_ns
            or stamp < reader
            or not begin <= end <= send <= self.received_ns
            or wall < stamp
            or verified != verified_scan(seq)
            or count != min(seq, 3)
            or valid != 1
            or status
            or result not in (0, 1)
            or word >= 2**32
            or (result and word)
            or n not in (5, 8, 11)
            or len(self.wire) != HEADER.size + (12 + n) * TRANSFER.size
        ):
            raise ValueError("Invalid scan, transport, clock or epoch")
        index: int = (1, 6).index(mux)
        if epoch.adapters[index] != adapter or inventory() != COMMISSIONED:
            raise ValueError("Unverified remap or inventory")
        reads: list[tuple[int, ...]] = list(
            TRANSFER.iter_unpack(self.wire[HEADER.size :])
        )
        order: tuple[int, ...] = (
            *STARTUP,
            AUDIT[(seq - 1) % 11],
            *((32, 33, 32) * ((n - 2) // 3)),
            45,
        )
        previous: int = 0
        for expected, (a, w, t, u, ok) in zip(order, reads, strict=True):
            if not (
                a == expected
                and ok == 1
                and w < 2**32
                and 0 < t <= u <= begin
                and previous <= t
            ):
                raise ValueError("Invalid register transfer")
            if (a == 48 and w != 0) or (
                a < 32 and w != BANKS[index][2 + (a & 15) - 11]
            ):
                raise ValueError("Configuration, lock or ECC mismatch")
            previous = u
        for j in range(13, len(reads) - 4, 3):
            if reads[j][1] == reads[j + 2][1]:
                raise ValueError("Unexpected retry after matching bracket")
        b, p, r, f = reads[-4:]
        sample: Sample = Sample(
            seq, mux, r[2], begin, end, b[1], p[1], r[1], f[1], None if result else word
        )
        sample.check()
        if sample.watts is None:
            raise ValueError("Incoherent final power tuple")
        return Trace(self, epoch, serial, stamp, wall, reads[12][2], count, sample)


@dataclass(frozen=True)
class Trace:
    """Verified source, V3 key, UTC anchor at iv_ns and exact filter support."""

    packet: Packet
    epoch: CommissionedEpoch
    serial: int
    stamp_ns: int
    wall_ns: int
    scan_ns: int
    count: int
    sample: Sample

    def match(self, row: dict[str, Any], filtered: bool) -> None:
        """Join original PowerMeterV3 bytes decoded by the existing recorder."""
        m: Meter = Meter.parse(row)
        x: Sample = self.sample
        if (
            m.overcurrent
            or m.filtered != filtered
            or m.epoch_ns != self.epoch.reader_ns
            or m.mux != x.mux
            or m.stamp_ns != self.stamp_ns
            or m.sequence != x.sequence
            or row["filter_count"] != (self.count if filtered else 1)
            or (
                row["voltage_current_word"],
                row["active_power_word"],
                row["fault_word"],
            )
            != (x.after, x.power, x.fault)
        ):
            raise ValueError("Conflicting V3 observation")
        if not filtered and (
            x.watts is None
            or any(
                not isclose(a, b, rel_tol=1e-12, abs_tol=1e-12)
                for a, b in zip(
                    (m.rms_a, m.rms_v, m.active_w),
                    (x.rms, x.volts, x.watts),
                    strict=True,
                )
            )
        ):
            raise ValueError("Wrong indicated units")
