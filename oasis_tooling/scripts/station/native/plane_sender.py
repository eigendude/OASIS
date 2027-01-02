# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""One-way, disconnected native shadow. No discovery, writer or video reader."""

from __future__ import annotations

import ctypes
import os
import socket
import time
from pathlib import Path
from typing import Any
from typing import Callable

import numpy as np
from plane_observer import GAP_NS
from plane_observer import HEADER
from plane_observer import PIXELS
from plane_observer import Continuity
from plane_observer import Evidence
from plane_observer import PlaneObserver
from plane_observer import exposure

from oasis_control.measurement.optical import Optical
from oasis_control.measurement.support import Row
from oasis_control.train import contact
from oasis_control.train import optical_wire as wire


class NativeFits:
    """Independent rolling estimates on measured rear and contact coordinates."""

    def __init__(self) -> None:
        self.rear: Optical = Optical()
        self.physical: Optical = Optical()

    def measure(self, sample: Evidence, now: int) -> Row:
        e: tuple[int, ...] = sample.header
        payload: Row = sample.payload()
        fit: Row = payload["fit"]
        rear: float | None = sample.view.rear if fit["registration_valid"] else None
        fit.update(self.rear.observe(e[4], None if rear is None else rear / 1000, now))
        raw: Row = dict(sample.panel, native=dict(sample.detail))
        trend: Row = self.physical.observe(e[4], raw["s_m"], now)
        fit["contact"] = contact.measurement(raw, e[4], trend)
        payload["producer_pid"] = os.getpid()
        payload["detail"] = dict(sample.detail, camera_pid=e[28], status=raw["status"])
        return payload


class Sender:
    """Send STN2 immediately. Only an independent consumer can qualify evidence.

    Use the conductor's versioned codec and an already connected private
    record socket. Neither a measurement nor a replay stamp grants authority.
    """

    def __init__(
        self,
        optics: PlaneObserver,
        source: Continuity,
        out: socket.socket,
        origin: wire.Origin,
        *,
        mono: Callable[[], int] = time.monotonic_ns,
        wall: Callable[[], int] = time.time_ns,
    ) -> None:
        origin.check()
        if not (
            origin.registration.hex() == contact.DIGEST
            and origin.calibration.hex() == contact.SPEC["intrinsics"]
            and out.family == socket.AF_UNIX
            and out.type in (socket.SOCK_SEQPACKET, socket.SOCK_DGRAM)
        ):
            raise ValueError("Native observation origin or socket")
        self.optics: PlaneObserver = optics
        self.source: Continuity = source
        self.out: socket.socket = out
        self.origin: wire.Origin = origin
        self.mono: Callable[[], int] = mono
        self.wall: Callable[[], int] = wall
        self.fits: NativeFits = NativeFits()
        self.offered: int = 0
        self.lost: int = 0
        self.end: int | None = None

    def close(self) -> None:
        """EOF is terminal even if the socket cannot carry a final refusal."""
        self.source.retired = True
        self.out.close()
        self.optics.interrupt()

    def consume(self, library: Path, ring_fd: int, end_ns: int) -> None:
        """Borrow one exclusive slot at a time. The original owner supplies the fd.

        No launcher or feed to the active control path. The disconnected Linux
        reader withdraws even at its normal deadline. A new run needs new pins.
        """
        errors: list[str] = []

        def visit(address: int) -> int:
            try:
                data: Any = (ctypes.c_uint8 * (HEADER.size + PIXELS)).from_address(
                    address
                )
                raw: np.ndarray = np.ctypeslib.as_array(data)
                raw.flags.writeable = False
                self.offer(raw)
                return int(not self.source.retired)
            except BaseException as error:
                # Never carry a traceback with a borrowed address outside its lease
                errors.append(type(error).__name__)
                return 0

        try:
            if self.end is not None or self.offered or self.source.retired:
                raise ValueError("Retired or reused reader")
            self.end = end_ns
            callback: Any = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p)
            lib: Any = ctypes.CDLL(str(library))
            lib.station_visit.argtypes = [
                ctypes.c_int,
                ctypes.c_int,
                ctypes.c_int64,
                ctypes.c_int64,
                ctypes.c_int64,
                callback,
            ]
            lib.station_visit.restype = ctypes.c_int
            status: int = lib.station_visit(
                ring_fd,
                self.out.fileno(),
                self.source.generation,
                end_ns,
                GAP_NS,
                callback(visit),
            )
        finally:
            self.close()
        if errors:
            raise RuntimeError(f"Station callback failed ({errors[0]})")
        raise RuntimeError(f"Station reader withdrawn ({status})")

    def offer(self, raw: np.ndarray, info: Row | None = None) -> None:
        """Borrow an exclusively held image only until the single send attempt."""
        if self.source.retired:
            raise ValueError("Withdrawn optical stream")
        self.offered += 1
        try:
            e: tuple[int, ...] = exposure(raw)
            prev: tuple[int, ...] | None = self.source.last
            begin: int = self.mono()
            self.source.check(e, self.wall(), begin)
            if info is not None and not self.source.paired(info, e[4]):
                raise ValueError("Station CameraInfo conflict")
            result: Evidence = self.optics.inspect(raw)
            if result.header != e or exposure(raw) != e:
                raise ValueError("Station exposure changed during processing")
            result.detail["camera_info_paired"] = info is not None
            evidence: Row = self.fits.measure(result, self.wall())
            # Withhold all positive results until the separate peer, identity,
            # registration, health and expiry checks have been qualified.
            status: str = result.panel["status"]
            disposition: wire.State = wire.State.PROVISIONAL
            if status in ("grid", "unregistered", "visibility", "ray"):
                disposition = wire.State.REJECTED
            elif status == "conflict":
                disposition = wire.State.CONFLICT
            elif status == "ambiguous":
                disposition = wire.State.AMBIGUOUS
            elif result.view.clear is None:
                disposition = wire.State.MISSING
            evidence["detail"]["candidate"] = dict(
                clear=evidence["clear"],
                exit_px=evidence["exit_px"],
                fit=evidence["fit"],
            )
            evidence.update(
                clear=None,
                exit_px=None,
                fit=dict(
                    ns=e[4],
                    kind="station",
                    quality="missing",
                    track_survey=evidence["survey"],
                ),
            )
            done: int = self.mono()
            wall: int = self.wall()
            stamp: wire.Stamp = wire.Stamp(
                e[1],
                e[31],
                e[2],
                self.offered,
                e[4],
                e[3],
                begin,
                done,
                wall,
                e[8],
                e[24],
                e[25],
                self.lost,
                prev[3] if prev else 0,
                prev[4] if prev else 0,
            )
            packet: bytes = wire.Packet(
                self.origin, stamp, disposition, 1, evidence
            ).encode()
            if not (
                begin <= done <= self.mono() < e[3] + GAP_NS
                and (self.end is None or self.mono() < self.end)
                and e[4] <= wall <= self.wall() < e[4] + GAP_NS
            ):
                raise ValueError("Expired optical processing")
            if self.out.send(packet, socket.MSG_DONTWAIT) != len(packet):
                raise OSError("Incomplete optical record")
            if disposition == wire.State.CONFLICT:
                self.close()
        except Exception:
            self.lost += 1
            self.close()
            raise
