# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Station cold optical evidence. No persisted lock, command or clearance API.

An owner supplies authenticated exposure joins and the existing independent
rail reader's results. All events, including those between sampled clear
pairs, must reach this instance in order. A valid history alone is never
a positive contact, an electrical observation, or admission to move.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from oasis_control.measurement.station_identity import PrintIndex
from oasis_control.measurement.station_identity import PrintKey
from oasis_control.measurement.station_identity import identify
from oasis_control.measurement.station_lines import COLUMNS


@dataclass(frozen=True)
class Source:
    """Pin after independent installation, camera and writer verification."""

    key: PrintKey
    candidate: str
    assembly: str
    registration: str
    boot: str
    observer: str
    writers: tuple[str, str, str]

    def check(self) -> None:
        self.key.check()
        if type(self.key.crop) is not tuple or type(self.key.binning) is not tuple:
            raise ValueError("Station mutable camera geometry")
        if (
            type(self.writers) is not tuple
            or len(self.writers) != 3
            or len(set(self.writers)) != 3
        ):
            raise ValueError("Station writer identities")
        for label in (
            self.key.camera,
            self.key.lens,
            self.key.mapping,
            self.boot,
            self.observer,
            *self.writers,
        ):
            if type(label) is not str or not label.strip():
                raise ValueError("Station lifetime identity")
        for value in (self.candidate, self.assembly, self.registration):
            if (
                type(value) is not str
                or len(value) != 64
                or any(c not in "0123456789abcdef" for c in value)
            ):
                raise ValueError("Station calibration identity")


@dataclass(frozen=True)
class Exposure:
    """After the original acquisition, age and protected callback checks."""

    source: Source
    ns: int
    native_ns: int
    info_ns: int
    sensor_ns: int
    video: int
    info: int
    native: int
    ordinal: int
    failed: int
    dropped: int

    def check(self, source: Source, after_ns: int, last: Exposure | None) -> None:
        self.source.check()
        if (
            self.source != source
            or self.ns != self.native_ns
            or self.ns != self.info_ns
            or self.video != self.info
        ):
            raise ValueError("Station origin source or exposure")
        for n in (
            self.ns,
            self.native_ns,
            self.info_ns,
            self.sensor_ns,
            self.video,
            self.info,
            self.native,
            self.ordinal,
            self.failed,
            self.dropped,
        ):
            if type(n) is not int or n < 0:
                raise ValueError("Station origin clock or counter")
        if self.ns <= after_ns or min(self.sensor_ns, self.video, self.ordinal) <= 0:
            raise ValueError("Station evidence predates observer")
        if last and not (
            self.ns > last.ns
            and self.sensor_ns > last.sensor_ns
            and self.video == last.video + 1
            and self.native == last.native + 1
            and self.ordinal == last.ordinal + 1
            and self.dropped == last.dropped
            and self.failed == last.failed
        ):
            raise ValueError("Station origin continuity")


def _array(value: np.ndarray, shape: tuple[int, ...]) -> np.ndarray:
    a = np.asarray(value)
    if a.shape != shape or a.dtype.kind not in "fiu" or not np.isfinite(a).all():
        raise ValueError("Incomplete Station witness")
    return a.astype(float)


@dataclass(frozen=True)
class Clear:
    """One independently sampled path. Head rows use far, near and COLUMNS order.

    Ties are the six reserved paired centres. Joint residuals are two
    signed (u,v) vectors. All estimates use unchanged calibration.
    """

    ns: int
    path: str
    luma: np.ndarray
    empty: bool
    corner_errors: np.ndarray
    ties: np.ndarray
    seams: np.ndarray
    seam_contrast: np.ndarray
    heads: np.ndarray
    head_contrast: np.ndarray

    def index(self, frame: Exposure, path: str) -> PrintIndex:
        if (
            type(self.ns) is not int
            or self.ns != frame.ns
            or self.path != path
            or self.empty is not True
        ):
            raise ValueError("Unconfirmed Station clear evidence")
        error = np.linalg.norm(_array(self.corner_errors, (48, 2)), axis=1)
        if np.median(error) > 0.8 or error.max() > 2:
            raise ValueError("Station full print projection")
        if np.abs(_array(self.ties, (6,))).max() > 2:
            raise ValueError("Station sleeper centres")
        if (
            np.linalg.norm(_array(self.seams, (2, 2)), axis=1).max() > 2
            or _array(self.seam_contrast, (2,)).min() < 8
        ):
            raise ValueError("Station joint witness")
        shape = (2, len(COLUMNS))
        if (
            np.abs(_array(self.heads, shape)).max() > 2
            or _array(self.head_contrast, shape).min() < 11
        ):
            raise ValueError("Station clear running heads")
        return identify(self.luma, frame.source.key, frame.ns)


class Recovery:
    """A failed exposure retires this observer. Start over with new evidence.

    Keep the original calibration and full-board requirement. No import
    of historical observer state. The caller must continue checking the
    live optical monitor through handling and every subsequent exposure.
    """

    def __init__(self, source: Source, after_ns: int):
        source.check()
        if type(after_ns) is not int or after_ns <= 0:
            raise ValueError("Station observer start clock")
        self._source = source
        self._after_ns = after_ns
        self._last: Exposure | None = None
        self._first: PrintIndex | None = None
        self._count = 0
        self._retired = False

    @property
    def count(self) -> int:
        return self._count

    @property
    def index(self) -> PrintIndex | None:
        if self._retired or self._count != 45:
            return None
        return self._first

    def confirmed(self, frame: Exposure) -> bool:
        """Only the last joined observation may use the completed origin.

        An owner must independently check receipt and deadline at use, and
        retire on a missed event even when no later observation arrives.
        """
        if self.index is None or self._last != frame:
            return False
        frame.check(self._source, self._after_ns, None)
        return True

    def retire(self) -> None:
        """Also called by the owner on silence, timeout, withdrawal or exit."""
        self._retired = True
        self._first = None

    def observe(
        self,
        frame: Exposure,
        *,
        monitor_valid: bool,
        clear: tuple[Clear, Clear] | None = None,
    ) -> None:
        if self._retired:
            raise ValueError("Station origin retired")
        # Any exception, even a malformed array or failed detector, retires.
        self._retired = True
        frame.check(self._source, self._after_ns, self._last)
        if monitor_valid is not True:
            raise ValueError("Station registration witness lost")
        if clear is not None:
            if self._count >= 45 or len(clear) != 2:
                raise ValueError("Unexpected Station origin samples")
            native = clear[0].index(frame, "native")
            decoded = clear[1].index(frame, "decoded")
            first = self._first or native
            for index in (native, decoded):
                delta = np.asarray(index.points) - np.asarray(first.points)
                if np.linalg.norm(delta, axis=1).max() > 2:
                    raise ValueError("Unstable Station origin")
            self._first = first
            self._count += 1
        self._last = frame
        self._retired = False
