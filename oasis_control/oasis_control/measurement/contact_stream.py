################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Join compressed and original luminance results for one camera lifetime."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from dataclasses import replace
from hashlib import sha256
from typing import Any

from oasis_control.measurement.direct_tape import Exposure
from oasis_control.measurement.hypotheses import Fix


@dataclass(frozen=True)
class Contact:
    """One optical result before fusion, using the calibrated T0 rear in m.

    Sequence and exposure identify one raw buffer in a camera generation.
    Revision increases within each path. Completion belongs to the detector,
    receipt to the local consumer. Times are aligned integer ns. Support is
    the source quality description. Variance excludes the shared registration
    allowance. Unknown quantities remain absent, including aperture duration
    and clock uncertainty. An invalidation cannot establish a direct fix.
    """

    camera: str
    generation: str
    calibration: str
    exposure_ns: int
    sequence: int
    revision: int
    source: str
    done_ns: int
    received_ns: int
    status: str
    support: str
    s_m: float | None
    variance_m2: float | None
    shared_m: float | None
    aperture_ns: int | None
    timing_sd_ns: float | None
    sensor_ns: int
    parent: str | None = None
    digest: str | None = None
    continuous: bool = False

    @classmethod
    def parse(cls, payload: str, received_ns: int) -> Contact:
        """Adapt oasis.station.optical/1 and stamp this consumer's receipt.

        Preserve the wire row alongside the result. Station monotonic stamps
        are not interchangeable with the Unix exposure or local arrival.
        """
        row: dict[str, Any] = json.loads(payload)
        if not isinstance(row, dict) or row.get("schema") != "oasis.station.optical/1":
            raise ValueError("Unsupported contact schema")
        key: Exposure = Exposure(
            row["generation"], row["sensor_ns"], row["sequence"], row["calibration"]
        )
        if row["camera"] != "station" or type(row["support"]) is not bool:
            raise ValueError("Invalid contact origin")
        clocks: list[int] = [
            row[k] for k in ("available_mono_ns", "start_mono_ns", "done_mono_ns")
        ]
        if any(type(t) is not int or t <= 0 for t in clocks) or clocks != sorted(
            clocks
        ):
            raise ValueError("Invalid detector timeline")
        for field in ("variance_m2", "shared_m", "s_m", "timing_sd_ns"):
            if row[field] is not None and type(row[field]) not in (int, float):
                raise ValueError("Invalid contact quantity")
        if (
            type(row["continuous"]) is not bool
            or type(row["revision"]) is not int
            or row["revision"] < 1
            or not isinstance(row["detector"], str)
            or not isinstance(row["status"], str)
            or row["received_ns"] is not None
        ):
            raise ValueError("Invalid producer metadata")
        status: str = row["status"]
        if status == "observed":
            status = "exact" if row["support"] else "miss"
        elif status not in ("provisional", "ambiguous", "retract"):
            status = "miss"
        return cls(
            row["camera"],
            str(key.generation),
            key.calibration,
            row["exposure_ns"],
            key.sequence,
            row["revision"],
            row["source"],
            row["done_ns"],
            received_ns,
            status,
            row["detector"] if row["support"] else "",
            row["s_m"],
            row["variance_m2"],
            row["shared_m"],
            row["aperture_ns"],
            row["timing_sd_ns"],
            key.sensor_ns,
            row["parent"],
            sha256(payload.encode()).hexdigest(),
            row["continuous"],
        )


class ContactStream:
    """Bounded shadow replay. Keep the original audit stream separately.

    A native result is diagnostic unless explicitly selected for a paired
    study. A selected native revision supersedes decoded evidence including
    misses and withdrawals. A later decoded copy cannot revive that fix.
    Start a new stream and filter prior after relocation or a clock reset.
    """

    def __init__(
        self,
        camera: str,
        generation: str,
        calibration: str,
        horizon_ns: int,
        *,
        native: bool = False,
    ) -> None:
        if not camera or not generation or not calibration or horizon_ns <= 0:
            raise ValueError("Missing camera identity or retention interval")
        self.identity: tuple[str, str, str] = camera, generation, calibration
        self.horizon_ns: int = horizon_ns
        self.native: bool = native
        self._latest: dict[tuple[int, str], Contact] = {}
        self._receipts: list[Fix] = []
        self._by_time: dict[int, tuple[int, int]] = {}
        self._by_sequence: dict[int, int] = {}
        self._by_sensor: dict[int, int] = {}
        self._now: int = 0

    def history(self) -> tuple[Fix, ...]:
        """Return retained delivery order for replay against a matching prior."""
        return tuple(self._receipts)

    def segment(self) -> tuple[Fix, ...]:
        """Return the current uninterrupted interval in exposure order.

        A fresh receiver starts a new interval. Gaps, misses and explicit
        discontinuities break a velocity fit. Replay past decisions from the
        original delivery log, since this selection uses the latest receipts.
        """
        current: list[Fix] = []
        previous: Contact | None = None
        for n in sorted(self._by_time):
            row: Contact | None = (
                self._latest.get((n, "native")) if self.native else None
            )
            row = row or self._latest.get((n, "decoded"))
            if row is None:
                continue
            fix: Fix | None = next(
                (f for f in reversed(self._receipts) if f.exposure == n), None
            )
            if (
                previous is None
                or not row.continuous
                or row.sequence != previous.sequence + 1
                or row.sensor_ns <= previous.sensor_ns
                or fix is None
                or fix.position is None
            ):
                current.clear()
            if fix and fix.position is not None:
                current.append(fix)
            previous = row
        return tuple(current)

    def ingest(self, row: Contact) -> str:
        """Classify one arrival. Rebuild a prediction after any emitted fix."""
        if (row.camera, row.generation, row.calibration) != self.identity:
            return "epoch"
        ints: tuple[int, ...] = (
            row.exposure_ns,
            row.done_ns,
            row.received_ns,
            row.sequence,
            row.sensor_ns,
            row.revision,
        )
        if (
            any(type(n) is not int or n < 0 for n in ints)
            or not 0 < row.exposure_ns <= row.done_ns <= row.received_ns
            or row.received_ns < self._now
        ):
            return "timing"
        if row.source not in ("native", "decoded") or row.status not in (
            "exact",
            "provisional",
            "retract",
            "miss",
            "ambiguous",
        ):
            return "unsupported"
        n: int = row.exposure_ns
        cutoff: int = row.received_ns - self.horizon_ns
        if n < cutoff:
            return "late"
        if (
            self._by_time.get(n, (row.sequence, row.sensor_ns))
            != (row.sequence, row.sensor_ns)
            or self._by_sensor.get(row.sensor_ns, n) != n
            or (self._by_sequence.get(row.sequence, n) != n)
        ):
            return "identity"
        if row.aperture_ns is not None and (
            type(row.aperture_ns) is not int or row.aperture_ns <= 0
        ):
            return "timing"
        for scale in (row.shared_m, row.timing_sd_ns):
            if scale is not None and (not math.isfinite(scale) or scale < 0):
                return "uncertainty"
        self._now = row.received_ns
        for stamp in list(self._by_time):
            if stamp < cutoff:
                seq, sensor = self._by_time.pop(stamp)
                del self._by_sequence[seq]
                del self._by_sensor[sensor]
                self._latest.pop((stamp, "native"), None)
                self._latest.pop((stamp, "decoded"), None)
        self._receipts = [f for f in self._receipts if f.exposure >= cutoff]
        key: tuple[int, str] = n, row.source
        old: Contact | None = self._latest.get(key)
        if old and row.revision <= old.revision:
            if row.revision < old.revision:
                return "obsolete"
            # Distinct content for one immutable revision is ambiguous
            if replace(row, received_ns=old.received_ns) == old:
                return "duplicate"
            row = replace(row, status="ambiguous", s_m=None)
        elif row.digest is not None or (old and old.digest is not None):
            # Wire revisions bind to the unmodified preceding JSON payload.
            if old is None:
                if row.parent is not None or row.revision != 1:
                    return "parent"
            elif not old.digest or row.parent != old.digest or not row.digest:
                return "parent"
        self._by_time[n] = row.sequence, row.sensor_ns
        self._by_sensor[row.sensor_ns] = n
        self._by_sequence[row.sequence] = n
        self._latest[key] = row
        if (row.source == "native" and not self.native) or (
            row.source == "decoded" and self.native and (n, "native") in self._latest
        ):
            return "paired"
        valid: bool = (
            row.status in ("exact", "provisional")
            and bool(row.support)
            and row.s_m is not None
            and math.isfinite(row.s_m)
            and row.variance_m2 is not None
            and math.isfinite(row.variance_m2)
            and row.variance_m2 > 0
        )
        # One source key for both paths. Unsupported uncertainty removes the
        # old contribution. A tombstone carries no statistical weight.
        self._receipts.append(
            Fix(
                row.camera,
                n,
                row.received_ns,
                row.s_m if valid else None,
                (row.variance_m2 or 0.0) if valid else 0.0,
                row.status == "provisional",
            )
        )
        return "update" if valid else "withdraw"
