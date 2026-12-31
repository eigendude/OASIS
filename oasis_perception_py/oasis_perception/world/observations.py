################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Station post-validation measurements. No wire decoder or publication."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from hashlib import sha256
from typing import Protocol

from .archive import Record
from .archive import digest
from .archive import encode
from .archive import positive
from .fusion import Fusion
from .travel import Columns
from .travel import Exposure
from .travel import Provenance
from .travel import Reading


class ReceiptSink(Protocol):
    """A durable ID or None while explicitly staged for asynchronous commit."""

    def save(self, record: Record) -> str | None: ...


def _check_digest(key: str) -> None:
    if len(key) != 64 or any(x not in "0123456789abcdef" for x in key):
        raise ValueError("Expected an immutable calibration reference")


@dataclass(frozen=True)
class Calibration:
    """Pinned independent model evidence accepted by the observation owner.

    Each model reference identifies the external evaluation and its ordered
    stochastic basis. The packet itself cannot authorize either likelihood.
    """

    basis_sha256: str
    contact_sha256: str
    displacement_sha256: str | None
    first_ns: int
    until_ns: int

    def __post_init__(self) -> None:
        positive(self.first_ns, self.until_ns)
        _check_digest(self.basis_sha256)
        _check_digest(self.contact_sha256)
        if self.displacement_sha256 is not None:
            _check_digest(self.displacement_sha256)
        if self.first_ns >= self.until_ns or self.basis_sha256 in (
            self.contact_sha256,
            self.displacement_sha256,
        ):
            raise ValueError("Missing independent model or empty validity")


@dataclass(frozen=True)
class Noise:
    """Signed SI corrections on named joint columns, never marginal scales."""

    factors_m: Columns
    bounds_m: Mapping[str, float]
    unresolved: frozenset[str]


@dataclass(frozen=True)
class Weights:
    """External evaluation for this exact packet, never derived from its floor."""

    packet_sha256: str
    calibration: Calibration
    clock_s: Columns
    timing_unresolved: frozenset[str]
    contact: Noise | None
    displacement: Noise | None


class StationObserver:
    """One confirmed Station route on a shared observational fusion owner.

    The wire owner supplies Intake.read's unchanged result plus its already
    validated canonical packet view. A withdrawal retires only Station.
    Association includes the unwrapped branch. offset_m is the confirmed
    local contact origin on it. No speed, corrected position or rear row.
    """

    def __init__(
        self,
        tracker: Fusion,
        history: ReceiptSink,
        basis: Record,
        *,
        offset_m: float,
        calibration: Calibration | None = None,
        fixture: bool = False,
    ) -> None:
        self.tracker = tracker
        self.history = history
        self.basis = digest(basis)
        if (
            basis["source"] != "station"
            or basis["kind"] != ("synthetic" if fixture else "station")
            or not basis["boot"]
            or basis["survey"] != tracker.runtime.owner.survey
            or (calibration and calibration.basis_sha256 != self.basis)
        ):
            raise ValueError("Incompatible registration or calibration")
        self.calibration = calibration
        self.offset = offset_m
        self.route = digest(
            {
                "revision": tracker.window.revision,
                "association": tracker.association,
                "offset_m": offset_m,
                "basis": self.basis,
                "contact": calibration.contact_sha256 if calibration else None,
                "displacement": (
                    calibration.displacement_sha256 if calibration else None
                ),
            }
        )
        self.last_withdrawal: str | None = None
        self.last_ns = tracker.window.start
        self.previous: Exposure | None = None
        self.deadline = 0

    def _cut(self) -> None:
        self.tracker.cut("station")
        self.previous = None
        self.deadline = 0

    def accept(
        self,
        receipt: Record | None,
        view: Record | None,
        now: int,
        *,
        weights: Weights | None = None,
    ) -> Record | None:
        """Call once at actual use time. A rejected packet cannot leave half a pair."""
        try:
            self.tracker.window.advance(now)
            if receipt is None:
                old = self.previous
                self._cut()
                self.last_withdrawal = self.history.save(
                    {
                        "schema": "oasis.world.station-withdrawal/1",
                        "route": self.route,
                        "at_ns": now,
                        "last_terminal": old.uid if old else None,
                        "epoch": old.epoch if old else None,
                        "reason": None,
                    }
                )
                return None
            if view is None:
                raise ValueError("Missing owner's validated view")
            if now >= self.deadline and self.previous is not None:
                self._cut()
            return self._accept(receipt, view, now, weights)
        except Exception:
            # Fail closed even if storage or insertion failed midway.
            self._cut()
            raise

    def _accept(
        self, receipt: Record, view: Record, now: int, weights: Weights | None
    ) -> Record:
        packet: bytes = receipt["packet"]
        key: str = receipt["sha256"]
        received: int = receipt["received_ns"]
        used: int = receipt["used_ns"]
        positive(received, used)
        if (
            type(packet) is not bytes
            or packet != encode(view)
            or sha256(packet).hexdigest() != key
            or view["schema"] != "oasis.station.native/1"
            or view["motion_authority"] is not False
            or view["valid"] is not True
            or digest(view["basis"]) != self.basis
        ):
            raise ValueError("Mismatched immutable intake")
        end: Record = view["to"]
        start: Record | None = view["from"]
        motion: Record | None = view["motion"]
        t: int = end["header_ns"]
        deadline: int = end["expires_ns"]
        positive(t, deadline)
        if (
            not self.last_ns < t <= received <= used <= now < deadline
            or self.tracker.runtime.owner.revision != self.tracker.window.revision
            or not self.tracker.runtime.owner.attached
            or "station" in self.tracker.runtime.owner.quarantined
        ):
            raise ValueError("Stale or unconfirmed Station receipt")
        previous = self.previous
        if (start is None) != (motion is None) or (
            motion and motion["axis"] != "contact+s"
        ):
            raise ValueError("Unusable displacement")
        if start is not None and now >= start["expires_ns"]:
            raise ValueError("Expired predecessor")
        linked = bool(
            start is not None and previous is not None and digest(start) == previous.uid
        )
        if start is not None and previous is not None and not linked:
            raise ValueError("Changed predecessor")
        contact: Noise | None = None
        edge: Noise | None = None
        cal = self.calibration
        if weights is not None:
            if (
                cal is None
                or weights.calibration != cal
                or weights.packet_sha256 != key
                or not cal.first_ns <= t <= now < cal.until_ns
            ):
                raise ValueError("Unqualified packet noise")
            contact = weights.contact
            if weights.displacement is not None:
                if cal.displacement_sha256 is None or motion is None:
                    raise ValueError("No independent flow calibration or displacement")
                if linked:
                    edge = weights.displacement
            deadline = min(deadline, cal.until_ns)
        uid = digest(end)
        epoch = (
            previous.epoch if previous else digest({"route": self.route, "first": uid})
        )
        unknown = frozenset(view["basis"]["shared_unresolved"])
        exposure = Exposure(
            "station",
            epoch,
            uid,
            t,
            end["sensor_ns"],
            end["sequence"],
            end["exposure_us"] * 1000,
            weights.clock_s if weights else {},
            "pixels/" + uid,
            t,
            weights.timing_unresolved if weights else frozenset({"clock"}),
        )
        source: Record = {
            "schema": "oasis.world.station-intake/1",
            "route": self.route,
            "packet_utf8": packet.decode("utf-8"),
            "packet_sha256": key,
            "received_ns": received,
            "used_ns": used,
            "evaluated_ns": now,
            "until_ns": deadline,
            "terminal": uid,
            "epoch": epoch,
            "contact_model": cal.contact_sha256 if contact and cal else None,
            "displacement_model": cal.displacement_sha256 if edge and cal else None,
            "absolute_covariance": None,
            "offset_m": self.offset,
        }
        provenance = Provenance(encode(source))
        rows: list[Reading] = []
        if contact is not None:
            rows.append(
                Reading(
                    None,
                    exposure,
                    end["panel"]["contact_m"] + self.offset,
                    contact.factors_m,
                    unknown | contact.unresolved,
                    contact.bounds_m,
                    provenance,
                )
            )
        if edge is not None and previous is not None and motion is not None:
            rows.append(
                Reading(
                    previous,
                    exposure,
                    motion["displacement_m"],
                    edge.factors_m,
                    unknown | edge.unresolved,
                    edge.bounds_m,
                    provenance,
                )
            )
        reference = self.history.save(source)
        if rows:
            self.tracker.bind(
                "station",
                epoch,
                survey=view["basis"]["survey"],
                confirmed_ns=t,
                until_ns=deadline,
                now=now,
                view=1,
            )
            for row in rows:
                if not self.tracker.insert(row, now):
                    raise ValueError("Insufficient window or duplicate")
            self.deadline = deadline
            self.previous = exposure
        else:
            self.previous = None
        self.last_ns = t
        return {
            "evidence_sha256": reference,
            "observed_ns": t,
            "contact_inserted": contact is not None,
            "displacement_inserted": edge is not None,
            "diagnostic_flow": motion is not None and edge is None,
            "absolute_covariance": None,
        }
