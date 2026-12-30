# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Station camera registration in the T0 frame. No legacy print substitution."""

from __future__ import annotations

import json
from hashlib import sha256
from math import isfinite
from pathlib import Path

from oasis_control.measurement.support import Row
from oasis_control.train import station_grade


_RAW: bytes = Path(__file__).with_name("contact.json").read_bytes()
DIGEST: str = sha256(_RAW).hexdigest()
SPEC: Row = json.loads(_RAW)
if (
    DIGEST != "1b3de3274a7213a18c7c600af73e1a53e9ffd1eff0831cc140261bdb16f73512"
    or SPEC["schema"] != "oasis.station.contact/1"
):
    raise ValueError("Incompatible Station camera registration")

SPAN: tuple[float, float] = tuple(SPEC["observed_span_m"])


def paired(survey: str, intrinsics: bytes) -> bool:
    """Both original optics and installed T0 geometry must match."""
    return bool(
        survey == SPEC["survey"]
        and sha256(intrinsics).hexdigest() == SPEC["intrinsics"]
    )


def measurement(raw: Row, stamp: int, fit: Row) -> Row:
    """Keep the physical observation distinct from the local quadratic fit."""
    s: float | None = raw["s_m"]
    # Nearest independent stop for reporting local repeatability only.
    # Endpoint protection uses the worst screen and a separate error charge
    nearby: Row | None = (
        min(
            SPEC["residuals"],
            default=None,
            key=lambda r: abs(r["reference_m"] - float(raw["s_m"])),
        )
        if s is not None
        else None
    )
    return dict(
        raw,
        ns=stamp,
        survey=SPEC["survey"],
        registration=DIGEST,
        fit=fit,
        nearest=nearby,
        placement_estimate_m=SPEC["placement_estimate_m"],
        shared_parameter_key=DIGEST,
        absolute_covariance=None,
        supported=s is not None and SPAN[0] <= s <= SPAN[1],
    )


def position(view: Row) -> float:
    """Unfiltered positive-left rear contact in T0 millimetres."""
    r: Row = view.get("contact") or {}
    s: float | None = r.get("s_m")
    if not (
        view.get("kind") == "station"
        and view.get("pipeline_valid") is True
        and view.get("clear") is False
        and view.get("rear_m") is None
        and view.get("registration_valid") is False
        and view.get("track_survey")
        == station_grade.SURVEY
        == r.get("survey")
        == SPEC["survey"]
        and r.get("registration") == DIGEST
        and r.get("ns") == view.get("ns")
        and r.get("status") == "observed"
        and r.get("supported") is True
        and (r.get("grid") or {}).get("aligned") is True
        and type(s) in (int, float)
        and s is not None
        and isfinite(s)
        and SPAN[0] <= s <= SPAN[1]
    ):
        raise ValueError("Need unique direct Station T0 rear in calibrated span")
    return s * 1000
