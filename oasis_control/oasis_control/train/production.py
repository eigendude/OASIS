# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Immutable production binding. Registry integrity alone grants no authority."""

from __future__ import annotations

import json
from functools import lru_cache
from pathlib import Path

from oasis_control.measurement.support import Row
from oasis_control.train import regulation
from oasis_control.train import station_grade
from oasis_control.train.drive_profile import PROFILE
from oasis_control.train.registry import resolve


ASSEMBLY: str = "77efe8e3cca85e880d0a882f6b1d6e68626d8a450aa211457eb90fbfddab689c"
TIMING_REVISION: str = (
    "b84d6b6434bfd9891e1b7d84530379f114d63a28d14d4d5130c1132fe7abbbfd"
)


def validate(doc: Row) -> dict[str, Row]:
    """Require one reviewed assembly including its exact dependencies."""
    parts: dict[str, Row] = resolve(doc)
    if doc["revision"] != ASSEMBLY or doc["id"] != "yellow-m01":
        raise ValueError("Unreviewed train configuration")
    effective: Row = parts["effective/yellow-m01"]["data"]
    p: Row = effective["profile"]
    if not (
        parts["motors/01"]["data"]["identity"] == p["motor"] == "01"
        and p["consist"] == "motor01-yellow-dual"
        and parts["electrical/station"]["data"]["equipment_sha256"]
        == PROFILE["equipment_sha256"]
        and parts["sensors/current"]["data"]["calibration"] == PROFILE["calibration"]
        and parts["tracks/current"]["data"]["controller_sha256"] == station_grade.DIGEST
        and parts["tracks/current"]["data"]["track_sha256"] == regulation.GEOMETRY
        and parts["timing/current"]["data"]["revision"]
        == p["timing_revision"]
        == TIMING_REVISION
        and effective["model_revision"] == p["revision"] == regulation.MODEL
        and p["powered_only"] is True
    ):
        raise ValueError("Incompatible velocity installation")
    return parts


@lru_cache(maxsize=1)
def installed() -> dict[str, Row]:
    """Resolve once per process. A release change requires a new process."""
    return validate(
        json.loads(Path(__file__).with_name("yellow-m01.json").read_bytes())
    )


def configuration(selection: str | None = None) -> Row:
    """Select per request. No persistent operator or actuator state change."""
    if selection is not None and selection != ASSEMBLY:
        raise ValueError("Speed configuration unavailable")
    parts: dict[str, Row] = installed()
    return {
        "assembly_revision": ASSEMBLY,
        "consist": "consists/yellow-m01",
        "motors": ["01"],
        "components": {k: v["revision"] for k, v in parts.items()},
        "model_revision": regulation.MODEL,
        "controller": regulation.CONTROLLER,
        "controller_revision": regulation.ADAPTER,
        "timing_revision": TIMING_REVISION,
        "timing_sha256": regulation.TIMING,
        "geometry_sha256": regulation.GEOMETRY,
        "commissioned_m_s": [v / 1000 for v in regulation.COMMISSIONED],
        "pilot_m_s": [v / 1000 for v in regulation.PILOTS],
    }
