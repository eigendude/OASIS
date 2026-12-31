################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Observational only. No learning output can be used as a certificate."""

from __future__ import annotations

from .codec import Record
from .codec import digest
from .geometry import check
from .review import names


def opportunities(rows: list[Record]) -> Record:
    """Find distinct independent checks in an ordered, attended archive."""
    checks: list[Record] = []
    rejected: list[Record] = []
    diagnostics: list[str] = []
    consumed: set[str] = set()
    previous: Record | None = None
    crossings: list[Record] = []
    for row in rows:
        try:
            key: str = digest(row)
            check(row["attended"] is True and row["valid"] is True, "withdrawal")
            if row["kind"] in ("flow", "decoded", "drift"):
                diagnostics.append(key)
                previous = None
                continue
            check(
                row["kind"] in ("wheel_sleeper", "independent_view")
                and row["origin"] == "raw",
                "circular estimate",
            )
            pixels: set[str] = names(row["pixels"])
            witness: set[str] = names(row["witness_pixels"])
            check(
                not pixels & witness and not consumed & (pixels | witness),
                "shared pixels",
            )
            check(
                type(row["ns"]) is int
                and 0 < row["ns"] < row["until_ns"]
                and row["registration"]
                and row["effects"]
                and "unknown" in row,
                "unbound or expired",
            )
            check(
                row["phase"] in ("before", "crossing", "after")
                and (row["phase"] == "crossing" or row["rest_verified"] is True),
                "no independent rest",
            )
            lo, hi = row["rear_mm"]
            check(lo <= hi, "rear interval")
            if (
                previous
                and previous["registration"] == row["registration"]
                and (
                    previous["phase"] == row["phase"] == "crossing"
                    and 0 < row["ns"] - previous["ns"] <= 200000000
                    and row["ns"] < previous["until_ns"]
                )
            ):
                a, b = previous["rear_mm"]
                if (a > 42 and hi < 38) or (b < 38 and lo > 42):
                    crossings.append(
                        {
                            "direction": "decreasing" if a > 42 else "increasing",
                            "endpoints": [digest(previous), key],
                        }
                    )
            checks.append({"source": key, "observation": row})
            consumed.update(pixels | witness)
            previous = row
        except (ValueError, KeyError, TypeError) as exc:
            previous = None
            rejected.append(
                {
                    "index": len(rejected) + len(diagnostics) + len(checks),
                    "reason": str(exc),
                }
            )
    return {
        "checks": checks,
        "diagnostics": diagnostics,
        "rejected": rejected,
        "crossings": crossings,
        "qualification": False,
        "release": False,
    }


def impacted(events: list[Record], dependency: str) -> list[Record]:
    """Fan a withdrawal out to every dependent historical verification."""
    result: list[Record] = []
    for row in events:
        if dependency in {
            row["qualification"],
            row["binding"],
            *row["ids"].values(),
            *[
                k
                for kind in ("proposal", "confirmation", "clear", "occupied")
                for k in row[kind]["exposures"]
            ],
        }:
            result.append(
                {
                    "registration": row["binding"],
                    "epoch": row["ids"]["epoch"],
                    "world": row["ids"]["world"],
                    "dependency": dependency,
                    "evidence": digest(row),
                    "scope": "retire registration",
                    "endpoints": [
                        k
                        for kind in ("proposal", "confirmation", "clear", "occupied")
                        for k in row[kind]["exposures"]
                    ],
                }
            )
    return result
