################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Offline evidence reuse across motor installations. No operational authority."""

from __future__ import annotations

from typing import Any

from .codec import Record
from .codec import digest
from .geometry import check
from .review import PARENTS
from .review import decision
from .review import interval
from .review import names


def components(row: Record, installed: Record) -> dict[str, str]:
    """Separate nominal optical dependencies from actual fitted truck and load."""
    ids: Record = row["ids"]
    motor: str = installed["motor"]
    check(motor in {f"{i:02}" for i in range(1, 10)}, "Unknown inventory motor")
    groups: dict[str, tuple[str, ...]] = {
        "lens": PARENTS["optics"],
        "camera": PARENTS["board"] + ("pose", "mount_revision"),
        "rail": PARENTS["rail"] + ("placement", "track_revision", "placement_id"),
        "boxcar": PARENTS["body"] + ("feature", "axis", "rear_model"),
    }
    result: dict[str, str] = {}
    for key, fields in groups.items():
        values: Record = {name: ids[name] for name in fields}
        if key == "lens":
            values["K"] = row["lens_matrix"]
        result[key] = digest(values)

    def subset(keys: tuple[str, ...]) -> Record:
        values: Record = {k: installed[k] for k in keys}
        check(
            all(isinstance(v, str) and v.strip() for v in values.values()),
            "Missing physical identity",
        )
        return values

    truck: Record = subset(
        ("motor", "unit", "mount", "wheels", "coupler", "load", "heading")
    )
    result["mount"] = digest(dict(truck, boxcar=result["boxcar"]))
    electrical: Record = subset(
        ("pickups", "polarity", "wiring", "meters", "driver", "condition")
    )
    result["dynamics"] = digest(dict(electrical, mount=result["mount"]))
    return result


def _label(value: Any) -> bool:
    return isinstance(value, str) and bool(value.strip())


def reuse(
    base: Record,
    fresh: Record,
    now_ns: int,
    start_ns: int,
    epoch: str,
    installed: Record,
    policy: Record,
    witness: Record,
) -> Record:
    """Screen trusted owner exports. Never issue a certificate or inherit dynamics.

    The original checker is authoritative. An independently reviewed physical
    envelope and a setup observation are separate inputs. Numeric limits are
    supplied by the original reviewer, never inferred from the replacement.
    """
    result: Record = {
        "action": "hold",
        "motion": False,
        "release": False,
        "electrical": "unverified",
        "dynamics": "expired",
        "reason": "",
    }
    try:
        proof: Record = decision(base, fresh, now_ns, start_ns, epoch)
        result["optical"] = proof
        check(
            proof["action"] in {"automatic", "combined", "camera", "railway"},
            proof["reason"] or "Outstanding optical evidence",
        )
        identity: Record = components(fresh, installed)
        result["components"] = identity
        check(
            policy["qualification"] == digest(base)
            and policy["boxcar"] == identity["boxcar"]
            and _label(policy["review"])
            and policy["accepted"] is True,
            "Unreviewed mechanical envelope",
        )
        check(
            witness["installation"] == digest(installed)
            and witness["policy"] == digest(policy)
            and witness["binding"] == proof["registration"]
            and witness["epoch"] == epoch
            and witness["clock"] == fresh["clock"]
            and _label(installed["installation"])
            and _label(witness["setup_record"])
            and witness["setup_record"] != witness["unit_evidence"]
            and _label(witness["unit_evidence"])
            and witness["identified"] is True
            and witness["identity"] == installed["unit"]
            and witness["inventory"] == installed["motor"]
            and witness["withdrawn"] is False,
            "Unbound motor or setup",
        )
        check(
            all(
                type(witness[k]) is int
                for k in ("installed_ns", "observed_ns", "until_ns")
            )
            and start_ns <= witness["installed_ns"] <= fresh["from_ns"]
            and fresh["from_ns"] <= witness["observed_ns"] <= now_ns
            and now_ns < witness["until_ns"],
            "Stale installation or optical proof",
        )
        sources: set[str] = names(witness["independent"])
        used: set[str] = names(base["references"]) | names(base["sources"])
        for exposures in proof["exposures"].values():
            used.update(names(exposures))
        used.update(names(policy["sources"]))
        check(
            not sources.intersection(used)
            and witness["independent_datum"] is True
            and witness["unit_evidence"] not in used,
            "Circular mechanical reference",
        )
        modes: set[str] = {
            "offset",
            "axle_spacing",
            "rolling_radius",
            "side",
            "band_height",
            "front_extent",
            "rear_extent",
        }
        limits: Record = policy["bounds_m"]
        checks: Record = witness["bounds_m"]
        check(set(limits) == modes and set(checks) <= modes, "Mechanical schema")
        unresolved: list[str] = []
        for mode in sorted(modes):
            low, high = interval(limits[mode])
            if mode not in checks:
                unresolved.append(mode)
                continue
            left, right = interval(checks[mode])
            check(
                right >= low and left <= high,
                "Incompatible geometry " + mode,
            )
            if left < low or right > high:
                unresolved.append(mode)
        check(witness["unknown"] == [], "Unresolved mechanical systematic")
        result.update(
            installation=digest(installed),
            policy=digest(policy),
            witness=digest(witness),
            until_ns=min(proof["until_ns"], witness["until_ns"]),
            unresolved=unresolved,
            action="observe" if unresolved else "review_geometry",
        )
    except (ValueError, TypeError, KeyError, AttributeError, OverflowError) as exc:
        result["reason"] = str(exc)
    return result
