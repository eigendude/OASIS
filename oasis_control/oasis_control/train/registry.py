################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Content-addressed longitudinal components. Pure standard library."""

from __future__ import annotations

import hashlib
import json
import math
import re
from typing import Any


Row = dict[str, Any]
COMPONENT: str = "oasis.train.component/1"
ASSEMBLY: str = "oasis.train.assembly/1"
PREFIX: dict[str, str] = {
    "motor": "motors",
    "vehicle": "vehicles",
    "consist": "consists",
    "track": "tracks",
    "electrical": "electrical",
    "sensors": "sensors",
    "timing": "timing",
    "effective": "effective",
}


def revision(row: Row) -> str:
    """Hash the canonical JSON with only its own revision omitted."""
    content: Row = {k: v for k, v in row.items() if k != "revision"}
    raw: bytes = json.dumps(
        content,
        sort_keys=True,
        ensure_ascii=True,
        allow_nan=False,
        separators=(",", ":"),
    ).encode()
    return hashlib.sha256(raw).hexdigest()


def signed(row: Row) -> Row:
    """Pin immutable content by digest. This makes no authenticity claim."""
    return {**row, "revision": revision(row)}


def component(
    kind: str,
    name: str,
    data: Row,
    *,
    provenance: str,
    domain: Row,
    status: str,
    dependencies: tuple[Row, ...] = (),
) -> Row:
    """Pin component data and its exact dependency revisions in SI."""
    return signed(
        {
            "schema": COMPONENT,
            "id": PREFIX[kind] + "/" + name,
            "kind": kind,
            "data": data,
            "dependencies": {r["id"]: r["revision"] for r in dependencies},
            "provenance": provenance,
            "domain": domain,
            "status": status,
        }
    )


def assembly(name: str, parts: list[Row]) -> Row:
    """Build a deterministic, uncommissioned snapshot for replay."""
    doc: Row = signed(
        {
            "schema": ASSEMBLY,
            "id": name,
            "components": sorted(parts, key=lambda r: r["id"]),
            "commissioned": False,
        }
    )
    resolve(doc)
    return doc


def _number(value: Any, positive: bool = False) -> None:
    if (
        type(value) not in (float, int)
        or not math.isfinite(value)
        or value < 0
        or (positive and not value)
    ):
        raise ValueError("invalid SI magnitude")


def _layout(parts: dict[str, Row], groups: dict[str, list[str]]) -> None:
    layout: Row = parts[groups["consist"][0]]
    data: Row = layout["data"]
    cars: set[str] = set()
    used: set[str] = set()
    vehicles: set[str] = set()
    for row in data["units"]:
        key: str = row["vehicle"]
        serial: str = row["id"]
        if (
            not isinstance(serial, str)
            or not serial
            or serial in cars
            or key not in groups.get("vehicle", [])
        ):
            raise ValueError("invalid vehicle identity")
        cars.add(serial)
        vehicles.add(key)
        if type(row["rear_offset_m"]) not in (int, float) or not math.isfinite(
            row["rear_offset_m"]
        ):
            raise ValueError("invalid reference offset")
        _number(row["payload_kg"])
        _number(parts[key]["data"]["chord_m"], True)
        if row["id"] == data["tracked"] and row["rear_offset_m"] != 0:
            raise ValueError("tracked rear is the origin")
        for mount in row["mounts"]:
            motor: str = mount["motor"]
            if (
                motor in used
                or motor not in groups.get("motor", [])
                or type(mount["orientation"]) is not int
                or mount["orientation"] not in (-1, 1)
                or type(mount["connected"]) is not bool
            ):
                raise ValueError("unknown, repeated or incompatible motor")
            if parts[motor]["data"]["identity"] != motor.split("/")[1]:
                raise ValueError("conflicting motor identity")
            _number(mount["offset_m"])
            used.add(motor)
    if (
        data["tracked"] not in cars
        or set(groups.get("motor", [])) != used
        or set(groups["vehicle"]) != vehicles
        or set(layout["dependencies"]) != used | vehicles
    ):
        raise ValueError("consist membership mismatch")
    if "effective" in groups:
        effective: Row = parts[groups["effective"][0]]
        m: Row = effective["data"]["profile"]
        if (
            set(effective["dependencies"]) != set(parts) - {effective["id"]}
            or m["revision"] != effective["data"]["model_revision"]
            or len(cars) != 1
            or used != {"motors/" + m["motor"]}
            or data["units"][0]["payload_kg"]
            or not data["units"][0]["mounts"][0]["connected"]
            or data["units"][0]["mounts"][0]["orientation"] != 1
        ):
            raise ValueError("effective fit incompatible with assembly")
        for field in (
            "full_v",
            "parameters",
            "conditional_covariance",
            "covariance_order",
            "powered_only",
        ):
            if field not in m:
                raise ValueError("missing effective parameter support")
        _number(m["full_v"], True)


def resolve(document: Row) -> dict[str, Row]:
    """Check hashes, component graph and bindings. Return by ID, never default."""
    try:
        if (
            document["schema"] != ASSEMBLY
            or document["revision"] != revision(document)
            or document["commissioned"] is not False
            or not re.fullmatch(r"[A-Za-z0-9_-]+", document["id"])
        ):
            raise ValueError("assembly schema, digest or approval")
        parts: dict[str, Row] = {}
        groups: dict[str, list[str]] = {}
        for r in document["components"]:
            k: str = r["kind"]
            identity: str = r["id"]
            if (
                r["schema"] != COMPONENT
                or r["revision"] != revision(r)
                or identity in parts
                or not re.fullmatch(PREFIX[k] + r"/[A-Za-z0-9_-]+", identity)
            ):
                raise ValueError("invalid component header")
            if (
                r["status"]
                not in ("synthetic", "calibrated", "provisional", "unidentified")
                or not isinstance(r["provenance"], str)
                or not r["provenance"]
                or any(
                    not isinstance(r[f], dict)
                    for f in ("domain", "dependencies", "data")
                )
            ):
                raise ValueError("missing provenance or invalid component data")
            groups.setdefault(k, []).append(identity)
            parts[identity] = r
        for group in ("consist", "electrical", "track", "sensors", "timing"):
            if len(groups.get(group, [])) != 1:
                raise ValueError("missing or ambiguous context")
        if len(groups.get("effective", [])) > 1:
            raise ValueError("ambiguous effective fit")
        for part in parts.values():
            if any(
                parts[ref]["revision"] != h for ref, h in part["dependencies"].items()
            ):
                raise ValueError("stale component dependency")
        _layout(parts, groups)
        return parts
    except (TypeError, AttributeError, IndexError, KeyError, OverflowError) as exc:
        raise ValueError("invalid assembly data") from exc


def invalidated(old: Row, new: Row) -> list[str]:
    """List all changed pins for targeted revalidation and approval expiry."""
    a: dict[str, Row] = resolve(old)
    b: dict[str, Row] = resolve(new)
    return sorted(k for k in a.keys() | b.keys() if a.get(k) != b.get(k))
