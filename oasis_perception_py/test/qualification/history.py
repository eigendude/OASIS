################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Replay sealed legacy controls at their archived evidence layer."""

from __future__ import annotations

import csv
import gzip
import importlib
import json
import sys
from collections import Counter
from hashlib import sha256
from pathlib import Path
from typing import Any

import numpy as np
from oasis_perception.qualification.codec import Record
from oasis_perception.qualification.codec import decode
from oasis_perception.qualification.exports import lines
from oasis_perception.qualification.geometry import J76
from oasis_perception.qualification.geometry import check
from oasis_perception.world.archive import digest
from oasis_perception.world.archive import replay
from oasis_perception.world.archive import resolve


def table(p: Path) -> list[Record]:
    with p.open() as f:
        return list(csv.DictReader(f))


def world(root: Path) -> Record:
    identity: Record = decode((root / "identity.json").read_bytes())
    check(
        sha256((root / "SHA256SUMS").read_bytes()).hexdigest()
        == "5ba20112ecc39ff3e8ff34c89e51b40b278ebcbbb1a4e8879c76213f7f81cea5"
        and sha256((root / "world.db").read_bytes()).hexdigest()
        == identity["file_sha256"],
        "World transfer mismatch",
    )
    revision, data = replay(root / "world.db", identity["revision"])
    check(
        revision == identity["revision"]
        and data["world"]["survey"] == J76
        and data["world"]["calibration"] == identity["installation"]
        and data["mounts"] == {},
        "Unexpected world state",
    )
    check(digest(data["world"]) == identity["world"], "World content")
    board = resolve(data["world"], "board")
    corrected = resolve(data["world"], "board", "station")
    return dict(
        identity,
        view_shift_m=float(np.linalg.norm(corrected.mean[:3, 3] - board.mean[:3, 3])),
    )


def native(folder: Path) -> Record:
    """Call the owner's intake unchanged, with a synthetic proof cache."""
    runtime: Path = folder / "repo/travel/runtime"
    fixtures: Path = folder / "samples/v1"
    for f, pin in [
        (
            runtime / "transport.py",
            "88bee32523344cd54f86efce6b8fcdc4d82469a89999b197ce0f39e3f2f4d25f",
        ),
        (
            runtime / "registration.py",
            "21c1eada64f8c4f4d6004528d4593379e0f4e1b531258b5b01d2408576eb31ba",
        ),
        (
            fixtures / "synthetic.jsonl",
            "876498edddda0e53ab8f3a2973d681a86811e93cf45a169f5f453f10e85ac0a5",
        ),
        (
            fixtures / "gapped.jsonl",
            "19fbfa1507874e3c60311325e153c2df4ba204dc456585d90c059a5262c5e29d",
        ),
    ]:
        check(sha256(f.read_bytes()).hexdigest() == pin, "Native fixture pin")
    sys.path.insert(0, str(runtime))
    owner: Any = importlib.import_module("transport")
    sys.path.pop(0)
    check(
        Path(owner.__file__).resolve() == (runtime / "transport.py").resolve(),
        "Wrong intake",
    )
    packets: list[bytes] = (fixtures / "synthetic.jsonl").read_bytes().splitlines()
    rows: list[Record] = list(map(decode, packets))
    deadlines: dict[str, int] = {
        owner.identity(r["to"]): r["to"]["expires_ns"] for r in rows if r["valid"]
    }
    relay: str = "c" * 32
    reader: Any = owner.Intake(
        rows[0]["basis"], relay, lambda key, t: t < deadlines.get(key, 0), fixture=True
    )
    verdicts: list[bool] = []
    for row, packet in zip(rows, packets):
        receipt: int = row["to"]["original_received_ns"]
        result: Record | None = reader.read(packet, relay, receipt, receipt)
        verdicts.append(result is not None)
        if result:
            check(
                result["packet"] == packet
                and result["sha256"] == sha256(packet).hexdigest(),
                "Wrong receipt",
            )
    check(verdicts == [True] * 4 + [False, True, True], "Expected withdrawal")
    archive: list[Record] = lines(fixtures / "gapped.jsonl")
    check(
        all(r["basis"]["boot"] is None and r["motion"] is None for r in archive),
        "Gapped source scope",
    )
    try:
        owner.Intake(archive[0]["basis"], relay, lambda k, t: False)
    except ValueError:
        return {"synthetic": verdicts, "gapped": len(archive), "station_binding": False}
    raise ValueError("Archive bound to Station")


def histories(v: Path) -> Record:
    """Independent populations. Never pool denominators across these views."""

    def folder(suffix: str) -> Path:
        (p,) = v.glob("2026*-" + suffix)
        return p

    out: Record = {"native": native(folder("Station-native"))}
    out["prior_support"] = Counter(r["camera"] for r in table(v / "support.csv"))
    out["legacy_groups"] = {}
    for folder_name, filename in {
        "20261222T055700Z": "annotations.csv",
        "20261222T221717Z": "annotations.csv",
        "20261222T232942Z": "frames.csv",
        "20261223T010429Z": "direct.csv",
        "20261223T021338Z": "replay.csv",
        "20261223T041827Z": "exposures.csv",
        "20261223T184513Z": "exposures.csv",
        "20261223T204737Z": "bundle.csv",
        "20261223T222836Z": "audit.csv",
        "20261224T095751Z": "frame-index.csv",
    }.items():
        original: Path = v / folder_name / filename
        with original.open() as source:
            census: Counter[str] = Counter(
                row.get("camera", "undifferentiated") for row in csv.DictReader(source)
            )
        out["legacy_groups"][folder_name] = {
            "file": filename,
            "sources": census,
            "sha256": sha256(original.read_bytes()).hexdigest(),
            "reason": "pre-J76",
        }
    out["historical_interruption"] = (
        (v / "20261222T070543Z/measurements.txt").read_text().splitlines()[:2]
    )
    out["other_view"] = decode(
        (v / "20261226-Hallway-Station/registration.json").read_bytes()
    )["Station"]["stamp_ns"]
    out["legacy_corners"] = len(table(v / "Station/corners.csv"))
    out["2L12"] = decode((folder("2L12-Station") / "paired.json").read_bytes())[
        "status"
    ]
    out["2L13"] = Counter(
        r["calibration"]
        for r in table(folder("2L13-Station") / "qualified-exposures.csv")
    )
    out["2L14_posteriors_excluded"] = Counter(
        r["revision"] for r in table(folder("2L14-Motion") / "horizons.csv")
    )
    for name in ("Station-registration", "Station-12V"):
        rows: list[Record] = table(folder(name) / "frames.csv")
        out[name] = {
            "total": len(rows),
            **{
                key: sum(
                    float(r[key + "_max_px"]) <= 2
                    and float(r[key + "_median_px"]) <= 0.8
                    and float(r[key + "_min_contrast"]) >= 20
                    for r in rows
                )
                for key in ("old", "corrected")
            },
        }
    for series in ("history", "current"):
        views: list[Record] = lines(folder("Station-td5") / (series + ".jsonl"))
        out[series] = Counter(
            (
                str(r["view"].get("track_survey"))[:8]
                + "/"
                + str(r["view"].get("registration_valid"))
            )
            for r in views
        )
    out["passage"] = {}
    for path in sorted(folder("2J21-passage").glob("*.jsonl.gz")):
        with gzip.open(path) as stream:
            out["passage"][path.stem] = Counter(
                str(r.get("reg")) + "/" + str(r.get("occ"))
                for r in map(json.loads, stream)
            )
    frames: list[Record] = table(
        folder("Station-localization") / "results/board-only.csv"
    )
    out["board_only"] = Counter(r["0grid"] + "/" + r["1grid"] for r in frames)
    for mode in ("baseline", "frozen", "recovered"):
        records: list[Record] = table(
            folder("Station-rail") / f"results/{mode}-replay.csv"
        )
        out[mode] = Counter(r["aligned"] + "/" + r["clear"] for r in records)
    fits: Record = decode(
        (folder("Station-features") / "results/board.json").read_bytes()
    )
    out["board_sensitivity"] = {
        k: {tag: r["metrics"] for tag, r in models.items()}
        for k, models in fits.items()
    }
    out["cruise"] = {}
    for burst in sorted((folder("Station-cruise") / "bursts").iterdir()):
        f: Path = burst / "results" / (burst.name + "-optical.jsonl")
        out["cruise"][burst.name] = (
            Counter(
                str(r.get("status"))
                + "/"
                + str((r.get("pose") or {}).get("rail_valid"))
                for r in lines(f)
            )
            if f.exists()
            else "no sidecar"
        )
    u: Path = folder("Station-U32")
    out["controls"] = {}
    for site in ("p0", "p00", "p03"):
        control: list[Record] = lines(
            u / "controls/results" / site / "production.jsonl"
        )
        out["controls"][site] = Counter(
            str(r["decoded_clear"]) + "/" + str(r["native_reason"]) for r in control
        )
    out["contrast"] = {}
    for label in (
        "p03",
        "p120",
        "p144r",
        "p144lit",
        "p208",
        "p208lit",
        "fresh",
        "lateral",
    ):
        visible: list[Record] = [
            r for r in lines(u / "results/visible.jsonl") if r["k"] == label
        ]
        if visible:
            out["contrast"][label] = {
                route: float(np.median([r[route]["contrast"] for r in visible]))
                for route in ("raw", "codec")
            }
    continuous: list[Record] = lines(u / "results/continuous.jsonl")
    out["continuous"] = {
        "n": len(continuous),
        "valid": sum(r["valid"] for r in continuous),
        "min_contrast": min(r["contrast"] for r in continuous),
        "peak_px": max(r["worst_px"] for r in continuous),
    }
    return out
