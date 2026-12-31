################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Optimistic identifiability diagnostic and local-only cost measurements."""

from __future__ import annotations

import json
import timeit
from hashlib import sha256
from pathlib import Path

import numpy as np
from dynamic import example
from dynamic import state
from oasis_perception.qualification.codec import Record
from oasis_perception.qualification.codec import decode
from oasis_perception.qualification.codec import digest
from oasis_perception.qualification.geometry import J76
from oasis_perception.qualification.geometry import check
from oasis_perception.qualification.loading import Segment
from oasis_perception.qualification.loading import activate
from oasis_perception.qualification.loading import observable


def profile() -> Record:
    # Idealized direct height measurements. J3 fixed, linear between knots.
    # A hidden compliance mode can be added without changing any matched pixels.
    visible: np.ndarray = np.array([32.0, 64.0, 352.0, 384.0])
    critical: np.ndarray = 120.0 + np.array([0.0, 48.0, 124.0, 148.0, 160.0])
    knots: np.ndarray = np.array([0.0, 128.0, 256.0])

    def basis(x: np.ndarray) -> np.ndarray:
        return np.maximum(1.0 - np.abs(x[:, None] - knots) / 128.0, 0.0)

    h: np.ndarray = basis(visible)
    g: np.ndarray = basis(critical)
    transform: np.ndarray = g @ np.linalg.pinv(h)
    check(np.allclose(transform @ h, g), "No interpolating design")
    hidden: np.ndarray = np.column_stack([h, np.zeros(len(h))])
    target: np.ndarray = np.column_stack(
        [g, np.maximum(0.0, 1.0 - np.abs(critical - 120.0) / 8.0)]
    )
    roll: np.ndarray = np.column_stack([h, h * 0.0])
    head: np.ndarray = np.column_stack([g, g * 0.020])
    return {
        "assumptions": "Illustrative only. Exact vertical witnesses at four exposed X, fixed J3, linear height, fixed camera. No such measured heights in stationary-v2.",
        "visible_mm": visible.tolist(),
        "material_mm": critical.tolist(),
        "linear": observable(h, g),
        "signed_coefficients": transform.tolist(),
        "worst_unit_box_gain": np.sum(abs(transform), axis=1).tolist(),
        "hidden_120": observable(hidden, target),
        "unknown_bank_from_centres": observable(roll, head),
        "unknown_bank_from_both_heads": observable(
            np.vstack((np.column_stack([h, h]), np.column_stack([h, -h]))),
            np.column_stack([g, g]),
        ),
        "qualification": False,
    }


def cost() -> Record:
    base, fresh, model = example()
    pin: str = digest(model)

    def open_test() -> Segment:
        event, segment = activate(base, fresh, 201, 1, "now", model, pin, "sensor")
        if segment is None:
            raise ValueError(event)
        return segment

    s: Segment = open_test()
    row: Record = state(s, 1, 203)
    result: Record = s.inspect(row, 205)
    check(result["action"] == "supported", "Test fixture withheld")
    token: str = result["support"]
    clock: str = s.binding["review_clock"]

    def use() -> bool:
        return s.eligible(206, clock, token)

    check(use(), "Not eligible")
    extra: Segment = open_test()
    n: int = 12
    samples: list[Record] = [state(extra, i + 1, 203 + 5 * i) for i in range(n)]

    def batch() -> float:
        segment: Segment = open_test()
        t: float = timeit.default_timer()
        for i, r in enumerate(samples):
            v: Record = segment.inspect(r, 205 + i * 5)
            check(v["action"] == "supported", "Unexpected loss")
        return 1e6 * (timeit.default_timer() - t) / n

    quick: list[float] = [
        block * 1e9 / 100000 for block in timeit.repeat(use, number=100000, repeat=9)
    ]
    inspected: list[float] = [batch() for _ in range(9)]
    events: list[float] = [
        block * 1000 / 10 for block in timeit.repeat(open_test, number=10, repeat=9)
    ]
    return {
        "scope": "Synthetic cached inputs on local Mac. Excludes detection, transport, fusion and persistence.",
        "eligible_ns": quick,
        "inspect_us": inspected,
        "activate_ms": events,
        "median_ns": float(np.median(quick)),
        "median_us": float(np.median(inspected)),
        "median_ms": float(np.median(events)),
    }


def owner_negatives() -> list[Record]:
    """Consume 2L.17f sealed synthetic inputs without importing performance work."""
    root: Path = Path.home() / ".local/state/oasis/2L.17f/transfer/rail-v1"
    manifest: bytes = (root / "SHA256SUMS").read_bytes()
    check(
        sha256(manifest).hexdigest()
        == "2583de8d98249291811b08f4875befd27c875c960c6b8af99578eb84be9a0d22",
        "Owner seal",
    )
    for line in manifest.decode().splitlines():
        expected, file = line.split()
        check(
            sha256((root / file).read_bytes()).hexdigest() == expected,
            "Owner fixture digest",
        )
    out: list[Record] = []
    for i, raw_bytes in enumerate((root / "synthetic.jsonl").read_bytes().splitlines()):
        raw: Record = decode(raw_bytes)
        sample: Record = decode(raw["rail_utf8"].encode())
        packet: Record = decode(raw["packet_utf8"].encode())
        e: Record = sample["endpoint"]
        b: Record = sample["binding"]
        check(
            sample["schema"] == "oasis.world.rail-sample/1"
            and b["survey"] == J76
            and packet["fixture"] is True
            and e["uid"] == packet["identity"]
            and e["sequence"] == i
            and sample["source_sha256"]
            == sha256(raw["packet_utf8"].encode()).hexdigest()
            and e["epoch"] == b["epoch"]
            and e["camera"] == b["camera"]
            and sample["received_ns"] < sample["until_ns"],
            "Sample linkage",
        )
        problems: list[str] = list(sample["unresolved"])
        if not sample["axle_bounds_m"]:
            problems.append("Missing joint axle bounds")
        check(
            problems and not sample["axle_bounds_m"] and sample["unresolved"],
            "Unexpected positive fixture",
        )
        out.append(
            {
                "action": "hold",
                "problems": problems,
                "source": sample["source_sha256"],
                "endpoint": e,
                "binding": b,
                "record": sha256(raw["rail_utf8"].encode()).hexdigest(),
            }
        )
    check(len(out) == 3, "Fixture population")
    return out


if __name__ == "__main__":
    print(
        json.dumps(
            {
                "geometry": profile(),
                "cost": cost(),
                "world_negatives": owner_negatives(),
            },
            indent=2,
            allow_nan=False,
        )
    )
