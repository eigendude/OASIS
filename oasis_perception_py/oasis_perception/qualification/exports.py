################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Read-only Station/1 adapter for the frozen XY and joint-aperture exports."""

from __future__ import annotations

from hashlib import sha256
from pathlib import Path

import numpy as np
from oasis_perception.train.rear_uncertainty import linearize

from .codec import Record
from .codec import decode
from .geometry import J76
from .geometry import LENS
from .geometry import check
from .geometry import transfer
from .geometry import transforms
from .review import FORBIDDEN
from .review import metric


PATHS: tuple[str, ...] = ("native", "decoded")
# Original four-fit conditional reference-minus-reading interval in mm
ERROR: np.ndarray = np.array([-2.0614291341713082, 3.858836079462492])


def lines(path: Path) -> list[Record]:
    with path.open("rb") as stream:
        return [decode(line) for line in stream]


def valid(pair: Record) -> bool:
    try:
        for route in PATHS:
            metric(pair[route])
        return True
    except ValueError:
        return False


def compare(spec: Record, reading: Record, predicted: Record) -> Record:
    """Check each producer rear against both raw feature and physical mark."""
    check(reading["status"] == "direct", "No direct producer coordinate")
    xyz, j = linearize(spec, reading["u_px"], reading["v_px"])
    truth: np.ndarray = 1000 * np.array(
        [reading[k] for k in ("edge_m", "side_y_m", "rear_m")]
    )
    check(
        np.allclose(xyz, truth, rtol=0, atol=1.0e-6), "Producer/calculator disagreement"
    )
    rear: float = float(truth[2])
    lo, hi = predicted["box_mm"]
    a, b = rear + ERROR
    return {
        "rear_mm": rear,
        "delta_mm": rear - predicted["rear_mm"],
        "point": bool(lo <= rear <= hi),
        "nominal": bool(a <= predicted["rear_mm"] <= b),
        "overlap": bool(max(a, lo) <= min(b, hi)),
        "full": bool(a <= lo and hi <= b),
        "miss_mm": float(max(0.0, a - lo, hi - b)),
        "rear_jacobian": j[2].tolist(),
    }


def replay(folder: Path, sidecar: Path, pilot: bool = False) -> Record:
    """Exact joins on original stamps with separate decoded identity."""
    raw: bytes = (folder / "candidate.json").read_bytes()
    contact: str = sha256(raw).hexdigest()
    spec: Record = decode(raw)
    lock: Record = decode((folder / "lock.json").read_bytes())
    _, t = transforms(spec)
    check(
        contact not in FORBIDDEN
        and spec["stationary_lock"] == lock["revision"]
        and lock["survey"] == J76
        and spec["placement_id"] == lock["placement_id"]
        and np.array_equal(lock["xyz_mm"], t[:3, 3])
        and np.array_equal(t[:3, :3], np.eye(3))
        and lock["model"] == "station-plane-xy-v1"
        and 0 <= lock["held_out_px"] <= 2,
        "Wrong candidate, survey, lock or omitted-sleeper failure",
    )
    scored: list[Record] = lines(sidecar)
    observed: list[Record] = lines(
        folder / ("measurements.jsonl" if pilot else "observed.jsonl")
    )
    producers: list[Record] = lines(folder / "production.jsonl")
    check(len(scored) == len(producers) == len(observed) == 45, "Incomplete block")
    ref: Record = scored[0]["reference"]
    predicted: Record = transfer(spec, ref["wheel_x_mm"])
    check(
        np.allclose(
            [predicted["rear_mm"], *predicted["box_mm"]],
            1000 * np.array([ref["rear_m"], *ref["bounds_m"]]),
            rtol=0,
            atol=1.0e-8,
        ),
        "Wheel mark or axis mismatch",
    )
    prior: int = lock["last_ns"]
    rows: list[Record] = []
    for label, original, pair in zip(scored, producers, observed):
        if pilot:
            pair = pair["observed"]
        ns: int = original["ns"]
        check(
            prior < ns == label["exposure_ns"] == label["decoded"]["exposure_ns"]
            and label["generation"] == lock["generation"] == spec["stream_generation"]
            and label["registration"] == contact
            and label["reference"] == ref
            and label["survey"] == J76
            and label["camera_calibration"] == LENS
            and label["stripe_registration"] == scored[0]["stripe_registration"],
            "Stale, reused or conflicting join",
        )
        prior = ns
        ok: bool = valid(pair)
        check(ok == label["pose"]["rail_valid"], "Frozen verdict disagreement")
        row: Record = {"ns": ns, "valid": ok}
        for route in PATHS:
            q: Record = pair[route]
            stripe: Record = original["observations"][route]["stripe"]
            check(
                q["source_ns"] == ns == stripe["ns"]
                and q["revision"] == lock["revision"]
                and q["generation"] == lock["generation"]
                and stripe["survey"] == J76
                and stripe["camera_calibration"] == LENS
                and stripe["calibration"] == contact
                and stripe["support_m"] == label["support_m"]
                and stripe["registration"] == label["stripe_registration"],
                "Producer or geometry identity mismatch",
            )
            if route == "native":
                check(
                    stripe["native_sequence"] == label["sequence"]
                    and stripe["sensor_ns"] == label["sensor_ns"]
                    and stripe["generation"] == label["generation"],
                    "Native lineage",
                )
            scored_path: Record = label if route == "native" else label[route]
            if ok:
                check(
                    scored_path["rear_m"] == stripe["rear_m"]
                    and np.allclose(
                        np.array(scored_path["rear_bounds_m"]) * 1000,
                        stripe["rear_m"] * 1000 + ERROR,
                        rtol=0,
                        atol=1.0e-6,
                    ),
                    "Unmatched rear or bounds",
                )
            row[route] = compare(spec, stripe, predicted)
        rows.append(row)
    return {
        "contact": contact,
        "stripe": scored[0]["stripe_registration"],
        "spec": spec,
        "lock": lock,
        "reference": ref,
        "prediction": predicted,
        "rows": rows,
        "registered": sum(r["valid"] for r in rows),
        "prefix": next((i for i, r in enumerate(rows) if not r["valid"]), len(rows)),
        "absolute_bound": None,
        "qualified": False,
    }
