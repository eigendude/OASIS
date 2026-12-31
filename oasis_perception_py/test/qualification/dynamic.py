################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Explicitly synthetic owner summaries, without a pose or tracking algorithm."""

from __future__ import annotations

import argparse
from copy import deepcopy
from pathlib import Path

from oasis_perception.qualification.codec import Record
from oasis_perception.qualification.codec import digest
from oasis_perception.qualification.codec import encode
from oasis_perception.qualification.loading import FIELDS
from oasis_perception.qualification.loading import Segment
from oasis_perception.qualification.loading import activate
from oasis_perception.qualification.review import bind
from synthetic import samples


def example() -> tuple[Record, Record, Record]:
    base, fresh = samples()
    groups: Record = {
        k: [k + "-independent"] for k in ("near", "far", "sleepers", "print")
    }
    model: Record = {
        "schema": "station.envelope/1",
        "approved": True,
        "synthetic": True,
        "physical": base["physical"],
        "qualification": digest(base),
        "construction": "mock/installation",
        "association": "mock/vehicle",
        "camera": "station",
        "world": base["ids"]["world"],
        "survey": base["ids"]["survey"],
        "basis": "mock/ordered-effects",
        "owner_review": "mock/review",
        "until_ns": 500,
        "max_age_ns": 20,
        "joint_domain_verified": True,
        "closure_verified": True,
        "training": ["cycle/" + str(i) for i in range(4)],
        "excluded": ["independent/1"],
        "unload_checks": ["return/1"],
        "cycle": {
            "influence": [0.0, 1.0, 0.0, 1.0],
            "time_s": [0.0, 1.0, 2.0, 3.0],
            "step": 1,
        },
        "phases": ["loading", "loaded", "unloading", "clear"],
        "return_verified": True,
        "held_verified": True,
        "independent_truth": True,
        "unknown": [],
        "condition_limit": 20.0,
        "limits": {
            k: ([-0.001, 0.001] if k != "load_N" else [0.0, 1.0]) for k in FIELDS
        },
        "patterns": {
            "mock-span": {
                "visible": [[1.0, 0.0], [1.0, 1.0], [1.0, -1.0]],
                "critical": [[1.0, 0.4], [1.0, -0.2]],
                "independent_profile": "mock/closure",
                "bounded_between": True,
                "domain_m": [0.0, 0.4],
                "fit": ["fit-a", "fit-b", "fit-c"],
                "test": [g[0] for g in groups.values()],
                "held_groups": groups,
            }
        },
    }
    return base, fresh, model


def state(segment: Segment, seq: int, stamp: int) -> Record:
    _, fresh, model = example()
    b: Record = segment.binding
    pattern: Record = model["patterns"]["mock-span"]
    sensor: int = stamp + 10000
    header: int = stamp + 500
    original: str = digest(
        {
            "generation": b["generation"],
            "writer": b["writer"],
            "clock": b["source_clock"],
            "sensor_ns": sensor,
            "header_ns": header,
        }
    )
    bounds: Record = {k: [0.0, 0.0] for k in FIELDS}
    v: float = (seq % 4) * 0.0002
    bounds["vertical_m"] = [v, v + 0.00005]
    bounds["load_N"] = [0.3, 0.4]
    return {
        "binding": b,
        "schema": "station.support/1",
        "original": original,
        "sequence": seq,
        "sensor_ns": sensor,
        "header_ns": header,
        "exposure_review_ns": [stamp, stamp + 1],
        "receipt_ns": stamp + 2,
        "until_ns": stamp + 18,
        "post_confirmation": True,
        "continuous": True,
        "permanent_change": False,
        "construction": model["construction"],
        "packet": digest({"mock": original}),
        "state": digest({"at": original, "bounds": bounds}),
        "effect_record": "mock/signed-bounds",
        "joint_bounds": True,
        "unknown": [],
        "phase": "loaded",
        "owner_pass": True,
        "independent_camera": True,
        "measurement_origin": "direct_material",
        "native_mask": "mock/mask",
        "terminal_verified": True,
        "masked": [],
        "ambiguous": False,
        "extrapolated": False,
        "minimum_bilateral": 11,
        "native": fresh["occupied"]["native"],
        "decoded": fresh["occupied"]["decoded"],
        "pattern": "mock-span",
        "profile": pattern["independent_profile"],
        "profile_valid": True,
        "footprint_m": [0.12, 0.3],
        "visible_span_m": [0.032, 0.384],
        "both_axles": True,
        "interior_bounded": True,
        "fit": pattern["fit"],
        "test": pattern["test"],
        "held_groups": pattern["held_groups"],
        "fit_pixels": [original + "/fit"],
        "held_pixels": [original + "/check"],
        "independence_verified": True,
        "bounds": bounds,
        "centre_m": [0.168, 0.17],
        "edge_m": [0.136, 0.138],
    }


def renew(fresh: Record) -> Record:
    item: Record = deepcopy(fresh)
    for k in ("epoch", "generation", "lock", "stripe", "contact"):
        item["ids"][k] += "-new"
    item["binding"] = bind(item)
    item["observed_ns"] += 230
    item["from_ns"] += 230
    item["until_ns"] = 495
    for k in ("proposal", "confirmation", "clear", "occupied"):
        block: Record = item[k]
        block["binding"] = item["binding"]
        block["exposures"] = [x + "-new" for x in block["exposures"]]
        block["stamps_ns"] = [t + 230 for t in block["stamps_ns"]]
    for cell in item["cells"].values():
        cell["binding"] = item["binding"]
        cell["source_key"] += "-new"
    return item


def scenario() -> Record:
    base, fresh, model = example()
    pin: str = digest(model)
    first, segment = activate(base, fresh, 201, 1, "now", model, pin, "sensor")
    if not segment:
        raise ValueError(first)
    one: Record = state(segment, 1, 203)
    two: Record = state(segment, 2, 209)
    lost: Record = state(segment, 3, 215)
    lost["interior_bounded"] = False
    reviews: list[Record] = [
        segment.inspect(r, t) for r, t in zip([one, two, lost], [205, 211, 217])
    ]
    stale: Record = segment.inspect(state(segment, 4, 220), 222)
    replacement: Record = renew(fresh)
    again, new = activate(
        base, replacement, 431, 230, "now-new", model, pin, "sensor", stale
    )
    if not new:
        raise ValueError(again)
    recovered: Record = state(new, 1, 432)
    final: Record = new.inspect(recovered, 434)
    return {
        "synthetic": True,
        "model": model,
        "certificate": base,
        "fresh": fresh,
        "new": replacement,
        "observations": [one, two, lost, recovered],
        "decisions": [first, *reviews, stale, again, final],
    }


if __name__ == "__main__":
    parser: argparse.ArgumentParser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    args: argparse.Namespace = parser.parse_args()
    with args.output.open("xb") as out:
        out.write(encode(scenario()))
