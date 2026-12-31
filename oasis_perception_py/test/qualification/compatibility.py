################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Produce or verify stable 2L.20 fixtures against an independent math checkout."""

from __future__ import annotations

import argparse
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from oasis_perception.qualification.codec import Record
from oasis_perception.qualification.codec import decode
from oasis_perception.qualification.codec import digest
from oasis_perception.qualification.codec import encode
from oasis_perception.qualification.design import SITES
from oasis_perception.qualification.geometry import check
from oasis_perception.qualification.invalidation import Barrier
from oasis_perception.qualification.invalidation import event
from oasis_perception.qualification.ledger import GENESIS
from oasis_perception.qualification.ledger import Ledger
from oasis_perception.qualification.review import decision
from oasis_perception.train.rear_uncertainty import linearize
from synthetic import observation
from synthetic import samples


def cases() -> Record:
    base, reuse = samples()
    changed: Record = samples(4.0, 1.0)[1]
    bad: Record = deepcopy(changed)
    bad["ids"]["bridge"] = "changed"
    delta: Record = deepcopy(changed)
    delta["delta"]["height"] = [-0.01, 0.11]
    target: Record = deepcopy(changed)
    target["modes_mm"]["bias"] = None
    expired: Record = decision(base, reuse, 400, 1, "now")
    check(expired["action"] == "hold", "Expiry")
    exact: Record = deepcopy(reuse)
    exact["held"]["near"]["uv"][0][0] += 2.0
    over: Record = deepcopy(exact)
    over["held"]["near"]["uv"][0][0] = float(
        np.nextafter(exact["held"]["near"]["uv"][0][0], np.inf)
    )
    return {
        "certificate": base,
        "inputs": {
            "reuse": reuse,
            "moved": changed,
            "changed": bad,
            "deformation": delta,
            "target": target,
            "exact": exact,
            "over": over,
        },
        "expected": {
            "reuse": "automatic",
            "moved": "combined",
            "changed": "hold",
            "deformation": "hold",
            "target": "one",
            "exact": "automatic",
            "over": "hold",
        },
    }


def route(review: Record) -> tuple[Record, dict[str, tuple[str, list[str]]]]:
    ids: Record = review["dependencies"]
    binding: Record = {
        "world": ids["world"],
        "association": "mock/vehicle",
        "camera": "station",
        "registration": review["registration"],
        "epoch": ids["epoch"],
        "generation": ids["generation"],
        "source_clock": "mock/sensor",
        "review_clock": review["clock"],
    }
    return binding, {
        "endpoint-id": ("endpoint", ["e1", "e2"]),
        ids["mount_revision"]: ("camera", ["e1", "e2", "e3"]),
        ids["survey"]: ("history", ["e1", "e2", "e3", "other-camera"]),
    }


def record() -> Record:
    fixture: Record = cases()
    review: Record = decision(
        fixture["certificate"], fixture["inputs"]["reuse"], 201, 1, "now"
    )
    binding, links = route(review)
    fixture["binding"] = binding
    fixture["links"] = links
    fixture["events"] = [
        event(
            binding,
            i + 1,
            digest({"withdraw": dependency}),
            dependency,
            scope,
            refs,
            202 + i,
        )
        for i, (dependency, (scope, refs)) in enumerate(links.items())
    ]
    fixture["identity"] = {
        "decision": digest(review),
        "qualification": review["qualification"],
        "registration": review["registration"],
        "physical": review["physical"],
    }
    return fixture


def verify(fixture: Record) -> None:
    base: Record = fixture["certificate"]
    inputs: Record = fixture["inputs"]
    results: Record = {k: decision(base, f, 201, 1, "now") for k, f in inputs.items()}
    check(
        {k: v["action"] for k, v in results.items()} == fixture["expected"],
        "Changed revalidation branch",
    )
    review: Record = results["reuse"]
    check(
        {
            "decision": digest(review),
            "physical": review["physical"],
            "registration": review["registration"],
            "qualification": review["qualification"],
        }
        == fixture["identity"],
        "Changed identity",
    )
    check(results["target"]["sites"] == ["120"], "Changed minimum")
    gate: Barrier = Barrier(fixture["binding"], review, fixture["links"])
    applied: list[str] = []

    def apply(body: Record) -> bool:
        applied.append(body["scope"])
        return True

    for now, e in enumerate(fixture["events"], 202):
        response: Record = gate.consume(e, now, apply)
        check(
            response == gate.consume(e, now, apply)
            and response["event"] == e["event"]
            and response["binding"] == fixture["binding"]
            and response["sequence"] == now - 201,
            "Acknowledgement mismatch",
        )
        check(
            gate.eligible(now, "test_ns", review["registration"]) == (now == 202),
            "Retirement",
        )
    check(
        applied == ["endpoint", "camera", "history"], "Duplicate or dropped application"
    )
    with TemporaryDirectory() as tmp:
        path: Path = Path(tmp) / "qualification.db"
        store: Ledger = Ledger(path)
        head: str = GENESIS
        deps: list[str] = []
        for site in SITES:
            head = store.append(head, "observation", observation(site), [])
            deps.append(head)
        cert: str = store.append(head, "certificate", base, deps)
        current: str = store.append(cert, "verification", inputs["reuse"], [cert])
        check(store.evaluate(current, 399, 1, "now")["action"] == "automatic", "Reuse")
        check(store.evaluate(current, 400, 1, "now")["action"] == "hold", "Expiry")
        restored: Ledger = Ledger(path)
        check(
            restored.evaluate(current, 220, 210, "now")["action"] == "hold", "Restart"
        )
        rolled: str = restored.append(
            current, "rollback", {"reason": "compatibility"}, [cert]
        )
        check(
            restored.evaluate(rolled, 221, 210, "now")["action"] == "hold", "Rollback"
        )
        revoked: str = restored.append(
            rolled, "revoke", {"reason": "missing source"}, [deps[0]]
        )
        check(current in restored.read(revoked)[1], "Revocation")


def physical(root: Path) -> Record:
    candidate: Record = decode((root / "candidate.json").read_bytes())
    row: Record = decode((root / "production.jsonl").read_bytes().splitlines()[0])
    stripe: Record = row["observations"]["native"]["stripe"]
    return {
        "spec": candidate,
        "u": stripe["u_px"],
        "v": stripe["v_px"],
        "measured_m": stripe["rear_m"],
        "ns": stripe["ns"],
        "registration": stripe["calibration"],
    }


def numerical(row: Record) -> Record:
    xyz, j = linearize(row["spec"], row["u"], row["v"])
    check(abs(xyz[2] - 1000 * row["measured_m"]) <= 1.0e-6, "Rear replay")
    return {
        "xyz_mm": xyz.tolist(),
        "jacobian": j.tolist(),
        "above": bool(xyz[2] > 42),
        "below": bool(xyz[2] < 38),
        "id": digest(row),
    }


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("--create", action="store_true")
    args: argparse.Namespace = parser.parse_args()
    path: Path = args.directory / "compatibility.json"
    if args.create:
        dataset: Path = (
            Path.home()
            / "Datasets/Train/Vision/20261231T055414Z-Station-U32/measured/results"
        )
        physical_rows: list[Record] = [
            physical(dataset / tag)
            for tag in ("p120", "p160", "p176", "p208", "fresh", "lateral")
        ]
        package: Record = {
            "synthetic": record(),
            "archived": physical_rows,
            "reference": [numerical(r) for r in physical_rows],
        }
        with path.open("xb") as file:
            file.write(encode(package))
    data: Record = decode(path.read_bytes())
    verify(data["synthetic"])
    for item, expected in zip(data["archived"], data["reference"], strict=True):
        actual: Record = numerical(item)
        for k in ("xyz_mm", "jacobian"):
            np.testing.assert_allclose(
                actual[k], expected[k], rtol=1.0e-11, atol=1.0e-10
            )
        check(
            all(expected[k] == actual[k] for k in ("above", "below", "id")),
            "Changed branch",
        )
    print(
        "Compatible decisions, event application, rollback, restart and six optical Jacobians"
    )


if __name__ == "__main__":
    main()
