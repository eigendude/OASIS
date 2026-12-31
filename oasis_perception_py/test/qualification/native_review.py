################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exercise only the owner's pinned Intake and separately sealed recovery event."""

from __future__ import annotations

import importlib
import json
import subprocess
import sys
from hashlib import sha256
from itertools import groupby
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

import numpy as np
from oasis_perception.qualification.codec import Record
from oasis_perception.qualification.codec import decode
from oasis_perception.qualification.exports import lines
from oasis_perception.qualification.geometry import check
from oasis_perception.qualification.geometry import rigid
from oasis_perception.qualification.review import metric


REV: str = "33d8107e2ac04f44d0e5d57eabadfb79dc5fc201"


def replay_native(root: Path, repository: Path) -> Record:
    seal: bytes = (root / "SHA256SUMS").read_bytes()
    check(
        sha256(seal).hexdigest()
        == "ddefc4298120561fe78ecbadcefb7fb434ad4e9f8de3d8686b67468e209947bf",
        "Owner seal",
    )
    for line in seal.decode().splitlines():
        key, name = line.split(maxsplit=1)
        check(sha256((root / name).read_bytes()).hexdigest() == key, name)
    with TemporaryDirectory() as where:
        for module in ("registration", "transport"):
            file: str = module + ".py"
            source: bytes = subprocess.check_output(
                [
                    "git",
                    "show",
                    REV
                    + ":oasis_tooling/scripts/station/native/travel/runtime/"
                    + file,
                ],
                cwd=repository,
            )
            (Path(where) / file).write_bytes(source)
        sys.path.insert(0, where)
        owner: Any = importlib.import_module("transport")
        sys.path.pop(0)
        check(Path(owner.__file__).parent == Path(where), "Pin")
    packets: list[bytes] = (root / "sequence.jsonl").read_bytes().splitlines()
    truth: list[Record] = lines(root / "truth.jsonl")
    cases: Record = {}
    for case, batch in groupby(
        lines(root / "deliveries.jsonl"), key=lambda r: r["case"]
    ):
        run: list[Record] = list(batch)
        # Offline synthetic mock cache, loaded independently of delivery verdicts
        basis: Record = decode(packets[run[0]["index"]])["basis"]
        supported: set[str] = set()
        reader: Any = owner.Intake(
            basis, run[0]["relay"], lambda uid, t: uid in supported, fixture=True
        )
        accepted: int = 0
        for d in run:
            supported.add(d["allow"])
            if "revoke" in d:
                supported.remove(d["revoke"])
            if d.get("retire"):
                reader.retire()
            i: int = d["index"]
            check(
                sha256(packets[i]).hexdigest() == truth[i]["sha256"], "Packet identity"
            )
            pair: Any = reader.read_view(
                packets[i], d["relay"], d["receipt_ns"], d["now_ns"]
            )
            check((pair is not None) == d["accepted"], "Intake decision")
            if pair is not None:
                receipt, view = pair
                check(
                    receipt["sha256"] == truth[i]["sha256"]
                    and view["to"]["header_ns"] == truth[i]["header_ns"],
                    "Receipt",
                )
                accepted += 1
        cases[case] = {"delivered": len(run), "accepted": accepted}
    recovery: Record = decode((root / "recovery.json").read_bytes())
    for name, key in recovery["inputs"].items():
        check(sha256((root.parent / name).read_bytes()).hexdigest() == key, name)
    a, b = recovery["original"], recovery["proposal"]
    for matrix in ("camera_from_T0_mm", "mounting_camera_from_print_mm"):
        check(
            np.allclose(
                rigid(recovery["step"]) @ rigid(a[matrix]),
                rigid(b[matrix]),
                atol=1.0e-8,
                rtol=0,
            ),
            "Camera step",
        )
    check(
        a["lock"]["xyz_mm"] == b["lock"]["xyz_mm"]
        and not recovery["confirmed"]
        and not recovery["adopted"],
        "Unexpected adoption or placement",
    )
    held: Record = recovery["held_fixture"]
    index: int = held["record"]
    endpoint: Record = lines(root.parent / "inputs/gapped.jsonl")[index]
    raw: bytes = (root.parent / "inputs/lateral.bin").read_bytes()[
        index * 461056 : (index + 1) * 461056
    ]
    check(
        max(recovery["source_ns"]) < min(recovery["reacquisition_ns"])
        and max(recovery["reacquisition_ns"])
        < held["header_ns"]
        == endpoint["to"]["header_ns"]
        and held["sensor_ns"] == endpoint["to"]["sensor_ns"]
        and held["basis"]
        == dict(
            endpoint["basis"],
            registration_implementation="9b379ebf3e1064b60c6dc07f5dd87708c7ebe364",
        )
        and sha256(raw).hexdigest() == endpoint["to"]["image_sha256"],
        "Held endpoint identity",
    )
    metric(held["verdict"])
    peaks: Record = {}
    for name, row in held["board"].items():
        errors: np.ndarray = np.linalg.norm(
            np.array(row["measured_px"]) - row["expected_px"], axis=1
        )
        check(len(errors) == 24, "Print coverage")
        peaks[name] = [float(np.median(errors)), float(errors.max())]
    rails: np.ndarray = np.array(held["rails"])
    sleepers: Record = held["sleepers"]
    rail_peak: float = float(abs(rails[:, 3]).max())
    check(
        set(rails[:, 0]) == {0, 1}
        and rail_peak <= 2
        and abs(rail_peak - held["verdict"]["worst_px"]) < 1.0e-6,
        "Bilateral rail",
    )
    closure: Record = {
        k: float(
            np.linalg.norm(
                np.asarray(r)[:, :2] - sleepers["expected_delta_px"], axis=1
            ).max()
        )
        for k, r in sleepers["matches"].items()
    }
    disturbances: Record = decode((root / "disturbances.json").read_bytes())
    check(all(not r.get("pair") for r in disturbances.values()), "Disturbance leaked")
    return {
        "fixture": cases,
        "transport": REV,
        "disturbances": {k: v["reason"] for k, v in disturbances.items()},
        "pixel_residuals": peaks,
        "sleepers_px": closure,
        "rail_sites": len(rails),
        "rail_peak_px": rail_peak,
        "source_step": recovery["step"],
        "placement_mm": b["lock"]["xyz_mm"],
        "confirmed": False,
        "adopted": False,
        "basis_extension": "registration_implementation supplied only by recovery",
        "held_ns": str(held["header_ns"]),
        "decision": "hold",
    }


if __name__ == "__main__":
    print(
        json.dumps(
            replay_native(
                Path.home()
                / "Datasets/Train/Vision/20261231T064549Z-Station-native-2L19b/fixtures",
                Path.home() / "Documents/oasis",
            ),
            indent=2,
        )
    )
