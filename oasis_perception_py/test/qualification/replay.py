################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Recompute frozen decisions and compare XY, fixed lock and earlier revisions."""

from __future__ import annotations

import argparse
import base64
import json
import runpy
from collections import Counter
from hashlib import sha256
from pathlib import Path
from typing import Any

import numpy as np
from history import histories
from history import world
from oasis_perception.qualification.codec import Record
from oasis_perception.qualification.codec import decode
from oasis_perception.qualification.codec import digest
from oasis_perception.qualification.design import MARKS
from oasis_perception.qualification.design import SITES
from oasis_perception.qualification.design import design
from oasis_perception.qualification.exports import PATHS
from oasis_perception.qualification.exports import lines
from oasis_perception.qualification.exports import replay
from oasis_perception.qualification.exports import valid
from oasis_perception.qualification.geometry import check
from oasis_perception.qualification.geometry import project
from oasis_perception.qualification.geometry import transfer
from oasis_perception.qualification.ledger import GENESIS
from oasis_perception.qualification.ledger import Ledger
from oasis_perception.qualification.review import series_gaps
from synthetic import benchmark


PRIMARY: list[str] = "p120 p128e p144d p160 p176 p192 p208lit p144end".split()


def score(readings: list[Record]) -> Record:
    residuals: np.ndarray = np.array([r["delta_mm"] for r in readings])
    return {
        "n": len(readings),
        "bias_mm": float(residuals.mean()),
        "mae_mm": float(np.abs(residuals).mean()),
        "peak_mm": float(np.abs(residuals).max()),
        "uncovered_mm": max(r["miss_mm"] for r in readings),
        **{
            name: sum(int(r[name]) for r in readings)
            for name in ("point", "nominal", "overlap", "full")
        },
    }


def comparison(block: Record, tag: str, u: Path, track: Path, lateral: Path) -> Record:
    records: list[Record] = block["rows"]
    counts: Record = {}
    for model, folder in (
        ("fixed", u / "fixed"),
        ("x_only", track),
        ("xy", lateral / "axis"),
        ("early_xy", lateral / "early/axis"),
        ("joint", u / "measured"),
    ):
        obs: Path = folder / "results" / tag / "observed.jsonl"
        if not obs.exists():
            continue
        pairs: list[Record] = lines(obs)
        check(
            len(pairs) == len(records)
            and all(
                pair[path]["source_ns"] == r["ns"]
                for pair, r in zip(pairs, records)
                for path in PATHS
            ),
            "Exposure mismatch",
        )
        flags: list[bool] = [valid(pair) for pair in pairs]
        counts[model] = {
            "n": len(flags),
            "passed": sum(flags),
            "prefix": flags.index(False) if False in flags else len(flags),
            "failures": dict(
                Counter(
                    str(q["reason"]) + str(q["missing"])
                    for pair in pairs
                    for q in pair.values()
                    if not q["valid"]
                )
            ),
        }
    return counts


def experiments() -> list[Record]:
    # Synthetic mm sensitivities, including a single shared 0.2 mm term
    factors: np.ndarray = np.column_stack((np.eye(8) * 0.1, np.full(8, 0.2)))
    tests: list[list[str]] = [
        [],
        ["bias"],
        ["bias", "scale"],
        ["bias", "scale", "bow"],
        ["bias", "scale", "bow", "return"],
        ["local_" + s for s in SITES],
    ]
    return [{"case": m, **design(m, factors, 0.5, 20.0)} for m in tests] + [
        {"case": ["common bias floor"], **design(["bias"], factors, 0.19, 20.0)},
        {
            "case": ["poor span"],
            **design(["bias", "scale"], factors, 0.5, 5.0, ("120", "128")),
        },
    ]


def save(path: Path, data: Any) -> None:
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def run(train: Path, state: Path, output: Path) -> None:
    output.mkdir(parents=True, exist_ok=True)
    v: Path = train / "Vision"
    lateral: Path = v / "20261231T044948Z-Station-lateral"
    u: Path = v / "20261231T055414Z-Station-U32"
    pilot: Path = v / "20261231T062242Z-Station-session"
    sealed: Path = v / "20261231T064502Z-Station-qualified-review"
    check(
        sha256((sealed / "SHA256SUMS").read_bytes()).hexdigest()
        == "1bc613ceafcf94f002f24f2627deb1edae750570413e9a724f2da2cea7b1861f",
        "Changed evaluation set",
    )
    track: Path = v / "20261231T034405Z-Station-track"
    checker: Path = train / "Dynamics/20261231T001822Z/placement.py"
    check(
        sha256(checker.read_bytes()).hexdigest()
        == "800c5fadee8dc903c651c154e2494db3b6e4d441025801bfe850fb080da7fd5f",
        "Changed checker",
    )
    scan: Any = runpy.run_path(str(checker))["scan"]
    prior: Record = world(state / "2L.17e/transfer/v1")
    history: Record = histories(v)
    reports: Record = {}
    for mode in ("measured", "fixed"):
        reader: Path = u / mode / "reader"
        reports[mode] = json.loads(json.dumps(scan(reader, PRIMARY)))
        check(
            reports[mode] == decode((reader / "primary.json").read_bytes()),
            "Regression " + mode,
        )
    reports["pilot"] = json.loads(json.dumps(scan(pilot / "bursts/pilot", ["pilot"])))
    check(
        reports["pilot"] == decode((pilot / "results/pilot/checker.json").read_bytes()),
        "Pilot regression",
    )
    full: Record = json.loads(json.dumps(scan(u / "measured/reader")))
    check(
        len(full["sites"]) == 22
        and all(
            s["joined"] == s["raw"] == 45
            and s["source_counts"]["matched_sidecar"] == 45
            for s in full["sites"].values()
        ),
        "Raw/packet/score join",
    )
    clear: Record = {}
    clear_keys: list[int] = []
    for label, directory in (("sealed", sealed), ("development", sealed / "proposal")):
        records_dir: Path = directory / "results/clear"
        reports[label] = json.loads(
            json.dumps(scan(directory / "bursts/clear", ["clear"]))
        )
        check(
            reports[label] == decode((records_dir / "checker.json").read_bytes()),
            "Clear regression " + label,
        )
        evidence: list[Record] = lines(records_dir / "measurements.jsonl")
        keys: list[int] = [r["ns"] for r in evidence]
        check(
            len(set(keys)) == 45 and (not clear_keys or keys == clear_keys),
            "Clear exposures",
        )
        clear_keys = keys
        clear[label] = {
            "passed": sum(
                valid(r["observed"]) and r["decision"]["valid"] for r in evidence
            ),
            "failures": {
                k: dict(Counter(r["observed"][k]["reason"] for r in evidence))
                for k in PATHS
            },
            "lock": decode((records_dir / "lock.json").read_bytes()),
            "qualified": False,
        }
    check(
        clear["sealed"]["passed"] == 0 and clear["development"]["passed"] == 45,
        "Clear decision",
    )
    reports["sealed_pilot"] = json.loads(
        json.dumps(scan(sealed / "bursts/pilot", ["pilot"]))
    )
    check(
        reports["sealed_pilot"]
        == decode((sealed / "results/pilot/checker.json").read_bytes()),
        "Second pilot regression",
    )
    reports["all_diagnostic"] = full
    save(output / "checker.json", reports)
    view: Record = {}
    ledger: Ledger = Ledger(output / "evidence.sqlite")
    head: str = GENESIS
    facts: list[str] = []
    datasets: dict[str, list[Record]] = {
        k: [] for k in ("all", "geometry", "reserved", "fit", "pilot", "sealed_pilot")
    }
    earlier: Record = decode((state / "2L.17c/review/series.json").read_bytes())
    samples: Record = {}
    seen: set[int] = set(clear_keys)
    luma: dict[str, str] = {}
    head = ledger.append(
        head,
        "observation",
        {
            "source": "sealed clear",
            "files": {
                str(p.relative_to(train)): sha256(p.read_bytes()).hexdigest()
                for p in (
                    sealed / "SHA256SUMS",
                    sealed / "bursts/clear/live/clear.bin",
                    sealed / "bursts/clear/live/packets.jsonl",
                    sealed / "results/clear/measurements.jsonl",
                    sealed / "proposal/results/clear/measurements.jsonl",
                )
            },
            "manifest": sha256((sealed / "SHA256SUMS").read_bytes()).hexdigest(),
            "original": lines(sealed / "results/clear/measurements.jsonl"),
            "reused": lines(sealed / "proposal/results/clear/measurements.jsonl"),
            "clear": clear,
        },
        [],
    )
    facts.append(head)
    for tag in [*sorted(full["sites"]), "pilot", "sealed_pilot"]:
        name: str = "pilot" if tag == "sealed_pilot" else tag
        root: Path = (
            sealed
            if tag == "sealed_pilot"
            else pilot if tag == "pilot" else u / "measured"
        )
        folder: Path = root / "results" / name
        side: Path = root / "bursts/pilot" if name == "pilot" else root / "reader"
        sidecar: Path = side / "results" / (name + "-optical.jsonl")
        block: Record = replay(folder, sidecar, name == "pilot")
        records: list[Record] = block["rows"]
        if tag in earlier:
            old: Record = earlier[tag]
            check(
                [str(r["ns"]) for r in records] == old["ns"]
                and np.allclose(
                    [[r[k]["rear_mm"] for k in PATHS] for r in records],
                    np.array(old["edge_side_rear_mm"])[:, :, 2],
                    rtol=0,
                    atol=1.0e-6,
                ),
                "2L.17c changed on same pixels",
            )
        stamps: set[int] = {r["ns"] for r in records}
        check(len(stamps) == 45 and not stamps & seen, "Duplicate original")
        seen.update(stamps)
        measured: list[Record] = [r[k] for r in records for k in PATHS]
        if name != "pilot":
            datasets["all"].extend(measured)
            datasets["geometry"].extend(
                r[k] for r in records if r["valid"] for k in PATHS
            )
            if tag in ("p120", "p144d", "p176", "p208"):
                datasets["fit"].extend(measured)
            if tag in ("p128e", "p160", "p192", "p144end"):
                datasets["reserved"].extend(measured)
        else:
            datasets[tag].extend(measured)
        comparisons: Record = comparison(block, tag, u, track, lateral)
        obs: Path = folder / (
            "measurements.jsonl" if name == "pilot" else "observed.jsonl"
        )
        files: list[Path] = [
            sidecar,
            obs,
            folder / "production.jsonl",
            folder / "candidate.json",
            folder / "lock.json",
            folder / "base.json",
            side / "live" / (name + ".bin"),
        ]
        if name != "pilot":
            files.append(folder / "quarantine.jsonl")
            quarantine: list[Record] = lines(files[-1])
            check(
                len(quarantine) == 45
                and all(
                    q["valid"] == r["valid"]
                    and (
                        (
                            q["source_ns"] == r["ns"]
                            and q["lock"] == block["lock"]["revision"]
                        )
                        if q["valid"]
                        else q["coordinate"] is None
                    )
                    for q, r in zip(quarantine, records)
                ),
                "Quarantine mismatch",
            )
        sources: Record = {
            str(f.relative_to(train)): sha256(f.read_bytes()).hexdigest() for f in files
        }
        head = ledger.append(
            head,
            "observation",
            {
                "site": tag,
                "block": block,
                "original": lines(sidecar),
                "files": sources,
                "owner": lines(obs),
                "signed": lines(files[-1]) if name != "pilot" else [],
                "comparisons": comparisons,
                "world": prior["revision"],
            },
            [],
        )
        facts.append(head)
        spec: Record = block["spec"]
        with (side / "live" / (name + ".bin")).open("rb") as stream:
            frame: bytes = stream.read(461056)
        check(
            sha256(frame).hexdigest() == lines(sidecar)[0]["sha256"],
            "Preview provenance",
        )
        luma[tag] = base64.b64encode(frame[256 : 256 + 640 * 480]).decode("ascii")
        view[tag] = {
            "grid": spec["grid_px"],
            "heads": [
                project(spec, [[x, y, 19.2] for x in range(0, 401, 10)]).tolist()
                for y in (148.0, 188.0)
            ],
            "peak_px": [
                (
                    max((r.get("observed", r)[key]["worst_px"] or 0) for key in PATHS)
                    if row["valid"]
                    else None
                )
                for row, r in zip(records, lines(obs))
            ],
            "stats": score(measured),
            "registered": block["registered"],
            "contact": block["contact"],
            "reference": block["reference"],
            "lock": block["lock"],
            "comparisons": comparisons,
            "camera": spec["camera_from_survey_mm"],
            "projections": [transfer(spec, x) for x in MARKS],
            "first": str(records[0]["ns"]),
            "data": [
                [r["valid"], r["native"]["rear_mm"], r["decoded"]["rear_mm"]]
                for r in records
            ],
        }
        samples[tag] = block["registered"]
    ordered: list[str] = sorted(view, key=lambda tag: int(view[tag]["first"]))
    fixed: list[int] = [
        view[t]["comparisons"]["fixed"]["prefix"]
        for t in ordered
        if not t.endswith("pilot")
    ]
    first: int = next(i for i, n in enumerate(fixed) if n < 45)
    gaps: Record = {k: series_gaps(report) for k, report in reports.items()}
    check(
        all(gaps.values()), "Unexpected positive historical series. Review separately."
    )
    summary: Record = {
        "qualification_gaps": gaps,
        "clear": clear,
        "world": prior,
        "original_pairs": len(seen),
        "counts": samples,
        "datasets": {key: score(values) for key, values in datasets.items()},
        "fixed_prefix": first * 45 + fixed[first],
        "retired_at": [ordered[first], fixed[first]],
        "models": {
            model: sum(
                item["comparisons"].get(model, {}).get("passed", 0)
                for item in view.values()
            )
            for model in ("fixed", "x_only", "xy", "early_xy", "joint")
        },
        "previous_groups": len(earlier),
        "decisions": {k: r["result"] for k, r in reports.items()},
        "decision": "hold",
        "reason": "No accepted common physical series",
        "placements_saved": 0,
        "synthetic": experiments(),
        "stress": benchmark(),
        "x_only_fresh": decode((state / "2L.17c/review/positions.json").read_bytes())[
            "xonly"
        ]["fresh"],
        "role_groups": {
            "fit": ["p120", "p144d", "p176", "p208"],
            "reserved": ["p128e", "p160", "p192", "p144end"],
        },
        "release": False,
        "motion": False,
    }
    head = ledger.append(head, "decision", summary, facts)
    rows, revoked = ledger.read(head)
    check(
        not revoked and digest(rows[head]["value"]) == digest(summary),
        "Ledger round trip",
    )
    (output / "HEAD").write_text(head + "\n")
    check(ledger.audit(head, train) > 0, "No archive links")
    save(output / "history.json", history)
    save(output / "results.json", summary)
    save(output / "blocks.json", {k: view[k] for k in ordered})
    template: Path = Path(__file__).with_name("review.html")
    if template.is_file():
        payload: str = json.dumps(
            {"blocks": {k: view[k] for k in ordered}, "summary": summary, "luma": luma},
            allow_nan=False,
        ).replace("<", "\\u003c")
        (output / "index.html").write_text(
            template.read_text().replace("/*EVIDENCE*/", payload)
        )
    print(summary["datasets"], summary["models"], summary["retired_at"], head)


if __name__ == "__main__":
    parser: argparse.ArgumentParser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    args: argparse.Namespace = parser.parse_args()
    run(Path.home() / "Datasets/Train", Path.home() / ".local/state/oasis", args.output)
