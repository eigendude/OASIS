################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Offline validity over sealed owner exports. No operating permissions."""

from __future__ import annotations

from typing import Any

import numpy as np

from .codec import Record
from .codec import digest
from .design import MARKS
from .design import SITES
from .design import design
from .geometry import J76
from .geometry import LENS
from .geometry import check
from .geometry import numbers
from .geometry import project
from .geometry import transfer
from .geometry import transforms


# Changed inputs invalidate all descendants, never the stored ancestor
PARENTS: dict[str, tuple[str, ...]] = {
    "board": ("world", "datum", "wall", "print", "mount", "warp"),
    "optics": ("lens", "mode", "crop", "distortion"),
    "camera": ("board", "optics", "pose"),
    "rail": ("datum", "survey", "turn", "bridge", "grade", "height", "gauge", "shape"),
    "body": ("vehicle", "wheelbase", "axles", "boxcar", "offset"),
    "physical": ("rail", "body", "marks"),
    "projection": ("camera", "placement", "rail", "body"),
    "implementation": ("algorithm", "binary", "configuration"),
    "direct": ("implementation", "projection", "feature", "axis", "rear_model"),
    "coverage": ("direct", "lighting", "visibility", "support", "physical"),
    "registration": (
        "coverage",
        "epoch",
        "generation",
        "writer",
        "mount_revision",
        "track_revision",
        "placement_id",
        "contact",
        "stripe",
        "lock",
    ),
    "release": ("registration", "assembly"),
}
LEAVES: set[str] = {v for parents in PARENTS.values() for v in parents} - PARENTS.keys()
ROLES: tuple[str, ...] = ("fit", "held", "fit", "held", "fit", "held", "fit", "repeat")
SHAPE: tuple[str, ...] = (
    "height",
    "cross_level",
    "gauge",
    "deformation",
    "grade",
    "yaw",
)
FORBIDDEN: set[str] = {
    "55ee0374a21a553218bb2017053ae64b46763338d1150ec1e91c4dca3834cdda",
    "a742aee9c2cdb9dbf2461c1c66487937de17119051c38568d27a94d0066652a6",
}


def names(items: Any) -> set[str]:
    check(
        isinstance(items, list)
        and items
        and all(isinstance(i, str) and i.strip() for i in items)
        and len(set(items)) == len(items),
        "Missing or reused lineage",
    )
    return set(items)


def affected(old: Record, new: Record) -> list[str]:
    check(
        set(old) == set(new) == LEAVES
        and all(
            isinstance(i, str) and i.strip() for d in (old, new) for i in d.values()
        ),
        "Incomplete component identities",
    )
    changed: set[str] = {k for k in old if old[k] != new[k]}
    for node, parents in PARENTS.items():
        if changed.intersection(parents):
            changed.add(node)
    return sorted(changed)


def interval(value: Any) -> tuple[float, float]:
    lo, hi = numbers(value, (2,))
    check(lo <= hi, "Reversed interval")
    return float(lo), float(hi)


def pins(row: Record) -> None:
    ids: Record = row["ids"]
    spec: Record = row["spec"]
    transforms(spec)
    check(
        ids["survey"] == J76
        and ids["lens"] == LENS
        and ids["contact"] not in FORBIDDEN,
        "Unreviewed survey, lens or rejected contact",
    )
    for name, key in (
        ("pose", "camera_from_survey_mm"),
        ("placement", "survey_from_track_mm"),
        ("distortion", "D"),
        ("axis", "legacy_axis"),
        ("offset", "edge_to_contact_mm"),
        ("mode", "size"),
        ("crop", "crop"),
        ("lens_matrix", "K"),
    ):
        actual: str = digest({"value": spec[key]})
        check(
            (ids[name] if name != "lens_matrix" else row["lens_matrix"]) == actual,
            "Changed unbound " + name,
        )
    check(
        spec["crop"] == [8, 8, 3280, 2460] and row["binding"] == bind(row),
        "Operating binding",
    )


def metric(row: Record) -> None:
    """Recheck retained Station gates as well as the owner's entire verdict."""
    w: Record = row["wall"]
    check(
        row["valid"] is True
        and w["valid"] is True
        and row["mask"]["known"] is True
        and row["missing"] == []
        and row["exceed"] == [],
        "Visibility or correspondence",
    )
    med, peak, contrast, rail, motion = numbers(
        [w["median"], w["worst"], w["contrast"], row["worst_px"], row["motion_px"]],
        (5,),
    )
    check(0 <= med <= min(peak, 0.8) and peak <= 2 and contrast >= 20, "Print or grid")
    check(0 <= rail <= 2 and 0 <= motion <= 2, "Running head or sleeper")
    sites: np.ndarray = numbers(row["supports"], (len(row["supports"]),))
    check(len(np.unique(sites)) >= 3 and np.ptp(sites) >= 64, "Exposed sleeper span")


def witness(base: Record, fresh: Record) -> dict[str, float]:
    fit: set[str] = names(fresh["board_fit"])
    ties: set[str] = names(fresh["sleeper_fit"])
    check(not fit & ties, "Camera and sleeper fit share pixels")
    original: set[str] = names(base["sources"]) | names(base["references"])
    check(not (fit | ties) & original, "Historical fit pixels")
    seen: set[str] = fit | ties | original
    residual: dict[str, float] = {}
    for group in ("print", "sleepers", "near", "far"):
        test: Record = fresh["held"][group]
        keys: set[str] = names(test["pixels"])
        check(not seen & keys, "Circular " + group)
        seen.update(keys)
        xyz: np.ndarray = numbers(test["xyz_mm"], (len(keys), 3))
        check(
            test["landmarks"]
            == digest({"xyz": test["xyz_mm"]})
            == base["landmarks"][group],
            "Incorrect landmark association",
        )
        uv: np.ndarray = project(fresh["spec"], xyz, group == "print")
        actual: np.ndarray = numbers(test["uv"], uv.shape)
        check(np.all((actual >= 0) & (actual < [640, 480])), "Off-frame " + group)
        delta: np.ndarray = np.linalg.norm(actual - uv, axis=1)
        residual[group] = float(max(delta))
        check(
            max(delta) <= 2 and (group != "print" or np.median(delta) <= 0.8),
            "Held " + group + " residual",
        )
        if group == "print":
            check(np.linalg.matrix_rank(xyz - xyz.mean(axis=0)) >= 2, "Collinear print")
        else:
            check(len(keys) >= 3 and np.ptp(xyz[:, 0]) >= 64, "Local span " + group)
    return residual


def support(base: Record, fresh: Record, verified: list[str]) -> list[str]:
    """Transfer only witnessed cells, preserving every raw path's verdict."""
    missing: list[str] = []
    used: set[str] = (
        names(base["sources"])
        | names(base["references"])
        | names(fresh["board_fit"])
        | names(fresh["sleeper_fit"])
    )
    for group in fresh["held"].values():
        used.update(names(group["pixels"]))
    origins: set[str] = set()
    for site, mm in zip(SITES, MARKS):
        cell: Record | None = fresh["cells"].get(site)
        if cell is None:
            missing.append(site)
            continue
        check(
            cell["binding"] == fresh["binding"]
            and cell["site"] == site
            and cell["source_key"] in fresh["occupied"]["exposures"]
            and cell["source_key"] not in origins
            and cell["verified_direct"] is True,
            site + " wrong registration",
        )
        origins.add(cell["source_key"])
        src: set[str] = names(cell["direct_pixels"])
        ref: set[str] = names(cell["witness_pixels"])
        check(
            cell["source"] in ("wheel_sleeper", "independent_view")
            and not (src & ref or (src | ref) & used),
            site + " circular support",
        )
        used.update(src | ref)
        prediction: Record = transfer(fresh["spec"], mm)
        lo, hi = interval(base["support_mm"][site])
        a, b = interval(cell["observed_mm"])
        c, d = interval(prediction["box_mm"])
        check(
            lo <= a <= c <= d <= b <= hi and prediction["in_frame"],
            site + " unsupported box",
        )
        # Bounded independent residual in the rear coordinate, with
        # signed effects on a common unit-box basis in mm
        terms: Record = cell["effects_mm"]
        check(
            terms and set(terms) == set(base["effects"]) and cell["unknown"] == [],
            site + " unresolved systematic",
        )
        bound: float = sum(
            abs(float(numbers(pair, (2,)) @ [1.0, -1.0])) for pair in terms.values()
        )
        direct, wheel = numbers([cell["direct_mm"], cell["independent_mm"]], (2,))
        check(
            a <= direct <= b and a <= wheel <= b,
            site + " independent feature outside cell",
        )
        error: float = abs(float(direct - wheel))
        check(
            error + bound <= base["budget_mm"][site], site + " residual exceeds budget"
        )
        verified.append(site)
    return missing


def bind(row: Record) -> str:
    return digest(
        {
            "spec": row["spec"],
            "ids": {k: v for k, v in row["ids"].items() if k != "assembly"},
            "lens_matrix": row["lens_matrix"],
        }
    )


def evidence_window(base: Record, fresh: Record) -> None:
    """Source owner supplies contiguous block summaries at rebind, not per tick."""
    used: set[str] = names(base["sources"]) | names(base["references"])
    prior: int = fresh["from_ns"] - 1
    for kind in ("proposal", "confirmation", "clear", "occupied"):
        record: Record = fresh[kind]
        sources: set[str] = names(record["exposures"])
        stamps: list[int] = record["stamps_ns"]
        check(
            record["binding"] == fresh["binding"]
            and not used & sources
            and len(stamps) == len(sources)
            and all(type(t) is int for t in stamps)
            and prior < stamps[0]
            and all(a < b for a, b in zip(stamps, stamps[1:]))
            and stamps[-1] <= fresh["observed_ns"]
            and record["complete"] is True
            and record["disjoint_confirmed"] is True,
            "Reused or stale " + kind,
        )
        if kind in ("clear", "occupied"):
            check(len(stamps) == 45, "Incomplete " + kind)
        used.update(sources)
        prior = stamps[-1]


def unresolved(model: Record, fresh: Record) -> list[str]:
    """An omitted mode bound requires a new constraint. Never fit a failed check."""
    limits: Record = model["mode_limits_mm"]
    check(
        set(fresh["modes_mm"]) == set(limits), "Missing or unmodelled degree of freedom"
    )
    missing: list[str] = []
    for name, limit in limits.items():
        measurement: list[float] | None = fresh["modes_mm"][name]
        if measurement is None:
            missing.append(name)
            continue
        lo, hi = interval(measurement)
        check(lo <= limit and hi >= -limit, "Contradictory " + name)
        if lo < -limit or hi > limit:
            missing.append(name)
    return missing


def series_gaps(report: Record) -> list[str]:
    """Require the original reader and the optical owner's stricter sequence."""
    gaps: list[str] = list(report["gaps"])
    if report["result"] != "STATIC_REVIEW_ONLY" or not report["registration"]:
        gaps.append("No single qualified registration")
    sites: list[Record] = sorted(
        report["sites"].values(), key=lambda row: row.get("first_ns", 0)
    )
    if len(sites) != 9 or sites[0]["source_counts"].get("clear_valid") != 45:
        gaps.append("Missing independent clear or ordered wheel series")
        return gaps
    if any(s["raw"] != 45 or s["joined"] != 45 or s["errors"] for s in sites):
        gaps.append("Incomplete block")
    if any(
        s.get("site") != [mm, role] or s["paired"] != 45 or not s.get("bounded")
        for s, mm, role in zip(sites[1:], MARKS, ROLES)
    ):
        gaps.append("Missing, reordered or unsupported reference")
        return gaps
    if any(s["last_ns"] >= t["first_ns"] for s, t in zip(sites[1:], sites[2:])):
        gaps.append("Nonchronological references")
    if not all(s["direct_rest_shape"] for s in (sites[3], sites[8])):
        gaps.append("144 rest or return")
    if sites[4]["interval_mm"][0] <= 42 or sites[5]["interval_mm"][1] >= 38:
        gaps.append("160 or 176 unresolved crossing")
    if sites[3]["interval_mm"][0] - sites[5]["interval_mm"][1] <= 10:
        gaps.append("144 to 176 span")
    return gaps


def decision(
    base: Record, fresh: Record, now_ns: int, start_ns: int, epoch: str
) -> Record:
    """Evaluate a trusted certificate and latest independent evidence on one clock."""
    result: Record = {
        "action": "hold",
        "verified": [],
        "release": False,
        "motion": False,
        "reason": "",
        "dynamic": "expired",
        "decision_ns": now_ns,
    }
    try:
        result.update(
            qualification=digest(base),
            evidence=digest(fresh),
            clock=fresh.get("clock"),
            scope="offline stationary review",
        )
        check(
            base["schema"] == "station.qualification/1"
            and fresh["schema"] == "station.verification/1",
            "Schema",
        )
        check(
            base["result"] == "STATIC_REVIEW_ONLY" and base["accepted"] is True,
            "No accepted physical qualification",
        )
        check(
            base["roles"] == list(ROLES)
            and base["marks_mm"] == list(MARKS)
            and len(names(base["references"])) == 8,
            "Missing independent originals",
        )
        check(fresh["qualification"] == digest(base), "Different certificate")
        check(
            fresh["owner_valid"] is True
            and base["owner_review"]
            and base["original_checker"]
            and base["clear_evidence"],
            "Missing owner acceptance",
        )
        original: Record = base["original_checker"]
        check(
            not series_gaps(original)
            and original["registration"][:2]
            == [base["ids"]["contact"], base["ids"]["stripe"]],
            "Original series incomplete or changed",
        )
        old: Record = base["ids"]
        ids: Record = fresh["ids"]
        changes: set[str] = set(affected(old, ids))
        result.update(
            affected=sorted(changes),
            physical=base["physical"],
            registration=fresh["binding"],
            world=ids["world"],
            dependencies=ids,
            exposures={
                k: fresh.get(k, {}).get("exposures", [])
                for k in ("proposal", "confirmation", "clear", "occupied")
            },
        )
        check(
            base["physical"]
            == digest(
                {
                    "references": base["references"],
                    "components": {
                        k: old[k]
                        for k in PARENTS["rail"] + PARENTS["body"] + ("marks",)
                    },
                }
            ),
            "Physical identity",
        )
        pins(base)
        pins(fresh)
        if changes.intersection(
            {"pose", "placement", "implementation", "epoch", "generation", "writer"}
        ):
            check({"contact", "stripe", "lock"} <= changes, "Reused registration")
        if "pose" in changes:
            check("mount_revision" in changes, "Unchanged camera revision")
        if "placement" in changes:
            check(
                {"track_revision", "placement_id"} <= changes,
                "Unchanged railway revision",
            )
        check(
            all(
                type(t) is int
                for t in (
                    now_ns,
                    start_ns,
                    base["until_ns"],
                    fresh["from_ns"],
                    fresh["until_ns"],
                    fresh["observed_ns"],
                )
            )
            and fresh["clock"]
            and fresh["clock"] == base["clock"]
            and ids["epoch"] == epoch
            and 0
            < start_ns
            <= fresh["from_ns"]
            <= fresh["observed_ns"]
            <= now_ns
            < min(fresh["until_ns"], base["until_ns"]),
            "Stale or restored evidence",
        )
        check(
            fresh["continuity"] is True
            and fresh["withdrawn"] is False
            and fresh["unknown"] == []
            and base["unknown"] == [],
            "Withdrawal or unresolved systematic",
        )
        check(
            not changes.intersection({"rail", "board", "optics", "axis", "marks"})
            and fresh["lens_matrix"] == base["lens_matrix"],
            "Datum, survey, checkerboard, lens, axis or original correspondence",
        )
        if changes.intersection({"body", "feature", "rear_model"}):
            result.update(
                action="full",
                reason="Physical or feature model outside certificate",
                sites=list(SITES),
            )
            return result
        if "implementation" in changes:
            check(
                fresh["equivalence"]
                == digest(
                    {
                        "before": base["binding"],
                        "after": fresh["binding"],
                        "cases": base["regressions"],
                    }
                )
                and fresh["equivalence"] in base["reviewed_upgrades"],
                "Software change lacks reviewed replay",
            )
        low, high = interval(fresh["absolute_center_mm"])
        check(
            low >= 168,
            "W0 clearance fault" if high < 168 else "W0 clearance unresolved",
        )
        for key in SHAPE:
            lo, hi = interval(fresh["delta"][key])
            limit: float = base["shape_limits"][key]
            check(0 <= limit and -limit <= lo <= hi <= limit, "Railway " + key)
        _, old_track = transforms(base["spec"])
        _, track = transforms(fresh["spec"])
        rotation: np.ndarray = track[:2, :2] @ old_track[:2, :2].T
        yaw: float = float(np.arctan2(rotation[1, 0], rotation[0, 0]))
        check(
            fresh["delta"]["yaw"][0] <= yaw <= fresh["delta"]["yaw"][1],
            "Yaw inconsistent with surveyed track",
        )
        result["action"] = "observe"
        check(
            all(k in fresh for k in ("held", "clear", "occupied")),
            "Missing unobstructed observation",
        )
        result["action"] = "hold"
        evidence_window(base, fresh)
        result["held_px"] = witness(base, fresh)
        result["action"] = "observe"
        for kind in ("clear", "occupied"):
            block: Record = fresh.get(kind, {})
            check(
                block.get("owner_pass") is True
                and block["binding"] == fresh["binding"]
                and block["class"] == kind
                and block["pairs"] == 45
                and block["minimum_bilateral"] >= 11
                and block["valid_paths"] == 90
                and block["rejected"] == 0
                and block["decoded_clear"] is (kind == "clear")
                and block["native_candidates"] == (0 if kind == "clear" else 45)
                and block["direct_both"] == (0 if kind == "clear" else 45),
                kind + " incomplete optical block",
            )
            for path in ("native", "decoded"):
                metric(block[path])
        result["action"] = "hold"
        missing: list[str] = support(base, fresh, result["verified"])
        if missing:
            result.update(
                action="observe", reason="Unobserved cells " + ", ".join(missing)
            )
            return result
        result["action"] = "hold"
        model: Record = base["design"]
        modes: list[str] = unresolved(model, fresh)
        check(set(modes) <= set(model["allowed"]), "Unmodelled degree of freedom")
        plan: Record = design(
            modes,
            np.asarray(model["signed_mm"], float),
            model["limit_mm"],
            model["condition_limit"],
            tuple(fresh["eligible"]),
            model["redundant"],
        )
        if modes:
            result.update(plan, reason="Unresolved " + ", ".join(modes))
            return result
        camera: bool = "pose" in changes
        rail: bool = "placement" in changes
        result["support_mm"] = {k: fresh["cells"][k]["observed_mm"] for k in SITES}
        result.update(
            action=(
                "combined"
                if camera and rail
                else "camera" if camera else "railway" if rail else "automatic"
            ),
            until_ns=min(base["until_ns"], fresh["until_ns"]),
        )
    except (
        ValueError,
        KeyError,
        IndexError,
        TypeError,
        AttributeError,
        OverflowError,
        np.linalg.LinAlgError,
    ) as exc:
        result["reason"] = str(exc)
    return result
