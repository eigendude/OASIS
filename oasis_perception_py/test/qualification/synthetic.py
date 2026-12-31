################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Explicit owner test doubles. No physical claims or production defaults."""

from __future__ import annotations

from copy import deepcopy

import numpy as np
from oasis_perception.qualification.codec import Record
from oasis_perception.qualification.codec import digest
from oasis_perception.qualification.design import MARKS
from oasis_perception.qualification.design import SITES
from oasis_perception.qualification.geometry import J76
from oasis_perception.qualification.geometry import LENS
from oasis_perception.qualification.geometry import project
from oasis_perception.qualification.geometry import transfer
from oasis_perception.qualification.review import LEAVES
from oasis_perception.qualification.review import PARENTS
from oasis_perception.qualification.review import ROLES
from oasis_perception.qualification.review import SHAPE
from oasis_perception.qualification.review import bind


def observation(site: str) -> Record:
    return {"synthetic": True, "site": site, "exposure": "original/" + site}


def registration(dx: float, dy: float, epoch: str) -> Record:
    c: np.ndarray = np.diag([1.0, -1.0, -1.0, 1.0])
    c[:3, 3] = [-164.0 + dx, 160.0, 500.0]
    t: np.ndarray = np.eye(4)
    t[1, 3] = dy
    axis: np.ndarray = np.diag([-1.0, -1.0, 1.0, 1.0])
    axis[0, 3] = 205.0
    spec: Record = {
        "camera_from_survey_mm": c.tolist(),
        "survey_from_track_mm": t.tolist(),
        "camera_from_T0_mm": (c @ t).tolist(),
        "legacy_axis": axis.tolist(),
        "survey": J76,
        "K": [[450, 0, 320], [0, 450, 240], [0, 0, 1]],
        "D": [0.0] * 5,
        "edge_to_contact_mm": 0.63,
        "crop": [8, 8, 3280, 2460],
        "size": [640, 480],
    }
    ids: Record = {k: "mock/" + k for k in LEAVES}
    ids.update(
        survey=J76,
        lens=LENS,
        epoch=epoch,
        mount_revision=str(dx),
        track_revision=str(dy),
        placement_id="xy/" + str(dy),
    )
    for k in ("contact", "stripe", "lock", "generation"):
        ids[k] += "/" + epoch
    for k, name in (
        ("pose", "camera_from_survey_mm"),
        ("placement", "survey_from_track_mm"),
        ("mode", "size"),
        ("crop", "crop"),
        ("axis", "legacy_axis"),
        ("distortion", "D"),
        ("offset", "edge_to_contact_mm"),
    ):
        ids[k] = digest({"value": spec[name]})
    row: Record = {
        "spec": spec,
        "ids": ids,
        "clock": "test_ns",
        "unknown": [],
        "lens_matrix": digest({"value": spec["K"]}),
    }
    row["binding"] = bind(row)
    return row


def samples(dx: float = 0.0, dy: float = 0.0) -> tuple[Record, Record]:
    base: Record = registration(0.0, 0.0, "then")
    fresh: Record = registration(dx, dy, "now")
    ids: Record = base["ids"]
    refs: list[str] = [digest(observation(s)) for s in SITES]
    modes: list[str] = ["bias", "scale", "bow", "return"]
    base.update(
        schema="station.qualification/1",
        accepted=True,
        result="STATIC_REVIEW_ONLY",
        references=refs,
        roles=list(ROLES),
        marks_mm=list(MARKS),
        until_ns=500,
        owner_review="mock",
        clear_evidence="mock",
        sources=["original/" + s for s in SITES],
        landmarks={},
        support_mm={},
        physical=digest(
            {
                "references": refs,
                "components": {
                    k: ids[k] for k in PARENTS["rail"] + PARENTS["body"] + ("marks",)
                },
            }
        ),
        effects=["common", "local"],
        budget_mm=dict.fromkeys(SITES, 0.5),
        shape_limits=dict.fromkeys(SHAPE, 0.1),
        regressions="mock-suite",
        reviewed_upgrades=[],
        design={
            "signed_mm": np.column_stack((np.eye(8) * 0.1, np.full(8, 0.2))).tolist(),
            "limit_mm": 0.5,
            "condition_limit": 20.0,
            "redundant": False,
            "allowed": modes,
            "mode_limits_mm": dict.fromkeys(modes, 0.2),
        },
    )
    clear: Record = {
        "source_counts": {"clear_valid": 45},
        "raw": 45,
        "joined": 45,
        "errors": {},
    }
    sites: Record = {"clear": clear}
    for index, (mark, role) in enumerate(zip(MARKS, ROLES)):
        value: float = transfer(base["spec"], mark)["rear_mm"]
        sites[SITES[index]] = {
            "raw": 45,
            "joined": 45,
            "paired": 45,
            "errors": {},
            "site": [mark, role],
            "first_ns": index * 50 + 1,
            "last_ns": index * 50 + 45,
            "bounded": True,
            "direct_rest_shape": True,
            "interval_mm": [value - 2.3, value + 2.3],
        }
    base["original_checker"] = {
        "result": "STATIC_REVIEW_ONLY",
        "gaps": [],
        "sites": sites,
        "registration": [ids["contact"], ids["stripe"], [-0.011, 0.094]],
    }
    fresh.update(
        schema="station.verification/1",
        from_ns=10,
        owner_valid=True,
        observed_ns=200,
        until_ns=400,
        withdrawn=False,
        continuity=True,
        absolute_center_mm=[168.0 + dy, 169.0 + dy],
        delta={s: [-0.01, 0.01] for s in SHAPE},
        held={},
        board_fit=["board fit"],
        sleeper_fit=["tie fit"],
        cells={},
        eligible=list(SITES),
        modes_mm={s: [0.0, 0.0] for s in modes},
    )
    for group, y in (("print", 0), ("sleepers", 168), ("near", 188), ("far", 148)):
        xyz: list[list[int]] = [[x, y, 20] for x in (64, 192, 320)]
        if group == "print":
            xyz[1][2] = 150
        base["landmarks"][group] = digest({"xyz": xyz})
        fresh["held"][group] = {
            "pixels": [group + str(i) for i in range(3)],
            "xyz_mm": xyz,
            "landmarks": base["landmarks"][group],
            "uv": project(fresh["spec"], xyz, group == "print").tolist(),
        }
    for i, kind in enumerate(("proposal", "confirmation", "clear", "occupied")):
        values: list[int] = list(range(10 + 45 * i, 55 + 45 * i))
        path: Record = {
            "valid": True,
            "wall": {"valid": True, "median": 0.7, "worst": 1.95, "contrast": 21},
            "mask": {"known": True},
            "worst_px": 2.0,
            "motion_px": 1.0,
            "missing": [],
            "exceed": [],
            "supports": [32, 64, 96],
        }
        fresh[kind] = {
            "owner_pass": True,
            "complete": True,
            "disjoint_confirmed": True,
            "binding": fresh["binding"],
            "pairs": 45,
            "exposures": ["frame/" + str(t) for t in values],
            "stamps_ns": values,
            "minimum_bilateral": 11,
            "valid_paths": 90,
            "rejected": 0,
            "decoded_clear": kind == "clear",
            "native_candidates": 0 if kind == "clear" else 45,
            "direct_both": 0 if kind == "clear" else 45,
            "native": path,
            "decoded": deepcopy(path),
            **{"class": kind},
        }
    for i, (site, mm) in enumerate(zip(SITES, MARKS)):
        rear: float = transfer(base["spec"], mm)["rear_mm"]
        base["support_mm"][site] = [rear - 3.0, rear + 3.0]
        fresh["cells"][site] = {
            "binding": fresh["binding"],
            "site": site,
            "verified_direct": True,
            "source_key": fresh["occupied"]["exposures"][i],
            "direct_pixels": [site + "/stripe"],
            "witness_pixels": [site + "/independent"],
            "source": "independent_view",
            "observed_mm": [rear - 2.5, rear + 2.5],
            "effects_mm": {"common": [0.4, 0.4], "local": [0.1, 0.0]},
            "direct_mm": rear + 0.2,
            "independent_mm": rear,
            "unknown": [],
        }
    fresh["qualification"] = digest(base)
    return base, fresh


def benchmark() -> Record:
    """Deterministic contract cases with known independent offsets."""
    from oasis_perception.qualification.review import decision

    positive: int = 0
    negative: int = 0
    false_accept: int = 0
    false_reject: int = 0
    for dx in (-12.0, 0.0, 10.0):
        for dy in (0.0, 2.0, 5.0):
            for group in ("near", "far", "print", "sleepers"):
                for shift in (-3.0, -1.5, 0.0, 1.5, 3.0):
                    cert, candidate = samples(dx, dy)
                    # Shift one held landmark only. Printed median remains zero
                    candidate["held"][group]["uv"][0][0] += shift
                    expected: bool = abs(shift) <= 2
                    verdict: Record = decision(cert, candidate, 201, 1, "now")
                    accepted: bool = verdict["action"] in (
                        "automatic",
                        "camera",
                        "railway",
                        "combined",
                    )
                    positive += int(expected)
                    negative += int(not expected)
                    false_accept += int(accepted and not expected)
                    false_reject += int(not accepted and expected)
    return {
        "valid": positive,
        "invalid": negative,
        "false_accept": false_accept,
        "false_reject": false_reject,
    }
