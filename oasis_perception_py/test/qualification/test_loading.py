################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Synthetic validity attacks and immutable joint geometry invariants."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
import pytest
from dynamic import example
from dynamic import renew
from dynamic import scenario
from dynamic import state
from loading import bends
from loading import orientation
from oasis_perception.qualification.codec import Record
from oasis_perception.qualification.codec import digest
from oasis_perception.qualification.loading import FIELDS
from oasis_perception.qualification.loading import Segment
from oasis_perception.qualification.loading import activate
from oasis_perception.qualification.loading import excitation
from oasis_perception.qualification.loading import observable


def start() -> Segment:
    base, fresh, model = example()
    review, s = activate(base, fresh, 201, 1, "now", model, digest(model), "sensor")
    assert review["action"] == "await_support" and s
    return s


def test_mechanical_closure() -> None:
    j: np.ndarray = np.array(
        [[-122.597, 191.652, 12.8], [0.0, 168.0, 12.8], [128.0, 168.0, 12.8]]
    )
    p: np.ndarray = bends(j, np.linspace(-5, 5, 101), "closed")
    r: np.ndarray = orientation(p, j[2])
    np.testing.assert_allclose(p[50], j[1], atol=1e-10)
    for end in (j[0], j[2]):
        np.testing.assert_allclose(
            np.linalg.norm(p - end, axis=1), np.linalg.norm(j[1] - end)
        )
    np.testing.assert_allclose(np.linalg.det(r), 1.0)
    np.testing.assert_allclose(
        np.linalg.norm(r @ np.array([0.0, 40.0, 0.0]), axis=1), 40.0
    )
    with pytest.raises(ValueError):
        bends(j, np.array([40.0]), "closed")


def test_hidden_deflection_with_zero_visible_residuals() -> None:
    # Interior motion is exactly zero at every exposed sleeper.
    h: np.ndarray = np.array([[1.0, x, 0.0] for x in (32, 64, 352, 384)])
    assert observable(h, np.array([[1.0, 120.0, 1.0]]))["hidden_mode"]
    assert not observable(h[:, :2], np.array([[1.0, 120.0]]))["hidden_mode"]
    assert not excitation([0.0, 1.0, 1.0], [0.0, 1.0, 2.0], 1)["load_separable"]
    assert excitation([0.0, 1.0, 0.0, 1.0], [0.0, 1.0, 2.0, 3.0], 1)["rank"] == 4


def test_reacquisition_and_separate_physical_id() -> None:
    data: Record = scenario()
    entries: list[Record] = data["decisions"]
    assert [r["action"] for r in entries] == [
        "await_support",
        "supported",
        "supported",
        "observe",
        "observe",
        "await_support",
        "supported",
    ]
    assert (
        entries[1]["binding"] == entries[2]["binding"]
        and entries[1]["state"] != entries[2]["state"]
    )
    assert entries[3] == entries[4]
    assert entries[1]["binding"]["model"] == entries[6]["binding"]["model"]
    assert (
        entries[1]["binding"]["registration"] != entries[6]["binding"]["registration"]
    )
    assert not any(
        r["motion"] or r["release"] or r["controller_reentry"] for r in entries
    )


@pytest.mark.parametrize(
    "path,value",
    [
        ("ambiguous", True),
        ("state", "reused"),
        ("independent_camera", False),
        ("measurement_origin", "posterior"),
        ("binding.association", "replacement"),
        ("masked", ["coupler"]),
        ("native_mask", None),
        ("decoded.worst_px", 2.00001),
        ("native.wall.contrast", 19),
        ("interior_bounded", False),
        ("both_axles", False),
        ("profile_valid", False),
        ("minimum_bilateral", 10),
        ("continuous", False),
        ("post_confirmation", False),
        ("extrapolated", True),
        ("visible_span_m", [0.15, 0.384]),
        ("owner_pass", False),
        ("centre_m", [0.167, 0.169]),
        ("edge_m", [0.135, 0.136]),
        ("sequence", 2),
        ("unknown", ["depth"]),
        ("effect_record", None),
        ("joint_bounds", False),
        ("held_groups.print", ["fit-a"]),
        ("test", ["fit-a"]),
        ("original", "prior"),
        ("exposure_review_ns", [195, 196]),
        ("until_ns", 230),
        ("phase", "unknown"),
        ("binding.registration", "foreign"),
        ("binding.source_clock", "unbound"),
        ("binding.basis", "other"),
        ("packet", None),
        ("terminal_verified", False),
    ],
)
def test_terminal_loss(path: str, value: Any) -> None:
    s: Segment = start()
    row: Record = state(s, 1, 203)
    target: Record = row
    steps: list[str] = path.split(".")
    for part in steps[:-1]:
        target = target[part]
    target[steps[-1]] = value
    first: Record = s.inspect(row, 205)
    assert first["action"] == "observe" and first["scope"] == "camera"
    assert s.inspect(state(s, 2, 209), 211) == first


@pytest.mark.parametrize("key", sorted(FIELDS))
def test_exceed_joint_limit(key: str) -> None:
    s: Segment = start()
    row: Record = state(s, 1, 203)
    row["bounds"][key] = [0.0, 2.0]
    row["state"] = digest({"at": row["original"], "bounds": row["bounds"]})
    result: Record = s.inspect(row, 205)
    assert result["action"] == "outside" and key in result["reason"]


def test_closed_and_expired() -> None:
    s: Segment = start()
    r: Record = state(s, 1, 203)
    ok: Record = s.inspect(r, 205)
    assert s.eligible(206, "test_ns", ok["support"])
    second: Record = s.inspect(state(s, 2, 209), 211)
    assert not s.eligible(211, "test_ns", ok["support"])
    assert s.eligible(226, "test_ns", second["support"])
    assert not s.eligible(227, "test_ns", second["support"])
    assert s.inspect(state(s, 3, 228), 230)["action"] == "observe"
    s = start()
    r = state(s, 1, 203)
    r["held_pixels"] = r["fit_pixels"]
    assert s.inspect(r, 205)["action"] == "observe"


def test_persistent_revocation() -> None:
    s: Segment = start()
    r: Record = state(s, 1, 203)
    r["permanent_change"] = True
    close: Record = s.inspect(r, 205)
    assert close["action"] == "invalidate" and close["scope"] == "history"
    base, fresh, model = example()
    assert (
        activate(
            base,
            renew(fresh),
            431,
            230,
            "now-new",
            model,
            digest(model),
            "sensor",
            close,
        )[1]
        is None
    )


def test_references_never_fix_weak_rail_support() -> None:
    base, fresh, model = example()
    pin: str = digest(model)
    fresh["modes_mm"]["bias"] = None
    result, s = activate(base, fresh, 201, 1, "now", model, pin, "sensor")
    assert result["action"] == "one" and not s
    fresh["delta"]["height"] = [-0.1, 0.7]
    assert (
        activate(base, fresh, 201, 1, "now", model, pin, "sensor")[0]["action"]
        == "hold"
    )


@pytest.mark.parametrize(
    "attack",
    ["rank", "circular", "hidden", "unknown", "digest", "return", "unverified"],
)
def test_model(attack: str) -> None:
    base, fresh, model = example()
    pin: str = digest(model)
    if attack == "rank":
        model["cycle"]["influence"] = [0.0, 1.0, 1.0, 1.0]
    elif attack == "circular":
        model["excluded"] = model["training"]
    elif attack == "hidden":
        model["patterns"]["mock-span"]["visible"] = [[1.0, 0.0], [1.0, 0.0]]
    elif attack == "unknown":
        model["unknown"] = ["gauge"]
    elif attack == "digest":
        model["limits"]["vertical_m"] = [-1.0, 1.0]
    elif attack == "return":
        model["return_verified"] = False
    else:
        model["joint_domain_verified"] = False
    if attack != "digest":
        pin = digest(model)
    assert activate(base, fresh, 201, 1, "now", model, pin, "sensor")[1] is None


def test_late_packet_after_cut() -> None:
    s: Segment = start()
    r: Record = state(s, 1, 203)
    r["binding"]["epoch"] = "early"
    assert s.inspect(r, 205)["action"] == "stale"
    assert s.inspect(state(s, 1, 204), 206)["action"] == "supported"


def test_ledger_model_survives_support_loss(tmp_path: Path) -> None:
    from oasis_perception.qualification.design import SITES
    from oasis_perception.qualification.ledger import GENESIS
    from oasis_perception.qualification.ledger import Ledger
    from synthetic import observation

    b, f, m = example()
    # Keep the signed physical review and input observations outside dynamic history.
    log: Ledger = Ledger(tmp_path / "local.db")
    originals: list[str] = []
    head: str = GENESIS
    for site in SITES:
        head = log.append(head, "observation", observation(site), [])
        originals.append(head)
    cert: str = log.append(head, "certificate", b, originals)
    study: str = log.append(
        cert,
        "observation",
        {
            "training": m["training"],
            "test": m["excluded"],
            "return": m["unload_checks"],
        },
        [],
    )
    approved: str = log.append(study, "decision", m, [cert, study])
    verification: str = log.append(approved, "verification", f, [cert, approved])
    support: str = log.append(
        verification, "decision", {"support": "short"}, [verification]
    )
    loss: str = log.append(
        support, "revoke", {"reason": "lost correspondence"}, [verification]
    )
    reopened: Ledger = Ledger(log.path)
    rows, retired = reopened.read(loss)
    assert {support, verification} <= retired and not {cert, study, approved} & retired
    assert digest(rows[approved]["value"]) == digest(m)
    assert reopened.evaluate(loss, 230, 220, "now")["action"] == "hold"
    fresh: str = reopened.append(loss, "verification", renew(f), [cert, approved])
    assert reopened.evaluate(fresh, 431, 230, "now-new")["action"] == "automatic"
    end: str = log.append(
        fresh, "revoke", {"reason": "construction changed"}, [approved]
    )
    rows, retired = log.read(end)
    assert {fresh, approved} <= retired and cert not in retired
    assert log.evaluate(end, 432, 230, "now-new")["action"] == "hold"


def test_material_observability() -> None:
    from probe import profile

    study: Record = profile()
    assert study["linear"]["rank"] == 3 and not study["linear"]["hidden_mode"]
    assert study["hidden_120"]["hidden_mode"]
    assert study["unknown_bank_from_centres"]["hidden_mode"]
    assert not study["unknown_bank_from_both_heads"]["hidden_mode"]
