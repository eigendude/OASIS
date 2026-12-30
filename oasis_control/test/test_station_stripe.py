# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Independent local stripe from a bridge exposure, never a second T0 fix."""

from __future__ import annotations

from copy import deepcopy

import pytest

from oasis_control.measurement.support import Row
from oasis_control.train import contact
from oasis_control.train import stripe


def source(ns: int = 900000000, sequence: int = 7) -> Row:
    # Historical V1. The marked wheel was placed at nominal 144 mm
    edge: Row = {
        "striped": True,
        "valid": True,
        "u_px": 509.7651401308194,
        "v_px": 298.0126165550382,
        "side_y_m": 0.19163835621337102,
        "edge_m": 0.14320405579347686,
        "s_m": 0.1438343176520757,
    }
    raw: Row = {
        "grid": {
            "aligned": True,
            "median_px": 0.363,
            "worst_px": 0.685,
            "contrast": 80.0,
        },
        "candidates": [edge],
        "status": "observed",
        "s_m": edge["s_m"],
    }
    sample: Row = contact.measurement(raw, ns, {})
    return {
        "kind": "station",
        "ns": ns,
        "clear": False,
        "pipeline_valid": True,
        "quality": "missing",
        "track_survey": sample["survey"],
        "registration_valid": False,
        "contact": sample,
        "sequence": sequence,
        "publisher": "aabb",
        "receipt_ns": ns + 1000,
        "stripe": stripe.measurement(sample, sequence, "aabb"),
    }


def test_print_edge() -> None:
    raw: Row = source()
    original: Row = deepcopy(raw)
    assert contact.position(raw) == pytest.approx(143.83432)
    local: Row = stripe.Stream(PIN).read(raw, raw["receipt_ns"])
    assert local["rear_m"] == pytest.approx(0.06255, abs=0.0001)
    assert local["ns"] == raw["ns"]
    assert local["stripe"]["absolute_covariance"] is None
    assert raw == original
    assert stripe.Stream({}).read(raw, raw["receipt_ns"]) is raw
    with pytest.raises(ValueError):
        contact.position(local)


PIN: Row = {"stripe_registration": stripe.DIGEST}


@pytest.mark.parametrize(
    "error",
    [
        "side",
        "edge",
        "missing",
        "grid",
        "contrast",
        "ambiguous",
        "support",
        "survey",
        "camera",
        "contact",
        "clear",
        "competing",
        "clock",
        "source",
        "receipt",
        "future",
        "conflict",
        "uncertainty",
    ],
)
def test_rejection(error: str) -> None:
    v: Row = source()
    c: Row = v["contact"]
    p: Row = c["candidates"][0]
    if error == "side":
        p["side_y_m"] = float("nan")
    elif error == "edge":
        p["edge_m"] += 0.002
    elif error == "missing":
        c["candidates"] = []
    elif error == "grid":
        c["grid"]["worst_px"] = 2.000001
    elif error == "contrast":
        c["grid"]["contrast"] = 19.99
    elif error == "ambiguous":
        c["candidates"].append(dict(p, valid=False))
    elif error == "support":
        c["supported"] = False
    elif error == "survey":
        v["track_survey"] = "other"
    elif error == "camera":
        c["camera_calibration"] = "changed"
    elif error == "contact":
        c["registration"] = "changed"
    elif error == "clear":
        v["clear"] = True
    elif error == "competing":
        v["rear_m"] = v["stripe"]["rear_m"]
    elif error == "clock":
        v["ns"] += 1
    elif error == "source":
        v["sequence"] += 1
    elif error == "receipt":
        v["receipt_ns"] = None
    elif error == "future":
        v["receipt_ns"] = v["ns"] + 10001
    elif error == "conflict":
        v["stripe"]["rear_m"] = c["s_m"]
    else:
        v["stripe"]["absolute_covariance"] = 0.0
    with pytest.raises(ValueError):
        stripe.Stream(PIN).read(v, v["ns"] + 10000)


def test_missing_not_clear() -> None:
    v: Row = source()
    c: Row = v["contact"]
    c.update(status="missing", candidates=[], s_m=None, supported=False)
    v["stripe"] = stripe.measurement(c, v["sequence"], v["publisher"])
    for flag in (True, False):
        row: Row = stripe.Stream(PIN).read(dict(v, clear=flag), v["receipt_ns"])
        assert row["rear_m"] is None and row["clear"] is flag
        assert row["quality"] == "missing"
    c["candidates"] = [{"u": 130}]
    with pytest.raises(ValueError):
        stripe.Stream(PIN).read(dict(v, clear=True), v["receipt_ns"])


def test_outside_is_no_gap_credit() -> None:
    v: Row = source()
    c: Row = v["contact"]
    p: Row = c["candidates"][0]
    p["edge_m"] += 0.1
    p["s_m"] += 0.1
    c["s_m"] = p["s_m"]
    v["stripe"] = stripe.measurement(c, v["sequence"], v["publisher"])
    r: Row = stripe.Stream(PIN).read(v, v["receipt_ns"])
    assert r["quality"] == "outside" and r["rear_m"] is None and not r["clear"]


@pytest.mark.parametrize(
    "reason", ["publisher", "generation", "sequence", "native", "sensor"]
)
def test_epoch(reason: str) -> None:
    stream: stripe.Stream = stripe.Stream(PIN)
    for i in range(2):
        v: Row = source(900000000 + i * 40000000, 7 + i)
        n: Row = {
            "header_ns": v["ns"],
            "sensor_ns": 300000000 + i * 40000000,
            "generation": 9,
            "sequence": 19 + i,
        }
        if i:
            if reason == "publisher":
                v["publisher"] = "ccdd"
            elif reason == "generation":
                n["generation"] += 1
            elif reason == "sequence":
                v["sequence"] -= 1
            elif reason == "native":
                n["sequence"] -= 1
            else:
                n["sensor_ns"] -= 40000000
        v["contact"].update(
            native=n, camera_frame="camera", camera_calibration=stripe.BINNED
        )
        v["stripe"] = stripe.measurement(v["contact"], v["sequence"], v["publisher"])
        if i:
            with pytest.raises(ValueError):
                stream.read(v, v["receipt_ns"])
        else:
            assert stream.read(v, v["receipt_ns"])["quality"] == "direct"


def test_native_reprojection() -> None:
    pytest.importorskip("cv2")
    from oasis_control.measurement.panel import Panel

    panel: Panel = Panel(contact.SPEC)
    raw: Row = source()["contact"]
    p: Row = raw["candidates"][0]
    edge: float = p.pop("edge_m")
    # The native packet has no edge. Reconstruct it from the camera rays
    panel.native_edge(raw)
    assert p.pop("edge_m") == pytest.approx(edge, abs=1e-10)
    p["side_y_m"] += 0.0001
    panel.native_edge(raw)
    assert "edge_m" not in p
    assert stripe.measurement(raw, 7, "aabb") is None
