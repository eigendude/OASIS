# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Direct local panel end for a separately reviewed fixed-drive policy."""

from __future__ import annotations

import json
from hashlib import sha256
from math import isfinite
from typing import Any

from oasis_control.measurement.support import Row
from oasis_control.train import contact
from oasis_control.train.station_grade import SURVEY
from oasis_control.train.station_grade import XYZ

# Only this survey supplied the print axis and origin
BRIDGE: str = "bc58b82c8e9774ce307a1dc05cc27ff60be8e9322cbf3983f01f351e251dbdc5"

# SHA-256 of the calibrated IMX219 binned readout
BINNED: str = "15424280070ca34dc3e6f324fcd563ae788ca4f89ca11aef95b120e255b06ab9"

# T0_from_board, bridge survey. The origin is the print centre. The
# first rotation column points right. Keep height and depth in the dot
# product, since the board is neither plumb nor parallel to the rail.
ORIGIN_MM: tuple[float, ...] = (
    202.10976065367936,
    26.927014418838823,
    123.57281036547523,
)
RIGHT: tuple[float, ...] = (
    -0.9938808690799928,
    0.03489957489472392,
    0.10479903505741628,
)
# Top of the two-plate stripe, rail height plus 88 mm
HEIGHT_MM: float = 107.2

# Local metres, restricted to the historical A3 to H1 placement range.
# This screen cannot establish stopping distance or absolute accuracy.
SPAN: tuple[float, float] = (-0.011, 0.094)
DIGEST: str = sha256(
    json.dumps(
        [
            "bridge-stripe/1",
            BRIDGE,
            contact.DIGEST,
            BINNED,
            ORIGIN_MM,
            RIGHT,
            HEIGHT_MM,
            SPAN,
        ]
    ).encode()
).hexdigest()


def finite(*values: Any) -> bool:
    return all(type(v) in (float, int) and isfinite(float(v)) for v in values)


def measurement(sample: Row, sequence: int, publisher: str) -> Row | None:
    """Join one edge and measured side plane. Never infer a fix from contact."""
    g: Row = sample.get("grid") or {}
    worst: Any = g.get("worst_px", g.get("max_px", -1.0))
    stamp: int = sample["ns"]
    if not (
        type(stamp) is int
        and stamp > 0
        and type(sequence) is int
        and sequence > 0
        and isinstance(publisher, str)
        and publisher
        and sample.get("survey") == SURVEY == BRIDGE
        and contact.SPEC.get("track_y_mm", 180.0) == XYZ[1][1] * 1000
        and sample.get("registration") == contact.DIGEST
        and g.get("aligned") is True
        and not ("max_px" in g and "worst_px" in g)
        and finite(g.get("median_px"), worst, g.get("contrast"))
        and 0 <= g["median_px"] <= min(0.8, worst)
        and worst <= 2
        and g["contrast"] >= 20
    ):
        return None
    native: Row = sample.get("native") or {}
    if (native or "camera_calibration" in sample or "camera_frame" in sample) and not (
        sample.get("camera_calibration") == BINNED
        and sample.get("camera_frame") == "camera"
    ):
        return None
    if native and not (
        native.get("header_ns") == stamp
        and type(native.get("generation")) is int
        and native["generation"] > 0
        and type(native.get("sensor_ns")) is int
        and native["sensor_ns"] > 0
        and type(native.get("sequence")) is int
        and native["sequence"] >= 0
    ):
        return None
    result: Row = {
        "ns": stamp,
        "sequence": sequence,
        "publisher": publisher,
        "generation": native.get("generation"),
        "camera_frame": sample.get("camera_frame"),
        "camera_calibration": sample.get("camera_calibration"),
        "sensor_ns": native.get("sensor_ns"),
        "native_sequence": native.get("sequence"),
        "registration": DIGEST,
        "calibration": contact.DIGEST,
        "survey": SURVEY,
        "shared_parameter_key": DIGEST,
        "placement_estimate_m": contact.SPEC["placement_estimate_m"],
        "placement_kind": contact.SPEC["placement_kind"],
        "absolute_covariance": None,
        "support_m": list(SPAN),
        "rear_m": None,
        "status": "missing",
    }
    candidates: list[Row] = [
        p for p in sample.get("candidates", []) if p.get("striped") is True
    ]
    if (
        sample.get("status") == "missing"
        and sample.get("s_m") is None
        and not candidates
        and not native
    ):
        return result
    if not (sample.get("status") == "observed" and len(candidates) == 1):
        return None
    p: Row = candidates[0]
    if not (
        p.get("valid") is True
        and finite(*(p.get(k) for k in ("u_px", "v_px", "side_y_m", "edge_m", "s_m")))
        and 0 <= p["u_px"] < 640
        and 0 <= p["v_px"] < 480
        and XYZ[1][1] + 0.003 <= p["side_y_m"] <= XYZ[1][1] + 0.025
        and p["s_m"] == sample["s_m"]
        and abs(p["edge_m"] + contact.SPEC["edge_to_contact_mm"] * 0.001 - p["s_m"])
        < 1e-9
    ):
        return None
    point: tuple[float, ...] = (1000 * p["edge_m"], 1000 * p["side_y_m"], HEIGHT_MM)
    x: float = sum((a - b) * u for a, b, u in zip(point, ORIGIN_MM, RIGHT)) * 0.001
    supported: bool = contact.SPAN[0] <= p["s_m"] <= contact.SPAN[1]
    if sample.get("supported") is not supported:
        return None
    # A visible end outside the placement range is still occupied.
    # It cannot supply a crossing or earn the single missing-frame gap.
    if not supported or not SPAN[0] <= x <= SPAN[1]:
        return dict(result, status="outside")
    return dict(
        result,
        rear_m=x,
        status="direct",
        u_px=p["u_px"],
        v_px=p["v_px"],
        side_y_m=p["side_y_m"],
        edge_m=p["edge_m"],
    )


class Stream:
    """Adapt only a pinned route. Keep native and video counters distinct."""

    def __init__(self, policy: Row) -> None:
        self.enabled: bool = "stripe_registration" in policy
        if self.enabled and policy["stripe_registration"] != DIGEST:
            raise ValueError("Unpaired fixed-drive stripe registration")
        self.camera: tuple[str | None, str | None] | None = None
        self.publisher: str = ""
        self.sequence: int = 0
        self.stamp: int = 0
        self.generation: int | None = None
        self.sensor: int = 0
        self.ordinal: int = -1

    def read(self, view: Row, now: int) -> Row:
        """Consume one new raw exposure. An invalid registration is never clear."""
        if not self.enabled:
            return view
        try:
            r: Row | None = measurement(
                view["contact"], view["sequence"], view["publisher"]
            )
            if not (
                r
                and r == view["stripe"]
                and view.get("kind") == "station"
                and view.get("pipeline_valid") is True
                and view.get("registration_valid") is False
                and view.get("track_survey") == SURVEY
                and view.get("rear_m") is None
                and type(view["clear"]) is bool
                and (
                    not view["clear"]
                    or (
                        r["status"] == "missing"
                        and not view["contact"].get("candidates")
                    )
                )
                and type(view.get("receipt_ns")) is int
                and r["ns"] <= view["receipt_ns"] <= now
                and type(view["ns"]) is int
                and self.stamp < view["ns"] == r["ns"]
                and (not self.publisher or self.publisher == r["publisher"])
                and self.sequence < r["sequence"]
            ):
                raise ValueError("Invalid fixed-drive stripe")
            camera: tuple[str | None, str | None] = (
                r["camera_frame"],
                r["camera_calibration"],
            )
            if self.camera is not None and camera != self.camera:
                raise ValueError("Changed stripe camera")
            self.camera = camera
            if r["generation"] is not None:
                if not (
                    self.generation in (None, r["generation"])
                    and self.sensor < r["sensor_ns"]
                    and self.ordinal < r["native_sequence"]
                ):
                    raise ValueError("Discontinuous native stripe")
                self.generation = r["generation"]
                self.sensor = r["sensor_ns"]
                self.ordinal = r["native_sequence"]
            self.publisher = r["publisher"]
            self.sequence = r["sequence"]
            self.stamp = r["ns"]
            return dict(
                view,
                rear_m=r["rear_m"],
                quality=r["status"],
            )
        except (TypeError, KeyError, AttributeError, OverflowError) as exc:
            raise ValueError("Malformed fixed-drive exposure") from exc
