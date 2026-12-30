# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Ordinary Yellow Motor 01 startup, protection and parking settings."""

from math import ceil

from oasis_control.measurement.feeder import IRMS
from oasis_control.measurement.support import Row
from oasis_control.train.observations import FRAME_GAP
from oasis_control.train.protection import MAX_INDICATED_A
from oasis_drivers.hardware.station_camera import MODES


REST_S: float = 1 / 3
# Include both endpoints plus three spare slots for timing variation
HISTORY_CAPACITY: int = ceil(max(MODES) * (REST_S + FRAME_GAP)) + 4


# Both limits are retained screening settings for this installation.
# Neither is a component rating or a universal motor stall current. See
# docs/station-operation.md for provenance and the limits of these checks.
#
# Installed dual feeder and camera pins from the reviewed D configuration.
# Only origin, departure and final braking parameters are shared. The
# resident constructs its own ramp and return, independent of study files.
# All distances in mm, times in s, currents in A and powers in W. Voltage
# screens in V, bandgap in ADC codes and reference drift as a fraction.
PROFILE: Row = {
    "equipment": "station-uno-758303334383514071D1",
    "equipment_sha256": "70f0d08e8508343a4cafa02b1bf37caa3ef9c53a14b82e9a3112e785a24c75f8",
    "topology": "Motor 01 yellow reference dual feeder",
    "calibration": {
        "full.jpg": "f0b7770886aed2c07f80af21eed6af9849be9951e1beacd5517b5318569e47bb",
        "intrinsics.json": "f97a50fe6ba8542396bd75381f5258f7412d4cfefe09b058026f2fb5c44b4044",
        "registration.json": "53e05e3aff758598a2763949a97f790bb3c48ea3ee487216fb8071eccf9a7647",
        "tilted.jpg": "8aecb88970383f031e0d7232cbf2e46ec0440e67488af285c36982941d28b035",
    },
    "stops": {
        "bandgap": [186, 272],
        "irms": IRMS,
        "branch_a": MAX_INDICATED_A,
        "branch_v": 12.0,
        "idle_after_s": 0.4,
        "idle_rms_v": 0.7745966692414834,
        "rail_v": 5.7,
        "reference_fraction": 0.08,
        "supply_v": [10.8, 13.2],
    },
    "policy": {
        "advance_mm": 4,
        "current_pairs": 15,
        "depart_mm": 10,
        "dispatch_s": 0.04,
        "entry_mm": 80,
        "fit": 5,
        "frames": HISTORY_CAPACITY,
        # Keep the original eight samples or at least 450 ms of
        # history (seven intervals at 15 Hz, fourteen at 30 Hz)
        "history_s": 0.45,
        "gap_s": FRAME_GAP,
        # Retain the reviewed time lead for stopping at both rates.
        # A faster camera does not establish a shorter stopping margin.
        "half_frame_s": 0.03333333333333333,
        "ignore_s": 5,
        "late_s": 0.05,
        "min_lap_s": 10,
        "origin_mm": [15, 100],
        "park_mm": [15, 65],
        "plane_mm": 40,
        "power_s": 1,
        "rest_frames": 6,
        "rest_s": REST_S,
        "settle_s": 1,
        "spread_mm": 2,
        "stall_s": 0.5,
        "irms": IRMS,
        "sum_a": MAX_INDICATED_A,
        "sum_w": -0.15,
        "support_s": 0.9,
        "travel_mm": [7, 37],
    },
    "approach": True,
    "legs": [
        {"budget_s": 4, "hold_s": 1, "kind": "origin"},
        {"budget_s": 1, "kind": "depart"},
        {"budget_s": 55, "kind": "park"},
    ],
}
