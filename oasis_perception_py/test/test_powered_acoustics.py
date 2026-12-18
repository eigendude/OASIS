################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Validate offline motor acoustics with known signals and missing observations."""

from __future__ import annotations

from pathlib import Path

import numpy as np
from oasis_perception.acoustics.kinematics import Motion
from oasis_perception.acoustics.kinematics import context
from oasis_perception.acoustics.qualification import overhead
from oasis_perception.acoustics.recording import NS
from oasis_perception.acoustics.shadow import partial
from oasis_perception.acoustics.shadow import spectral_evidence
from oasis_perception.acoustics.spectrum import SIZE
from oasis_perception.acoustics.spectrum import features
from oasis_perception.acoustics.telemetry import Row
from oasis_perception.acoustics.telemetry import Telemetry
from oasis_perception.cli.powered_acoustics import playback


def test_sideband_pair_and_unrelated_tone(tmp_path: Path) -> None:
    t: np.ndarray = 2 * np.pi * np.arange(SIZE) / SIZE
    raw: np.ndarray = (
        6000 * np.sin(125 * t)
        + 2500 * np.sin(117 * t)
        + 2000 * np.sin(133 * t)
        + 800 * np.sin(64 * t)
    ).astype("<i2")
    row, spectrum = features(raw)
    row["stamp_ns"] = NS
    idle: np.ndarray = np.full((20, len(spectrum)), -90.0)
    tracks = spectral_evidence([row], spectrum[None, :], idle, tmp_path)
    assert row["h1_side_hz"] == 62.5
    assert row["independent_hz"] == 500
    assert len(tracks) == 1
    idle[:, :] = spectrum
    assert not spectral_evidence([row], spectrum[None, :], idle, tmp_path)
    assert row["h1_side_hz"] is None


def test_velocity_confounding() -> None:
    rows: list[Row] = [
        {
            "stamp_ns": (i + 1) * NS,
            "energized": True,
            "clipped": 0,
            "volts": i,
            "x_mm": i * i,
            "speed_mm_s": 10 * i + 20 * (i % 2),
            "carrier": i * 2,
            "tone": 400 + 5 * i + 10 * (i % 2),
        }
        for i in range(12)
    ]
    assert partial(rows, "carrier")["partial_r"] is None
    assert partial(rows, "tone", True)["partial_r"] > 0.99
    assert partial(rows[:7], "tone")["partial_r"] is None


def test_load_transition_without_camera(tmp_path: Path) -> None:
    motion: Motion = Motion(tmp_path, Telemetry(tmp_path / "absent"))
    rows: list[Row] = []
    for i in range(32):
        drive: bool = i >= 8
        rows.append(
            {
                "stamp_ns": NS + i * 32000000,
                "station_ns": i,
                "far_ns": i,
                "station_ma": 200 if 10 <= i < 26 else 100,
                "far_ma": 55,
                "state": "powered untracked" if drive else "off",
                "volts": int(drive),
                "duty": int(drive),
            }
        )
    context(rows, motion)
    assert not any(r["contact_candidate"] for r in rows[:26])
    assert rows[26]["contact_candidate"]
    assert rows[26]["phase"] == "powered, motion unknown"
    assert rows[26]["speed_mm_s"] is None


def test_camera_gaps_and_landmarks(tmp_path: Path) -> None:
    data: Telemetry = Telemetry(tmp_path / "absent")
    stamps: list[int] = [NS + i * 65000000 for i in range(-2, 3)]
    data.times["camera"] = stamps
    for i, t in enumerate(stamps):
        data.data["camera"][t] = {"mm": i * 6.5, "front_mm": i * 13}
    motion: Motion = Motion(tmp_path, data)
    assert np.isclose(motion.measure(NS)["velocity_mm_s"], 100)
    motion.phases.append((NS, "approach"))
    assert motion.measure(NS)["velocity_mm_s"] is None
    motion.phases.clear()
    stamps.pop(2)
    assert motion.measure(NS)["velocity_mm_s"] is None


def test_gain_is_derivative_only() -> None:
    raw: np.ndarray = np.array([-32768, 0, 32767], dtype="<i2")
    result, gain = playback(raw)
    assert gain == -3 and max(abs(result)) < 23200
    assert raw.tolist() == [-32768, 0, 32767]
    assert playback(np.array([12]))[1] == 30


def test_combined_cost() -> None:
    meta: Row = {
        "elapsed_s": 2,
        "before": {"usb/urbnum": 10, "net/tx": 20},
        "after": {"usb/urbnum": 2010, "net/tx": 999},
        "cpu_s": 0.10,
        "storage_bytes": 210000,
        "publisher": True,
        "published_bytes": 192000,
        "frames": 96000,
    }
    cost = overhead(meta)
    assert cost["cpu_percent_one_core"] == 5
    assert cost["publication_complete"]
    assert cost["usb_requests"] == 2000
    assert cost["submitted_pcm_mbps"] == 0.768
    assert cost["host_network_bytes"]["net/tx"] == 979
    meta["publisher_error"] = "offline"
    assert not overhead(meta)["publication_complete"]
