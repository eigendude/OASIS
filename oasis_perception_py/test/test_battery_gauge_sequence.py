################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from math import nan

import pytest
from oasis_perception.battery_gauge.sequence import FlashCalibration
from oasis_perception.battery_gauge.sequence import GaugeSequence


CENTER: tuple[float, float] = (70.0, 100.0)
WIDTH: float = 20.0


def test_agreement_and_losses() -> None:
    sequence: GaugeSequence = GaugeSequence()
    counts: list[int | None] = [4, 4, 4, 3, 2, 3, 3, 3, None, 2, 2, 2]
    expected: list[int | None] = [
        None,
        None,
        100,
        None,
        None,
        None,
        None,
        75,
        None,
        None,
        None,
        50,
    ]
    readings: list[int | None] = [
        sequence.update(bars, frame / 15, CENTER, WIDTH)
        for frame, bars in enumerate(counts)
    ]
    assert readings == expected


def test_duplicate_gap_and_target_jump() -> None:
    sequence: GaugeSequence = GaugeSequence()
    assert sequence.update(4, 0.0, CENTER, WIDTH) is None
    assert sequence.update(4, 0.1, CENTER, WIDTH) is None
    assert sequence.update(4, 0.1, CENTER, WIDTH) is None
    assert sequence.update(4, 0.05, CENTER, WIDTH) is None
    assert sequence.update(4, 0.2, CENTER, WIDTH) is None
    assert sequence.update(4, 0.3, CENTER, WIDTH) is None
    assert sequence.update(4, 0.4, CENTER, WIDTH) == 100
    assert sequence.update(4, 2.0, CENTER, WIDTH) is None
    assert sequence.update(4, 2.1, CENTER, WIDTH) is None
    assert sequence.update(4, 2.2, (100.0, 100.0), WIDTH) is None
    assert sequence.update(4, 2.3, (102.0, 100.0), WIDTH) is None
    assert sequence.update(4, 2.4, (104.0, 100.0), WIDTH) == 100
    assert sequence.update(4, nan, CENTER, WIDTH) is None
    assert sequence.update(4, 2.5, None) is None
    assert sequence.update(4, 2.6, CENTER, 0.0) is None


def test_camera_clock_restart_requires_three_new_exposures() -> None:
    sequence: GaugeSequence = GaugeSequence()
    for stamp in (100.0, 100.1, 100.2):
        sequence.update(3, stamp, CENTER, WIDTH)
    readings: list[int | None] = [
        sequence.update(2, stamp, CENTER, WIDTH) for stamp in (1.0, 1.1, 1.2, 1.3)
    ]
    assert readings == [None, None, None, 50]


def test_uncalibrated_low_states_stay_unknown() -> None:
    sequence: GaugeSequence = GaugeSequence()
    for frame in range(150):
        bars: int = 1 if frame >= 75 else int(frame % 10 >= 5)
        assert sequence.update(bars, frame / 15, CENTER, WIDTH) is None


def test_calibrated_low_states() -> None:
    # Artificial timing for exercising the state machine
    calibration: FlashCalibration = FlashCalibration(0.9, 1.1, 0.32)
    sequence: GaugeSequence = GaugeSequence(calibration)
    readings: list[int | None] = [
        sequence.update(int(i % 20 >= 8), i / 20, CENTER, WIDTH) for i in range(80)
    ]
    assert all(value is None for value in readings[:50])
    assert readings[50] == 0
    assert set(readings) == {None, 0}
    assert all(readings[i] is None for i in range(80) if i % 20 < 8)

    steady: GaugeSequence = GaugeSequence(calibration)
    for frame in range(22):
        assert steady.update(1, frame / 20, CENTER, WIDTH) is None
    assert steady.update(1, 1.15, CENTER, WIDTH) == 25


@pytest.mark.parametrize("disturbance", ["missing", "slow", "irregular"])
def test_unconfirmed_flashes(disturbance: str) -> None:
    sequence: GaugeSequence = GaugeSequence(FlashCalibration(0.9, 1.1, 0.32))
    for i in range(100):
        bars: int | None = int(i % 20 >= 8)
        stamp: float = i / 20
        if disturbance == "missing" and bars == 0:
            bars = None
        if disturbance == "slow":
            stamp = 0.23 * i
        if disturbance == "irregular":
            bars = int(i % 16 >= 8)
        assert sequence.update(bars, stamp, CENTER, WIDTH) is None


def test_invalid_calibration() -> None:
    with pytest.raises(ValueError):
        FlashCalibration(0.5, 0.6, 0.35)


def test_isolated_unresolved_frame_during_known_flash_phase() -> None:
    sequence: GaugeSequence = GaugeSequence(FlashCalibration(0.86, 1.08, 0.39))
    readings: list[int | None] = []
    for frame in range(120):
        # One unreadable exposure per cycle, bracketed by resolved dark frames
        bars: int | None = None if frame % 15 == 3 else int(frame % 15 >= 7)
        value: int | None = sequence.update(
            bars, frame / 15, CENTER if bars is not None else None, WIDTH
        )
        if bars is None:
            assert value is None
        readings.append(value)
    assert set(readings) == {None, 0}
