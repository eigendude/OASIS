################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Tests for the ROS-independent motor study logic."""

from __future__ import annotations

import pytest

from oasis_control.lego_models.motor_study import MotorStudyLease
from oasis_control.lego_models.motor_study import Passage
from oasis_control.lego_models.motor_study import PassageDetector


def test_passage_debounce_and_lap() -> None:
    detector: PassageDetector = PassageDetector(2)
    assert detector.update(True, 1.0) is None
    assert detector.update(True, 1.1) is None
    assert detector.clear
    assert detector.update(False, 2.0) is None
    assert detector.update(True, 2.1) is None
    assert detector.update(False, 3.0) is None
    assert detector.update(False, 3.1) is None
    assert detector.update(True, 4.0) is None
    first: Passage | None = detector.update(True, 4.1)
    assert first is not None
    assert first.occlusion_seconds == pytest.approx(1.0)
    assert first.gate_speed(0.2) == pytest.approx(0.2)
    assert first.gate_speed(0.0) is None
    assert first.lap_seconds is None
    assert detector.update(False, 7.0) is None
    assert detector.update(False, 7.1) is None
    assert detector.update(True, 8.0) is None
    second: Passage | None = detector.update(True, 8.1)
    assert second is not None
    assert second.lap_seconds == pytest.approx(4.0)
    assert second.lap_speed(2.0) == pytest.approx(0.5)


def test_starts_occluded_and_rejects_old_stamps() -> None:
    detector: PassageDetector = PassageDetector(2)
    assert detector.update(False, 1.0) is None
    assert detector.update(False, 1.1) is None
    assert detector.update(True, 2.0) is None
    assert detector.update(True, 2.1) is None
    assert detector.clear
    assert detector.update(False, 1.5) is None
    assert detector.clear
    detector.reset()
    assert not detector.clear


def test_lease_requires_arm_and_expires() -> None:
    lease: MotorStudyLease = MotorStudyLease(0.25)
    assert not lease.accept(1.0, 1_000_000_000, 999_000_000, b"a")
    assert lease.arm(1.0, 1_000_000_000)
    assert not lease.arm(1.0, 1_000_000_000)
    assert not lease.accept(1.1, 1_100_000_000, 999_000_000, b"a")
    assert lease.accept(1.1, 1_100_000_000, 1_090_000_000, b"a")
    assert not lease.accept(1.2, 1_200_000_000, 1_190_000_000, b"b")
    assert not lease.accept(1.2, 1_200_000_000, 1_090_000_000, b"a")
    assert not lease.expired(1.33)
    assert lease.expired(1.35)
    assert not lease.accept(1.36, 1_360_000_000, 1_350_000_000, b"a")
    assert lease.disarm()
    assert not lease.accept(1.4, 1_400_000_000, 1_390_000_000, b"a")
    assert lease.arm(1.5, 1_500_000_000)
    assert not lease.accept(1.55, 1_550_000_000, 1_490_000_000, b"a")
    assert lease.accept(1.55, 1_550_000_000, 1_540_000_000, b"b")


def test_start_run_preserves_clear_gate_but_discards_old_lap() -> None:
    detector: PassageDetector = PassageDetector(2)
    detector.update(True, 1.0)
    detector.update(True, 1.1)
    detector.update(False, 2.0)
    detector.update(False, 2.1)
    detector.update(True, 3.0)
    detector.update(True, 3.1)
    detector.start_run()
    assert detector.clear
    detector.update(False, 4.0)
    detector.update(False, 4.1)
    detector.update(True, 5.0)
    passage: Passage | None = detector.update(True, 5.1)
    assert passage is not None
    assert passage.occlusion_seconds == pytest.approx(1.0)
    assert passage.lap_seconds is None
