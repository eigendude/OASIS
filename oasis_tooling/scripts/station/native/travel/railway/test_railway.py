# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Binding and endpoint invariants without camera, credentials or recordings."""

from __future__ import annotations

from typing import Any

import numpy as np
import pytest
from continuous import Interval
from continuous import support
from geometry import PIVOT
from geometry import ZERO
from geometry import deform
from sidecar import Audit
from sidecar import pack
from sidecar import sha


def header(i: int) -> tuple[int, ...]:
    h: list[int] = [0] * 32
    h[:3] = [1, 4, i]
    h[3:8] = [1_000_000_000 + i * 40_000_000 + j for j in range(5)]
    h[9] = 40000
    h[31] = i + 1
    return tuple(h)


def test_fixed_pivot_and_signed_bank() -> None:
    modal: np.ndarray = ZERO.copy()
    modal[:3] = [0.5, -0.2, 0.7]
    modal[6] = 0.1
    pair: np.ndarray = np.array([PIVOT, PIVOT + [0, 20, 0], PIVOT - [0, 20, 0]])
    points: np.ndarray = deform(pair, modal)
    np.testing.assert_allclose(points[0], PIVOT + [0.5, -0.2, 0])
    assert points[1, 2] > points[0, 2] > points[2, 2]


def test_coverage_does_not_bridge_missing_support() -> None:
    visible: np.ndarray = np.zeros(142, bool)
    visible[:4] = visible[20:24] = True
    evidence: dict[str, Any] = support(0.142, visible)
    assert evidence["extrapolation_m"] == 0
    assert evidence["gap_m"] == pytest.approx(0.288)
    assert evidence["nearest_m"] == pytest.approx(0.078)


def test_both_clocks_and_both_expirations() -> None:
    def pair(gap: int = 0, delay: int = 0, epoch: str = "a") -> dict[str, Any] | None:
        intervals: Interval = Interval()
        now: int = header(0)[4]
        intervals.observe(
            "first", header(0), "a", np.ones(8), [], now, now + 100_000_000
        )
        h: list[int] = list(header(1))
        h[3] += gap
        return intervals.observe(
            "second", tuple(h), epoch, np.zeros(8), [], h[4] + delay, h[4] + 100_000_000
        )

    good: dict[str, Any] | None = pair()
    assert good is not None
    np.testing.assert_array_equal(good["delta_m"], -np.ones(8))
    assert pair(gap=40_000_000) is None
    assert pair(delay=60_000_000) is None
    assert pair(epoch="b") is None


def test_transport_rejects_stale_or_unbound_coordinates() -> None:
    h: tuple[int, ...] = header(1)
    a: Audit = Audit("binding", "test")

    def packet(withdrawal: list[str], use_ns: int) -> bytes:
        return pack(
            "binding",
            "test",
            "a" * 64,
            h,
            dict(endpoint_m=[0.0] * 8, pair=None, withdrawal=withdrawal, use_ns=use_ns),
        )

    record: bytes = packet([], h[4])
    assert a.read(record, sha(record))["authority"] is False
    with pytest.raises(ValueError, match="packet"):
        a.read(record + b" ", sha(record))
    with pytest.raises(ValueError, match="binding"):
        Audit("other", "test").read(record, sha(record))
    for invalid in (packet(["retired"], h[4]), packet([], h[4] + 100_000_000)):
        with pytest.raises(ValueError):
            a.read(invalid, sha(invalid))
