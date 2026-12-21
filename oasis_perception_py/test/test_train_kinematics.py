################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Regression tests using known optical motion."""

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from oasis_perception.train.kinematics import Detection
from oasis_perception.train.kinematics import Estimate
from oasis_perception.train.kinematics import reconstruct
from oasis_perception.train.track import Track


RAIL: Track = Track(Path(__file__).parents[1] / "config/track.npz")


def run(data: list[Detection]) -> list[Estimate]:
    return list(
        reconstruct(
            RAIL,
            data,
            window_ns=600_000_000,
            max_gap_ns=200_000_000,
            max_speed_mm_s=1200,
            shared_mm=4,
        )
    )


def test_winding_and_relocation() -> None:
    for speed in (-800, 0, 800):
        data: list[Detection] = [
            Detection("a", i * 100_000_000, (1 + i * speed / 10) % RAIL.length, 2)
            for i in range(301)
        ]
        result = run(data[::-1] + data)
        assert len(result) == 301 and result[-1].segment == 0
        assert result[-1].travel_mm == pytest.approx(speed * 30)
        assert result[0].v_mm_s is None
        for sample in result[2:-2]:
            assert sample.v_mm_s == pytest.approx(speed, abs=1e-8)
            assert sample.a_mm_s2 == pytest.approx(0, abs=1e-7)
            assert sample.covariance[0, 0] >= 16
    data[3] = replace(data[3], s_mm=500)
    data[5] = replace(data[5], reset=True)
    result = run(data[:6] + data[9:])
    assert [x.reason for x in result if x.reason] == [
        "start",
        "discontinuity",
        "discontinuity",
        "reset",
        "gap",
    ]
    with pytest.raises(ValueError):
        run(data + [replace(data[0], s_mm=20)])


def test_acceleration_and_shared_bias() -> None:
    times: list[int] = [0, 61, 97, 205, 271, 339, 420]
    data: list[Detection] = [
        Detection(
            "a",
            t * 10**6,
            10 + 0.1 * t - 0.0002 * t * t,
            1,
            bias_mm=5,
            registration_mm=3,
            jitter_s=0.005,
        )
        for t in times
    ]
    point = run(data)[3]
    assert point.a_mm_s2 == pytest.approx(-400)
    assert point.v_mm_s == pytest.approx(18)
    assert point.s_mm == pytest.approx(5 + 0.1 * 205 - 0.0002 * 205**2)
    assert point.covariance[0, 0] >= 25
    assert np.min(np.linalg.eigvalsh(point.covariance)) > 0


def test_optical_only_contract() -> None:
    images: list[Detection] = [
        Detection("station", i * 66_000_000, i * 10, 2) for i in range(20)
    ]

    def fingerprint(log: list[tuple[int, float]]) -> bytes:
        # Merge in event order and retain absolute camera detections only
        events: list[tuple[int, object]] = [(p.ns, p) for p in images] + list(log)
        events.sort(key=lambda item: item[0])
        rows = run([p for _, p in events if isinstance(p, Detection)])
        return repr(rows).encode()

    values: list[tuple[int, float]] = [
        (p.ns, float(i % 10)) for i, p in enumerate(images)
    ]
    for changed in (
        [],
        list(reversed(values)),
        [(t + 70_000_000, v) for t, v in values],
        [(t, -100.0) for t, _ in values],
    ):
        assert fingerprint(values) == fingerprint(changed)
