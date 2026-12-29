# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Loss, clocks and cross-path identity checks using synthetic raw samples."""

from dataclasses import replace
from hashlib import sha256

import pytest

from oasis_control.measurement.direct_tape import Closure
from oasis_control.measurement.direct_tape import Exposure
from oasis_control.measurement.direct_tape import Frame
from oasis_control.measurement.direct_tape import Layout
from oasis_control.measurement.direct_tape import match


def sample() -> bytes:
    """Synthesize a 4 × 4 image with padded luma and chroma strides."""
    return bytes(range(48))


PIXELS: bytes = sample()
LAYOUT: Layout = Layout("I420", 4, 4, (0, 32, 40), (8, 4, 4), 48)
FIRST: Exposure = Exposure(12, 901, 0, "a" * 64)
LAST: Exposure = replace(FIRST, sequence=1, sensor_ns=950)
END: Closure = Closure(FIRST, LAST, 0, LAYOUT, True, "config", "detector")
# Sensor, host wall and monotonic epochs must never be compared numerically
A: Frame = Frame(
    FIRST, 1499999999000000001, sha256(PIXELS).hexdigest(), 1, 2, 3, None, ()
)
B: Frame = replace(
    A, key=LAST, stamp_ns=A.stamp_ns + 1, buffer_ns=2, receipt_ns=6, uses_ns=(7, 9)
)


def test_independent_paths() -> None:
    data: list[Frame] = END.verify(iter([(A, PIXELS), (B, PIXELS)]))
    assert data == [A, B]
    assert match(data, [(LAST, B.stamp_ns)]) == {LAST: 0}
    assert match(data, [(LAST, B.stamp_ns), (FIRST, A.stamp_ns)]) == {LAST: 0, FIRST: 1}
    assert match(data, []) == {}
    other: Exposure = replace(FIRST, generation=13)
    assert match(data, [(other, A.stamp_ns)]) == {}
    with pytest.raises(ValueError, match="stamp"):
        match(data, [(FIRST, A.stamp_ns + 1)])
    with pytest.raises(ValueError, match="ambiguous"):
        match(data, [(FIRST, A.stamp_ns)] * 2)
    with pytest.raises(ValueError, match="duplicate"):
        match(data * 2, [])


def test_plane_layout() -> None:
    gray: Layout = Layout("Y8", 4, 4, (0,), (8,), 32)
    gray.check(False)
    for bad in [
        gray,
        replace(LAYOUT, format="H264"),
        replace(LAYOUT, height=3),
        replace(LAYOUT, strides=(3, 4, 4)),
        replace(LAYOUT, offsets=(0, 16, 32)),
        replace(LAYOUT, size=45),
        replace(LAYOUT, offsets=(0, 32)),
    ]:
        with pytest.raises(ValueError):
            bad.check(True)
    for pixels in (PIXELS[:-1], PIXELS[::-1], PIXELS + b"0"):
        with pytest.raises(ValueError, match="lossless"):
            END.verify([(A, pixels), (B, PIXELS)])


def test_interrupted_archive() -> None:
    for tape in ([], [A], [B], [A, A, B], [B, A], [A, B, A]):
        with pytest.raises(ValueError):
            END.verify((v, PIXELS) for v in tape)
    for closure in [
        replace(END, lost=1),
        replace(END, detector=""),
        replace(END, configuration=""),
    ]:
        with pytest.raises(ValueError):
            closure.verify([(A, PIXELS), (B, PIXELS)])
    for key in [
        replace(LAST, sequence=2),
        replace(LAST, calibration="b" * 64),
        replace(LAST, generation=13),
        replace(LAST, sensor_ns=FIRST.sensor_ns),
    ]:
        with pytest.raises(ValueError, match="identity"):
            replace(END, last=key).verify([(A, PIXELS), (replace(B, key=key), PIXELS)])


def test_delivery_and_receipt() -> None:
    replace(B, uses_ns=()).verify(PIXELS, LAYOUT)
    for bad in [
        replace(B, stamp_ns=A.stamp_ns),
        replace(B, buffer_ns=0),
        replace(B, done_ns=1),
        replace(B, receipt_ns=None),
        replace(B, receipt_ns=2),
        replace(B, uses_ns=(8, 7)),
        replace(B, uses_ns=(5,)),
    ]:
        with pytest.raises(ValueError):
            END.verify([(A, PIXELS), (bad, PIXELS)])
    with pytest.raises(ValueError):
        replace(FIRST, sequence=True)
    with pytest.raises(ValueError):
        replace(FIRST, calibration="unknown")
    with pytest.raises(ValueError):
        replace(FIRST, generation=False)
