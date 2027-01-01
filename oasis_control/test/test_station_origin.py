# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""No prior lock at startup. No automatic resurrection after failure."""

from dataclasses import replace

import numpy as np
import pytest

from oasis_control.measurement import station_origin as origin
from oasis_control.measurement.station_identity import PrintKey


def fixture_key() -> PrintKey:
    return PrintKey("station", "lens", "survey", 10, (8, 8, 3280, 2460), (1, 1))


KEY = fixture_key()
SOURCE = origin.Source(
    KEY, "1" * 64, "2" * 64, "3" * 64, "boot", "observer", ("a", "b", "c")
)


def exposure(n: int) -> origin.Exposure:
    return origin.Exposure(SOURCE, n, n, n, 2 * n, n, n, n, n, 4, 6)


def clear(ns: int, path: str) -> origin.Clear:
    img = np.full((480, 640), 200, np.uint8)
    for row in range(7):
        for col in range(9):
            if (row + col) % 2 == 0:
                img[30 + row * 32 : 62 + row * 32, 120 + col * 32 : 152 + col * 32] = 20
    return origin.Clear(
        ns,
        path,
        img,
        True,
        np.zeros((48, 2)),
        np.zeros(6),
        np.zeros((2, 2)),
        np.full(2, 8),
        np.zeros((2, 59)),
        np.full((2, 59), 11),
    )


def test_fresh_pairs_and_retirement(monkeypatch: pytest.MonkeyPatch) -> None:
    real = clear(8, "native")
    observed = real.index(exposure(8), "native")
    assert len(observed.points) == 48
    # Replay the known detector output to test chronology independently of CV cost.
    monkeypatch.setattr(
        origin, "identify", lambda y, k, t: replace(observed, key=k, exposure_ns=t)
    )
    state = origin.Recovery(SOURCE, 7)
    for t in range(8, 97):
        assert state.index is None
        state.observe(
            exposure(t),
            monitor_valid=True,
            clear=(clear(t, "native"), clear(t, "decoded")) if t % 2 == 0 else None,
        )
    idx = state.index
    assert idx and idx.exposure_ns == 8 and state.count == 45
    assert state.confirmed(exposure(96))
    assert not state.confirmed(exposure(95))
    assert not state.confirmed(replace(exposure(96), sensor_ns=191))
    assert origin.Recovery(SOURCE, 96).index is None
    with pytest.raises(ValueError, match="witness"):
        state.observe(exposure(97), monitor_valid=False)
    assert state.index is None
    assert not state.confirmed(exposure(96))
    with pytest.raises(ValueError, match="retired"):
        state.observe(exposure(98), monitor_valid=True)


def test_missing_and_mixed_sources() -> None:
    frame = exposure(9)
    for broken in [
        replace(frame, ns=8),
        replace(frame, native_ns=10),
        replace(frame, info_ns=10),
        replace(frame, info=10),
        replace(frame, native=10),
        replace(frame, failed=5),
        replace(frame, ordinal=11),
        replace(frame, dropped=7),
        replace(frame, video=10, info=10),
        replace(frame, sensor_ns=16),
        replace(frame, source=replace(SOURCE, observer="new")),
        replace(frame, source=replace(SOURCE, key=replace(KEY, crop=(0, 0, 640, 480)))),
        replace(frame, source=replace(SOURCE, key=replace(KEY, generation=11))),
        replace(frame, source=replace(SOURCE, key=replace(KEY, lens="new"))),
        replace(frame, source=replace(SOURCE, candidate="4" * 64)),
        replace(frame, source=replace(SOURCE, assembly="5" * 64)),
        replace(frame, source=replace(SOURCE, registration="6" * 64)),
        replace(frame, source=replace(SOURCE, writers=("a", "d", "c"))),
        replace(frame, source=replace(SOURCE, boot="cold")),
    ]:
        s = origin.Recovery(SOURCE, 7)
        s.observe(exposure(8), monitor_valid=True)
        with pytest.raises(ValueError):
            s.observe(broken, monitor_valid=True)
        with pytest.raises(ValueError, match="retired"):
            s.observe(frame, monitor_valid=True)
    with pytest.raises(ValueError):
        origin.Recovery(SOURCE, 9).observe(frame, monitor_valid=True)


def test_independent_clear_witnesses() -> None:
    frame = exposure(9)
    a = clear(9, "native")
    b = clear(9, "decoded")
    blocked = b.luma.copy()
    blocked[154:] = 100
    for bad in [
        replace(a, ns=8),
        replace(a, path="decoded"),
        replace(a, empty=False),
        replace(a, ties=np.full(6, 2.001)),
        replace(a, heads=np.zeros((2, 58))),
        replace(a, head_contrast=np.full((2, 59), 10.99)),
        replace(a, heads=np.full((2, 59), -2.01)),
        replace(a, seams=np.full((2, 2), 1.5)),
        replace(a, seam_contrast=np.array([15, 7.99])),
        replace(a, corner_errors=np.full((48, 2), 0.59)),
        replace(a, corner_errors=np.full((48, 2), np.nan)),
        replace(a, luma=blocked),
        replace(a, luma=255 - a.luma),
    ]:
        s = origin.Recovery(SOURCE, 8)
        with pytest.raises(ValueError):
            s.observe(frame, monitor_valid=True, clear=(bad, b))
        assert s.count == 0 and s.index is None
        with pytest.raises(ValueError, match="retired"):
            s.observe(frame, monitor_valid=True, clear=(a, b))


def test_silence_and_source_integrity() -> None:
    for changed in [
        replace(SOURCE, writers=("a", "b", "a")),
        replace(SOURCE, boot=" "),
        replace(SOURCE, key=replace(KEY, lens=" ")),
        replace(SOURCE, registration="0" * 63),
    ]:
        with pytest.raises(ValueError):
            origin.Recovery(changed, 7)
    state = origin.Recovery(SOURCE, 7)
    state.observe(exposure(8), monitor_valid=True)
    state.retire()
    assert not state.confirmed(exposure(8))
    with pytest.raises(ValueError, match="retired"):
        state.observe(exposure(9), monitor_valid=True)


def test_archived_video_hole_is_a_native_skip() -> None:
    # At 152 mm the consecutive published video numbers concealed a native
    # exposure without either a video or a CameraInfo. No raw loss increment.
    def event(ns: int, sensor: int, video: int, native: int) -> origin.Exposure:
        return origin.Exposure(
            SOURCE, ns, ns, ns, sensor, video, video, native, native + 1, 26, 0
        )

    state = origin.Recovery(SOURCE, 1798780761578107330)
    first = event(1798780761578107331, 23871336694000, 434396, 434897)
    following = event(1798780761644764275, 23871403359000, 434397, 434899)
    state.observe(first, monitor_valid=True)
    with pytest.raises(ValueError, match="continuity"):
        state.observe(following, monitor_valid=True)
    with pytest.raises(ValueError, match="retired"):
        state.observe(
            replace(following, native=434898, ordinal=434899), monitor_valid=True
        )
