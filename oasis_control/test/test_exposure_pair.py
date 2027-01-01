# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""The video, its lens and the stripe search belong to one exposure."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from oasis_control.measurement.exposure_pair import ExposurePair
from oasis_control.measurement.panel import Panel
from oasis_control.measurement.support import Row
from oasis_control.train import contact


def image(n: int, frame: str = "camera") -> SimpleNamespace:
    stamp: SimpleNamespace = SimpleNamespace(sec=1, nanosec=n)
    return SimpleNamespace(header=SimpleNamespace(stamp=stamp, frame_id=frame))


def source(n: int, gid: int) -> Row:
    return dict(
        publication_sequence_number=n,
        publisher_gid=dict(
            implementation_identifier="rmw_fastrtps_cpp", data=[gid] * 16
        ),
    )


def test_join() -> None:
    pair: ExposurePair = ExposurePair()
    for n in (30, 31, 32):
        video: SimpleNamespace = image(n)
        meta: Row = source(n, 1)
        events: list[tuple[str, SimpleNamespace, Row]] = [
            ("video", video, meta),
            ("info", image(n), source(n, 2)),
        ]
        if n % 2:
            events.reverse()
        pair.push(*events[0])
        assert pair.take() is None
        pair.push(*events[1])
        assert pair.take() == (video, meta, 10**9 + n)
        assert pair.take() is None


@pytest.mark.parametrize(
    "fault",
    [
        "writer",
        "duplicate",
        "sequence",
        "stale",
        "stamp",
        "missing",
        "frame",
        "order",
        "bad_gid",
        "time",
    ],
)
def test_retire(fault: str) -> None:
    pair: ExposurePair = ExposurePair()
    pair.push("info", image(1), source(1, 2))
    pair.push("video", image(1), source(1, 1))
    assert pair.take()
    with pytest.raises(ValueError):
        pair.push(
            "video",
            image(1 if fault == "stale" else 2),
            source(3 if fault == "sequence" else 2, 1),
        )
        meta: Row = source(1 if fault == "order" else 2, 3 if fault == "writer" else 2)
        if fault == "missing":
            del meta["publication_sequence_number"]
        if fault == "bad_gid":
            meta["publisher_gid"] = "invalid"
        frame: SimpleNamespace = image(
            {"stamp": 3, "time": 10**9}.get(fault, 2),
            "other" if fault == "frame" else "camera",
        )
        pair.push("video" if fault == "duplicate" else "info", frame, meta)
        pair.take()
    with pytest.raises(ValueError):
        pair.take()
    with pytest.raises(ValueError):
        pair.push("video", image(3), source(3, 1))


def test_fixed_aperture() -> None:
    assert Panel(contact.SPEC).windows == (280,) * 640
    rows: list[int] = [277] * 160 + [280] * 480
    detector: Panel = Panel(dict(contact.SPEC, stripe_window_rows=rows))
    rows[0] = 280
    assert detector.windows[0] == 277 and detector.windows[160] == 280
    for invalid in (None, [], rows[:-1], rows + [280], [278] * 640, [280.0] * 640):
        with pytest.raises(ValueError):
            Panel(dict(contact.SPEC, stripe_window_rows=invalid))
