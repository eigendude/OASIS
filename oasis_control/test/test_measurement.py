################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from __future__ import annotations

import hashlib
from pathlib import Path

import pytest

from oasis_control.measurement.electrical import Meter
from oasis_control.measurement.electrical import bridge_count
from oasis_control.measurement.electrical import center_mv
from oasis_control.measurement.electrical import fingerprint
from oasis_control.measurement.electrical import paired
from oasis_control.measurement.electrical import similarity
from oasis_control.measurement.electrical import tap_volts
from oasis_control.measurement.passages import Crossing
from oasis_control.measurement.passages import PassageDetector
from oasis_control.measurement.passages import intervals
from oasis_control.measurement.replay import records
from oasis_control.measurement.timing import Coast
from oasis_control.measurement.timing import Delivery
from oasis_control.measurement.timing import Position
from oasis_control.measurement.timing import breakaway
from oasis_control.measurement.timing import coast
from oasis_drivers.hardware.station_meter import BANKS


def meter(ns: int, current: float, index: int = 0) -> Meter:
    return Meter.parse(
        {
            "header": {
                "stamp": {"sec": 0, "nanosec": ns},
                "frame_id": f"power_meter_{index}",
            },
            "mux_channel": BANKS[index][0],
            "range_amperes": 30,
            "bank": BANKS[index][2:],
            "fault_word": 0,
            "active_power_word": 0,
            "verified_scan": 0,
            "filter_length": 3,
            "filter_count": 1,
            "status": 0,
            "contract": 3,
            "words_present": True,
            "filtered": False,
            "epoch_ns": 1,
            "sequence": ns,
            "voltage_current_word": 0,
            "current": current,
            "voltage": 2.2,
            "power": -0.1,
            "overcurrent": False,
        }
    )


def test_match_exactly_once() -> None:
    with pytest.raises(ValueError, match="PowerMeterV3"):
        Meter.parse({"current": 0.25})
    a: list[Meter] = [meter(i, i / 10) for i in (2, 3, 3, 4, 5, 6, 7)]
    b: list[Meter] = [meter(i, 0.1, 1) for i in (5, 4, 3, 2, 1, 7)]
    pairs = paired(a, b)
    assert [p.station.stamp_ns for p in pairs] == [2, 4, 5, 7]
    assert pairs[0].station.active_w == -0.1
    assert pairs[0].share(0.21, 0.11) is None
    assert pairs[0].share(0.14, 0.06) == pytest.approx(2 / 3)
    values = fingerprint(pairs, 2, 8, 6, 0.14, 0.06)
    assert values[1] is None and values[4] is None
    assert similarity(values, values) == pytest.approx((4, 1))
    assert similarity([None] * 6, values) == (0, None)
    with pytest.raises(ValueError):
        meter(1, float("nan"))
    with pytest.raises(ValueError):
        meter(0, 0.1)


def test_preserve_digital_scaling() -> None:
    assert tap_volts({"reference_voltage": 5, "analog_value": 1}) is None
    assert tap_volts({"reference_voltage": 5, "analog_value": 0.5}) == 2.5
    assert bridge_count(-2.95) == 61
    assert center_mv(0) == 0
    for count in range(256):
        assert bridge_count(center_mv(count) / 1000) == count
    with pytest.raises(ValueError):
        bridge_count(13)


def test_time_and_position() -> None:
    points: list[Position] = [
        Position(10, 100),
        Position(20, 99),
        Position(30, 92),
        Position(40, 84),
        Position(50, 83),
    ]
    assert breakaway(points, 11, -1, 2, 15) == 19
    assert breakaway(points, 11, 1, 2, 15) is None
    assert coast(points, 35, 15) == Coast(-5, -9, -1)
    assert coast(points, 40, 15) == Coast(-1, -1, -1)
    with pytest.raises(ValueError):
        coast(points, 35, 9)
    assert Delivery(20, 18, 35, 41).delays_ns() == (-2, 17, 6)
    assert Delivery(20, None, 0, 44).delays_ns() == (None, None, None)


def test_no_inferred_lap() -> None:
    detector = PassageDetector(1)
    detector.observe(True, 10, 10)
    detector.observe(None, 20, 20)
    assert detector.observe(False, 30, 30)[0].kind == "initial_obscured"
    a = Crossing(1, "rear", 1)
    b = Crossing(40_000_000_001, "rear", 1)
    assert intervals(
        [a, b, None, a, Crossing(50, "front", 1), Crossing(60, "front", -1)]
    ) == [40, None, None, None, None]


def test_preserve_receipt_order(tmp_path: Path) -> None:
    path: Path = tmp_path / "samples.jsonl"
    path.write_bytes(
        b'{"topic":"sensor","message":{},"source_ns":5,"received_ns":7}\n{"topic":"sensor","message":{},"source_ns":4,"received_ns":9}\n'
    )
    digest: str = hashlib.sha256(path.read_bytes()).hexdigest()
    assert [r.source_ns for r in records(path, digest)] == [5, 4]
    with pytest.raises(ValueError):
        list(records(path, "invalid"))


def test_native_receipt_identity(tmp_path: Path) -> None:
    import sqlite3

    from oasis_control.measurement.replay import verify_receipts

    samples: Path = tmp_path / "samples.jsonl"
    samples.write_text('{"topic":"a","message":{},"received_ns":4}\n')
    bag: Path = tmp_path / "capture.db3"
    db: sqlite3.Connection = sqlite3.connect(bag)
    text: bytes = (
        b'{"topic":"a","source_ns":null,"dds_received_ns":null,"publisher":null,"sequence":null}\0'
    )
    receipt: bytes = b"\x00\x01\x00\x00" + len(text).to_bytes(4, "little") + text
    with db:
        db.executescript(
            """CREATE TABLE topics(id, name);
           INSERT INTO topics VALUES (1,'a'),(2,'/oasis/observation/receipt');
           CREATE TABLE messages(id,topic_id,timestamp,data);
           INSERT INTO messages VALUES (1,1,4,'payload');"""
        )
        db.execute("INSERT INTO messages VALUES (2,2,4,?)", (receipt,))
    db.close()
    assert verify_receipts(samples, bag) == 1
    samples.write_text('{"topic":"a","message":{},"received_ns":4,"sequence":5}\n')
    with pytest.raises(ValueError, match="Receipt differs"):
        verify_receipts(samples, bag)
