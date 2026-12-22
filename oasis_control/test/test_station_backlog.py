################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exercise detector-to-decision order without a ROS node or motor output."""

import socket
import time

import pytest

from oasis_control.measurement.optical import Optical
from oasis_control.measurement.support import Row
from oasis_control.nodes.station_capture import send
from oasis_control.nodes.station_service import StationService
from oasis_control.train.operation import NS
from oasis_control.train.operation import Operation
from oasis_control.train.vision import Progress

from .test_operation import MOCK
from .test_operation import POLICY


FRAME: int = 66666666
NOW: int = 4 * NS


def observed(
    monkeypatch: pytest.MonkeyPatch, values: list[tuple[int, float | None]]
) -> list[Row]:
    service: StationService = object.__new__(StationService)
    service.stream = Progress()
    optical: Optical = Optical()
    monkeypatch.setattr(time, "time_ns", lambda: NOW)
    rx, tx = socket.socketpair(type=socket.SOCK_DGRAM)
    with rx, tx:
        service.camera = rx
        rx.setblocking(False)
        for i, (back, mm) in enumerate(values):
            stamp = NOW - back * FRAME - 20000000
            assert send(
                tx,
                {
                    "kind": "shared",
                    "sequence": 100 - back,
                    "callback": 50 + i,
                    "source": stamp,
                    "receipt": stamp + 5000000,
                    "done": stamp + 10000000,
                    "value": [mm, False, None],
                    "fit": optical.observe(
                        stamp, mm / 1000 if mm is not None else None, NOW
                    ),
                },
            )
        rows = service.views()
        assert len(rows) == len(service.receipts) == len(values)
        return rows


def decide(rows: list[Row], index: int, parking: bool = False) -> Row:
    policy: Row = dict(
        POLICY, ignore_s=0.0, settle_s=0.0, min_lap_s=0.5, plane_mm=40, fit=5
    )
    drive: Operation = Operation(
        dict(
            MOCK,
            policy=policy,
            legs=[
                *MOCK["legs"][:2],
                {"kind": "cross", "budget_s": 10},
                MOCK["legs"][-1],
            ],
        )
    )
    drive.start = NOW - 900000000
    for i in range(index):
        drive.advance(drive.start + i)
    drive.origin = 80
    drive.parking = parking
    pwm = drive.route[index]
    return drive.step(
        {
            "index": index,
            "pwm": pwm,
            "programmed": pwm,
            "confirmed_ns": drive.enter + 1,
            "phase": "run",
            "observer": True,
            "camera_progress_ns": NOW,
            "view": rows[-1],
            "estop": False,
            "fault": "",
            "inputs": rows,
        },
        NOW,
    )


@pytest.mark.parametrize("back,quality", [(1, "missing"), (4, "startup")])
def test_earlier_loss_is_not_hidden(
    monkeypatch: pytest.MonkeyPatch, back: int, quality: str
) -> None:
    rows = observed(monkeypatch, [(back, None if back == 1 else 49.0), (0, 44.0)])
    assert rows[0]["quality"] == quality
    if back == 4:
        assert rows[0]["rear_m"] == 0.049 and rows[0]["age_s"] > 0.28
    else:
        assert "rear_m" not in rows[0]
    assert rows[1]["rear_m"] == 0.044 and rows[1]["n"] == 1
    assert decide(rows, 3, True) == {"index": 3}


def test_decimated_departure(monkeypatch: pytest.MonkeyPatch) -> None:
    rows = observed(monkeypatch, [(3, 80.0), (1, 76.0), (0, 69.0)])
    assert [r["sequence"] for r in rows] == [97, 99, 100]
    assert [r["callback"] for r in rows] == [50, 51, 52]
    assert rows[-1]["n"] == 3 and rows[-1]["since_ns"] == rows[0]["ns"]
    assert decide(rows, 1)["index"] == 2
    assert decide(rows[1:], 1)["index"] == 1
    assert (
        decide(observed(monkeypatch, [(3, 80.0), (1, None), (0, 69.0)]), 1)["index"]
        == 1
    )


def test_crossing_support(monkeypatch: pytest.MonkeyPatch) -> None:
    rows = observed(monkeypatch, [(2, 48.0), (0, 32.0)])
    reply = decide(rows, 2)
    assert reply["crossing"]["samples"] == [
        [rows[0]["ns"], 48.0],
        [rows[1]["ns"], 32.0],
    ]
    assert reply["index"] == 3
    cases: list[list[tuple[int, float | None]]] = [
        [(2, 48.0), (1, None), (0, 32.0)],
        [(4, 48.0), (0, 32.0)],
    ]
    for case in cases:
        assert "crossing" not in decide(observed(monkeypatch, case), 2)
    assert (
        decide(observed(monkeypatch, [(3, None), (2, 48.0), (0, 32.0)]), 2)["index"]
        == 3
    )


def test_camera_queue_full() -> None:
    rx, tx = socket.socketpair(type=socket.SOCK_DGRAM)
    with rx, tx:
        tx.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
        with pytest.raises(BufferError, match="camera"):
            for _ in range(128):
                send(tx, {"kind": "shared", "value": [None, False, None]})
