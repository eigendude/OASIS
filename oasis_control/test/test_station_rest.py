################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Terminal Station status received on a mock clock and socket."""

import socket
import tempfile
from collections.abc import Sequence
from pathlib import Path
from threading import Thread

import pytest

from oasis_control.cli import train
from oasis_control.measurement.support import Row


POLICY: Row = {
    "frames": 8,
    "rest_frames": 6,
    "rest_s": 1 / 3,
    "gap_s": 0.2,
    "spread_mm": 2,
    "park_mm": [15, 65],
}
STEP: int = 67000000
EPOCH: int = 10**18


def check(
    monkeypatch: pytest.MonkeyPatch,
    positions: Sequence[float | None],
    stamps: list[int] | None = None,
    delay: int = 0,
    **override: object,
) -> float:
    clock: int = 0
    i: int = 0

    def status(root: Path, request: Row) -> Row:
        nonlocal i, clock
        assert request == {"action": "status"}
        clock += STEP
        if i == 5:
            clock += delay
        index: int = min(i, len(positions) - 1)
        i += 1
        t: int = stamps[index] if stamps else index * STEP
        mm: float | None = positions[index]
        reply: Row = {
            "phase": "idle",
            "session": 9,
            "zero_ns": EPOCH - 1,
            "stop_ns": EPOCH - 200000000,
            "reason": "completed",
            "pending": False,
            "autonomous": False,
            "manual_owner": "",
            "estop": False,
            "fault": "",
            "duty": 0.0,
            "programmed": 0,
            "cruise": False,
            "park": False,
            "endpoint": True,
            "volts": 0.0,
            "observer": True,
            "camera_age": 0.067,
            "adc_age": 0.02,
            "feed_age": 0.01,
            "feed": {"alarm": False},
            "tap_v": [0.0, 0.0],
            "ff": [0, 0],
            "camera_progress_ns": EPOCH + clock,
            "view": {
                "pipeline_valid": True,
                "ns": EPOCH + t,
                "rear_m": None if mm is None else mm / 1000,
            },
        }
        reply.update(override)
        return reply

    monkeypatch.setattr(train, "send", status)
    monkeypatch.setattr(train.time, "monotonic", lambda: clock / 1000000000.0)
    monkeypatch.setattr(train.time, "time_ns", lambda: EPOCH + clock)
    return train.verify(Path("."), POLICY, 9)


@pytest.mark.parametrize("prefix", [[], [42.5], [45.0, 40.0, 43.0]])
def test_settle(monkeypatch: pytest.MonkeyPatch, prefix: list[float]) -> None:
    assert check(monkeypatch, prefix + [40.0] * 29) == 40


@pytest.mark.parametrize(
    "values",
    [
        [40.0, 45.0] * 15,
        [40.0] * 5,
        [90.0] * 30,
        [None],
        [float("nan")],
        [float("inf")],
    ],
)
def test_no_rest(monkeypatch: pytest.MonkeyPatch, values: list[float | None]) -> None:
    with pytest.raises(RuntimeError):
        check(monkeypatch, values)


@pytest.mark.parametrize(
    "bad",
    [
        {"session": 10},
        {"reason": "observed"},
        {"phase": "withdrawal"},
        {"zero_ns": 0},
        {"zero_ns": -1},
        {"autonomous": True},
        {"manual_owner": "pad"},
        {"pending": True},
        {"duty": None},
        {"programmed": 1},
        {"tap_v": [0.4, 0.4]},
        {"volts": float("nan")},
        {"feed_age": 0.25},
        {"camera_progress_ns": 0},
        {"adc_age": float("inf")},
        {"ff": [0, 1]},
        {"view": {"ns": "bad", "rear_m": 0.04}},
        {"feed": None},
    ],
)
def test_incomplete(monkeypatch: pytest.MonkeyPatch, bad: Row) -> None:
    with pytest.raises(RuntimeError):
        check(monkeypatch, [40.0] * 30, **bad)


def test_order_and_budget(monkeypatch: pytest.MonkeyPatch) -> None:
    for stamps in ([0] * 6, [0, STEP, 0, 3 * STEP, 4 * STEP, 5 * STEP]):
        with pytest.raises(RuntimeError):
            check(monkeypatch, [40.0] * 6, stamps)
    with pytest.raises(RuntimeError):
        check(monkeypatch, [40.0] * 6, delay=2000000000 - 6 * STEP)


def test_gap_restarts_support(monkeypatch: pytest.MonkeyPatch) -> None:
    # First reading was near the lease limit, next exposure is fresh
    stamps: list[int] = [-155_000_000] + [STEP * i for i in range(1, 7)]
    assert check(monkeypatch, [41.0] + [40.0] * 6, stamps) == 40
    with pytest.raises(RuntimeError):
        check(monkeypatch, [41.0] + [40.0] * 5, stamps[:-1])


def test_conflicting_duplicate(monkeypatch: pytest.MonkeyPatch) -> None:
    with pytest.raises(RuntimeError):
        check(
            monkeypatch, [41.0] + [40.0] * 9, [0, 0] + [i * STEP for i in range(2, 10)]
        )


def test_reply_socket() -> None:

    with tempfile.TemporaryDirectory(dir="/tmp") as folder, socket.socket(
        socket.AF_UNIX, socket.SOCK_DGRAM
    ) as server:
        server.bind(folder + "/control.sock")
        server.settimeout(1)

        def reply() -> None:
            payload, peer = server.recvfrom(1024)
            server.sendto(payload, peer)

        worker: Thread = Thread(target=reply)
        worker.start()
        assert train.send(Path(folder), {"action": "status"})["action"] == "status"
        worker.join()
