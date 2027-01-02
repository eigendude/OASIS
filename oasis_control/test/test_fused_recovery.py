# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Conflicts block a session. The idle reader needs a new qualified history."""

from __future__ import annotations

from pathlib import Path
from unittest.mock import Mock

import pytest

from oasis_control.cli import attend
from oasis_control.measurement.support import Row
from oasis_control.nodes import station_velocity
from oasis_control.nodes.station_experiment import Experiment
from oasis_control.nodes.station_service import StationService
from oasis_control.train import cruise
from oasis_control.train import departure
from oasis_control.train.fused import Fusion
from oasis_control.train.regulation import supported

from .test_cruise import installation as installed


installation = installed
MS: int = 1_000_000
START: int = 10_000 * MS
STATUS: bytes = b"a" * 12 + b"stat"
TRACK: bytes = b"a" * 12 + b"trck"
SOURCES: tuple[str, str] = STATUS.hex(), TRACK.hex()


def feed(f: Fusion, now: int, mask: int = 10, writer: bytes = TRACK) -> None:
    # Hallway and Kinect, around J22. The actual query must match exactly.
    ns: int = now - 5 * MS
    f.status(f"{ns} recent {ns - 60 * MS} {mask}", now, 7, ns + 1, ns + 2, STATUS)
    f.estimate(
        ns,
        "track",
        2.882,
        -0.001,
        [0.0006, 0, 0, 0.006],
        10,
        now,
        9,
        ns + 3,
        ns + 4,
        writer,
    )
    f.drain()


def test_idle_only(monkeypatch: pytest.MonkeyPatch) -> None:
    f: Fusion = Fusion()
    node: Mock = Mock()
    node.count_publishers.return_value = 1
    node.get_publishers_info_by_topic.side_effect = lambda t: [
        Mock(endpoint_gid=STATUS if t.endswith("status") else TRACK)
    ]
    idle: Mock = Mock(return_value=False)
    station_velocity.subscribe(node, f, idle)
    graph = node.create_timer.call_args.args[1]
    clock: Mock = Mock()
    monkeypatch.setattr(station_velocity.time, "time_ns", clock)
    feed(f, START, 2)
    assert f.last_conflict["status_mask"] == 2 and f.last_conflict["track_mask"] == 10
    assert f.last_conflict["publication_ns"] == START - 5 * MS + 3
    for i in range(1, 81):
        now: int = START + i * 50 * MS
        clock.return_value = now
        feed(f, now)
        if i % 20 == 0:
            idle.return_value = i > 40
            graph()
        if i < 80:
            with pytest.raises(ValueError, match="masks disagree"):
                supported(f.snapshot(), now)
    assert f.last_conflict["recovered_ns"] == START + 4000 * MS
    assert supported(f.snapshot(), now)
    assert f.snapshot()["position_m"] == 2.882
    assert f.snapshot()["writers"] == SOURCES
    assert f.snapshot()["covariance"] == [0.0006, 0, 0, 0.006]
    assert "fault" not in departure.location({"fused": f.snapshot()}, now)
    node.count_publishers.return_value = 2
    graph()
    assert f.conflict and "Multiple" in f.last_conflict["reason"]
    assert not f.parts and not f.latest


@pytest.mark.parametrize(
    "cause",
    [
        "gap",
        "lost",
        "duplicate",
        "mask",
        "future",
        "changed",
        "active",
        "missing",
        "other",
        "stale",
        "bad",
    ],
)
def test_break_recovery(cause: str) -> None:
    f: Fusion = Fusion()
    f.status("invalid", START - 100 * MS, 1)
    feed(f, START)
    f.recheck(START, SOURCES, True)
    assert f.check_ns == START
    for i in range(1, 21):
        now: int = START + i * 50 * MS
        if cause == "gap" and 7 <= i <= 11:
            continue
        if cause == "stale" and i >= 17:
            break
        feed(
            f,
            now,
            mask=1 if cause == "mask" and i == 10 else 10,
            writer=b"b" * 16 if cause == "changed" and i == 10 else TRACK,
        )
        if i == 10:
            if cause == "lost":
                f.status(f"{now} lost 0 0", now, 10)
            if cause == "duplicate":
                f.status(f"{now - 5 * MS} recent {now - 65 * MS} 2", now, 20)
            if cause == "future":
                f.status(f"{now + 1} recent {now} 10", now, 11)
            if cause == "bad":
                f.estimate(now, "map", 2.88, 0, [0.0006, 0, 0, 0.006], 10, now, 10)
            if cause == "active":
                f.recheck(now, SOURCES, False)
    writers: tuple[str, str] = SOURCES
    if cause == "missing":
        writers = ("", "")
    if cause == "other":
        writers = (SOURCES[0], (b"b" * 16).hex())
    f.recheck(START + 1000 * MS, writers, True)
    assert f.snapshot()["conflict"]
    assert not f.last_conflict.get("recovered_ns")


def test_guard() -> None:
    s: Mock = Mock()
    s.experiment.trace = None
    s.station.leased = False
    s.station.manual_owner = ""
    s.station.estop = True
    s.manager.motor_duty_cycle = 0
    s.manager.join.latest.programmed = 0
    s.manager.join.latest.volts = 0
    s.electrical_ready.return_value = True
    assert StationService.optical_idle(s)
    for obj, field, value in [
        (s.experiment, "trace", Mock()),
        (s.station, "leased", True),
        (s.station, "manual_owner", "stick"),
        (s.manager, "motor_duty_cycle", 0.1),
        (s.manager.join.latest, "programmed", 63),
        (s.manager.join.latest, "volts", 1.0),
    ]:
        original = getattr(obj, field)
        setattr(obj, field, value)
        assert not StationService.optical_idle(s)
        setattr(obj, field, original)
    s.electrical_ready.return_value = False
    assert not StationService.optical_idle(s)
    assert s.station.estop


@pytest.mark.parametrize("rear", [None, 0.005, 0.020])
def test_block_before_claim(installation: Path, rear: float | None) -> None:
    owner: Experiment = Experiment(installation, Mock(), Mock())
    key: str = "drive-118-0-0"
    route: Row = cruise.itinerary(installation, key)
    state: Row = {
        "manual_owner": "",
        "duty": 0,
        "supervisor": "pad",
        "estop": False,
        "endpoint": True,
        "fault": "",
        "programmed": 0,
        "view": {"rear_m": rear},
        "fused": {"conflict": True, "last_conflict": {"reason": "clock mismatch"}},
    }
    plan: Row = owner.describe(
        {"action": "preview", "drive": key, "digest": cruise.digest(route)}, state
    )
    error: str = "Conflicting fused estimate (clock mismatch)"
    assert (error in plan["issues"]) == (rear is None or rear < 0.015)
    assert not owner.active and not owner.trace
    live: Row = {
        "phase": "run",
        "leg": "origin",
        "pwm": 0,
        "waiting": error,
        "optical": departure.location(state, START),
    }
    assert attend.drive_status(live, route["drive"]).count(error) == 1


def test_exact_reader_lives_across_origin_and_idle(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    node: Mock = Mock()
    f: Fusion = Fusion()
    node.count_publishers.return_value = 1
    station_velocity.subscribe(node, f)
    assert node.create_subscription.call_count == 3
    graph = node.create_timer.call_args.args[1]
    receive = node.create_subscription.call_args.args[2]
    monkeypatch.setattr(station_velocity.time, "time_ns", lambda: START)
    assert node.create_subscription.call_args.kwargs["raw"] is True
    assert node.create_subscription.call_args.args[3].depth == 64
    decoder = Mock(side_effect=AssertionError("Decoded while idle"))
    monkeypatch.setattr(station_velocity, "deserialize_message", decoder)
    receive(b"not an exposure", {})
    decoder.assert_not_called()
    assert not f.direct.fault
    f.direct.until = START + MS
    graph()
    assert f.direct.single
    node.count_publishers.return_value = 2
    graph()
    assert f.direct.fault
    f.direct.until = START
    graph()
    assert not f.direct.fault and not f.direct.single and not f.direct.rows
    assert node.create_subscription.call_count == 3
    node.destroy_subscription.assert_not_called()


def test_exact_raw_qualification(monkeypatch: pytest.MonkeyPatch) -> None:
    from .test_global_program import event

    node = Mock()
    fusion = Fusion()
    station_velocity.subscribe(node, fusion)
    receive = node.create_subscription.call_args.args[2]
    exact = fusion.direct
    exact.until = START + MS
    clock = Mock(return_value=START)
    monkeypatch.setattr(station_velocity.time, "time_ns", clock)
    gid = {"implementation_identifier": "rmw_fastrtps_cpp", "data": TRACK}
    info = {"publication_sequence_number": 14, "publisher_gid": gid}
    decoder = Mock(return_value=Mock(data=event(START, 2, 0.1)))
    monkeypatch.setattr(station_velocity, "deserialize_message", decoder)
    receive(b"valid", info)
    decoder.assert_called_once_with(b"valid", station_velocity.String)
    assert exact.publisher == TRACK and not exact.fault
    fix = exact.rows[2, START]
    assert (fix.sequence, fix.received_ns) == (14, START)
    clock.side_effect = [START, exact.until]
    decoder.return_value = Mock(data=event(START, 4, 1.5))
    receive(b"expired during conversion", info)
    assert len(exact.rows) == 1
    clock.side_effect = None
    decoder.side_effect = RuntimeError("bad CDR")
    receive(b"bad", info)
    assert exact.fault == "Malformed optical evidence"
    assert exact.snapshot(START) == {"fault": exact.fault}


def test_owner_interval(monkeypatch: pytest.MonkeyPatch) -> None:
    import gc

    from oasis_control.train.timing import OwnerTiming
    from oasis_control.train.timing import counters

    # Exercise the hooks without freezing the pytest process.
    monkeypatch.setattr(gc, "get_freeze_count", lambda: 1)
    before: int = len(gc.callbacks)
    timer: OwnerTiming = OwnerTiming()
    try:
        timer.returned = counters()
        for _ in range(10):
            gc.collect(0)
        sample = timer.interval(counters())
        assert sample["previous_return"] == timer.returned
        assert len(timer.events) == 0
        events = sample["collections"]
        assert isinstance(events, list) and len(events) == 8
        assert all(t0 <= t1 and c0 <= c1 for _, t0, c0, t1, c1 in events)
    finally:
        timer.close()
    assert len(gc.callbacks) == before


def test_survey_wire_message(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    import json
    import socket

    from oasis_control.cli import station_electrical
    from oasis_control.nodes.station_service import select_command
    from oasis_control.nodes.station_service import survey_request

    wire: Mock = Mock()
    wire.recv.return_value = b"{}"
    channel: Mock = Mock()
    channel.__enter__ = Mock(return_value=wire)
    channel.__exit__ = Mock(return_value=False)
    monkeypatch.setattr(socket, "socket", Mock(return_value=channel))
    station_electrical.send(tmp_path, {"action": "status", "pulse_preview": True})
    request: Row = json.loads(wire.send.call_args.args[0])
    assert request["sent"] > 0 and survey_request(request)
    assert not survey_request(dict(request, action="renew"))
    assert not survey_request(dict(request, pulse_preview=1))
    assert select_command([request], False) == {}
    assert select_command([request, {"action": "stop"}], True) == {"action": "stop"}
