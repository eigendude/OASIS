################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Replay the original L09 launch and L12 and L20 rolling segments without ROS or I/O to hardware."""

from __future__ import annotations

import csv
import json
import os
from pathlib import Path

import pytest

from oasis_control.traction.control import Operation
from oasis_control.train.campaign import START_NS
from oasis_control.train.clear import REQUIRED
from oasis_control.train.clear import Clearance
from oasis_control.train.cruise import CruiseProgress
from oasis_control.train.departure import Departure
from oasis_control.train.flying import Flying
from oasis_control.train.flying import stop_line
from oasis_control.train.lap import LAP_NS
from oasis_control.train.mission import StationMission
from oasis_control.train.record import Record
from oasis_control.train.recovery import Pickup
from oasis_control.train.reposition import MOTION


@pytest.mark.parametrize(
    "run", ["l09", "l12", "l20", "l22", "l23", "l14", "l28", "l29", "l33", "l30", "l34"]
)
@pytest.mark.parametrize("supervisor", [False, True])
def test_recorded_flight(run: str, supervisor: bool) -> None:
    root = os.environ.get("TRAIN_FLIGHT_ARCHIVE")
    if not root:
        pytest.skip("Set TRAIN_FLIGHT_ARCHIVE to the Phase 2E.5 native archive")
    path = Path(root) / run
    rolling = run in ("l12", "l20", "l29")
    label = "supervisor" if supervisor else "driver"
    with (path / ("supervise.log" if supervisor else "test.log")).open() as f:
        log = [json.loads(line) for line in f if line.startswith("{")]
    grant = next(m for m in log if m["event"] == "approved")
    launch = next(m for m in log if m.get("phase") == "forward")
    start = launch["received_ns"]
    checkpoint = (
        next(m for m in reversed(log) if m.get("phase") == "rolling_exit")
        if rolling
        else launch
    )
    origin = checkpoint["received_ns"]
    with (path / (label + ".csv")).open() as f:
        trace = [
            row
            for row in csv.DictReader(f)
            if int(row["wall_ns"]) >= origin - 250_000_000
        ]
    decisions = [int(r["wall_ns"]) for r in trace if r["event"] == "decision"]
    arrivals = {int(r["exposure_ns"]): r for r in trace if r["event"] == "receive"}
    # Both roles have individual image receipt and decision traces. The
    # original recorder supplies the shared non-image telemetry.
    data: list[tuple[int, Record | None]] = []
    with next((path / "data" / "sessions").glob("*/samples.jsonl")).open() as f:
        for line in f:
            q = json.loads(line)
            if (
                not origin - 250_000_000
                <= q["received_ns"]
                <= decisions[-1] + 200_000_000
            ):
                continue
            if q["topic"] == MOTION:
                stamp = json.loads(q["message"]["data"])["stamp_ns"]
                if stamp in arrivals:
                    row = arrivals[stamp]
                    q.update(
                        received_ns=int(row["wall_ns"]),
                        dds_received_ns=int(row["dds_ns"]),
                    )
            elif q["topic"] not in REQUIRED:
                continue
            data.append((q["received_ns"], Record(**q)))
    camera = next(r for _, r in data if r and r.topic == MOTION)

    class RecordedCheck(Flying):
        # L23 was recorded before the probe was retired. Preserve its
        # commanded setpoint for *replay only*. There is no live probe.
        @property
        def goal(self) -> float:
            return 1.50

    flight = (RecordedCheck if run == "l23" else Flying)(str(camera.publisher))
    if run == "l29":
        flight = Flying(str(camera.publisher), park_after=6)
        flight.trial = 6
    if run == "l33":
        flight = Flying(str(camera.publisher), park_after=2)
    if run in ("l30", "l34"):
        flight = StationMission(str(camera.publisher), park_after=2)
    pickup = Pickup(("01",))
    role = Clearance(
        supervisor, grant["driver"], grant["supervisor"], origin, flight, pickup=pickup
    )
    data.extend((n, None) for n in decisions)
    data.sort(key=lambda pair: pair[0])
    # Resume at the logged launch or rolling exit, with real sensor
    # history already present. No request returned by tick is sent.
    for t, r in data:
        if t >= origin:
            break
        if not r:
            continue
        if r.topic == MOTION:
            assert not flight.view.update(r, t, False)
        else:
            assert not role.inputs.observe(r, t)
    status = role.inputs.status
    role.epoch = status["epoch"]
    role.session = status["session"]
    role.ready = role.start = start
    role.acquiring = True
    flight.launched = start
    flight.began = origin
    flight.origin = launch["position_mm"]
    flight.until = origin + LAP_NS
    flight.phase = checkpoint["phase"]
    if rolling:
        flight.view.away = flight.active = flight.loaded = role.running = True
        flight.exit_time = flight.departed = origin
        flight.progress = 100.0
        flight.score.count = checkpoint["returns"]
        flight.last_witness = next(
            m["received_ns"]
            for m in reversed(log)
            if m.get("phase") == "moving_return" and m["received_ns"] <= origin
        )
    else:
        flight.departure = Departure.plan(
            launch["x"], flight.origin, launch["destination_mm"], True
        )
        assert flight.departure
        flight._exit_until = origin + launch["departure_timeout_ns"]
    stationary = CruiseProgress()
    last = 0
    # In these runs an idle pair stopped the old clients inside the
    # receive callback after the last tick. Include that actual callback.
    cutoff = decisions[-1]
    if run in ("l30", "l34"):
        with (path / "test.log").open() as driver_log:
            driver_events = [json.loads(s) for s in driver_log if s.startswith("{")]
        for events in (log, driver_events):
            callback = next(e for e in events if e["event"] == "pickup_evidence")
            cutoff = max(cutoff, callback["received_ns"])
    for t, r in data:
        if t < origin or t > cutoff:
            continue
        if r:
            # L29 never asked Station for the new taper. Model only the
            # target acknowledgement after 45 ms. Preserve the observed
            # faster kinematics, voltage, duty, currents and all timestamps.
            if (
                run == "l29"
                and flight.braking
                and t >= flight.braking + 45_000_000
                and r.topic.endswith("/traction_status")
            ):
                r.message.update(requested_voltage=2.2, limited_voltage=2.2)
            role.observe(r, t)
            if not rolling and run not in ("l28", "l33") and flight.route.last:
                stationary.sample(flight.route.scan, t, t)
                assert not stationary.advancing(4, t)
        else:
            role.tick(t)
            last = t
        if run in ("l30", "l34") and flight.hold:
            break
        if run == "l33" and flight.count:
            break
        if run == "l29" and flight.hold:
            break
        if role.reason:
            break
    print(
        run,
        label,
        role.reason,
        flight.route.stage,
        flight.progress,
        (last - flight.view.stamp) * 1e-6,
        [e["phase"] for e in flight.events],
    )
    if run == "l29":
        # Replay actual arrival kinematics up to the new zero decision.
        # No subsequent displacement is evidence about the slower profile.
        assert not role.reason and flight.hold and flight.count == 6
        assert flight.braking and flight.target == 0
        before = next(m for m in log if m.get("phase") == "arrival_stop")
        assert flight.view.stamp < before["camera_ns"] and flight.view.x > 480
        return
    if run == "l33":
        # The old handoff integrated the nearer tiles and missed the
        # rear by 5 px. The leading rail was still visible for 3 frames.
        assert not role.reason and flight.count == 1 and not flight.hold
        assert flight.view.trailing and flight.view.x == 506
        assert any(r.get("reason") == "rear_not_acquired" for r in log)
        return
    if run in ("l30", "l34"):
        assert not role.reason and flight.target == 0 and flight.hold
        assert pickup.interruption and not pickup.loss
        assert flight.events[-1]["phase"] == "bridge_interruption"
        assert all(x.voltage == 0 for x in role.tick(t))
        return
    if run in ("l14", "l22", "l23"):
        assert role.reason == "pickup_loss"
        assert pickup.loss and pickup.loss.motor == "01"
        assert pickup.loss.stamp_ns <= t < pickup.loss.stamp_ns + 250_000_000
        stop = role.tick(t)
        assert len(stop) == 1 and stop[0].voltage == 0
        assert stop[0].operation == (
            Operation.WITHDRAW if supervisor else Operation.CANCEL
        )
        assert not role.tick(t + 1)
        old = next(m["received_ns"] for m in log if m["event"] == "stop")
        assert t < old
        print(
            "pickup",
            run,
            label,
            "age_ms",
            (t - pickup.loss.stamp_ns) / 1e6,
            "earlier_ms",
            (old - t) / 1e6,
            "elapsed_s",
            (t - start) / 1e9,
        )
        return
    assert not pickup.loss
    if run == "l28":
        assert not role.reason and last == decisions[-1]
        assert flight.unknown and not flight.count
        assert any(e["phase"] == "disputed_edge" for e in flight.events)
        return
    if rolling:
        assert not role.reason and last == decisions[-1]
        assert flight.route.stage == (3 if run == "l20" else 4) and flight.vision_lost
        assert last - flight.view.stamp >= 250_000_000
        assert any(q["phase"] == "vision_unavailable" for q in flight.events)
        if run == "l20":
            # The original session was cancelled by the peer immediately
            # after this decision. A new renewal was never attempted.
            return
        # The actual controllers withdrew after this decision. Check the
        # next physical exposure separately without inventing a renewal.
        resume = next(r for t, r in data if t > last and r and r.topic == MOTION)
        assert not flight.view.update(resume, resume.received_ns, True)
        assert not flight.camera_error(resume.received_ns)
        assert not flight.vision_lost
    else:
        if not role.reason:
            role.tick(start + START_NS)
        assert role.reason == ("forward_no_progress" if supervisor else "withdraw")
        assert flight.expired(start + START_NS) == "forward_no_progress"
        assert not flight.vision_lost and flight.progress < 3


@pytest.mark.parametrize("common", [True, False])
def test_trough_needs_redistribution(common: bool) -> None:
    trace = CruiseProgress()
    for i in range(30):
        now = (i + 1) * 100_000_000
        a = 0.070 + (0.0001 * i if common else 0)
        b = 0.143 + (0.0015 * i if common else 0)
        trace.sample((now, a, b), now, now)
        assert not trace.advancing(3, now)


@pytest.mark.parametrize("role", ["test", "supervise"])
def test_slower_arrival_does_not_stop_at_the_l31_exposure(role: str) -> None:
    root = os.environ.get("TRAIN_FLIGHT_ARCHIVE")
    if not root:
        pytest.skip("Set TRAIN_FLIGHT_ARCHIVE to the Phase 2E.5 native archive")
    with (Path(root) / "l31" / (role + ".log")).open() as stream:
        events = [json.loads(line) for line in stream if line.startswith("{")]
    stop = next(r for r in events if r.get("phase") == "arrival_stop")
    rest = next(r for r in events if r.get("phase") == "rest_verified")
    assert stop["x"] == 514 and rest["x"] > 480
    line = stop_line(stop["speed_px_s"], stop["frame_age_ns"] / 1e9)
    assert 480 <= line < 490
    # Recorded movement ends at the old stop. Never simulate a witnessed park.
