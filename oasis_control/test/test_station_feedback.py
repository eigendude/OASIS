################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Station sensor assembly through the actual owner and PWM publisher."""

from __future__ import annotations

import json
import socket
import time
from collections.abc import Iterator
from dataclasses import replace
from pathlib import Path
from typing import Any
from unittest.mock import MagicMock
from unittest.mock import Mock
from unittest.mock import patch

import pytest

from oasis_control.nodes.motor01 import StationRun
from oasis_control.train.commission import BLOCK
from oasis_control.train.control import Controller
from oasis_control.train.control import Decision
from oasis_control.train.control import Inputs
from oasis_control.train.control import Motion
from oasis_control.train.motor import MotorAdapter
from oasis_control.train.observations import Rail
from oasis_control.train.simulate import Plant
from oasis_control.train.simulate import experiment
from oasis_msgs.msg import AnalogReading
from oasis_msgs.msg import AnalogReadings
from oasis_msgs.msg import PowerMeter

from .test_kid_mode import _make_station_input
from .test_motor01 import setup_check
from .test_motor01 import setup_study
from .test_station_manager import _make_initialized_station_manager
from .test_station_manager import _power_meter


def wave(n: int) -> bytes:
    high: int = 16 * (n + 1) if n else 0
    return (bytes([2]) * high + bytes(4096 - high)) * 8


@pytest.fixture()
def owner(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, request: pytest.FixtureRequest
) -> Iterator[StationRun]:
    # Real local sockets, no ROS graph or device. Only the workers and
    # publisher transport are doubles
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("OASIS_PIN_DIAGNOSTICS", getattr(request, "param", "1"))
    tmp_path.chmod(0o700)
    from .test_qualification import fixture

    fixture(tmp_path, "01")
    station, _, _ = _make_station_input(commissioning=True)
    manager, _ = _make_initialized_station_manager()
    manager._motor_voltage_reversed = True
    station._station_manager = manager
    monkeypatch.setattr(type(manager), "single_writer", True)
    with patch.object(StationRun, "worker", side_effect=lambda index: Mock()):
        session: StationRun = StationRun(station, manager, Path("."))
        if session.pins:
            session.pins.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * BLOCK)
        session.writer.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * BLOCK)
        session.log.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, BLOCK)
        try:
            yield session
        finally:
            session.close()


def scan(
    owner: StationRun, stamp: float, volts: float, pins: tuple[int, ...] = (3, 4)
) -> None:
    msg: AnalogReadings = AnalogReadings()
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = round((stamp - int(stamp)) * 1e9)
    for pin in pins:
        tap: AnalogReading = AnalogReading()
        tap.analog_pin = pin
        tap.reference_voltage = 5.0
        tap.analog_value = max(0, volts if pin == 4 else -volts) / 13.75
        msg.readings.append(tap)
    owner.manager._on_analog_readings(msg)


def snapshot(
    owner: StationRun, now: float, volts: float, *, feed: bool = True, adc: bool = True
) -> Inputs:
    wall: float = now - owner.offset
    if adc:
        scan(owner, wall - 0.01, volts)
    if feed:
        for n, current in enumerate((0.108, 0.1)):
            msg: PowerMeter = _power_meter(current)
            msg.header.stamp.sec = int(wall - 0.01)
            msg.header.stamp.nanosec = round(((wall - 0.01) % 1) * 1e9)
            msg.header.frame_id = f"power_meter_{n}"
            owner.manager._pair_meters(n, msg)
    ns: int = round((wall - 0.02) * 1e9)
    owner.images.send(
        json.dumps(
            {
                "kind": "shared",
                "source": ns,
                "receipt": ns,
                "done": ns,
                "value": [66, False],
            }
        ).encode()
    )
    owner.fault = ""
    return owner.feedback(now)


def launch(owner: StationRun, check: bool = False) -> float:
    now: float = 10
    profile: dict[str, Any] = setup_check() if check else setup_study()
    mode: str = profile["mode"]
    with patch.object(time, "monotonic", lambda: now), patch.object(
        time, "time", lambda: now
    ):
        owner.offset = 0
        i: Inputs = snapshot(owner, now, 0)
        assert i.rail and i.rail.value == Rail(None, 0)
        assert (
            owner.dispatch(
                {
                    "action": "preview",
                    "mode": mode,
                    "sent": now,
                    "clear": True,
                    "profile": profile,
                },
                i,
            )
            == []
        )
        assert not owner.station.studying and not owner.manager.motor_duty_cycle
        owner.dispatch(
            {"action": mode, "sent": now, "clear": True, "profile": profile}, i
        )
        for _ in range(12):
            owner.step(snapshot(owner, now, 0))
            if owner.manager.motor_duty_cycle:
                break
            now += 0.05
    assert owner.station.studying and owner.run
    assert int(owner.manager.motor_duty_cycle * 1023) == (57 if check else 59)
    return now


@pytest.mark.parametrize(
    "old,new,rejected",
    [(0, 59, 24576), (59, 64, 23807), (64, 59, 23807), (59, 0, 25536)],
)
def test_every_timer_boundary_offset(
    owner: StationRun, old: int, new: int, rejected: int
) -> None:
    launch(owner)
    assert owner.run
    m: Motion = owner.run.motion
    m.previous, m.pwm, m.changed = old, new, 19.9
    before, after = wave(old), wave(new)
    missed: int = 0
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as source, patch.object(
        time, "monotonic", return_value=20
    ):
        source.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 2 * BLOCK)
        for pos in range(BLOCK):
            block: bytes = before[len(before) - pos :] + after[: BLOCK - pos]
            source.sendto(
                (19_950_000_000 + pos).to_bytes(8, "little") + block, "pins.sock"
            )
            owner.read_pins(20)
            assert not owner.fault
            assert owner.count in (old, new, None)
            missed += owner.count is None
    assert missed == rejected


@pytest.mark.parametrize(
    "old,new,volts", [(0, 59, 1.2), (59, 64, 2.65), (64, 59, 2.78)]
)
@pytest.mark.parametrize("stable", [False, True])
def test_straddling_capture_keeps_owner(
    owner: StationRun, old: int, new: int, volts: float, stable: bool
) -> None:
    t: float = launch(owner)
    assert owner.run and isinstance(owner.run.control, Controller)
    c: Controller = owner.run.control
    m: Motion = c.motion
    m.phase = "rolling"
    m.previous, m.pwm = old, new
    c.study.index = 1 if new == 59 else 2
    now: float = t + 0.05
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as source, patch.object(
        time, "monotonic", lambda: now
    ), patch.object(time, "time", lambda: now):
        source.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 2 * BLOCK)
        mixed: bytes = wave(old)[-16000:] + wave(new)[:16000]
        source.sendto(
            round((now - 0.02) * 1e9).to_bytes(8, "little") + mixed, "pins.sock"
        )
        if stable:
            source.sendto(
                round((now - 0.01) * 1e9).to_bytes(8, "little") + wave(new)[:BLOCK],
                "pins.sock",
            )
        owner.step(snapshot(owner, now, volts))
        assert owner.count == (new if stable else None)
        assert not owner.fault and owner.station.studying
        assert int(owner.manager.motor_duty_cycle * 1023) == new
        assert not c.study.scored
        for _ in range(12):
            now += 0.05
            owner.step(snapshot(owner, now, 2.61 if new == 59 else 2.83))
        assert owner.count is None and owner.pin_quality == "stale"
        assert owner.station.studying and m.response_since and m.rail.last
        assert m.rail.last.value.count is None


@pytest.mark.parametrize(
    "fault",
    ["reverse", "high", "wrong", "voltage", "missing", "feed", "stuck", "alarm"],
)
def test_actual_fault_drops_check(owner: StationRun, fault: str) -> None:
    now: float = launch(owner, True)
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as source, patch.object(
        time, "monotonic", lambda: now
    ), patch.object(time, "time", lambda: now):
        source.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 2 * BLOCK)
        for _ in range(14):
            now += 0.05
            if fault in ("reverse", "high", "wrong"):
                block: bytes = {
                    "reverse": bytes([1]) * BLOCK,
                    "high": bytes([2]) * BLOCK,
                    "wrong": wave(64)[:BLOCK],
                }[fault]
                source.sendto(
                    round((now - 0.02) * 1e9).to_bytes(8, "little") + block, "pins.sock"
                )
                source.sendto(
                    round((now - 0.01) * 1e9).to_bytes(8, "little") + wave(57)[:BLOCK],
                    "pins.sock",
                )
            owner.manager._alarm = fault == "alarm"
            volts: float = {"voltage": -1.0, "stuck": 0.0}.get(fault, 2.51)
            owner.step(
                snapshot(
                    owner, now, volts, adc=fault != "missing", feed=fault != "feed"
                )
            )
            if not owner.station.studying:
                break
    assert not owner.manager.motor_duty_cycle and not owner.station.studying
    assert owner.state["phase"] == "hold"


def test_separate_adc_reports_cannot_synthesize_a_scan(owner: StationRun) -> None:
    scan(owner, 1, 2.5, (3,))
    scan(owner, 1.01, 2.5, (4,))
    assert owner.manager.traction_sample is None
    scan(owner, 1.2, 2.5)
    assert owner.manager.traction_sample and owner.manager.traction_sample[0] == 1.2
    scan(owner, 1.3, 13.75)
    assert owner.manager.traction_alarm


@pytest.mark.parametrize("loss", ["row", "recorder", "observer"])
def test_measurement_loss_does_not_revoke_motor(owner: StationRun, loss: str) -> None:
    now: float = launch(owner) + 0.05
    with patch.object(time, "monotonic", lambda: now), patch.object(
        time, "time", lambda: now
    ):
        if loss == "row":
            owner.log.close()
        else:
            worker: Any = owner.workers[int(loss == "recorder")]
            worker.is_alive.return_value = False
        owner.step(snapshot(owner, now, 1.5))
        if owner.repair:
            owner.repair.join()
        assert owner.station.studying and owner.manager.motor_duty_cycle
        assert all(w.is_alive() for w in owner.workers)
        assert bool(owner.lost) == (loss != "observer")
        owner.dispatch({"action": "stop"}, snapshot(owner, now + 0.05, 2.6))
        assert not owner.station.studying and not owner.manager.motor_duty_cycle


def test_rail_only_ladder_keeps_independent_count_unknown(owner: StationRun) -> None:
    c: Controller = experiment()
    writer: MotorAdapter = MotorAdapter(
        owner.manager, c, frozenset(c.motion.limits.model.speeds)
    )
    plant: Plant = Plant()
    now: float = 0
    with patch.object(time, "monotonic", lambda: now):
        for k in range(20000):
            now = k * 0.05
            i: Inputs = plant.advance(now)
            assert i.rail
            d: Decision = writer.tick(
                replace(i, rail=replace(i.rail, value=Rail(None, i.rail.value.volts)))
            )
            plant.write(now, int(1023 * owner.manager.motor_duty_cycle))
            if d.phase in ("hold", "parked"):
                break
    assert d.phase == "parked" and c.study.scored == 16
    assert all(r.applied is None for r in c.motion.timeline.history)


@pytest.mark.parametrize("owner", ["0"], indirect=True)
@pytest.mark.parametrize("check", [False, True])
def test_default_launch_without_pin_listener(owner: StationRun, check: bool) -> None:
    assert owner.pins is None and not Path("pins.sock").exists()
    owner.log.close()
    now: float = launch(owner, check)
    assert owner.lost and owner.station.studying
    # The signed rail must respond even with no diagnostic stream
    with patch.object(time, "monotonic", lambda: now), patch.object(
        time, "time", lambda: now
    ):
        for _ in range(14):
            now += 0.05
            owner.step(snapshot(owner, now, 0))
    assert owner.state["reason"] == "response"
    assert not owner.manager.motor_duty_cycle and not owner.station.studying


def test_unresponsive_step_even_with_overlapping_voltage(owner: StationRun) -> None:
    now: float = launch(owner)
    assert owner.run and isinstance(owner.run.control, Controller)
    c: Controller = owner.run.control
    m: Motion = c.motion
    with patch.object(time, "monotonic", lambda: now), patch.object(
        time, "time", lambda: now
    ):
        m.phase = "rolling"
        # Both 59 and 64 accept 2.71 V. A stuck voltage cannot verify a step
        for _ in range(9):
            now += 0.05
            owner.step(snapshot(owner, now, 2.71))
        assert m.response_since
        c.study.index = 2
        for _ in range(15):
            now += 0.05
            owner.step(snapshot(owner, now, 2.71))
    assert not owner.station.studying and owner.state["reason"] == "response"
    assert not c.study.scored


def test_preview_reports_all_missing_inputs_without_claim(owner: StationRun) -> None:
    missing: list[str] | None = owner.dispatch(
        {"action": "preview", "mode": "check"}, Inputs(1)
    )
    assert missing and len(missing) == 7
    assert not owner.station.studying and not owner.manager.motor_duty_cycle


def test_partial_check_lists_all_missing_limits(owner: StationRun) -> None:
    profile: dict[str, Any] = setup_check()
    missing: tuple[str, ...] = (
        "max_amps",
        "max_a2_s",
        "exposure",
        "seconds",
    )
    profile.update(dict.fromkeys(missing))
    now: float = time.monotonic()
    i: Inputs = snapshot(owner, now, 0)
    assert not i.stop
    msg: dict[str, Any] = {
        "action": "preview",
        "mode": "check",
        "sent": now,
        "profile": profile,
    }
    issues = owner.dispatch(msg, i)
    assert issues and len(issues) == 3 and all(key in issues[-1] for key in missing)
    assert "suspect_a" not in issues[-1]
    with pytest.raises(ValueError, match="missing fields"):
        owner.dispatch(dict(msg, action="check", clear=True), i)
    assert not owner.station.studying and not owner.manager.motor_duty_cycle


def test_manual_observation_never_claims_writer(owner: StationRun) -> None:
    i: Inputs = Inputs(12)
    owner.dispatch({"action": "observe", "amount": 4}, i)
    owner.step(i)
    assert owner.manual and not owner.station.studying
    owner.step(Inputs(17))
    assert not owner.manual and not owner.station.studying
    assert owner.state["phase"] == "observed"


@pytest.mark.parametrize("present", [True, False])
@pytest.mark.parametrize("mode", ["accelerate", "check"])
def test_native_pretrigger(owner: StationRun, present: bool, mode: str) -> None:
    from .test_train_objective import profile

    now: float = 10
    with patch.object(time, "monotonic", lambda: now), patch.object(
        time, "time", lambda: now
    ):
        owner.offset = 0
        i: Inputs = snapshot(owner, now, 0)
        owner.dispatch(
            {
                "action": mode,
                "audio": mode == "check",
                "profile": profile() if mode == "accelerate" else setup_check(),
                "clear": True,
                "sent": now,
                "amount": 50 if mode == "accelerate" else 1,
            },
            i,
        )
        for n in range(70):
            now = 10 + n * 0.05
            if present:
                owner.writer.send(
                    json.dumps(
                        {"stamp": round((now - 0.02) * 1e9), "level": 0.02, "done": now}
                    ).encode()
                )
            owner.step(snapshot(owner, now, 0))
            if owner.manager.motor_duty_cycle or not owner.station.studying:
                break
        assert now >= 10.5
        assert bool(owner.manager.motor_duty_cycle) == present
        if not present:
            assert owner.state["reason"] == "missing audio pre-trigger"


def test_station_acceleration_archive(owner: StationRun, tmp_path: Path) -> None:
    import runpy

    import numpy as np

    from oasis_control.train.observations import Sample

    from .test_train_objective import profile

    now: float = 10
    rows: list[dict[str, Any]] = []
    owner.offset = 0
    owner.writer.setblocking(False)
    plant: Plant = Plant(last=now)
    audio: list[np.ndarray] = []
    with patch.object(time, "monotonic", lambda: now), patch.object(
        time, "time_ns", lambda: round(now * 1e9)
    ), patch.object(time, "time", lambda: now):
        i = snapshot(owner, now, 0)
        owner.dispatch(
            {
                "action": "accelerate",
                "profile": profile(),
                "clear": True,
                "sent": now,
                "amount": 50,
            },
            i,
        )
        owner.first_audio = 10
        for n in range(100):
            now = 10 + n * 0.05
            i = plant.advance(now)
            assert i.rail
            owner.step(
                replace(
                    i,
                    audio=Sample(now, now, now, 0.01),
                    rail=replace(i.rail, value=Rail(None, plant.volts)),
                )
            )
            plant.write(now, int(1023 * owner.manager.motor_duty_cycle))
            audio.append(
                (4000 if plant.count else 0)
                * np.sin(np.arange(2400) * 2 * np.pi * 976.5625 / 48000)
            )
            while True:
                try:
                    rows.append(json.loads(owner.writer.recv(65536)))
                except BlockingIOError:
                    break
    assert not owner.station.studying and owner.state["reason"] == "distance verified"
    assert rows[-1]["phase"] == "after stop" and not owner.manager.motor_duty_cycle
    session: Path = tmp_path / str(owner.session)
    mic = session / "microphone"
    mic.mkdir(parents=True)
    samples = np.concatenate(audio).astype("<i2")
    (mic / "audio.pcm").write_bytes(samples.tobytes())
    (mic / "audio.json").write_text(
        json.dumps(
            {"rate": 48000, "frames": len(samples), "format": "S16_LE", "channels": 1}
        )
    )
    (mic / "audio.jsonl").write_text(
        "".join(
            json.dumps(
                {
                    "stamp_ns": 10**10 + n * 20000000,
                    "query_ns": 1000,
                    "first": 960 * n,
                    "frames": 960,
                }
            )
            + "\n"
            for n in range(len(samples) // 960)
        )
    )
    script = Path(__file__).resolve().parents[1] / "scripts/measure_train.py"
    analyze = runpy.run_path(str(script))["analyze"]
    result = analyze(rows, session)
    assert result == analyze(list(reversed(rows)), session)
    assert result["displacement"] == pytest.approx(plant.distance + 50, abs=1)
    assert result["trigger"] < result["rail_onset"] < result["zero_command"]
    assert result["trigger"] < result["first_resolved_motion"] < result["zero_command"]
    assert result["excitation_window"][0] <= result["trigger"] + 0.05
    assert result["coast_from_last_exposure"] > 0
    assert any(
        b.get("acceleration") and b.get("feed") and b.get("pwm")
        for b in result["audio"]
    )
    assert not any(b.get("applied") for b in result["audio"])
    rows[-1]["clock"] += 1
    assert analyze(rows, session)["audio"] == []


def test_first_shot_without_learned_threshold(owner: StationRun) -> None:
    now: float = 10
    owner.offset = 0
    request: dict[str, Any] = setup_check()
    for key in ("suspect_a", "max_amps", "max_a2_s", "breakaway", "exposure"):
        del request[key]
    request["seconds"] = 4
    msg: dict[str, Any] = {
        "action": "check",
        "profile": request,
        "amount": 1,
        "clear": True,
        "sent": now,
    }
    with patch.object(time, "time", lambda: now), patch.object(
        time, "monotonic", lambda: now
    ):
        i = snapshot(owner, now, 0)
        owner.dispatch(msg, i)
        assert owner.run and owner.run.motion.limits.suspect_a is None
        p = Plant(last=now)
        for n in range(50):
            now = 10 + n * 0.05
            owner.step(p.advance(now))
            p.write(now, int(owner.manager.motor_duty_cycle * 1023))
            if not owner.station.studying:
                break
        assert owner.state["reason"] == "check window complete"
        assert p.distance > -50 and not p.count
        record = Path("01/exposure.json")
        assert json.loads(record.read_text())["seconds"] == 4
        owner.dispatch(
            dict(msg, action="preview", mode="check", sent=now), snapshot(owner, now, 0)
        )
        assert json.loads(record.read_text())["seconds"] == 4


def test_queued_pair_before_decision(
    owner: StationRun, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Timer and both subscriptions ready together. Last pair wins live."""
    manager = owner.manager
    now = time.monotonic()
    snapshot(owner, now, 0)
    for ch, sub in enumerate([manager._power_meter_0_sub, manager._power_meter_1_sub]):
        data: list[Any] = []
        for offset in (0.10, 0.20, 0.15):
            msg = _power_meter(offset + ch / 10)
            stamp = round((now - owner.offset + offset) * 1e9)
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
            msg.header.frame_id = f"power_meter_{ch}"
            data.append((msg, {"source_timestamp": stamp, "received_timestamp": stamp}))
        sub.handle = MagicMock()
        sub.handle.take_message.side_effect = data + [None]
    monkeypatch.setattr(time, "monotonic", lambda: now + 0.27)
    manager.poll_meters()
    current = owner.feedback(now + 0.30)
    assert current.feed and current.feed.value.far == pytest.approx(0.3)
    assert current.feed.source == pytest.approx(now + 0.20, abs=1e-6, rel=0)
    assert {round(s.value.station, 2) for s in current.feeds} == {0.10, 0.15, 0.20}
    assert owner.feedback(now + 0.46).feed is None


@pytest.mark.parametrize("alarm", [False, True])
def test_queued_alarm_survives_good_snapshot(owner: StationRun, alarm: bool) -> None:
    now: float = launch(owner)
    assert owner.run
    with patch.object(time, "monotonic", lambda: now + 0.05):
        for channel in (0, 1):
            msg: PowerMeter = _power_meter(0.11 if alarm else 0.8)
            msg.header.stamp.sec = int(now)
            msg.header.stamp.nanosec = round((now % 1 + 0.01) * 1e9)
            msg.header.frame_id = f"power_meter_{channel}"
            msg.overcurrent = alarm
            owner.manager._pair_meters(channel, msg)
        i = snapshot(owner, now + 0.05, 2.6)
        assert i.feed and i.feed.value.station == 0.108
        owner.step(i)
        assert not owner.station.studying and not owner.manager.motor_duty_cycle


def test_pending_scan_before_snapshot(owner: StationRun) -> None:
    sub = owner.manager._analog_readings_sub
    msg = AnalogReadings()
    msg.header.stamp.sec = 15
    for pin in (3, 4):
        channel = AnalogReading()
        channel.analog_pin = pin
        channel.reference_voltage = 5.0
        channel.analog_value = 0.0
        msg.readings.append(channel)
    sub.handle = MagicMock()
    sub.handle.take_message.side_effect = [
        (msg, {"source_timestamp": 15000000000}),
        None,
    ]
    owner.manager.poll_rail()
    assert owner.manager.traction_sample == (15, 0)


@pytest.mark.parametrize("prior", [False, True])
def test_expiry_before_ownership_preserves_previous_exposure(
    owner: StationRun, prior: bool
) -> None:
    from oasis_control.train.qualification import qualify

    owner.offset = 0
    data: dict[str, Any] = dict(setup_check(), seconds=4, exposure=4)
    path: Path = Path("01/exposure.json")
    if prior:
        _, debit = qualify(Path("."), "01", data, 1, 1)
        debit.save()
    before: str | None = path.read_text() if prior else None
    with patch.object(time, "time", return_value=10), patch.object(
        time, "monotonic", return_value=10
    ):
        i: Inputs = snapshot(owner, 10, 0)
        msg: dict[str, Any] = {
            "action": "check",
            "amount": 1,
            "profile": data,
            "clear": True,
            "sent": 10,
        }
        with patch.object(time, "monotonic", return_value=10.26), pytest.raises(
            ValueError, match="expired before ownership"
        ):
            owner.dispatch(msg, i)
        assert not owner.station.studying and not owner.manager.motor_duty_cycle
        assert (path.read_text() if path.exists() else None) == before
        owner.dispatch(msg, i)
        assert owner.station.studying and json.loads(path.read_text())["seconds"] == (
            8 if prior else 4
        )


def test_supervised_start_is_one_timed_check(owner: StationRun) -> None:
    path: Path = Path("equipment.json")
    equipment = json.loads(path.read_text())
    for key in ("cutoff", "takeover", "relative_position"):
        del equipment[key]
    owner.offset = 0
    data: dict[str, Any] = dict(setup_check(), seconds=4, exposure=4)
    msg: dict[str, Any] = {
        "action": "check",
        "amount": 1,
        "profile": data,
        "clear": True,
        "sent": 10,
    }
    with patch.object(time, "time", return_value=10), patch.object(
        time, "monotonic", return_value=10
    ):
        i: Inputs = snapshot(owner, 10, 0)
        path.write_text(json.dumps(equipment))
        with pytest.raises(ValueError, match="manual_cutoff"):
            owner.dispatch(dict(msg, supervised=True), i)
        equipment.update(manual_cutoff="synthetic", manual_loss_seconds=1.5)
        path.write_text(json.dumps(equipment))
        with pytest.raises(ValueError, match="cutoff"):
            owner.dispatch(msg, i)
        with pytest.raises(ValueError, match="explicit"):
            owner.dispatch(dict(msg, supervised=True, amount=0), i)
        with pytest.raises(ValueError, match="time budget"):
            owner.dispatch(dict(msg, supervised=True, amount=3), i)
        with pytest.raises(ValueError, match="only to a bounded check"):
            owner.dispatch(dict(msg, action="drive", supervised=True), i)
        owner.dispatch(dict(msg, supervised=True), i)
        assert owner.run and owner.run.reserve == 1.5


@pytest.mark.parametrize("late", [True, False])
def test_pair_owner_reserves_completion_before_launch(
    owner: StationRun, late: bool
) -> None:
    from .test_train_objective import profile

    now: float = 10
    owner.offset = 0
    params: dict[str, Any] = profile()
    params.update(mode="study", loaded=59, retry_budget=2, ladder=[[59, 30, 50, 0.25]])
    msg: dict[str, Any] = {
        "action": "pair",
        "profile": params,
        "sent": now,
        "clear": True,
        "audio": True,
    }
    with patch.object(time, "monotonic", lambda: now), patch.object(
        time, "time", lambda: now
    ):
        i: Inputs = snapshot(owner, now, 0)
        with pytest.raises(ValueError, match="insufficient time"):
            owner.dispatch(dict(msg, profile=dict(params, seconds=70)), i)
        assert not owner.station.studying and not Path("01/exposure.json").exists()
        owner.dispatch(msg, i)
        assert owner.run
        # An optional recorder outage cannot force or prohibit a launch
        owner.audio_error = "recording unavailable"
        if late:
            now += owner.run.seconds - owner.run.completion + 1
            owner.step(snapshot(owner, now, 0))
            assert not owner.station.studying and not owner.manager.motor_duty_cycle
            assert "insufficient resources" in owner.state["reason"]
            assert not Path("01/exposure.json").exists()
            return
        p: Plant = Plant(last=now)
        for n in range(8000):
            now = 10 + n * 0.05
            owner.step(p.advance(now))
            p.write(now, int(owner.manager.motor_duty_cycle * 1023))
            if not owner.station.studying:
                break
        assert not p.count and owner.state["phase"] == "parked"
        assert owner.state["scored"] == 2 and owner.state["reliable"] == 3
        assert owner.state["still"] and owner.state["measured_zero"]
        assert Path("01/exposure.json").exists()
