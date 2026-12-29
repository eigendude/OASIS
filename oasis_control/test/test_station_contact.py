# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Independent geometry, optical evidence and endpoint vetoes."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from oasis_control.cli import attend
from oasis_control.measurement.support import Row
from oasis_control.train import contact
from oasis_control.train import feasibility
from oasis_control.train import jog
from oasis_control.train import station_grade


NOW: int = 100_000_000_000


def physical(t: int, mm: float | None) -> Row:
    s: float | None = mm * 0.001 if mm is not None else None
    raw: Row = {
        "status": "observed" if s is not None else "missing",
        "s_m": s,
        "grid": {"aligned": True},
    }
    fit: Row = {"ns": t, "rear_m": s, "cov": [1e-8], "quality": "conditional"}
    return {
        "kind": "station",
        "ns": t,
        "clear": False,
        "pipeline_valid": True,
        "registration_valid": False,
        "track_survey": station_grade.SURVEY,
        "contact": contact.measurement(raw, t, fit),
    }


def trial(direction: str) -> Row:
    return {
        "pwm": 59,
        "pulse_ms": 150,
        "trial": True,
        "direction": direction,
        "contact_registration": contact.DIGEST,
        "contact_span_m": list(contact.SPAN),
    }


@pytest.mark.parametrize("direction,start", [("forward", 144.0), ("reverse", 240.0)])
def test_checked_profile(
    direction: str, start: float, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    view: Row = physical(NOW, start)
    drive: Row = trial(direction)
    screen: Row = feasibility.evaluate({"view": view}, drive, NOW)
    assert screen["status"] == "conditional"
    assert screen["position_reserve_each_mm"] > 5.5
    assert screen["required_mm"] > (132 if direction == "forward" else 87)
    assert screen["swept_track_mm"][0] >= 0 and screen["swept_track_mm"][1] <= 512
    assert (
        screen["measured_loaded_bound_mm"] is None and screen["systematic_mm"] is None
    )
    assert screen["registration"] == contact.DIGEST
    with pytest.raises(ValueError):
        jog.position(view)
    monkeypatch.setattr(attend, "__file__", str(tmp_path / "attend.py"))
    path: Path = tmp_path / "observer/oasis_control/train/contact.json"
    path.parent.mkdir(parents=True)
    path.write_bytes(Path(contact.__file__).with_name("contact.json").read_bytes())
    attend.check_contact(drive, json.loads(json.dumps(screen)))
    with pytest.raises(SystemExit):
        attend.check_contact(drive, dict(screen, rear_mm=0))
    path.write_bytes(path.read_bytes() + b" ")
    with pytest.raises(SystemExit):
        attend.check_contact(drive, screen)


@pytest.mark.parametrize("direction", ["forward", "reverse"])
def test_corridor(direction: str) -> None:
    op: feasibility.Movement = feasibility.Movement(direction)
    mid: Row = op.bridge(176, 59, 150, None)
    assert mid["status"] == "blocked"
    lo, hi = mid["conditional_mm"]
    for x, valid in (
        (lo - 0.01, False),
        (lo + 0.01, True),
        (hi - 0.01, True),
        (hi + 0.01, False),
    ):
        assert (op.bridge(x, 59, 150, None)["status"] == "conditional") == valid
    assert op.bridge((lo + hi) / 2, 59, 149, None)["status"] == "uncommissioned"
    assert op.bridge((lo + hi) / 2, 60, 150, None)["status"] == "uncommissioned"
    assert op.bridge((lo + hi) / 2, 59, 150, 25)["status"] == "blocked"


@pytest.mark.parametrize(
    "changed",
    [
        {"grid": {"aligned": False}},
        {"status": "ambiguous"},
        {"status": "missing"},
        {"survey": "other"},
        {"registration": "other"},
        {"s_m": float("nan")},
        {"s_m": 0.111},
        {"ns": NOW - 1},
        {"fit": {}},
    ],
)
def test_no_substitute(changed: Row) -> None:
    view: Row = physical(NOW, 144.0)
    view["contact"].update(changed)
    state: Row = {"view": view, "fused": {"position_m": 0.144}}
    assert feasibility.evaluate(state, trial("forward"), NOW)["status"] == "blocked"


def test_no_replay() -> None:
    state: Row = {"view": physical(NOW, 144.0)}
    drive: Row = trial("forward")
    assert feasibility.evaluate(state, drive, NOW + 200_000_001)["status"] == "blocked"
    assert (
        feasibility.evaluate(state, dict(drive, trial=False), NOW)["status"]
        == "uncommissioned"
    )
    assert (
        feasibility.evaluate(state, dict(drive, contact_registration="old"), NOW)[
            "status"
        ]
        == "blocked"
    )
    assert not contact.paired(station_grade.SURVEY, b"incorrect")


@pytest.mark.parametrize("stale", [False, True])
def test_worker_rest(
    stale: bool, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    from oasis_control.cli import train
    from oasis_control.train.drive_profile import PROFILE

    now: int = NOW

    def poll(*args: object) -> Row:
        nonlocal now
        now += 70_000_000
        stamp: int = now - (201 if stale else 120) * 1_000_000
        return {
            "phase": "idle",
            "session": 7,
            "reason": "completed",
            "estop": False,
            "stop_ns": NOW - 300_000_000,
            "zero_ns": NOW - 200_000_000,
            "tap_v": [0, 0],
            "programmed": 0,
            "duty": 0,
            "volts": 0,
            "endpoint": True,
            "feed": {"alarm": False},
            "feed_age": 0.025,
            "adc_age": 0.01,
            "pending": False,
            "autonomous": False,
            "cruise": False,
            "park": False,
            "manual_owner": "",
            "fault": "",
            "ff": [0, 0],
            "observer": True,
            "camera_progress_ns": now,
            "view": physical(stamp, 196),
        }

    monkeypatch.setattr(train, "send", poll)
    monkeypatch.setattr(train.time, "time_ns", lambda: now)
    policy: Row = dict(PROFILE["policy"], contact_registration=contact.DIGEST)
    if stale:
        with pytest.raises(RuntimeError, match="Invalid rest"):
            train.verify(tmp_path, policy, 7, registration=contact.DIGEST)
    else:
        proof: Row = {}
        assert train.verify(
            tmp_path, policy, 7, registration=contact.DIGEST, evidence=proof
        ) == pytest.approx(196.0)
        assert len(proof["rest_exposures"]) >= policy["rest_frames"]
        assert all(a["ns"] > proof["zero_ns"] for a in proof["rest_exposures"])


def test_return_screen_only(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    from oasis_control.cli import return_station
    from oasis_control.cli import train

    def forbidden(*args: object, **kwargs: object) -> None:
        raise AssertionError("Passive observation attempted to prepare or bind")

    view: Row = physical(NOW, 176)
    monkeypatch.setattr(train, "survey", lambda root: {"view": view})
    monkeypatch.setattr(train, "prepare", forbidden)
    monkeypatch.setattr(return_station, "send", forbidden)
    monkeypatch.setattr(return_station.time, "time_ns", lambda: NOW)
    result: Row = return_station.inspect(tmp_path)
    assert not result["ready"] and result["selected"] is None
    assert result["contact_error_m"] == pytest.approx(0)
    assert result["target_m"] is None and "parked_mm" not in result
    forward, reverse = result["bridge_screens"]
    assert forward["conditional_mm"][1] < 176 < reverse["conditional_mm"][0]
    assert forward["margin_mm"] < 0 and reverse["margin_mm"] < 0
    assert forward["contact"] == view["contact"]
    attend.station_summary(result)
    output: str = capsys.readouterr().out
    assert "T0 rear 176.00 mm" in output and "no movement" in output
    assert "forward" in output and "reverse" in output
    for t, x in ((NOW, None), (NOW - 200_000_001, 176), (NOW + 1, 160)):
        view = physical(t, x)
        result = return_station.inspect(tmp_path)
        assert not result["ready"] and "reference_m" not in result
        attend.station_summary(result)


def test_panel_rivals() -> None:
    """Keep both distant edges and reject a blue rival without unsigned wrap."""
    np = pytest.importorskip("numpy")
    pytest.importorskip("cv2")
    from oasis_control.measurement.panel import Panel

    image = np.zeros((480, 640, 3), dtype="uint8")
    assert Panel.peaks(image) == []
    for start, stop in ((125, 230), (387, 501)):
        image[240:370, start:stop, 1:] = 170
    image[300:320] = 0
    candidates: list[Row] = Panel.peaks(image)
    for end in (230, 501):
        assert any(abs(edge["u"] - end) <= 1 for edge in candidates)
    assert all(edge["check"][2:] == [170.0] * 3 for edge in candidates)
    image[240:370, 125:230, 0] = 240
    remaining: list[Row] = Panel.peaks(image)
    assert remaining and all(abs(edge["u"] - 501) <= 1 for edge in remaining)
