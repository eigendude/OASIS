# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Exercise the fused join, worker and owner without any actuator."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

from oasis_control.cli import attend
from oasis_control.cli import train
from oasis_control.cli.attend import drive_status
from oasis_control.measurement.support import Row
from oasis_control.train import cruise
from oasis_control.train import production
from oasis_control.train.experiment import Evidence
from oasis_control.train.experiment import Sequence
from oasis_control.train.experiment import duty
from oasis_control.train.experiment import preview
from oasis_control.train.fused import Fusion
from oasis_control.train.operation import NS
from oasis_control.train.operation import Operation
from oasis_control.train.registry import signed
from oasis_control.train.regulation import Regulator
from oasis_control.train.regulation import supported

from .test_cruise import installation as installed
from .test_experiment import EQUIPMENT
from .test_station_delivery import frame


installation = installed

MAP: Path = Path(__file__).resolve().parents[2] / "oasis_perception_py/config/track.npz"
NOW: int = 20 * NS


def optical(now: int, s: float = 2.0, v: float = 0.42) -> Row:
    f: Fusion = Fusion()
    ns: int = now - 10_000_000
    f.status(f"{ns} recent {ns - 30_000_000} 3", now, 2)
    f.estimate(ns, "track", s, v, [0.001, 0.0001, 0.0001, 0.004], 3, now, 5)
    return f.snapshot()


def route(root: Path, seconds: int | None = None, laps: int | None = None) -> Row:
    (root / "cruise.json").unlink(missing_ok=True)
    return cruise.itinerary(
        root, cruise.select(root, None, None, seconds, laps, speed=0.5)
    )


def test_speed(installation: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    with pytest.raises(ValueError, match="duty"):
        cruise.itinerary(installation, "drive-v1-500-0-0")
    q: Row = route(installation)
    assert q["drive"]["predicted_lap_s"] == pytest.approx(19.818477193)
    assert q["drive"]["pwm"] == 86
    assert q["drive"]["commissioned"] is False
    assert cruise.select(installation, None, 5.0, None, None) == "drive-106-0-0"
    for v in (-1.0, 0.0, 0.2, float("nan"), float("inf"), 0.50001, 0.58):
        with pytest.raises(ValueError):
            cruise.select(installation, None, None, None, None, speed=v)
    for key in ["drive-v1-500-1-1", "drive-v1-500-00-0", "drive-v1-500-0-300"]:
        with pytest.raises(ValueError):
            cruise.itinerary(installation, key)
    monkeypatch.setenv("OASIS_STATION_DIR", str(installation))
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "train",
            "drive",
            "--speed",
            ".5",
            "--voltage",
            "5",
            "--attended",
            "--resident",
            "a" * 32,
        ],
    )
    with pytest.raises(SystemExit):
        train.main()


def test_provenance() -> None:
    f: Fusion = Fusion()
    f.estimate(NOW, "track", 1.0, 0.5, [0.01, 0, 0, 0.005], 2, NOW, 1)
    f.status(f"{NOW - 1} recent {NOW - 1} 2", NOW, 1)
    assert not f.snapshot()
    f.status(f"{NOW} recent {NOW} 2", NOW, 3)
    assert f.snapshot()["losses"] == [1, 0]
    assert not supported(f.snapshot(), NOW + 110_000_000)
    f.status(f"{NOW + 1} lost 0 0", NOW + 2, 4)
    assert not supported(f.snapshot(), NOW + 3)
    f.status(f"{NOW} recent {NOW} 1", NOW, 3)
    with pytest.raises(ValueError, match="Conflicting"):
        supported(f.snapshot(), NOW)
    invalid: list[Row] = [
        {"velocity_mps": float("nan")},
        {"covariance": [0.01, 0.1, 0.1, 0.01]},
        {"cameras": 0},
        {"observed_ns": NOW + 1},
    ]
    for bad in invalid:
        with pytest.raises(ValueError):
            supported({**optical(NOW), **bad}, NOW)


def test_decisions(tmp_path: Path) -> None:
    a: Regulator = Regulator(0.5)
    with pytest.raises(ValueError, match="survey"):
        source: Path = tmp_path / "bad"
        source.write_bytes(b"unknown")
        a.prepare(source)
    a.prepare(MAP)

    def offer(x: Row, t: int, confirmed: int = NOW - NS) -> Row:
        return a.update(x, t, t + NS, 86, confirmed, 4.0, 12.0, t, 0.5)

    first: Row = offer(optical(NOW, 9.89), NOW)
    assert first["history_s"] == pytest.approx(0.010)
    assert first["query_to_application_s"] == pytest.approx(0.063)
    assert first["application_age_s"] == pytest.approx(0.093)
    assert first["delay_s"] == pytest.approx(0.053)
    assert first["valid"] and 86 < first["proposed"] <= 93
    assert "Hallway" in drive_status({"regulation": first, "phase": "run"})
    assert not offer(optical(NOW, 9.89), NOW + 1)["valid"]
    second: Row = offer(optical(NOW + 80_000_000, 0.01), NOW + 80_000_000, 0)
    assert second["rear_m"] > 9.9 and second["state"] == "confirming"
    assert not offer({}, NOW + 350_000_000)["valid"]
    with pytest.raises(ValueError, match="Lost fused"):
        offer({}, NOW + NS)
    with pytest.raises(ValueError, match="switch"):
        a.prepare(MAP)


def cycle(d: Operation, t: int, rows: list[Row], **extra: object) -> Row:
    pwm: int = d.route[d.index]
    s: Row = {
        "phase": "run",
        "index": d.index,
        "pwm": pwm,
        "programmed": pwm,
        "confirmed_ns": d.enter,
        "volts": pwm * 11.91 / 255,
        "supply_v": 12.1,
        "timer": [t // NS, t % NS // 1000],
        "fault": "",
        "estop": False,
        "inputs": rows,
        "observer": True,
        "view": rows[-1] if rows else frame(t),
        "camera_progress_ns": t,
        "fused": optical(t),
        **extra,
    }
    return d.step(s, t, t + NS)


def test_owner(installation: Path) -> None:
    q: Row = route(installation)
    d: Operation = Operation(q)
    assert d.regulator
    d.regulator.prepare(MAP)
    d.index = 2
    d.start = d.enter = d.progress = NOW - 3 * NS
    e: Row = cycle(d, NOW, [])
    assert e.get("requested") == 75
    plan: Row = preview(q, EQUIPMENT)
    assert not plan["issues"]
    assert plan["commands"][2]["pwm"] == 68
    a: Sequence = Sequence(plan, 1.0, index=2, issued=19.99, previous=19.95)
    evidence: Evidence = Evidence({}, target=68, confirmed=d.enter)
    msg: Row = {**e, "decision_ns": NOW, "action": "renew"}
    for invalid in (True, 62, 76, 103):
        with pytest.raises(ValueError):
            a.event(20.0, evidence, {**msg, "requested": invalid})
    with pytest.raises(ValueError):
        a.event(20.0, Evidence({}, target=68, confirmed=NOW - 10), msg)
    value = a.event(20.0, evidence, msg)
    assert value and value[0] == duty(75) and a.count() == 75
    evidence.request(75, NOW)
    assert plan["commands"][2]["pwm"] == 68
    assert json.dumps(q) == json.dumps(route(installation))
    with pytest.raises(ValueError, match="deadline"):
        a.event(20.3, evidence, msg)
    with pytest.raises(ValueError, match="renewal"):
        a.renew(20.27, 20.28, event=msg)
    assert "withdraw" in cycle(d, NOW + NS, [], estop=True)
    assert "withdraw" in cycle_at_loss(q)


def cycle_at_loss(q: Row) -> Row:
    d: Operation = Operation(q)
    d.start = d.enter = d.progress = NOW - NS
    d.index = 2
    return cycle(d, NOW, [], fused={})


def test_goal_and_park(installation: Path) -> None:
    d: Operation = Operation(route(installation, seconds=3))
    d.index = 2
    d.start = d.enter = d.progress = NOW - 3 * NS
    assert cycle(d, NOW, [])["requested"] == 0 and d.coasting
    for park in (False, True):
        d = Operation(route(installation, laps=1))
        d.index = 2
        d.start = d.enter = d.progress = NS
        d.anchor = {"bounds_ns": [NS, NS], "ns": NS}
        hit: Row = cycle(
            d,
            NOW,
            [frame(NOW - 150_000_000, 68), frame(NOW - 80_000_000, 25)],
            return_requested=park,
        )
        assert hit["lap"]["number"] == 1
        assert hit["requested"] == (63 if park else 0)
        assert d.coasting != park


def test_assembly_and_trial(installation: Path) -> None:
    cfg: Row = production.configuration()
    assert cfg == production.configuration(production.ASSEMBLY)
    assert cfg["motors"] == ["01"] and len(cfg["components"]) == 8
    with pytest.raises(ValueError, match="unavailable"):
        production.configuration("motors/02")
    doc: Row = json.loads(
        (Path(production.__file__).with_name("yellow-m01.json")).read_bytes()
    )
    production.validate(doc)
    with pytest.raises(ValueError, match="Unreviewed"):
        production.validate(signed({**doc, "id": "changed"}))
    for part in doc["components"]:
        invalid: Row = {**part, "data": {}}
        with pytest.raises(ValueError):
            production.validate(
                signed(
                    {
                        **doc,
                        "components": [
                            invalid if r == part else r for r in doc["components"]
                        ],
                    }
                )
            )
    a: str = cruise.digest(route(installation))
    key = cruise.select(
        installation, None, None, None, None, speed=0.5, commissioning=True
    )
    assert key == "drive-v1-500-0-0-trial"
    pilot = cruise.itinerary(installation, key)
    assert pilot["drive"]["trial"] and not pilot["drive"]["commissioned"]
    assert pilot["seconds"] == 340
    assert cruise.digest(pilot) != a
    with pytest.raises(ValueError, match="trial session"):
        cruise.itinerary(installation, "drive-v1-450-340-0-trial")
    with pytest.raises(ValueError, match="pilot"):
        cruise.select(installation, None, 5.0, None, None, commissioning=True)
    with pytest.raises(ValueError):
        cruise.itinerary(installation, key + "-trial")


def test_no_direct_trial(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(
        sys,
        "argv",
        ["train", "drive", "--attended", "--speed", "0.5", "--commissioning"],
    )
    with pytest.raises(SystemExit, match="recorder"):
        attend.main()


@pytest.mark.parametrize("moving", [True, False])
def test_trial_departure(installation: Path, moving: bool) -> None:
    from oasis_control.train.departure import Direct

    from .test_global_program import sample
    from .test_trajectory import tick

    route(installation)
    op = Operation(cruise.itinerary(installation, "drive-v1-450-15-0-trial"))
    direct = Direct()
    for i in range(11):
        t = NS + i * 100_000_000
        event = tick(op, t, **sample(direct, t, 0.92))
    assert "global_origin" in event and op.index == 1
    for j in range(1, 11):
        at = t + j * 100_000_000
        event = tick(
            op,
            at,
            confirmed_ns=t + 1,
            **sample(
                direct,
                at,
                0.92 + (0.03 * j if moving else 0),
                speed=0.3 if moving else 0,
            ),
        )
        if "motion" in event or "withdraw" in event:
            break
    if moving:
        assert op.index == 2 and event["travel"]["measured"] and op.speed_progress
        assert (
            op.speed_progress.check(
                {"optical": {"observed_ns": at}, "rear_m": 1.4}, at + 1
            )
            == at
        )
        with pytest.raises(ValueError, match="progress"):
            op.speed_progress.check({"optical": {}}, at + 750_000_000)
    else:
        assert op.terminal and "withdraw" in event and op.index == 1


def test_first_partial_lap(installation: Path) -> None:
    from oasis_control.train.departure import Progress
    from oasis_control.train.regulation import CIRCUIT

    op = Operation(route(installation))
    op.speed_progress = Progress(CIRCUIT + 0.17, NOW)
    op.enter = op.departed_ns = NOW - 5 * NS
    leg: Row = {"kind": "cruise", "count": 1}
    assert not op.passage(NOW, 60, NOW, leg, {})
    assert not op.passage(NOW + 70_000_000, 20, NOW + 75_000_000, leg, {})
    assert op.event["crossing"]["partial"] and not op.laps and not op.first_partial()
    assert not op.passage(NOW + NS, 60, NOW + NS, leg, {})
    with pytest.raises(ValueError, match="early"):
        op.passage(NOW + NS + 70_000_000, 20, NOW + NS + 75_000_000, leg, {})
    op.anchor = None
    assert not op.first_partial()


def test_exact_publisher_identity(monkeypatch: pytest.MonkeyPatch) -> None:
    import time
    from unittest.mock import Mock

    from oasis_control.nodes.station_velocity import subscribe

    from .test_global_program import event

    join = Fusion()
    node = Mock()
    node.count_publishers.return_value = 1
    subscribe(node, join)
    now = time.time_ns()
    join.direct.until = now + 10 * NS
    node.create_timer.call_args.args[1]()
    exact = node.create_subscription.call_args.args[2]
    msg = b"serialized"
    monkeypatch.setattr(
        "oasis_control.nodes.station_velocity.deserialize_message",
        Mock(return_value=Mock(data=event(now, 2, 0.92))),
    )
    gid = {"implementation_identifier": "rmw_fastrtps_cpp", "data": b"a" * 16}
    exact(msg, {"publisher_gid": gid, "publication_sequence_number": 41})
    assert join.direct.snapshot(now)["publisher"] == (b"a" * 16).hex()
    assert join.direct.rows[(2, now)].sequence == 41
    exact(msg, {"publisher_gid": {**gid, "data": b"b" * 16}})
    assert join.direct.snapshot(now)["fault"] == "Changed optical publisher"


@pytest.mark.parametrize("stream", ["track", "status"])
@pytest.mark.parametrize("offset", [1, -10000001])
def test_receipt_before_control(stream: str, offset: int) -> None:
    """Unusable evidence must not renew support, even during PWM dwell."""
    controller: Regulator = Regulator(0.45)
    fix: Row = optical(NOW)
    fix[stream + "_receipt_ns"] = NOW + offset
    with pytest.raises(ValueError, match="receipt"):
        controller.update(fix, NOW, NOW, 68, NOW, 3.2, 12, NOW, 0.4)
    assert not controller.seen and controller.rear is None
