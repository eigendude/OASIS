################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""No hardware adapter. Inject a qualified dummy installation only in tests."""

from collections.abc import Callable
from dataclasses import replace
from typing import Any

import pytest

from oasis_control.traction import maintenance as m


def identity(work: m.Work = m.Work.REBOOT) -> m.Change:
    return m.Change(work, "1" * 64, "2" * 64, "3" * 64)


class Fixture:
    """Independent device and scripted observations on a simulated clock."""

    def __init__(self) -> None:
        self.time: int = 0
        self.actions: list[m.Action] = []
        self.nonces: set[str] = set()
        self.tx: str = ""
        self.before: int = 0
        self.started: int = 0
        self.done: int = 0
        self.stop: bool = False
        self.valid: bool = True
        self.inject: Callable[[m.Proof], m.Proof] = lambda p: p
        self.observe: Callable[[m.Station], m.Station | None] = lambda s: s
        self.job: m.Maintenance = m.Maintenance(self, lambda: self.time, self.tick)

    def tick(self) -> None:
        self.time += 25_000_000

    def exchange(self, action: m.Action, transaction: str, challenge: str) -> m.Proof:
        assert transaction and transaction == (self.tx or transaction)
        self.tx = transaction
        assert challenge not in self.nonces
        self.nonces.add(challenge)
        self.actions.append(action)
        return self.inject(
            m.Proof(
                challenge,
                transaction,
                identity().assembly,
                "independent",
                len(self.actions),
                action is not m.Action.IDLE,
                first_open=True,
                second_open=True,
                gated_low=True,
                bridge_quiet=True,
                station_quiet=True,
                far_quiet=True,
                healthy=True,
                fault=False,
                estop=self.stop,
            )
        )

    def inspect(self) -> m.Station | None:
        base: m.Station = m.Station(
            self.time,
            identity().after if self.started else identity().before,
            "new" if self.started else "old",
            "fresh" if self.started else "spent",
            True,
            True,
            True,
            self.stop,
        )
        return self.observe(base)

    def quiesce(self, transaction: str) -> None:
        assert self.actions == [m.Action.HOLD] and transaction == self.tx
        self.before += 1

    def start(self, change: m.Change, transaction: str) -> None:
        assert not self.started and self.before == 1 and transaction == self.tx
        assert self.time >= m.ISOLATION_NS and m.Action.IDLE not in self.actions
        self.started = self.time

    def finished(self, transaction: str) -> bool:
        assert self.started and transaction == self.tx
        if self.time - self.started >= 125_000_000:
            self.done = self.time
            return True
        return False

    def verified(self, change: m.Change, transaction: str) -> bool:
        assert transaction == self.tx and self.done
        return self.valid


@pytest.fixture
def rig(monkeypatch: pytest.MonkeyPatch) -> Fixture:
    monkeypatch.setattr(m, "QUALIFIED", frozenset(map(identity, m.Work)))
    return Fixture()


@pytest.mark.parametrize("work", list(m.Work))
def test_unqualified_production_never_touches_hardware(work: m.Work) -> None:
    box: Fixture = Fixture()
    with pytest.raises(m.Blocked, match="No qualified"):
        box.job.run(identity(work))
    assert not box.actions and not box.started


@pytest.mark.parametrize("work", list(m.Work))
def test_exact_change_only_once(rig: Fixture, work: m.Work) -> None:
    change: m.Change = identity(work)
    with pytest.raises(m.Blocked):
        rig.job.run(replace(change, after="a" * 64))
    assert not rig.actions
    receipt: m.Receipt = rig.job.run(change)
    assert receipt == m.Receipt(rig.tx, work, len(rig.actions), False, True)
    assert rig.time - rig.done >= m.RESTORE_NS
    assert rig.actions[-1] is m.Action.IDLE and rig.actions.count(m.Action.IDLE) == 1
    with pytest.raises(m.Blocked, match="Spent"):
        rig.job.run(change)


@pytest.mark.parametrize("when", ["initial", "during", "restore"])
def test_stop_survives_maintenance(rig: Fixture, when: str) -> None:
    def trip(p: m.Proof) -> m.Proof:
        if when == "initial" or (when == "during" and rig.started) or rig.done:
            rig.stop = True
        return replace(p, estop=rig.stop)

    rig.inject = trip
    receipt: m.Receipt = rig.job.run(identity())
    assert receipt.estop and not receipt.idle and m.Action.IDLE not in rig.actions


@pytest.mark.parametrize("during", ["before", "work", "restore"])
@pytest.mark.parametrize(
    "field",
    [
        "transaction",
        "challenge",
        "boot",
        "assembly",
        "sequence",
        "maintenance",
        "first_open",
        "second_open",
        "gated_low",
        "bridge_quiet",
        "station_quiet",
        "far_quiet",
        "healthy",
        "fault",
        "estop",
        "delay",
        "lost",
    ],
)
def test_evidence_failure(rig: Fixture, field: str, during: str) -> None:
    def invalidate(p: m.Proof) -> m.Proof:
        if (
            p.sequence < 3
            or (during == "work" and not rig.started)
            or (during == "restore" and not rig.done)
        ):
            return p
        if field == "lost":
            raise ConnectionError
        if field == "delay":
            rig.time += m.GAP_NS
            return p
        if field == "estop":
            return replace(p, estop=False)
        if field == "sequence":
            return replace(p, sequence=p.sequence - 1)
        if field in ("transaction", "challenge", "boot", "assembly"):
            value: Any = "other"
        else:
            value = field == "fault"
        return replace(p, **{field: value})

    rig.stop = field == "estop"
    rig.inject = invalidate
    with pytest.raises((m.Blocked, ConnectionError)):
        rig.job.run(identity())
    assert rig.actions[-1] is m.Action.HOLD and m.Action.IDLE not in rig.actions
    assert bool(rig.started) == (during != "before")


@pytest.mark.parametrize(
    "field",
    [
        "healthy",
        "neutral",
        "passive",
        "boot",
        "epoch",
        "manifest",
        "future",
        "frozen",
        "missing",
        "result",
    ],
)
def test_restore_requires_fresh_installation(
    rig: Fixture, field: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(m, "BUDGET_NS", 5_000_000_000)

    def alter(s: m.Station) -> m.Station | None:
        if not rig.started:
            return s
        if field == "missing":
            return None
        if field == "future":
            return replace(s, observed=rig.time + 1)
        if field == "frozen":
            return replace(s, observed=rig.done)
        if field == "result":
            return s
        if field in ("boot", "epoch", "manifest"):
            value: Any = "spent" if field == "epoch" else "old"
        else:
            value = False
        return replace(s, **{field: value})

    rig.observe = alter
    rig.valid = field != "result"
    with pytest.raises(m.Blocked):
        rig.job.run(identity())
    assert (
        rig.done
        and rig.actions[-1] is m.Action.HOLD
        and m.Action.IDLE not in rig.actions
    )


@pytest.mark.parametrize("fault", ["lost", "trip", "still_held"])
def test_no_retry_after_ambiguous_ack(rig: Fixture, fault: str) -> None:
    def uncertainty(p: m.Proof) -> m.Proof:
        if p.maintenance:
            return p
        if fault == "lost":
            raise ConnectionError
        return replace(p, maintenance=fault == "still_held", estop=fault == "trip")

    rig.inject = uncertainty
    with pytest.raises((m.Blocked, ConnectionError)):
        rig.job.run(identity())
    with pytest.raises(m.Blocked, match="Spent"):
        rig.job.run(identity())
    assert rig.actions[-2:] == [m.Action.IDLE, m.Action.HOLD]


def test_gap_restarts_continuous_dwell(rig: Fixture) -> None:
    def pause(s: m.Station) -> m.Station | None:
        if rig.done and 1_000_000_000 < s.observed - rig.done < 1_300_000_000:
            return None
        return s

    rig.observe = pause
    assert rig.job.run(identity()).idle
    assert rig.time - rig.done >= 1_300_000_000 + m.RESTORE_NS


def test_invalid_assembly() -> None:
    with pytest.raises(ValueError):
        replace(identity(), assembly="unknown")


def test_replayed_station_data_before_work(
    rig: Fixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(m, "BUDGET_NS", 2 * m.ISOLATION_NS)
    rig.observe = lambda s: replace(s, observed=0)
    with pytest.raises(m.Blocked):
        rig.job.run(identity())
    assert not rig.started and m.Action.IDLE not in rig.actions


def test_missing_job_ack(rig: Fixture, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(rig, "finished", lambda tx: "success")
    with pytest.raises(m.Blocked, match="job"):
        rig.job.run(identity())
    assert rig.started and rig.actions[-1] is m.Action.HOLD
