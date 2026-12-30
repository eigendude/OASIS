# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Synthetic observer datagrams exercise the full commissioned contract."""
from __future__ import annotations

import json
import struct
from dataclasses import replace
from typing import Any

import pytest

from oasis_control.measurement.feeder import IRMS
from oasis_control.train.feeder_assessment import ACTIVE_W
from oasis_control.train.feeder_assessment import NS
from oasis_control.train.feeder_assessment import SIGNED_A
from oasis_control.train.feeder_assessment import Sample
from oasis_control.train.feeder_assessment import assess
from oasis_control.train.feeder_epoch import COMMISSIONED
from oasis_control.train.feeder_epoch import CommissionedEpoch
from oasis_control.train.feeder_exposure import consistent
from oasis_control.train.feeder_exposure import summarize
from oasis_control.train.feeder_residual import Budget
from oasis_control.train.feeder_residual import Evidence
from oasis_control.train.feeder_residual import OpenWitness
from oasis_control.train.feeder_residual import Residuals
from oasis_control.train.feeder_residual import bounds
from oasis_control.train.feeder_tape import capture
from oasis_control.train.feeder_tape import comparison
from oasis_control.train.feeder_tape import lease
from oasis_control.train.feeder_tape import metadata
from oasis_control.train.feeder_tape import playback
from oasis_control.train.feeder_tape import reconstruct
from oasis_control.train.feeder_trace import AUDIT
from oasis_control.train.feeder_trace import HEADER
from oasis_control.train.feeder_trace import STARTUP
from oasis_control.train.feeder_trace import TRANSFER
from oasis_control.train.feeder_trace import Packet
from oasis_control.train.feeder_trace import inventory
from oasis_control.train.reachability import Interval
from oasis_drivers.hardware.station_meter import BANKS
from oasis_drivers.hardware.station_meter import verified_scan


EPOCH: CommissionedEpoch = CommissionedEpoch(
    "boot", 10 * NS, "power", "owner", ("a", "b"), (4, 9), COMMISSIONED
)
W: OpenWitness = OpenWitness(
    "a" * 64, EPOCH, 1, 31 * NS + 1, (True, True), True, True, True, True, True, True
)
B: Budget = Budget(
    "c" * 64,
    NS,
    50_000_000,
    1000,
    Interval(290, 304),
    Interval(3, 4),
    0.001,
    0.001,
    0.001,
    0.01,
)
MS: int = 1_000_000


def evidence(j: int, skip: bool = False, code: int | None = None) -> Evidence:
    seq: int = j + 1
    t: int = NS + j * NS // 30 + MS

    def packet(i: int) -> Packet:
        x: int = t + i * MS
        b: int = t + (2 + i) * MS
        c: int = ((j // 30) % 5 - 2) + (-8 if i == 0 else 6) + (15 if j % 2 else -15)
        iv: int = (((code if code is not None else c) & 65535) << 16) | 65535
        h: bytes = HEADER.pack(
            4,
            seq * 2 + i,
            t + 10 * NS,
            BANKS[i][0],
            10 * NS,
            seq,
            min(seq, 3),
            verified_scan(seq),
            1,
            1,
            EPOCH.adapters[i],
            112,
            96,
            b,
            b + 10 * NS,
            b + 10,
            int(skip),
            0 if skip else iv,
            0,
            5,
            30,
            2000000,
            8200,
            b + 11,
        )

        def read(a: int, u: int) -> bytes:
            rms: int = ((46 + j % 2) << 16) | 33
            w: int = {48: 0, 32: rms, 33: 131071 if i else 0, 45: 16}.get(a, 0)
            if a < 32:
                w = BANKS[i][2 + (a & 15) - 11]
            return TRANSFER.pack(a, w, u, u + 1, 1)

        startup: bytes = b"".join(read(a, 10 + k * 10) for k, a in enumerate(STARTUP))
        body: bytes = b"".join(
            read(a, x + 10 * k) for k, a in enumerate((AUDIT[j % 11], 32, 33, 32, 45))
        )
        return Packet(h + startup + body, b + 20)

    return Evidence(
        EPOCH, (packet(0), packet(1)), "b" * 64, True, (294, 293), (3.3, 3.3)
    )


TAPE: tuple[Evidence, ...] = tuple(evidence(i) for i in range(900))


def fit() -> Residuals:
    return Residuals(TAPE, W, NS, W.after_ns, B)


def test_bounded_residual_and_journal() -> None:
    assert inventory() == COMMISSIONED
    assert struct.unpack("<3Q", lease(42)) == (4, 1, 42)
    f: Residuals = fit()
    e: Evidence = playback(capture(evidence(900, code=30)))
    assert e == evidence(900, code=30)
    assert json.loads(metadata(f))["identity"] == f.identity
    a, b = f.observe(e, 31 * NS + 6 * MS)
    assert a.instant_a == pytest.approx(38 * SIGNED_A)
    assert b.instant_a == pytest.approx(24 * SIGNED_A)
    assert a.rms_a and a.rms_a.lo < a.sample.rms < a.rms_a.hi
    assert b.active_w and b.active_w.lo < -ACTIVE_W and b.active_w.hi > 0
    assert b.sample.power == 131071
    x, y = e.pair()
    owner: dict[str, Any] = {
        "ns": x.stamp_ns,
        "irms": IRMS,
        "epoch_ns": EPOCH.reader_ns,
        "sequence": 901,
        "kind": "raw",
        "verified_scan": verified_scan(901),
        "quality": "ok",
        "pub_ns": [x.stamp_ns + 1] * 2,
        "values": [
            a.sample.volts,
            b.sample.volts,
            a.sample.rms,
            b.sample.rms,
            0,
            -ACTIVE_W,
        ],
    }
    joined: dict[str, Any] = json.loads(
        comparison(e, (a, b), f.record, owner, 31 * NS + MS * 4, 31 * NS + MS * 5)
    )
    assert joined["owner"] == owner and joined["authority"] is False
    assert joined["filter_sequences"] == [[899, 900, 901]] * 2
    with pytest.raises(ValueError):
        comparison(e, (a, b), f.record, dict(owner, epoch_ns=1), 4, 5)
    row: dict[str, Any] = {
        "contract": 3,
        "header": {
            "frame_id": "power_meter_0",
            "stamp": {"sec": x.stamp_ns // NS, "nanosec": x.stamp_ns % NS},
        },
        "mux_channel": 1,
        "range_amperes": 30,
        "bank": BANKS[0][2:],
        "epoch_ns": EPOCH.reader_ns,
        "sequence": 901,
        "verified_scan": verified_scan(901),
        "words_present": True,
        "filtered": False,
        "filter_length": 3,
        "filter_count": 1,
        "active_power_word": 0,
        "voltage_current_word": a.sample.after,
        "fault_word": 16,
        "overcurrent": False,
        "status": 0,
        "current": a.sample.rms,
        "voltage": a.sample.volts,
        "power": 0.0,
    }
    x.match(row, False)
    with pytest.raises(ValueError):
        x.match(dict(row, current=a.sample.rms * 2), False)
    with pytest.raises(ValueError):
        y.match(row, False)
    omitted = f.observe(evidence(901, True), 31 * NS + 42 * MS)[0]
    assert omitted.status == "missing" and omitted.instant_a is None and omitted.rms_a
    clipped = f.observe(evidence(902, code=32767), 31 * NS + 75 * MS)[0]
    assert clipped.status == "out of range" and clipped.rms_a
    z = summarize((a, omitted, clipped), 55 * MS)
    assert z.shared_a == a.shared_a and z.mean_a == a.instant_a
    assert (
        z.energy_s == pytest.approx(2 / 30) and z.corrected_j and z.corrected_j.lo < 0
    )
    assert z.corrected_a2s and z.corrected_a2s.hi > z.corrected_a2s.lo
    assert summarize((a, clipped), 100 * MS).corrected_j is None
    for bad in ((a, a), (a, b), (a, replace(omitted, calibration="other"))):
        with pytest.raises(ValueError):
            summarize(bad, 55 * MS)


def test_open_evidence_and_screen() -> None:
    for w in (
        replace(W, feeds_disconnected=(True, False)),
        replace(W, motor_isolated=False),
        replace(W, stop_latched=False),
        replace(W, idle_owner=False),
        replace(W, fixture_open=False),
        replace(W, alternate_sources_excluded=False),
        replace(W, stored_energy_excluded=False),
        replace(W, before_ns=NS),
        replace(W, after_ns=31 * NS),
        replace(W, source=""),
    ):
        with pytest.raises(ValueError):
            Residuals(TAPE, w, NS, W.after_ns, B)
    samples: tuple[Sample, ...] = tuple(e.pair()[0].sample for e in TAPE)
    result = assess(samples, NS)
    assert not result.rejected and result.noise_rms_a and 0 < result.effective_n <= 900
    assert [b.seconds for b in result.blocks] == [1, 3, 5, 10]
    for broken in (
        samples[4:],
        samples[:-4],
        samples[:9] + samples[10:],
        samples[:9] + samples[8:],
        tuple(replace(s, iv=None) if i % 3 == 0 else s for i, s in enumerate(samples)),
        tuple(
            replace(s, iv=None) if 110 <= i <= 113 else s for i, s in enumerate(samples)
        ),
    ):
        with pytest.raises(ValueError):
            assess(broken, NS)
    constant: tuple[Sample, ...] = tuple(replace(s, iv=0) for s in samples)
    assert "constant bins" in assess(constant, NS).rejected
    assert "degenerate" in assess(samples[:1] + constant[1:], NS).rejected
    broken_row: Evidence = evidence(0, code=2000)
    bad: Evidence = replace(
        TAPE[0], packets=(broken_row.packets[0], TAPE[0].packets[1])
    )
    f: Residuals = Residuals((bad, *TAPE[1:]), W, NS, W.after_ns, B)
    assert "clipped" in f.record.fits[0].rejected
    a, b = f.observe(evidence(900), 31 * NS + 6 * MS)
    assert a.status == "rejected" and a.instant_a is None and b.instant_a is not None
    assert bounds(replace(samples[0], before=1), 0.01, 0.002)[1] is None


def test_terminal_epoch_loss_and_age() -> None:
    e: Evidence = evidence(900)
    for row in (
        replace(e, continuous=False),
        replace(e, temperature_k=(295, 400)),
        replace(e, supply_v=(0, 3.3)),
        replace(e, epoch=replace(EPOCH, boot="next")),
        replace(e, epoch=replace(EPOCH, power="unknown reset")),
        replace(e, epoch=replace(EPOCH, boards=("a", "c"))),
        replace(e, epoch=replace(EPOCH, adapters=(9, 4))),
        evidence(901),
    ):
        f: Residuals = fit()
        with pytest.raises(ValueError):
            f.observe(row, 31 * NS + 42 * MS)
        with pytest.raises(ValueError):
            f.observe(e, 31 * NS + 43 * MS)
    with pytest.raises(ValueError, match="expired"):
        Residuals(TAPE, W, NS, W.after_ns, replace(B, lifetime_ns=MS)).observe(
            e, 31 * NS + 6 * MS
        )
    late: Residuals = Residuals(TAPE, W, NS, 31 * NS + 10 * MS, B, (e,))
    late.observe(evidence(901), 31 * NS + 40 * MS)
    with pytest.raises(ValueError):
        late.observe(evidence(901), 31 * NS + 41 * MS)
    old = fit().record
    new = replace(
        old,
        witness=replace(W, source="f" * 64),
        fits=(
            replace(old.fits[0], start_ns=32 * NS),
            replace(old.fits[1], start_ns=32 * NS),
        ),
    )
    assert new.identity != old.identity
    assert not consistent(old, old, 1, 0, 2, 0.001)
    assert consistent(old, new, 1, 0, 2, 0.001)
    with pytest.raises(ValueError):
        consistent(old, new, 1, 1, 2, 0.001)


def test_untrusted_packets() -> None:
    p: Packet = TAPE[0].packets[0]
    for index, value in (
        (0, 3),
        (4, 1),
        (7, 1),
        (8, 0),
        (10, 9),
        (12, 0),
        (16, 2),
        (18, 3),
        (24 + 1, 1),
        (24 + 6, 0x23E01F),
        (24 + 6, 0x423E021),
        (24 + 31, 0),
        (24 + 12 * 5 + 1, 1),
        (24 + 13 * 5 + 1, 0),
        (24 + 16 * 5 + 1, 20),
        (24 + 16 * 5 + 4, 0),
    ):
        data: bytearray = bytearray(p.wire)
        struct.pack_into("<Q", data, index * 8, value)
        changed: Packet = replace(p, wire=bytes(data))
        with pytest.raises(ValueError):
            changed.decode(EPOCH)
    with pytest.raises(ValueError):
        playback(capture(TAPE[0]).replace('"boot":"boot"', '"boot":"other"'))


def test_archived_calibration_and_distinct_support() -> None:
    f: Residuals = fit()
    lines: tuple[str, ...] = tuple(map(capture, TAPE))
    assert reconstruct(lines, metadata(f), W, B).identity == f.identity
    with pytest.raises(ValueError):
        reconstruct(lines[1:], metadata(f), W, B)
    with pytest.raises(ValueError):
        reconstruct(lines, metadata(f), W, replace(B, drift_a=0.002))
    missing: tuple[Evidence, ...] = tuple(
        replace(e, packets=(evidence(j, True).packets[0], e.packets[1])) if j < 5 else e
        for j, e in enumerate(TAPE)
    )
    partial: Residuals = Residuals(missing, W, NS, W.after_ns, B)
    a, b = partial.observe(evidence(900), 31 * NS + 6 * MS)
    assert a.status == "unsupported" and b.status == "point"
    assert bounds(replace(a.sample, power=34), 0, 0.001)[1] is None
    assert partial.record.covariance_a2 is None
