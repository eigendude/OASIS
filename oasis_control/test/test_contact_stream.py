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

from dataclasses import replace

from oasis_control.measurement.contact_stream import Contact
from oasis_control.measurement.contact_stream import ContactStream
from oasis_control.measurement.hypotheses import visible


def stream(native: bool = True) -> ContactStream:
    return ContactStream("station", "boot", "cal", 100, native=native)


def native() -> Contact:
    return Contact(
        "station",
        "boot",
        "cal",
        10,
        5,
        1,
        "native",
        11,
        12,
        "exact",
        "full",
        0.163,
        1e-7,
        0.003,
        None,
        None,
        8,
    )


def test_shared_exposure() -> None:
    n: Contact = native()
    d: Contact = replace(n, source="decoded", received_ns=14, s_m=0.164)
    s: ContactStream = stream()
    assert s.ingest(n) == "update"
    assert s.ingest(d) == "paired"
    assert len(s.history()) == 1
    assert (
        s.ingest(replace(n, revision=2, status="retract", received_ns=16)) == "withdraw"
    )
    assert s.ingest(replace(d, revision=2, received_ns=18)) == "paired"
    assert visible(s.history(), 18) == []
    assert visible(s.history(), 15)[0].position == n.s_m
    fallback: ContactStream = stream(False)
    assert fallback.ingest(n) == "paired"
    assert fallback.ingest(d) == "update"
    assert fallback.history()[0].position == d.s_m


def test_later_native_correction() -> None:
    s: ContactStream = stream()
    d: Contact = replace(native(), source="decoded", status="provisional")
    assert s.ingest(d) == "update"
    assert not visible(s.history(), 12, exact=True)
    assert s.ingest(replace(native(), received_ns=13)) == "update"
    assert len(visible(s.history(), 13)) == 1
    assert s.ingest(replace(native(), received_ns=17)) == "duplicate"
    assert s.ingest(replace(native(), received_ns=20, s_m=0.1)) == "withdraw"
    assert not visible(s.history(), 20)
    assert s.ingest(replace(native(), received_ns=21, revision=0)) == "obsolete"
    assert s.ingest(replace(native(), revision=2, received_ns=22)) == "update"


def test_identity_and_unknown_precision() -> None:
    s: ContactStream = stream()
    n: Contact = native()
    assert s.ingest(n) == "update"
    assert s.ingest(replace(n, exposure_ns=9)) == "identity"
    assert s.ingest(replace(n, sequence=4)) == "identity"
    assert s.ingest(replace(n, generation="new")) == "epoch"
    assert s.ingest(replace(n, calibration="other")) == "epoch"
    assert s.ingest(replace(n, received_ns=10)) == "timing"
    assert s.ingest(replace(n, revision=2, variance_m2=None)) == "withdraw"
    assert s.ingest(replace(n, received_ns=111)) == "late"
    assert (
        s.ingest(
            replace(
                n,
                exposure_ns=130,
                sequence=8,
                sensor_ns=100,
                done_ns=135,
                received_ns=136,
            )
        )
        == "update"
    )
    assert len(s.history()) == 1


def test_wire_revision_and_gaps() -> None:
    s: ContactStream = stream()
    n: Contact = replace(native(), digest="a" * 64)
    assert s.ingest(replace(n, revision=2)) == "parent"
    assert s.ingest(n) == "update"
    assert s.ingest(replace(n, revision=2, parent="b" * 64)) == "parent"
    assert (
        s.ingest(replace(n, revision=2, parent=n.digest, digest="b" * 64)) == "update"
    )
    assert len(s.segment()) == 1
    for seq, contiguous, count in [(6, True, 2), (8, True, 1), (9, False, 1)]:
        more: Contact = replace(
            n,
            exposure_ns=seq * 10,
            sensor_ns=seq * 9,
            sequence=seq,
            done_ns=seq * 10 + 1,
            received_ns=seq * 10 + 2,
            continuous=contiguous,
        )
        assert s.ingest(more) == "update"
        assert len(s.segment()) == count
    assert len(visible(s.history(), 99)) == 4
