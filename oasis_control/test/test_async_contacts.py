# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0


"""Checks for independent capture identity and common uncertainty."""

from dataclasses import replace

import numpy as np
import pytest

from oasis_control.measurement.async_contacts import Contact
from oasis_control.measurement.async_contacts import Exposure
from oasis_control.measurement.async_contacts import Likelihood
from oasis_control.measurement.async_contacts import assemble


NS: int = 1798512305279026187
EX: Exposure = Exposure("color", "a", 1, NS + 1, NS, NS, 0, 0, 0, 0, 0.008, 0.002)
ROW: Contact = Contact(EX, 0.14, 1e-6, 0.1)


def test_clock_mapping() -> None:
    assert EX.center(NS) == 1e-9
    shift: Exposure = replace(
        EX,
        stamp_ns=NS + 2000000000,
        mapped_ns=NS - 3000000,
        drift=2e-5,
        center_s=0.004,
        rows=-20,
        line_s=1e-5,
    )
    assert shift.center(NS) == pytest.approx(2.00084)
    with pytest.raises(ValueError):
        replace(EX, width_s=0)
    with pytest.raises(ValueError):
        replace(EX, jitter_s=float("nan"))


def test_signed_common_loadings() -> None:
    e: Exposure = replace(
        EX,
        stamp_ns=NS + 2000000000,
        rows=-10,
        clock=(("oscillator", 0.003),),
        rate=(("oscillator", -0.001),),
        readout=(("line", 0.00001),),
    )
    c: Contact = replace(ROW, exposure=e, geometry=(("datum", 0.002),))
    d: Contact = replace(c, exposure=replace(e, channel="depth"), velocity_m_s=-0.1)
    q: Likelihood = assemble([c, d], NS)
    assert q.names == ("datum", "line", "oscillator")
    np.testing.assert_allclose(q.loading_m[0], [0.002, -1e-5, 1e-4])
    np.testing.assert_allclose(q.independent_m2, 1.04e-6)
    assert q.covariance()[0, 1] == pytest.approx(4e-6 - 1e-8 - 1e-10)


def test_shared_datum_persists() -> None:
    rows: list[Contact] = [
        replace(
            ROW,
            exposure=replace(EX, sequence=i, stamp_ns=NS + i),
            geometry=(("survey", 0.003),),
        )
        for i in range(30)
    ]
    q: Likelihood = assemble(rows, NS)
    assert q.covariance().mean() == pytest.approx(0.003**2 + 1.04e-6 / 30)
    np.testing.assert_allclose(assemble([ROW], NS).covariance(), [[1.04e-6]])


def test_reuse_and_invalid_data() -> None:
    for other in (EX, replace(EX, sequence=33), replace(EX, stamp_ns=NS + 10)):
        with pytest.raises(ValueError):
            assemble([ROW, replace(ROW, exposure=other)], NS)
    with pytest.raises(ValueError):
        assemble([replace(ROW, variance_m2=0)], NS)
    with pytest.raises(ValueError):
        assemble([replace(ROW, geometry=(("", 1.0),))], NS)
    with pytest.raises(ValueError):
        assemble([], NS)
