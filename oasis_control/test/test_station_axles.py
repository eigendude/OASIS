# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Stationary proposals must remain unambiguous, including clear-track lookalikes."""

import pytest

from oasis_control.measurement.station_axles import Axles
from oasis_control.measurement.station_axles import pair


@pytest.mark.parametrize(
    "wheels",
    [
        (),
        (120,),
        (120, 162),
        (112, 160),
        (124, 172),
        (128, 176),
        (120, 168, 167),
        (120, 121, 168),
        (120, 168, float("nan")),
        (120, 171, 169),
        (120, 164),
        (122, 173),
    ],
)
def test_no_match(wheels: tuple[float, ...]) -> None:
    assert pair(wheels, 120, 48) is None


def test_joint_evidence() -> None:
    assert pair((256, 166, 208), 208, 48) == Axles(208, 256, 208)
    assert pair((120, 168), None, 48) is None
    assert pair((120, 168), 120, float("nan")) is None
