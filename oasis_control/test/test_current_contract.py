# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Verify the Motor 01 comparison in sensor counts."""

import pytest

from oasis_control.train.drive_profile import PROFILE
from oasis_control.train.protection import ElectricalWindow
from oasis_control.train.protection import check_branch
from oasis_control.train.protection import meter_values


@pytest.mark.parametrize("channel", [0, 1, 4, 5])
def test_first_trip(channel: int) -> None:
    lsb: float = 35.7 / 65536
    check_branch(channel, (1.0, 321 * lsb, 0.0, True), PROFILE["stops"])
    with pytest.raises(ValueError):
        check_branch(channel, (1.0, 322 * lsb, 0.0, True), PROFILE["stops"])
    assert PROFILE["stops"]["branch_a"] == PROFILE["policy"]["sum_a"] == 0.175


def test_aggregate_crossing() -> None:
    """A sum of 4818 counts in 15 pairs is below the limit, 4819 is above."""
    lsb: float = 35.7 / 65536
    window: ElectricalWindow = ElectricalWindow(PROFILE["policy"])
    for n in range(15):
        amps: int = 161 if n < 3 else 160
        window.observe(n + 1, [0, 0, amps * lsb, 161 * lsb, 0, 0])
    with pytest.raises(ValueError, match="Sustained current"):
        window.observe(16, [0, 0, 162 * lsb, 161 * lsb, 0, 0])


def test_reject_unversioned_or_wrong_units() -> None:
    for tag in (None, "unknown"):
        with pytest.raises(ValueError, match="IRMS"):
            ElectricalWindow(dict(PROFILE["policy"], irms=tag))
        with pytest.raises(ValueError, match="IRMS"):
            check_branch(0, (0, 0, 0, True), dict(PROFILE["stops"], irms=tag))
        with pytest.raises(ValueError, match="IRMS"):
            meter_values({"values": [0] * 6, "irms": tag})
    with pytest.raises(ValueError, match="IRMS"):
        ElectricalWindow(dict(PROFILE["policy"], sum_a=0.350))
    with pytest.raises(ValueError, match="IRMS"):
        check_branch(0, (0, 0, 0, True), dict(PROFILE["stops"], branch_a=0.350))
