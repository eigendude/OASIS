# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Single assimilation across paired paths."""
from dataclasses import replace

import pytest

from oasis_control.train.optical_arrival import Observation
from oasis_control.train.optical_arrival import innovations
from oasis_control.train.predictive_return import Fix


D = "a" * 64
Y = Observation(
    "native", 1, 700, 3, D, "site", 10, 12, 13, 14, 16, 20, 0.150, 0.0002, "observed"
)
H = replace(
    Y,
    path="decoded",
    buffer_ns=None,
    start_ns=None,
    done_ns=None,
    consumed_ns=25,
    position_m=0.151,
)


def fixes(*rows: Observation, at: int = 25) -> tuple[Fix, ...]:
    return innovations(
        rows,
        generation=1,
        calibration=D,
        registration="site",
        through_ns=9,
        decision_ns=at,
    )


def test_both() -> None:
    assert not fixes(H, Y, at=19)
    assert fixes(H, Y, at=20) == fixes(H, Y) == (Y.fix(),)
    assert fixes(replace(Y, quality="ambiguous"), H) == (H.fix(),)
    assert not innovations(
        (H,),
        generation=1,
        calibration=D,
        registration="site",
        through_ns=18,
        decision_ns=25,
        assimilated=frozenset({Y.key}),
    )
    with pytest.raises(ValueError):
        fixes(Y, replace(H, exposure_ns=11))
    with pytest.raises(ValueError):
        fixes(Y, replace(H, sensor_ns=800))


@pytest.mark.parametrize(
    "bad",
    [
        replace(Y, done_ns=None),
        replace(Y, generation=2),
        replace(Y, calibration="b" * 64),
        replace(Y, registration="other"),
        replace(Y, consumed_ns=15),
        replace(Y, exposure_ns=8),
        replace(Y, conditional_sd_m=0),
    ],
)
def test_veto(bad: Observation) -> None:
    with pytest.raises(ValueError):
        fixes(bad)
