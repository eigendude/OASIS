################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""R45 reached Station near the end of the curve acquisition budget."""

import pytest

from oasis_control.train.falcon import FalconArcReturn
from oasis_control.train.placement import FRESH_NS
from oasis_control.train.reposition import FORWARD
from oasis_control.train.reposition import MOTOR_DUTY_CYCLE_PER_VOLT


@pytest.mark.parametrize(
    "launch,transfer",
    [
        (243283433541656, 243290651061973),
        (243283403321313, 243290656289795),
    ],
)
def test_r45_handoff(launch: int, transfer: int) -> None:
    plan: FalconArcReturn = FalconArcReturn("station", "falcon")
    plan.launched = plan.began = launch
    plan.until = launch + 8_000_000_000
    plan.active = plan.loaded = plan.view.recording = True
    plan.rolling_v = FORWARD
    plan.current = 65
    plan.high_water = 39
    plan.advances = 30
    plan.last_advance = transfer - 200_000_000
    plan.fresh_until = transfer + 40_000_000
    plan.view.away = False
    plan.view.x = plan.view.first_x = 588
    plan.view.stamp = plan.view.approach = 1797404244455652100
    plan.view.until = transfer + 130_000_000
    wall: int = 1797404244568874341
    plan.route.last = wall - 50_000_000
    status: dict[str, float] = {
        "requested_voltage": FORWARD,
        "limited_voltage": FORWARD,
        "ramped_voltage": FORWARD,
        "duty_cycle": FORWARD * MOTOR_DUTY_CYCLE_PER_VOLT,
        "measured_voltage": 2.0,
    }
    assert not plan.observe(status, True, wall, transfer, wall)
    assert plan.entered == transfer and plan.exit_time == transfer
    at_zero: int = launch + 8_000_000_000
    assert plan.expired(at_zero) == "camera_timeout"
    plan.view.x = 490
    plan.view.stamp = 1797404245188834175
    plan.view.until = at_zero + 90_000_000
    assert not plan.expired(at_zero)
    late: int = transfer + 3_000_000_000
    plan.view.until = late + FRESH_NS
    assert plan.expired(late) == "approach_timeout"
    assert not plan.count


def test_arc_still_requires_timely_transfer() -> None:
    plan: FalconArcReturn = FalconArcReturn("station", "falcon")
    plan.began = plan.launched = 1
    plan.until = plan.began + 8_000_000_000
    plan.view.until = plan.fresh_until = plan.until + FRESH_NS
    plan.active = True
    plan.phase = "forward"
    assert plan.expired(plan.until) == "forward_timeout"
