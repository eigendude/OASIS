################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Test an explicitly authorized covered correction."""

from __future__ import annotations

from test.test_clear import DRIVER
from test.test_clear import SUPERVISOR
from test.test_flying import Flight

import pytest

from oasis_control.train.clear import Clearance
from oasis_control.train.step import CoveredStep


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize(
    "issue", ["placed_stop", "manual_takeover", "edge_lost", "forward_no_progress"]
)
def test_step(supervisor: bool, issue: str) -> None:
    t = Flight(supervisor)
    step = CoveredStep("camera")
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, step)
    t.plan = step  # type: ignore[assignment]
    t.extra = {"side_x": 335, "side_mm": 13.0, "side_score": 0.96, "side_dy": 0}
    t.start()
    if issue == "manual_takeover":
        t.buttons["a"] = True
    if issue == "edge_lost":
        t.extra["side_score"] = 0.12
    for i in range(1, 32):
        if issue == "placed_stop":
            t.extra.update(side_x=335 - i * 20, side_mm=13.0 - 8 * i)
            if i == 6:
                t.end = 548
        t.frame()
        if t.role.reason or step.hold:
            break
    if issue == "placed_stop":
        assert step.hold and step.target == 0 and step.phase == "placed_stop"
    else:
        assert t.role.reason == issue
