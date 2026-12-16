################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Motor 01 rising front platform, both independent role instances."""

import pytest

from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.train.falcon import FrontReturn


START = 10**18


def sample(p, ms, x, v, actual, rail=2.3, load=True):
    now = START + ms * 1_000_000
    p.view.x = x
    p.view.mm = 66.66 + (x - 471) * 0.412
    p.view.stamp = now - 90_000_000
    p.route.scan = (
        (now - 30_000_000, 0.22, 0.125) if load else (now - 30_000_000, 0.1, 0.05)
    )
    steady = p._motion(p.view.stamp, p.view.mm)
    p.carry = steady
    s = {
        "header": {"stamp": {"sec": now // 10**9, "nanosec": now % 10**9}},
        "requested_voltage": v,
        "measured_voltage": rail,
        "duty_cycle": actual * MOTOR_DUTY_CYCLE_PER_VOLT,
    }
    return p._hill(s, now, now, steady)


def climb():
    p = FrontReturn("station", "falcon")
    p.rolling_v = 2.55
    p.curve_load = True
    p.advances = 4
    p.origin = 66.66
    p.active = True
    return p


def test_early_release_r46():
    p = climb()
    for i, x in enumerate([471, 470, 467, 466, 464, 462, 462, 462]):
        assert not sample(p, i * 67, x, 2.95, 2.65)
        assert not p._launch_progress() and p.target == 2.95


@pytest.mark.parametrize("load", [True, False])
def test_hill_step_and_evaluation(load):
    p = climb()
    for i, x in enumerate([471, 464, 453]):
        assert not sample(p, i * 67, x, 2.95, 2.95)
    assert p.target == 2.55
    p.exit_time = START + 134_000_000
    for i, x in enumerate([451, 451, 451]):
        assert not sample(p, 201 + i * 67, x, 2.55, 2.55, load=load)
    if not load:
        assert not p.restored and p.target == 2.55
        return
    assert p.target == 2.95 and p.restored and not p.applied
    assert not sample(p, 390, 451, 2.95, 2.55)
    assert not p.applied
    assert not sample(p, 412, 451, 2.95, 2.60)
    assert p.applied == START + 412_000_000
    assert not sample(p, 480, 451, 2.95, 2.68, 2.36)
    assert p.confirmed
    for i, x in enumerate([448, 444, 439, 429]):
        assert not sample(p, 547 + i * 67, x, 2.95, 2.8, 2.45)
    assert not p.step_at and p.target == 2.55
    assert [e["phase"] for e in p.events] == [
        "curve_taper",
        "hill_restore",
        "hill_pwm_rise",
        "hill_rail_response",
        "hill_motion_response",
        "curve_taper",
    ]


def test_stall_never_restarts_clock():
    p = climb()
    p.exit_time = START
    p.reduced = True
    for i in range(10):
        assert not sample(
            p,
            67 * i,
            450,
            2.55 if i < 3 else 2.95,
            2.55 if i < 3 else 2.75,
            2.3 if i < 4 else 2.45,
        )
    assert sample(p, 670, 450, 2.95, 2.95) == "forward_no_progress"


def test_operator_latch_before_recovery(monkeypatch, tmp_path):
    from oasis_control.train.grant import _study_lease

    queue = "q0123456789abcdef"
    monkeypatch.setenv("OASIS_STUDY_QUEUE", queue)
    monkeypatch.setenv("K", str(tmp_path))
    lease = tmp_path / queue / "observed"
    lease.parent.mkdir()
    with pytest.raises(RuntimeError):
        _study_lease(START)
    lease.touch()
    stamp = lease.stat().st_mtime_ns
    _study_lease(stamp + 249_999_999)
    for dt in (-1, 250_000_000):
        with pytest.raises(RuntimeError):
            _study_lease(stamp + dt)


@pytest.mark.parametrize(
    "anchor, count", [(451, 61), (452, 62), (460, 62), (465, 62), (466, 61), (505, 61)]
)
def test_lower_bridge_loaded_step(anchor, count):
    p = FrontReturn("station", "falcon")
    p.anchor = anchor
    assert p.goal != 2.99
    p.curve_load = True
    assert p.target == p.goal == p.climb_v
    assert int(p.goal * 1023 * MOTOR_DUTY_CYCLE_PER_VOLT) == count
    assert p.goal < 3
    assert p._allowed(p.target)
    p.reduced = True
    assert p.target == 2.55
