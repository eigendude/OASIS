# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Lifetime, bounded accounting and isolation of the idle diagnostic."""

from __future__ import annotations

import sys
import threading
from typing import Any

import pytest

from oasis_control.train.cpu_timing import OwnerProfile


def leaf() -> int:
    return 7


def root() -> int:
    return leaf() + leaf()


def test_disabled_and_unavailable() -> None:
    p = OwnerProfile({"leaf": leaf})
    assert root() == 14
    assert not p.tool and not p.stats["leaf"][0]
    p.api = None
    p.begin()
    assert p.error and p.tool is None
    p.close()
    with pytest.raises(ValueError):
        OwnerProfile({"a": leaf, "b": leaf})


def test_bounded_profile() -> None:
    api: Any = getattr(sys, "monitoring", None)
    if not api or api.get_tool(api.PROFILER_ID) is not None:
        pytest.skip("Monitoring slot unavailable")
    p = OwnerProfile({"outer": root, "leaf": leaf})
    try:
        p.begin()
        assert p.tool is not None
        other = OwnerProfile({"root": root})
        other.begin()
        assert other.error and other.tool is None
        thread = threading.Thread(target=root)
        thread.start()
        thread.join()
        for _ in range(20):
            assert root() == 14
        assert p.stats["outer"][0] == 20
        assert p.stats["leaf"][0] == 40
        assert not p.stack
        frozen = p.snapshot()
        p.start = (p.start[0] - 31_000_000_000, *p.start[1:])
        assert root() == 14
        assert p.tool is None and not p.error
        p.begin()
        assert p.tool is None
        assert p.stats["outer"][0] == 20
        assert frozen["running"]
        assert not p.snapshot()["running"]
    finally:
        p.close()
    assert api.get_tool(api.PROFILER_ID) is None


def test_mismatch_invalidates_instead_of_claiming_latency() -> None:
    p = OwnerProfile({"leaf": leaf})
    p.begin()
    if p.tool is not None:
        try:
            p.leave(leaf.__code__, 0, None)
            assert p.tool is None
            assert p.error == "unbalanced"
        finally:
            p.close()


@pytest.mark.parametrize("expiry", [True, False])
def test_callback_exception_does_not_leave_monitor_installed(expiry: bool) -> None:
    def broken() -> None:
        raise ValueError("injected")

    p = OwnerProfile({"fault": broken, "next": leaf})
    try:
        p.begin()
        if p.tool is None:
            pytest.skip("Monitoring slot unavailable")
        with pytest.raises(ValueError, match="injected"):
            broken()
        if expiry:
            p.start = (p.start[0] - 31_000_000_000, *p.start[1:])
            assert leaf() == 7
            assert p.tool is None
        summary = p.snapshot()
        assert not summary["running"] and not summary["complete"]
        assert summary["error"] and not summary["calls_wall_cpu_max_wall_max_cpu_ns"]
    finally:
        p.close()


def test_exiting_idle_in_same_tick_invalidates() -> None:
    from unittest.mock import MagicMock

    from oasis_control.nodes.station_service import StationService

    s = StationService.__new__(StationService)
    s.station = MagicMock()
    s.station.estop = True
    s.experiment = MagicMock()
    s.experiment.trace = False
    p = s.profile = OwnerProfile({"leaf": leaf})
    try:
        p.begin()
        if p.tool is None:
            pytest.skip("Monitoring slot unavailable")
        from unittest.mock import patch

        with patch.object(
            s, "update", side_effect=lambda: setattr(s.experiment, "trace", True)
        ):
            s.tick()
        assert p.tool is None and p.error == "left idle"
        assert not p.snapshot()["complete"]
    finally:
        p.close()
