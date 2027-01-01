################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

import plistlib
from pathlib import Path
from unittest.mock import Mock

import pytest

from oasis_drivers.system import gpu


def test_overlap_and_reset(tmp_path: Path) -> None:
    stats: Path = tmp_path / "gpu_stats"
    reader: gpu.BusyTime = gpu.BusyTime("v3d", lambda: gpu.v3d_counters(stats))

    def update(stamp: int, render: int, compute: int) -> gpu.Sample | None:
        stats.write_text(
            "queue timestamp jobs runtime\n"
            f"render {stamp} 1 {render}\n"
            f"csd {stamp} 2 {compute}\n"
            f"cpu {stamp} 3 {stamp}\n"
        )
        return reader()

    assert update(10, 0, 0) is None
    first: gpu.Sample | None = update(110, 50, 80)
    assert first and first.percent == 80 and first.raw["csd_end_ns"] == 80
    assert update(110, 50, 80) is None
    idle: gpu.Sample | None = update(210, 50, 80)
    assert idle and idle.percent == 0
    assert update(310, 1, 1) is None
    full: gpu.Sample | None = update(410, 102, 1)
    assert full and full.percent == 100 and full.raw["render_end_ns"] == 102
    stats.write_text("queue timestamp jobs runtime\nrender 100 1 10\nbin 99 1 1")
    with pytest.raises(ValueError):
        reader()
    assert update(510, 10, 10) is None


def test_missing_and_expired_intel(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(gpu.time, "monotonic_ns", lambda: 3_000_000_000)
    monkeypatch.setattr(Path, "read_bytes", lambda _: b'{"stamp_ns":1,"rcs0":0}')
    with pytest.raises(ValueError):
        gpu.intel_counters()
    counters: Mock = Mock(
        side_effect=[{"stamp_ns": 1, "rcs0": 1}, {"stamp_ns": 2, "ccs0": 1}]
    )
    reader: gpu.BusyTime = gpu.BusyTime("i915", counters)
    assert reader() is None and reader() is None


def test_invalid_direct_readings() -> None:
    assert gpu.percentages("device", {}) is None
    for value in [float("nan"), float("inf"), -1, 101]:
        assert gpu.percentages("device", {"0": value}) is None


def test_mac_device_not_renderer(monkeypatch: pytest.MonkeyPatch) -> None:
    data: bytes = plistlib.dumps(
        [
            {
                "PerformanceStatistics": {
                    "Renderer Utilization %": 90,
                    "Device Utilization %": 32,
                }
            }
        ]
    )
    monkeypatch.setattr(gpu.subprocess, "check_output", Mock(return_value=data))
    sample: gpu.Sample | None = gpu.apple()
    assert sample and sample.percent == 32


def test_radeon_interval() -> None:
    reader: gpu.Radeon = gpu.Radeon.__new__(gpu.Radeon)
    reader.count = 100
    reader.busy = 85
    sample: gpu.Sample | None = reader()
    assert sample and sample.percent == 85
    assert reader() is None
