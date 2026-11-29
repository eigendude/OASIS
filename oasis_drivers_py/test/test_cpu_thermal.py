################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from oasis_drivers.system import cpu_thermal
from oasis_drivers.system.cpu_thermal import CpuThermal
from oasis_drivers.system.cpu_thermal import read_cpu_thermal


def fake_sensors(
    monkeypatch: pytest.MonkeyPatch,
    readings: dict[str, list[tuple[float, float | None, float | None]]],
) -> None:
    monkeypatch.setattr(cpu_thermal.sys, "platform", "linux")
    psutil: Mock = Mock()
    psutil.sensors_temperatures.return_value = {
        key: [SimpleNamespace(current=c, high=h, critical=k) for c, h, k in values]
        for key, values in readings.items()
    }
    monkeypatch.setitem(cpu_thermal.sys.modules, "psutil", psutil)


@pytest.mark.parametrize(
    ("temperature", "state"), [(55, "NORMAL"), (76, "HOT"), (86, "CRITICAL")]
)
def test_core_sensors(
    monkeypatch: pytest.MonkeyPatch, temperature: float, state: str
) -> None:
    fake_sensors(
        monkeypatch,
        {
            "nvme": [(99, 60, 80)],
            "coretemp": [(math.nan, 60, 80), (44, 80, 100), (temperature, 76, 86)],
        },
    )
    assert read_cpu_thermal() == CpuThermal(temperature, state, 86)


@pytest.mark.parametrize(
    ("temperature", "state"), [(73, "NORMAL"), (80, "HOT"), (85, "CRITICAL")]
)
def test_pi_firmware_default(
    monkeypatch: pytest.MonkeyPatch, temperature: float, state: str
) -> None:
    fake_sensors(monkeypatch, {"cpu_thermal": [(temperature, 110, 110)]})
    monkeypatch.setattr(
        Path, "read_bytes", lambda self: b"raspberrypi,4-model-b\0brcm,bcm2711\0"
    )
    monkeypatch.setattr(
        cpu_thermal.subprocess, "check_output", lambda *args, **kw: "temp_limit=0\n"
    )
    cpu_thermal._pi_hard_limit.cache_clear()
    assert read_cpu_thermal() == CpuThermal(temperature, state, 80)


def test_pi_firmware_override(monkeypatch: pytest.MonkeyPatch) -> None:
    fake_sensors(monkeypatch, {"cpu_thermal": [(76, None, None)]})
    monkeypatch.setattr(Path, "read_bytes", lambda self: b"brcm,bcm2712\0")
    monkeypatch.setattr(
        cpu_thermal.subprocess, "check_output", lambda *args, **kw: "temp_limit=75\n"
    )
    cpu_thermal._pi_hard_limit.cache_clear()
    assert read_cpu_thermal() == CpuThermal(76, "CRITICAL", 75)


@pytest.mark.parametrize(
    ("config", "result"),
    [
        ("# temp_limit=70\n", "NORMAL"),
        ("include usercfg.txt\n", "UNKNOWN"),
        ("temp_limit=70\n", "UNKNOWN"),
    ],
)
def test_pi_without_firmware_access(
    monkeypatch: pytest.MonkeyPatch, config: str, result: str
) -> None:
    fake_sensors(monkeypatch, {"cpu_thermal": [(60, 110, 110)]})
    monkeypatch.setattr(Path, "read_bytes", lambda self: b"brcm,bcm2711\0")
    monkeypatch.setattr(
        cpu_thermal.subprocess, "check_output", Mock(side_effect=FileNotFoundError)
    )
    monkeypatch.setattr(Path, "read_text", lambda self: config)
    cpu_thermal._pi_hard_limit.cache_clear()
    assert read_cpu_thermal() == CpuThermal(
        60, result, 80 if result == "NORMAL" else None
    )


def test_missing_cpu_or_limit(monkeypatch: pytest.MonkeyPatch) -> None:
    fake_sensors(monkeypatch, {"coretemp": [], "nvme": [(84, 60, 80)]})
    assert read_cpu_thermal() == CpuThermal()
    fake_sensors(monkeypatch, {"k8temp": [(45, None, None)]})
    assert read_cpu_thermal() == CpuThermal(45)


def test_amd_warning_only(monkeypatch: pytest.MonkeyPatch) -> None:
    fake_sensors(monkeypatch, {"k10temp": [(85, 80, 80)]})
    assert read_cpu_thermal() == CpuThermal(85, "HOT", None)


@pytest.mark.parametrize(
    ("state", "expected"),
    [(0, "NORMAL"), (1, "WARM"), (2, "HOT"), (3, "CRITICAL"), (9, "UNKNOWN")],
)
def test_macos_pressure_without_temperature(
    monkeypatch: pytest.MonkeyPatch, state: int, expected: str
) -> None:
    monkeypatch.setattr(cpu_thermal.sys, "platform", "darwin")
    foundation: Mock = Mock()
    foundation.NSProcessInfo.processInfo.return_value.thermalState.return_value = state
    monkeypatch.setattr(cpu_thermal, "import_module", lambda name: foundation)
    assert read_cpu_thermal() == CpuThermal(state=expected)
