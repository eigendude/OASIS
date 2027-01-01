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
import struct
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from oasis_drivers.system import apple_smc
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


def test_missing_cpu_or_limit(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    monkeypatch.setattr(cpu_thermal, "_THERMAL_ROOT", tmp_path)
    fake_sensors(monkeypatch, {"coretemp": [], "nvme": [(84, 60, 80)]})
    assert read_cpu_thermal() == CpuThermal()
    fake_sensors(monkeypatch, {"k8temp": [(45, None, None)]})
    assert read_cpu_thermal() == CpuThermal(45)


def test_amd_warning_only(monkeypatch: pytest.MonkeyPatch) -> None:
    fake_sensors(monkeypatch, {"k10temp": [(85, 80, 80)]})
    assert read_cpu_thermal() == CpuThermal(85, "HOT", None)


@pytest.mark.parametrize(
    ("cooler", "zone_temp", "expected"),
    [
        ("Processor", 77000, CpuThermal(77, "NORMAL", 95)),
        ("Processor", 95000, CpuThermal(95, "HOT", 95)),
        ("Processor", 100000, CpuThermal(100, "CRITICAL", 95)),
        ("Fan", 77000, CpuThermal(80)),
    ],
)
def test_k8_cpu_cooling_zone(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    cooler: str,
    zone_temp: int,
    expected: CpuThermal,
) -> None:
    fake_sensors(monkeypatch, {"k8temp": [(80, None, None)]})
    monkeypatch.setattr(cpu_thermal, "_THERMAL_ROOT", tmp_path)
    zone: Path = tmp_path / "thermal_zone0"
    zone.mkdir()
    (zone / "type").write_text("acpitz")
    (zone / "temp").write_text(str(zone_temp))
    (zone / "cdev0").mkdir()
    (zone / "cdev0" / "type").write_text(cooler)
    (zone / "cdev0_trip_point").write_text("1")
    (zone / "trip_point_1_type").write_text("passive")
    (zone / "trip_point_1_temp").write_text("95000")
    (zone / "trip_point_0_type").write_text("critical")
    (zone / "trip_point_0_temp").write_text("100000")
    assert read_cpu_thermal() == expected


@pytest.mark.parametrize(
    ("state", "expected"),
    [(0, "NORMAL"), (1, "WARM"), (2, "HOT"), (3, "CRITICAL"), (9, "UNKNOWN")],
)
@pytest.mark.parametrize("temperature", [89.5, None])
def test_macos_temperature_and_pressure(
    monkeypatch: pytest.MonkeyPatch,
    state: int,
    expected: str,
    temperature: float | None,
) -> None:
    monkeypatch.setattr(cpu_thermal.sys, "platform", "darwin")
    foundation: Mock = Mock()
    foundation.NSProcessInfo.processInfo.return_value.thermalState.return_value = state
    monkeypatch.setattr(cpu_thermal, "import_module", lambda name: foundation)
    monkeypatch.setattr(apple_smc, "read_cpu_temperature", lambda: temperature)
    assert read_cpu_thermal() == CpuThermal(temperature, expected)


def test_macos_temperature_without_pressure(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(cpu_thermal.sys, "platform", "darwin")
    monkeypatch.setattr(cpu_thermal, "import_module", Mock(side_effect=ImportError))
    monkeypatch.setattr(apple_smc, "read_cpu_temperature", lambda: 50.0)
    assert read_cpu_thermal() == CpuThermal(50.0)


@pytest.mark.parametrize("known_cores", [True, False])
def test_m2_smc_core_selection(
    monkeypatch: pytest.MonkeyPatch, known_cores: bool
) -> None:
    iokit: Mock = Mock()
    iokit.IOServiceOpen.return_value = 0
    reader: apple_smc._M2CoreSensors = object.__new__(apple_smc._M2CoreSensors)
    reader._task = 1
    reader._iokit = iokit
    reader._requests = []
    values: dict[bytes, float] = {
        b"Tp1h": 55.0,
        b"Tp01": 58.75,
        b"Tp05": math.nan,
        b"Tp09": 0.0,
    }
    seen: list[bytes] = []

    def read_key(
        library: object, connection: int, request: apple_smc._KeyData
    ) -> apple_smc._KeyData | None:
        key: bytes = request.key.to_bytes(4, "big")
        if request.command == 9:
            seen.append(key)
            if key == b"Tp0D":
                return apple_smc._KeyData(
                    size=2, data_type=int.from_bytes(b"sp78", "big")
                )
            if known_cores and key in values:
                return apple_smc._KeyData(
                    size=4, data_type=int.from_bytes(b"flt ", "big")
                )
            return None
        assert request.command == 5
        assert request.size == 4
        data: apple_smc._KeyData = apple_smc._KeyData()
        struct.pack_into("<f", data.payload, 0, values[key])
        return data

    monkeypatch.setattr(apple_smc, "_call", read_key)
    assert reader.read() == (58.75 if known_cores else None)
    assert tuple(seen) == apple_smc._M2_CORE_KEYS
    if known_cores:
        values[b"Tp01"] = 42.25
        assert reader.read() == 55.0
        assert tuple(seen) == apple_smc._M2_CORE_KEYS
    assert iokit.IOServiceClose.call_count == iokit.IOServiceOpen.call_count
    assert iokit.IOObjectRelease.call_count == iokit.IOServiceOpen.call_count


def test_intel_smc_core_temperatures(monkeypatch: pytest.MonkeyPatch) -> None:
    probe: Mock = Mock(return_value=b"Intel(R) Core(TM) i5-7360U CPU @ 2.30GHz\n")
    monkeypatch.setattr(apple_smc.subprocess, "check_output", probe)
    iokit: Mock = Mock()
    iokit.IOServiceOpen.return_value = 0
    reader: apple_smc._IntelCoreSensors = object.__new__(apple_smc._IntelCoreSensors)
    reader._task = 1
    reader._iokit = iokit
    reader._requests = []
    monkeypatch.setattr(apple_smc, "_IntelCoreSensors", lambda: reader)
    samples: dict[bytes, bytes] = {b"TC1C": b"\x5a\x00", b"TC2C": b"\x54\x80"}

    def read_key(
        library: object, connection: int, request: apple_smc._KeyData
    ) -> apple_smc._KeyData | None:
        key: bytes = request.key.to_bytes(4, "big")
        if request.command == 9:
            if key in samples or key in (b"TC0P", b"TCGC"):
                return apple_smc._KeyData(
                    size=2, data_type=int.from_bytes(b"sp78", "big")
                )
            if key == b"TC3C":
                return apple_smc._KeyData(
                    size=4, data_type=int.from_bytes(b"sp78", "big")
                )
            if key == b"TC4C":
                return apple_smc._KeyData(
                    size=2, data_type=int.from_bytes(b"fpe2", "big")
                )
            return None
        assert request.command == 5 and request.size == 2
        assert key in (b"TC1C", b"TC2C")
        if key not in samples:
            return None
        data: apple_smc._KeyData = apple_smc._KeyData()
        data.payload[:2] = samples[key]
        return data

    monkeypatch.setattr(apple_smc, "_call", read_key)
    apple_smc._cpu_sensors.cache_clear()
    try:
        assert apple_smc.read_cpu_temperature() == 90.0
        iokit.IOServiceNameMatching.assert_called_once_with(b"AppleSMC")
        samples[b"TC1C"] = b"\xff\x80"
        assert apple_smc.read_cpu_temperature() == 84.5
        samples.clear()
        assert apple_smc.read_cpu_temperature() is None
        probe.assert_called_once()
    finally:
        apple_smc._cpu_sensors.cache_clear()


def test_unknown_mac_chip(monkeypatch: pytest.MonkeyPatch) -> None:
    probe: Mock = Mock(return_value=b"Apple M20\n")
    monkeypatch.setattr(apple_smc.subprocess, "check_output", probe)
    apple_smc._cpu_sensors.cache_clear()
    try:
        assert apple_smc.read_cpu_temperature() is None
        assert apple_smc.read_cpu_temperature() is None
        probe.assert_called_once()
    finally:
        apple_smc._cpu_sensors.cache_clear()


def test_package_pressure_across_cpus_and_resets(tmp_path: Path) -> None:
    monitor: cpu_thermal.PackageThrottle = cpu_thermal.PackageThrottle(tmp_path)
    normal: CpuThermal = CpuThermal(81, "NORMAL", 110)
    hot: CpuThermal = CpuThermal(81, "HOT", 110)
    critical: CpuThermal = CpuThermal(111, "CRITICAL", 110)
    a: Path = tmp_path / "cpu0/thermal_throttle/package_throttle_count"
    b: Path = tmp_path / "cpu11/thermal_throttle/package_throttle_count"
    assert monitor.update(normal) == normal
    a.parent.mkdir(parents=True)
    b.parent.mkdir(parents=True)
    a.write_text("900")
    b.write_text("10")
    assert monitor.update(normal) == normal
    a.write_text("0")
    b.write_text("11")
    assert monitor.update(normal) == hot
    assert monitor.update(normal) == normal
    a.write_text("1")
    b.write_text("12")
    assert monitor.update(critical) == critical
    a.write_text("bad")
    b.unlink()
    assert monitor.update(normal) == normal
    a.write_text("4")
    b.write_text("13")
    assert monitor.update(normal) == normal
    b.write_text("0")
    assert monitor.update(normal) == normal
    a.write_text("5")
    assert monitor.update(CpuThermal()) == CpuThermal(None, "HOT")


def test_intel_tachometer_uses_unsigned_quarter_rpm() -> None:
    sensor: type[apple_smc._IntelFans] = apple_smc._IntelFans
    assert sensor._format.unpack(bytes.fromhex("7084"))[0] * sensor._scale == 7201.0
    assert sensor._type == b"fpe2"
