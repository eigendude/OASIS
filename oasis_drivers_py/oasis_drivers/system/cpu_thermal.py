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
import subprocess
import sys
from functools import cache
from importlib import import_module
from pathlib import Path
from typing import TYPE_CHECKING
from typing import NamedTuple


if TYPE_CHECKING:
    from psutil._ntuples import shwtemp


class CpuThermal(NamedTuple):
    """Thermal sample from the operating system or the CPU's thermal sensor."""

    # Hottest CPU reading in degrees Celsius, or None without a sensor
    temperature: float | None = None

    # Platform severity: UNKNOWN, NORMAL, WARM, HOT or CRITICAL
    state: str = "UNKNOWN"

    # CPU throttling threshold in degrees Celsius, or None if unknown
    limit: float | None = None


class PackageThrottle:
    """Raise the sample to HOT for new Linux package throttle events."""

    def __init__(self, root: Path = Path("/sys/devices/system/cpu")) -> None:
        self._root: Path = root
        self._previous: dict[Path, int] = {}

    def update(self, sample: CpuThermal) -> CpuThermal:
        """Compare consecutive readable counters, retaining the sensor limits."""
        counts: dict[Path, int] = {}
        path: Path
        try:
            for path in self._root.glob(
                "cpu[0-9]*/thermal_throttle/package_throttle_count"
            ):
                try:
                    value: int = int(path.read_text())
                    if value >= 0:
                        counts[path] = value
                except (OSError, ValueError):
                    continue
        except OSError:
            counts.clear()

        # CPU counters can overlap. Baseline new or reset counters individually
        changed: bool = any(
            count > self._previous.get(cpu, count) for cpu, count in counts.items()
        )
        self._previous = counts
        if changed and sample.state != "CRITICAL":
            return sample._replace(state="HOT")
        return sample


# Raspberry Pi 4 and 5 progressively throttle the CPU from 80 degrees Celsius
_PI_CPU_THROTTLE: float = 80.0

# At the default firmware limit of 85 degrees, both CPU and GPU are throttled
_PI_HARD_LIMIT: float = 85.0

# Linux thermal zones expose temperatures and trip points in millidegrees Celsius
_THERMAL_ROOT: Path = Path("/sys/class/thermal")


@cache
def _pi_hard_limit() -> float | None:
    """Read the effective firmware limit on Raspberry Pi 4 and 5 SoCs."""
    try:
        chips: list[bytes] = (
            Path("/proc/device-tree/compatible").read_bytes().split(b"\0")
        )
    except OSError:
        return None
    if not {b"brcm,bcm2711", b"brcm,bcm2712"}.intersection(chips):
        return None

    try:
        # A zero firmware setting selects the documented model default
        setting: str = subprocess.check_output(
            ["vcgencmd", "get_config", "temp_limit"],
            text=True,
            stderr=subprocess.DEVNULL,
            timeout=1,
        ).strip()
        if setting.startswith("temp_limit="):
            value: int = int(setting.removeprefix("temp_limit="))
            if 0 <= value <= _PI_HARD_LIMIT:
                return float(value) if value else _PI_HARD_LIMIT
    except (OSError, ValueError, subprocess.SubprocessError):
        pass

    # A plain boot config with no overrides also establishes the default.
    # Conditional settings and includes must be interpreted by firmware.
    boot_config: Path
    for boot_config in (
        Path("/boot/firmware/config.txt"),
        Path("/uboot/config.txt"),
        Path("/boot/config.txt"),
    ):
        try:
            lines: list[str] = boot_config.read_text().splitlines()
        except (OSError, UnicodeError):
            continue
        if any(line.lstrip().startswith(("temp_limit", "include")) for line in lines):
            return None
        return _PI_HARD_LIMIT
    return None


def _sensor_sample(
    name: str, temperature: float, high: float | None, critical: float | None
) -> CpuThermal:
    if name == "cpu_thermal":
        hard_limit: float | None = _pi_hard_limit()
        if hard_limit is None:
            return CpuThermal(temperature)
        limit: float = min(_PI_CPU_THROTTLE, hard_limit)
        if temperature >= hard_limit:
            return CpuThermal(temperature, "CRITICAL", limit)
        if temperature >= limit:
            return CpuThermal(temperature, "HOT", limit)
        return CpuThermal(temperature, "NORMAL", limit)

    # coretemp exposes Tcontrol (full cooling) and TjMax (thermal protection).
    # k10temp's critical threshold exists only if enabled by firmware. psutil
    # copies a solitary high or critical threshold into both fields.
    if name == "k10temp" and critical == high:
        critical = None
    if critical is not None and math.isfinite(critical) and critical > 0:
        if temperature >= critical:
            return CpuThermal(temperature, "CRITICAL", critical)
    else:
        critical = None
    if high is not None and math.isfinite(high) and high > 0:
        if temperature >= high:
            return CpuThermal(temperature, "HOT", critical)
        return CpuThermal(temperature, "NORMAL", critical)
    return CpuThermal(
        temperature, "NORMAL" if critical is not None else "UNKNOWN", critical
    )


def _acpi_processor_sample() -> CpuThermal | None:
    """Read an ACPI zone whose passive trip is bound to CPU cooling."""
    zone: Path
    for zone in _THERMAL_ROOT.glob("thermal_zone*"):
        try:
            if (zone / "type").read_text().strip() != "acpitz":
                continue
            binding: Path
            for binding in zone.glob("cdev*_trip_point"):
                device: Path = zone / binding.name.removesuffix("_trip_point")
                if (device / "type").read_text().strip() != "Processor":
                    continue
                trip: str = binding.read_text().strip()
                if (zone / f"trip_point_{trip}_type").read_text().strip() != "passive":
                    continue
                limit: float = (
                    int((zone / f"trip_point_{trip}_temp").read_text()) / 1000
                )
                if limit <= 0:
                    continue
                temperature: float = int((zone / "temp").read_text()) / 1000
                critical: list[float] = [
                    int(
                        kind.with_name(
                            kind.name.removesuffix("_type") + "_temp"
                        ).read_text()
                    )
                    / 1000
                    for kind in zone.glob("trip_point_*_type")
                    if kind.read_text().strip() == "critical"
                ]
                if any(0 < threshold <= temperature for threshold in critical):
                    return CpuThermal(temperature, "CRITICAL", limit)
                return CpuThermal(
                    temperature, "HOT" if temperature >= limit else "NORMAL", limit
                )
        except (OSError, ValueError):
            continue
    return None


def read_cpu_thermal() -> CpuThermal:
    """Sample the native thermal state and CPU temperature when available."""
    if sys.platform == "darwin":
        from oasis_drivers.system.apple_smc import read_cpu_temperature

        try:
            # Foundation reports thermal pressure without exposing a die sensor
            state: int = (
                import_module("Foundation").NSProcessInfo.processInfo().thermalState()
            )
        except (ImportError, AttributeError):
            state = -1
        states: tuple[str, ...] = ("NORMAL", "WARM", "HOT", "CRITICAL")
        return CpuThermal(
            temperature=read_cpu_temperature(),
            state=states[state] if 0 <= state < len(states) else "UNKNOWN",
        )

    try:
        sensors_temperatures = getattr(
            import_module("psutil"), "sensors_temperatures", None
        )
        if sensors_temperatures is None:
            return CpuThermal()
        readings: dict[str, list[shwtemp]] = sensors_temperatures()
    except (ImportError, OSError):
        return CpuThermal()
    name: str
    sensors: list[shwtemp]
    for name, sensors in readings.items():
        if name in ("coretemp", "cpu_thermal", "k8temp", "k10temp"):
            hottest: shwtemp | None = max(
                (sensor for sensor in sensors if math.isfinite(sensor.current)),
                key=lambda sensor: sensor.current,
                default=None,
            )
            if hottest is not None:
                sample: CpuThermal = _sensor_sample(
                    name, hottest.current, hottest.high, hottest.critical
                )
                if name == "k8temp" and sample.state == "UNKNOWN":
                    return _acpi_processor_sample() or sample
                return sample
    return CpuThermal()
