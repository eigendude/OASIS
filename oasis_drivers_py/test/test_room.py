################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from pathlib import Path

from oasis_drivers.system.room import tachometers


def test_distinguish_stopped_from_missing(tmp_path: Path) -> None:
    chip: Path = tmp_path / "hwmon5"
    chip.mkdir()
    (chip / "name").write_text("asus")
    (chip / "fan2_label").mkdir()
    (chip / "fan1_label").write_text("cpu_fan")
    for i, rpm in enumerate(["1542", "0", "nan", "-1", "invalid"], 1):
        (chip / f"fan{i}_input").write_text(rpm)
    assert tachometers(tmp_path) == {
        "asus/hwmon5/fan1/cpu_fan": 1542,
        "asus/hwmon5/fan2": 0,
    }


def test_f3ka_read_only_and_expiry(tmp_path: Path) -> None:
    import json

    import pytest

    from oasis_drivers.system.asus_f3ka import MAX_AGE_NS
    from oasis_drivers.system.asus_f3ka import SENSOR
    from oasis_drivers.system.asus_f3ka import read_period
    from oasis_drivers.system.asus_f3ka import rpm
    from oasis_drivers.system.asus_f3ka import sample

    path: Path = tmp_path / "ec"
    path.write_bytes(bytes(0x93) + bytes.fromhex("0a02"))
    with path.open("rb") as f:
        period: int = read_period(f.fileno())
    assert period == 522 and rpm(period) == 4480
    assert rpm(521) == 4490
    assert rpm(0) == rpm(65535) == 0
    with pytest.raises(ValueError):
        rpm(1)
    path.write_bytes(b"")
    with path.open("rb") as f, pytest.raises(OSError):
        read_period(f.fileno())
    assert sample(lambda: 10, path) == {}
    path.write_text(json.dumps({"stamp_ns": 10, "period": period}))
    assert sample(lambda: 10, path) == {SENSOR: 4480}
    assert sample(lambda: 9, path) == sample(lambda: MAX_AGE_NS + 11, path) == {}


def test_nvml_tachometer() -> None:
    from typing import Any
    from unittest.mock import Mock

    from oasis_drivers.system.nvidia_fans import readings

    lib: Mock = Mock()

    def one(p: Any) -> int:
        p._obj.value = 1
        return 0

    def value(dev: Any, p: Any) -> int:
        assert p._obj[0] == 0x100000C
        p._obj[2] = 1199
        return 0

    lib.nvmlInit_v2.return_value = 0
    lib.nvmlDeviceGetCount_v2.side_effect = one
    lib.nvmlDeviceGetHandleByIndex_v2.return_value = 0
    lib.nvmlDeviceGetNumFans.side_effect = lambda dev, p: one(p)
    lib.nvmlDeviceGetFanSpeedRPM.side_effect = value
    assert readings(lib) == {"NVML/gpu0/fan0": 1199.0}
    lib.nvmlShutdown.assert_called_once()
    lib.nvmlDeviceGetFanSpeedRPM.side_effect = None
    lib.nvmlDeviceGetFanSpeedRPM.return_value = 3
    assert readings(lib) == {}


def test_speed_metadata(tmp_path: Path) -> None:
    import json

    from oasis_drivers.system.room import load_references
    from oasis_drivers.system.room import speed_metadata

    p: Path = tmp_path / "references.json"
    assert load_references(p, "nas") == {}
    p.write_text(
        json.dumps(
            {
                "rpm/nas/chip/fan1": {
                    "rpm": 1000,
                    "source": "measured",
                    "recording": "run",
                },
                "rpm/nas/chip/fan2": {"rpm": 0},
                "rpm/bar/chip/fan1": {
                    "rpm": 2000,
                    "source": "measured",
                    "recording": "run",
                },
            }
        )
    )
    assert speed_metadata(
        {"chip/hwmon6/fan1": 1010, "chip/hwmon6/fan2": 0}, load_references(p, "nas")
    )["rpm_pct"] == {"chip/hwmon6/fan1": 101.0}
    assert speed_metadata({"chip/hwmon2/fan1": 0}, load_references(p, "nas"))[
        "rpm_pct"
    ] == {"chip/hwmon2/fan1": 0.0}


def test_manual_tachometer(tmp_path: Path) -> None:
    from oasis_drivers.system.asus_f3ka import SENSOR
    from oasis_drivers.system.asus_f3ka import sample

    path: Path = tmp_path / "fan.json"
    path.write_text('{"stamp_ns": 10,"period":522}')
    manual: Path = tmp_path / "manual.json"
    manual.write_text('{"stamp_ns": 10,"rpm":5120}')
    assert sample(lambda: 10, path) == {SENSOR: 5120}
    assert sample(lambda: 4000000010, path) == {}
    manual.unlink()
    assert sample(lambda: 10, path) == {SENSOR: 4480}
