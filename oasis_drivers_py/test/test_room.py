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
