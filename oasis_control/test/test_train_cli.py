################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Keep the explicit latch separate from recording commands."""

from __future__ import annotations

import sys
from pathlib import Path
from types import ModuleType

import pytest

from oasis_control.cli import train_cli
from oasis_control.train import session


def test_estop_never_stops_recording(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    calls: list[str] = []

    def engage() -> str:
        calls.append("engage")
        return "Station E-stop latched"

    stub: ModuleType = ModuleType("oasis_control.ros.train_estop")
    monkeypatch.setattr(stub, "engage", engage, raising=False)
    monkeypatch.setitem(sys.modules, stub.__name__, stub)
    monkeypatch.setenv("TRAIN_DATA_DIR", str(tmp_path))
    with session.recording(tmp_path) as current:
        monkeypatch.setattr(sys, "argv", ["train", "estop"])
        assert train_cli.main() == 0
        assert calls == ["engage"]
        assert not (current / session.STOP).exists()
        monkeypatch.setattr(sys, "argv", ["train", "stop"])
        assert train_cli.main() == 0
        assert (current / session.STOP).exists()
        assert calls == ["engage"]


def test_estop_has_no_clear_or_toggle_option() -> None:
    for option in ("--clear", "--toggle"):
        with pytest.raises(SystemExit):
            train_cli._parser().parse_args(["estop", option])
