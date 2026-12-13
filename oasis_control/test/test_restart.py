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

import pytest

from oasis_control.traction.restart import conductor_lock


def test_exclusive_and_fail_closed(tmp_path: Path) -> None:
    state: Path = tmp_path / "station"
    with conductor_lock(state) as first:
        assert first.inhibited
        with pytest.raises(BlockingIOError), conductor_lock(state):
            pytest.fail("Two conductors")
        first.clean_exit = True
    with conductor_lock(state) as clean:
        assert not clean.inhibited
        assert (state / "conductor").read_bytes() == b""
    with conductor_lock(state) as stop:
        assert stop.inhibited
    with pytest.raises(RuntimeError), conductor_lock(state) as failed:
        failed.clean_exit = True
        raise RuntimeError("failed during teardown")
    with conductor_lock(state) as restart:
        assert restart.inhibited
    (state / "conductor").write_bytes(b"idle-unlatched")
    with conductor_lock(state) as corrupt:
        assert corrupt.inhibited
    state.chmod(0o755)
    with pytest.raises(PermissionError), conductor_lock(state):
        pytest.fail("Unsafe directory")
