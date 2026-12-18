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

from oasis_control.train.grant import ADMISSION_NS
from oasis_control.train.grant import Grant
from oasis_control.train.grant import accept
from oasis_control.train.grant import issue


def token() -> Grant:
    return Grant("1" * 32, ADMISSION_NS, "live", "2" * 32, "3" * 32, "4" * 32, "clear")


def test_private_expiring_epoch(tmp_path: Path) -> None:
    tmp_path.chmod(0o700)
    g: Grant = token()
    issue(tmp_path, g, 0)
    with pytest.raises(FileExistsError):
        issue(tmp_path, g, 1)
    assert accept(tmp_path, "5" * 32, 1, True) is None
    assert accept(tmp_path, g.epoch, 1, True) == g
    assert accept(tmp_path, g.epoch, 2, True) is None
    assert g.limits.enabled and g.limits.driver == g.driver
    assert g.limits.supervisor == g.supervisor and g.limits.immediate_zero
    assert g.limits.max_voltage == 3.0 and g.limits.acceleration == 1.0
    with pytest.raises(FileExistsError):
        issue(tmp_path, g, 3)
    assert (tmp_path / (g.epoch + ".active")).read_text() == g.line


@pytest.mark.parametrize(
    "problem",
    [
        "expired",
        "inhibited",
        "identity",
        "camera",
        "entry",
        "batch",
        "stale",
        "future",
        "directory",
        "file",
        "link",
    ],
)
def test_reject_and_never_defer(tmp_path: Path, problem: str) -> None:
    tmp_path.chmod(0o700)
    g: Grant = token()
    issue(tmp_path, g, 0)
    pending: Path = tmp_path / (g.epoch + ".pending")
    if problem == "directory":
        tmp_path.chmod(0o755)
    elif problem == "file":
        pending.chmod(0o644)
    elif problem == "link":
        alt: Path = pending.with_suffix(".alt")
        pending.rename(alt)
        pending.symlink_to(alt)
    else:
        bad: dict[str, tuple[str, str]] = {
            "identity": (g.driver, g.supervisor),
            "camera": (g.camera, "0" * 32),
            "entry": ("clear", "any"),
            "batch": (" 5 ", " 9 "),
            "stale": (g.epoch, "f" * 32),
            "future": (str(g.expires), str(2 * g.expires)),
        }
        if problem in bad:
            pending.write_text(g.line.replace(*bad[problem]))
    with pytest.raises(ValueError):
        accept(
            tmp_path,
            g.epoch,
            g.expires if problem == "expired" else 1,
            problem != "inhibited",
        )
    assert not pending.with_suffix(".active").exists()
    if problem == "directory":
        # Never rename files in an untrusted directory.
        assert pending.exists()
        return
    assert accept(tmp_path, g.epoch, 2, True) is None


def test_extended_grant_is_bound_to_rolling_park(tmp_path: Path) -> None:
    from dataclasses import replace

    from oasis_control.train.grant import issue_lap
    from oasis_control.train.pace import Pace
    from oasis_control.train.pace import rolling_mv

    tmp_path.chmod(0o700)
    p = Pace("01", 0, 2830, 2830, 0, 0, (rolling_mv(64), rolling_mv(68)))
    g = replace(token(), entry="covered", flying=True, study=p.wire)
    assert g.limits.max_voltage == 3.262 and g.limits.rolling_only
    assert Grant.parse(g.line, g.epoch, 0) == g
    with pytest.raises(ValueError):
        replace(g, flying=False)
    with pytest.raises(ValueError):
        replace(g, study=replace(p, steps=(rolling_mv(80),)).wire)
    with pytest.raises(ValueError):
        issue_lap(tmp_path, g, 0, experiment="flying", park_after=6)
    issue_lap(tmp_path, g, 0, experiment="flying", park_after=6, pace=p)
    assert accept(tmp_path, g.epoch, 1, True) == g
