################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Check Train HUD fallbacks while both video subscriptions are present."""

from typing import Any

from oasis_perception.nodes.hud_visibility import DESK
from oasis_perception.nodes.hud_visibility import FALCON
from oasis_perception.nodes.hud_visibility import SLAM
from oasis_perception.nodes.hud_visibility import selection


def test_visibility() -> None:
    """A missing Falcon falls back to Desk even with the map switched on."""
    flags: dict[str, bool] = {DESK: False, FALCON: False, SLAM: True}
    window: dict[str, str] = {"Window.Property(xmlfile)": "/skin/TrainHUD.xml"}
    replies: list[dict[str, Any]] = [
        {"id": 2, "result": flags},
        {"id": 1, "result": window},
    ]
    assert selection(replies) == "desk"
    flags[FALCON] = True
    assert selection(replies) == "slam"
    flags[SLAM] = False
    assert selection(replies) == "falcon"
    flags[DESK] = True
    assert selection(replies) == "desk"
    window["Window.Property(xmlfile)"] = "Other.xml"
    assert selection(replies) == ""
