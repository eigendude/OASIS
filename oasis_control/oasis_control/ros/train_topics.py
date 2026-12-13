################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Resolve optional telemetry against the installed message overlay."""

from __future__ import annotations

import oasis_msgs.msg
from oasis_control.train.topics import STATUS
from oasis_control.train.topics import TOPICS
from oasis_control.train.topics import TRACTION_EVENT


def capture_topics() -> dict[str, str]:
    """Support Phase 1 overlays and never subscribe to a motion request."""
    selected: dict[str, str] = TOPICS.copy()
    if hasattr(oasis_msgs.msg, "TractionStatus"):
        selected[TRACTION_EVENT] = "std_msgs/msg/String"
        selected[STATUS] = "oasis_msgs/msg/TractionStatus"
    return selected
