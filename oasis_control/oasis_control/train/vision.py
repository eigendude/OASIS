# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Independent delivery progress and direct observation support at Station."""

from __future__ import annotations

from oasis_control.measurement.support import Row
from oasis_control.train.drive_profile import PROFILE
from oasis_control.train.observations import FRAME_GAP


# A detector must catch up at least once per installed visible stall
# interval. An isolated delay consumes no position or crossing evidence
STALL_NS: int = round(PROFILE["policy"]["stall_s"] * 1e9)


class Progress:
    """Wall nanoseconds of the last advancing, caught-up delivery."""

    def __init__(self) -> None:
        self.source: int = 0
        self.caught_up: int = 0

    def observe(self, source: int, received: int) -> bool:
        if type(source) is not int or not self.source < source <= received:
            return False
        self.source = source
        # Use one correspondence window only to distinguish a stream
        # keeping up from playback of an ever older queue
        if received - source <= FRAME_GAP * 1e9:
            self.caught_up = received
        return True


def advancing(stamp: int, now: int) -> bool:
    return type(stamp) is int and 0 < stamp <= now < stamp + STALL_NS


def live(state: Row, now: int) -> bool:
    """Old packets and repeated status polls cannot refresh progress."""
    view: Row = state.get("view", {})
    return (
        state.get("observer") is True
        and (
            "camera_info_progress_ns" not in state
            or advancing(state["camera_info_progress_ns"], now)
        )
        and view.get("pipeline_valid") is True
        and type(view.get("ns")) is int
        and 0 < view["ns"] <= now
        and advancing(state.get("camera_progress_ns", 0), now)
    )


def supported(stamp: int, now: int, policy: Row) -> bool:
    """Require direct stationary support within the measured rest interval."""
    return bool(0 < stamp <= now and now - stamp <= policy["rest_s"] * 1e9)
