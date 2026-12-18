################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Short covered position correction using the visible side at Station."""

from __future__ import annotations

from typing import Any

from oasis_control.train.bridge_load import COVERED_NS
from oasis_control.train.lap import BridgeApproach
from oasis_control.train.lap import LapView
from oasis_control.train.reposition import PROGRESS_MM
from oasis_control.train.reposition import REST_NS
from oasis_control.train.reposition import STOP_NS
from oasis_control.train.reposition import RoundTrip
from oasis_control.train.reposition import View


class SideView(LapView):
    rear: int | None = None
    confidence: float = 0.0
    lip: bool = False

    def _point(self, m: dict[str, Any], locked: bool) -> str:
        x, y, score = m.get("side_x"), m.get("side_dy"), m.get("side_score")
        self.rear = None
        # The registered side patch slopes down on the right side of the
        # bridge. Pair its height with the horizontal position. R19 stopped
        # with the rear outside the crop and the lower leading rail at 284.
        lip = (
            type(x) is int
            and 317 <= x <= 325
            and type(y) is int
            and 9 <= y <= 13
            and score is not None
            and type(score) in (int, float)
            and 0.83 <= score <= 1
            and 5 <= m["side_mm"] <= 10
            and m.get("return_x") is None
        )
        on_path = (
            self.lip
            and locked
            and type(x) is int
            and 80 <= x <= 328
            and type(y) is int
            and 5 <= y <= 13
        )
        if not (
            m.get("rail_version") == 1
            and type(x) is int
            and 80 <= x <= 425
            and type(y) is int
            and (on_path if self.lip and locked else (abs(y) <= 8 or lip))
            and score is not None
            and type(score) in (float, int)
            and 0.60 <= score <= 1
        ):
            self.deep_since = 0
            self.window.clear()
            return "edge_lost" if locked else ""
        # When the rear is outside the crop, require the lower front
        # rail and body to agree throughout the stationary observation.
        front = m.get("front_x")
        if not locked:
            self.lip = lip
        if (lip and type(front) is int and 33 <= x - front <= 43) or (
            398 <= x <= 425
            and 37 <= m["side_mm"] <= 48
            and score >= 0.83
            and abs(y - 3) <= 5
            and m.get("front_supported") is True
            and type(front) is int
            and 352 <= front < 400
            and 38 <= x - front <= 60
        ):
            self.deep_since = self.deep_since or self.stamp
        else:
            self.deep_since = 0
        self.confidence = score
        rear = m.get("return_x")
        if (
            type(rear) is int
            and 320 <= rear - x <= 349
            and (
                300 <= rear <= 565
                or (565 < rear <= 605 and m.get("return_lower") is True)
            )
        ):
            self.rear = rear
        return View._point(self, {"x": x, "mm": m["side_mm"]}, locked)


class CoveredStep(BridgeApproach):
    """Reach an observable rear panel without clearing the board."""

    success = "docked"

    def __init__(self, writer: str) -> None:
        super().__init__(writer)
        self.view: SideView = SideView(writer)
        self.window_ns = COVERED_NS
        self.advanced = 0

    def _enter(self, phase: str, now: int) -> None:
        super()._enter(phase, now)
        self.events[-1].update(edge="side", rear=self.view.rear)

    def launch(self, now: int) -> str:
        self.breakaway = (
            self.view.deep_since > 0
            and self.view.stamp - self.view.deep_since >= REST_NS
        )
        if self.view.lip and not self.breakaway:
            return "initial_position_outside_view"
        if not self.breakaway and not (
            328 <= self.view.x <= 342
            and 7 <= self.view.mm <= 18
            and self.view.confidence >= 0.83
        ):
            return "initial_position_outside_view"
        issue = self._start_at_rest(now)
        if not issue:
            self.launched = self.began = now
            self.events[-1].update(
                departure_limit_mm=75,
                launch_v=self.goal,
                window_ns=self.window_ns if self.breakaway else None,
                adjustment=(
                    "covered uphill breakaway"
                    if self.breakaway
                    else "ordinary correction"
                ),
            )
        return issue

    def observe(
        self, s: dict[str, Any], visible: bool, board_ns: int, now: int, wall: int
    ) -> str:
        if visible:
            return "unexpected_board"
        delta = self.origin - self.view.mm
        if not self.hold:
            issue = self._bridge_progress(s, now, delta, PROGRESS_MM)
            if issue:
                return issue
            if delta > 75:
                return "displacement_limit"
            if s["measured_voltage"] >= 1.5:
                self.loaded = True
            if not self.breakaway and delta >= PROGRESS_MM and not self.advanced:
                self.advanced = now
            if self.advanced and delta >= self.progress + 1:
                self.advanced = now
            if self.advanced and now - self.advanced > 500_000_000:
                return "forward_no_progress"
        if self.hold and (delta > 105 or self.view.rear is None):
            return "invalid_final_position"
        fail = RoundTrip.observe(self, s, visible, board_ns, now, wall)
        if fail or self.hold:
            return fail
        if self.view.rear is not None:
            if (
                not self.active
                or not self.loaded
                or delta < 25
                or not self.route.last
                or self.route.idle
            ):
                return "unverified_rear"
            self.hold = True
            self.until = now + STOP_NS
            self._enter("placed_stop", now)
        return ""
