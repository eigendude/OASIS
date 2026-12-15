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

from oasis_control.train.lap import Lap
from oasis_control.train.lap import LapView
from oasis_control.train.reposition import STOP_NS
from oasis_control.train.reposition import RoundTrip
from oasis_control.train.reposition import View


class SideView(LapView):
    rear: int | None = None
    confidence: float = 0.0

    def _point(self, m: dict[str, Any], locked: bool) -> str:
        x, y, score = m.get("side_x"), m.get("side_dy"), m.get("side_score")
        self.rear = None
        if not (
            m.get("rail_version") == 1
            and type(x) is int
            and 80 <= x <= 365
            and type(y) is int
            and abs(y) <= 8
            and score is not None
            and type(score) in (float, int)
            and 0.60 <= score <= 1
        ):
            self.window.clear()
            return "edge_lost" if locked else ""
        self.confidence = score
        rear = m.get("return_x")
        if type(rear) is int and 320 <= rear - x <= 349 and 300 <= rear <= 565:
            self.rear = rear
        return View._point(self, {"x": x, "mm": m["side_mm"]}, locked)


class CoveredStep(Lap):
    """Reach an observable rear panel without clearing the board."""

    success = "docked"

    def __init__(self, writer: str) -> None:
        super().__init__(writer)
        self.view: SideView = SideView(writer)
        self.advanced = 0

    def _enter(self, phase: str, now: int) -> None:
        super()._enter(phase, now)
        self.events[-1].update(edge="side", rear=self.view.rear)

    def launch(self, now: int) -> str:
        if not (
            328 <= self.view.x <= 342
            and 7 <= self.view.mm <= 18
            and self.view.confidence >= 0.83
        ):
            return "initial_position_outside_view"
        issue = self._start_at_rest(now)
        if not issue:
            self.launched = self.began = now
            self.events[-1].update(departure_limit_mm=75)
        return issue

    def observe(
        self, s: dict[str, Any], visible: bool, board_ns: int, now: int, wall: int
    ) -> str:
        if visible:
            return "unexpected_board"
        delta = self.origin - self.view.mm
        if not self.hold:
            if delta > 75:
                return "displacement_limit"
            if s["measured_voltage"] >= 1.5:
                self.loaded = True
            if delta >= 4 and not self.advanced:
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
