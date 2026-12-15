################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Continuous circuits with a bounded, observed transfer between landmarks."""

from __future__ import annotations

from typing import Any

from oasis_control.train.lap import LAP_NS
from oasis_control.train.lap import SECOND
from oasis_control.train.lap import Lap
from oasis_control.train.lap import LapView
from oasis_control.train.placement import MIN_FRAMES
from oasis_control.train.placement import STABLE_NS
from oasis_control.train.recovery import PROBE_NS
from oasis_control.train.recovery import PROBE_V
from oasis_control.train.recovery import ContactCheck
from oasis_control.train.recovery import Recovery
from oasis_control.train.reposition import STOP_NS
from oasis_control.train.reposition import View


# Six leading occlusions delimit five flying intervals. The first includes
# the standing launch and never enters the interval statistics.
RETURNS: int = 6


class CrossingView(LapView):
    """Use fresh optical flow only while the rear panel is outside the crop."""

    def __init__(self, writer: str) -> None:
        super().__init__(writer)
        self.bridge: bool = False
        self.trailing: bool = False
        self.position: float = 0.0
        self.previous: int = 0
        self.start_x: int = 0

    def begin(self) -> None:
        self.bridge = True
        self.position = self.x
        self.window.clear()

    def _point(self, m: dict[str, Any], locked: bool) -> str:
        previous: int = self.previous
        self.previous = self.stamp
        if m.get("rail_version") != 1 or "flow_from_ns" not in m:
            return "wrong_landmark"
        if self.bridge:
            dx: Any = m["flow_px"]
            # Every step must be witnessed by overlapping, successive frames.
            # Bound the leftward shift by the ordinary 50 px panel search.
            if (
                m["flow_from_ns"] != previous
                or type(m["flow_count"]) is not int
                or m["flow_count"] < 5
                or type(dx) not in (float, int)
                or not -50 <= dx <= -1
            ):
                return "crossing_flow_lost"
            self.position += dx
            rear: Any = m["return_x"]
            # At the registered launch the front-to-rear span is ~350 px.
            # Allow for perspective but exclude the interior handles and
            # the right crop seam. Require a fresh calibrated rear observation.
            if (
                type(rear) is int
                and 470 <= rear <= 560
                and 315 <= rear - self.position <= 390
            ):
                self.bridge = False
                self.trailing = True
                self.x = self.start_x = self.leftmost = rear
            elif self.position < 120:
                return "rear_not_acquired"
            else:
                return ""
        if self.trailing:
            rear = m["return_x"]
            mm: Any = m["return_mm"]
            if self.allow_exit and self.x <= 90 and rear is None and mm is None:
                self.trailing = False
                self.away = True
                self.approach = 0
                self.leftmost = 640
                self.window.clear()
                return ""
            issue: str = View._point(self, {"x": rear, "mm": mm}, True)
            if issue:
                return issue
            self.leftmost = min(self.leftmost, self.x)
            if self.x - self.leftmost > 9:
                return "reversed_crossing"
            return ""
        return super()._point(m, locked)


class Flying(Lap):
    """One rolling arrival for validation, or six in a single session."""

    success: str = "flying_complete"

    def __init__(
        self, writer: str, *, single: bool = False, recovery: Recovery | None = None
    ) -> None:
        super().__init__(writer)
        self.view: CrossingView = CrossingView(writer)
        self.check: ContactCheck | None = ContactCheck(recovery) if recovery else None
        self.required: int = 1 if single else RETURNS
        if single:
            self.success = "flyby_complete"
        self.count: int = 0
        self.edge: int = 0
        self.last: int = 0
        self.samples: int = 0
        self.verified: bool = False
        self.previous_edge: int = 0
        self.clear: int = 0
        self.last_progress: int = 0
        self.progress_x: int = 0

    @property
    def goal(self) -> float:
        return PROBE_V if self.check and not self.check.passed else super().goal

    def _allowed(self, request: float) -> bool:
        if self.check:
            if not self.check.passed:
                return request in (0, PROBE_V)
            if not self.departed and request == PROBE_V:
                return True
        return super()._allowed(request)

    def launch(self, now: int) -> str:
        if self.check and abs(self.view.mm - self.check.recovery.position_mm) > 3:
            return "recovery_pose_changed"
        issue = super().launch(now)
        if self.check and not issue:
            self.events[-1].update(
                recovery_from=self.check.recovery.source,
                initial_ceiling_v=PROBE_V,
                adjustment="verify paired load before normal launch",
            )
        return issue

    def expired(self, now: int) -> str:
        issue: str = super().expired(now)
        if issue or self.hold:
            return issue
        # A meter or status callback is not required to expire the probe.
        if (
            self.check
            and not self.check.passed
            and self.launched
            and now - self.launched >= PROBE_NS
        ):
            return "contact_unverified"
        # At ~73 mm/s a moving panel traverses 3 px in under 25 ms.
        # Abort a stationary return well before the 3 s approach timeout.
        if self.last_progress and now - self.last_progress >= 500_000_000:
            return "crossing_no_progress"
        return ""

    def _advance(self, now: int) -> str:
        if (
            self.count != self.required
            or not self.view.trailing
            or not 385 <= self.view.x <= 480
        ):
            return "final_pose_unknown"
        return super()._advance(now)

    def _arrival(self, now: int, board_ns: int) -> str:
        if self.view.x > 460:
            return "early_occlusion"
        self.edge = self.last = board_ns
        self.samples = 1
        self.view.allow_exit = False
        self._enter("occlusion", now)
        self.events[-1]["board_ns"] = self.edge
        return ""

    def _enter(self, phase: str, now: int) -> None:
        super()._enter(phase, now)
        event: dict[str, Any] = self.events[-1]
        event["returns"] = self.count
        if self.view.trailing:
            event["edge"] = "rear"
        elif self.view.bridge:
            event.update(edge="flow", x=None, position_mm=None)

    def observe(
        self, s: dict[str, Any], visible: bool, board_ns: int, now: int, wall: int
    ) -> str:
        if not self.edge or self.hold:
            issue = super().observe(s, visible, board_ns, now, wall)
            if issue or not self.check or self.check.passed:
                return issue
            if self.departed:
                return "contact_unverified"
            issue = self.check.observe(
                s, self.route.scan, now - self.launched, self.origin - self.view.mm
            )
            if self.check.passed:
                self._enter("paired_load", now)
                self.events[-1].update(scan_ns=self.check.last, target_v=self.goal)
            return issue
        fail: str = self.expired(now)
        if fail or not self.view.recording:
            return fail or "camera_not_recording"
        if (
            not self._within_limits(s)
            or not s["duty_cycle"]
            or s["requested_voltage"] != self.goal
            or s["measured_voltage"] < 1.5
        ):
            return "crossing_output"
        if self.clear:
            if not visible:
                return "unstable_departure"
            if self.view.away:
                # Retain pending meter halves, scan continuity, protection and
                # ownership. Only the next circuit's progress starts afresh.
                self._enter("rolling_exit", now)
                self.route.stage = self.phase_index = 0
                self.route.shares.clear()
                self.entered = self.last_progress = self.edge = self.clear = 0
                self.verified = False
                self.trial += 1
                self.exit_time = self.began = now
                self.until = now + LAP_NS
                return ""
        elif visible:
            # Earlier launches cleared at rear x near 205. Never count
            # flicker during the transfer as a new departure.
            if not self.verified or not self.view.trailing or self.view.x > 260:
                return "unstable_crossing"
            if self._confirmed_clear(visible, board_ns):
                self.clear = self.departed = board_ns
                self.view.allow_exit = True
                self._enter("rolling_departure", now)
                self.events[-1]["board_ns"] = board_ns
        else:
            self._confirmed_clear(visible, board_ns)
            if board_ns > self.last:
                self.last = board_ns
                self.samples += 1

        if self.view.bridge:
            return ""
        if not self.view.trailing:
            # Continue observing the front until enough of the side is in
            # frame for optical tracking. Never bridge a missing front edge.
            if self.view.x <= 380:
                self.view.begin()
                self._enter("handoff", now)
            return ""
        if not self.last_progress or self.progress_x - self.view.x >= 3:
            self.last_progress = now
            self.progress_x = self.view.x
        if (
            not self.verified
            and self.samples >= MIN_FRAMES
            and self.last - self.edge >= STABLE_NS
            and self.view.start_x - self.view.x >= 8
        ):
            # The front approach has succeeded. Bound the remaining travel
            # from verified rear motion to left exit separately (about
            # 500 px at 180 px/s, with margin for the incline).
            self.entered = 0
            self.until = min(self.until, now + 4 * SECOND)
            self.verified = True
            self.count += 1
            self._enter("moving_return", now)
            self.events[-1].update(
                board_ns=self.edge,
                interval_ns=(
                    self.edge - self.previous_edge if self.previous_edge else None
                ),
            )
            self.previous_edge = self.edge
        # At 15 Hz, a 480 px trigger leaves about two frames of coasting
        # and dispatch to finish near the proven 450 px covered launch.
        if self.count == self.required and self.view.x <= 480:
            if self.view.x < 400 or visible:
                return "stop_window_missed"
            self.hold = True
            self.until = now + STOP_NS
            self._enter("arrival_stop", now)
        return ""
