################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""One forward circuit. No inference of a lap from a board pulse alone."""

from __future__ import annotations

from collections import deque
from statistics import median
from typing import Any

from oasis_control.train import topics
from oasis_control.train.bridge_load import EFFECTIVE_V
from oasis_control.train.bridge_load import PROGRESS_NS
from oasis_control.train.bridge_load import WINDOW_NS
from oasis_control.train.bridge_load import Feeder
from oasis_control.train.campaign import CRUISE
from oasis_control.train.campaign import START_NS
from oasis_control.train.departure import Departure
from oasis_control.train.placement import FRESH_NS
from oasis_control.train.reposition import FORWARD
from oasis_control.train.reposition import LEG_NS
from oasis_control.train.reposition import LOAD_GAP_NS
from oasis_control.train.reposition import MARGIN
from oasis_control.train.reposition import PROGRESS_MM
from oasis_control.train.reposition import REST_NS
from oasis_control.train.reposition import REVERSE
from oasis_control.train.reposition import STOP_NS
from oasis_control.train.reposition import RoundTrip
from oasis_control.train.reposition import View


# Seconds from first authorization, including ramp. The manual reference
# was 51.39 s. These are abort budgets, not predicted travel times.
SECOND: int = 1_000_000_000
LAP_NS: int = 85 * SECOND
EARLIEST_NS: int = 15 * SECOND
# The observed forward launch took ~2 s. Allow the full 5 s leg plus a
# further 3 s to leave the frame from a deeper covered placement.
EXIT_NS: int = 8 * SECOND
# One preset running target. After a resolved launch, add 350 mV through
# the same slew limiter. No adaptive boost, restart or off-camera search.
RUN_V: float = 2.55


class LapView(View):
    """Only a witnessed left exit permits a missing local coordinate."""

    def __init__(self, writer: str) -> None:
        super().__init__(writer)
        self.plan: Departure | None = None
        self.deep_since: int = 0
        self.allow_exit: bool = False
        self.away: bool = False
        self.approach: int = 0
        self.first_x: int = 0
        self.leftmost: int = 640
        self.moving_exit_ns = 0

    def _exit_evidence(self) -> int:
        """Timestamp of sustained leftward travel at the crop boundary."""
        if self.x > 90 or len(self.window) < 3:
            return 0
        a, b, c = list(self.window)[-3:]
        if (
            a[0] < b[0] < c[0] == self.stamp
            and c[0] - a[0] < FRESH_NS
            and 5 <= a[1] - b[1] <= 50
            and 5 <= b[1] - c[1] <= 50
            and a[1] - c[1] >= 40
        ):
            return c[0]
        return 0

    def _point(self, m: dict[str, Any], locked: bool) -> str:
        if m.get("rail_version") != 1:
            return "wrong_landmark"
        if not self.away and not self.approach:
            if self.allow_exit and self.x <= 90 and m["x"] is None and m["mm"] is None:
                self.away = True
                self.window.clear()
            else:
                issue: str = super()._point(m, locked)
                if not issue and self.allow_exit:
                    self.moving_exit_ns = self._exit_evidence()
                limit: Any = m.get("exit_mm")
                self.plan = Departure.plan(
                    m["x"],
                    m["mm"],
                    limit,
                    m.get("lower_corners") is True,
                    m.get("left_cell_overlap_mm"),
                )
                if self.plan and (self.plan.deep or self.x < 245):
                    self.deep_since = self.deep_since or self.stamp
                else:
                    self.deep_since = 0
                return issue
        x: Any = m["front_x"]
        mm: Any = m["front_mm"]
        if self.away and x is None and mm is None:
            return ""
        if self.away:
            if type(x) is not int or not 440 <= x <= 590:
                return "unexplained_reentry"
            self.away = False
            self.approach = self.stamp
            self.first_x = self.x = x
        issue = super()._point({"x": x, "mm": mm}, True)
        if issue:
            return issue
        self.leftmost = min(self.leftmost, self.x)
        if self.x - self.leftmost > 9:
            return "reversed_approach"
        return ""


class Route:
    """Bound uncertainty with exact ACS scan pairs, never odometry."""

    def __init__(self) -> None:
        self.pending: dict[str, deque[tuple[int, float]]] = {
            t: deque() for t in topics.METERS
        }
        self.last: int = 0
        self.idle: int = 0
        self.exit_pairs = 0
        self.scan: tuple[int, float, float] = (0, 0.0, 0.0)
        self.partial: bool = False
        self.shares: deque[float] = deque(maxlen=7)
        self.stage: int = 0
        self.wall_departure: bool = False
        self.last_turn = False
        self.far_start = self.far_trough = False
        self.curve_start = self.bend_start = self.rebound = False
        self.last_change: int = 0
        self.reference: float = 0.0

    def sample(
        self,
        topic: str,
        stamp: int,
        current: float,
        cruising: bool,
        *,
        sparse: bool = False,
        moving_exit_ns: int = 0,
    ) -> str:
        stream = self.pending[topic]
        if len(stream) >= 4:
            return "unpaired_scans"
        stream.append((stamp, current))
        left, right = (self.pending[t] for t in topics.METERS)
        while left and right:
            if sparse and left[0][0] != right[0][0]:
                (left if left[0][0] < right[0][0] else right).popleft()
                self.shares.clear()
                continue
            # Activation may bisect one physical scan. Discard that lone
            # half only before the first pair. Later gaps are faults.
            if not self.last and left[0][0] != right[0][0]:
                if self.partial:
                    return "meter_discontinuity"
                self.partial = True
                (left if left[0][0] < right[0][0] else right).popleft()
                continue
            a, station = left.popleft()
            b, far = right.popleft()
            if sparse and self.last and a - self.last > LOAD_GAP_NS:
                self.shares.clear()
                self.idle = self.exit_pairs = 0
            if a != b or (
                self.last
                and not 0 < a - self.last <= (350_000_000 if sparse else LOAD_GAP_NS)
            ):
                return "meter_discontinuity"
            self.last = a
            self.scan = (a, station, far)
            # Both independent RMS channels, including their idle offsets.
            # Four consecutive scans under drive match the cutout signature.
            self.idle = self.idle + 1 if station <= 0.14 and far <= 0.060 else 0
            # Around the left edge, loaded passes can dip below the Station
            # idle band while the far meter sits just under 60 mA (L82).
            # Only that continuous overlap gets one more scan, and only
            # with a freshly witnessed moving rear. Never vote for position.
            self.exit_pairs = (
                self.exit_pairs + 1
                if self.idle and 0.080 <= station <= 0.100 and far >= 0.058
                else 0
            )
            if self.idle >= 4 and not (
                self.idle == self.exit_pairs == 4
                and cruising
                and not self.stage
                and moving_exit_ns > 0
                and 0 <= a - moving_exit_ns < FRESH_NS
            ):
                return "possible_contact_loss"
            # Open pickups shift the ratio toward the unequal idle
            # offsets. Never let those samples vote for route progress.
            if self.idle or not cruising or station + far <= 0:
                self.shares.clear()
                continue
            share: float = station / (station + far)
            self.shares.append(share)
            if len(self.shares) < 7:
                continue
            ratio: float = median(self.shares)
            # Manual lap two went from ~0.62 through 0.30 and back.
            # Require the ordered excursion and reject a long plateau.
            if self.wall_departure and self.stage == 0:
                # Enter the outbound corridor only after the camera has
                # proved translation and seven loaded pairs confirm it.
                if self.last_turn:
                    if 0.50 <= ratio <= 0.67:
                        self.stage = 4
                elif self.bend_start:
                    # R19 and both L37 passes were ~0.35 at x1298.
                    if 0.31 <= ratio <= 0.41:
                        self.stage = 3
                elif self.curve_start:
                    if 0.23 <= ratio <= 0.36:
                        self.stage = 3
                elif 0.29 <= ratio <= 0.46 if self.far_start else 0.43 <= ratio <= 0.54:
                    self.stage = 2
            elif self.stage == 0 and ratio >= 0.55:
                self.stage = 1
            elif self.stage == 1 and ratio <= 0.54:
                self.stage = 2
            elif self.stage == 2 and ratio <= 0.42:
                self.stage = 3
            elif self.stage == 3 and ratio >= 0.50:
                self.stage = 4
            if self.bend_start and self.stage == 3 and 0.40 <= ratio <= 0.49:
                self.rebound = True
            if self.curve_start and self.stage == 3 and 0.37 <= ratio <= 0.48:
                self.rebound = True
            if self.far_start and self.stage == 3 and 0.23 <= ratio <= 0.36:
                self.far_trough = True
            if abs(ratio - self.reference) >= 0.035 or not self.last_change:
                self.last_change = a
                self.reference = ratio
            if a - self.last_change >= 14 * SECOND:
                return "route_progress_uncertain"
        return ""


class Lap(RoundTrip):
    """A distinct departure, off-camera interval, approach and terminal rest."""

    success: str = "lap_complete"
    earliest_ns = EARLIEST_NS

    def __init__(self, writer: str) -> None:
        super().__init__(1, writer)
        self.view: LapView = LapView(writer)
        self.route: Route = Route()
        self.feeders = {t: Feeder() for t in topics.METERS}
        self.window_ns = WINDOW_NS
        self.effective_since: int = 0
        self.advance_since: int = 0
        self.advance_mm: float = 0
        self.bridge_load: bool = False
        self.began: int = 0
        self.launched: int = 0
        self.departed: int = 0
        self._first_clear: int = 0
        self.exit_time: int = 0
        self.entered: int = 0
        self.phase_index: int = 0
        self.loaded: bool = False
        self.departure: Departure | None = None
        self._exit_until: int = 0
        self._needs_zone: bool = False

    @property
    def goal(self) -> float:
        return RUN_V if self.departed else FORWARD

    def _allowed(self, request: float) -> bool:
        # The old target is visible until Station accepts the next renewal.
        return request == FORWARD or super()._allowed(request)

    @property
    def final_vote(self) -> bool:
        return True

    @property
    def stop_visible(self) -> bool:
        return False

    def launch(self, now: int) -> str:
        plan = self.view.plan
        if plan is None or (
            (plan.deep or self.view.x < 245)
            and (
                not self.view.deep_since
                or self.view.stamp - self.view.deep_since < REST_NS
            )
        ):
            return "lap_pose_unknown"
        issue: str = self._start_at_rest(now)
        if not issue:
            self.launched = self.began = now
            self.until = now + LAP_NS
            self.departure = plan
            self._exit_until = now + plan.deadline_ns
            self._needs_zone = plan.deep
            self.events[-1].update(plan.budget(self.origin))
        return issue

    def _enter(self, phase: str, now: int) -> None:
        super()._enter(phase, now)
        row = self.events[-1]
        row.update(
            edge="front" if self.view.approach else "rear", section=self.route.stage
        )
        if self.view.away:
            row.update(position_mm=None, x=None, edge=None)

    def load_stop(self, topic: str, stamp: int, current: float) -> str:
        if self.hold or not self.active:
            return ""
        sparse = bool(
            self.exit_time
            and self.view.allow_delay
            and self.view.away
            and not self.entered
            and not self.start_clear
        )
        issue = self.feeders[topic].sample(stamp, current, sparse=sparse)
        if issue:
            return issue
        issue = self.route.sample(
            topic,
            stamp,
            current,
            bool(self.departed),
            sparse=sparse,
            moving_exit_ns=(
                self.view.moving_exit_ns
                if self.loaded
                and not self.entered
                and self.view.recording
                and self.view.allow_exit
                else 0
            ),
        )
        if not self.loaded:
            self.route.idle = self.route.exit_pairs = 0
        return issue

    def _bridge_progress(
        self, s: dict[str, Any], now: int, delta: float, required: float
    ) -> str:
        # Never reset the start timer on droop, changing duty or repeated
        # status callbacks. Position comes from the fresh registered view.
        if not self.bridge_load or self.hold:
            return ""
        voltage = s["measured_voltage"] * (1 if self.forward else -1)
        if s["duty_cycle"] and voltage >= EFFECTIVE_V and not self.effective_since:
            self.effective_since = now
        if delta >= required and delta >= self.advance_mm + 1:
            self.advance_mm = delta
            self.advance_since = now
        return self._bridge_timeout(now)

    def _bridge_timeout(self, now: int) -> str:
        if not self.bridge_load or self.hold or not self.since:
            return ""
        if self.advance_since:
            expired = now - self.advance_since >= PROGRESS_NS
        else:
            expired = now - self.since >= BREAKAWAY_NS or bool(
                self.effective_since and now - self.effective_since >= self.window_ns
            )
        if expired:
            return "forward_no_progress" if self.forward else "reverse_no_progress"
        return ""

    def _advance(self, now: int) -> str:
        self._enter(self.success, now)
        return self.success

    def _launch_progress(self) -> bool:
        return self.progress >= PROGRESS_MM

    def expired(self, now: int) -> str:
        issue: str = super().expired(now) or self._bridge_timeout(now)
        if issue or self.hold or not self.began:
            return issue
        elapsed: int = now - self.began
        if elapsed >= START_NS and not self._launch_progress():
            return "forward_no_progress"
        if not self.exit_time and (
            elapsed >= EXIT_NS or (self._exit_until and now >= self._exit_until)
        ):
            return "departure_timeout"
        if self.entered and now - self.entered >= 3 * SECOND:
            return "arrival_timeout"
        if (
            (elapsed >= 25 * SECOND and self.route.stage < 2)
            or (elapsed >= 48 * SECOND and self.route.stage < 3)
            or (elapsed >= 76 * SECOND and self.route.stage < 4)
        ):
            return "route_progress_uncertain"
        return ""

    def _confirmed_clear(self, visible: bool, stamp: int) -> bool:
        # The trailing panel can expose the pattern for a single frame.
        # Only distinct board observations count, never repeated ticks.
        if not visible:
            self._first_clear = 0
        elif self._first_clear and stamp > self._first_clear:
            self._first_clear = 0
            return True
        else:
            self._first_clear = stamp
        return False

    def observe(
        self, s: dict[str, Any], visible: bool, board_ns: int, now: int, wall: int
    ) -> str:
        fail: str = self.expired(now)
        if fail or not self.view.recording:
            return fail or "camera_not_recording"
        if not self._within_limits(s):
            return "outside_leg_limits"
        elapsed: int = now - self.began
        if self.hold:
            if visible or not s["placement_stable"] and self.vote:
                return "unstable_board"
            powered: bool = bool(
                s["requested_voltage"] or s["ramped_voltage"] or s["duty_cycle"]
            )
            return self._settle(s, visible, board_ns, now, wall, powered, self.progress)
        # The ramp clock spans the session even when a new circuit begins
        if s["ramped_voltage"] > (now - self.launched) * 1e-9 + MARGIN:
            return "excessive_slew"
        if s["duty_cycle"]:
            self.active = True
        if self.active and not s["requested_voltage"]:
            return "unexpected_zero"
        if s["measured_voltage"] >= 1.5:
            self.loaded = True
        if now - self.launched >= START_NS and s["measured_voltage"] < 1.5:
            return "traction_voltage_lost"
        if not self.exit_time:
            delta: float = self.origin - self.view.mm
            plan = self.departure
            if plan is None or delta > plan.allowance_mm:
                return "displacement_limit"
            if self._needs_zone:
                if (
                    400 <= self.view.x <= 500
                    and self.view.plan
                    and not self.view.plan.deep
                ):
                    self._needs_zone = False
                    self._enter("launch_zone", now)
                elif self.view.x < 400 or delta > 90 or visible:
                    return "launch_zone_missed"
            if delta > self.progress and delta >= PROGRESS_MM:
                self._exit_until = min(self._exit_until, now + plan.remaining_ns(delta))
            if delta < self.progress - PROGRESS_MM or (
                not self.active and delta > PROGRESS_MM
            ):
                return "unexpected_motion"
            self.progress = max(self.progress, delta)
            if not self.departed:
                if visible and (not self.active or self.progress < 5):
                    return "false_departure"
                if self._confirmed_clear(visible, board_ns):
                    self.departed = board_ns
                    self.view.allow_exit = True
                    self._enter("departure", now)
            if self.view.away:
                self.exit_time = now
                self._enter("off_camera", now)
        if self.phase_index != self.route.stage:
            self.phase_index = self.route.stage
            self._enter("feeder_shift", now)
        if now >= self.view.until:
            # Only a plan with independent progress evidence can get
            # here. No stale coordinates participate in arrival logic.
            return ""
        if self.view.approach and not self.entered:
            if not self.exit_time or elapsed < self.earliest_ns or self.route.stage < 4:
                return "unexpected_approach"
            self.entered = now
            self._enter("approach", now)
        if self.departed and not visible:
            if (
                not self.entered
                or self.view.first_x - self.view.x < 25
                or board_ns <= self.departed
            ):
                return "unverified_return"
            return self._arrival(now, board_ns)
        if self.entered and self.view.x < 245:
            return "missed_arrival"
        return ""

    def _arrival(self, now: int, board_ns: int) -> str:
        # A standing lap always stops on the first occlusion
        self.hold = True
        self.until = now + STOP_NS
        self._enter("arrival_stop", now)
        return ""


class DockView(LapView):
    """Use only the front platform from an independently verified right stop."""

    def _point(self, m: dict[str, Any], locked: bool) -> str:
        if m.get("rail_version") != 1:
            return "wrong_landmark"
        if m.get("front_supported") is True:
            self.deep_since = self.deep_since or self.stamp
        else:
            self.deep_since = 0
        return View._point(self, {"x": m["front_x"], "mm": m["front_mm"]}, locked)


class BridgeApproach(Lap):
    """Bound the extra starting torque at the uphill lip for either board state."""

    def __init__(self, writer: str) -> None:
        super().__init__(writer)
        self.tapered = False

    @property
    def breakaway(self) -> bool:
        return self.bridge_load

    @breakaway.setter
    def breakaway(self, enabled: bool) -> None:
        self.bridge_load = enabled

    @property
    def goal(self) -> float:
        return abs(REVERSE) if self.breakaway else FORWARD

    @property
    def target(self) -> float:
        if self.hold:
            return 0.0
        return FORWARD if self.tapered or self.progress >= PROGRESS_MM else self.goal

    def _allowed(self, request: float) -> bool:
        if self.breakaway and request == FORWARD:
            self.tapered = True
        return request in (0, FORWARD) or (not self.tapered and request == self.goal)


class Dock(BridgeApproach):
    """Finish an interrupted approach. This can never earn a completed lap."""

    success: str = "docked"

    def __init__(self, writer: str) -> None:
        super().__init__(writer)
        self.start_clear = True
        self.view = DockView(writer)
        self.budget_mm: float = 0

    def launch(self, now: int) -> str:
        # At registered row 394 the terminal x=300 sightline is -6.1 mm
        # from the board center. Keep the prior 115 mm absolute guard.
        # A stopped arrival can sit immediately before the board edge.
        # Admit a shorter approach only with both the rail and body.
        nearby = (
            365 <= self.view.x < 400
            and 21 <= self.view.mm <= 38
            and self.view.deep_since > 0
            and self.view.stamp - self.view.deep_since >= REST_NS
        )
        if not nearby and not (400 <= self.view.x <= 565 and 35 <= self.view.mm <= 110):
            return "unknown_approach_pose"
        self.breakaway = nearby
        self.budget_mm = min(115.0, self.view.mm + 6.1)
        self.view.approach = self.view.stamp
        issue: str = RoundTrip.launch(self, now)
        if not issue:
            self.began = now
            self.events[-1].update(
                departure_limit_mm=self.budget_mm,
                launch_v=self.goal,
                adjustment="close uphill breakaway" if nearby else "ordinary approach",
            )
            self.until = now + LEG_NS
        return issue

    def observe(
        self, s: dict[str, Any], visible: bool, board_ns: int, now: int, wall: int
    ) -> str:
        issue: str = self.expired(now)
        if issue or not self.view.recording:
            return issue or "camera_not_recording"
        if not self._within_limits(s):
            return "outside_leg_limits"
        delta: float = self.origin - self.view.mm
        if delta < self.progress - PROGRESS_MM or delta > 115 or self.view.x < 236:
            return "outside_approach"
        self.progress = max(self.progress, delta)
        if self.hold:
            if visible:
                return "unstable_board"
            powered: bool = bool(
                s["requested_voltage"] or s["ramped_voltage"] or s["duty_cycle"]
            )
            return self._settle(s, visible, board_ns, now, wall, powered, delta)
        if s["ramped_voltage"] > (now - self.began) * 1e-9 + MARGIN:
            return "excessive_slew"
        if s["duty_cycle"]:
            self.active = True
        issue = self._bridge_progress(s, now, delta, PROGRESS_MM)
        if issue:
            return issue
        if self.active and not s["requested_voltage"]:
            return "unexpected_zero"
        if not self.active and delta > PROGRESS_MM:
            return "motion_before_output"
        self.loaded = self.loaded or s["measured_voltage"] >= 1.5
        if now - self.began >= START_NS and s["measured_voltage"] < 1.5:
            return "traction_voltage_lost"
        if not visible:
            if not self.active or delta < 5 or self.view.x > 455:
                return "unexpected_board"
            self.hold = True
            self.until = now + STOP_NS
            self._enter("dock_stop", now)
        elif self.view.x <= 300 or delta >= self.budget_mm:
            return "missed_arrival"
        return ""


# Use the Phase 2D uphill breakaway and taper. The two stronger starts
# moved within 2.74 s. D02 reached only 2.856 V ramped in 3.1 s.
# The independent absolute guard also bounds missing voltage response.
LEFT_DOCK_V: float = REVERSE
BREAKAWAY_NS: int = 3_400_000_000
# Camera displacement in mm, beyond the 3 mm jitter allowance.
TAPER_MM: int = 5


class LeftView(LapView):
    """Use the visible end guard until the trailing panel is reacquired."""

    def __init__(self, writer: str) -> None:
        super().__init__(writer)
        self.on_tip: bool = False
        self.acquired: bool = False

    def _point(self, m: dict[str, Any], locked: bool) -> str:
        tip: Any = m.get("rear_tip_x")
        mm: Any = m.get("rear_tip_mm")
        panel: Any = m["x"]
        if not locked and not self.acquired:
            incoming: bool = (
                type(tip) is int
                and 43 <= tip <= 135
                and (
                    panel is None
                    or type(panel) is int
                    and panel < 100
                    # During the rest dwell the guard remains the tracked
                    # point. Use the existing 3 mm motion threshold for the
                    # secondary partial stripe, including pixel quantization.
                    and type(mm) in (int, float)
                    and type(m["mm"]) in (int, float)
                    and abs(m["mm"] - mm) <= PROGRESS_MM
                    and abs(m["mm"] - (0.425 * panel - 125)) <= PROGRESS_MM
                )
            )
            if incoming != self.on_tip:
                self.window.clear()
                self.on_tip = incoming
        if not self.on_tip:
            return super()._point(m, locked)
        if (
            m.get("rail_version") != 1
            or type(tip) is not int
            or not 40 <= tip <= 192
            or type(mm) not in (int, float)
            or not -125 <= mm <= -50
            or abs(mm - (0.425 * (tip - 37) - 125)) > 3
        ):
            self.window.clear()
            return "unverified_end_guard" if locked else ""
        if locked and type(panel) is int and panel >= 100:
            if (
                not 32 <= tip - panel <= 42
                or type(m["mm"]) not in (int, float)
                or not abs(m["mm"] - mm) <= 2
                or abs(tip - self.x) > 50
            ):
                return "guard_panel_disagreement"
            self.on_tip = False
            self.acquired = True
            self.window.clear()
            self.x = panel
            return super()._point(m, locked)
        return View._point(self, {"x": tip, "mm": mm}, locked)


class LeftDock(Lap):
    """One rightward return from a witnessed left-side clearance."""

    success: str = "docked"

    def __init__(self, writer: str) -> None:
        super().__init__(writer)
        self.view: LeftView = LeftView(writer)
        self.start_clear = True
        self.forward = False
        self.tapered: bool = False
        self.bridge_load = True
        self.budget_mm: float = 0

    @property
    def goal(self) -> float:
        return LEFT_DOCK_V

    @property
    def target(self) -> float:
        if self.hold:
            return 0.0
        return -CRUISE if self.tapered or self.progress >= TAPER_MM else self.goal

    def _allowed(self, request: float) -> bool:
        # The two clients can see a frame apart. Once Station reports
        # the lower request, neither may accept a return to launch power.
        if request == -CRUISE:
            self.tapered = True
        return request in (0, -CRUISE) or (not self.tapered and request == self.goal)

    def launch(self, now: int) -> str:
        # A visible rear to the left of the board. In the registered view
        # the successful uphill stops had X near -13 mm. Abort at +15 mm.
        if self.view.on_tip:
            if not 43 <= self.view.x <= 135 or not -125 <= self.view.mm <= -82:
                return "unknown_left_pose"
            self.budget_mm = min(110.0, 15 - self.view.mm)
            issue: str = self._start_at_rest(now)
            if not issue:
                self.events[-1].update(
                    edge="rear_guard", adjustment="reacquire side before board"
                )
            return issue
        if not 100 <= self.view.x <= 210 or not -95 <= self.view.mm <= -35:
            return "unknown_left_pose"
        self.budget_mm = min(110.0, 15 - self.view.mm)
        return RoundTrip.launch(self, now)

    def observe(
        self, s: dict[str, Any], visible: bool, board_ns: int, now: int, wall: int
    ) -> str:
        delta: float = self.view.mm - self.origin
        if delta > self.budget_mm or self.view.x > 365:
            return "outside_left_approach"
        if not self.hold:
            self.loaded = self.loaded or s["measured_voltage"] <= -1.5
            if not visible and (delta < 5 or self.view.x < 215):
                return "unexpected_board"
            issue = self._bridge_progress(s, now, delta, TAPER_MM)
            if issue:
                return issue
            if (self.effective_since or now - self.since >= BREAKAWAY_NS) and s[
                "measured_voltage"
            ] > -1.5:
                return "traction_voltage_lost"
        return RoundTrip.observe(self, s, visible, board_ns, now, wall)
