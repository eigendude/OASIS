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

from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.train.coverage import Coverage
from oasis_control.train.cruise import RECOVERY_NS
from oasis_control.train.cruise import CruiseProgress
from oasis_control.train.cruise import open_segment
from oasis_control.train.drive import RouteDrive
from oasis_control.train.lap import LAP_NS
from oasis_control.train.lap import RUN_V
from oasis_control.train.lap import SECOND
from oasis_control.train.lap import Lap
from oasis_control.train.lap import LapView
from oasis_control.train.lap_score import Streak
from oasis_control.train.pace import MAX_MV
from oasis_control.train.pace import Pace
from oasis_control.train.pace import transfer_seconds
from oasis_control.train.placement import FRESH_NS
from oasis_control.train.placement import MIN_FRAMES
from oasis_control.train.placement import STABLE_NS
from oasis_control.train.reposition import FORWARD
from oasis_control.train.reposition import STOP_NS
from oasis_control.train.reposition import View


# Six leading occlusions delimit five flying intervals. The first includes
# the standing launch and never enters the interval statistics.
RETURNS: int = 6
# Registered panel pixels, unchanged from the six-crossing qualification
PARK_MIN: int = 385
PARK_MAX: int = 480
# Two Motor 01 observations, both in the registered rear coordinate.
# (leftward px/s, interpolated px after the first zero-duty status).
# L29's monotone sampling bracket is 35..69 px. L31's is 0..4 px.
# These are calibration points on the bridge, not a universal coast law.
SLOW: tuple[float, float] = (240.0, 3.4)
FAST: tuple[float, float] = (420.0, 49.5)
DISPATCH_S: float = 0.005
COMMAND_TO_ZERO_S: float = 0.030


def coast_px(speed: float) -> float:
    fraction = min(1.0, max(0.0, (speed - SLOW[0]) / (FAST[0] - SLOW[0])))
    return SLOW[1] + fraction * (FAST[1] - SLOW[1])


def stop_line(speed: float, age: float) -> float:
    """Round the decision to the nearest 15 Hz frame. Never wait past x480."""
    center = (PARK_MIN + PARK_MAX) / 2
    # Half a frame is solely a decision threshold, never predicted travel.
    lead = max(0.0, speed) * (age + DISPATCH_S + COMMAND_TO_ZERO_S + 1 / 30)
    return max(PARK_MAX, center + lead + coast_px(speed))


def forecast(x: int, speed: float, age: float) -> dict[str, float]:
    """Subtract disjoint exposure, dispatch, actuation and coast distances."""
    v = max(0.0, speed)
    decision = x - v * age
    request = decision - v * DISPATCH_S
    zero = request - v * COMMAND_TO_ZERO_S
    return {
        "decision_x": decision,
        "dispatch_ms": DISPATCH_S * 1000,
        "command_x": request,
        "command_to_zero_ms": COMMAND_TO_ZERO_S * 1000,
        "zero_x": zero,
        "post_zero_px": coast_px(v),
        "rest_x": zero - coast_px(v),
    }


class CrossingView(LapView):
    """Use fresh optical flow only while the rear panel is outside the crop."""

    def __init__(self, writer: str) -> None:
        super().__init__(writer)
        self.bridge: bool = False
        self.trailing: bool = False
        self.position: float = 0.0
        self.previous: int = 0
        self.start_x: int = 0

    def advancing_front(self) -> bool:
        """Confirm a corner approach before the optical handoff."""
        if not self.approach or self.trailing or self.bridge or len(self.window) < 3:
            return False
        a, b, c = list(self.window)[-3:]
        return (
            self.approach <= a[0] < b[0] < c[0] == self.stamp
            and 380 < self.x <= 460
            and 0 < a[1] - b[1] <= 50
            and 0 < b[1] - c[1] <= 50
            and a[1] - c[1] >= 8
        )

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
            predicted = self.position + dx
            front = m.get("front_x")
            # Optical flow follows the nearer roof and tiles. On the fast
            # approach they drift a few pixels per frame ahead of the rail.
            # Anchor to the supported leading rail while both are visible.
            # Ignore tile-only estimates and jumps to an interior feature.
            if (
                m.get("front_supported") is True
                and type(front) is int
                and 220 <= front < self.position
                # Fast roof flow leads the lower rail by up to a quarter
                # of a step. Correct only that direction, with a hard cap.
                and -4 <= front - predicted <= max(4.0, min(8.0, -dx / 4))
            ):
                predicted = front
            self.position = predicted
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
        self,
        writer: str,
        *,
        single: bool = False,
        park_after: int = 0,
        pace: Pace | None = None,
    ) -> None:
        super().__init__(writer)
        self.view: CrossingView = CrossingView(writer)
        if (
            type(park_after) is not int
            or not 0 <= park_after <= RETURNS
            or (park_after and single)
        ):
            raise ValueError("Invalid Station mission")
        self.mission: bool = bool(park_after)
        if pace:
            pace.validate_returns(park_after)
        self.drive: RouteDrive | None = None
        self.pace = pace
        self.rolling_v = pace.initial / 1000 if pace else RUN_V
        self.next_v = self.rolling_v
        self.proving_step: int = 0
        self.rail_until: int = 0
        self.rail_tail: float = 0.0
        self.drive_scans: list[float] = []
        self.last_drive_scan: int = 0
        self.prior_v = 0.0
        self.changing_until = 0
        self.braking: int = 0
        self.required: int = park_after or (1 if single else RETURNS)
        if single:
            self.success = "flyby_complete"
        self.score = Streak()
        self.edge: int = 0
        self.last: int = 0
        self.samples: int = 0
        self.verified: bool = False
        self.clear: int = 0
        self.last_progress: int = 0
        self.progress_x: int = 0
        self.cruise = CruiseProgress()
        self.coverage = Coverage()
        self.vision_lost: int = 0
        self.unknown: bool = False
        self.last_witness: int = 0
        self.unconfirmed_board: int = 0
        self.disputed: int = 0
        self.flash: int = 0
        self.renewed: int = 0

    @property
    def count(self) -> int:
        return self.score.count

    @property
    def target(self) -> float:
        if self.braking and not self.hold:
            return FORWARD
        if self.departed and not self.hold and (self.pace or self.drive):
            return self.rolling_v
        return super().target

    @property
    def goal(self) -> float:
        # A pending reduction may still have the previous duty on the wire.
        if self.departed:
            return max(self.rolling_v, self.prior_v)
        return super().goal

    def _allowed(self, request: float) -> bool:
        if (self.pace or self.drive) and self.departed:
            return request in (0, FORWARD, self.rolling_v, self.prior_v)
        return super()._allowed(request)

    def _pace_sample(self, interval: int | None) -> None:
        assert self.pace
        # A temporary climb setting is not next lap's baseline.
        base = self.rolling_v
        if self.drive and self.drive.trial == self.trial and self.drive.base:
            base = self.drive.base
        event = self.events[-1]
        event.update(
            motor=self.pace.motor,
            cruise_v=base,
            pace_lpm=self.pace.target / 1000 or None,
        )
        if interval is None:
            return
        if self.pace.steps:
            # Exit after each scored interval at the next setting. The first
            # interval through that change is kept but never scored.
            event["transition"] = self.count % 2 == 1
            updated = base
            if self.count < self.required and self.count % 2 == 0:
                updated = self.pace.steps[self.count // 2 - 1] / 1000
        else:
            updated = self.pace.update(round(1000 * base), interval) / 1000
        event.update(observed_lpm=60e9 / interval, estimate_v=updated)
        # The last arrival is already slowing to park. Never re-accelerate it.
        if self.count < self.required:
            self.next_v = updated
            event.update(next_cruise_v=updated)

    def _stop_line(self, wall: int) -> tuple[float, float]:
        # Only a matched, moving rear can establish a stop. The flow handoff
        # clears the front samples before the first rear observation.
        if not self.mission or len(self.view.window) < 2:
            return PARK_MAX, 0.0
        # Match the L29 speed convention over up to three rear intervals.
        recent = list(self.view.window)[-4:]
        (ta, a), (tb, b) = recent[0], recent[-1]
        speed = (a - b) * SECOND / (tb - ta)
        return stop_line(speed, (wall - tb) / SECOND), speed

    def _vision_event(self, phase: str, now: int) -> None:
        self.events.append(
            {
                "phase": phase,
                "trial": self.trial,
                "monotonic_ns": now,
                "camera_ns": self.view.stamp,
                "scan_ns": self.route.last,
                "section": self.route.stage,
                "returns": self.count,
                "gap_ns": max(0, now - self.vision_lost),
            }
        )

    def camera_error(self, now: int) -> str:
        # Check on every renewal as well as arrival. A new publication
        # cannot restart the budget or erase a gap between callbacks.
        if now >= self.view.until and not self.view.allow_delay:
            return "camera_timeout"
        if now >= self.view.until or self.view.lost_at or self.vision_lost:
            if not self.vision_lost:
                self.vision_lost = self.view.lost_at or self.view.until
                self._vision_event("vision_unavailable", now)
            if now - self.vision_lost >= RECOVERY_NS:
                return "vision_recovery_timeout"
            turn = (
                not self.start_clear
                and self.view.allow_delay
                and self.coverage.turn_covered(self.route.stage, self.rolling_v, now)
            )
            if (
                not turn
                and now >= self.coverage.fallback_until
                and not self.cruise.advancing(self.route.stage, now)
            ):
                return "vision_progress_unverified"
            if not turn and (
                self.start_clear
                or self.rolling_v > 2.785
                or not self.exit_time
                or not open_segment(
                    self.exit_time,
                    self.vision_lost,
                    now,
                    self.route.stage,
                    fast=self.rolling_v > 2.65,
                )
            ):
                return "vision_clearance_unverified"
            if now < self.view.until:
                self._vision_event("vision_restored", now)
                self.view.lost_at = self.vision_lost = 0
        return ""

    def expired(self, now: int) -> str:
        issue: str = super().expired(now)
        if issue or self.hold:
            return issue
        # Allow one missed crossing and a complete fresh circuit to
        # reacquire it. Never roll indefinitely without a witnessed return.
        if self.last_witness and now - self.last_witness >= 2 * LAP_NS:
            return "crossing_evidence_timeout"
        # At ~73 mm/s a moving panel traverses 3 px in under 25 ms.
        # Abort a stationary return well before the 3 s approach timeout.
        if self.last_progress and now - self.last_progress >= 500_000_000:
            return "crossing_no_progress"
        return ""

    def _advance(self, now: int) -> str:
        if (
            self.count != self.required
            or not self.view.trailing
            or not PARK_MIN <= self.view.x <= PARK_MAX
        ):
            return "final_pose_unknown"
        return super()._advance(now)

    def _braking_transition(self, request: float, now: int) -> bool:
        return bool(
            self.braking and now - self.braking < FRESH_NS and request == self.rolling_v
        )

    def _arrival(self, now: int, board_ns: int) -> str:
        if self.view.x > 460:
            return "early_occlusion"
        self.edge = self.last = board_ns
        self.samples = 1
        self.view.allow_exit = False
        self._enter("occlusion", now)
        self.events[-1]["board_ns"] = self.edge
        if self.mission and self.trial == self.required:
            # Only after the loaded bridge approach, route and moving front
            # all agree. Reduce to the proven launch target before handoff.
            self.braking = now
            self._enter("slow_approach", now)
            self.events[-1].update(target_v=FORWARD, park_after=self.required)
        return ""

    def _enter(self, phase: str, now: int) -> None:
        super()._enter(phase, now)
        event: dict[str, Any] = self.events[-1]
        event["returns"] = self.count
        if self.view.trailing:
            event["edge"] = "rear"
        elif self.view.bridge:
            event.update(edge="flow", x=None, position_mm=None)

    @property
    def measured_limit(self) -> float:
        if not self.departed or not self.forward:
            return super().measured_limit
        return max(super().measured_limit, self.rolling_v, self.rail_tail)

    def _verify_step(self, s: dict[str, Any], now: int, wall: int) -> str:
        """Check the actual step early on the departure straight in both roles."""
        if not self.proving_step:
            return ""
        elapsed: int = now - self.proving_step
        if elapsed >= transfer_seconds(self.rolling_v) * SECOND:
            return "unverified_cruise_step"
        scan: int = self.route.last
        if not (scan > self.last_drive_scan and 0 <= wall - scan < FRESH_NS):
            return ""
        self.last_drive_scan = scan
        count: int = int(s["duty_cycle"] * 1023)
        expected: int = int(self.rolling_v * MOTOR_DUTY_CYCLE_PER_VOLT * 1023)
        if (
            count != expected
            or s["requested_voltage"] != self.rolling_v
            or not s["feedback_fresh"]
            or self.route.idle
        ):
            self.drive_scans.clear()
            return ""
        self.drive_scans.append(s["measured_voltage"])
        # Three separate paired scans above the L87 median, after settling.
        # Require normal outbound progress and the original vision deadline.
        if (
            elapsed >= SECOND
            and len(self.drive_scans) >= 3
            and min(self.drive_scans[-3:]) > max(2.6065, self.rolling_v - 0.30)
            and self.route.stage == 1
            and now < self.view.until
            and self.view.away
            and not self.vision_lost
        ):
            self.events.append(
                {
                    "phase": "rolling_step_verified",
                    "monotonic_ns": now,
                    "target_v": self.rolling_v,
                    "pwm": count,
                    "rail_v": self.drive_scans[-3:],
                    "scan_ns": scan,
                    "elapsed_ns": elapsed,
                }
            )
            self.proving_step = 0
        return ""

    def observe(
        self, s: dict[str, Any], visible: bool, board_ns: int, now: int, wall: int
    ) -> str:
        if problem := self._verify_step(s, now, wall):
            return problem
        if now >= self.rail_until:
            self.rail_tail = 0.0
        if self.prior_v and now >= self.changing_until:
            self.prior_v = 0.0
        if (not self.edge and not self.unknown) or self.hold:
            # Only the off-camera, established constant-speed leg. Startup,
            # landmark transfers, stops and docking always need fresh vision.
            cruising = bool(
                self.exit_time
                and self.active
                and self.view.away
                and not self.hold
                and s["requested_voltage"] == s["ramped_voltage"] == self.rolling_v
                and s["duty_cycle"]
                and s["measured_voltage"] >= 1.5
            )
            self.view.allow_delay = cruising
            if cruising:
                self.cruise.sample(self.route.scan, now, wall)
            elif not self.view.lost_at and not self.vision_lost:
                self.cruise.reset()
            issue = super().observe(s, visible, board_ns, now, wall)
            # A detector miss under dark lighting is not a crossing. Only
            # off-camera, before the return sector, wait for one additional
            # independent board report. Do not rewrite the detector stream.
            if visible:
                self.unconfirmed_board = 0
            elif (
                issue == "unverified_return"
                and cruising
                and not self.entered
                and 0 < self.route.stage < 4
                and not self.route.idle
                and self.view.away
                and now < self.view.until
                and not self.vision_lost
            ):
                if not self.unconfirmed_board:
                    self.unconfirmed_board = board_ns
                    self._vision_event("unconfirmed_board", now)
                    self.events[-1].update(board_ns=board_ns)
                if board_ns == self.unconfirmed_board:
                    return ""
            # An observed front can reach the optical transfer even if the
            # detector never reports occlusion. Retain every safety check,
            # require the rear handoff and mark the crossing unscored.
            if (
                not issue
                and not self.edge
                and self.entered
                and self.view.x <= 320
                and visible
                and not self.hold
            ):
                self.unknown = True
                self.view.allow_exit = False
                self.view.begin()
                self._enter("handoff", now)
            if self.last_witness == 0 and self.launched:
                self.last_witness = self.launched
            return issue
        fail: str = self.expired(now)
        if fail or not self.view.recording:
            return fail or "camera_not_recording"
        if (
            not self._within_limits(s)
            or not s["duty_cycle"]
            or (
                s["requested_voltage"] != self.target
                and not self._braking_transition(s["requested_voltage"], now)
            )
            or s["measured_voltage"] < 1.5
        ):
            return "crossing_output"
        # L28 flashed clear one exposure before optical transfer, L21
        # during it. Allow one disputed sample with witnessed motion.
        # A second clear, lost landmark or lost flow still stops traction.
        if self.flash and not self.verified:
            # Only one isolated clear *after* a witnessed edge can be a
            # corner flash. Keep the original edge and require renewed
            # stable cover on the same continuous optical transfer.
            if visible and board_ns != self.flash:
                return "unstable_crossing"
            if not visible and board_ns > self.flash and not self.renewed:
                if board_ns - self.flash >= FRESH_NS:
                    return "unstable_crossing"
                self.renewed = board_ns
        elif self.disputed:
            if not visible:
                self.disputed = 0
            elif board_ns != self.disputed:
                return "unstable_crossing"
        elif (
            visible
            and not self.unknown
            and not self.verified
            and (self.view.bridge or self.view.advancing_front())
        ):
            if (
                self.view.bridge
                and self.samples >= MIN_FRAMES
                and self.last - self.edge >= STABLE_NS
                and 0 < board_ns - self.last < FRESH_NS
            ):
                self.flash = board_ns
                self.samples = 0
                self._enter("corner_flash", now)
                self.events[-1].update(board_ns=board_ns, original_edge=self.edge)
            else:
                self.disputed = board_ns
                self.unknown = True
                self._enter("disputed_edge", now)
        if self.clear:
            if not visible:
                return "unstable_departure"
            if self.view.away:
                # Retain pending meter halves, scan continuity, protection and
                # ownership. Only the next circuit's progress starts afresh.
                self._enter("rolling_exit", now)
                if self.next_v != self.rolling_v:
                    if self.next_v * 1000 > MAX_MV:
                        if (
                            not self.verified
                            or self.unknown
                            or not self.count
                            or self.count % 2
                            or now >= self.view.until
                            or self.vision_lost
                        ):
                            return "unwitnessed_speed_transfer"
                        self.proving_step = now
                        self.drive_scans.clear()
                        self.last_drive_scan = self.route.last
                    # Change setpoint only after leaving the optical transfer.
                    self.prior_v, self.rolling_v = self.rolling_v, self.next_v
                    # Allow the prior ramp to decay at 2 V/s plus a dispatch
                    # period, then retain only the filtered rail tail.
                    decay = max(0.0, self.prior_v - self.rolling_v) / 2
                    self.changing_until = now + FRESH_NS + int(decay * SECOND)
                    self.rail_until = self.changing_until + SECOND
                    self.rail_tail = self.prior_v
                    self.events[-1].update(
                        prior_v=self.prior_v, target_v=self.rolling_v
                    )
                self.route.stage = self.phase_index = 0
                self.route.shares.clear()
                self.entered = self.last_progress = self.edge = self.clear = 0
                self.verified = self.unknown = False
                self.samples = self.last = self.flash = self.renewed = 0
                self.cruise.reset()
                self.trial += 1
                self.exit_time = self.began = now
                self.until = now + LAP_NS
                return ""
        elif (
            visible
            and (not self.flash or self.verified)
            and (not self.unknown or (self.verified and self.view.x <= 260))
        ):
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
            self._confirmed_clear(False, board_ns)
            if (
                not visible
                and not self.unknown
                and board_ns > max(self.last, self.flash)
            ):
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
            and (
                self.unknown
                or (
                    self.samples >= MIN_FRAMES
                    and (not self.flash or self.renewed > self.flash)
                    and self.last - (self.renewed or self.edge) >= STABLE_NS
                )
            )
            and self.view.start_x - self.view.x >= 8
        ):
            # The front approach has succeeded. Bound the remaining travel
            # from verified rear motion to left exit separately (about
            # 500 px at 180 px/s, with margin for the incline).
            self.entered = 0
            self.until = min(self.until, now + 4 * SECOND)
            self.verified = True
            if self.unknown:
                self.score.append(None)
                self._enter("unknown_crossing", now)
                # A requested number of circuits never authorizes extra
                # circuits to repair the score.
                return "mission_crossing_unknown" if self.mission else ""
            interval = self.score.append(self.edge)
            self.last_witness = now
            self._enter("moving_return", now)
            self.events[-1].update(
                board_ns=self.edge,
                interval_ns=interval,
            )
            if self.pace:
                self._pace_sample(interval)
        if self.count != self.required:
            return ""
        line, speed = self._stop_line(wall)
        if self.view.x <= line:
            if self.view.x < 400 or visible:
                return "stop_window_missed"
            self.hold = True
            self.until = now + STOP_NS
            self._enter("arrival_stop", now)
            if self.mission:
                self.events[-1].update(
                    prediction=forecast(
                        self.view.x, speed, (wall - self.view.stamp) / SECOND
                    ),
                    measured_v=s["measured_voltage"],
                    stop_line_px=line,
                    speed_px_s=speed,
                    decision_ns=wall,
                    frame_age_ns=wall - self.view.stamp,
                    park_after=self.required,
                )
        return ""
