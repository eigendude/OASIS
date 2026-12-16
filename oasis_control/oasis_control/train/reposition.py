################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Independent evidence and stop decisions for bounded station round trips."""

from __future__ import annotations

import json
import math
from collections import deque
from typing import Any

from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.train import topics
from oasis_control.train.initialization import ZERO_VOLTS
from oasis_control.train.placement import FRESH_NS
from oasis_control.train.record import Record


MOTION: str = "/oasis/station/boxcar_motion"
# MP publishes metadata and Station receives it on different host clocks.
# Limit inversions to 1 ms. Exposure and receipt are both on Station.
MAX_PUBLICATION_SKEW_NS: int = 1_000_000
# Fixed targets in V for the station bridge. Reduce downhill overrun and
# leave 50 mV below the measured envelope on the uphill command. Feedback
# has an independent cutoff and no failure can raise either target.
FORWARD: float = 2.2
REVERSE: float = -2.95
# Per-feeder RMS limits in A for this experiment, matching the initial
# shadow review levels. Neither a rating nor an estimate of motor current.
LOAD_LIMIT: dict[str, float] = {topics.METERS[0]: 0.45, topics.METERS[1]: 0.30}
# Four consecutive 10 Hz reports span about 300 ms. Allow 60 ms of jitter
# between reports and require progress beyond the 3 mm rollback allowance.
LOAD_COUNT: int = 4
LOAD_GAP_NS: int = 160_000_000
PROGRESS_MM: float = 3.0
# Both budgets include their full ramp, independently from each leg start
LEG_NS: int = 5_000_000_000
# Two seconds of low voltage and steady images, with at most five seconds
# total to establish rest, agree on the next leg or abort
REST_NS: int = 2_000_000_000
STOP_NS: int = 5_000_000_000
# Three rectified pixels of spread allow the 2 px jitter seen at rest
JITTER: int = 3
# Allow 60 ms scheduler margin at 1 V/s. Retain the Phase 2C measured cap
MARGIN: float = 0.06
CEILING: float = 3.0


class View:
    """One trusted edge publisher. Never treat missing pixels as rest."""

    def __init__(self, writer: str) -> None:
        self.writer: str = writer
        self.until: int = 0
        self.stamp: int = 0
        self.crc: int = -1
        self.x: int = 0
        self.mm: float = 0
        self.recording: bool = False
        # Only a rolling flight may declare a temporary loss of vision.
        # Keep the actual exposure deadline even while no pose is usable.
        self.allow_delay: bool = False
        self.waiting: bool = False
        self.lost_at: int = 0
        self.overlap_since: int = 0
        self.window: deque[tuple[int, int]] = deque()

    def update(
        self, rec: Record, now: int, locked: bool, *, pending: bool = False
    ) -> str:
        try:
            m: dict[str, Any] = json.loads(rec.message["data"])
            stamp: int = m["stamp_ns"]
            crc: int = m["fingerprint"]
            source: int = rec.source_ns or 0
            # Check continuous delivery at DDS. A queued frame must itself
            # still be fresh at dispatch and again at every voltage renewal
            receipt: int = rec.dds_received_ns or rec.received_ns
            if (
                rec.publisher != self.writer
                or type(stamp) is not int
                or not self.stamp < stamp <= receipt <= rec.received_ns
                or not stamp <= source <= rec.received_ns
                or source - receipt > MAX_PUBLICATION_SKEW_NS
                or type(crc) is not int
                or crc == self.crc
            ):
                return "invalid_camera_stream"
            late = rec.received_ns - stamp >= FRESH_NS
            gap = self.stamp and receipt - self.stamp >= FRESH_NS
            if pending and (late or gap):
                self.overlap_since = 0
                self.window.clear()
                self.waiting = True
                if late:
                    # Preserve the original timestamp and identity, but never
                    # turn a delayed frame into a pose or a fresh deadline.
                    self.stamp, self.crc, self.until = stamp, crc, 0
                    self.recording = False
                    return ""
            elif late or (locked and gap):
                if not self.allow_delay:
                    return "invalid_camera_stream"
                self.lost_at = self.lost_at or self.until
            self.stamp = stamp
            self.crc = crc
            self.until = now + FRESH_NS - (rec.received_ns - stamp)
            self.recording = m["recording"] is True
            # No stale pose, direction, or rolling exit may enter control.
            if late:
                self.window.clear()
                return ""
            return self._point(m, locked)
        except (KeyError, ValueError, TypeError, OverflowError):
            return "invalid_camera_sample"

    def _point(self, m: dict[str, Any], locked: bool) -> str:
        stamp: int = self.stamp
        x: int = m["x"]
        mm: float = m["mm"]
        if (
            type(x) is not int
            or not 35 <= x < 610
            or not isinstance(mm, (float, int))
            or not math.isfinite(mm)
            or abs(mm) > 200
        ):
            self.overlap_since = 0
            self.window.clear()
            return "edge_lost" if locked else ""
        if locked and abs(x - self.x) > 50:
            return "edge_jump"
        # Optional calibrated sightline to the first column. Never use
        # a missing or implausible projection to admit a shallow start.
        overlap: Any = m.get("left_cell_overlap_mm")
        if type(overlap) in (float, int) and 3 <= overlap <= 150:
            self.overlap_since = self.overlap_since or stamp
        else:
            self.overlap_since = 0
        self.x = x
        self.mm = mm
        self.window.append((stamp, x))
        while len(self.window) > 1 and self.window[1][0] <= stamp - REST_NS:
            self.window.popleft()
        return ""

    def still(self, after: int = 0) -> bool:
        # Require at least 24 distinct frames in two seconds at nominal 15 Hz
        pixels: list[int] = [x for t, x in self.window if t >= after]
        return (
            len(pixels) >= 24
            and self.stamp - max(after, self.window[0][0]) >= REST_NS
            and max(pixels) - min(pixels) <= JITTER
        )


class RoundTrip:
    """A camera-confirmed sequence within one exclusively owned session."""

    success: str = "repositioned"

    def __init__(self, batch: int, writer: str) -> None:
        if not 0 <= batch <= 5 or not writer:
            raise ValueError("Need a camera and zero to five preapproved trials")
        self.batch: int = batch
        self.view: View = View(writer)
        self.start_clear: bool = False
        self.trial: int = 1
        self.phase: str = "positioning"
        self.forward: bool = True
        self.hold: bool = False
        self.since: int = 0
        self.zero: int = 0
        self.rest: int = 0
        self.clear_stamp: int = 0
        self.origin: float = 0
        self.progress: float = 0
        self.boundary: float | None = None
        self.active: bool = False
        self.vote: str = ""
        self.agreed: bool = False
        self.await_release: bool = False
        self.until: int = 0
        self._load: dict[str, deque[tuple[int, float]]] = {
            topic: deque(maxlen=LOAD_COUNT) for topic in topics.METERS
        }
        self.events: list[dict[str, Any]] = []

    @property
    def goal(self) -> float:
        return FORWARD if self.forward else REVERSE

    @property
    def target(self) -> float:
        return 0.0 if self.hold else self.goal

    @property
    def final_vote(self) -> bool:
        return not self.forward and self.trial >= self.batch

    def _allowed(self, request: float) -> bool:
        return request in (0, self.goal)

    def _stop_reason(self, visible: bool, now: int, measured: float) -> str:
        return ""

    def _enter(self, phase: str, now: int) -> None:
        self.phase = phase
        self.since = now
        self.events.append(
            {
                "trial": self.trial,
                "phase": phase,
                "x": self.view.x,
                "position_mm": self.view.mm,
                "camera_ns": self.view.stamp,
                "monotonic_ns": now,
            }
        )

    def launch(self, now: int) -> str:
        if not 100 <= self.view.x <= 565:
            return "initial_position_outside_view"
        return self._start_at_rest(now)

    def _start_at_rest(self, now: int) -> str:
        if not self.view.still() or self.view.until <= now or not self.view.recording:
            return "initial_rest_unverified"
        self._begin(now)
        return ""

    def _begin(self, now: int) -> None:
        self.hold = self.active = self.agreed = False
        self.vote = ""
        self.origin = self.view.mm
        self.progress = 0
        self.rest = self.zero = self.clear_stamp = 0
        for samples in self._load.values():
            samples.clear()
        self.until = now + LEG_NS
        self._enter("forward" if self.forward else "reverse", now)

    def load_stop(self, topic: str, stamp: int, current: float) -> str:
        """Check one validated RMS sample against camera progress on this leg."""
        if self.hold or not self.active:
            return ""
        samples: deque[tuple[int, float]] = self._load[topic]
        if samples and stamp - samples[-1][0] > LOAD_GAP_NS:
            samples.clear()
        if current <= LOAD_LIMIT[topic]:
            samples.clear()
            return ""
        # Evidence enforces strictly increasing headers per source. Use
        # only camera observations already available at each meter callback.
        samples.append((stamp, self.view.mm))
        if len(samples) == LOAD_COUNT:
            travel: float = samples[0][1] - self.view.mm
            if (travel if self.forward else -travel) < PROGRESS_MM:
                return "high_load_no_progress:" + topic
        return ""

    def camera_error(self, now: int) -> str:
        return "camera_timeout" if now >= self.view.until else ""

    def expired(self, now: int) -> str:
        if self.until and now >= self.until:
            return self.phase + "_timeout"
        return self.camera_error(now)

    def _within_limits(self, s: dict[str, Any]) -> bool:
        sign: int = 1 if self.forward else -1
        goal: float = self.goal
        request: float = s["requested_voltage"]
        ramp: float = s["ramped_voltage"]
        measured: float = s["measured_voltage"]
        return not (
            not self._allowed(request)
            or not math.isclose(s["limited_voltage"], request, abs_tol=1e-7)
            or not 0 <= sign * ramp <= abs(goal) + 1e-6
            or not math.isclose(
                s["duty_cycle"], ramp * MOTOR_DUTY_CYCLE_PER_VOLT, abs_tol=1e-6
            )
            or not -ZERO_VOLTS <= sign * measured <= CEILING
        )

    def observe(
        self, s: dict[str, Any], visible: bool, board_ns: int, now: int, wall: int
    ) -> str:
        fail: str = self.expired(now)
        if fail or not self.view.recording:
            return fail or "camera_not_recording"
        if not self._within_limits(s):
            return "outside_leg_limits"
        sign: int = 1 if self.forward else -1
        elapsed: int = now - self.since
        request: float = s["requested_voltage"]
        ramp: float = s["ramped_voltage"]
        measured: float = s["measured_voltage"]
        delta: float = sign * (self.origin - self.view.mm)
        # Allow 3 mm of jitter, then reject wrong direction or rolling back
        if delta < self.progress - PROGRESS_MM:
            return "unexpected_motion"
        self.progress = max(delta, self.progress)
        # Conservative travel limits in mm. The 183 mm first clearance
        # includes coast. A return needs only the overrun and detector margin
        if delta > (205 if self.forward else 120):
            return "displacement_limit"
        if not self.hold:
            if abs(ramp) > elapsed * 1e-9 + MARGIN:
                return "excessive_slew"
            if s["duty_cycle"]:
                self.active = True
            if visible == self.forward:
                if not self.active:
                    return "unexpected_board"
                self.hold = True
                self.until = now + STOP_NS
                self._enter("clear_stop" if self.forward else "placed_stop", now)
            elif self.active and request:
                return self._stop_reason(visible, now, measured)
            elif self.active and not request:
                # Status and visibility are independent DDS streams. Never
                # renew a moving setpoint on an unexplained loss of output
                return "unexpected_zero"
            elif not self.active and delta > 3:
                return "motion_before_output"
            return ""
        powered: bool = bool(request or ramp or s["duty_cycle"])
        return self._settle(s, visible, board_ns, now, wall, powered, delta)

    @property
    def stop_visible(self) -> bool:
        return self.forward

    def _settle(
        self,
        s: dict[str, Any],
        visible: bool,
        board_ns: int,
        now: int,
        wall: int,
        powered: bool,
        delta: float,
    ) -> str:
        elapsed: int = now - self.since
        measured: float = s["measured_voltage"]
        if visible != self.stop_visible:
            # At the return edge a single clear report can arrive after
            # zero duty while the car coasts into view. Keep zero latched.
            # Count distinct board publications, not status callbacks.
            if (
                self.stop_visible
                or powered
                or not self.zero
                or self.rest
                or elapsed >= FRESH_NS
                or self.clear_stamp not in (0, board_ns)
            ):
                return "unstable_board"
            self.clear_stamp = board_ns
            return ""
        if powered:
            if self.zero or elapsed >= FRESH_NS:
                return "stop_not_acknowledged"
            return ""
        if not self.zero:
            self.zero = wall
        if abs(measured) > ZERO_VOLTS:
            return "voltage_returned" if self.rest else ""
        if not self.rest:
            self.rest = wall
        # Wait a full second for coasting and camera transit, then require
        # displacement in the intended direction before accepting the edge
        if elapsed >= 1_000_000_000 and delta < 5:
            return "motion_unverified"
        if self.vote and not self.view.still(self.rest):
            return "rest_lost"
        if not self.view.still(self.rest):
            return ""
        if not self.stop_visible:
            # Do not use a displaced or inconsistent final pose as a launch
            if not s["placement_stable"] or not 100 <= self.view.x <= 565:
                return "invalid_final_position"
            if self.boundary is not None and abs(self.view.mm - self.boundary) > 15:
                return "placement_drift"
            self.boundary = self.view.mm
        if not self.vote:
            self.vote = self._vote_name()
            self._enter("rest_verified", now)
        if not self.agreed or self.await_release:
            return ""
        return self._advance(now)

    def _vote_name(self) -> str:
        return f"{self.trial}-{self.phase}"

    def _advance(self, now: int) -> str:
        if not self.forward:
            self._enter("trial_complete", now)
            if self.trial >= max(1, self.batch):
                return "repositioned"
            self.trial += 1
        self.forward = not self.forward
        self._begin(now)
        return ""
