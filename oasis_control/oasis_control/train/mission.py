################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Bound one rightward correction after an interrupted covered launch."""

from __future__ import annotations

from typing import Any

from oasis_control.train import topics
from oasis_control.train.bridge_load import Feeder
from oasis_control.train.drive import COUNTS
from oasis_control.train.flying import PARK_MAX
from oasis_control.train.flying import Flying
from oasis_control.train.initialization import ZERO_VOLTS
from oasis_control.train.lap import RUN_V
from oasis_control.train.lap import SECOND
from oasis_control.train.lap import Route
from oasis_control.train.placement import FRESH_NS
from oasis_control.train.reposition import FORWARD
from oasis_control.train.reposition import MARGIN
from oasis_control.train.reposition import PROGRESS_MM
from oasis_control.train.reposition import REVERSE
from oasis_control.train.reposition import STOP_NS
from oasis_control.train.reposition import RoundTrip


class StationMission(Flying):
    """One interruption, two witnessed zeroes and one fresh departure."""

    used: bool = False
    correcting: bool = False
    loss_mm: float = 0.0
    check_load_since: int = 0

    early_cruise: bool = False
    load_stamp: int = 0

    release_x: int = 0

    def launch(self, now: int) -> str:
        if not self.release_x or self.used:
            return super().launch(now)
        if not (
            self.mission
            and (self.required == 1 or self.pace is not None)
            and 450 < self.release_x <= PARK_MAX
            and abs(self.view.x - self.release_x) <= 3
            and 450 < self.view.x <= PARK_MAX
            and self.view.plan
            and not self.view.plan.deep
        ):
            return "recovery_pose_lost"
        self.used = self.correcting = self.bridge_load = True
        self.forward = False
        issue = self._start_at_rest(now)
        if not issue:
            self.check_load_since = now
            self.events[-1].update(
                target_v=REVERSE,
                stop_mm=6,
                limit_x=510,
                adjustment="back away from loaded start",
            )
        return issue

    def _loaded_start(
        self, s: dict[str, Any], visible: bool, now: int, wall: int
    ) -> None:
        # L49 stayed loaded near the right parking boundary at the
        # launch plateau. Finish the existing ramp to cruise there.
        # Never restart the no-progress clock or invent a departure.
        stamp, station, far = self.route.scan
        if self.early_cruise or not (
            self.mission
            and (self.required == 1 or self.pace is not None)
            and not self.used
            and self.active
            and not self.hold
            and self.phase == "forward"
            and self.forward
            and not self.departed
            and not visible
            and self.view.plan
            and not self.view.away
            and now < self.view.until
            and (
                450 < self.view.x <= PARK_MAX
                or (
                    self.drive
                    and self.drive.launch_count >= int(FORWARD * COUNTS)
                    and 385 <= self.view.x <= PARK_MAX
                )
            )
            and self.progress < PROGRESS_MM
            and s["requested_voltage"] == FORWARD
            and s["ramped_voltage"] >= (1.7 if self.drive else 1.9)
            and s["measured_voltage"] >= 1.5
            and 0 <= wall - stamp < FRESH_NS
            and station >= 0.14
            and far >= 0.074
        ):
            self.load_stamp = 0
            return
        if stamp == self.load_stamp:
            return
        if 50_000_000 <= stamp - self.load_stamp <= 160_000_000 and self.load_stamp:
            self.early_cruise = True
            self.events.append(
                {
                    "phase": "loaded_start",
                    "trial": self.trial,
                    "monotonic_ns": now,
                    "camera_ns": self.view.stamp,
                    "x": self.view.x,
                    "scan_ns": stamp,
                    "station_a": station,
                    "far_a": far,
                    "target_v": RUN_V,
                    "prior_progress_mm": self.progress,
                    "adjustment": "early cruise under witnessed launch load",
                }
            )
        self.load_stamp = stamp

    def can_pause(self, now: int, visible: bool) -> bool:
        # L30 and L34 lost previously present load on the Station bridge.
        # Never reverse on a circuit, outside the view, or on a second loss.
        return bool(
            self.mission
            and not self.used
            and not self.early_cruise
            and self.active
            and not self.hold
            and not visible
            and self.phase == "forward"
            and not self.departed
            and self.forward
            and self.trial == 1
            and not self.count
            and 0 < now - self.launched < 3 * SECOND
            and now < self.view.until
            and self.view.recording
            and not self.view.away
            and self.view.plan
            and 270 <= self.view.x <= 450
            and -15 <= self.view.mm <= 60
        )

    def needs_nudge(self, now: int, loaded: bool) -> bool:
        return bool(
            self.correcting
            and not self.forward
            and self.active
            and not self.hold
            and not loaded
            and self.progress < PROGRESS_MM
            and self.view.recording
            and now < self.view.until
            and abs(self.view.mm - self.origin) < PROGRESS_MM
        )

    def pause(self, now: int, stamp: int, station: float, far: float) -> None:
        self.used = self.correcting = self.hold = True
        self.loss_mm = self.view.mm
        self.until = now + STOP_NS
        self._enter("bridge_interruption", now)
        self.events[-1].update(
            scan_ns=stamp,
            station_a=station,
            far_a=far,
            prior_progress_mm=self.progress,
            target_v=0.0,
        )

    @property
    def final_vote(self) -> bool:
        return not self.correcting

    @property
    def goal(self) -> float:
        if self.early_cruise and not self.departed and not self.correcting:
            return RUN_V
        return REVERSE if self.correcting and not self.forward else super().goal

    def _allowed(self, request: float) -> bool:
        if self.correcting:
            return request in (0, self.goal)
        return super()._allowed(request)

    def expired(self, now: int) -> str:
        if self.correcting:
            return RoundTrip.expired(self, now) or self._bridge_timeout(now)
        return super().expired(now)

    def _enter(self, phase: str, now: int) -> None:
        if self.correcting and phase == "rest_verified":
            phase = "correction_rest"
        super()._enter(phase, now)

    def _new_leg(self) -> None:
        self.route = Route()
        self.feeders = {topic: Feeder() for topic in topics.METERS}
        self.loaded = False
        self.effective_since = self.advance_since = 0
        self.advance_mm = 0.0
        self.boundary = None

    def _advance(self, now: int) -> str:
        if not self.correcting:
            return super()._advance(now)
        if not self.view.plan or self.view.plan.deep:
            return "recovery_pose_lost"
        if self.forward:
            if not 265 <= self.view.x <= 455:
                return "recovery_pose_lost"
            self._new_leg()
            self.forward = False
            self.bridge_load = True
            self._begin(now)
            self.check_load_since = now
            self.events[-1].update(target_v=REVERSE, limit_mm=70, stop_x=435)
            return ""
        if not 420 <= self.view.x <= 510:
            return "recovery_pose_lost"
        self._enter("repositioned_for_departure", now)
        self._new_leg()
        self.bridge_load = self.correcting = False
        self.forward = True
        self.last_witness = 0
        self.check_load_since = now
        return self.launch(now)

    def observe(
        self, s: dict[str, Any], visible: bool, board_ns: int, now: int, wall: int
    ) -> str:
        if not self.correcting:
            reason = super().observe(s, visible, board_ns, now, wall)
            if not reason:
                self._loaded_start(s, visible, now, wall)
            return reason
        if issue := self.expired(now):
            return issue
        if not self.view.recording or visible or not self.view.plan:
            return "recovery_pose_lost"
        if not self._within_limits(s):
            return "outside_leg_limits"
        delta = self.view.mm - self.origin
        if self.forward:
            # This vote only establishes rest in the same covered pose.
            # The reverse leg must independently witness actual travel.
            if abs(self.view.mm - self.loss_mm) > 4:
                return "recovery_pose_lost"
        elif delta > (14 if self.release_x else 70) or self.view.x > 510:
            return "displacement_limit"
        elif delta < self.progress - PROGRESS_MM:
            return "unexpected_motion"
        if self.hold:
            powered = bool(
                s["requested_voltage"] or s["ramped_voltage"] or s["duty_cycle"]
            )
            if not self.forward:
                return self._settle(s, visible, board_ns, now, wall, powered, delta)
            if powered:
                if self.zero or now - self.since >= FRESH_NS:
                    return "stop_not_acknowledged"
                return ""
            self.zero = self.zero or wall
            if abs(s["measured_voltage"]) > ZERO_VOLTS:
                return "voltage_returned" if self.rest else ""
            self.rest = self.rest or wall
            if not s["placement_stable"] or not self.view.still(self.rest):
                return "rest_lost" if self.vote else ""
            if not self.vote:
                self.vote = self._vote_name()
                self._enter("interruption_rest", now)
            return self._advance(now) if self.agreed else ""
        if abs(s["ramped_voltage"]) > (now - self.since) / SECOND + MARGIN:
            return "excessive_slew"
        if s["duty_cycle"]:
            self.active = True
        if not self.active and delta >= PROGRESS_MM:
            return "motion_before_output"
        if self.active and not s["requested_voltage"]:
            return "unexpected_zero"
        if issue := self._bridge_progress(s, now, delta, PROGRESS_MM):
            return issue
        self.progress = max(self.progress, delta)
        if self.active and self.view.x >= 435 and delta >= 6:
            self.hold = True
            self.until = now + STOP_NS
            self._enter("correction_stop", now)
        return ""
