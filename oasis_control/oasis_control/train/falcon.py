################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Registered Falcon-to-Station overlap on the last curve."""

from __future__ import annotations

import json
from typing import Any

from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.train.bridge_load import PROGRESS_NS
from oasis_control.train.coverage import arc_index
from oasis_control.train.coverage import front_gap
from oasis_control.train.coverage import front_seat
from oasis_control.train.coverage import return_body_matches
from oasis_control.train.flying import Flying
from oasis_control.train.lap import BREAKAWAY_NS
from oasis_control.train.lap import RUN_V
from oasis_control.train.placement import FRESH_NS
from oasis_control.train.placement import obsolete_exposure
from oasis_control.train.reposition import FORWARD
from oasis_control.train.reposition import REST_NS
from oasis_control.train.reposition import RoundTrip
from oasis_control.train.wall import WallReturn


FALCON = "/oasis/falcon/boxcar_motion"


def decode(data: str, source: int, wall: int) -> dict[str, Any]:
    m = json.loads(data)
    if not (
        isinstance(m, dict)
        and m["landmark"] == "station-curve"
        and all(
            type(m[k]) is int
            for k in ("x", "y", "end", "stamp_ns", "fingerprint", "pixels")
        )
        and 0.90 <= m["tag"] <= 1
        and m["pixels"] >= 150
        and 0 < m["stamp_ns"] <= source <= wall
        and wall - m["stamp_ns"] < FRESH_NS
        and isinstance(m["source"], str)
        and m["source"]
    ):
        raise ValueError
    return m


class FalconReturn(WallReturn):
    """A forward-only restart very near the Station front-rail acquisition."""

    last_turn = True
    earliest_ns = 0
    camera = ""
    # Only between observations at the registered curve, never for
    # admitting a launch or reading coordinates. At 400 mm/s 80 ms
    # adds 32 mm, within the witnessed overlap before the print.
    overlap_ns = 80_000_000
    arc = False
    front_start = False

    def expired(self, now: int) -> str:
        if self.exit_time or not self.began or self.hold:
            return super().expired(now)
        issue = Flying.expired(self, now)
        if issue:
            return issue
        if not self.active and not self._launch_progress():
            # The other role may still be waiting for its independently
            # witnessed rest. The driver cannot launch on an old image.
            return ""
        if now >= self.fresh_until + self.overlap_ns or now >= self.view.until:
            return "curve_overlap_exhausted"
        if self.arc and self._launch_progress():
            return (
                "forward_no_progress" if now - self.last_advance >= 600_000_000 else ""
            )
        if now - self.began >= 3_750_000_000 and (
            now - self.last_advance >= FRESH_NS or now - self.began >= 4_750_000_000
        ):
            return "forward_no_progress"
        return ""

    def wall_frame(
        self, writer: str, data: str, source: int, wall: int, now: int
    ) -> str:
        if self.exit_time:
            return ""
        if not self.hallway or writer != self.hallway:
            return "wrong_falcon_writer"
        try:
            candidate = json.loads(data)
            if isinstance(candidate, dict) and obsolete_exposure(
                candidate.get("stamp_ns"), self.stamp, wall
            ):
                return ""
            m = decode(data, source, wall)
            stamp, crc, x = m["stamp_ns"], m["fingerprint"], m["end"]
            if (
                stamp <= self.stamp
                or crc == self.fingerprint
                or not 270 <= x <= 315
                or (self.camera and self.camera != m["source"])
            ):
                raise ValueError
            if not self.launched and not (
                308 <= x <= 313
                and 354 <= m["x"] <= 359
                and 247 <= m["y"] <= 251
                and 0.89 <= m["match"] <= 1
            ):
                raise ValueError
        except (KeyError, TypeError, ValueError):
            self.window.clear()
            return "falcon_landmark_unverified" if self.launched else ""
        if now >= self.fresh_until + self.overlap_ns or stamp - self.stamp >= FRESH_NS:
            self.window.clear()
        self.camera = m["source"]
        self.stamp, self.fingerprint, self.fresh_until = (
            stamp,
            crc,
            now + FRESH_NS - (wall - stamp),
        )
        if self.launched:
            delta = self.anchor - x
            if (
                delta < self.high_water - 3
                or self.current - x > 12
                or (not self.active and delta > 3)
            ):
                return "unexpected_motion"
            if delta > self.high_water:
                self.advances += 1
                self.last_advance = now - (wall - stamp)
                self.high_water = delta
        else:
            self.window.append((stamp, x))
            while len(self.window) > 1 and stamp - self.window[1][0] >= REST_NS:
                self.window.popleft()
        self.current = x
        return ""

    def launch(self, now: int) -> str:
        issue = super().launch(now)
        if not issue:
            self.sign = -1
            self.rolling_v = self.next_v = FORWARD
            self.until = now + 8_000_000_000
            self.events[-1].update(edge="falcon", end_y=self.anchor)
        return issue

    def _load_witness(self) -> bool:
        return True

    def _launch_progress(self) -> bool:
        return bool(self.exit_time) or (self.advances >= 2 and self.high_water >= 4)

    def observe(
        self, s: dict[str, Any], visible: bool, board_ns: int, now: int, wall: int
    ) -> str:
        self._observed_at = now
        if (
            self.curve_load
            and not self.front_start
            and not self.taper
            and (
                self._launch_progress()
                or (not self.drive and now - self.began >= BREAKAWAY_NS)
            )
            and (not self.drive or (self.view.approach and now < self.fresh_until))
        ):
            self.taper = now
            self._enter("curve_taper", now)
        if self.exit_time:
            return super().observe(s, visible, board_ns, now, wall)
        issue = self.expired(now)
        if issue:
            return issue
        # Hold the proven launch profile until the monitored front is in
        # view. Never infer a lap from this partial return.
        if (
            not self._within_limits(s)
            or s["ramped_voltage"] > (now - self.began) * 1e-9 + 0.06
        ):
            return "outside_leg_limits"
        if (
            not visible
            or not self.view.recording
            or not (self.view.away or self.view.approach)
        ):
            return "unexpected_curve_scene"
        if s["duty_cycle"]:
            self.active = True
            if now >= self.fresh_until + self.overlap_ns:
                return "curve_overlap_exhausted"
        if self.active and not s["requested_voltage"]:
            return "unexpected_zero"
        self.loaded = self.loaded or s["measured_voltage"] >= 1.5
        stamp, station, far = self.route.scan
        if (
            self.active
            and not self.curve_load
            and self._load_witness()
            and not self._launch_progress()
            and 1.5 <= s["measured_voltage"]
            and now - self.began < BREAKAWAY_NS
            and not self.route.idle
            and 0 <= wall - stamp < FRESH_NS
            and station >= 0.15
            and far >= 0.075
            and 0.53 <= station / (station + far) <= 0.70
            and now < self.fresh_until
        ):
            self.curve_load = True
            self._enter("curve_load", now)
            self.events[-1].update(
                scan_ns=stamp, station_a=station, far_a=far, target_v=self.goal
            )
        if self.view.approach and self._launch_progress() and now < self.fresh_until:
            if not (
                self.active
                and self.loaded
                and s["measured_voltage"] >= 1.5
                and not self.route.idle
                and 0 <= wall - self.route.last < FRESH_NS
                and (not self.arc or 55 <= self.current <= 70)
                and (400 if self.front_start else 440) <= self.view.x <= 600
                and now < self.view.until
            ):
                return "unverified_curve_handoff"
            # Handoff ends the eight-second curve budget. Charge only
            # the remaining approach to the independent arrival watchdog.
            self.until = now + 3_000_000_000
            self.exit_time = now
            self.departed = board_ns
            self.route.stage = 4
            self._enter("curve_handoff", now)
            self.events[-1].update(
                falcon_ns=self.stamp,
                front=self.view.x,
                **(
                    {"arc_index": self.current}
                    if self.arc
                    else ({} if self.front_start else {"end_y": self.current})
                ),
            )
            return Flying.observe(self, s, visible, board_ns, now, wall)
        if (self.current > 70 if self.arc else self.high_water > 23) or (
            self.view.approach and self.view.x < (400 if self.front_start else 460)
        ):
            return "station_handoff_missing"
        return ""


class FalconArcReturn(FalconReturn):
    """Observed forward recovery from the outer arc to the Station camera."""

    arc = True
    # L84 and R51 rested at 29 and 30. Archived transits from these seats
    # reached 55 without skipping more than two indices. Keep the
    # existing transfer window, progress checks and landing deadline.
    # At 56, six passes first showed a Station rail at 65–66. Never
    # generalize that separate landing to the intervening blind poses.
    # R66 coasted to 64. First Station rail at 65–66, then full
    # progress at 68 still precedes the hard handoff boundary at 70.
    # L67, L80 and L81 traverse 31–48 in overlapping registered views.
    # R53 traversed this arc under recovery power. Require the same
    # stable index throughout the rest window, even between neighbors.
    seats = (*range(24, 49), 56, 64)

    def rest_ready(self, now: int) -> bool:
        # READY triggers recording. WallReturn.launch requires that
        # acknowledgement before any voltage can be requested.
        return (
            self.view.away
            and not self.view.approach
            and min(self.view.until, self.fresh_until) > now
            and len(self.window) >= 24
            and self.stamp - self.window[0][0] >= REST_NS
            and all(x == self.current for _, x in self.window)
        )

    def launch(self, now: int) -> str:
        issue = super().launch(now)
        if not issue:
            self.sign = 1
            self.events[-1].pop("end_y", None)
            self.events[-1].pop("wall_x", None)
            self.events[-1].update(edge="arc", arc_index=self.anchor)
        return issue

    def wall_frame(
        self, writer: str, data: str, source: int, wall: int, now: int
    ) -> str:
        if self.exit_time:
            return ""
        if not self.hallway or writer != self.hallway:
            return "wrong_falcon_writer"
        try:
            m = json.loads(data)
            stamp = m["stamp_ns"]
            if obsolete_exposure(stamp, self.stamp, wall):
                return ""
            if (
                type(stamp) is not int
                or not 0 < stamp <= source <= wall
                or self.camera
                and self.camera != m["source"]
                or self.fingerprint == m["fingerprint"]
            ):
                raise ValueError
            # An isolated uncertain mask in a still-registered scene
            # is missing evidence. Do not renew position, overlap, or
            # progress. Out-of-path or conflicting evidence still trips.
            index, alignment, score, rival, area = m["arc"]
            overlap = (
                self.front_start
                and not self.launched
                and self.view.approach
                and 452 <= self.view.x <= 495
                and 55 <= self.view.mm <= 82
            )
            if overlap and front_gap(m) and index == self.current:
                # Station still needs its complete independent rest track.
                # Do not append, update position or renew Falcon freshness.
                return ""
            if (
                self.arc
                and type(index) is int
                and (
                    (
                        self.launched
                        and self.active
                        and self.current - 1 <= index <= min(70, self.current + 3)
                    )
                    or (
                        not self.launched
                        and self.window
                        and index == self.current
                        and now < self.fresh_until
                    )
                )
                and 0.93 <= alignment <= 1
                and 0.85 <= score < 0.90
                and not return_body_matches(m)
                and 0 <= rival <= score - 0.045
                and type(area) is int
                and 1200 <= area <= 6500
                and m["landmark"] == "station-curve"
                and type(m["fingerprint"]) is int
            ):
                return (
                    "curve_overlap_exhausted"
                    if now >= self.fresh_until + self.overlap_ns
                    else ""
                )
            if self.front_start and self.view.x >= 503 and self.view.approach:
                x = front_seat(m)
                self.panel_stamp = stamp
            else:
                x = arc_index(m, returning=self.arc)
            if (
                self.arc
                and not self.launched
                and x == 64
                and not return_body_matches(m)
            ):
                self.window.clear()
                return ""
        except (KeyError, TypeError, ValueError):
            self.window.clear()
            return "falcon_landmark_unverified" if self.launched else ""
        if self.launched:
            if now >= self.fresh_until + self.overlap_ns:
                return "curve_overlap_exhausted"
            delta = x - self.anchor
            if (
                delta < self.high_water - 1
                or x - self.current > 6
                or (not self.active and abs(delta) > 1)
            ):
                return "unexpected_motion"
            if delta > self.high_water:
                self.last_advance = now - (wall - stamp)
                self.advances += 1
                self.high_water = delta
        else:
            if x not in self.seats or (
                x != self.current if overlap else stamp - self.stamp >= FRESH_NS
            ):
                self.window.clear()
            if overlap:
                while self.window and stamp - self.window[0][0] > 5_000_000_000:
                    self.window.popleft()
            if x in self.seats:
                self.window.append((stamp, x))
                while (
                    not overlap
                    and len(self.window) > 1
                    and stamp - self.window[1][0] >= REST_NS
                ):
                    self.window.popleft()
        self.camera = m["source"]
        self.stamp, self.current, self.fingerprint = stamp, x, m["fingerprint"]
        self.fresh_until = now + FRESH_NS - (wall - stamp)
        return ""


class FrontReturn(FalconArcReturn):
    """A stopped platform already acquired on the rising approach."""

    arc = False
    front_start = True
    seats = tuple(range(69, 74))

    def __init__(self, writer: str, hallway: str) -> None:
        super().__init__(writer, hallway)
        self.panel_stamp = 0
        self.samples_mm: list[tuple[int, float]] = []
        self.speed: float | None = None
        self.reduced = False
        self.restored = False
        self.step_at = self.applied = self.step_pwm = 0
        self.floor_v = 0.0
        self.confirmed = False
        self.last_status = 0
        self.spent = self.last_check = 0
        self.previous_slow = False
        self.carry = False

    def _load_witness(self) -> bool:
        return self.speed is not None and self.speed < 18

    @property
    def climb_v(self) -> float:
        # R72 remained fully loaded at PWM 61. Only the registered
        # lower bridge seat gets count 62, subject to the same load,
        # freshness, ramp, breakaway and cumulative stall checks.
        return 2.99 if 452 <= self.anchor <= 465 else super().climb_v

    def _motion(self, stamp: int, mm: float) -> bool:
        history = self.samples_mm
        if history and stamp <= history[-1][0]:
            return False
        history.append((stamp, mm))
        history[:] = [v for v in history if stamp - v[0] < FRESH_NS]
        self.speed = None
        if len(history) < 3 or stamp - history[0][0] < 100_000_000:
            return False
        a, b, d = history[-3:]
        if d[0] - a[0] < 80_000_000:
            return False
        self.speed = (a[1] - d[1]) * 1e9 / (d[0] - a[0])
        return a[1] > b[1] > d[1] and self.speed >= 18

    @property
    def goal(self) -> float:
        if self.restored and not self.reduced and not self.braking:
            return self.climb_v
        return super().goal

    @property
    def target(self) -> float:
        if self.curve_load and not self.hold and not self.braking:
            return RUN_V if self.reduced else self.climb_v
        return super().target

    def _braking_transition(self, request: float, now: int) -> bool:
        return super()._braking_transition(request, now) or bool(
            self.curve_load
            and self.braking
            and self.taper
            and now - self.braking < FRESH_NS
            and now - self.taper < FRESH_NS
            and request == self.climb_v
        )

    def _hill_note(self, phase: str, now: int, s: dict[str, Any]) -> None:
        stamp, station, far = self.route.scan
        self.events.append(
            {
                "phase": phase,
                "trial": self.trial,
                "monotonic_ns": now,
                "x": self.view.x,
                "position_mm": self.view.mm,
                "camera_ns": self.view.stamp,
                "speed_mm_s": self.speed,
                "scan_ns": stamp,
                "station_a": station,
                "far_a": far,
                "target_v": self.target,
                "requested_v": s["requested_voltage"],
                "status_ns": self.last_status,
                "pwm": int(1023 * s["duty_cycle"]),
                "measured_v": s["measured_voltage"],
                "assisted": True,
                "stall_ns": self.spent,
            }
        )

    def _hill(self, s: dict[str, Any], now: int, wall: int, steady: bool) -> str:
        # R47 needed PWM 61 before easing to 53. Do not reset the
        # no-progress budget when changing target or receiving an ACK.
        stamp, station, far = self.route.scan
        h = s.get("header", {}).get("stamp", {})
        status = h.get("sec", 0) * 10**9 + h.get("nanosec", 0)
        self.last_status = status
        v = s["measured_voltage"]
        pwm = int(1023 * s["duty_cycle"])
        slow = self.speed is not None and self.speed < 12
        if self.exit_time:
            if self.previous_slow:
                self.spent += now - self.last_check
            self.last_check = now
            self.previous_slow = slow
            if self.spent >= PROGRESS_NS:
                return "forward_no_progress"
        if self.step_at:
            if not self.applied:
                if (
                    status > self.step_at
                    and s["requested_voltage"] == self.climb_v
                    and pwm > self.step_pwm
                ):
                    self.applied = status
                    self._hill_note("hill_pwm_rise", now, s)
                elif wall - self.step_at >= FRESH_NS:
                    return "hill_output_unconfirmed"
            if self.applied and not self.confirmed:
                self.floor_v = min(self.floor_v, v)
                if status > self.applied and v >= self.floor_v + 0.04:
                    self.confirmed = True
                    self._hill_note("hill_rail_response", now, s)
                elif wall - self.applied >= FRESH_NS:
                    return "hill_voltage_unconfirmed"
            if self.confirmed and steady and self.samples_mm[-3][0] >= self.applied:
                self._hill_note("hill_motion_response", now, s)
                self.step_at = 0
        if (
            self.reduced
            and slow
            and (
                not self.drive
                or (
                    self.speed is not None
                    and self.speed > 0
                    and len(self.samples_mm) >= 3
                    and self.samples_mm[-3][1]
                    > self.samples_mm[-2][1]
                    > self.samples_mm[-1][1]
                )
            )
            and not self.restored
            and (
                self.view.x > 400
                and not self.route.idle
                and 0 <= wall - stamp < FRESH_NS
                and 0 <= wall - status < FRESH_NS
                and station >= 0.15
                and far >= 0.075
                and 0.53 <= station / (station + far) <= 0.70
                and v >= 1.5
                and s["requested_voltage"] == RUN_V
                and 0 < pwm < int(self.climb_v * MOTOR_DUTY_CYCLE_PER_VOLT * 1023)
            )
        ):
            self.restored = True
            self.reduced = False
            self.taper = 0
            self.step_at = wall
            self.step_pwm = pwm
            self.floor_v = v
            self._hill_note("hill_restore", now, s)
        elif (
            not self.reduced
            and steady
            and self._launch_progress()
            and (not self.drive or self.view.x <= 430)
            and (not self.restored or (not self.step_at and self.view.x <= 430))
        ):
            self.taper = now
            self.reduced = True
            self._hill_note("curve_taper", now, s)
        return ""

    def wall_frame(
        self, writer: str, data: str, source: int, wall: int, now: int
    ) -> str:
        if self.launched:
            return ""
        return super().wall_frame(writer, data, source, wall, now)

    def rest_ready(self, now: int) -> bool:
        return (
            self.view.until > now
            and self.view.still()
            and bool(self.view.approach)
            and not self.view.away
            and (
                452 <= self.view.x <= 495
                or (
                    503 <= self.view.x <= 508
                    and self.panel_stamp == self.stamp
                    and self.panel_stamp > 0
                )
            )
            and 55 <= self.view.mm <= 82
            and now < self.fresh_until
            and len(self.window) >= 24
            and self.stamp - self.window[0][0] >= REST_NS
        )

    def launch(self, now: int) -> str:
        if not self.rest_ready(now):
            return "initial_rest_unverified"
        issue = RoundTrip.launch(self, now)
        if issue:
            return issue
        self.anchor = self.view.first_x = self.view.x
        self.rolling_v = self.next_v = RUN_V
        self.mission = True
        self.began = self.launched = now
        self.events[-1].update(edge="front", front=self.anchor, arc_index=self.current)
        return ""

    def _launch_progress(self) -> bool:
        # Falcon indices and Station pixels have different scales. Require
        # 5 mm of measured travel on the platform before reducing torque.
        return bool(self.exit_time) or (
            self.advances >= 2 and self.origin - self.view.mm >= 5 and self.carry
        )

    def expired(self, now: int) -> str:
        if self.exit_time:
            if (
                not self.edge
                and not self.hold
                and now - self.last_advance >= PROGRESS_NS
            ):
                return "forward_no_progress"
            return super().expired(now)
        return Flying.expired(self, now)

    def observe(
        self, s: dict[str, Any], visible: bool, board_ns: int, now: int, wall: int
    ) -> str:
        if (
            self.exit_time
            and not self.edge
            and now < self.view.until
            and self.view.approach
        ):
            if self.current - self.view.x >= 3:
                self.last_advance = now - (wall - self.view.stamp)
                self.current = self.view.x
        if not self.exit_time:
            if now >= self.view.until or not self.view.approach:
                return "camera_timeout"
            delta = self.anchor - self.view.x
            if delta < self.high_water - 3 or (not self.active and abs(delta) > 3):
                return "unexpected_motion"
            if delta > self.high_water:
                self.high_water = delta
                self.advances += 1
                self.last_advance = now - (wall - self.view.stamp)
            self.current = self.view.x
            self.fresh_until = self.view.until
        tracking = (
            not self.hold
            and not self.edge
            and visible
            and self.view.approach
            and self.view.recording
            and now < self.view.until
            and 0 <= wall - self.view.stamp < FRESH_NS
        )
        if tracking:
            steady = self._motion(self.view.stamp, self.view.mm)
            self.carry = steady or (
                self.speed is not None and self.speed >= 18 and self.carry
            )
            if self.curve_load:
                issue = self._hill(s, now, wall, steady)
                if issue:
                    return issue
        # The last elevated request may straddle the occlusion. Bound its
        # acceptance to the same one-lease reduction used by the approach.
        if not visible and not self.edge and self.curve_load and not self.reduced:
            self.reduced = True
            self.taper = now
        return super().observe(s, visible, board_ns, now, wall)
