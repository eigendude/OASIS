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

from oasis_control.train.bridge_load import PROGRESS_NS
from oasis_control.train.coverage import arc_index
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

    def _launch_progress(self) -> bool:
        return bool(self.exit_time) or (self.advances >= 2 and self.high_water >= 4)

    def observe(
        self, s: dict[str, Any], visible: bool, board_ns: int, now: int, wall: int
    ) -> str:
        self._observed_at = now
        if (
            self.curve_load
            and not self.taper
            and (self._launch_progress() or now - self.began >= BREAKAWAY_NS)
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
    seats = range(24, 29)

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
            x = arc_index(m)
            if (
                type(stamp) is not int
                or not 0 < stamp <= source <= wall
                or self.camera
                and self.camera != m["source"]
                or self.fingerprint == m["fingerprint"]
            ):
                raise ValueError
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
            if stamp - self.stamp >= FRESH_NS or x not in self.seats:
                self.window.clear()
            if x in self.seats:
                self.window.append((stamp, x))
                while len(self.window) > 1 and stamp - self.window[1][0] >= REST_NS:
                    self.window.popleft()
        self.camera = m["source"]
        self.stamp, self.current, self.fingerprint = stamp, x, m["fingerprint"]
        self.fresh_until = now + FRESH_NS - (wall - stamp)
        return ""


class FrontReturn(FalconArcReturn):
    """A stopped platform already acquired on the rising approach."""

    arc = False
    front_start = True
    seats = range(69, 74)

    def wall_frame(
        self, writer: str, data: str, source: int, wall: int, now: int
    ) -> str:
        if self.launched:
            return ""
        return super().wall_frame(writer, data, source, wall, now)

    def launch(self, now: int) -> str:
        if not (
            self.view.approach
            and not self.view.away
            and 452 <= self.view.x <= 495
            and 55 <= self.view.mm <= 82
            and now < self.fresh_until
            and len(self.window) >= 24
            and self.stamp - self.window[0][0] >= REST_NS
        ):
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
            self.advances >= 2 and self.origin - self.view.mm >= 5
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
        return super().observe(s, visible, board_ns, now, wall)
