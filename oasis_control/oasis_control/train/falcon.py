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

from oasis_control.train.flying import Flying
from oasis_control.train.lap import BREAKAWAY_NS
from oasis_control.train.placement import FRESH_NS
from oasis_control.train.placement import obsolete_exposure
from oasis_control.train.reposition import FORWARD
from oasis_control.train.reposition import REST_NS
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
                and 440 <= self.view.x <= 600
                and now < self.view.until
            ):
                return "unverified_curve_handoff"
            self.exit_time = now
            self.departed = board_ns
            self.route.stage = 4
            self._enter("curve_handoff", now)
            self.events[-1].update(
                falcon_ns=self.stamp, end_y=self.current, front=self.view.x
            )
            return Flying.observe(self, s, visible, board_ns, now, wall)
        if self.high_water > 23 or (self.view.approach and self.view.x < 460):
            return "station_handoff_missing"
        return ""
