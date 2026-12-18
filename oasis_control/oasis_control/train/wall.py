################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""One witnessed departure on the wall straight to a single Station stop."""

from __future__ import annotations

import json
from collections import deque
from typing import Any

from oasis_control.train.bridge_load import Feeder
from oasis_control.train.campaign import START_NS
from oasis_control.train.flying import Flying
from oasis_control.train.initialization import ZERO_VOLTS
from oasis_control.train.lap import BREAKAWAY_NS
from oasis_control.train.lap import SECOND
from oasis_control.train.lap import Route
from oasis_control.train.placement import FRESH_NS
from oasis_control.train.placement import obsolete_exposure
from oasis_control.train.reposition import MARGIN
from oasis_control.train.reposition import REST_NS
from oasis_control.train.reposition import REVERSE
from oasis_control.train.reposition import STOP_NS


WALL = "/oasis/hallway/boxcar_motion"
RETURN_NS = 58 * SECOND
CURVE_V = 2.95


def inner_arc(x: int) -> bool:
    """Registered Hallway positions through the last proven foothold."""
    return 646 <= x <= 674


class BendWatch:
    """Additional stop evidence only. Never grants permission to move."""

    def __init__(self) -> None:
        self.window: deque[tuple[int, int]] = deque()
        self.writer = ""
        self.crc = -1

    def stationary(self, writer: str, data: str, source: int, wall: int) -> bool:
        try:
            obs = json.loads(data)
            stamp, x, y, crc = (obs[k] for k in ("stamp_ns", "x", "y", "fingerprint"))
            if obsolete_exposure(stamp, self.window[-1][0] if self.window else 0, wall):
                return False
            if not (
                writer
                and obs.get("landmark") == "return-bend"
                and type(stamp) is int
                and stamp <= source <= wall < stamp + FRESH_NS
                and type(crc) is int
                and crc != self.crc
                and type(x) is int
                and 1275 <= x <= 1315
                and type(y) is int
                and abs(y - (579 - 0.055 * (x - 1298))) <= 3
                and 0.76 <= obs["match"] <= 1
                and 0.90 <= obs["tag"] <= 1
            ):
                self.window.clear()
                return False
        except (TypeError, KeyError, ValueError):
            self.window.clear()
            return False
        if writer != self.writer or (
            self.window and not 0 < stamp - self.window[-1][0] < FRESH_NS
        ):
            self.window.clear()
        self.crc, self.writer = crc, writer
        self.window.append((stamp, x))
        while len(self.window) > 1 and stamp - self.window[1][0] >= 600_000_000:
            self.window.popleft()
        xs = [point for _, point in self.window]
        return (
            len(xs) >= 8
            and stamp - self.window[0][0] >= 600_000_000
            and max(xs) - min(xs) <= 3
        )


def early_bend_taper(result: dict[str, Any], records: list[dict[str, Any]]) -> bool:
    """Allow one revised profile only after a witnessed premature reduction."""
    roles = result.get("roles", {})
    if (
        set(roles) != {"test", "supervise"}
        or result.get("parked")
        or not result.get("released")
        or result.get("needs_nudge")
        or not all(
            r.get("zero") and r.get("reason") == "forward_no_progress"
            for r in roles.values()
        )
    ):
        return False
    spans = [
        (r.get("phase"), r.get("wall_x", 0))
        for r in records
        if r.get("event") == "sequence"
        and r.get("phase") in ("curve_rest", "curve_load", "curve_taper", "wall_exit")
    ]
    return bool(
        [phase for phase, _ in spans] == ["curve_rest", "curve_load", "curve_taper"]
        and all(type(x) is int and 1270 <= x <= 1295 for _, x in spans)
        and 6 <= spans[-1][1] - spans[0][1] <= 12
    )


def bend_stop(result: dict[str, Any]) -> bool:
    """Identify an eligible outcome only. Require separate load and pose evidence."""
    roles = result.get("roles", {})
    if (
        set(roles) != {"test", "supervise"}
        or result.get("parked")
        or not result.get("released")
        or result.get("needs_nudge")
    ):
        return False
    reasons = {r.get("reason") for r in roles.values()}
    return all(r.get("zero") for r in roles.values()) and (
        (
            "bend_no_progress" in reasons
            and reasons <= {"bend_no_progress", "withdraw", "cancel"}
        )
        or (
            str(result.get("attempt", "")).startswith("r")
            and reasons == {"route_progress_uncertain"}
        )
    )


def bend_body(m: dict[str, Any], *, resting: bool) -> tuple[int, int, float, float]:
    x, y, score, tag = m["x"], m["y"], m["match"], m["tag"]
    if not (
        resting
        and m.get("landmark") == "return-bend"
        and type(x) is int
        and type(y) is int
        and 1295 <= x <= 1305
        and abs(y - 579) <= 3
        and 0.9 <= score <= 1
        and 0.90 <= tag <= 1
    ):
        raise ValueError("need registered return bend")
    return x, y, score, tag


def barrier_stop(result: dict[str, Any]) -> bool:
    """Two released, matching observer interruptions in the return sector."""
    roles = result.get("roles", {})
    return bool(
        set(roles) == {"test", "supervise"}
        and result.get("released")
        and not result.get("parked")
        and not result.get("needs_nudge")
        and all(
            r.get("zero")
            and r.get("segment") == 3
            and r.get("bridge_interruption") is False
            and r.get("failure_class") == "technical"
            and r.get("reason") == "gap:/oasis/megapegasus/input"
            and r.get("returns_ns") == []
            for r in roles.values()
        )
    )


def barrier_body(m: dict[str, Any], *, resting: bool) -> tuple[int, int, float, float]:
    """L65 and L90 cross this registered part of the return straight."""
    x, y, score, rival = m["barrier"]
    tag = m["tag"]
    if not (
        type(x) is int
        and type(y) is int
        and all(type(v) in (int, float) for v in (score, rival, tag))
        and (1121 <= x <= 1130 if resting else 1116 <= x <= 1154)
        and abs(y - (619 - 0.19 * (x - 1092))) <= 3
        and (0.86 if resting else 0.8) <= score <= 1
        and -1 <= rival <= score - 0.10
        and 0.90 <= tag <= 1
    ):
        raise ValueError("Uncertain return-straight landmark")
    return x, y, score, tag


def spacecraft_stop(result: dict[str, Any]) -> bool:
    """Only a released, co-witnessed outbound observation fault can rejoin."""
    roles = result.get("roles", {})
    if (
        set(roles) != {"test", "supervise"}
        or not result.get("released")
        or result.get("parked")
        or result.get("needs_nudge")
    ):
        return False
    reasons = {s.get("reason") for s in roles.values()}
    technical = {
        "camera_timeout",
        "vision_recovery_timeout",
        "vision_progress_unverified",
        "vision_clearance_unverified",
        "invalid_time_or_source:/oasis/station/traction_status",
    }
    return bool(
        reasons & technical
        and reasons <= technical | {"withdraw", "cancel"}
        and all(
            s.get("zero")
            and s.get("segment") == 1
            and s.get("bridge_interruption") is False
            for s in roles.values()
        )
        and roles["test"].get("returns_ns") == roles["supervise"].get("returns_ns")
        and roles["test"].get("returns_ns")
    )


def outbound_body(
    message: dict[str, Any], *, resting: bool = False
) -> tuple[int, int, float, float]:
    """Validate the L90 Hallway strip independently in each control role."""
    sample = message.get("outbound")
    if not isinstance(sample, list) or len(sample) != 5:
        raise ValueError("Missing outbound body")
    x, y, score, rival, tag = sample
    if not (
        type(x) is int
        and type(y) is int
        and 1430 <= x <= 1495
        and abs(y - (500 + 0.15 * (1473 - x))) <= 2
        and all(type(value) in (int, float) for value in (score, rival, tag))
        and 0.84 <= score <= 1
        and -1 <= rival <= 1
        and score - rival >= 0.12
        and 0.90 <= tag <= 1
        and (not resting or 1460 <= x <= 1488 and score >= 0.90)
    ):
        raise ValueError("Ambiguous or unregistered outbound body")
    return x, y, score, tag


class WallReturn(Flying):
    """Start only from a registered Hallway position."""

    success = "docked"
    front_start = False
    crossover: bool = False
    apex: bool = False
    barrier: bool = False
    bend: bool = False
    outbound: bool = False
    spacecraft: bool = False
    last_turn: bool = False

    def __init__(self, writer: str, hallway: str) -> None:
        super().__init__(writer, single=True)
        self.success = "docked"
        self.start_clear = True
        self.view.away = True
        self.hallway = hallway
        self.window: deque[tuple[int, int]] = deque()
        self.stamp = self.fingerprint = self.fresh_until = 0
        self.anchor = self.current = self.high_water = 0
        self.sign = -1
        self.required_px = 28
        self.advances = 0
        self.last_advance = 0
        self.curve_load = False
        self.taper = self._observed_at = 0
        self.first_rear: float | None = None

    def wall_frame(
        self, writer: str, data: str, source: int, wall: int, now: int
    ) -> str:
        if self.exit_time:
            return ""
        if not self.hallway or writer != self.hallway:
            return "wrong_wall_camera"
        try:
            m = json.loads(data)
            stamp, crc = m["stamp_ns"], m["fingerprint"]
            if obsolete_exposure(stamp, self.stamp, wall):
                return ""
            if self.barrier and "barrier" in m:
                x, y, score, tag = barrier_body(m, resting=not self.launched)
                m = dict(m, landmark="yellow-barrier")
            elif self.spacecraft:
                x, y, score, tag = outbound_body(m, resting=not self.launched)
            else:
                x, y = m["x"], m["y"]
                score, tag = m["match"], m["tag"]
            if (
                type(x) is not int
                or type(y) is not int
                or type(score) not in (float, int)
            ):
                raise ValueError
            # In the overlap, bind the arc to the witnessed starting position.
            inside = inner_arc(self.anchor if self.launched else x)
            if self.crossover:
                if m.get("landmark") != "crossover" or not 804 <= x <= 840:
                    raise ValueError
                row, tolerance, minimum = 690 - 0.34 * (x - 814), 3, 0.68
            elif self.apex:
                # The boxcar is viewed almost end-on. Seven passes follow
                # the same vertical line before turning left in the image.
                if m.get("landmark") != "turn-apex" or not 554 <= y <= 564:
                    raise ValueError
                expected = 1519 - max(0, 558 - y)
                if abs(x - expected) > 2 or (y <= 555 and x > 1518):
                    raise ValueError
                # Use decreasing image row as the forward coordinate.
                x, y = y, x
                row, tolerance, minimum = float(expected), 2, 0.67
            elif self.barrier:
                if m.get("landmark") != "yellow-barrier" or not 1085 <= x <= 1154:
                    raise ValueError
                row, tolerance, minimum = 619 - 0.19 * (x - 1092), 3, 0.80
            elif self.last_turn:
                if m.get("landmark") != "final-turn" or not 1589 <= x <= 1634:
                    raise ValueError
                row, tolerance, minimum = 501.0, 3, 0.69
            elif self.spacecraft:
                row, tolerance, minimum = 500 + 0.15 * (1473 - x), 2, 0.84
            elif self.outbound:
                if m.get("landmark") != "station-outbound" or not 1380 <= x <= 1418:
                    raise ValueError
                row, tolerance, minimum = 491 + 0.23 * (1414 - x), 2, 0.79
            elif self.bend:
                if m.get("landmark") != "return-bend" or not 1266 <= x <= 1332:
                    raise ValueError
                row, tolerance, minimum = 579 - 0.055 * (x - 1298), 3, 0.69
            elif inside:
                if not 640 <= x <= 709:
                    raise ValueError
                row, tolerance, minimum = 738 + 0.70 * (650 - x), 4, 0.80
            elif 688 <= x <= 810:
                row = 694 + 0.30 * (742 - x) if x > 742 else 711 + 0.40 * (702 - x)
                tolerance, minimum = 4, 0.80
            elif 446 <= x <= 560:
                row, tolerance, minimum = 640 + 0.17 * (546 - x), 4, 0.69
            elif 940 <= x <= 1025:
                row, tolerance, minimum = 561 + 0.18 * (1012 - x), 4, 0.69
            else:
                raise ValueError
            if not (
                type(stamp) is int
                and self.stamp < stamp <= source <= wall
                and wall - stamp < FRESH_NS
                and type(crc) is int
                and crc != self.fingerprint
                and abs(y - row) <= tolerance
                and minimum <= score <= 1
                and type(tag) in (float, int)
                and 0.90 <= tag <= 1
            ):
                raise ValueError
        except (TypeError, KeyError, ValueError):
            self.window.clear()
            return "wall_landmark_lost" if self.launched else ""
        if self.fresh_until and (
            now >= self.fresh_until or stamp - self.stamp >= FRESH_NS
        ):
            self.window.clear()
        self.stamp, self.fingerprint, self.fresh_until = (
            stamp,
            crc,
            now + FRESH_NS - (wall - stamp),
        )
        if self.launched:
            travel = self.sign * (x - self.anchor)
            if travel < self.high_water - 3 or self.sign * (x - self.current) > 22:
                return "unexpected_motion"
            if not self.active and abs(x - self.anchor) > 3:
                return "motion_before_output"
            if travel > self.high_water:
                self.advances += 1
                self.last_advance = now - (wall - stamp)
            self.high_water = max(travel, self.high_water)
        elif (
            (self.crossover and 812 <= x <= 816 and score >= 0.92)
            or (self.apex and x == 560 and abs(y - 1519) <= 1 and score >= 0.93)
            or (
                self.barrier
                and (
                    (1089 <= x <= 1095 and score >= 0.92)
                    or ("barrier" in m and 1121 <= x <= 1130)
                )
            )
            or (self.last_turn and 1608 <= x <= 1612 and score >= 0.88)
            or self.spacecraft
            or (self.outbound and 1412 <= x <= 1416 and score >= 0.90)
            or (self.bend and 1295 <= x <= 1305)
            or 1007 <= x <= 1017
            or (not self.apex and 541 <= x <= 551)
            or inside
            or 697 <= x <= 747
        ) and score >= 0.79:
            self.window.append((stamp, x))
            while len(self.window) > 1 and stamp - self.window[1][0] >= REST_NS:
                self.window.popleft()
        else:
            self.window.clear()
        self.current = x
        return ""

    def launch(self, now: int) -> str:
        if (
            not self.view.away
            or self.view.approach
            or not self.view.recording
            or min(self.view.until, self.fresh_until) <= now
            or len(self.window) < 24
            or self.stamp - self.window[0][0] < REST_NS
        ):
            return "wall_rest_unverified"
        xs = [x for _, x in self.window]
        if max(xs) - min(xs) > 3:
            return "wall_moving"
        self.anchor = self.current
        if self.last_turn or self.bend or self.crossover or inner_arc(self.anchor):
            # Approach the final Station edge at the proven parking speed.
            self.mission = True
        if self.mission or 697 <= self.anchor <= 747:
            # Forward along the track projects rightwards here.
            self.sign = 1
            # Two independent passes put the feeder handoff at x690.
            # Measure from the actual anchor, including after a partial
            # departure. Preserve at least 16 px and four distinct advances.
            self.required_px = 690 - self.anchor if self.mission else 40
            if self.bend:
                self.required_px = (1124 if self.barrier else 1314) - self.anchor
                if self.barrier and self.anchor >= 1121:
                    self.required_px = 16
            if self.crossover:
                self.required_px = 831 - self.anchor
            if self.apex:
                self.sign = -1
                self.required_px = 5
            if self.last_turn:
                self.required_px = 1626 - self.anchor
        elif self.outbound:
            self.mission = True
            self.required_px = 20 if self.spacecraft else self.anchor - 1394
        elif self.anchor < 600:
            self.required_px = 50
        self._begin(now)
        self.began = self.launched = now
        self.until = now + (38 * SECOND if self.sign > 0 else RETURN_NS)
        self.events[-1].update(wall_x=self.anchor, wall_ns=self.stamp, edge="hallway")
        if self.apex:
            self.events[-1]["wall_axis"] = "y"
        return ""

    def _ready_to_taper(self, now: int) -> bool:
        if self.drive:
            return (
                self.advances >= 4
                and self.high_water >= self.required_px
                and now < self.fresh_until
                and now - self.last_advance < FRESH_NS
            )
        return (
            self.high_water >= (5 if self.apex else 6)
            or now - self.began >= BREAKAWAY_NS
        )

    @property
    def climb_v(self) -> float:
        return CURVE_V

    @property
    def goal(self) -> float:
        if self.curve_load and (
            not self.taper or self._observed_at - self.taper < 2 * FRESH_NS
        ):
            return self.climb_v
        if self.curve_load and not self.exit_time:
            return self.rolling_v
        return super().goal

    @property
    def target(self) -> float:
        if self.taper and not self.braking and not self.hold:
            return self.rolling_v
        return super().target

    def _allowed(self, request: float) -> bool:
        return (self.curve_load and request == self.rolling_v) or super()._allowed(
            request
        )

    def _within_limits(self, s: dict[str, Any]) -> bool:
        # During the reduction allow the preceding command for one
        # lease only and the measured 2 V/s slew for a second lease.
        if self.taper and self._observed_at - self.taper < 2 * FRESH_NS:
            if (
                s["requested_voltage"] == self.climb_v
                and self._observed_at - self.taper >= FRESH_NS
            ):
                return False
        return super()._within_limits(s)

    def _launch_progress(self) -> bool:
        # Distinguish breakaway from the full cruise handoff. Require
        # progression beyond rest jitter across multiple distinct frames.
        return bool(self.exit_time) or (
            self.sign > 0 and self.high_water >= 15 and self.advances >= 4
        )

    def expired(self, now: int) -> str:
        fail = super().expired(now)
        if fail or not self.began or self.hold:
            return fail
        if not self.exit_time:
            if now >= self.fresh_until:
                return "wall_timeout"
            if now - self.began >= START_NS and (
                now - self.last_advance >= FRESH_NS
                or now - self.began >= START_NS + SECOND
            ):
                return "forward_no_progress"
            return ""
        elapsed = now - self.exit_time
        if self.last_turn:
            if elapsed >= 2 * SECOND and self.route.stage != 4:
                return "route_progress_uncertain"
            # Flying clears entered after a verified optical handoff.
            # At that point the crossing and stop deadlines own progress.
            if elapsed >= 11 * SECOND and not (self.entered or self.verified):
                return "approach_timeout"
            return ""
        if self.outbound:
            # Begin at the Station end of the loop. The normal Lap
            # progress deadlines still apply. Require the initial load
            # transfer before admitting the rest of the route.
            if elapsed >= 3 * SECOND and self.route.stage < 1:
                return "route_progress_uncertain"
            return ""
        if self.bend and (
            (elapsed >= 3 * SECOND and self.route.stage < 3)
            or (elapsed >= 8 * SECOND and not self.route.rebound)
            or (elapsed >= 16 * SECOND and self.route.stage < 4)
        ):
            return "route_progress_uncertain"
        if self.route.curve_start and (
            (elapsed >= 3 * SECOND and self.route.stage < 3)
            or (elapsed >= 6 * SECOND and not self.route.rebound)
            or (elapsed >= 25 * SECOND and self.route.stage < 4)
        ):
            return "route_progress_uncertain"
        if self.route.far_start and elapsed >= 8 * SECOND and not self.route.far_trough:
            return "route_progress_uncertain"
        if (
            (elapsed >= 3 * SECOND and self.route.stage < 2)
            or (elapsed >= 11 * SECOND and self.route.stage < 3)
            or (elapsed >= 36 * SECOND and self.route.stage < 4)
        ):
            return "route_progress_uncertain"
        return ""

    def observe(
        self, s: dict[str, Any], visible: bool, board_ns: int, now: int, wall: int
    ) -> str:
        self._observed_at = now
        if (
            self.curve_load
            and not self.front_start
            and not self.taper
            and (self._ready_to_taper(now))
        ):
            self.taper = now
            self._enter("curve_taper", now)
            self.events[-1].update(wall_x=self.current, target_v=self.rolling_v)
        if self.exit_time:
            # The settle vote needs displacement in mm. Only Station
            # supplies this scale, after the optically verified handoff.
            if self.view.trailing:
                if self.first_rear is None:
                    self.first_rear = self.view.mm
                self.progress = max(self.progress, self.first_rear - self.view.mm)
            fail = super().observe(s, visible, board_ns, now, wall)
            return fail or ("unknown_recovery_arrival" if self.unknown else "")
        fail = self.expired(now)
        if fail:
            return fail
        if not visible or not self.view.recording or not self.view.away:
            return "unexpected_wall_scene"
        if (
            not self._within_limits(s)
            or s["ramped_voltage"] > (now - self.began) * 1e-9 + MARGIN
        ):
            return "outside_leg_limits"
        if s["duty_cycle"]:
            self.active = True
        if self.active and not s["requested_voltage"]:
            return "unexpected_zero"
        if s["measured_voltage"] >= 1.5:
            self.loaded = True
            stamp, station, far = self.route.scan
            if (
                (
                    self.bend
                    or self.crossover
                    or self.last_turn
                    or 668 <= self.anchor <= 674
                    or (isinstance(self, CurveReturn) and inner_arc(self.anchor))
                )
                and self.active
                and self.high_water < (5 if self.apex else 6)
                and now - self.began < BREAKAWAY_NS
                and not self.curve_load
                and not self.route.idle
                and 0 <= wall - stamp < FRESH_NS
                and far >= (0.10 if self.last_turn else 0.15)
                and (
                    0.48 <= station / (station + far) <= 0.62 and station >= 0.12
                    if self.last_turn
                    else (
                        0.31 <= station / (station + far) <= 0.42
                        if self.bend
                        else 0.23 <= station / (station + far) <= 0.36
                    )
                )
            ):
                self.curve_load = True
                self._enter("curve_load", now)
                self.events[-1].update(
                    wall_x=self.current, scan_ns=stamp, target_v=self.goal
                )
        if (
            self.sign * (self.current - self.anchor) >= self.required_px
            and self.advances >= 4
        ):
            if (
                not self.active
                or s["measured_voltage"] < 1.5
                or self.route.idle
                or not self.route.last
            ):
                return "unverified_wall_departure"
            self.exit_time = now
            self.departed = board_ns
            self.route.wall_departure = not self.outbound
            self.route.far_start = not self.apex and self.anchor < 600
            self.route.last_turn = self.last_turn
            self.route.curve_start = self.sign > 0 and not (self.bend or self.last_turn)
            self.route.bend_start = self.bend
            self._enter("wall_exit", now)
            self.events[-1].update(wall_x=self.current, wall_ns=self.stamp)
            if self.apex:
                self.events[-1]["wall_axis"] = "y"
        return ""


class CrossoverReturn(WallReturn):
    """L60 and L65 entered the trough here, before the yellow barrier."""

    crossover = True

    def launch(self, now: int) -> str:
        if not 812 <= self.current <= 816:
            return "crossover_unverified"
        return super().launch(now)


class ApexReturn(WallReturn):
    """Hallway end view of the curve, 12.8–15.2 s before a flying return."""

    apex = True
    bend = True
    earliest_ns = 10 * SECOND

    def launch(self, now: int) -> str:
        if self.current != 560:
            return "apex_unverified"
        return super().launch(now)

    def expired(self, now: int) -> str:
        fail = super().expired(now)
        if (
            not fail
            and self.exit_time
            and not self.hold
            and now - self.exit_time >= 22 * SECOND
            and not (self.entered or self.verified)
        ):
            return "approach_timeout"
        return fail


class BarrierReturn(WallReturn):
    """Forward only. The next loaded trough is the registered return bend."""

    barrier = True
    bend = True

    def launch(self, now: int) -> str:
        if not (1089 <= self.current <= 1095 or 1121 <= self.current <= 1130):
            return "barrier_unverified"
        return super().launch(now)


class FinalTurnReturn(WallReturn):
    """R29. L47 and L48 pass this landmark 7–9 s before the print."""

    last_turn = True
    earliest_ns = 5 * SECOND

    def launch(self, now: int) -> str:
        if not 1608 <= self.current <= 1612:
            return "final_turn_unverified"
        return super().launch(now)


class OutboundReturn(WallReturn):
    """One forward circuit from the exposed guard on the outbound straight."""

    outbound = True


class SpacecraftReturn(OutboundReturn):
    """Forward through the exposed strip after a verified segment-one stop."""

    spacecraft = True


class CurveReturn(WallReturn):
    """One observed back-up after a loaded stop. Never repeat or resume blind."""

    def __init__(self, writer: str, hallway: str) -> None:
        super().__init__(writer, hallway)
        self.forward = False

    @property
    def goal(self) -> float:
        return super().goal if self.forward else REVERSE

    @property
    def final_vote(self) -> bool:
        return self.forward

    def _allowed(self, request: float) -> bool:
        if not self.forward:
            return request in (REVERSE, 0)
        return super()._allowed(request)

    def launch(self, now: int) -> str:
        if not (
            1608 <= self.current <= 1612
            if self.last_turn
            else (
                1295 <= self.current <= 1305
                if self.bend
                else 668 <= self.current <= 674
            )
        ):
            return "curve_start_unverified"
        issue = super().launch(now)
        if issue:
            return issue
        self.sign = -1
        self.window.clear()
        self.until = now + BREAKAWAY_NS
        self.events[-1].update(target_v=REVERSE)
        return ""

    def expired(self, now: int) -> str:
        if self.forward or not self.launched:
            return super().expired(now)
        if now >= self.view.until:
            return "camera_timeout"
        if now >= self.fresh_until:
            return "wall_timeout"
        if now >= self.until:
            return "curve_rest_timeout" if self.hold else "reverse_no_progress"
        return ""

    def observe(
        self, s: dict[str, Any], visible: bool, board_ns: int, now: int, wall: int
    ) -> str:
        if self.forward:
            return super().observe(s, visible, board_ns, now, wall)
        fail = self.expired(now)
        if fail:
            return fail
        if not visible or not self.view.away or not self.view.recording:
            return "unexpected_wall_scene"
        if (
            not self._within_limits(s)
            or abs(s["ramped_voltage"]) > (now - self.began) / SECOND + MARGIN
        ):
            return "outside_leg_limits"
        travel = self.anchor - self.current
        if travel > 25 or self.current < (
            1589 if self.last_turn else (1270 if self.bend else 646)
        ):
            return "curve_distance"
        if not self.hold:
            self.active |= bool(s["duty_cycle"])
            self.loaded |= s["measured_voltage"] <= -1.5
            if self.active and not s["requested_voltage"]:
                return "unexpected_zero"
            if travel >= 6:
                if (
                    not self.active
                    or self.advances < 2
                    or not self.loaded
                    or self.route.idle
                    or not self.route.last
                ):
                    return "unverified_curve_release"
                self.hold = True
                self.until = now + STOP_NS
                self._enter("reverse_stop", now)
                self.events[-1].update(wall_x=self.current, wall_ns=self.stamp)
            return ""
        if s["duty_cycle"] or s["requested_voltage"] or s["ramped_voltage"]:
            if self.zero or now - self.since >= FRESH_NS:
                return "stop_not_acknowledged"
            return ""
        self.zero = self.zero or wall
        if abs(s["measured_voltage"]) > ZERO_VOLTS:
            return "voltage_returned" if self.rest else ""
        self.rest = self.rest or wall
        if self.stamp >= self.rest and (
            not self.window or self.stamp > self.window[-1][0]
        ):
            self.window.append((self.stamp, self.current))
        if len(self.window) < 24 or self.stamp - self.window[0][0] < REST_NS:
            return ""
        xs = [x for _, x in self.window]
        in_zone = (
            1589 <= self.current <= 1606
            if self.last_turn
            else (
                1270 <= self.current <= 1295
                if self.bend
                else 646 <= self.current <= 665
            )
        )
        if max(xs) - min(xs) > 3 or not in_zone or travel < 6:
            return "curve_rest_unverified"
        if not self.vote:
            self.vote = "curve-rest"
            self._enter("curve_rest", now)
            self.events[-1].update(
                wall_x=self.current,
                wall_ns=self.stamp,
                reverse_peaks={k: v.peak for k, v in self.feeders.items()},
            )
        if not self.agreed:
            return ""
        self.forward = True
        self.route = Route()
        self.feeders = {k: Feeder() for k in self.feeders}
        self.loaded = False
        self.advances = self.high_water = self.last_advance = 0
        # Revalidate the actual pose and fresh observation stream. The
        # same identities, watchdogs and grant cover both directions.
        return super().launch(now)


class BendReturn(CurveReturn):
    """One release from the return bend independently registered by Hallway."""

    bend = True

    def _ready_to_taper(self, now: int) -> bool:
        # R76 broke away at x1288, then stalled after the early reduction.
        # Require the same fresh, witnessed exit as the route handoff.
        # expired() still applies the progress and absolute deadlines.
        return self.current >= 1314 and self.advances >= 4 and now < self.fresh_until


class FinalTurnRelease(CurveReturn):
    """One reverse after verified loaded standstill at the last turn."""

    last_turn = True
    earliest_ns = 5 * SECOND
