################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Maneuver-dependent coverage of correlated observations."""

from __future__ import annotations

import json
from collections import deque
from dataclasses import dataclass
from dataclasses import field
from typing import Any

from oasis_control.train import topics
from oasis_control.train.cruise import MAX_EXPOSURE_NS
from oasis_control.train.cruise import OPEN_MM
from oasis_control.train.cruise import SPEED_BOUND
from oasis_control.train.cruise import STOP_MM
from oasis_control.train.pace import transit_bound
from oasis_control.train.placement import FRESH_NS
from oasis_control.train.placement import obsolete_exposure


def return_body_matches(message: dict[str, Any]) -> bool:
    """Check the separate return-side fit against the registered L67 atlas."""
    x, alignment, score, rival, area = message["arc"]
    body = message.get("arc_body")
    if not (
        type(x) is int
        and 60 <= x <= 70
        and isinstance(body, list)
        and len(body) == 4
        and type(body[0]) is int
        and body[0] == x
        and 0.93 <= alignment <= 1
        and 0.75 <= score <= 1.00001
        and 0 <= rival <= score - 0.10
        and 0.90 <= body[1] <= 1.00001
        and 0 <= body[2] <= body[1] - 0.045
        and type(area) is int
        and type(body[3]) is int
        and body[3] <= area <= 6500
    ):
        return False
    # Count only the boxcar region. Its footprint shrinks with perspective.
    expected = (1065, 939, 885, 795, 733, 658, 622, 581, 550, 530, 530)[x - 60]
    return bool(0.8 * expected <= body[3] <= 1.2 * expected)


def front_seat(message: dict[str, Any]) -> int:
    """R68 lies between adjacent Falcon samples. Station determines travel."""
    x, alignment, score, rival, area = message["arc"]
    index, fit, other, pixels = message["arc_body"]
    if not (
        type(x) is int
        and x in (69, 70)
        and type(index) is int
        and index in (69, 70)
        and 0.93 <= alignment <= 1
        and 0 <= rival <= score - 0.045
        and score <= 1.00001
        and 0 <= other <= fit - 0.10
        and fit <= 1.00001
        and type(area) is int
        and type(pixels) is int
        and 420 <= pixels <= 640
        and pixels <= area <= 6500
        and 0.93 <= message["front_match"] <= 1.00001
        and message["landmark"] == "station-curve"
        and isinstance(message["source"], str)
        and message["source"]
        and type(message["fingerprint"]) is int
    ):
        raise ValueError
    return x


def front_gap(message: dict[str, Any]) -> bool:
    """A clipped mask compatible with a Station front, never a pose vote."""
    x, alignment, score, alternate, area = message["arc"]
    return (
        type(x) is int
        and 69 <= x <= 73
        and 0.93 <= alignment <= 1
        and 0.75 <= score <= 1.00001
        and 0 <= alternate <= score - 0.045
        and type(area) is int
        and 1000 <= area <= 6500
        and (score < 0.90 or area < 1200)
        and message["landmark"] == "station-curve"
        and isinstance(message["source"], str)
        and bool(message["source"])
        and type(message["fingerprint"]) is int
    )


def arc_index(message: dict[str, Any], *, returning: bool = False) -> int:
    """Position in an ordered silhouette atlas, never a clock or lap edge."""
    x, alignment, score, alternate, area = message["arc"]
    if not (
        type(x) is int
        and 0 <= x <= 73
        and 0.93 <= alignment <= 1
        and (
            (
                0.90 <= score <= 1.00001
                and 0 <= alternate <= score - 0.045
                and type(area) is int
                and 1200 <= area <= 6500
            )
            or (returning and return_body_matches(message))
        )
        and message["landmark"] == "station-curve"
        and isinstance(message["source"], str)
        and message["source"]
        and type(message["fingerprint"]) is int
    ):
        raise ValueError
    return x


@dataclass
class Coverage:
    """A single excursion on the registered departure straight.

    All deadlines are monotonic, backdated to exposure or scan. ADC,
    measured status and conductor share the Uno. The ACS channels share
    one scan. Board and boxcar share one image. None is a second vote.
    """

    anchor: int = 0
    restored: int = 0
    held: float = 0
    fallback_until: int = 0
    holes: int = 0
    previous: tuple[str, ...] = ()

    images: deque[tuple[int, int, int]] = field(default_factory=deque)
    camera: str = ""
    latest_optical: int = 0

    turn: deque[tuple[int, int, int, int]] = field(default_factory=deque)
    turn_writer: str = ""
    turn_stamp: int = 0
    turn_until: int = 0

    arc: deque[tuple[int, int, int]] = field(default_factory=deque)
    arc_writer: str = ""
    arc_stamp: int = 0
    arc_until: int = 0

    def _curve(
        self, m: dict[str, Any], writer: str, source: int, wall: int, now: int
    ) -> None:
        stamp = m["stamp_ns"]
        if obsolete_exposure(stamp, self.arc_stamp, wall):
            return
        try:
            if not writer or type(stamp) is not int or not 0 < stamp <= source <= wall:
                raise ValueError
            x = arc_index(m)
            key = writer + "-" + m["source"]
            crc = m["fingerprint"]
            if self.arc:
                start, last, _ = self.arc[-1]
                if (
                    key != self.arc_writer
                    or stamp - start >= FRESH_NS
                    or not -1 <= x - last <= 6
                    or any(z[2] == crc for z in self.arc)
                ):
                    self.arc.clear()
        except (KeyError, TypeError, ValueError):
            self.arc.clear()
            self.arc_until = 0
            return
        self.arc_stamp = stamp
        self.arc_writer = key
        self.arc.append((stamp, x, crc))
        while stamp - self.arc[0][0] > 450_000_000:
            self.arc.popleft()
        self.arc_until = 0
        # Reserve the last part for Station approach. Through frame 30
        # the witnessed path still includes at least three R40 curves
        # before the front rail. A 350 ms horizon plus full lease at
        # 500 mm/s and 50 mm coast uses 350 mm. Never reset this budget.
        if (
            len(self.arc) >= 4
            and stamp - self.arc[0][0] >= 180_000_000
            and x <= 30
            and x - self.arc[0][1] >= 3
            and x > self.arc[-3][1]
        ):
            self.arc_until = now + FRESH_NS - (wall - stamp)

    def hallway(self, writer: str, data: str, source: int, wall: int, now: int) -> None:
        """Corroborate travel round the last curve, never a Station edge."""
        try:
            m = json.loads(data)
            stamp = m["stamp_ns"]
            if obsolete_exposure(stamp, self.turn_stamp, wall):
                return
            if not (
                writer
                and (not self.turn_writer or self.turn_writer == writer)
                and type(stamp) is int
                and 0 < stamp <= source <= wall
                and m["landmark"] == "return-bend"
            ):
                raise ValueError
            self.turn_stamp = stamp
            x, y, w, h, area = m["apex"]
            crc = m["fingerprint"]
            if not (
                all(type(k) is int for k in (x, y, w, h, area, crc))
                and 0.90 <= m["tag"] <= 1
                and 1480 <= x <= 1526
                and 560 <= y <= 576
                and 42 <= w <= 90
                and 43 <= h <= 62
                and 820 <= area <= 3300
            ):
                raise ValueError
            if self.turn:
                t, px, py, _ = self.turn[-1]
                if (
                    stamp - t >= FRESH_NS
                    or any(z[-1] == crc for z in self.turn)
                    or not (-1 <= x - px <= 10 and -1 <= py - y <= 5)
                ):
                    self.turn.clear()
        except (ValueError, KeyError, TypeError):
            self.turn.clear()
            self.turn_until = 0
            return
        self.turn_writer = writer
        self.turn.append((stamp, x, y, crc))
        while stamp - self.turn[0][0] > 450_000_000:
            self.turn.popleft()
        start, u, v, _ = self.turn[0]
        if (
            len(self.turn) >= 4
            and stamp - start >= 185_000_000
            and x - u >= 4
            and v - y >= 1
            and self.turn[-3][1] < x
        ):
            self.turn_until = now + FRESH_NS - (wall - stamp)

    def turn_covered(self, stage: int, voltage: float, now: int) -> bool:
        # Seven passes from this landmark, earliest measured arrival
        # 12.81 s. Reserve just a single 128 mm straight of that path
        # after the curve plus four R40 pieces. At 500 mm/s a 100 ms
        # gap plus full lease, image latency and 50 mm coast use 350 mm.
        return 2.42 <= voltage <= 2.785 and (
            (stage == 3 and now < self.turn_until)
            or (stage == 4 and now < self.arc_until)
        )

    def optical(
        self, writer: str, data: str, source: int, wall: int, now: int, exit_ns: int
    ) -> None:
        """One registered view of outbound travel, never an arrival vote."""
        try:
            m = json.loads(data)
            stamp = m["stamp_ns"]
            if obsolete_exposure(stamp, self.latest_optical, wall):
                return
            self._curve(m, writer, source, wall, now)
            y = m["outbound"]
            if not (
                m["landmark"] == "station-curve"
                and 0.9 <= m["tag"] <= 1
                and type(y) is int
                and 188 <= y <= 220
                and type(stamp) is int
                and 0 < stamp <= source <= wall
                and wall - stamp < FRESH_NS
                and exit_ns
                and 0 <= now - exit_ns < 4_000_000_000
                and writer
                and m["source"]
                and type(m["fingerprint"]) is int
            ):
                raise ValueError
            identity = writer + "-" + m["source"]
            if self.images:
                last, prev, crc = self.images[-1]
                if (
                    identity != self.camera
                    or not 0 < stamp - last < FRESH_NS
                    or m["fingerprint"] == crc
                    or not -1 <= prev - y <= 4
                ):
                    raise ValueError
        except (ValueError, KeyError, TypeError):
            self.images.clear()
            self.fallback_until = 0
            return
        self.latest_optical = stamp
        self.camera = identity
        self.images.append((stamp, y, m["fingerprint"]))
        while stamp - self.images[0][0] > 500_000_000:
            self.images.popleft()
        if (
            len(self.images) >= 4
            and self.images[0][1] - y >= 3
            and len({p for _, p, _ in self.images}) >= 3
            and self.images[-3][1] > y
        ):
            self.fallback_until = now + FRESH_NS - (wall - stamp)

    def check(
        self,
        now: int,
        *,
        lost: dict[str, int],
        steady: bool,
        exit_ns: int,
        stage: int,
        voltage: float,
        duty: float,
        electrical: bool,
        output: bool,
        idle: bool,
    ) -> str:
        if not lost:
            if self.anchor:
                if not self.restored:
                    self.restored = now
                if now - self.restored >= FRESH_NS:
                    self.anchor = self.restored = 0
                    self.held = 0
            return ""
        self.restored = 0
        if not output:
            return "output_feedback_unverified"
        turn = set(lost) == {"vision"} and self.turn_covered(stage, voltage, now)
        if (
            not steady
            or not (
                turn
                or 2.42 <= voltage <= 2.65
                or (
                    set(lost) == {"vision"}
                    and stage in (1, 2)
                    and 2.65 < voltage <= 2.785
                )
            )
            or duty <= 0
        ):
            return "fresh_landmark_or_feedback_required"
        oldest = min(lost.values()) - FRESH_NS
        if not self.anchor:
            self.held = duty
            self.anchor = oldest
        self.anchor = min(self.anchor, oldest)
        if abs(self.held - duty) > 1e-6:
            return "output_changed_during_observation_gap"
        if (
            turn
            and exit_ns
            and exit_ns <= self.anchor
            and now - self.anchor < MAX_EXPOSURE_NS
        ):
            if idle:
                return "no_load_during_observation_gap"
            return ""
        if not exit_ns or stage not in (1, 2) or self.anchor < exit_ns:
            return "vision_clearance_unverified"
        # The higher-speed envelope has no borrowed low-speed allowance.
        # Charge exit latency, travel to the last observation, one common
        # missing interval, full command lease and empirically bounded coast.
        speed = transit_bound(voltage) if voltage > 2.65 else SPEED_BOUND
        stop = (
            speed * (FRESH_NS * 1e-9 + (0.30 if voltage > 2.85 else 0.10))
            if voltage > 2.65
            else STOP_MM
        )
        remaining = OPEN_MM - speed * (self.anchor - exit_ns + FRESH_NS) * 1e-9
        travel = speed * (now - self.anchor) * 1e-9
        if travel + stop >= remaining:
            return "stopped before the bend because position uncertainty exceeded remaining clearance"
        if now - self.anchor >= MAX_EXPOSURE_NS:
            return (
                "vision_recovery_timeout"
                if "vision" in lost
                else "shared_observation_budget_exhausted"
            )
        optical = now < self.fallback_until
        if idle:
            return "no_load_during_observation_gap"
        if any(k in lost for k in (*topics.METERS, "pair")) and not optical:
            return "unpaired_meters_without_registered_progress"
        if not (optical or electrical):
            return "vision_progress_unverified"
        return ""

    @staticmethod
    def requirement(plan: Any) -> str:
        """Name the observation required for motion independently of scoring."""
        if plan.hold or plan.braking:
            return "station_rest"
        if plan.start_clear or not plan.exit_time or not plan.active:
            return "registered_launch"
        if not plan.view.away or plan.entered or plan.edge or plan.unknown:
            return "station_approach"
        return {1: "open", 2: "open", 3: "hallway_bend", 4: "falcon_arc"}.get(
            plan.route.stage, "direct"
        )

    def decide(
        self,
        plan: Any,
        now: int,
        deadlines: dict[str, int],
        paired: int,
        status: dict[str, Any],
        *,
        optional_pad: bool = False,
    ) -> str:
        lost = {
            k: deadlines.get(k, 0)
            for k in (*topics.METERS, topics.ADC)
            if deadlines.get(k, 0) <= now
        }
        if paired <= now:
            lost["pair"] = paired
        vision = plan.view.lost_at or plan.vision_lost or plan.view.until
        vision = min(vision, deadlines.get(topics.CHECKERBOARD, vision))
        if now >= vision:
            lost["vision"] = vision
        if not lost and not self.anchor:
            return ""
        steady = bool(
            self.requirement(plan) in ("open", "hallway_bend", "falcon_arc")
            and plan.rolling_v
            == status.get("requested_voltage")
            == status.get("ramped_voltage")
        )
        issue = self.check(
            now,
            lost=lost,
            steady=steady,
            exit_ns=plan.exit_time,
            stage=plan.route.stage,
            voltage=plan.rolling_v,
            duty=status.get("duty_cycle", 0),
            electrical=plan.cruise.advancing(plan.route.stage, now),
            output=bool(
                status.get("feedback_fresh")
                and status.get("measured_voltage", 0) >= 1.5
                and now
                < min(
                    deadlines.get(k, 0)
                    for k in (topics.CONDUCTOR, topics.STATUS, topics.INPUT)
                    if k != topics.INPUT or not optional_pad
                )
            ),
            idle=bool(plan.route.idle),
        )
        channels = tuple(sorted(lost))
        if channels != self.previous and not issue:
            if any(k in lost for k in topics.METERS) or "pair" in lost:
                self.holes += 1
            plan.events.append(
                {
                    "phase": "observation_gap" if lost else "observations_restored",
                    "monotonic_ns": now,
                    "unknown": channels,
                    "requires": self.requirement(plan),
                    "held_duty": self.held,
                    "quality_holes": self.holes,
                    "anchor_ns": self.anchor,
                }
            )
            self.previous = channels
        return issue
