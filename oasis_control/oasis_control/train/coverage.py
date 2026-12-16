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
from oasis_control.train.placement import FRESH_NS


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

    def optical(
        self, writer: str, data: str, source: int, wall: int, now: int, exit_ns: int
    ) -> None:
        """One registered view of outbound travel, never an arrival vote."""
        try:
            m = json.loads(data)
            stamp, y = m["stamp_ns"], m["outbound"]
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
        if not steady or not 2.42 <= voltage <= 2.65 or duty <= 0:
            return "fresh_landmark_or_feedback_required"
        oldest = min(lost.values()) - FRESH_NS
        if not self.anchor:
            self.held = duty
            self.anchor = oldest
        self.anchor = min(self.anchor, oldest)
        if abs(self.held - duty) > 1e-6:
            return "output_changed_during_observation_gap"
        if not exit_ns or stage not in (1, 2) or self.anchor < exit_ns:
            return "vision_clearance_unverified"
        # The higher-speed envelope has no borrowed low-speed allowance.
        # Charge exit latency, travel to the last observation, one common
        # missing interval, full command lease and empirically bounded coast.
        remaining = OPEN_MM - SPEED_BOUND * (self.anchor - exit_ns + FRESH_NS) * 1e-9
        travel = SPEED_BOUND * (now - self.anchor) * 1e-9
        if travel + STOP_MM >= remaining:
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

    def decide(
        self,
        plan: Any,
        now: int,
        deadlines: dict[str, int],
        paired: int,
        status: dict[str, Any],
    ) -> str:
        lost = {
            k: deadlines.get(k, 0)
            for k in (*topics.METERS, topics.ADC)
            if deadlines.get(k, 0) <= now
        }
        if paired <= now:
            lost["pair"] = paired
        vision = plan.view.lost_at or plan.vision_lost or plan.view.until
        if now >= vision:
            lost["vision"] = vision
        if not lost and not self.anchor:
            return ""
        steady = bool(
            plan.active
            and plan.view.away
            and not plan.hold
            and not plan.entered
            and not plan.start_clear
            and not plan.braking
            and not plan.edge
            and not plan.unknown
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
                    "held_duty": self.held,
                    "quality_holes": self.holes,
                    "anchor_ns": self.anchor,
                }
            )
            self.previous = channels
        return issue
