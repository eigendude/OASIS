################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Pickup evidence and one operator handoff for independent experiment roles."""

from __future__ import annotations

import json
import math
import os
from dataclasses import asdict
from dataclasses import dataclass
from pathlib import Path
from typing import Any
from typing import Generic
from typing import TypeVar

from oasis_control.train import topics
from oasis_control.train.placement import FRESH_NS


T = TypeVar("T")


class ScanPairs(Generic[T]):
    """Join two ordered DDS streams only by identical MCU capture stamp."""

    def __init__(self) -> None:
        self.pending: dict[str, dict[int, T]] = {k: {} for k in topics.METERS}

    def clear(self) -> None:
        for stream in self.pending.values():
            stream.clear()

    def add(self, topic: str, stamp: int, value: T) -> tuple[T, T] | None:
        a, b = topics.METERS
        mine = self.pending[topic]
        other = self.pending[b if topic == a else a]
        # Once one writer passes an unmatched scan it can never pair.
        for old in list(other):
            if old < stamp:
                del other[old]
        if stamp in other:
            match = other.pop(stamp)
            return (value, match) if topic == a else (match, value)
        if not other:
            mine[stamp] = value
            if len(mine) > 8:
                del mine[next(iter(mine))]
        return None


# Station's 10 Hz ACS pair at open circuit is about 115 / 50 mA. The
# narrow box deliberately excludes low downhill currents at Station.
LOSS = "pickup_loss"
TRACK = "track_load_loss"


@dataclass(frozen=True)
class Loss:
    stamp_ns: int
    motor: str | None
    source: str
    station_a: float | None = None
    far_a: float | None = None

    @property
    def reason(self) -> str:
        return LOSS if self.motor else TRACK


class Pickup:
    """One decision per physical scan. No inputs from motion, audio or share."""

    def __init__(self, motors: tuple[str, ...]) -> None:
        self.motors = motors
        self.loss: Loss | None = None
        self.interruption: Loss | None = None
        self.last: int = 0
        self.halves = ScanPairs[float]()
        self.idle: int = 0
        self.loaded: int = 0
        self.verified: int = 0
        self.direction: int = 0

    def reset(self) -> None:
        self.halves.clear()
        self.idle = self.loaded = self.direction = self.verified = 0

    @staticmethod
    def powered(s: dict[str, Any]) -> bool:
        sign: int = 1 if s["requested_voltage"] > 0 else -1
        return bool(
            sign * s["requested_voltage"] >= 1.25
            and sign * s["ramped_voltage"] >= 1.25
            and sign * s["duty_cycle"] > 0
            and sign * s["measured_voltage"] >= 0.85
            and s["feedback_fresh"]
            and s["permitted"]
            and s["phase"] == "running"
        )

    def individual(
        self, motor: str, stamp: int, wall: int, status: dict[str, Any]
    ) -> None:
        """For a trusted, already confirmed motor-local open pickup event only."""
        if (
            motor in self.motors
            and 0 < stamp <= wall < stamp + FRESH_NS
            and self.powered(status)
            and not self.loss
        ):
            self.loss = Loss(stamp, motor, "individual")

    def observe(
        self,
        topic: str,
        stamp: int,
        current: float,
        wall: int,
        s: dict[str, Any],
        *,
        allow_pause: bool = False,
    ) -> None:
        if self.loss:
            return
        if not self.powered(s):
            self.reset()
            return
        sign = 1 if s["requested_voltage"] > 0 else -1
        if self.direction != sign:
            self.reset()
            self.direction = sign
        if topic not in topics.METERS or stamp <= self.last:
            return
        pair = self.halves.add(topic, stamp, current)
        if pair is None:
            return
        station, far = pair
        if not (
            0 < stamp <= wall < stamp + FRESH_NS
            and all(0 <= i < math.inf for i in (station, far))
        ):
            self.reset()
            return
        if not 50_000_000 <= stamp - self.last <= 160_000_000:
            self.idle = self.loaded = 0
        self.last = stamp
        idle = 0.100 <= station <= 0.140 and 0.040 <= far <= 0.059
        self.idle = self.idle + 1 if idle else 0
        # A new launch needs positive paired evidence, not simply absence
        # of an idle match. These are individual channels, not a total RMS.
        self.loaded = self.loaded + 1 if far >= 0.061 or station >= 0.155 else 0
        if self.loaded >= 2 and not self.verified:
            self.verified = stamp
        if self.idle >= 2:
            motor = self.motors[0] if len(self.motors) == 1 else None
            evidence = Loss(stamp, motor, "paired_feeders", station, far)
            # A previously loaded, sighted bridge launch can briefly go
            # quiet (L30, L34). Initial open pickups L22/L23, individual
            # faults, multiple motors and repeats always keep the latch.
            if (
                allow_pause
                and motor == "01"
                and sign == 1
                and self.verified
                and 0 < stamp - self.verified <= 1500000000
                and self.interruption is None
            ):
                self.interruption = evidence
            else:
                self.loss = evidence


@dataclass(frozen=True)
class Handoff:
    """Shared by both clients. The stop must already be on the wire."""

    epoch: str
    rear_mm: float | None
    evidence: Loss

    def block(self, root: Path) -> None:
        target = root / "pickup.hold"
        temp = root / (self.epoch + f".pickup-{os.getpid()}")
        try:
            with temp.open("x") as stream:
                json.dump(asdict(self), stream, allow_nan=False)
            try:
                os.link(temp, target)
            except FileExistsError:
                if self.read(root).epoch != self.epoch:
                    raise ValueError("Unresolved pickup handoff")
        finally:
            temp.unlink(missing_ok=True)

    @classmethod
    def read(cls, root: Path) -> Handoff:
        data = json.loads((root / "pickup.hold").read_text())
        return cls(data["epoch"], data["rear_mm"], Loss(**data["evidence"]))

    def notify_once(self, root: Path, *, released: bool) -> bool:
        if not released or self.read(root).epoch != self.epoch:
            return False
        try:
            os.link(root / "pickup.hold", root / (self.epoch + ".pickup-notice"))
        except FileExistsError:
            return False
        return True

    def witnessed_start(self, prior: Path) -> None:
        """Require matching stop evidence from both roles after a visible launch."""
        if not (
            self.evidence.motor == "01"
            and self.evidence.source == "paired_feeders"
            and self.rear_mm is not None
            and 30 <= self.rear_mm <= 60
            and (prior / "epoch").read_text().strip() == self.epoch
        ):
            raise ValueError("No comparable single motor launch")
        for label in ("test", "supervise"):
            records = [
                json.loads(line)
                for line in (prior / (label + ".log")).read_text().splitlines()
                if line.startswith("{")
            ]
            (launch,) = [
                r
                for r in records
                if r.get("phase") == "forward" and r["event"] == "sequence"
            ]
            (loss,) = [r for r in records if r["event"] == "pickup_evidence"]
            (summary,) = [r for r in records if r["event"] == "feeder_summary"]
            end = records[-1]
            if not (
                launch["launch_v"] == 2.2
                and launch["trial"] == 1
                and 385 <= launch["x"] <= 480
                and 0 < loss["scan_ns"] - launch["received_ns"] < 3_000_000_000
                and loss["scan_ns"] == self.evidence.stamp_ns
                and loss["source"] == self.evidence.source
                and loss["motor"] == "01"
                and abs(loss["rear_mm"] - self.rear_mm) <= 2
                and 5 <= launch["start_mm"] - loss["rear_mm"] <= 25
                and 0 <= loss["received_ns"] - summary["camera_ns"] < FRESH_NS
                and summary["phase"] == "forward"
                and summary["progress_mm"] >= 5
                and summary["target_v"] == 2.2
                and not summary["bridge"]
                and end["event"] == "finished"
                and end["reason"] == LOSS
                and end["zero_requested"]
                and end["measured_near_zero"]
            ):
                raise ValueError("No witnessed progress before pickup stop")

    def witnessed_shift(
        self, root: Path, epoch: str, frames: list[dict[str, Any]]
    ) -> bool:
        """A small reseat needs independent body flow against the fixed wall."""
        path = root / (self.epoch + ".body-shift")
        if not path.exists():
            return False
        proof = json.loads(path.read_text())
        if not (
            self.evidence.motor == "01"
            and self.evidence.source == "paired_feeders"
            and self.epoch == proof["from_epoch"]
            and epoch == proof["idle_epoch"]
            and self.epoch != epoch
            and len(frames) >= 24
            and self.evidence.stamp_ns
            < proof["before_ns"]
            < proof["after_ns"]
            < frames[0]["stamp_ns"]
            and proof["body_points"] >= 80
            and proof["wall_points"] >= 20
            and abs(proof["wall_dx"]) <= 0.5
            and abs(proof["body_dy"]) <= 1
            and 4 <= abs(proof["body_dx"] - proof["wall_dx"]) <= 32
            and abs(proof["body_dx"] - (proof["to_x"] - proof["from_x"])) <= 1
            and self.rear_mm is not None
            and abs(proof["from_mm"] - self.rear_mm) <= 2
            and all(
                abs(f["x"] - proof["to_x"]) <= 1
                and (f["x"] - proof["from_x"]) * proof["body_dx"] > 0
                and abs(f["x"] - proof["from_x"]) >= 4
                and abs(f["mm"] - proof["to_mm"]) <= 0.6
                for f in frames
            )
        ):
            return False
        return True

    def operator_check(
        self, prior: Path, study: Path, epoch: str, first_ns: int
    ) -> None:
        """Bind a human observation to one released alarm and one new study."""
        plan = json.loads((study / "plan.json").read_text())
        report = plan["operator_motion"]
        verdict = json.loads((prior / "mission-result.json").read_text())
        issued = report["reported_ns"]
        attempts = (study / "attempts").read_text().split()
        if not (
            len(attempts) == 1
            and (prior.parent / attempts[0] / "queue-ticket").read_text().split()
            == [study.name, "none"]
            and plan["motor"] == self.evidence.motor == "01"
            and self.evidence.source == "paired_feeders"
            and type(issued) is int
            and self.evidence.stamp_ns < issued < first_ns
            and report["after"] == verdict["attempt"] == prior.name
            and verdict["released"] is True
            and not verdict["needs_nudge"]
            and (prior / "epoch").read_text().strip() == self.epoch
            and (prior / "post-idle.epoch").read_text().strip() == epoch
            and self.epoch != epoch
        ):
            raise ValueError("Operator observation unrelated to held pickup")
        for role in ("test", "supervise"):
            result = verdict["roles"][role]
            if not (result["zero"] is True and result["reason"] == "pickup_loss"):
                raise ValueError("Unresolved prior stop")
            records = [
                json.loads(line)
                for line in (prior / (role + ".log")).read_text().splitlines()
                if line.startswith("{")
            ]
            final = records[-1]
            if not (
                final["event"] == "finished"
                and final["reason"] == "pickup_loss"
                and final["zero_requested"]
                and final["measured_near_zero"]
                and self.evidence.stamp_ns < final["received_ns"] < issued
                and any(
                    e["event"] == "pickup_evidence"
                    and e["source"] == self.evidence.source
                    and e["motor"] == self.evidence.motor
                    and abs(e["scan_ns"] - self.evidence.stamp_ns) < FRESH_NS
                    for e in records
                )
            ):
                raise ValueError("Unverified pickup stop before operator report")

    def repositioned(
        self,
        frames: list[dict[str, Any]],
        wall: int,
        *,
        same_pose: bool = False,
        operator: tuple[Path, Path] | None = None,
        evidence_root: Path | None = None,
        epoch: str = "",
    ) -> float:
        """Use the same registered rear landmark after a verified idle stop."""
        from oasis_control.train.departure import Departure

        if self.rear_mm is None or len(frames) < 24:
            raise ValueError("No comparable pickup pose")
        stamps = [m["stamp_ns"] for m in frames]
        positions = [m["mm"] for m in frames]
        if operator:
            self.operator_check(*operator, epoch, stamps[0])
        if not (
            self.evidence.stamp_ns < stamps[0]
            and stamps[-1] - stamps[0] >= 2_000_000_000
            and 0 <= wall - stamps[-1] < FRESH_NS
            and all(0 < b - a < FRESH_NS for a, b in zip(stamps, stamps[1:]))
            and all(
                m.get("rail_version") == 1
                and Departure.plan(
                    m["x"],
                    m["mm"],
                    m["exit_mm"],
                    m.get("lower_corners") is True,
                    m.get("left_cell_overlap_mm"),
                )
                for m in frames
            )
            and max(positions) - min(positions) <= 2
            and (
                max(abs(x - self.rear_mm) for x in positions) <= 2
                if same_pose
                else (
                    operator is not None
                    or min(abs(x - self.rear_mm) for x in positions) >= 15
                    or (
                        evidence_root is not None
                        and self.witnessed_shift(evidence_root, epoch, frames)
                    )
                )
            )
        ):
            raise ValueError("Need a newly settled pickup pose")
        return float(positions[-1])
