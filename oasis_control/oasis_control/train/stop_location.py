# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Read-only optical context for the Mac console. All stamps are Unix ns."""

from __future__ import annotations

from bisect import bisect_right
from collections import deque
from dataclasses import asdict
from dataclasses import dataclass
from math import isfinite
from typing import Any


# Integer nanoseconds per millisecond. Keep Unix stamps exact until display
MS: int = 1_000_000
# BoxcarEstimate camera bits, least significant first
VIEWS: tuple[str, ...] = ("Station", "Hallway", "Falcon", "Kinect", "Desk")


@dataclass(frozen=True)
class Estimate:
    """Tracker query ns, wrapped rear metres, signed m/s, conditional variance and mask."""

    ns: int
    position_m: float
    velocity_mps: float
    variance_m2: float
    cameras: int
    # Row-major position/velocity covariance, SI, conditional on association
    covariance: tuple[float, ...] = ()


@dataclass(frozen=True)
class Support:
    """Query ns, optical state, contributing exposure ns and camera mask."""

    ns: int
    state: str
    observed_ns: int
    cameras: int


def section(piece: int) -> str:
    """Label the piece after each joint in the 78-piece model and bridge survey."""
    for start, end, name in (
        (0, 2, "Station"),
        (7, 9, "back Station bridge"),
        (21, 23, "back far bridge"),
        (30, 40, "far turn"),
        (45, 48, "front far bridge"),
        (50, 58, "S-bend"),
        (60, 63, "front Station bridge"),
        (68, 78, "Station turn"),
    ):
        if start <= piece < end:
            return name
    return "outbound" if piece < 30 else "return"


class StopHistory:
    """Bound memory independently of cruise duration. Join by exact query."""

    def __init__(self) -> None:
        # Each 4096-entry buffer covers over two minutes at 30 Hz, allowing
        # for the terminal acknowledgement and fleet closure
        self.tracks: deque[Estimate] = deque(maxlen=4096)
        self.support: deque[Support] = deque(maxlen=4096)
        self.joints: tuple[float, ...] = ()
        self.conflict: bool = False

    def survey(self, joints: tuple[float, ...]) -> None:
        if (
            len(joints) == 79
            and joints[0] == 0.0
            and all(isfinite(b) and a < b for a, b in zip(joints, joints[1:]))
        ):
            if self.joints and self.joints != joints:
                self.conflict = True
            self.joints = joints

    def receive_survey(self, frame: str, distances: tuple[float, ...]) -> None:
        if frame == "T0":
            self.survey(distances)

    def current(self, start: int, now: int) -> dict[str, Any]:
        """Allow a trailing unmatched status only for a live link check."""
        joined: set[int] = {e.ns for e in self.tracks} & {s.ns for s in self.support}
        last: int = max((t for t in joined if start <= t <= now), default=0)
        if (
            last
            and now - last <= 100 * MS
            and not any(last < s.ns <= now and s.state == "lost" for s in self.support)
        ):
            result: dict[str, Any] = self.report(start, last, last)
            row: dict[str, Any] = result.get("near_withdrawal", {})
            if row and now - row["observed_ns"] <= 250 * MS:
                return row
        return {}

    def status(self, message: str) -> None:
        try:
            ns, state, seen, mask = message.split()
            row: Support = Support(int(ns), state, int(seen), int(mask))
        except ValueError:
            return
        if row.ns > 0:
            self.support.append(row)

    def location(self, value: Estimate) -> str:
        pos: float = value.position_m
        if not self.joints:
            return f"{pos:.3f} m from J0 (survey unavailable)"
        piece: int = bisect_right(self.joints, pos) - 1
        return f"{section(piece)} J{piece}–J{(piece + 1) % 78} · {pos:.3f} m from J0"

    def report(self, start: int, stop: int, end: int) -> dict[str, Any]:
        """Use the command time, separately preserving later observations."""
        if not 0 < start <= stop <= end:
            raise ValueError("Invalid session interval")
        # Display the two seconds leading up to the cut and the owner's
        # first second of zero verification, clipped to this request
        low: int = max(start, stop - 2000 * MS)
        high: int = min(end, stop + 1000 * MS)
        tracks: dict[int, Estimate] = {}
        statuses: dict[int, Support] = {}
        conflict: bool = self.conflict
        for value in self.tracks:
            if low <= value.ns <= high:
                if tracks.setdefault(value.ns, value) != value:
                    conflict = True
        for status in self.support:
            if low <= status.ns <= high:
                if statuses.setdefault(status.ns, status) != status:
                    conflict = True
        lines: list[str] = []
        samples: list[dict[str, Any]] = []
        result: dict[str, Any] = {
            "lines": lines,
            "samples": samples,
            "joints_m": self.joints,
            "support": [asdict(statuses[t]) for t in sorted(statuses)],
        }
        if conflict:
            lines.append("Optical location unavailable · conflicting tracker data")
            return result
        last: int = max((t for t in statuses if t <= stop), default=0)
        before: list[dict[str, Any]] = []
        after: list[dict[str, Any]] = []
        for t in sorted(tracks.keys() & statuses.keys()):
            s: Support = statuses[t]
            e: Estimate = tracks[t]
            # Match the 100 ms recent / 750 ms prediction convention of
            # TrainTracker and the five camera bits defined by the model
            if not (
                start <= s.observed_ns <= t
                and s.state in ("recent", "predicted")
                and (s.state == "recent") == (t - s.observed_ns <= 100 * MS)
                and t - s.observed_ns <= 750 * MS
                and 0 < e.cameras == s.cameras < 32
                and isfinite(e.position_m)
                and e.position_m >= 0
                and (not self.joints or e.position_m < self.joints[-1])
                and isfinite(e.velocity_mps)
                and isfinite(e.variance_m2)
                and e.variance_m2 >= 0
                and (
                    not e.covariance
                    or (
                        len(e.covariance) == 4
                        and all(map(isfinite, e.covariance))
                        and e.covariance[0] == e.variance_m2
                        and e.covariance[-1] >= 0
                    )
                )
            ):
                continue
            row: dict[str, Any] = dict(
                **asdict(e),
                state=s.state,
                observed_ns=s.observed_ns,
                location=self.location(e),
            )
            samples.append(row)
            # The optical study scores support within 250 ms. Only include
            # a post-cut estimate if its own recent exposure also follows
            # the cut, regardless of when either message reached the Mac.
            if t <= stop and t - s.observed_ns <= 250 * MS:
                before.append(row)
            if t > stop and s.observed_ns > stop and s.state == "recent":
                after.append(row)
        if before and stop - before[-1]["observed_ns"] <= 2000 * MS:
            prior: dict[str, Any] = before[-1]
            # Require a query within about three tracker ticks before cut
            fresh: bool = (
                last == prior["ns"]
                and stop - last <= 100 * MS
                and stop - prior["observed_ns"] <= 250 * MS
            )
            label: str = (
                "Near withdrawal"
                if fresh
                else "Withdrawal location unknown · last supported"
            )
            lines.append(describe(label, prior, stop))
            result["near_withdrawal" if fresh else "last_supported"] = prior
        else:
            lines.append("Optical location unavailable at withdrawal")
        # Preserve the trajectory across the approach even when the last fix
        # is stale. Repeated queries from one observation add no support.
        trail: list[str] = []
        previous_ns: int = 0
        for sample in before:
            if sample["observed_ns"] - previous_ns >= 400 * MS:
                trail.append(
                    f"{(sample['ns'] - stop) / MS:+.0f} ms "
                    f"{sample['position_m']:.3f} m {sample['velocity_mps']:+.3f} m/s "
                    f"{sample['state']}"
                )
                previous_ns = sample["observed_ns"]
        if after:
            lines.append(describe("After withdrawal", after[-1], stop))
            result["after_withdrawal"] = after[-1]
            if freshcut := result.get("near_withdrawal"):
                if self.joints:
                    delta: float = (
                        after[-1]["position_m"] - freshcut["position_m"]
                    ) % self.joints[-1]
                    if delta > self.joints[-1] / 2:
                        delta -= self.joints[-1]
                    result["post_cut_displacement_m"] = delta
                    lines.append(
                        f"Observed displacement {delta:+.3f} m · physical rest unverified"
                    )
        else:
            lines.append("After withdrawal · no fresh post-cut observation")
        if len(trail) > 1:
            lines.append("Approach from J0 · " + " → ".join(trail))
        return result


def describe(label: str, sample: dict[str, Any], stop: int) -> str:
    sources: str = "+".join(
        name for i, name in enumerate(VIEWS) if sample["cameras"] & (1 << i)
    )
    return (
        f"{label} · rear estimate {sample['location']} · "
        f"{sample['velocity_mps']:+.3f} m/s · {sample['state']} · {sources} · "
        f"query {(sample['ns'] - stop) / MS:+.1f} ms · "
        f"observation {(sample['observed_ns'] - stop) / MS:+.1f} ms · "
        f"conditional position σ {sample['variance_m2'] ** .5:.3f} m"
    )
