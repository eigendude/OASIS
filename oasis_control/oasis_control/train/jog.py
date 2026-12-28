# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Station-local one-shot motion. Monotonic deadlines, original wall ns for observations."""

from __future__ import annotations

import time
from collections import deque
from math import isfinite
from statistics import median

from oasis_control.measurement.support import Row
from oasis_control.train.experiment import LEASE_NS
from oasis_control.train.experiment import Evidence
from oasis_control.train.protection import ElectricalWindow
from oasis_control.train.vision import live


NS: int = 10**9

# Reviewed local stripe branch, mm right of the print. Keep 10 mm inside
# its entry edge and reserve >=100 mm along the requested travel direction.
# These are admission screens, not measured braking distances.
BAND: tuple[int, int] = (-25, 105)
START: dict[str, tuple[int, int]] = {"reverse": (-15, 0), "forward": (80, 95)}

# The installation has no validated loaded reverse transfer yet. An entry
# binds direction, PWM magnitude and pulse ms to a measured signed voltage.
CALIBRATED: dict[tuple[str, int, int], float] = {}


def key(
    direction: str,
    pwm: int | None,
    voltage: float | None,
    pulse: int | None,
    trial: bool,
) -> str:
    if (
        direction not in START
        or type(pulse) is not int
        or pulse <= 0
        or (pwm is None) == (voltage is None)
        or (pwm is not None and (type(pwm) is not int or not 0 < pwm < 255))
        or (
            voltage is not None
            and (
                type(voltage) not in (float, int)
                or not isfinite(voltage)
                or voltage <= 0
            )
        )
    ):
        raise ValueError("Local motion requires one positive magnitude and --pulse-ms")
    if trial:
        # One non-renewable write inside the 250 ms firmware timeout.
        # Count 59 has unloaded evidence on both taps. No reverse load
        # curve, startup speed or stopping distance is assumed.
        if pwm != 59 or pulse != 150:
            raise ValueError("Unsupported local commissioning point")
    else:
        matches: list[int] = [
            count
            for (d, count, ms), v in CALIBRATED.items()
            if d == direction and ms == pulse and (pwm == count or voltage == abs(v))
        ]
        if len(matches) != 1:
            raise ValueError("Uncommissioned local operating point")
        pwm = matches[0]
    suffix: str = "-trial" if trial else ""
    return f"drive-j1-{direction}-{pwm}-{pulse}{suffix}"


def position(view: Row, bounds: tuple[int, int] = BAND) -> float:
    rear: float | None = view.get("rear_m")
    if (
        view.get("kind") != "station"
        or view.get("pipeline_valid") is not True
        or view.get("clear") is not False
        or type(rear) not in (int, float)
        or rear is None
        or not bounds[0] <= rear * 1000 <= bounds[1]
    ):
        raise ValueError(f"Need direct Station rear in {bounds} mm")
    return rear * 1000


class Interlock:
    """A single lease. D4 changes only between independent rest windows."""

    def __init__(self, drive: Row, policy: Row, now: int) -> None:
        self.direction: str = drive.get("direction", "forward")
        self.sign: int = -1 if self.direction == "reverse" else 1
        self.pulse: int = drive.get("pulse_ms", 0) * 1_000_000
        self.policy: Row = policy
        self.stage: str = "zero"
        self.start: int = now
        self.start_mono_ns: int = time.monotonic_ns()
        self.issued_mono_ns: int = 0
        self.dispatch_return_ns: int = 0
        self.selected: int = 0
        self.verified: int = 0
        self.issued: int = 0
        self.powered: int = 0
        self.off: int = 0
        self.polarity: int = 0
        self.origin: float | None = None
        self.last: int = 0
        self.points: deque[tuple[int, float]] = deque(maxlen=policy["frames"])
        self.travel: list[tuple[int, float]] = []
        self.motion: Row = {}
        self.guard: ElectricalWindow = ElectricalWindow(policy)

    def rest(self) -> float | None:
        p: Row = self.policy
        if (
            len(self.points) < p["rest_frames"]
            or self.points[-1][0] - self.points[0][0] < p["rest_s"] * NS
        ):
            return None
        x: list[float] = [v for _, v in self.points]
        return median(x) if max(x) - min(x) <= p["spread_mm"] else None

    def observe(self, rows: list[Row], now: int) -> None:
        p: Row = self.policy
        for row in rows:
            t: int = row["ns"]
            if row["kind"] == "raw" and self.issued and t > self.issued:
                self.guard.observe(t, row["values"])
            if row["kind"] == "camera_fault":
                raise ValueError("Lost Station camera")
            if row["kind"] != "station" or t <= self.start:
                continue
            if not self.last < t <= now or (
                self.last and t - self.last > p["gap_s"] * NS
            ):
                raise ValueError("Station exposure gap or reordering")
            self.last = t
            x: float = position(row)
            spread: float = p["spread_mm"]
            if not self.issued or t <= self.issued:
                if (
                    self.points
                    and abs(x - self.points[0][1]) > spread
                    or (self.origin is not None and abs(x - self.origin) > spread)
                ):
                    raise ValueError("Unexpected motion at zero")
                if not self.issued and t > self.verified:
                    self.points.append((t, x))
                continue
            if self.origin is None:
                raise ValueError("Missing Station origin")
            dx: float = self.sign * (self.origin - x)
            if dx < max([0.0] + [v for _, v in self.travel]) - 2 * spread:
                raise ValueError("Wrong direction or rollback")
            if self.powered and t >= self.powered:
                self.travel.append((t, dx))
                if len(self.travel) >= 3 and not self.motion:
                    a, y = self.travel[0]
                    # Require resolved intermediate travel and endpoint
                    # separation even after carrying both endpoint errors
                    radius: float = 2 * spread * max(1, (now - t) / (t - a))
                    if (
                        dx > p["depart_mm"]
                        and dx - y > radius
                        and any(
                            y + spread < d < dx - spread for _, d in self.travel[1:-1]
                        )
                    ):
                        self.motion = {
                            "ns": t,
                            "displacement_m": self.sign * dx / 1000,
                            "first_ns": a,
                            "velocity_m_s": self.sign * (dx - y) * 1e6 / (t - a),
                        }
            if self.off and t > self.off:
                self.points.append((t, x))

    def check_view(self, state: Row, now: int) -> None:
        if (
            not live(state, now)
            or now - state["view"]["ns"] > self.policy["gap_s"] * NS
        ):
            raise ValueError("Stale Station observation")
        position(state["view"])
        if self.last and now - self.last > self.policy["gap_s"] * NS:
            raise ValueError("Expired direct position")

    def prepare(self, e: Evidence, state: Row, now: int) -> bool:
        """True requests exactly one unpowered D4 selection."""
        self.check_view(state, now)
        if self.issued:
            return False
        elapsed: int = time.monotonic_ns() - self.start_mono_ns
        if not 0 <= elapsed < 4 * NS or state.get("return_requested"):
            raise ValueError("Interrupted selection or origin deadline")
        if not e.zero_ns or not e.confirmed or not 0 <= now - e.zero_ns < LEASE_NS:
            if self.verified:
                raise ValueError("Lost selection zero")
            return False
        if self.stage == "zero":
            self.stage = "rest"
            self.points.clear()
        if self.stage == "rest":
            x: float | None = self.rest()
            if x is None:
                return False
            if (
                self.pulse
                and not START[self.direction][0] <= x <= START[self.direction][1]
            ):
                raise ValueError("Insufficient local travel reserve")
            self.origin = x
            self.stage = "select"
            return True
        if (
            self.stage == "select"
            and e.zero_ns > self.selected
            and e.direction == self.sign
        ):
            self.stage = "recheck"
            self.verified = e.zero_ns
            self.points.clear()
        if self.stage == "recheck" and self.rest() is not None and elapsed >= NS:
            self.stage = "ready"
        return False

    def admit(self, e: Evidence, state: Row, now: int) -> None:
        self.check_view(state, now)
        if (
            self.stage != "ready"
            or self.issued
            or e.direction != self.sign
            or not 0 < self.selected < self.verified <= e.zero_ns <= now
            or now - e.zero_ns >= LEASE_NS
            or self.rest() is None
            or not self.last
            or self.origin is None
            or abs(position(state["view"]) - self.origin) > self.policy["spread_mm"]
        ):
            raise ValueError("Direction or physical rest unverified")
        self.issued_mono_ns = time.monotonic_ns()
        if not NS <= self.issued_mono_ns - self.start_mono_ns < 4 * NS:
            raise ValueError("Expired selection")
        self.issued = now
        self.points.clear()
        self.stage = "pulse"

    def due(self) -> bool:
        return bool(
            self.issued
            and self.pulse
            and time.monotonic_ns() >= self.issued_mono_ns + self.pulse
        )

    def dispatched(self, deadline: float) -> None:
        self.dispatch_return_ns = time.monotonic_ns()
        if self.due() or self.dispatch_return_ns / NS >= deadline:
            raise TimeoutError("Late pulse dispatch")

    def timing(self, e: Evidence, withdrawal: int, returned: int) -> Row:
        # Neither a publish nor a scan supplies both electrical edges.
        due: int = self.issued_mono_ns + self.pulse
        return {
            "target_ns": self.pulse,
            "issued_mono_ns": self.issued_mono_ns,
            "due_mono_ns": due,
            "dispatch_return_mono_ns": self.dispatch_return_ns or None,
            "withdraw_mono_ns": withdrawal,
            "withdraw_return_mono_ns": returned,
            "offset_ns": withdrawal - due,
            "first_signed_rail_ns": e.first_signed_ns or None,
            "last_signed_rail_ns": e.polarity_ns or None,
            "first_zero_ns": (
                e.first_zero_ns
                if e.changed >= self.issued and not e.target and e.first_zero_ns
                else None
            ),
            "applied_duration_ns": None,
        }

    def finish(self, now: int) -> float:
        x: float | None = self.rest()
        if (
            not self.motion
            or not self.polarity
            or not self.off
            or x is None
            or self.origin is None
            or self.sign * (self.origin - x) <= self.policy["depart_mm"]
            or not 0 <= now - self.last < self.policy["gap_s"] * NS
        ):
            raise ValueError("Unverified polarity, motion or final physical rest")
        return x
