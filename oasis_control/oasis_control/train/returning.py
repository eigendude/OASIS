# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""One resident return. No re-entry after withdrawal, no open-loop search."""

from __future__ import annotations

import math
from collections import deque
from statistics import median

from oasis_control.measurement.support import Row
from oasis_control.train import departure
from oasis_control.train import home
from oasis_control.train.experiment import LEASE_NS
from oasis_control.train.feasibility import SCALE
from oasis_control.train.home import NS
from oasis_control.train.protection import ElectricalWindow
from oasis_control.train.vision import live


def key(choice: Row) -> str:
    mode: str = "dock" if choice["slow"] else "run"
    return f"drive-station-{choice['direction']}-{mode}"


def select(state: Row, now: int, expected: str, *, correction: bool = False) -> Row:
    origin: Row = home.pose(state, now)
    if (
        origin.get("stripe_m") is not None
        and abs(origin["stripe_m"] - home.TARGET) <= home.HALF
    ):
        raise ValueError("Inside parking interval. Verify at zero")
    choice: Row | None = home.plan(origin, home.REVIEWED, correction=correction)[
        "selected"
    ]
    if not choice or key(choice) != expected:
        raise ValueError("Unsupported or changed Station route")
    return dict(choice, origin=origin)


def at_zero(s: Row, now: int) -> bool:
    return bool(
        s["confirmed_ns"]
        and s["programmed"] == 0
        and s["volts"] == 0
        and s["tap_v"] == [0, 0]
        and not s["duty"]
        and s["zero_ns"]
        and 0 <= now - s["zero_ns"] < LEASE_NS
    )


class Return:
    """Run at worker decision cadence using only observations already received."""

    def __init__(self, request: Row) -> None:
        self.route: list[int] = request["route"]
        self.drive: Row = request["drive"]
        self.key: str = request["operation"]
        self.policy: Row = request["policy"]
        self.profile: home.Envelope = home.profile(
            self.drive["direction"], home.REVIEWED
        )
        self.limit: int = (request["seconds"] - 1) * NS
        self.start: int = 0
        self.last: int = 0
        self.index: int = 0
        self.hold: int = len(self.route) - 3
        self.correcting: bool = False
        self.motion: Row = {}
        self.origin: Row = {}
        self.goal: float = 0.0
        self.command: int = 0
        self.issued: int = 0
        self.confirmed: int = 0
        self.history: list[list[int]] = []
        self.zero: int = 0
        self.last_progress: int = 0
        self.last_frame: int = 0
        self.local: bool = False
        self.travel: departure.Travel | None = None
        self.samples: deque[tuple[int, float, float]] = deque(
            maxlen=self.policy["frames"]
        )
        self.guard: ElectricalWindow = ElectricalWindow(self.policy)
        self.report: Row = {}
        self.endpoint: float | None = None
        self.finished: bool = False

    def frames(self, s: Row, now: int) -> None:
        for row in s["inputs"]:
            t: int = row["ns"]
            if row["kind"] == "raw":
                self.guard.observe(t, row["values"])
            if row["kind"] == "camera_fault":
                raise ValueError("Station camera fault")
            if row["kind"] != "station":
                continue
            if not self.last_frame < t <= now or (
                self.last_frame and t - self.last_frame > self.policy["gap_s"] * NS
            ):
                raise ValueError("Station exposure gap")
            self.last_frame = t
            if row.get("pipeline_valid") is not True:
                raise ValueError("Invalid camera pipeline")
            if row.get("rear_m") is None:
                if self.samples and not self.local:
                    raise ValueError("Interrupted stripe handoff")
                if self.local and self.issued:
                    raise ValueError("Lost docking stripe")
                continue
            x, r = home.stripe(row, now)
            if self.issued and t > max(self.issued, self.zero):
                self.samples.append((t, x, r))

    def advance(self, i: int, steady: int) -> None:
        self.index = i
        self.command = steady
        self.confirmed = 0

    def launch(self, s: Row, now: int, steady: int, event: Row) -> None:
        if s.get("transition") != "ready":
            self.report["phase"] = "preparing direction"
            return
        e: home.Envelope = self.profile
        if not at_zero(s, now) or s["firmware_direction"] != e.direction:
            raise ValueError("Direction selection or zero missing")
        choice: Row = select(s, now, self.key, correction=self.correcting)
        self.origin = choice["origin"]
        self.goal = choice["end_m"]
        self.local = self.origin["stripe_m"] is not None
        self.motion = {}
        self.report.pop("movement", None)
        self.travel = None
        if not self.local:
            self.travel = departure.Travel(
                self.policy, attended=True, reverse=e.sign < 0
            )
            self.travel.begin(self.origin, now)
        self.issued = self.last_progress = now
        self.samples.clear()
        self.advance(self.index + 1, steady)
        self.report.update(
            phase="correcting position" if self.correcting else "departing",
            direction=e.direction,
            remaining_m=choice["distance_m"],
            origin_m=self.origin["rear_m"],
        )
        event.update(
            selected_ns=s["selected_ns"], direction=e.direction, origin=self.origin
        )

    def local_state(self, now: int) -> tuple[float, float, float, float, float]:
        e: home.Envelope = self.profile
        t, x, r = self.samples[-1]
        a, y, b = self.samples[0]
        dt: float = (t - a) / NS
        delta: float = e.sign * (y - x)
        if delta < -(r + b):
            raise ValueError("Wrong stripe direction")
        speed: float = SCALE * delta / dt if dt else 0.0
        spread: float = SCALE * (r + b) / dt if dt else e.ceiling_m_s
        if not self.motion:
            start: float = self.origin["stripe_m"]
            progress: float = e.sign * (start - x)
            if progress < -(r + self.origin["stripe_radius_m"]):
                raise ValueError("Wrong departure")
            if (
                self.confirmed
                and progress > max(self.policy["depart_mm"] / 1000, r + b)
                and any(
                    self.confirmed <= k < t and b < e.sign * (start - z) < progress - r
                    for k, z, _ in self.samples
                )
            ):
                self.motion = {"ns": t, "displacement_m": e.sign * progress * SCALE}
        if delta > max(r + b, self.policy["advance_mm"] / 1000):
            self.last_progress = t
        if self.motion and now - self.last_progress >= self.policy["stall_s"] * NS:
            raise ValueError("Stalled local approach")
        return (
            e.sign * SCALE * (x - home.TARGET),
            max(0.0, speed),
            (now - t) / NS,
            SCALE * r,
            spread,
        )

    def observe(
        self, s: Row, now: int
    ) -> tuple[float, float, float, float, float] | None:
        e: home.Envelope = self.profile
        if self.local:
            if not self.samples:
                if now - self.issued > e.observation_s * NS:
                    raise ValueError("No post-start stripe")
                return None
            return self.local_state(now)
        if self.travel is None:
            raise ValueError("No direct origin")
        proof: Row = self.travel.update(s, now, self.confirmed or now, not self.motion)
        if not self.motion and self.confirmed and proof.get("measured"):
            self.motion = proof["measured"][0]
        v: float = proof["velocity_mps"]
        rear: float = proof["rear_m"]
        ss, sv, _, vv = proof["covariance"]
        age: float = (now - proof["ns"]) / NS
        # Joint conditional position at future zero, plus shared effects once
        h: float = age + e.delay_bound_s
        radius: float = (
            2 * math.sqrt(max(0.0, ss + 2 * h * sv + h * h * vv)) + proof["shared_m"]
        )
        if self.samples:
            t, x, r = self.samples[-1]
            aligned: float = rear + v * (t - proof["ns"]) / NS
            residual: float = math.remainder(home.axle(x) - aligned, home.LENGTH)
            if abs(residual) > radius + e.registration_m + r * SCALE:
                raise ValueError("Conflicting stripe handoff")
            self.report.update(handoff_m=residual)
            if self.motion and len(self.samples) >= 2 and self.samples[0][0] < t:
                self.local = True
                self.last_progress = t
                return self.local_state(now)
        self.report.update(
            cameras=proof["cameras"],
            query_ns=proof["ns"],
            observed_ns=s["fused"]["observed_ns"],
        )
        return (
            e.sign * (self.goal - rear),
            max(0.0, e.sign * v),
            age,
            radius,
            2 * math.sqrt(vv),
        )

    def powered(self, s: Row, now: int, steady: int, event: Row) -> None:
        e: home.Envelope = self.profile
        pwm: int = self.route[self.index]
        if not self.confirmed and s["confirmed_ns"]:
            if (
                not self.issued < s["confirmed_ns"] <= now
                or s["programmed"] != e.sign * pwm
            ):
                raise ValueError("Unverified signed command")
            self.confirmed = s["confirmed_ns"]
            self.history.append([self.confirmed, e.sign * pwm])
        if self.confirmed and (
            s["confirmed_ns"] != self.confirmed or s["programmed"] != e.sign * pwm
        ):
            raise ValueError("Lost timer confirmation")
        if steady - self.command >= LEASE_NS and not (
            self.confirmed and e.sign * s["volts"] > 0
        ):
            raise ValueError("Missing signed traction")
        point: tuple[float, float, float, float, float] | None = self.observe(s, now)
        if not self.motion and steady - self.command >= self.policy["stall_s"] * 2 * NS:
            raise ValueError("No verified departure")
        if point is None:
            return
        remaining, speed, age, radius, spread = point
        # Keep the fast bound until the new command has actually slowed
        # the vehicle. Confirmation is an upper observation of application.
        prior: float = e.dock_m_s
        if pwm == e.run_pwm or (
            len(self.history) > 0 and abs(self.history[-1][1]) == e.run_pwm
        ):
            prior = e.run_m_s
        elif len(self.history) > 1 and abs(self.history[-2][1]) == e.run_pwm:
            prior = max(
                prior,
                e.run_m_s
                - e.slowdown_m_s2 * max(0.0, (now - self.confirmed) / NS - age),
            )
        forecast: Row = home.predict(e, remaining, speed, age, radius, spread, prior)
        self.report.update(
            forecast,
            velocity_m_s=e.sign * speed,
            local=self.local,
            rear_m=self.goal - e.sign * remaining,
            confirmed=self.history.copy(),
        )
        if forecast["margin_m"] < 0:
            raise ValueError("Insufficient stopping margin")
        if not self.motion:
            if forecast["cut"]:
                raise ValueError("Cutoff before verified motion")
            return
        event["motion"] = self.motion
        self.report.update(movement=self.motion, movement_start_ns=self.issued)
        if pwm == e.run_pwm:
            self.report["phase"] = "returning"
            if forecast["slow"]:
                if not self.confirmed or self.local:
                    raise ValueError("Missed upstream deceleration")
                self.advance(self.index + 1, steady)
                self.report["phase"] = "decelerating"
        else:
            self.report["phase"] = "docking" if self.local else "approaching"
            if forecast["cut"]:
                if not self.local or not self.confirmed or len(self.samples) < 3:
                    raise ValueError("Insufficient direct docking evidence")
                self.report["phase"] = "verifying rest"
                self.advance(self.index + 1, steady)
                self.samples.clear()
                self.zero = 0
                self.finished = self.correcting

    def settle(self, s: Row, now: int, steady: int, event: Row) -> None:
        if self.correcting:
            self.launch(s, now, steady, event)
            return
        if steady - self.command > self.policy["settle_s"] * NS * 2:
            raise ValueError("No terminal rest")
        if not at_zero(s, now):
            if self.zero or steady - self.command >= LEASE_NS:
                raise ValueError("Lost withdrawal zero")
            return
        self.zero = self.zero or s["zero_ns"]
        xs: list[float] = [x for t, x, _ in self.samples if t > self.zero]
        times: list[int] = [t for t, _, _ in self.samples if t > self.zero]
        if (
            len(xs) < self.policy["rest_frames"]
            or times[-1] - times[0] < self.policy["rest_s"] * NS
            or max(xs) - min(xs) > self.policy["spread_mm"] / 1000
        ):
            return
        x: float = median(xs)
        error: float = x - home.TARGET
        self.report.update(rest_m=x, rest_ns=times[-1], off_ns=self.zero, error_m=error)
        if abs(error) <= home.HALF:
            if any(abs(v - home.TARGET) > home.HALF for v in xs):
                raise ValueError("Unresolved parking boundary")
            self.endpoint = x
            self.finished = True
            self.advance(len(self.route) - 1, steady)
            return
        choice: Row | None = home.plan(
            home.pose(s, now), home.REVIEWED, correction=True
        )["selected"]
        if (
            not choice
            or abs(error) * SCALE
            >= abs(self.goal - self.origin["rear_m"]) - self.profile.error_m
        ):
            raise ValueError("Unsupported or ineffective correction")
        e: home.Envelope = home.profile(choice["direction"], home.REVIEWED)
        if (
            e.dock_pwm != self.route[-2]
            or self.profile.correction_m <= 0
            or choice["distance_m"] > self.profile.correction_m
        ):
            raise ValueError("Outside approved correction envelope")
        self.correcting = True
        self.profile = e
        self.key = key(choice)
        self.issued = 0
        self.samples.clear()
        self.report.update(phase="preparing correction", correction=e.direction)
        event["correction"] = e.direction

    def step(self, s: Row, now: int, steady: int) -> Row:
        self.start = self.start or steady
        if (
            self.finished
            or not self.last < steady < self.start + self.limit
            or s["phase"] != "run"
            or s["index"] != self.index
            or s["pwm"] != self.route[self.index]
            or s["drive"] != self.drive
            or s["estop"]
            or s["fault"]
            or s.get("return_requested")
            or not live(s, now)
            or s.get("diagnostic_loss")
            or s.get("sources_ready") is not True
        ):
            raise ValueError("Lost Station return admission")
        self.last = steady
        self.frames(s, now)
        event: Row = {"decision_mono_ns": steady}
        before: int = self.index
        if not self.index:
            self.launch(s, now, steady, event)
        elif self.index == self.hold:
            self.settle(s, now, steady, event)
        else:
            self.powered(s, now, steady, event)
        if before != self.index:
            event.update(requested=self.route[self.index])
        return dict(event, mission=self.report.copy())
