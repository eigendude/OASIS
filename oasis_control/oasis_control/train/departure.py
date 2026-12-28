# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Exact registered rear observations. A posterior can veto but never prove travel."""

from __future__ import annotations

from bisect import bisect_right
from dataclasses import asdict
from dataclasses import dataclass
from math import isfinite
from math import remainder
from math import sqrt
from statistics import median

from oasis_control.measurement.support import Row
from oasis_control.train.regulation import CIRCUIT
from oasis_control.train.regulation import FRESH
from oasis_control.train.regulation import LOSS
from oasis_control.train.regulation import supported
from oasis_control.train.track import JOINTS


NS: int = 10**9
# Terminal two-view screen from the optical-only rest assessment, SI units
WINDOW: int = 1_500_000_000
AGREEMENT: float = 0.045
# Never accept a registration allowance larger than half the axle chord
MAX_SHARED: float = 0.080


@dataclass(frozen=True)
class Fix:
    """One color exposure, exactly registered and associated by the exact log."""

    ns: int
    camera: int
    rear_m: float
    local_m: float
    shared_m: float
    emission_ns: int
    received_ns: int
    sequence: int
    correction_m: float
    winding: bool


def parse(
    message: str, receipt: int, sequence: int, *, modulo: bool = False
) -> Fix | None:
    """Only the final-only evidence stream has this wire format."""
    w: list[str] = message.split()
    if len(w) != 33:
        raise ValueError("Unknown optical schema")
    t, view, emitted, count, selected = (int(w[i]) for i in (0, 1, 5, 6, 21))
    if not (0 < t <= emitted <= receipt and 0 <= count <= 2 and -1 <= selected < count):
        raise ValueError("Invalid optical epoch or association")
    if selected < 0 or view == 8:
        return None
    i: int = 7 + 5 * selected
    x, local, score, shared, support, bias, extra = (
        float(w[j]) for j in (*range(i, i + 5), 31, 32)
    )
    if not (
        view in (1, 2, 4, 16)
        and all(map(isfinite, (x, local, score, shared, support, bias, extra)))
        and (-0.128 if view == 1 else 0) <= x <= CIRCUIT
        and local > 0
        and shared >= 0
        and extra >= 0
    ):
        raise ValueError("Invalid direct fix")
    # End fragments have unresolved body offset. Keep the raw stream for replay
    if (
        w[28] not in ("side", "stripe", "end")
        or w[27] not in (("0", "1") if modulo else ("1",))
        or local > 0.032
        or shared + extra > MAX_SHARED
        or support <= 0
    ):
        return None
    return Fix(
        t,
        view,
        (x - bias) % CIRCUIT,
        local,
        shared + extra,
        emitted,
        receipt,
        sequence,
        bias,
        w[27] == "1",
    )


class Direct:
    """Bounded history. One producer lifetime per monitoring interval."""

    def __init__(self) -> None:
        self.rows: dict[tuple[int, int], Fix] = {}
        self.fault: str = ""
        self.until: int = 0
        self.publisher: bytes = b""
        self.single: bool = False

    def receive(self, message: str, receipt: int, sequence: int, gid: bytes) -> None:
        try:
            if not gid or (self.publisher and self.publisher != gid):
                raise ValueError("Changed optical publisher")
            self.publisher = gid
            # The exact log can lose its original winding after relocation.
            # Retain modulo fixes for a new drive, never for a T0 program.
            fix: Fix | None = parse(message, receipt, sequence, modulo=True)
            if not fix or receipt - fix.ns > WINDOW:
                return
            key: tuple[int, int] = (fix.camera, fix.ns)
            if key in self.rows:
                previous: Fix = self.rows[key]
                if (
                    fix.rear_m,
                    fix.local_m,
                    fix.shared_m,
                    fix.emission_ns,
                    fix.correction_m,
                    fix.winding,
                ) != (
                    previous.rear_m,
                    previous.local_m,
                    previous.shared_m,
                    previous.emission_ns,
                    previous.correction_m,
                    previous.winding,
                ):
                    raise ValueError("Conflicting exposure")
                return
            if len(self.rows) >= 128:
                self.rows = {
                    k: v for k, v in self.rows.items() if v.ns >= receipt - WINDOW
                }
                if len(self.rows) >= 128:
                    raise ValueError("Optical history overflow")
            self.rows[key] = fix
        except (ValueError, OverflowError) as error:
            self.fault = str(error)

    def snapshot(self, now: int, *, modulo: bool = False) -> Row:
        """Carry provenance and local and shared scales without averaging."""
        if self.fault or not self.single or now >= self.until:
            return {"fault": self.fault or "Need one live exact optical publisher"}
        views: list[Row] = []
        for bit in (1, 2, 4, 16):
            group: list[Fix] = sorted(
                (
                    v
                    for v in self.rows.values()
                    if v.camera == bit
                    and (modulo or v.winding)
                    and 0 <= now - v.ns <= WINDOW
                ),
                key=lambda v: v.ns,
            )
            if not group or now - group[-1].ns > FRESH:
                continue
            last: Fix = group[-1]
            if modulo:
                # Do not bridge a loss of the original branch in a secant
                for i in range(len(group) - 2, -1, -1):
                    if group[i].winding != last.winding:
                        group = group[i + 1 :]
                        break
            values: list[float] = [
                last.rear_m + remainder(v.rear_m - last.rear_m, CIRCUIT) for v in group
            ]
            row: Row = asdict(last)
            row["samples"] = [
                [v.ns, v.rear_m, v.local_m, v.shared_m, v.sequence]
                + ([v.correction_m] if modulo else [])
                for v in group
                if now - v.ns <= 750_000_000
            ]
            if len(group) >= 6 and last.ns - group[0].ns >= 850_000_000:
                times: list[float] = [(v.ns - last.ns) / NS for v in group]
                mean: float = sum(times) / len(times)
                slope: float = sum(
                    (t - mean) * (x - last.rear_m) for t, x in zip(times, values)
                ) / sum((t - mean) ** 2 for t in times)
                spread: float = max(values) - min(values)
                gap: int = max(b.ns - a.ns for a, b in zip(group, group[1:]))
                stable: bool = abs(slope) < 0.012 and spread <= 0.025
                row.update(
                    first_ns=group[0].ns,
                    n=len(group),
                    gap_ns=gap,
                    span_m=spread,
                    rate_m_s=slope,
                    median_m=median(values) % CIRCUIT,
                    allowance_m=max(v.shared_m + v.local_m for v in group),
                    stable=stable,
                    still=gap <= 200_000_000 and stable,
                )
            views.append(row)
        return {"views": views, "publisher": self.publisher.hex()}


class Waiting(ValueError):
    """Transient absence of support within the original decision budget."""


def current(state: Row, now: int, *, at_origin: bool = False) -> list[Row]:
    direct: Row = state.get("direct", {})
    if direct.get("fault"):
        if direct["fault"] == "Need one live exact optical publisher":
            raise Waiting(direct["fault"])
        raise ValueError(direct["fault"])
    f: Row = state.get("fused", {})
    if not supported(f, now):
        raise Waiting("No fresh matched fused estimate")
    # A gap between color exposures must not mask a failed rest check
    if at_origin:
        if f["covariance"][0] > AGREEMENT**2:
            raise ValueError(
                f"Fused position σ {1000 * sqrt(f['covariance'][0]):.1f} mm "
                f"exceeds {1000 * AGREEMENT:g} mm"
            )
        if abs(f["velocity_mps"]) > 0.06:
            raise ValueError(
                f"Fused speed {abs(f['velocity_mps']):.3f} m/s exceeds rest limit"
            )
    views: list[Row] = [
        v for v in direct.get("views", []) if 0 <= now - v["ns"] <= FRESH
    ]
    if not views or not direct.get("publisher"):
        raise Waiting("No fresh exact color exposure")
    return views


def location(state: Row, now: int) -> Row:
    """Return only supported optical updates for passive console display."""
    f: Row = state.get("fused", {})
    try:
        if supported(f, now):
            return {
                **f,
                "joint": bisect_right(JOINTS, f["position_m"] * 1000) - 1,
                "age_ns": now - f["observed_ns"],
            }
    except ValueError as error:
        return {"fault": str(error)}
    return {"fault": "No fresh optical position"}


def origin(
    state: Row,
    now: int,
    expected_mm: int | None = None,
    since: int = 0,
    *,
    attended: bool = False,
) -> Row:
    views: list[Row] = current(state, now, at_origin=True)
    rest: list[Row] = [v for v in views if v.get("still") and v["first_ns"] >= since]
    # A fixed drive needs one continuous, stationary reference for
    # relative travel. Trials also need independent absolute registration.
    if attended and not rest:
        raise Waiting("Need continuous exact color rest at verified zero")
    if not attended and len({v["camera"] for v in rest}) < 2:
        raise ValueError("Need continuous rest in two independent color views")
    first: float = rest[0]["median_m"]
    positions: list[float] = [
        first + remainder(v["median_m"] - first, CIRCUIT) for v in rest
    ]
    x: float = median(positions) % CIRCUIT
    f: Row = state["fused"]
    if (
        max(positions) - min(positions) > AGREEMENT
        or any(
            abs(remainder(v["rear_m"] - x, CIRCUIT)) > AGREEMENT
            # A gap in a secondary view contributes no rest proof.
            # Its spatial disagreement or measured drift still vetoes.
            or not v.get("stable" if attended else "still", True)
            for v in views
        )
        or abs(remainder(f["position_m"] - x, CIRCUIT)) > AGREEMENT
        or (
            expected_mm is not None
            and abs(remainder(expected_mm / 1000 - x, CIRCUIT)) > AGREEMENT
        )
    ):
        raise ValueError("Conflicting optical rest or changed origin")
    return {
        "rear_m": x,
        "joint": bisect_right(JOINTS, x * 1000) - 1,
        "allowance_m": max(
            (
                abs(remainder(v["median_m"] - x, CIRCUIT)) + v["allowance_m"]
                for v in rest
            )
        ),
        "covariance": f["covariance"],
        "velocity_mps": f["velocity_mps"],
        "publisher": state["direct"]["publisher"],
        "cameras": [{k: a for k, a in v.items() if k != "samples"} for v in rest],
    }


def same_rest(previous: Row, proof: Row) -> None:
    """Compare independent windows, including same-camera uncorrected drift."""
    earlier: dict[int, Row] = {v["camera"]: v for v in previous["cameras"]}
    common: list[Row] = [v for v in proof["cameras"] if v["camera"] in earlier]
    if (
        not common
        or previous["publisher"] != proof["publisher"]
        or abs(remainder(proof["rear_m"] - previous["rear_m"], CIRCUIT)) > 0.025
        or any(
            abs(
                remainder(
                    v["rear_m"]
                    + v["correction_m"]
                    - earlier[v["camera"]]["rear_m"]
                    - earlier[v["camera"]]["correction_m"],
                    CIRCUIT,
                )
            )
            > 0.025
            for v in common
        )
    ):
        raise ValueError("Changed direct rest during selection")


class Travel:
    """Progress from same-camera secants. Handoffs never create displacement."""

    def __init__(
        self, policy: Row, *, attended: bool = False, reverse: bool = False
    ) -> None:
        self.sign: int = -1 if reverse else 1
        self.attended: bool = attended
        self.policy: Row = policy
        self.start: Row = {}
        self.rear: float = 0
        self.progress: int = 0
        self.epoch: int = 0
        self.speed: float = 0
        self.anchors: dict[int, tuple[int, float, float]] = {}

    def begin(self, proof: Row, now: int) -> None:
        self.start = proof
        self.rear = proof["rear_m"]
        self.progress = self.epoch = now

    @classmethod
    def from_rest(
        cls,
        policy: Row,
        direction: str,
        state: Row,
        now: int,
        since: int,
        previous: Row | None = None,
    ) -> Travel:
        """Acquire a new exact anchor after zero, including on a new winding."""
        if direction not in ("forward", "reverse") or not 0 < since <= now:
            raise ValueError("Need direction and verified zero epoch")
        pose: Row = origin(state, now, since=since, attended=True)
        if previous is not None:
            same_rest(previous, pose)
        travel: Travel = cls(policy, attended=True, reverse=direction == "reverse")
        travel.begin(pose, now)
        return travel

    def stopped(self, state: Row, now: int, zero_ns: int) -> Row:
        """Require direct progress and independent rest after measured zero."""
        if not self.anchors or not self.progress < zero_ns <= now:
            raise ValueError("No direct movement before zero")
        pose: Row = origin(state, now, since=zero_ns, attended=True)
        if pose["publisher"] != self.start["publisher"]:
            raise ValueError("Changed exact optical source")
        x: float = self.rear + remainder(pose["rear_m"] - self.rear, CIRCUIT)
        if abs(x - self.rear) > AGREEMENT or self.sign * (
            x - self.start["rear_m"]
        ) <= max(
            self.policy["depart_mm"] / 1000,
            self.start["allowance_m"] + pose["allowance_m"],
        ):
            raise ValueError("Unresolved final displacement or rollback")
        return dict(pose, unwrapped_m=x)

    def update(self, state: Row, now: int, after: int, departing: bool) -> Row:
        views: list[Row] = current(state, now)
        if state["direct"]["publisher"] != self.start["publisher"]:
            raise ValueError("Changed exact optical source")
        p: Row = self.policy
        f: Row = state["fused"]
        dt: float = (f["ns"] - self.epoch) / NS
        s: float = self.rear + remainder(f["position_m"] - self.rear, CIRCUIT)
        if (
            dt < -0.1
            or abs(s - self.rear) > 0.16 + 2 * max(0.0, dt)
            or self.sign * (s - self.start["rear_m"]) < -AGREEMENT
            or self.sign * f["velocity_mps"] < -0.06
            or f["covariance"][0] > MAX_SHARED**2
        ):
            raise ValueError("Discontinuous or reverse progress")
        report: Row = {
            "rear_m": s,
            "joint": bisect_right(JOINTS, f["position_m"] * 1000) - 1,
            "velocity_mps": f["velocity_mps"],
            "covariance": f["covariance"],
            "ns": f["ns"],
            "cameras": [v["camera"] for v in views],
            "shared_m": max((v["shared_m"] for v in views)),
        }
        if dt > 0:
            report["acceleration_m_s2"] = (f["velocity_mps"] - self.speed) / dt
            self.epoch, self.rear, self.speed = f["ns"], s, f["velocity_mps"]
        matches: list[Row] = []
        for v in views:
            elapsed: float = (f["ns"] - v["ns"]) / NS
            residual: float = remainder(
                v["rear_m"] + elapsed * f["velocity_mps"] - s, CIRCUIT
            )
            if abs(residual) > AGREEMENT + v["shared_m"] + v["local_m"] + abs(
                elapsed
            ) * sqrt(f["covariance"][3]):
                raise ValueError("Conflicting direct motion")
            rows: list[list[float]] = [r for r in v["samples"] if r[0] >= after]
            if self.attended:
                # Missing frames cannot contribute displacement. Allow a
                # new continuous sequence inside the same departure second.
                for j in range(len(rows) - 1, 0, -1):
                    if rows[j][0] - rows[j - 1][0] > p["gap_s"] * NS:
                        rows = rows[j:]
                        break
            if len(rows) < 3:
                continue
            # Never replenish the stall clock by repeatedly observing
            # the same endpoint of an old displacement
            anchor: tuple[int, float, float] | None = self.anchors.get(v["camera"])
            a, b = rows[0], rows[-1]
            if anchor and (
                b[0] <= anchor[0]
                or self.sign * remainder(b[1] - anchor[1], CIRCUIT)
                <= max(p["advance_mm"] / 1000, b[2] + anchor[2])
            ):
                continue
            delta: float = self.sign * remainder(b[1] - a[1], CIRCUIT)
            age: float = (now - b[0]) / (b[0] - a[0])
            radius: float = a[2] + b[2] + abs(b[3] - a[3])
            if not self.attended and any(
                y[0] - x[0] > p["gap_s"] * NS for x, y in zip(rows, rows[1:])
            ):
                continue
            if delta < -max(radius, AGREEMENT):
                raise ValueError("Observed reversal")
            if self.attended:
                # A single displaced endpoint or a changed registration
                # correction must not move a stationary train. Require
                # two resolved advances in the same camera's raw pixels
                # mapped to chainage, as well as the corrected secant.
                raw: list[float] = [
                    self.sign * remainder(r[1] + r[5] - a[1] - a[5], CIRCUIT)
                    for r in rows
                ]
                advance: float = p["advance_mm"] / 1000
                if (
                    raw[-1] <= max(p["depart_mm"] / 1000, radius, radius * age)
                    or not any(advance < d < raw[-1] - advance for d in raw[1:-1])
                    or self.sign * f["velocity_mps"] <= 0
                    or f["observed_ns"] < a[0]
                ):
                    continue
            if (
                delta > max(p["depart_mm"] / 1000, radius, radius * age)
                and self.sign * remainder(b[1] - rows[-3][1], CIRCUIT)
                > p["advance_mm"] / 1000
                and (
                    not departing
                    or self.sign * remainder(b[1] - self.start["rear_m"], CIRCUIT)
                    > p["depart_mm"] / 1000
                )
            ):
                self.anchors[v["camera"]] = (int(b[0]), b[1], b[2])
                matches.append(
                    {
                        "camera": v["camera"],
                        "first": a,
                        "last": b,
                        "advance_m": delta,
                        "displacement_m": self.sign * delta,
                        "radius_m": radius,
                    }
                )
        if matches:
            self.progress = max(self.progress, max(int(m["last"][0]) for m in matches))
            report["measured"] = matches
        report["last_progress_ns"] = self.progress
        if now - self.progress >= p["stall_s"] * NS and not departing:
            raise ValueError("Lost direct progress or stalled")
        return report


class Progress:
    """Additional forward-progress watchdog for recorded speed trials.

    Count only new supported exposures, independently of PWM, crossings
    and the tracker support watchdog. Keep the high-water mark on holds.
    """

    def __init__(self, rear: float, now: int, *, reverse: bool = False) -> None:
        self.sign: int = -1 if reverse else 1
        self.rear: float = rear
        self.advanced: int = now

    def check(self, advice: Row, now: int) -> int:
        if now - self.advanced >= LOSS:
            raise ValueError("Lost forward progress")
        x: Row = advice["optical"]
        if "rear_m" in advice and x["observed_ns"] > self.advanced:
            dx: float = remainder(advice["rear_m"] - self.rear, CIRCUIT)
            if self.sign * dx < -AGREEMENT:
                raise ValueError("Reverse progress")
            if self.sign * dx > AGREEMENT and self.sign * x["velocity_mps"] > 0.06:
                self.rear += dx
                self.advanced = x["observed_ns"]
        return self.advanced
