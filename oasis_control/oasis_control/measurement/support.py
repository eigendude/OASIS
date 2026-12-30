################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Correlated Station observations. Statistical support stays local to each sensor."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from dataclasses import field
from math import isfinite
from math import sqrt
from typing import Any

from oasis_control.measurement.feeder import IRMS
from oasis_control.measurement.scatter import Scatter


Row = dict[str, Any]


def difference_sd(a: float, b: float, cov: float) -> float:
    """SD of a difference for known marginal SDs and signed covariance."""
    if not all(map(isfinite, (a, b, cov))) or min(a, b) < 0 or abs(cov) > a * b:
        raise ValueError("Invalid joint dispersion")
    return sqrt(max(0.0, a * a + b * b - 2 * cov))


def agreement(
    delta: float, allowance: float, sensitivity: float, prediction: float = 0.0
) -> str:
    """Compare a residual with separate deterministic sensitivities in SI units."""
    if (
        not all(map(isfinite, (delta, allowance, sensitivity, prediction)))
        or min(allowance, sensitivity, prediction) < 0
    ):
        return "INCONCLUSIVE"
    radius: float = sensitivity + prediction
    if abs(delta) + radius <= allowance:
        return "CONSISTENT"
    if abs(delta) - radius > allowance:
        return "INCONSISTENT"
    return "INCONCLUSIVE"


class Joint:
    """Sample dispersion of transformed, co-observed rows in one control state."""

    def __init__(self, hz: int) -> None:
        self.scatter: Scatter = Scatter(hz)
        self.latest: int = 0
        self.stamps: deque[int] = deque(maxlen=hz)

    def measure(
        self,
        ns: int,
        pwm: int | None,
        values: tuple[float, ...],
        pairs: tuple[tuple[int, int], ...],
    ) -> Row:
        if ns <= self.latest:
            return {"quality": "late", "n": 0}
        self.latest = ns
        # Append sums before computing SD. This retains common fluctuations
        # even when the transformation is nonlinear or the samples overlap.
        sd: tuple[float, ...] | None = self.scatter.update(
            ns / 1e9,
            pwm,
            values + tuple(values[i] + values[j] for i, j in pairs) if values else (),
        )
        n: int = len(self.scatter.rows)
        if n <= 1:
            self.stamps.clear()
        if n:
            self.stamps.append(ns)
        result: Row = {
            "quality": "ok" if sd else "startup" if n else "unsupported",
            "n": n,
            "since_ns": self.stamps[0] if n else None,
        }
        if sd:
            result["sample_sd"] = sd[: len(values)]
            result["cov"] = tuple(
                (sd[k] ** 2 - sd[i] ** 2 - sd[j] ** 2) / 2
                for k, (i, j) in enumerate(pairs, len(values))
            )
        return result


class Voltage:
    """Unsuppressed tap measurements and indicated ratio. Never correct bias here."""

    def __init__(self) -> None:
        self.joint: Joint = Joint(25)

    def measure(
        self,
        raw: tuple[int, ...],
        pwm: int,
        blue: float,
        green: float,
        supply: float | None,
        lsb: tuple[float, float, float | None],
        influence: float,
    ) -> Row:
        ns: int = raw[0] * 10**9 + raw[1] * 1000
        v: float = green - blue
        ratio: float | None = (
            v / supply
            if supply is not None and isfinite(supply) and supply > 0
            else None
        )
        row: Row = self.joint.measure(
            ns,
            pwm,
            (
                (blue, green, v, supply, ratio, float(raw[8]))
                if ratio is not None and supply is not None
                else ()
            ),
            ((0, 1), (2, 3), (3, 5)),
        )
        row.update(
            kind="uno",
            ns=ns,
            pwm=pwm,
            format=len(raw),
            separation_us=raw[5],
            span_us=(raw[14], raw[18]),
            age_us=raw[6],
            bandgap=raw[8],
            floor=(raw[12] == 0, raw[16] == 0),
            lsb_v=lsb,
            v=v,
            supply_v=supply,
            ratio=ratio,
            omission_v=influence,
            sag_v=None,
            residual_v=None,
        )
        return row


@dataclass(frozen=True)
class Reading:
    """One branch at a report stamp. SI values, DDS publication ns and validity."""

    volts: float
    amps: float
    watts: float
    published: int = field(compare=False)
    valid: bool


class Branches:
    """Join raw or filtered branches by exact stamp without blocking either path."""

    def __init__(self, raw: bool) -> None:
        self.kind: str = "raw" if raw else "filtered"
        self.joint: Joint = Joint(30)
        self.rows: dict[int, dict[int, Reading]] = {}
        self.failed: set[int] = set()
        self.history: deque[int] = deque(maxlen=3)

    def contradicts(self, raw: Branches, ns: int) -> bool:
        """Compare only three consecutive, exactly paired 30 Hz reports.

        A missing raw sample cannot serve as affirmative evidence. Keep
        the independent filtered limits and alarms on every receipt.
        """
        times: list[int] = sorted(t for t in self.rows if t <= ns)[-3:]
        if (
            len(times) != 3
            or times[-1] != ns
            or any(b - a > 50_000_000 for a, b in zip(times, times[1:]))
        ):
            return False
        if any(
            t in raw.failed
            or t in self.failed
            or len(raw.rows.get(t, {})) != 2
            or len(self.rows[t]) != 2
            for t in times
        ):
            return False
        if any(
            not x.valid
            for t in times
            for x in (*self.rows[t].values(), *raw.rows[t].values())
        ):
            return False
        for k in (0, 1):
            target: Reading = self.rows[ns][k]
            sources: list[Reading] = [raw.rows[t][k] for t in times]
            if (
                abs(target.amps - sum(x.amps for x in sources) / 3) > 5e-10
                or abs(target.volts - sum(x.volts for x in sources) / 3) > 1e-9
                or abs(target.watts - sum(x.watts for x in sources) / 3) > 1e-9
            ):
                return True
        return False

    def add(self, ns: int, branch: int, value: Reading, pwm: int | None) -> Row | None:
        if ns <= 0:
            return {"ns": ns, "kind": self.kind, "quality": "invalid"}
        pair: dict[int, Reading] = self.rows.setdefault(ns, {})
        if len(self.rows) > 8:
            old: int = min(self.rows)
            self.rows.pop(old)
            self.failed.discard(old)
            if old == ns:
                return {"ns": ns, "kind": self.kind, "quality": "late"}
        if ns in self.failed:
            return None
        if branch in pair:
            if pair[branch] == value:
                return None
            self.failed.add(ns)
            self.joint = Joint(30)
            self.joint.latest = ns
            self.history.clear()
            return {"ns": ns, "kind": self.kind, "quality": "conflict"}
        pair[branch] = value
        if len(pair) < 2:
            return None
        a, b = pair[0], pair[1]
        x: tuple[float, ...] = (
            a.volts,
            b.volts,
            a.amps,
            b.amps,
            a.watts,
            b.watts,
            a.watts + b.watts,
            a.amps + b.amps,
        )
        valid: bool = a.valid and b.valid and all(map(isfinite, x)) and min(x[:4]) >= 0
        result: Row = self.joint.measure(
            ns, pwm, x if valid else (), ((0, 1), (2, 3), (4, 5))
        )
        result.update(
            ns=ns,
            kind=self.kind,
            irms=IRMS,
            pwm=pwm,
            pub_ns=(a.published, b.published),
            values=x if valid else None,
        )
        # Report-clock extent only. Neither chip exposes integration phase.
        if result["quality"] != "late":
            if not valid or (self.history and ns - self.history[-1] > 50_000_000):
                self.history.clear()
            if valid:
                self.history.append(ns)
        result["first_report_ns"] = (
            ns
            if self.kind == "raw"
            else (
                self.history[0]
                if len(self.history) == 3 and self.history[-1] == ns
                else None
            )
        )
        if not valid:
            result["quality"] = "invalid"
        return result
