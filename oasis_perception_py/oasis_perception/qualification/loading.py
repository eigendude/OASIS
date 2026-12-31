################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Load response observability and transfer evidence. No shape estimation."""

from __future__ import annotations

from copy import deepcopy

import numpy as np

from .codec import Record
from .codec import digest
from .geometry import J76
from .geometry import check
from .geometry import numbers
from .review import interval
from .review import metric
from .review import names


def excitation(loads: list[float], time: list[float], step: int) -> Record:
    """Separate a known scalar load influence from constant, drift and step.

    Each row is one physical state, regardless of frame count. Step starts
    at the first state after a possible construction or handling change.
    """
    n: int = len(loads)
    q: np.ndarray = numbers(loads, (n,))
    t: np.ndarray = numbers(time, (n,))
    check(0 < step < n and np.all(np.diff(t) > 0), "Invalid change boundary")
    a: np.ndarray = np.column_stack(
        [np.ones(n), (t - t[0]) / (t[-1] - t[0]), np.arange(n) >= step, q]
    )
    rank: int = int(np.linalg.matrix_rank(a))
    return {
        "rank": rank,
        "columns": 4,
        "distinct_states": n,
        "load_separable": rank > int(np.linalg.matrix_rank(a[:, :3])),
        "condition": float(np.linalg.cond(a)) if rank == 4 else None,
    }


def observable(measured: np.ndarray, required: np.ndarray) -> Record:
    """Can an undetected change alter either axle, a seam or the wall gap?"""
    check(
        measured.ndim == required.ndim == 2
        and measured.shape[1] == required.shape[1]
        and measured.size
        and required.size
        and np.isfinite(measured).all()
        and np.isfinite(required).all(),
        "Missing observation basis",
    )
    rank: int = int(np.linalg.matrix_rank(measured))
    combined: int = int(np.linalg.matrix_rank(np.vstack((measured, required))))
    return {
        "rank": rank,
        "required_rank": combined,
        "condition": (
            float(np.linalg.cond(measured)) if rank == measured.shape[1] else None
        ),
        "hidden_mode": combined > rank,
    }


# These are quantities, never default tolerances. Owner extrema must
# cover the entire requested footprint and instantaneous uncertainty set.
FIELDS: set[str] = set(
    """
dx_m dy_m yaw_rad vertical_m grade bank_rad cross_level_m gauge_m
differential_m seam_m shape_m load_N rate_m_s pitch_rad rear_error_m
camera_shift_m camera_angle_rad
""".split()
)
GROUPS: set[str] = {"print", "sleepers", "near", "far"}
ACTIVE: set[str] = {"automatic", "camera", "railway", "combined"}


def inside(inner: list[float], outer: list[float]) -> bool:
    lo, hi = interval(inner)
    a, b = interval(outer)
    return a <= lo <= hi <= b


def qualify(model: Record, expected: str, review: Record) -> None:
    """Validate a separately pinned physical review once per activation."""
    check(
        digest(model) == expected
        and model["schema"] == "station.envelope/1"
        and model["approved"] is True
        and model["joint_domain_verified"] is True
        and model["closure_verified"] is True
        and model["unknown"] == [],
        "Unreviewed deformation model",
    )
    check(
        review["action"] in ACTIVE | {"one", "subset"}
        and model["physical"] == review["physical"]
        and model["qualification"] == review["qualification"]
        and model["survey"] == review["dependencies"]["survey"] == J76
        and model["world"] == review["world"]
        and model["construction"]
        and model["association"]
        and model["camera"]
        and model["basis"]
        and model["owner_review"],
        "Physical dependencies",
    )
    train: set[str] = names(model["training"])
    held: set[str] = names(model["excluded"])
    returns: set[str] = names(model["unload_checks"])
    check(
        not train & held
        and not (train | held | returns) & set().union(*review["exposures"].values())
        and not (train | held) & returns
        and model["return_verified"] is True
        and model["held_verified"] is True
        and model["independent_truth"] is True,
        "Load study lacks independent checks",
    )
    cycle: Record = model["cycle"]
    info: Record = excitation(cycle["influence"], cycle["time_s"], cycle["step"])
    check(
        info["rank"] == 4
        and info["condition"] <= model["condition_limit"]
        and len(train) == len(cycle["time_s"]),
        "Load response confounded with drift or lasting displacement",
    )
    check(
        set(model["limits"]) == FIELDS
        and model["patterns"]
        and model["phases"]
        and set(model["phases"]) <= {"loading", "loaded", "unloading", "clear"}
        and type(model["max_age_ns"]) is type(model["until_ns"]) is int
        and model["max_age_ns"] > 0
        and model["until_ns"] > 0,
        "Missing envelope limits",
    )
    for limits in model["limits"].values():
        interval(limits)
    for pattern in model["patterns"].values():
        h: Record = observable(
            np.asarray(pattern["visible"], float),
            np.asarray(pattern["critical"], float),
        )
        check(
            not h["hidden_mode"]
            and h["condition"] is not None
            and h["condition"] <= model["condition_limit"]
            and pattern["independent_profile"]
            and pattern["bounded_between"] is True,
            "Unobservable hidden support or weak profile",
        )
        interval(pattern["domain_m"])
        check(
            not names(pattern["fit"]) & names(pattern["test"])
            and set(pattern["held_groups"]) == GROUPS,
            "Circular correspondence plan",
        )
        held_ids: list[str] = [
            v for group in pattern["held_groups"].values() for v in group
        ]
        check(
            names(held_ids) == names(pattern["test"]),
            "Incomplete independent landmarks",
        )


def verdict(action: str, reason: str, scope: str, **refs: object) -> Record:
    return {
        "action": action,
        "reason": reason,
        "scope": scope,
        "release": False,
        "motion": False,
        "controller_reentry": False,
        **refs,
    }


class Segment:
    """Offline terminal-support review. Only the last binding is retained.

    The serialized owner supplies trusted state summaries after native and
    world checks. No estimator, posterior retention, or asynchronous writer.
    A loss is terminal for this segment, even when its model survives.
    """

    def __init__(
        self,
        model: Record,
        pin: str,
        review: Record,
        source_clock: str,
        start_ns: int,
        previous: Record | None = None,
    ):
        check(review["action"] in ACTIVE, "Revalidation pending")
        qualify(model, pin, review)
        check(
            source_clock
            and type(start_ns) is int
            and 0 < start_ns <= review["decision_ns"],
            "Missing startup",
        )
        ids: Record = review["dependencies"]
        self._binding: Record = {
            "model": pin,
            "association": model["association"],
            "camera": model["camera"],
            "survey": model["survey"],
            "construction": model["construction"],
            "qualification": model["qualification"],
            "registration": review["registration"],
            "world": review["world"],
            "epoch": ids["epoch"],
            "generation": ids["generation"],
            "writer": ids["writer"],
            "source_clock": source_clock,
            "review_clock": review["clock"],
            "basis": model["basis"],
        }
        if previous is not None:
            check(
                previous["action"] != "supported"
                and previous["closed_ns"] < start_ns
                and previous["binding"]["epoch"] != ids["epoch"]
                and previous["binding"]["registration"] != review["registration"]
                and (
                    previous["scope"] != "history"
                    or previous["binding"]["model"] != pin
                ),
                "Retired segment, model or old confirmation",
            )
        self._model: Record = deepcopy(model)
        self._now: int = review["decision_ns"]
        self._start: int = self._now
        self._deadline: int = min(review["until_ns"], model["until_ns"])
        self._last: int = 0
        self._last_header: int = 0
        self._previous_start: int = 0
        self._expires: int = self._deadline
        self._sequence: int = 0
        self._support: str = ""
        self._terminal: Record | None = None
        self._prior: set[str] = set().union(
            *(v for v in review["exposures"].values()),
            model["training"],
            model["excluded"],
            model["unload_checks"],
        )

    @property
    def binding(self) -> Record:
        return deepcopy(self._binding)

    def close(
        self, now_ns: int, reason: str, action: str = "observe", scope: str = "camera"
    ) -> Record:
        if self._terminal is None:
            self._terminal = verdict(
                action,
                reason,
                scope,
                binding=self.binding,
                closed_ns=max(now_ns, self._now),
                last_support=self._support,
            )
        return deepcopy(self._terminal)

    def eligible(self, now_ns: int, clock: str, support: str) -> bool:
        """Cheap final use check. Also check the owner's invalidation barrier."""
        if (
            type(now_ns) is not int
            or clock != self._binding["review_clock"]
            or not self._now <= now_ns < self._expires
        ):
            self.close(
                self._now if type(now_ns) is not int else now_ns,
                "Expired support or clock change",
            )
        else:
            self._now = now_ns
        return (
            self._terminal is None and bool(self._support) and support == self._support
        )

    def inspect(self, row: Record, now_ns: int) -> Record:
        """Review a single original, with independently verified support."""
        if self._terminal is not None:
            return deepcopy(self._terminal)
        try:
            key: str = digest(row)
            target: Record = row["binding"]
            if set(target) == set(self._binding) and any(
                target[k] != self._binding[k] for k in ("epoch", "generation")
            ):
                return verdict("stale", "Different source epoch", "none", evidence=key)
            check(
                row["binding"] == self._binding
                and row["schema"] == "station.support/1",
                "Wrong support binding",
            )
            if (
                row["construction"] != self._model["construction"]
                or row["permanent_change"] is True
            ):
                return self.close(
                    now_ns, "Construction or permanent change", "invalidate", "history"
                )
            check(row["permanent_change"] is False, "Unknown persistent change")
            times: list[int] = [
                row[k]
                for k in (
                    "sensor_ns",
                    "header_ns",
                    "receipt_ns",
                    "until_ns",
                    "sequence",
                )
            ] + [now_ns]
            sensor, header, receipt, expiry, seq, _ = times
            check(
                all(type(t) is int and t > 0 for t in times)
                and sensor > self._last
                and header > self._last_header
                and seq == self._sequence + 1
                and self._now <= now_ns < self._expires
                and receipt <= now_ns < expiry
                and row["post_confirmation"] is True
                and row["continuous"] is True,
                "Missing or expired terminal exposure",
            )
            # The native sensor clock is never compared to a receipt clock.
            lo, hi = row["exposure_review_ns"]
            check(
                type(lo) is int
                and type(hi) is int
                and self._start <= lo <= hi <= receipt
                and lo > self._previous_start
                and expiry <= lo + self._model["max_age_ns"],
                "Unsupported time conversion or age",
            )
            check(
                row["original"] not in self._prior
                and row["original"]
                == digest(
                    {
                        "generation": self._binding["generation"],
                        "writer": self._binding["writer"],
                        "clock": self._binding["source_clock"],
                        "sensor_ns": sensor,
                        "header_ns": header,
                    }
                )
                and row["packet"]
                and row["state"]
                == digest({"at": row["original"], "bounds": row["bounds"]})
                and row["effect_record"]
                and row["joint_bounds"] is True
                and row["unknown"] == []
                and row["phase"] in self._model["phases"],
                "Unbound observation, phase or uncertainty",
            )
            check(
                row["owner_pass"] is True
                and row["masked"] == []
                and row["native_mask"]
                and row["terminal_verified"] is True
                and row["ambiguous"] is False
                and row["extrapolated"] is False
                and row["minimum_bilateral"] >= 11
                and row["measurement_origin"] == "direct_material"
                and row["independent_camera"] is True,
                "Mask, shadow, coupler or weak correspondence",
            )
            for path in ("native", "decoded"):
                metric(row[path])
            pattern: Record = self._model["patterns"][row["pattern"]]
            check(
                row["profile"] == pattern["independent_profile"]
                and row["profile_valid"] is True
                and inside(row["footprint_m"], row["visible_span_m"])
                and inside(row["visible_span_m"], pattern["domain_m"])
                and row["both_axles"] is True
                and row["interior_bounded"] is True,
                "Hidden deformation or unsupported extent",
            )
            check(
                names(row["fit"]) == names(pattern["fit"])
                and names(row["test"]) == names(pattern["test"])
                and not names(row["fit_pixels"]) & names(row["held_pixels"])
                and row["held_groups"] == pattern["held_groups"]
                and row["independence_verified"] is True,
                "Circular or missing independent evidence",
            )
            limits: Record = self._model["limits"]
            actual: Record = row["bounds"]
            check(set(actual) == FIELDS, "Incomplete geometry")
            for field in sorted(FIELDS):
                if not inside(actual[field], limits[field]):
                    return self.close(
                        now_ns, field + " outside reviewed envelope", "outside"
                    )
            for field, minimum in (("centre_m", 0.168), ("edge_m", 0.136)):
                a, b = interval(row[field])
                if b < minimum:
                    return self.close(now_ns, "W0 " + field + " violation", "outside")
                check(a >= minimum, "Unresolved W0 " + field)
            self._support = key
            self._now = now_ns
            self._expires = min(self._deadline, expiry)
            self._sequence = seq
            self._last = sensor
            self._last_header = header
            self._previous_start = lo
            return verdict(
                "supported",
                "Independent terminal evidence",
                "endpoint",
                binding=self.binding,
                support=key,
                state=row["state"],
                original=row["original"],
                until_ns=self._expires,
            )
        except (
            ValueError,
            KeyError,
            IndexError,
            TypeError,
            AttributeError,
            OverflowError,
        ) as exc:
            return self.close(now_ns if type(now_ns) is int else self._now, str(exc))


def activate(
    certificate: Record,
    fresh: Record,
    now_ns: int,
    start_ns: int,
    epoch: str,
    model: Record,
    expected: str,
    source_clock: str,
    previous: Record | None = None,
) -> tuple[Record, Segment | None]:
    """Event-only revalidation. A new binding never rehabilitates an old lock."""
    from .review import decision

    review: Record = decision(certificate, fresh, now_ns, start_ns, epoch)
    try:
        if review["action"] in ("one", "subset"):
            qualify(model, expected, review)
            check(
                now_ns < model["until_ns"]
                and (not previous or previous["scope"] != "history"),
                "No active load model",
            )
        if review["action"] not in ACTIVE:
            return review, None
        segment: Segment = Segment(
            model, expected, review, source_clock, start_ns, previous
        )
        check(review["decision_ns"] < model["until_ns"], "Expired model")
        return (
            verdict(
                "await_support",
                "Fresh registration verified",
                "camera",
                model=expected,
                registration=review["registration"],
                review=digest(review),
            ),
            segment,
        )
    except (
        ValueError,
        KeyError,
        TypeError,
        IndexError,
        AttributeError,
        np.linalg.LinAlgError,
        OverflowError,
    ) as exc:
        return verdict("hold", str(exc), "camera"), None
