# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Deadline replay of direct camera revisions for a shadow return leg."""

from __future__ import annotations

import math
from collections.abc import Iterable
from collections.abc import Mapping
from dataclasses import dataclass
from dataclasses import replace

import numpy as np

from oasis_control.measurement import async_contacts
from oasis_control.measurement.contact_stream import Contact
from oasis_control.train.predictive_return import Anchor
from oasis_control.train.predictive_return import Forecast
from oasis_control.train.predictive_return import Pulse
from oasis_control.train.predictive_return import _path
from oasis_control.train.predictive_return import forecast


# Channel (including color or depth), camera lifetime and original sensor ns
Key = tuple[str, str, int]
# Calibration and registration valid for one exposure at this decision
Epoch = tuple[str, str]


@dataclass(frozen=True)
class Delivery:
    """Original optical contact and its Station consumer envelope.

    consumed_ns is the first local use on the aligned clock. A missing
    timestamp excludes it from measured replay. Factors are signed metres
    per unit normal for each named common error. None means unresolved.
    Registration identifies the pose used to project this particular fix.
    Timing, if characterized, maps the original sensor clock to the aperture.
    Otherwise use point sampling only as a separate timing sensitivity.
    """

    contact: Contact
    consumed_ns: int | None
    registration: str
    factors: Mapping[str, float] | None
    timing: async_contacts.Exposure | None = None

    @property
    def key(self) -> Key:
        r: Contact = self.contact
        return r.camera, r.generation, r.sensor_ns


@dataclass(frozen=True)
class Window:
    """Usable contacts in exposure order and exclusions by original key.

    rollback marks a changed input to an already consumed joint state.
    The caller must replay from an earlier independent anchor in that case.
    """

    rows: tuple[Delivery, ...]
    excluded: Mapping[Key, str]
    rollback: bool


def _revision(items: list[Delivery]) -> Delivery | None:
    # Native supersedes decoded even on a miss. A missing parent or fork
    # suspends the exposure until the chain is available.
    native: list[Delivery] = [x for x in items if x.contact.source == "native"]
    head: Delivery | None = None
    for x in sorted(native or items, key=lambda y: y.contact.revision):
        c: Contact = x.contact
        if head and c.revision == head.contact.revision:
            if (
                replace(c, received_ns=head.contact.received_ns) != head.contact
                or x.registration != head.registration
                or x.factors != head.factors
                or x.timing != head.timing
            ):
                return None
            continue
        if (
            not c.digest
            or c.revision != (head.contact.revision + 1 if head else 1)
            or c.parent != (head.contact.digest if head else None)
        ):
            return None
        head = x
    return head


def select(
    rows: Iterable[Delivery],
    decision_ns: int,
    epochs: Mapping[Key, Epoch],
    *,
    early: bool = False,
    assimilated: Mapping[Key, str] | None = None,
) -> Window:
    """Rebuild one causal prefix, using only as-of registration and lineage.

    Epochs come from the independent registration history at this deadline.
    A consumed posterior supplies its exact map of exposure to payload hash.
    """
    if type(decision_ns) is not int or decision_ns <= 0:
        raise ValueError("Invalid controller clock")
    groups: dict[Key, list[Delivery]] = {}
    aliases: dict[tuple[str, str, str, int], Key] = {}
    excluded: dict[Key, str] = {}
    prior: Mapping[Key, str] = assimilated or {}
    rollback: bool = False
    for x in rows:
        t: int | None = x.consumed_ns
        if t is None or t > decision_ns:
            continue
        c: Contact = x.contact
        key: Key = x.key
        stamps: tuple[int, ...] = (c.exposure_ns, c.done_ns, c.received_ns, t)
        groups.setdefault(key, []).append(x)
        if (
            any(
                type(v) is not int or v <= 0 for v in (*stamps, c.sensor_ns, c.revision)
            )
            or tuple(sorted(stamps)) != stamps
            or not c.camera
            or not c.generation
            or type(c.sequence) is not int
            or c.sequence < 0
            or c.source not in ("decoded", "native")
        ):
            excluded[key] = "invalid clock or identity"
            continue
        for label, value in (("sequence", c.sequence), ("exposure", c.exposure_ns)):
            other: Key = aliases.setdefault((c.camera, c.generation, label, value), key)
            if other != key:
                excluded[key] = excluded[other] = "identity conflict"
    accepted: list[Delivery] = []
    for key, items in groups.items():
        head: Delivery | None = _revision(items) if key not in excluded else None
        if (
            head is None
            or len({(y.contact.exposure_ns, y.contact.sequence) for y in items}) != 1
        ):
            excluded.setdefault(key, "conflicting or incomplete lineage")
        else:
            r: Contact = head.contact
            if (
                not r.calibration
                or not head.registration
                or epochs.get(key) != (r.calibration, head.registration)
            ):
                excluded[key] = "registration"
            elif r.status != "exact" and not (early and r.status == "provisional"):
                excluded[key] = r.status
            elif not r.support or r.s_m is None or not math.isfinite(r.s_m):
                excluded[key] = "association"
            elif (
                r.variance_m2 is None
                or not 0 < r.variance_m2 < math.inf
                or head.factors is None
                or any(not k or not math.isfinite(v) for k, v in head.factors.items())
                or (r.shared_m and not head.factors)
            ):
                excluded[key] = "uncertainty"
            elif key in prior and prior[key] == r.digest:
                excluded[key] = "assimilated"
            elif key not in prior:
                accepted.append(head)
        if key in prior and excluded.get(key) != "assimilated":
            rollback = True
    return Window(
        tuple(sorted(accepted, key=lambda x: (x.contact.exposure_ns, x.key))),
        excluded,
        rollback,
    )


def covariance(
    rows: tuple[Delivery, ...], paired: frozenset[str] = frozenset()
) -> np.ndarray:
    """Conditional R in m², marginalizing only factors outside joint draws."""
    independent: list[float] = []
    names: dict[str, np.ndarray] = {}
    for i, x in enumerate(rows):
        variance: float | None = x.contact.variance_m2
        if variance is None or not 0 < variance < math.inf or x.factors is None:
            raise ValueError("Unresolved covariance")
        independent.append(variance)
        for k, v in x.factors.items():
            if k not in paired:
                names.setdefault(k, np.zeros(len(rows)))[i] = v
    result: np.ndarray = np.diag(independent)
    for column in names.values():
        result += np.outer(column, column)
    return result


def _project(
    a: Anchor, p: Pulse, x: Delivery, w: np.ndarray
) -> tuple[np.ndarray, Delivery]:
    c: Contact = x.contact
    e: async_contacts.Exposure | None = x.timing
    if e is None:
        return _path(a, p, (c.exposure_ns - p.issue_ns) * 1e-9)[:, 0], x
    if (
        (e.channel, e.epoch, e.stamp_ns) != x.key
        or e.sequence != c.sequence
        or c.s_m is None
        or c.variance_m2 is None
        or x.factors is None
        or (c.aperture_ns is not None and round(e.width_s * 1e9) != c.aperture_ns)
    ):
        raise ValueError("Mismatched optical timing")
    center: float = e.center(p.issue_ns)
    half: float = e.width_s / 2
    if (
        center - half < (a.epoch_ns - p.issue_ns) * 1e-9
        or center + half > (c.done_ns - p.issue_ns) * 1e-9
    ):
        raise ValueError("Aperture outside replay history")
    # Simpson quadrature over a uniform exposure. The derivative with
    # respect to the center is the endpoint difference over the width.
    paths: np.ndarray = _path(
        a, p, np.array([center - half, center, center + half])[:, None]
    )[:, :, 0]
    mean: np.ndarray = (paths[0] + 4 * paths[1] + paths[2]) / 6
    velocity: float = float(w @ (paths[2] - paths[0]) / e.width_s)
    row: async_contacts.Contact = async_contacts.Contact(
        e, c.s_m, c.variance_m2, velocity, tuple(x.factors.items())
    )
    model: async_contacts.Likelihood = async_contacts.assemble([row], p.issue_ns)
    return mean, replace(
        x,
        contact=replace(c, variance_m2=float(model.independent_m2[0])),
        factors=dict(zip(model.names, model.loading_m[0], strict=True)),
    )


def replay(
    anchor: Anchor,
    pulse: Pulse,
    now_ns: int,
    window: Window,
    *,
    paired: Mapping[str, np.ndarray] | None = None,
) -> Forecast:
    """Reweight the original trajectory ensemble jointly at exposure epochs.

    Pass shared effects already in the anchor as paired standardized draws.
    Use only independent anchors or a disjoint suffix of a joint posterior.
    """
    if window.rollback:
        raise ValueError("Rewind superseded anchor")
    base: Forecast = forecast(anchor, pulse, now_ns)
    rows: tuple[Delivery, ...] = window.rows
    if not rows:
        return base
    factors: Mapping[str, np.ndarray] = paired or {}
    projected: list[Delivery] = []
    errors: np.ndarray = np.empty((len(rows), len(base.weights)))
    seen: set[Key] = set()
    for i, x in enumerate(rows):
        c: Contact = x.contact
        if (
            x.key in seen
            or c.s_m is None
            or x.consumed_ns is None
            or not anchor.epoch_ns
            < c.exposure_ns
            <= c.done_ns
            <= c.received_ns
            <= x.consumed_ns
            <= now_ns
        ):
            raise ValueError("Overlapping or unavailable optical evidence")
        seen.add(x.key)
        prediction, observation = _project(anchor, pulse, x, base.weights)
        projected.append(observation)
        errors[i] = prediction - c.s_m
        for name, scale in (observation.factors or {}).items():
            if name in factors:
                if factors[name].shape != base.weights.shape:
                    raise ValueError("Unpaired factor")
                errors[i] += scale * factors[name]
    noise: np.ndarray = covariance(tuple(projected), frozenset(factors))
    w: np.ndarray = base.weights
    mean: np.ndarray = errors @ w
    variance: np.ndarray = np.diag(noise) + ((errors - mean[:, None]) ** 2) @ w
    residual: np.ndarray = np.linalg.solve(np.linalg.cholesky(noise), errors)
    log_w: np.ndarray = -0.5 * (residual**2).sum(axis=0)
    if not np.isfinite(log_w).all():
        raise ValueError("Invalid likelihood")
    updated: np.ndarray = w * np.exp(log_w - log_w[w > 0].max())
    updated /= updated.sum()
    return replace(
        base,
        weights=updated,
        exposures=tuple(x.contact.exposure_ns for x in rows),
        worst_innovation_sd=float(np.max(abs(mean) / np.sqrt(variance))),
        effective_draws=float(1 / (updated @ updated)),
    )
