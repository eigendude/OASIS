# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Offline stopping on joint, as-of trajectory samples. No hardware interface."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Schedule:
    """One hypothetical release on a single monotonic clock, integer ns.

    issued_ns is the original command. cap_ns is the independent upper
    bound. due_ns can only move earlier. Once fired it cannot be rearmed.
    """

    issued_ns: int
    cap_ns: int
    due_ns: int
    checked_ns: int
    fired: bool = False

    def __post_init__(self) -> None:
        """Check ordering and the absorbing release flag."""
        stamps: tuple[int, ...] = (
            self.issued_ns,
            self.cap_ns,
            self.due_ns,
            self.checked_ns,
        )
        if (
            any(type(v) is not int for v in stamps)
            or not 0 < self.issued_ns <= self.due_ns <= self.cap_ns
            or self.checked_ns < self.issued_ns
            or self.fired != (self.checked_ns >= self.due_ns)
        ):
            raise ValueError("Invalid monotonic schedule")

    def check(
        self,
        now_ns: int,
        *,
        protect: bool = False,
        proposed_ns: int | None = None,
        available_ns: int | None = None,
    ) -> Schedule:
        """Check independent protection before any optional, expiring proposal."""
        if type(now_ns) is not int or now_ns < self.checked_ns:
            raise ValueError("Clock reversal")
        if self.fired:
            return self
        t: int = self.due_ns
        if protect or now_ns >= t:
            t = min(now_ns, t)
        elif (
            type(proposed_ns) is int
            and type(available_ns) is int
            and self.issued_ns <= available_ns <= now_ns
        ):
            t = min(t, max(proposed_ns, now_ns))
        return Schedule(self.issued_ns, self.cap_ns, t, now_ns, now_ns >= t)


@dataclass(frozen=True)
class Decision:
    """Conditional risk given the current joint ensemble.

    Indices address the remaining permitted epochs, starting at zero.
    Risks, value of information and regret are in the supplied loss units.
    change is conditional on receipt. Spread reduction is in metres.
    A missing next opportunity has no continuation price.
    """

    index: int
    risk: np.ndarray
    immediate: float
    wait: float | None
    arrival: float
    change: float
    evsi: float
    evpi: float
    after_wait_evpi: float
    sd_gain_m: float


def evaluate(
    terminal_m: np.ndarray,
    loss: np.ndarray,
    weights: np.ndarray,
    likelihood: np.ndarray,
) -> Decision:
    """Price a one-step lookahead at the next decision.

    Rows are paired worlds. Loss and terminal columns correspond to
    immediate withdrawal and each possible later request. Likelihood
    columns are mutually exclusive outcomes at the next decision. Column
    zero means no usable receipt and can itself be informative. Do not
    input realized future measurements as probabilities.
    """
    if (
        terminal_m.ndim != 2
        or not terminal_m.size
        or loss.shape != terminal_m.shape
        or weights.shape != (loss.shape[0],)
        or likelihood.ndim != 2
        or likelihood.shape[0] != weights.size
        or not likelihood.shape[1]
        or not all(
            np.isfinite(x).all() for x in (terminal_m, loss, weights, likelihood)
        )
        or any((x < 0).any() for x in (loss, weights, likelihood))
        or not 0 < weights.sum() < math.inf
        or not np.allclose(likelihood.sum(1), 1.0, rtol=0, atol=1e-12)
    ):
        raise ValueError("Invalid joint scenarios or channel")
    w: np.ndarray = weights / weights.sum()
    risk: np.ndarray = w @ loss
    best: int = int(risk.argmin())
    pi: float = max(0.0, float(risk[best] - w @ loss.min(1)))
    if loss.shape[1] == 1:
        return Decision(0, risk, float(risk[0]), None, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    future: np.ndarray = loss[:, 1:]
    fixed: int = int(risk[1:].argmin())
    joint: np.ndarray = likelihood.T * w
    mass: np.ndarray = joint.sum(1)
    conditional: np.ndarray = joint @ future
    action: np.ndarray = conditional.argmin(1)
    wait: float = float(conditional.min(1).sum())
    evsi: float = max(0.0, float(risk[1 + fixed] - wait))
    perfect: float = max(0.0, float(risk[1 + fixed] - w @ future.min(1)))
    receipt: float = float(mass[1:].sum())
    change: float = (
        float(mass[1:][action[1:] != fixed].sum() / receipt) if receipt else 0.0
    )
    # Compare scatter at the same fixed action before and after sampling
    y: np.ndarray = terminal_m[:, 1 + fixed]
    posterior: np.ndarray = joint / np.where(mass[:, None] > 0, mass[:, None], 1.0)
    sd: np.ndarray = np.sqrt((posterior * (y - posterior @ y[:, None]) ** 2).sum(1))
    gain: float = max(0.0, float(np.sqrt(w @ ((y - w @ y) ** 2)) - mass @ sd))
    return Decision(
        0 if risk[0] <= wait else 1 + fixed,
        risk,
        float(risk[0]),
        wait,
        receipt,
        change,
        evsi,
        pi,
        perfect,
        gain,
    )


@dataclass(frozen=True)
class Policy:
    """Bellman solution, rows by world and columns by decision epoch.

    wait and withdraw are conditional losses. The final wait is infinite.
    stop identifies the earliest minimum, including at tied terminal costs.
    """

    wait: np.ndarray
    withdraw: np.ndarray
    stop: np.ndarray
    risk: np.ndarray


def solve(loss: np.ndarray, history: np.ndarray, weights: np.ndarray) -> Policy:
    """Solve a finite causal scenario tree, preserving all correlations.

    history[i,j] names a discrete information set known at epoch j. Equal
    labels require identical observable histories to date. Descendants
    cannot merge across parents. Every training world has positive mass.
    """
    if (
        loss.ndim != 2
        or not loss.size
        or history.shape != loss.shape
        or weights.shape != (len(loss),)
        or not np.issubdtype(history.dtype, np.integer)
        or (history < 0).any()
        or (history >= len(loss)).any()
        or not np.isfinite(loss).all()
        or (loss < 0).any()
        or not np.isfinite(weights).all()
        or (weights <= 0).any()
        or not math.isfinite(weights.sum())
    ):
        raise ValueError("Invalid finite horizon information sets")
    withdraw: np.ndarray = np.empty_like(loss, dtype=float)
    wait: np.ndarray = np.full(loss.shape, np.inf)
    risk: np.ndarray = np.empty_like(withdraw)
    w: np.ndarray = weights / weights.sum()
    for j in reversed(range(loss.shape[1])):
        g: np.ndarray = history[:, j].astype(np.intp)
        if j:
            parent: np.ndarray = np.empty(len(loss), dtype=history.dtype)
            parent[g] = history[:, j - 1]
            if not np.array_equal(parent[g], history[:, j - 1]):
                raise ValueError("Merged or inconsistent histories")
        mass: np.ndarray = np.bincount(g, w)[g]
        withdraw[:, j] = np.bincount(g, w * loss[:, j])[g] / mass
        if j + 1 < loss.shape[1]:
            wait[:, j] = np.bincount(g, w * risk[:, j + 1])[g] / mass
        risk[:, j] = np.minimum(withdraw[:, j], wait[:, j])
    return Policy(wait, withdraw, withdraw <= wait, risk)
