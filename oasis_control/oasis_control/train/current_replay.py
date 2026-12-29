# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

"""Bounded shadow prediction of an isolated start and its two branch histories.

No device, clock, policy, training or activation dependency. All times are
relative to the same issue, in integer nanoseconds. Each hypothesis carries
one complete calibration and electrical history for the whole trajectory.
"""

from dataclasses import dataclass
from math import exp
from math import isfinite
from math import log

from oasis_control.measurement.feeder import Feeder


@dataclass(frozen=True)
class Drive:
    """Effective SI parameters for a single direction, load and contact state.

    The EMF and thrust constants include the gear ratio and wheel radius.
    thrust is acceleration per winding ampere after reflected inertia.
    """

    resistance_ohm: float
    contact_ohm: float
    inductance_h: float
    emf_v_per_m_s: float
    thrust_m_s2_a: float
    coulomb_m_s2: float
    static_m_s2: float
    viscous_s_inv: float
    brake_ohm: float

    def __post_init__(self) -> None:
        """Reject unsupported inputs before replay."""
        if (
            not all(isfinite(x) and x >= 0 for x in vars(self).values())
            or self.resistance_ohm <= 0
            or self.inductance_h <= 0
            or self.static_m_s2 < self.coulomb_m_s2
        ):
            raise ValueError("inconsistent electrical or friction parameters")


@dataclass(frozen=True)
class Case:
    """A discrete draw, including correlated calibration and nuisance terms.

    contact_ns is the first conductive epoch, or None for no pickup.
    An open path at withdrawal gives mechanical coast. A finite brake
    impedance permits generator current. Negative current is allowed.
    visibility is the fraction of off time in which the feeder pair sees
    circulating current. ripple is extra within-cycle CV on conducting time.
    """

    drive: Drive
    sensors: tuple[Feeder, Feeder]
    prior: float
    contact_ns: int | None
    fraction_station: float
    visibility: float
    ripple: float
    rail_fraction: float
    freewheel: bool = False
    loss_ns: int | None = None
    delay_ns: int = 0
    phase_ns: int = 0
    lag_far_ns: int = 0
    fraction_bits: int = 16
    brake_visibility: float = 1.0
    edge_fraction: float = 1.0

    def __post_init__(self) -> None:
        """Reject unsupported inputs before replay."""
        if not (
            len(self.sensors) == 2
            and 0 <= self.fraction_station <= 1
            and 0 <= self.visibility <= 1
            and 0 <= self.brake_visibility <= 1
            and 0 <= self.edge_fraction <= 1
            and 0 < self.rail_fraction <= 1
            and isfinite(self.prior)
            and self.prior > 0
            and isfinite(self.ripple)
            and self.ripple >= 0
            and self.fraction_bits in (15, 16)
            and self.delay_ns >= 0
            and (self.contact_ns is None or self.contact_ns >= 0)
            and (self.loss_ns is None or self.loss_ns >= 0)
        ):
            raise ValueError("invalid joint draw")


@dataclass(frozen=True)
class Pair:
    """One unique RAW pair, full availability time, integration bounds and SD.

    The legacy SI path requires established linear Q15 provenance. Intervals
    are scenarios for physical integration, not message timestamp deltas.
    Extra residual SDs are in the selected indicated ampere units. A zero
    or missing channel cannot stand in for a missing pair.
    """

    stamp_ns: int
    available_ns: int
    start_ns: int
    end_ns: int
    q15_a: tuple[float, float]
    sd_a: tuple[float, float]

    def __post_init__(self) -> None:
        """Reject unsupported inputs before replay."""
        if (
            self.end_ns <= self.start_ns
            or self.end_ns > self.available_ns
            or self.stamp_ns > self.available_ns
            or len(self.q15_a) != 2
            or len(self.sd_a) != 2
            or any(not isfinite(x) or x < 0 for x in self.q15_a)
            or any(not isfinite(x) or x <= 0 for x in self.sd_a)
        ):
            raise ValueError("invalid or incomplete RMS pair")


@dataclass(frozen=True)
class State:
    """Forward progress, speed and current along the selected direction."""

    x_m: float = 0.0
    v_m_s: float = 0.0
    current_a: float = 0.0


def advance(
    state: State,
    case: Case,
    voltage_v: float,
    seconds: float,
    connected: bool,
    braking: bool,
    held: bool = False,
) -> State:
    """One split step with frozen speed over the RL substep. No reversal."""
    if not (0 < seconds <= 0.002 and isfinite(voltage_v) and voltage_v >= 0):
        raise ValueError("step outside the short-start approximation")
    p: Drive = case.drive
    v: float = state.v_m_s
    current: float = 0.0
    if connected and not (braking and case.freewheel):
        r: float = p.resistance_ohm + p.contact_ohm + (p.brake_ohm if braking else 0.0)
        steady: float = ((0.0 if braking else voltage_v) - p.emf_v_per_m_s * v) / r
        current = steady + (state.current_a - steady) * exp(
            -seconds * r / p.inductance_h
        )
    a: float = p.thrust_m_s2_a * current - p.viscous_s_inv * v
    if held or (v == 0 and (a <= p.static_m_s2 or braking)):
        return State(state.x_m, 0.0, current)
    end: float = max(0.0, v + seconds * (a - p.coulomb_m_s2))
    return State(state.x_m + 0.5 * (v + end) * seconds, end, current)


@dataclass(frozen=True)
class Forecast:
    """Conditional state and observation predictions for a single draw.

    Outputs are signed x, v, a, winding A at the cut, x and v at withdrawal,
    subsequent travel and final x (m, m/s, m/s²). stopped reports whether
    velocity reached zero within the computation budget.
    """

    outputs: tuple[float, ...]
    pickup: bool
    breakaway: bool
    stopped: bool
    rms_a: tuple[tuple[float, float], ...]


def forecast(
    case: Case,
    pwm: int,
    supply_v: float,
    application_ns: int,
    withdrawal_ns: int,
    cut_ns: int,
    pairs: tuple[Pair, ...] = (),
    application_lower_ns: int | None = None,
) -> Forecast:
    """Evaluate an explicit confirmed edge and one hypothetical withdrawal.

    One isolated start from rest. Never add transport delay to the
    application edge. Future withdrawal is an input option only.
    A cut after withdrawal requires a confirmed zero. For an uncertain
    application give both endpoints and vary edge_fraction across cases.
    """
    if not (
        isinstance(pwm, int)
        and 1 <= abs(pwm) <= 254
        and 0 < supply_v <= 24
        and 0 <= application_ns <= cut_ns <= withdrawal_ns + 300_000_000
        and withdrawal_ns <= 300_000_000
        and application_ns < withdrawal_ns
        and len(pairs) <= 12
    ):
        raise ValueError("unsupported PWM, horizon or number of observations")
    if any(x.available_ns > cut_ns for x in pairs) or len(
        {x.stamp_ns for x in pairs}
    ) != len(pairs):
        raise ValueError("unavailable or duplicate pair")
    if application_lower_ns is not None:
        if not 0 <= application_lower_ns <= application_ns:
            raise ValueError("application bracket")
        application_ns = application_lower_ns + round(
            case.edge_fraction * (application_ns - application_lower_ns)
        )
    sign: float = 1.0 if pwm > 0 else -1.0
    duty: float = (abs(pwm) + 1) / 256
    voltage: float = supply_v * duty * case.rail_fraction
    visible: float = duty + (1 - duty) * case.visibility
    contact: int = (
        max(application_ns, case.contact_ns)
        if case.contact_ns is not None
        else withdrawal_ns + 1
    )
    active: bool = contact < withdrawal_ns
    release: int = contact + case.delay_ns
    loss: int = case.loss_ns if case.loss_ns is not None else 2_000_000_000
    edges: set[int] = {cut_ns, withdrawal_ns, application_ns, contact, release, loss}
    windows: list[tuple[int, int, int, float]] = []
    for pair in pairs:
        for j in range(2):
            shift: int = case.phase_ns + (case.lag_far_ns if j else 0)
            lo: int = pair.start_ns + shift
            hi: int = pair.end_ns + shift
            if hi > pair.available_ns:
                raise ValueError("future integration support")
            edges.update((lo, hi))
            windows.append(
                (
                    lo,
                    hi,
                    j,
                    case.fraction_station if j == 0 else 1 - case.fraction_station,
                )
            )
    # 1 ms mean-drive approximation. Split at every exact boundary
    horizon: int = withdrawal_ns + 500_000_000
    edges.update(range(0, horizon, 1_000_000))
    edges.add(horizon)
    times: list[int] = sorted(t for t in edges if 0 <= t <= horizon)
    first: list[float] = [0.0] * len(windows)
    second: list[float] = first.copy()
    state: State = State()
    at_cut: State = state
    at_off: State = state
    acc: float = 0.0
    for left, right in zip(times, times[1:]):
        connected: bool = active and contact <= left < loss
        dt: float = (right - left) * 1e-9
        nxt: State = advance(
            state, case, voltage, dt, connected, left >= withdrawal_ns, left < release
        )
        if connected and right <= cut_ns:
            for idx, (u, w, j, fraction) in enumerate(windows):
                if u <= left and right <= w:
                    path: float = (
                        visible if left < withdrawal_ns else case.brake_visibility
                    )
                    portion: float = path * (right - left) / (w - u)
                    amp: float = sign * fraction * nxt.current_a
                    first[idx] += portion * amp
                    second[idx] += portion * amp**2 * (1 + case.ripple**2)
        if right == cut_ns:
            at_cut = nxt
            acc = (nxt.v_m_s - state.v_m_s) / dt
        if right == withdrawal_ns:
            at_off = nxt
        state = nxt
        if right >= max(cut_ns, withdrawal_ns) and state.v_m_s == 0:
            break
    predictions: list[tuple[float, float]] = []
    for idx in range(0, len(windows), 2):
        predictions.append(
            (
                case.sensors[0].rms(first[idx], second[idx]),
                case.sensors[1].rms(first[idx + 1], second[idx + 1]),
            )
        )
    outputs: tuple[float, ...] = tuple(
        sign * x
        for x in (
            at_cut.x_m,
            at_cut.v_m_s,
            acc,
            at_cut.current_a,
            at_off.x_m,
            at_off.v_m_s,
            state.x_m - at_off.x_m,
            state.x_m,
        )
    )
    return Forecast(
        outputs,
        active and contact <= cut_ns and contact < loss,
        at_cut.x_m > 0,
        state.v_m_s == 0,
        tuple(predictions),
    )


@dataclass(frozen=True)
class Mixture:
    """Joint predictive mean, covariance and mode probabilities on the draw set."""

    mean: tuple[float, ...]
    covariance: tuple[tuple[float, ...], ...]
    weights: tuple[float, ...]
    pickup: float
    breakaway: float
    no_progress: float
    unresolved: float
    used: tuple[int, ...]


def predict(
    cases: tuple[Case, ...],
    pwm: int,
    supply_v: float,
    application_ns: int,
    withdrawal_ns: int,
    cut_ns: int,
    pairs: tuple[Pair, ...] = (),
    application_lower_ns: int | None = None,
) -> Mixture:
    """Recompute from the original prior at each cut, never reuse a posterior.

    To avoid duplicated integration support accept only disjoint raw pairs.
    Extra residuals are independent conditional on the draw. Keep competing
    register scales in separate calls. Unknown scale weights are external.
    """
    if not 1 <= len(cases) <= 128 or len({c.fraction_bits for c in cases}) != 1:
        raise ValueError("use one scale and 1 to 128 paired draws")
    if len(pairs) > 12 or len({p.stamp_ns for p in pairs}) != len(pairs):
        raise ValueError("invalid raw history")
    known: list[Pair] = sorted(
        (p for p in pairs if p.available_ns <= cut_ns), key=lambda p: p.end_ns
    )
    chosen: list[Pair] = []
    for p in known:
        if not chosen or p.start_ns >= chosen[-1].end_ns:
            chosen.append(p)
    active: tuple[Pair, ...] = tuple(chosen)
    scores: list[float] = []
    results: list[Forecast] = []
    for c in cases:
        result: Forecast = forecast(
            c,
            pwm,
            supply_v,
            application_ns,
            withdrawal_ns,
            cut_ns,
            active,
            application_lower_ns,
        )
        results.append(result)
        score: float = log(c.prior)
        for pair, y in zip(active, result.rms_a):
            for j in range(2):
                obs: float = pair.q15_a[j] * (0.5 if c.fraction_bits == 16 else 1.0)
                score -= 0.5 * ((obs - y[j]) / pair.sd_a[j]) ** 2
        scores.append(score)
    peak: float = max(scores)
    if not isfinite(peak):
        raise ValueError("no finite support")
    weights: list[float] = [exp(a - peak) for a in scores]
    norm: float = sum(weights)
    w: tuple[float, ...] = tuple(a / norm for a in weights)
    mean: tuple[float, ...] = tuple(
        sum(a * r.outputs[j] for a, r in zip(w, results)) for j in range(8)
    )
    cov: tuple[tuple[float, ...], ...] = tuple(
        tuple(
            sum(
                a * (r.outputs[i] - mean[i]) * (r.outputs[j] - mean[j])
                for a, r in zip(w, results)
            )
            for j in range(8)
        )
        for i in range(8)
    )
    return Mixture(
        mean,
        cov,
        w,
        sum(a for a, r in zip(w, results) if r.pickup),
        sum(a for a, r in zip(w, results) if r.breakaway),
        sum(a for a, r in zip(w, results) if r.outputs[-1] == 0),
        sum(a for a, r in zip(w, results) if not r.stopped),
        tuple(p.stamp_ns for p in active),
    )
