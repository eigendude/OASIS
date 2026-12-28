################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Offline alignment of signed motion with bracketed firmware observations."""

from __future__ import annotations

from dataclasses import dataclass

from oasis_control.train.bidirectional import Dynamics
from oasis_control.train.bidirectional import Edge
from oasis_control.train.bidirectional import Segment
from oasis_control.train.bidirectional import State
from oasis_control.train.bidirectional import duration


def _stamp(value: int) -> None:
    if type(value) is not int or value < 0:
        raise ValueError("expected a nonnegative integer timestamp in ns")


@dataclass(frozen=True)
class AppliedPulse:
    """One possible signed drive interval on a single aligned clock.

    start_ns and stop_ns are the chosen application epochs in ns. The
    interval includes its start and excludes its stop. Use separate
    scenarios for uncertain transitions and missing pickup.
    """

    start_ns: int
    stop_ns: int

    def __post_init__(self) -> None:
        """Require an ordered interval."""
        _stamp(self.start_ns)
        _stamp(self.stop_ns)
        if self.start_ns > self.stop_ns:
            raise ValueError("inverted application interval")

    @classmethod
    def future(cls, issue_ns: int, delay_ns: int, applied_ns: int) -> AppliedPulse:
        """Apply one future execution delay and a hypothesized on-time in ns."""
        for stamp in (issue_ns, delay_ns, applied_ns):
            _stamp(stamp)
        start: int = issue_ns + delay_ns
        return cls(start, start + applied_ns)

    def replay(
        self,
        model: Dynamics,
        state: State,
        epoch_ns: int,
        until_ns: int,
        *,
        before: Segment,
        during: Segment,
        after: Segment,
    ) -> State:
        """Propagate only the overlap with the query, from its state epoch.

        Provide three zero-duration input templates. This prevents an
        accidental second duration source. Use mechanical inputs directly,
        independent of observation delivery or electrical filter latency.
        """
        _stamp(epoch_ns)
        _stamp(until_ns)
        if epoch_ns > until_ns or any(x.seconds for x in (before, during, after)):
            raise ValueError("invalid replay window or input template")
        left: int = epoch_ns
        edge: int
        template: Segment
        for edge, template in (
            (self.start_ns, before),
            (self.stop_ns, during),
            (until_ns, after),
        ):
            right: int = min(edge, until_ns)
            if right > left:
                # Convert the integer difference to seconds after clipping
                dt: float = (right - left) * 1e-9
                u: Segment = Segment(dt, template.volts, template.mode, template.count)
                state = model.advance(state, u)[0]
                left = right
        return state


@dataclass(frozen=True)
class PulseBrackets:
    """Paired on/off firmware edges in aligned wall ns, without ADC latency.

    start and stop each carry the last previous scan, issue and first
    confirmation. Each pair belongs to one continuous acquisition.
    """

    start: Edge
    stop: Edge

    def __post_init__(self) -> None:
        """Validate the pair against the signed duration contract."""
        duration(self.start, self.stop)

    def corners(self) -> tuple[AppliedPulse, ...]:
        """Unique timing cases, with no probability or trajectory bound."""
        return tuple(
            AppliedPulse(a, b)
            for a in dict.fromkeys((self.start.lower, self.start.applied_ns))
            for b in dict.fromkeys((self.stop.lower, self.stop.applied_ns))
        )

    def support(self, first_ns: int, last_ns: int) -> tuple[bool, bool]:
        """Return definite and possible inclusion of a whole exposure.

        The inclusive first and last sample epochs in ns can include row
        timing uncertainty. A sample coincident with an uncertain transition
        needs separate ordering evidence. Only strict interior samples count.
        """
        _stamp(first_ns)
        _stamp(last_ns)
        if last_ns < first_ns:
            raise ValueError("inverted exposure")
        return (
            self.start.applied_ns < first_ns and last_ns < self.stop.lower,
            self.start.lower < first_ns and last_ns < self.stop.applied_ns,
        )
