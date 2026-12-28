# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""As-of actuator replay for offline Station comparisons. No live inputs."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import replace

from oasis_control.train.bidirectional import Dynamics
from oasis_control.train.bidirectional import Edge
from oasis_control.train.bidirectional import Segment
from oasis_control.train.bidirectional import State
from oasis_control.train.bidirectional import propagate


def _ordered(*epochs: int) -> None:
    if any(type(t) is not int or t < 0 for t in epochs) or any(
        a > b for a, b in zip(epochs, epochs[1:])
    ):
        raise ValueError("Inconsistent replay clocks")


@dataclass(frozen=True)
class Change:
    """One issued transition with its first firmware confirmation and delivery.

    The issue is known independently of its eventual confirmation. Include
    pending issues. A decision between issue and delivery is unsupported.
    Select one possible application epoch inside the bracket for this
    whole scenario. A dead pickup needs its own annotated input.
    """

    edge: Edge
    receipt_ns: int
    at_ns: int
    drive: Segment

    def __post_init__(self) -> None:
        """Require an observed bracket and one unambiguous input."""
        _ordered(self.edge.lower, self.at_ns, self.edge.applied_ns, self.receipt_ns)
        if self.drive.seconds:
            raise ValueError("Expected input template")


@dataclass(frozen=True)
class Estimate:
    """One state draw, conditional on a single as-of evidence set.

    epoch_ns is the state time and through_ns the latest contributing
    exposure. received_ns includes all revisions used in this snapshot.
    No direct observation or declaration of rest is implied.
    """

    state: State
    epoch_ns: int
    through_ns: int
    received_ns: int

    def __post_init__(self) -> None:
        """Reject inverted exposure or availability stamps."""
        _ordered(self.through_ns, self.received_ns)
        _ordered(self.epoch_ns, self.received_ns)


@dataclass(frozen=True)
class History:
    """Complete issue log from an observed baseline, in aligned wall ns.

    Split at missing input coverage, handling, calibration and clock
    discontinuities. A through time covers requests, including explicit
    withdrawals. It cannot be inferred from the last successful change.
    """

    start_ns: int
    receipt_ns: int
    through_ns: int
    initial: Segment
    changes: tuple[Change, ...]

    def __post_init__(self) -> None:
        """Require nonoverlapping intervals and ordered issues."""
        _ordered(self.start_ns, self.receipt_ns, self.through_ns)
        if self.initial.seconds:
            raise ValueError("Expected input template")
        previous: int = self.start_ns
        for c in self.changes:
            _ordered(previous, c.edge.issue_ns, self.through_ns)
            previous = c.edge.applied_ns

    def inputs(self, epoch_ns: int, deadline_ns: int) -> tuple[Segment, ...]:
        """Clip at state time. Include no command learned after the deadline."""
        _ordered(self.start_ns, epoch_ns, deadline_ns, self.through_ns)
        _ordered(self.receipt_ns, deadline_ns)
        modes: list[Segment] = []
        begin: int = epoch_ns
        mode: Segment = self.initial
        for c in self.changes:
            if c.edge.issue_ns > deadline_ns:
                break
            if c.receipt_ns > deadline_ns:
                raise ValueError("Unresolved application at deadline")
            if c.at_ns > begin:
                modes.append(replace(mode, seconds=(c.at_ns - begin) * 1e-9))
                begin = c.at_ns
            mode = c.drive
        if begin < deadline_ns:
            modes.append(replace(mode, seconds=(deadline_ns - begin) * 1e-9))
        return tuple(modes)

    def forecast(
        self,
        model: Dynamics,
        estimate: Estimate,
        deadline_ns: int,
        future: tuple[Segment, ...] = (),
    ) -> State:
        """Replay known history and then one explicit future scenario.

        Use the current forward posterior for ordinary prediction. Free
        propagation from an earlier smoothed estimate is an ablation,
        omitting innovations correlated with that estimate.
        """
        _ordered(estimate.received_ns, deadline_ns)
        history: tuple[Segment, ...] = self.inputs(estimate.epoch_ns, deadline_ns)
        return propagate(model, estimate.state, (*history, *future))
