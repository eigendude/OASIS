# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Optional worker context only. No control, persistence, ROS or qualification."""

from __future__ import annotations

import socket
from typing import Any
from typing import Callable

from registration import Monitor
from registration import bound
from transport import Row
from transport import packet
from transport import send_once


class Session:
    """One binding. A single consumer owns tracker, proof and send state.

    current() checks the active mailbox generation and local monotonic expiry.
    now() supplies ns in the endpoint header domain. A lost check cuts the
    chain. A failed registration or a broken stream retires the binding.
    The receiver still checks source validity at use, including revocation.
    """

    def __init__(
        self,
        basis: Row,
        monitor: Monitor,
        output: socket.socket,
        current: Callable[[], bool],
        now: Callable[[], int],
        reset: Callable[[], None],
        withdraw: Callable[[], None],
    ) -> None:
        self.basis = basis
        self.monitor = monitor
        self.output = output
        self.current = current
        self.now = now
        self.reset = reset
        self.withdraw = withdraw
        self.previous: Row | None = None
        self.retired = False
        self.reason = ""

    def cut(self, reason: str) -> bool:
        self.reason = reason
        self.previous = None
        self.reset()
        return False

    def retire(self, reason: str) -> bool:
        if self.retired:
            return False
        self.retired = True
        try:
            self.withdraw()
        finally:
            self.cut(reason)
        return False

    def process(
        self,
        end: Row,
        y: Any,
        color: Any,
        observed: Row,
        decoded: Row,
        track: Callable[[], Row | None],
    ) -> bool:
        """track consumes the current private aperture only after both checks."""
        if self.retired:
            return False
        try:
            if not self.current():
                return self.cut("interrupted")
            if not end["valid"]:
                return self.cut("unsupported panel")
            proof = self.monitor.check(
                self.basis, end, end["panel"], y, color, observed, decoded
            )
            if self.monitor.retired or not bound(self.basis, end, proof):
                return self.retire(proof["native"]["reason"] or "registration")
            e: Row = dict(end, support=proof)
            if not self.current() or not e["header_ns"] <= self.now() < e["expires_ns"]:
                return self.cut("expired before tracking")
            motion = track()
            prior = self.previous
            if motion is not None and (
                prior is None
                or prior["header_ns"] != motion["start_header_ns"]
                or e["header_ns"] != motion["end_header_ns"]
            ):
                return self.cut("unmatched flow")
            data = packet(
                self.basis, e, prior, motion, "" if motion else "no eligible pair"
            )
            now = self.now()
            if not self.current():
                return self.cut("withdrawn during computation")
            if not e["header_ns"] <= now < e["expires_ns"] or (
                motion is not None and prior is not None and now >= prior["expires_ns"]
            ):
                return self.cut("expired during computation")
            if not send_once(self.output, data):
                if self.output.fileno() < 0:
                    return self.retire("stream closed")
                return self.cut("backpressure")
            self.previous = e
            self.reason = ""
            return True
        except Exception:
            self.retire("worker exception")
            raise


def propose(
    provider: Any, recovery: Any, block: Row, generation: int, *, stationary: bool
) -> Any:
    """An independently requested event, outside all active frame handling.

    Always return an unconfirmed proposal. There is deliberately no route
    from this evidence to a new binding, previous qualification or authority.
    """
    trial = recovery.propose(block, generation, stationary=stationary)
    held = provider.HeldCheck(trial)
    if trial.confirmed or held.confirmed:
        raise ValueError("self-confirmed recovery")
    return trial
