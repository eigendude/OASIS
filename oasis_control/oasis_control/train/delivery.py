################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Optional exposure ages on entry to the independent decision loops."""

from __future__ import annotations

import csv
import json
from collections import deque
from pathlib import Path

from oasis_control.train import topics


def pending_control(deadlines: dict[str, int], now: int, renew: int) -> tuple[str, ...]:
    """Choose ordered feedback to service before a potentially blocking write."""
    # L90 had 126 ms of status life before a 103 ms publisher stall.
    # Start catching up after 50 ms of age when about to renew. This
    # changes service order only. Each record keeps its original expiry.
    if now < renew:
        return ()
    return tuple(
        sorted(
            (
                topic
                for topic in (
                    topics.INPUT,
                    topics.STATUS,
                    topics.ADC,
                    topics.CONDUCTOR,
                    *topics.METERS,
                )
                if topic in deadlines and deadlines[topic] - now <= 200_000_000
            ),
            key=lambda key: deadlines.get(key, 0),
        )
    )


class DecisionTrace:
    """Keep timing entirely out of the control policy and flush on shutdown."""

    def __init__(self, path: Path) -> None:
        self.path: Path = path
        self.current: int = 0
        self.previous: int = 0
        self.rows: list[tuple[str, int, int, int, int, int, int, int]] = []
        self.lost: int = 0
        self.renewals: list[tuple[int, str, int, int, int]] = []
        self.recent: deque[tuple[str, int, int, int, int]] = deque(maxlen=512)
        self.incidents: list[dict[str, object]] = []
        self.driving: bool = False
        self.commands: deque[tuple[int, int, str, float, str]] = deque(maxlen=48)
        self.cutoff: int = 0
        self.pending: list[tuple[str, int, int, int, int]] = []

    def dispatch(
        self, topic: str, source: int, dds: int, callback: int, processed: int
    ) -> None:
        row: tuple[str, int, int, int, int] = (topic, source, dds, callback, processed)
        self.recent.append(row)
        # Post-roll can prove that a packet was already local before zero.
        # Never infer an empty queue from a missing callback or DDS stamp.
        if self.cutoff and 0 < dds <= self.cutoff < processed:
            self.pending.append(row)

    def command(
        self, role: str, op: str, volts: float, reason: str, decision: int, sent: int
    ) -> None:
        self.commands.append((decision, sent, op, volts, reason))
        if op == "SET_VOLTAGE" and volts:
            self.driving = True
        elif op in ("CANCEL", "WITHDRAW", "RELEASE") or (
            self.driving and op == "SET_VOLTAGE"
        ):
            self.cutoff = decision
            self.pending = []
            self.incidents.append(
                {
                    "role": role,
                    "operation": op,
                    "condition": reason,
                    "decision_ns": decision,
                    "sent_ns": sent,
                    "commands": list(self.commands),
                    "callbacks": list(self.recent),
                    "received_before_zero_processed_later": self.pending,
                }
            )
            self.driving = False

    def _append(
        self, event: str, now: int, source: int = 0, dds: int = 0, end: int = 0
    ) -> None:
        if not self.current:
            return
        if len(self.rows) >= 200000:
            self.lost += 1
            return
        self.rows.append(
            (
                event,
                now,
                self.current,
                now - self.current,
                now - self.previous if self.previous else 0,
                source,
                dds,
                end,
            )
        )

    def receive(self, stamp: int, source: int, dds: int, now: int, end: int) -> None:
        """Capture the actual view consumed, including a rejected update."""
        if stamp > self.current:
            self.previous, self.current = self.current, stamp
            self._append("receive", now, source, dds, end)
        else:
            self._append("unchanged", now, source, dds, end)

    def alternate(self, name: str, data: str, source: int, dds: int, now: int) -> None:
        """Record reception even if the detector did not register a landmark."""
        try:
            stamp = json.loads(data)["stamp_ns"]
        except (TypeError, KeyError, ValueError):
            return
        if type(stamp) is int:
            if len(self.rows) < 200000:
                self.rows.append((name, now, stamp, now - stamp, 0, source, dds, 0))
            else:
                self.lost += 1

    def decision(self, now: int) -> None:
        """Include polls between arrivals, even when there was no new frame."""
        self._append("decision", now)

    def renewal(
        self, sequence: int, op: str, due: int, decision: int, sent: int
    ) -> None:
        """Keep the original due time for the later conductor status join."""
        if len(self.renewals) < 200000:
            self.renewals.append((sequence, op, due, decision, sent))
        else:
            self.lost += 1

    def save(self) -> None:
        """Report truncation explicitly and never overwrite an earlier trace."""
        if self.renewals:
            with self.path.with_suffix(".renewals.csv").open("x", newline="") as log:
                renewal_writer = csv.writer(log)
                renewal_writer.writerow(
                    ("sequence", "operation", "due_ns", "decision_ns", "sent_ns")
                )
                renewal_writer.writerows(self.renewals)
        if self.incidents:
            with self.path.with_suffix(".incidents.jsonl").open("x") as journal:
                for incident in self.incidents:
                    print(json.dumps(incident), file=journal)
        with self.path.open("x", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(
                (
                    "event",
                    "wall_ns",
                    "exposure_ns",
                    "current_age_ns",
                    "previous_age_ns",
                    "motion_source_ns",
                    "dds_ns",
                    "processed_ns",
                )
            )
            writer.writerows(self.rows)
            if self.lost:
                writer.writerow(("lost", self.lost))
