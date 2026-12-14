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
from pathlib import Path


class DecisionTrace:
    """Keep timing entirely out of the control policy and flush on shutdown."""

    def __init__(self, path: Path) -> None:
        self.path: Path = path
        self.current: int = 0
        self.previous: int = 0
        self.rows: list[tuple[str, int, int, int, int, int, int, int]] = []
        self.lost: int = 0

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

    def decision(self, now: int) -> None:
        """Include polls between arrivals, even when there was no new frame."""
        self._append("decision", now)

    def save(self) -> None:
        """Report truncation explicitly and never overwrite an earlier trace."""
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
