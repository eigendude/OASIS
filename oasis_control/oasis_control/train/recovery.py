################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Plan one reduced launch after a local load interruption."""

from __future__ import annotations

import json
import math
import os
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any


PROBE_V: float = 1.50
PROBE_NS: int = 2_100_000_000


@dataclass(frozen=True)
class Recovery:
    """Restrict a fresh grant. A record can never confer permission."""

    source: str
    position_mm: float
    prior_epoch: str

    @classmethod
    def after_loss(cls, directory: Path, position_mm: float) -> Recovery:
        """Require a known, local stop and two matching independent decisions."""
        if not math.isfinite(position_mm):
            raise ValueError("Missing stopped position")
        epoch = (directory / "epoch").read_text().strip()
        if not re.fullmatch("[0-9a-f]{32}", epoch):
            raise ValueError("Unknown previous epoch")
        starts: list[float] = []
        for name in ("test.log", "supervise.log"):
            events = [
                json.loads(line)
                for line in (directory / name).read_text().splitlines()
                if line.startswith("{")
            ]
            if not any(
                e.get("event") == "station" and e.get("epoch") == epoch for e in events
            ):
                raise ValueError("Wrong previous epoch")
            last = events[-1]
            if (
                last.get("event") != "finished"
                or last.get("reason") != "possible_contact_loss"
                or last.get("zero_requested") is not True
                or last.get("measured_near_zero") is not True
                or last.get("board_visible") is not False
            ):
                raise ValueError("Unresolved stop")
            launches = [e for e in events if e.get("event") == "sequence"]
            if (
                len(launches) != 1
                or launches[0].get("phase") != "forward"
                or "recovery_from" in launches[0]
                or type(launches[0].get("position_mm")) not in (float, int)
                or not math.isfinite(launches[0]["position_mm"])
                or abs(launches[0]["position_mm"] - position_mm) > 20
            ):
                raise ValueError("Not a first local interruption")
            starts.append(launches[0]["position_mm"])
        if abs(starts[0] - starts[1]) > 3:
            raise ValueError("Disagreement on the previous launch position")
        return cls(directory.name, position_mm, epoch)

    def bind(self, approval: Path) -> None:
        """Consume at most one probe per failed epoch before admission."""
        if (
            approval.stem == self.prior_epoch
            or approval.exists()
            or approval.with_suffix(".pending").exists()
        ):
            raise ValueError("Expected a new idle epoch")
        marker = approval.with_name(self.prior_epoch + ".probe")
        with marker.open("x") as stream:
            json.dump(
                [approval.stem, self.source, self.position_mm, self.prior_epoch],
                stream,
                allow_nan=False,
            )
        os.link(marker, approval.with_suffix(".recovery"))

    @classmethod
    def read(cls, approval: Path) -> Recovery | None:
        try:
            epoch, source, position, prior = json.loads(
                approval.with_suffix(".recovery").read_text()
            )
        except FileNotFoundError:
            return None
        if (
            not re.fullmatch("[0-9a-f]{32}", prior)
            or prior == epoch
            or epoch != approval.stem
            or not isinstance(source, str)
            or not source
            or not math.isfinite(position)
        ):
            raise ValueError("Invalid recovery scope")
        if not approval.with_name(prior + ".probe").samefile(
            approval.with_suffix(".recovery")
        ):
            raise ValueError("Detached recovery history")
        return cls(source, position, prior)


class ContactCheck:
    """Look for a loaded response during the low end of the same forward ramp."""

    def __init__(self, recovery: Recovery) -> None:
        self.recovery = recovery
        self.last = 0
        self.pairs = 0
        self.passed = False

    def observe(
        self,
        status: dict[str, Any],
        scan: tuple[int, float, float],
        elapsed: int,
        travel: float,
    ) -> str:
        if self.passed:
            return ""
        if elapsed >= PROBE_NS or abs(travel) > 3.0:
            return "contact_unverified"
        stamp, station, far = scan
        if stamp <= self.last:
            return ""
        self.last = stamp
        # Require the loaded response on both channels seen on the earlier
        # launches. Idle is about 121/49 mA. RMS alone cannot prove motion.
        if (
            1.3 <= status["ramped_voltage"] <= PROBE_V
            and 0.8 <= status["measured_voltage"] <= PROBE_V
            and 0.045 <= station <= 0.110
            and 0.064 <= far <= 0.110
        ):
            self.pairs += 1
        else:
            self.pairs = 0
        self.passed = self.pairs >= 2
        return ""
