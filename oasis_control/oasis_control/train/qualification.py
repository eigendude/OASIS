################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Station equipment and per-motor bounds. No stored permission to move."""

from __future__ import annotations

import json
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from oasis_control.train.commission import positive
from oasis_control.train.control import RESERVE


Row = dict[str, Any]


def read(path: Path) -> Row:
    try:
        data: Row = json.loads(path.read_text())
    except FileNotFoundError:
        raise ValueError(f"missing {path.parent.name}/{path.name}") from None
    if not isinstance(data, dict):
        raise ValueError(f"invalid {path.name}")
    return data


def label(data: Row, key: str) -> str:
    value: Any = data.get(key)
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"need {key} evidence")
    return value


def boot_id() -> str:
    path: Path = Path("/proc/sys/kernel/random/boot_id")
    return path.read_text().strip() if path.exists() else "local"


@dataclass(frozen=True)
class Reservation:
    """Worst-case debit of this operation before the writer can start."""

    path: Path
    record: Row
    previous: Row | None = None

    def cancel_unused(self) -> None:
        """Only the same locked owner, before transferring to the writer."""
        if read(self.path) != self.record:
            raise ValueError("exposure changed")
        if self.previous is not None:
            Reservation(self.path, self.previous).save()
        else:
            self.path.unlink()
            self.sync()

    def sync(self) -> None:
        fd: int = os.open(self.path.parent, os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)

    def save(self) -> None:
        # The conductor holds the exclusive lock on this private directory.
        # Do no synchronous file work while a motor request is active
        temp: Path = self.path.with_suffix(".tmp")
        with temp.open("w") as stream:
            json.dump(self.record, stream, allow_nan=False)
            stream.flush()
            os.fsync(stream.fileno())
        temp.replace(self.path)
        self.sync()


def qualify(
    root: Path,
    motor: str,
    request: Row,
    now: float,
    wall: float,
    *,
    operation: str = "",
    supervised: bool = False,
) -> tuple[Row, Reservation]:
    """Bind a measured request to equipment, thermal limits and remaining use."""
    if motor not in {f"{n:02d}" for n in range(1, 10)}:
        raise ValueError("invalid motor")
    directory: Path = root / motor
    station: Row = read(root / "equipment.json")
    limits: Row = read(directory / "limits.json")
    if (
        label(station, "equipment") != limits["equipment"]
        or limits["motor"] != motor
        or request["motor"] != motor
        or label(limits, "conditions") != request["conditions"]
    ):
        raise ValueError("equipment, motor or conditions changed")
    for key in ("rail", "feeders", "supply", "containment"):
        label(station, key)
    if supervised:
        if operation != "check" or request["mode"] != "check":
            raise ValueError("supervision applies only to a bounded check")
        # Operator at a tested common source control. This cannot be
        # established by a Bluetooth stop, saved presence or quiet rail
        label(station, "manual_cutoff")
    else:
        label(station, "cutoff")
        label(station, "takeover")
    for record in (station, limits, request):
        label(record, "evidence")
        if not wall + positive(request["seconds"]) < positive(record["valid_until"]):
            raise ValueError("expired qualification")
    reserve: float = max(RESERVE, positive(station["loss_seconds"]))
    if supervised:
        reserve = max(reserve, positive(station["manual_loss_seconds"]))
    data: Row = dict(request, reserve=reserve, protection=station, limits=limits)
    for key in ("max_amps", "max_volts"):
        bound: float = min(positive(station[key]), positive(limits[key]))
        if data.get(key) is None:
            data[key] = bound
        elif positive(data[key]) > bound:
            raise ValueError(f"exceeds protected {key}")
    if request["mode"] == "study" or (
        operation in ("lap", "park") or (not operation and "circuit" in request)
    ):
        label(station, "relative_position")
    duration: float = positive(request["seconds"])
    if data.get("max_a2_s") is None:
        data["max_a2_s"] = duration * data["max_amps"] ** 2
    if data["mode"] == "check":
        if data.get("exposure") is None:
            data["exposure"] = duration
        if data.get("breakaway") is None:
            data["breakaway"] = data["exposure"]
    # No credit for an interrupted or unrecorded attempt. Only measured
    # full cooling resets the cumulative ceilings. Allow no pre-boot time
    path: Path = directory / "exposure.json"
    boot: str = boot_id()
    last: Row = read(path) if path.exists() else {}
    previous: Row | None = last or None
    # A first bounded shot may establish cooling. No automatic credit
    # while the interval is unknown. Always retain an older longer bound.
    cooling: float | None = (
        positive(limits["cooling"]) if limits.get("cooling") is not None else None
    )
    prior: float = 0
    if path.exists() and not last:
        raise ValueError("empty exposure record")
    if last:
        end: float = positive(last["end"]) if last["boot"] == boot else 0
        if last["cooling"] is not None:
            prior = positive(last["cooling"])
        if cooling is not None and now >= end + max(cooling, prior):
            last = {}
    total: Row = {
        "boot": boot,
        "end": max(now + duration, end if last else 0),
        "cooling": max(cooling or 0, prior if last else 0) or None,
    }
    for key in ("seconds", "max_a2_s", "exposure"):
        spent: float = positive(last[key]) if last else 0
        total[key] = spent + positive(data[key])
        if total[key] > positive(limits[key]):
            raise ValueError(f"insufficient remaining {key}, check cooling")
    return data, Reservation(path, total, previous)
