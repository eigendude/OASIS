# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Audit emitted v3 sequences. Keep original delivery tapes for causal replay."""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass


@dataclass(frozen=True)
class Emission:
    """One producer record with its original text and independent path support."""

    sequence: int
    emitted_ns: int
    kind: str
    payload: str
    paths: tuple[str, ...]


def reconcile(paths: dict[str, Iterable[str]]) -> list[Emission]:
    """Union identical sequences within one publisher lifetime.

    Payloads retain provisional, replacement, retract, drop and query records.
    Do not merge producers across restarts or use this order as receipt order.
    """
    rows: dict[int, Emission] = {}
    for name, lines in paths.items():
        previous: int = 0
        for line in lines:
            payload: str = line.rstrip("\r\n")
            if "\n" in payload or "\r" in payload:
                raise ValueError("multiple v3 records")
            seq, stamp, kind, *_ = payload.split(maxsplit=3)
            number: int = int(seq)
            ns: int = int(stamp)
            if number <= previous or ns <= 0:
                raise ValueError("invalid v3 sequence or emission stamp")
            previous = number
            old: Emission | None = rows.get(number)
            if old and old.payload != payload:
                raise ValueError(f"conflicting v3 copies at {number}")
            copies: tuple[str, ...] = () if old is None else old.paths
            rows[number] = Emission(number, ns, kind, payload, (*copies, name))
    return [rows[k] for k in sorted(rows)]


def spans(rows: Iterable[Emission]) -> list[tuple[Emission, Emission]]:
    """Return contiguous producer intervals split at losses and clock changes."""
    result: list[tuple[Emission, Emission]] = []
    previous: Emission | None = None
    for row in rows:
        if row.kind == "clock-reset":
            previous = None
            continue
        if (
            previous is None
            or row.sequence != previous.sequence + 1
            or row.emitted_ns < previous.emitted_ns
        ):
            result.append((row, row))
        else:
            result[-1] = (result[-1][0], row)
        previous = row
    return result


def covers(rows: Iterable[Emission], first_ns: int, last_ns: int) -> bool:
    """Test emission coverage only, on one producer clock.

    Input bounds include any required pre-roll, post-roll and clock allowance.
    Overlapping epochs after rewinds cannot uniquely support the window.
    This says nothing about camera losses upstream, identity or physical rest.
    """
    if (
        type(first_ns) is not int
        or type(last_ns) is not int
        or first_ns <= 0
        or first_ns >= last_ns
    ):
        raise ValueError("expected increasing positive integer nanoseconds")
    hits = [
        (start.emitted_ns, end.emitted_ns)
        for start, end in spans(rows)
        if start.emitted_ns <= last_ns and end.emitted_ns >= first_ns
    ]
    return len(hits) == 1 and hits[0][0] <= first_ns and hits[0][1] >= last_ns
