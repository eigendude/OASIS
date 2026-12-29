# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Offline checks for an independently closed, uncompressed camera recording.

Adapters keep original producer rows, layout, validity, uncertainty and clocks.
These checks neither manufacture sensor identities from video nor confer
authority on a measurement. A failed audit must retain the original recording.
"""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass
from hashlib import sha256


def _integer(n: int, minimum: int = 0) -> bool:
    return type(n) is int and n >= minimum


@dataclass(frozen=True)
class Exposure:
    """Sensor identity within a camera instance. Sensor time is integer ns."""

    generation: int
    sensor_ns: int
    sequence: int
    calibration: str

    def __post_init__(self) -> None:
        """Reject missing producer identities and float or boolean clocks."""
        if (
            not _integer(self.generation)
            or not isinstance(self.calibration, str)
            or len(self.calibration) != 64
            or any(c not in "0123456789abcdef" for c in self.calibration)
            or not _integer(self.sequence)
            or not _integer(self.sensor_ns, 1)
        ):
            raise ValueError("invalid exposure identity")


@dataclass(frozen=True)
class Layout:
    """Full resolution Y or planar YUV420, with byte offsets and row strides.

    Plane order is Y, U, V for I420. Offsets refer to the original stored
    frame, including any alignment gaps. Width and height are active pixels.
    """

    format: str
    width: int
    height: int
    offsets: tuple[int, ...]
    strides: tuple[int, ...]
    size: int

    def check(self, chroma: bool) -> None:
        if not all(_integer(n, 1) for n in (self.width, self.height, self.size)):
            raise ValueError("invalid dimensions")
        if self.format == "I420":
            if self.width % 2 or self.height % 2:
                raise ValueError("expected even YUV420 dimensions")
            divisors: tuple[int, ...] = (1, 2, 2)
        elif self.format == "Y8" and chroma is False:
            divisors = (1,)
        else:
            raise ValueError("missing required original planes")
        end: int = 0
        for d, offset, stride in zip(divisors, self.offsets, self.strides, strict=True):
            width: int = self.width // d
            if not _integer(stride, width) or not _integer(offset, end):
                raise ValueError("short stride or overlapping plane")
            end = offset + (self.height // d - 1) * stride + width
        if end > self.size:
            raise ValueError("truncated plane")


@dataclass(frozen=True)
class Frame:
    """Receipt of the exact bytes and a detector result, including rejects.

    stamp_ns is the original mapped exposure stamp. Pipeline clocks from
    buffer_ns through uses_ns share one monotonic timebase. An absent receipt
    is distinct from a delivered but unused observation. Repeated references
    to a single observation do not create additional exposures.
    """

    key: Exposure
    stamp_ns: int
    digest: str
    buffer_ns: int
    start_ns: int
    done_ns: int
    receipt_ns: int | None
    uses_ns: tuple[int, ...]

    def verify(self, pixels: bytes, layout: Layout) -> None:
        if not _integer(self.stamp_ns, 1):
            raise ValueError("missing original stamp")
        if len(pixels) != layout.size or sha256(pixels).hexdigest() != self.digest:
            raise ValueError("lossless frame differs from receipt")
        times: tuple[int, ...] = (self.buffer_ns, self.start_ns, self.done_ns)
        if self.receipt_ns is not None:
            times += (self.receipt_ns, *self.uses_ns)
        elif self.uses_ns:
            raise ValueError("consumption without receipt")
        if not all(_integer(t, 1) for t in times) or any(
            a > b for a, b in zip(times, times[1:])
        ):
            raise ValueError("invalid monotonic pipeline timing")


@dataclass(frozen=True)
class Closure:
    """Independent first and last sensor identities, observed losses and layout.

    Resolve configuration and detector from the deployed installation. Set
    chroma if any detector or validation stage needs colour. Bind both the
    original frame index and stream to the acquisition's immutable manifest.
    """

    first: Exposure
    last: Exposure
    lost: int
    layout: Layout
    chroma: bool
    configuration: str
    detector: str

    def verify(self, frames: Iterable[tuple[Frame, bytes]]) -> list[Frame]:
        """Stream one closed epoch in sensor order, retaining only metadata."""
        self.layout.check(self.chroma)
        if self.lost != 0 or not _integer(self.lost) or type(self.chroma) is not bool:
            raise ValueError("incomplete recording")
        if not all(
            isinstance(t, str) and t.strip()
            for t in (self.configuration, self.detector)
        ):
            raise ValueError("missing producer identity")
        out: list[Frame] = []
        for frame, pixels in frames:
            key: Exposure = frame.key
            if not out:
                if key != self.first:
                    raise ValueError("wrong initial exposure")
            else:
                prior: Frame = out[-1]
                if (
                    key.generation != prior.key.generation
                    or key.calibration != prior.key.calibration
                    or key.sequence != prior.key.sequence + 1
                    or key.sensor_ns <= prior.key.sensor_ns
                    or frame.stamp_ns <= prior.stamp_ns
                ):
                    raise ValueError("exposure gap, reset or identity change")
            frame.verify(pixels, self.layout)
            out.append(frame)
        if not out or out[-1].key != self.last:
            raise ValueError("incomplete final exposure")
        return out


def match(
    frames: Iterable[Frame], video: Iterable[tuple[Exposure, int]]
) -> dict[Exposure, int]:
    """Join only explicitly mapped video frames on exact identity and stamp.

    Return matching video indices. Omitted records on either path remain
    unmatched. Never infer sensor sequence from the encoded stream sequence.
    """
    direct: dict[Exposure, int] = {}
    for frame in frames:
        if frame.key in direct:
            raise ValueError("duplicate direct identity")
        direct[frame.key] = frame.stamp_ns
    paired: dict[Exposure, int] = {}
    seen: set[Exposure] = set()
    for i, (key, stamp) in enumerate(video):
        if key in seen or not _integer(stamp, 1):
            raise ValueError("ambiguous video identity")
        seen.add(key)
        if key in direct:
            if direct[key] != stamp:
                raise ValueError("conflicting exposure stamp")
            paired[key] = i
    return paired
