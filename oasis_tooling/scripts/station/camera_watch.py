# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Additional veto for the Station maintenance poll. No I/O or control authority."""

from typing import Any


class CameraWatch:
    """Use once per supervised window, at the owner's existing slow poll rate.

    CameraInfo records the last *caught-up receipt*. The image has its own
    source timestamp and writer sequence. A native grid rejection can prove
    packet delivery, never physical validity. Keep vision.live and all of
    the independent electrical, motion, ring and supervisor checks.
    """

    # Mirror train.observations.FRAME_GAP and train.vision.STALL_NS in ns.
    FRAME = 200_000_000
    STALL = 500_000_000

    def __init__(self, owner: int, writer: str, ring: tuple[int, ...]) -> None:
        if (
            type(owner) is not int
            or owner <= 0
            or type(writer) is not str
            or len(writer) != 32
            or len(bytes.fromhex(writer)) != 16
            or not self._header(ring)
        ):
            raise ValueError("invalid camera watch baseline")
        self.owner = owner
        self.writer = writer
        self.ring = tuple(ring)
        self.last: tuple[int, ...] | None = None
        self.fault: tuple[str, ...] = ()

    @staticmethod
    def _header(h: tuple[int, ...]) -> bool:
        return (
            len(h) == 8
            and all(type(i) is int for i in h)
            and h[1] == 0x31564C534953414F
            and min(h[2:5]) >= 0
            and h[5] == 0
            and min(h[6:]) > 0
        )

    def observe(
        self, s: dict[str, Any], h: tuple[int, ...], now: int
    ) -> tuple[str, ...]:
        """Return reasons to withdraw. A new window needs a new baseline."""
        if self.fault:
            return self.fault
        try:
            self.fault = self._check(s, h, now)
        except (KeyError, TypeError, AttributeError, ValueError):
            self.fault = ("missing_or_invalid",)
        return self.fault

    def _check(
        self, s: dict[str, Any], h: tuple[int, ...], now: int
    ) -> tuple[str, ...]:
        failed: list[str] = []
        if not self._header(h) or h[3:] != self.ring[3:]:
            return ("ring_identity_or_failure",)
        if any(
            s[k] is not True for k in ("observer", "electrical_ready", "sources_ready")
        ):
            failed.append("owner_unready")
        a = s["camera_timing"]
        v = s["view"]
        if (
            s["generation"] != self.owner
            or a["gid"] != self.writer
            or a["counts"] != [1, 1]
            or not all(type(x) is int for x in a["counts"])
        ):
            failed.append("identity")
        if (
            v["kind"] != "station"
            or v["ns"] != a["source"]
            or v["sequence"] != a["sequence"]
            or v["callback"] != a["callback"]
            or type(v["pipeline_valid"]) is not bool
        ):
            failed.append("view_mismatch")
        stamps = tuple(
            a[k]
            for k in (
                "source",
                "publish",
                "receipt",
                "entry",
                "done",
                "owner_rx_ns",
                "owner",
            )
        ) + (now,)
        progress = (
            a["source"],
            a["sequence"],
            a["callback"],
            s["camera_info_progress_ns"],
            h[2],
            now,
        )
        if any(type(i) is not int or i <= 0 for i in stamps + progress):
            return ("invalid_clock_or_counter",)
        if any(i > j for i, j in zip(stamps, stamps[1:])):
            failed.append("image_clock")
        if now - a["source"] > self.FRAME:
            failed.append("image_stale")
        if not 0 <= now - s["camera_info_progress_ns"] < self.STALL:
            failed.append("info_stale")
        if self.last is not None:
            names = ("image", "sequence", "callback", "info", "ring", "poll")
            for name, old, new in zip(names, self.last, progress):
                if new <= old:
                    failed.append(name + "_not_advancing")
        # The deployed owner exports native_grid only on a native rejection.
        # The decoded path still needs a matching, fresh, direct camera packet.
        if "native_grid" in a:
            g = a["native_grid"]
            if (
                not all(
                    type(g[k]) is int
                    for k in ("generation", "header_ns", "dropped", "failed", "ordinal")
                )
                or g["generation"] != h[7]
                or g["header_ns"] != a["source"]
                or (g["dropped"], g["failed"]) != h[3:5]
                or not 0 < g["ordinal"] <= h[2]
            ):
                failed.append("native_mismatch")
        elif not v["pipeline_valid"]:
            if not (
                all(
                    type(a[k]) is int
                    for k in ("decoded_ns", "pixels_ns", "detected_ns")
                )
                and a["entry"]
                <= a["decoded_ns"]
                <= a["pixels_ns"]
                <= a["detected_ns"]
                <= a["done"]
            ):
                failed.append("no_direct_image")
        if not failed:
            self.last = progress
        return tuple(failed)


def failure_timing(fd: int, baseline: tuple[int, ...]) -> dict[str, Any]:
    """After signaling withdrawal only, sample v1 metadata without occupying a slot.

    Each exposure and video row is individually double-read. Missing or
    in-progress records remain unknown. No image bytes or ring state writes.
    """
    import os
    import struct

    stride = 461120
    video = 64 + 4 * stride
    if os.fstat(fd).st_size != video + 128 * 32:
        raise ValueError("unrecognized frame ring")

    def header() -> tuple[int, ...]:
        h = struct.unpack("<8q", os.pread(fd, 64, 0))
        if not CameraWatch._header(h) or h[6:] != baseline[6:]:
            raise ValueError("closed or different generation")
        return h

    def stable(size: int, offset: int) -> bytes:
        a = os.pread(fd, size, offset)
        if len(a) != size or a != os.pread(fd, size, offset):
            return b""
        return a

    start = header()
    slots = []
    for i in range(4):
        row = stable(264, 64 + i * stride)
        if not row:
            continue
        state, _, *e = struct.unpack("<ii32q", row)
        if (
            state in (0, 2, 3)
            and e[:2] == [1, start[7]]
            and 0 < e[3] <= e[5] <= e[6] <= e[7]
            and 0 < e[31] <= start[2]
            and e[14:17] == [640, 480, 2]
        ):
            slots.append(
                dict(
                    sequence=e[2],
                    sensor_ns=e[3],
                    exposure_ns=e[4],
                    complete_ns=e[5],
                    available_ns=e[6],
                    ready_ns=e[7],
                    copy_cpu_ns=e[29],
                    request=e[26],
                    ordinal=e[31],
                    state=state,
                )
            )
    # Bracket the small video tail independently. A changing row or a
    # modulo collision is not evidence that video publication failed.
    first = os.pread(fd, 4096, video)
    second = os.pread(fd, 4096, video)
    published = []
    for i in range(0, min(len(first), len(second)) - 31, 32):
        row = first[i : i + 32]
        if row != second[i : i + 32]:
            continue
        seq, begin, encoded, end = struct.unpack("<4q", row)
        if seq >= 0 and seq % 128 == i // 32 and 0 < begin <= encoded <= end:
            published.append([seq, begin, encoded, end])
    return dict(
        head=start,
        slots=slots,
        video=sorted(published, key=lambda r: r[3])[-16:],
        tail=header(),
    )
