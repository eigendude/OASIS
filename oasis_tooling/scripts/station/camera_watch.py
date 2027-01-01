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
