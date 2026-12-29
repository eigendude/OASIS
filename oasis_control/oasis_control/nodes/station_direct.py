# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Match original Station pixels to the local, calibrated video evidence."""
from __future__ import annotations

import math
import socket
import struct
import subprocess
import sys
from pathlib import Path

from oasis_control.measurement.support import Row
from oasis_control.train import contact


WIRE = struct.Struct("<32q8d4i72s13q")


def observation(data: bytes, stamp: int) -> Row | None:
    """Reuse a unique contact or an unequivocal grid rejection on this exposure."""
    if len(data) != WIRE.size:
        raise ValueError("Invalid Station observation size")
    r = WIRE.unpack(data)
    if not (
        r[0] == 1
        and r[1] > 0
        and r[2] >= 0
        and r[3] > 0
        and r[4] == stamp
        and r[8] > 0
        and r[10:17] == (8, 8, 3280, 2460, 640, 480, 2)
        and r[44].rstrip(b"\0") == contact.DIGEST.encode()
        and r[3] <= r[6] <= r[7] <= r[45] <= r[46] <= r[47]
        and stamp <= r[48]
    ):
        raise ValueError("Unmatched Station observation")
    if r[53] != 1:
        return None
    # Reason::Grid invalidates position even if a stripe is present. Require
    # both a corner outside the detector's 2 px limit and opposite polarity
    # by at least its 20-count contrast margin. Leave marginal results,
    # incomplete records and all other misses to the video fallback.
    rejected: bool = (
        r[40] == 1
        and all(map(math.isnan, r[32:36]))
        and all(map(math.isfinite, r[36:39]))
        and 0 <= r[36] <= r[37]
        and r[37] > 2
        and -255 <= r[38] <= -20
        and r[39] == contact.SPEC["placement_estimate_m"]
        and 0 <= r[42] <= r[41]
    )
    if not rejected and (r[40] != 3 or r[42] != 1 or r[41] != 1):
        return None
    native: Row = {
        "sensor_ns": r[3],
        "header_ns": stamp,
        "generation": r[1],
        "sequence": r[2],
        "ordinal": r[31],
        "dropped": r[24],
        "failed": r[25],
        "done_ns": r[48],
        "done_mono_ns": r[47],
        "exposure_us": r[8],
        "format": "I420 BT.601 full",
    }
    if rejected:
        native.update(candidates=r[41], stripes=r[42])
        return {
            "status": "grid",
            "s_m": None,
            "grid": {
                "aligned": False,
                "median_px": r[36],
                "max_px": r[37],
                "contrast": r[38],
            },
            "native": native,
        }
    if not (
        all(map(math.isfinite, r[32:40]))
        and contact.SPAN[0] <= r[35] <= contact.SPAN[1]
        and r[39] == contact.SPEC["placement_estimate_m"]
    ):
        raise ValueError("Invalid native contact")
    return {
        "status": "observed",
        "s_m": r[35],
        "grid": {
            "aligned": True,
            "median_px": r[36],
            "max_px": r[37],
            "contrast": r[38],
        },
        "candidates": [
            {
                "u_px": r[32],
                "v_px": r[33],
                "side_y_m": r[34],
                "s_m": r[35],
                "striped": True,
                "valid": True,
            }
        ],
        "native": native,
    }


class Direct:
    """One private, inherited queue from the capture worker. No ROS commands."""

    def __init__(self, script: Path) -> None:
        self.socket, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
        self.socket.setblocking(False)
        self.future: dict[int, bytes] = {}
        with child:
            self.stream = subprocess.Popen(
                [sys.executable, "-sB", str(script), str(child.fileno())],
                pass_fds=(child.fileno(),),
            )

    def match(self, stamp: int) -> Row | None:
        for _ in range(16):
            try:
                data = self.socket.recv(WIRE.size + 1)
            except BlockingIOError:
                break
            if not data:
                raise RuntimeError("Station native observer disconnected")
            key = struct.unpack_from("<q", data, 32)[0]
            if key >= stamp:
                if key in self.future or len(self.future) >= 16:
                    raise BufferError("Station exposure collision or overflow")
                self.future[key] = data
        row = self.future.get(stamp)
        self.future = {k: v for k, v in self.future.items() if k > stamp}
        return observation(row, stamp) if row else None

    def close(self) -> None:
        self.socket.close()
        try:
            self.stream.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.stream.terminate()
            self.stream.wait(timeout=3)
