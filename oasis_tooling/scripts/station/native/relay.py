# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Inert local shadow and an independent, best-effort compact ROS relay."""

from __future__ import annotations

import json
import math
import selectors
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path
from typing import Any


PACKET = struct.Struct("<32q8d4i72s13q")
TOPIC = "/station/optical/contact"
REASONS = ("missing", "grid", "ambiguous", "observed", "unsupported", "format")
CALIBRATION = "1b3de3274a7213a18c7c600af73e1a53e9ffd1eff0831cc140261bdb16f73512"


def message(data: bytes, revision: str) -> dict[str, Any]:
    row = PACKET.unpack(data)
    reason = REASONS[row[40]]
    if row[0] != 1 or row[44].rstrip(b"\0").decode() != CALIBRATION:
        raise ValueError("Unexpected Station observation")
    valid = reason in ("observed", "unsupported")
    if valid and not all(math.isfinite(x) for x in row[32:36]):
        raise ValueError("Non-finite contact")
    return {
        "schema": "oasis.station.optical/1",
        "camera": "station",
        "generation": row[1],
        "calibration": CALIBRATION,
        "exposure_ns": row[4],
        "sensor_ns": row[3],
        "sequence": row[2],
        "revision": 1,
        "parent": None,
        "source": "native",
        "epoch": "shadow",
        "done_ns": row[48],
        "done_mono_ns": row[47],
        "available_mono_ns": row[6],
        "start_mono_ns": row[46],
        "ready_mono_ns": row[7],
        "notice_mono_ns": row[45],
        "aperture_ns": row[8] * 1000,
        "row_ns": None,
        "timing_sd_ns": None,
        "variance_m2": None,
        "shared_m": None,
        "placement_m": row[39],
        "received_ns": None,
        "status": reason,
        "s_m": row[35] if valid else None,
        "support": reason == "observed",
        "u_px": row[32] if valid else None,
        "v_px": row[33] if valid else None,
        "candidates": row[41],
        "stripes": row[42],
        "ordinal": row[31],
        "dropped": row[24],
        "failed": row[25],
        "detector": revision,
        "continuous": bool(row[53]),
        "grid_median_px": row[36],
        "grid_max_px": row[37],
        "grid_contrast": row[38],
        "submitted_mono_ns": row[50],
        "supervisor_send_error": row[51],
    }


def main() -> None:
    import rclpy
    from rclpy.qos import QoSProfile
    from rclpy.qos import ReliabilityPolicy
    from std_msgs.msg import String

    binary = Path(sys.argv[1]).resolve()
    source = sys.argv[2]
    output = Path(sys.argv[3])
    duration, offset, capture = map(int, sys.argv[4:7])
    if duration <= 0 or not 0 <= offset <= offset + capture <= duration:
        raise ValueError("Invalid recording interval")
    revision = (binary.parent / "REVISION").read_text().strip()
    output.mkdir(mode=0o700)
    kind = socket.SOCK_SEQPACKET if sys.platform == "linux" else socket.SOCK_STREAM
    monitor, control = socket.socketpair(type=kind)
    cancel, stop = socket.socketpair(type=kind)
    direct, optical = socket.socketpair(type=kind)
    listener, telemetry = socket.socketpair(type=socket.SOCK_DGRAM)
    with rclpy.init(), selectors.DefaultSelector() as sel, (
        output / "delivery.jsonl"
    ).open("x") as log:
        node = rclpy.create_node("station_optical_shadow")
        qos = QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT)
        pub = node.create_publisher(String, TOPIC, qos)
        fds = [f.fileno() for f in (control, stop, optical)]
        supervisor = subprocess.Popen(
            [str(binary / "station-shadow"), *map(str, fds)], pass_fds=fds
        )
        control.close()
        stop.close()
        optical.close()
        fds = [direct.fileno(), telemetry.fileno()]
        worker = subprocess.Popen(
            [
                str(binary / "station-optical"),
                source,
                *map(str, fds),
                str(duration),
                str(offset),
                str(capture),
                str(output / "events.bin"),
                str(output / "raw.i420"),
            ],
            pass_fds=fds,
        )
        direct.close()
        telemetry.close()
        sel.register(monitor, selectors.EVENT_READ)
        sel.register(listener, selectors.EVENT_READ)
        try:
            deadline = time.monotonic() + duration + 10
            while time.monotonic() < deadline:
                ready = sel.select(0.1)
                if (
                    not ready
                    and worker.poll() is not None
                    and supervisor.poll() is not None
                ):
                    break
                for key, _ in ready:
                    channel = key.fileobj
                    b = channel.recv(96 if channel is monitor else 513)
                    now = time.time_ns()
                    if not b:
                        sel.unregister(channel)
                    elif channel is monitor:
                        print(
                            json.dumps(
                                {"reply": struct.unpack("<12q", b), "logged_ns": now}
                            ),
                            file=log,
                        )
                    else:
                        row = message(b, revision)
                        row.update(relay_ns=now, publication_ns=time.time_ns())
                        encoded = json.dumps(
                            row, separators=(",", ":"), allow_nan=False
                        )
                        pub.publish(String(data=encoded))
                        print(encoded, file=log)
            if worker.wait(timeout=2) or supervisor.wait(timeout=2) != 12:
                raise RuntimeError(
                    "Check missing observations, supervisor terminal and archive"
                )
        finally:
            cancel.close()
            for child in (worker, supervisor):
                if child.poll() is None:
                    child.terminate()
                    child.wait(timeout=4)
            node.destroy_node()


if __name__ == "__main__":
    main()
