# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Relay for a private, unidirectional native observer. No drive endpoint."""
from __future__ import annotations

import json
import os
import selectors
import socket
import struct
import subprocess
import sys
import time
from contextlib import ExitStack
from pathlib import Path

from relay import TOPIC
from relay import message


def main() -> None:
    import rclpy
    from rclpy.qos import QoSProfile
    from rclpy.qos import ReliabilityPolicy
    from std_msgs.msg import String

    binary = Path(__file__).resolve().parent
    revision = (binary.parent / "REVISION").read_text().strip()
    parent = socket.socket(fileno=int(sys.argv[1]))
    # Optional first-run qualification trace. Bound both size and lifetime.
    capture = os.getenv("OASIS_STATION_CAPTURE_ONCE")
    path = Path(capture) if capture else None
    if path:
        try:
            path.mkdir(mode=0o700)
        except FileExistsError:
            path = None
    with rclpy.init(), ExitStack() as cleanup:
        node = rclpy.create_node(
            "station_optical_native",
            enable_rosout=False,
            start_parameter_services=False,
        )
        cleanup.callback(node.destroy_node)
        qos = QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT)
        pub = node.create_publisher(String, TOPIC, qos)
        log = cleanup.enter_context(
            open(path / "delivery.jsonl" if path else os.devnull, "w")
        )
        count = 0
        while rclpy.ok():
            rings = list(Path("/run/oasis-station-planes").glob("frames-*"))
            if len(rings) != 1:
                if not parent_open(parent):
                    return
                time.sleep(0.25)
                continue
            with ExitStack() as run:

                def pair(
                    kind: int = socket.SOCK_SEQPACKET,
                ) -> tuple[socket.socket, socket.socket]:
                    a, b = socket.socketpair(type=kind)
                    return run.enter_context(a), run.enter_context(b)

                monitor, control = pair()
                cancel, stop = pair()
                direct, optical = pair()
                listener, telemetry = pair(socket.SOCK_DGRAM)
                fds = [s.fileno() for s in (control, stop, optical)]
                local = dict(
                    os.environ,
                    ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
                    ROS_STATIC_PEERS="",
                )
                supervisor = subprocess.Popen(
                    [
                        str(binary / "station-electrical"),
                        *map(str, fds),
                        str(path / "intake") if path else "-",
                        "--monitor",
                    ],
                    pass_fds=fds,
                    env=local,
                )
                run.callback(reap, supervisor)
                control.close()
                stop.close()
                optical.close()
                fds = [s.fileno() for s in (direct, telemetry, parent)]
                worker = subprocess.Popen(
                    [
                        str(binary / "station-optical"),
                        str(rings[0]),
                        str(fds[0]),
                        str(fds[1]),
                        "315360000",
                        "0",
                        "0",
                        str(path / "events.bin") if path else os.devnull,
                        os.devnull,
                        str(fds[2]),
                    ],
                    pass_fds=fds,
                )
                run.callback(reap, worker)
                direct.close()
                telemetry.close()
                path = None
                sel = run.enter_context(selectors.DefaultSelector())
                for channel in (monitor, listener, parent):
                    sel.register(channel, selectors.EVENT_READ)
                due = time.monotonic_ns()
                ident = 0
                while (
                    worker.poll() is None and supervisor.poll() is None and rclpy.ok()
                ):
                    now = time.monotonic_ns()
                    if now >= due:
                        ident += 1
                        event = struct.pack("<16q", 1, 8, ident, now, *([0] * 11), 1)
                        try:
                            monitor.sendall(event, socket.MSG_DONTWAIT)
                        except OSError:
                            break
                        due = now + 33000000
                    for key, _ in sel.select(
                        max(0, (due - time.monotonic_ns()) * 1e-9)
                    ):
                        if key.fileobj is parent:
                            return
                        if key.fileobj is monitor:
                            reply = monitor.recv(97)
                            if not reply:
                                break
                            row = {
                                "reply": struct.unpack("<12q", reply),
                                "logged_ns": time.time_ns(),
                            }
                            if capture and count < 90000:
                                print(json.dumps(row), file=log)
                                count += 1
                        else:
                            data = listener.recv(513)
                            stamp = time.time_ns()
                            row = message(data, revision)
                            row.update(relay_ns=stamp, publication_ns=time.time_ns())
                            encoded = json.dumps(
                                row, separators=(",", ":"), allow_nan=False
                            )
                            pub.publish(String(data=encoded))
                            if capture and count < 90000:
                                print(encoded, file=log)
                                count += 1
                    if now // 1000000000 != time.monotonic_ns() // 1000000000:
                        log.flush()
                print(
                    "Station read-only stream ended",
                    worker.poll(),
                    supervisor.poll(),
                    flush=True,
                )
            if not parent_open(parent):
                return
            time.sleep(0.5)


def parent_open(parent: socket.socket) -> bool:
    try:
        parent.recv(1, socket.MSG_PEEK | socket.MSG_DONTWAIT)
    except BlockingIOError:
        return True
    return False


def reap(child: subprocess.Popen[bytes]) -> None:
    try:
        child.wait(timeout=0.25)
    except subprocess.TimeoutExpired:
        child.terminate()
        try:
            child.wait(timeout=2)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()


if __name__ == "__main__":
    main()
