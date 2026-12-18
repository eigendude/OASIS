################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Station-only passive measurements alongside a disconnected timing plant."""

from __future__ import annotations

import argparse
import json
import os
import socket
import time
from multiprocessing import get_context
from multiprocessing.process import BaseProcess
from pathlib import Path
from typing import Any

from oasis_control.measurement.electrical import Meter
from oasis_control.measurement.electrical import Pair
from oasis_control.train.control import DISPATCH
from oasis_control.train.control import PERIOD
from oasis_control.train.control import WATCHDOG
from oasis_control.train.control import Controller
from oasis_control.train.control import Decision
from oasis_control.train.control import Inputs
from oasis_control.train.delays import Delivery
from oasis_control.train.estimate import BATCH
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Rail
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View
from oasis_control.train.simulate import Plant
from oasis_control.train.simulate import experiment


BASE: str = "/oasis/station/"


def send(pipe: socket.socket, row: dict[str, Any]) -> bool:
    try:
        pipe.send(json.dumps(row, allow_nan=False).encode(), socket.MSG_DONTWAIT)
        return True
    except OSError:
        return False


def observe(
    pipe: socket.socket, calibration: Path | None, end: float, stress: bool
) -> None:
    """A worker has subscriptions only. Parent never imports ROS."""
    import rclpy
    from rclpy.qos import QoSProfile
    from rclpy.qos import ReliabilityPolicy

    rclpy.init()
    node: Any = rclpy.create_node(
        "train_shadow_camera" if calibration else "train_shadow_pairs",
        enable_rosout=False,
        start_parameter_services=False,
    )
    qos: Any = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

    def emit(
        kind: str, stamp: int, info: dict[str, Any], entry: int, value: list[Any]
    ) -> None:
        send(
            pipe,
            {
                "kind": kind,
                "source": stamp,
                "publish": info["source_timestamp"],
                "receipt": info["received_timestamp"] or entry,
                "entry": entry,
                "done": time.time_ns(),
                "value": value,
            },
        )

    if calibration:
        import cv2
        import numpy as np
        from sensor_msgs.msg import CameraInfo
        from sensor_msgs.msg import Image

        from oasis_control.train.camera import Camera

        cv2.setNumThreads(1)
        detector: Camera = Camera(calibration)
        info: dict[str, Any] = detector.info
        last: int = 0
        matched: bool = False

        def camera(msg: Any) -> None:
            nonlocal matched
            matched = msg.distortion_model == info["model"] and all(
                np.allclose(getattr(msg, k), info[k]) for k in ("k", "p", "d", "r")
            )

        def frame(msg: Any, meta: dict[str, Any]) -> None:
            nonlocal last
            entry: int = time.time_ns()
            stamp: int = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if not matched or (msg.width, msg.height, msg.encoding, msg.step) != (
                640,
                480,
                "rgb8",
                1920,
            ):
                return
            if stamp == last:
                return
            # Stress delayed processing and DDS latest-only replacement
            if stress and int(time.monotonic()) % 5 == 0:
                time.sleep(0.25)
            bgr: np.ndarray = cv2.cvtColor(
                np.frombuffer(msg.data, np.uint8).reshape(480, 640, 3),
                cv2.COLOR_RGB2BGR,
            )
            last = stamp
            result: View = detector.observe(bgr)
            emit("view", stamp, meta, entry, [result.rear, result.clear])

        node.create_subscription(CameraInfo, BASE + "camera_info", camera, qos)
        node.create_subscription(Image, BASE + "image_raw", frame, qos)
    else:
        from math import isfinite

        from std_msgs.msg import Float32

        from oasis_msgs.msg import PowerMeter

        def voltage(msg: Any, meta: dict[str, Any]) -> None:
            # No ADC timestamp or D5 acknowledgment in this message
            if isfinite(msg.data):
                emit(
                    "rail",
                    meta["source_timestamp"],
                    meta,
                    time.time_ns(),
                    [None, msg.data],
                )

        node.create_subscription(Float32, BASE + "traction_voltage", voltage, qos)

        meters: dict[str, Meter] = {}

        def meter(msg: Any, meta: dict[str, Any]) -> None:
            entry: int = time.time_ns()
            stamp: Any = msg.header.stamp
            try:
                m: Meter = Meter.parse(
                    {
                        "header": {
                            "stamp": {"sec": stamp.sec, "nanosec": stamp.nanosec}
                        },
                        "current": msg.current,
                        "voltage": msg.voltage,
                        "power": msg.power,
                        "overcurrent": msg.overcurrent,
                        "status": msg.status,
                    }
                )
            except ValueError:
                return
            meters[msg.header.frame_id] = m
            a: Meter | None = meters.get("power_meter_0")
            b: Meter | None = meters.get("power_meter_1")
            if a and b and a.stamp_ns == b.stamp_ns:
                pair: Pair = Pair(a, b)
                emit(
                    "feed",
                    m.stamp_ns,
                    meta,
                    entry,
                    [
                        pair.station.rms_a,
                        pair.far.rms_a,
                        a.overcurrent or b.overcurrent,
                    ],
                )
                meters.clear()

        for n in range(2):
            node.create_subscription(
                PowerMeter, BASE + "power/power_meter_" + str(n), meter, qos
            )
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def record(pipe: socket.socket, path: Path, end: float, stress: bool) -> None:
    """Bounded IPC is lossy. Missing sequence numbers invalidate replay."""
    pipe.settimeout(0.3)
    with path.open("xb") as stream:
        while time.monotonic() < end + 1:
            try:
                row: bytes = pipe.recv(65536)
            except TimeoutError:
                continue
            if not row:
                break
            stream.write(row + b"\n")
            if stress:
                stream.flush()
                os.fsync(stream.fileno())


def distribution(values: list[float]) -> list[float]:
    ordered: list[float] = sorted(values)
    return (
        [round(ordered[round(q * (len(values) - 1))], 4) for q in (0.5, 0.95, 0.99, 1)]
        if values
        else []
    )


def stress_camera(pipe: socket.socket, calibration: Path, end: float) -> None:
    """Restart a slow camera worker once, away from the control process."""
    for until in ((time.monotonic() + end) / 2, end):
        child: BaseProcess = get_context("spawn").Process(
            target=observe, args=(pipe, calibration, until, True)
        )
        child.start()
        child.join()
        if child.exitcode:
            raise RuntimeError("Camera test failed")


def passive_inputs(now: float, wall: int, rows: list[dict[str, Any]]) -> Inputs:
    """Project local wall stamps into the monotonic decision timeline."""

    latest: dict[str, dict[str, Any]] = {}
    for row in rows:
        k: str = row["kind"]
        if k not in latest or latest[k]["source"] < row["source"]:
            latest[k] = row

    def stamp(r: dict[str, Any]) -> tuple[float, float, float]:
        return (
            now + (r["source"] - wall) / 1e9,
            now + (r["receipt"] - wall) / 1e9,
            now + (r["done"] - wall) / 1e9,
        )

    b: dict[str, Any] | None = latest.get("feed")
    frames: tuple[Sample[View], ...] = tuple(
        Sample(*stamp(row), View(*row["value"]))
        for row in rows
        if row["kind"] == "view"
    )
    pair: Sample[Feed] | None = Sample(*stamp(b), Feed(*b["value"])) if b else None
    v: dict[str, Any] | None = latest.get("rail")
    rail: Sample[Rail] | None = Sample(*stamp(v), Rail(*v["value"])) if v else None
    # No endpoint, authority, count or clearance on the live side
    return Inputs(now, views=frames, feed=pair, rail=rail)


def verify(path: Path) -> int:
    """Replay the passive and plant sides separately against a closed trace."""
    live: Controller = experiment()
    synthetic: Controller = experiment()
    plant: Plant = Plant()
    cycles: int = 0
    summary: dict[str, Any] = json.loads(path.with_suffix(".json").read_text())
    expected: int = summary["cycles"]
    queue: Delivery = Delivery("variable" if summary.get("stress") else "0")
    with path.open() as stream:
        for line in stream:
            row: dict[str, Any] = json.loads(line)
            now: float = row["now"]
            d: Decision = live.tick(passive_inputs(now, row["wall"], row["inputs"]))
            test: Decision = synthetic.tick(
                queue.deliver(plant.advance(now), synthetic.motion.phase)
            )
            if row["gap"] >= WATCHDOG:
                raise ValueError("Trace exceeded continuity budget")
            plant.write(now, test.pwm if row["dispatch"] < DISPATCH else 0)
            if (
                row["seq"] != cycles
                or row["passive"]
                or d.pwm
                or row["simulated"] != test.pwm
                or row["simulated_output"] != plant.count
                or row["phase"] != test.phase
                or row["reason"] != test.reason
                or row["rest"] != live.motion.pose.resting(now)
                or row["view_quality"] != live.motion.timeline.quality
                or row["feed_quality"] != live.motion.feed.quality
            ):
                raise ValueError(f"Trace mismatch at cycle {cycles}")
            cycles += 1
    if not cycles or cycles != expected:
        raise ValueError("Incomplete trace")
    return cycles


def run(path: Path, calibration: Path, seconds: float, stress: bool) -> dict[str, Any]:
    if path.exists() or not 0 < seconds <= 3600:
        raise ValueError("Need a new trace and duration in (0,3600]")
    ctx: Any = get_context("spawn")
    incoming, worker = socket.socketpair(type=socket.SOCK_DGRAM)
    writer, out = socket.socketpair(type=socket.SOCK_DGRAM)
    incoming.setblocking(False)
    start: float = time.monotonic()
    end: float = start + seconds
    processes: list[BaseProcess] = [
        ctx.Process(target=observe, args=(worker, folder, end, stress))
        for folder in (None, calibration)
    ]
    if stress:
        processes[1] = ctx.Process(
            target=stress_camera, args=(worker, calibration, end)
        )
    processes.append(ctx.Process(target=record, args=(writer, path, end, stress)))
    for process in processes:
        process.start()
    live: Controller = experiment()
    synthetic: Controller = experiment()
    plant: Plant = Plant()
    queue: Delivery = Delivery("variable" if stress else "0")
    deadline: float = time.monotonic()
    previous: float = deadline
    count: int = 0
    lost: int = 0
    timings: dict[str, list[float]] = {
        k: []
        for k in (
            "period",
            "late",
            "work",
            "off_cpu",
            "dispatch",
            "renewal",
            "rail_age",
            "rail_queue",
            "rail_v",
            "feed_age",
            "view_age",
            "feed_queue",
            "view_queue",
            "view_processing",
            "rear_mm",
            "station_ma",
            "far_ma",
        )
    }
    while time.monotonic() < end:
        time.sleep(max(0, deadline - time.monotonic()))
        begin: float = time.monotonic()
        cpu: float = time.thread_time()
        rows: list[dict[str, Any]] = []
        for _ in range(BATCH):
            try:
                row: dict[str, Any] = json.loads(incoming.recv(4096))
            except BlockingIOError:
                break
            rows.append(row)
        wall: int = time.time_ns()
        now: float = time.monotonic() - start

        passive: Decision = live.tick(passive_inputs(now, wall, rows))
        if passive.pwm:
            raise RuntimeError("Nonzero passive proposal")
        test: Decision = synthetic.tick(
            queue.deliver(plant.advance(now), synthetic.motion.phase)
        )
        sent: float = time.monotonic()
        age: float = sent - begin
        gap: float = sent - previous
        plant.write(sent - start, test.pwm if age < DISPATCH else 0)
        previous = sent
        sent_ok: bool = send(
            out,
            {
                "seq": count,
                "wall": wall,
                "now": now,
                "inputs": rows,
                "passive": passive.pwm,
                "view_quality": live.motion.timeline.quality,
                "feed_quality": live.motion.feed.quality,
                "rest": live.motion.pose.resting(now),
                "simulated": test.pwm,
                "phase": test.phase,
                "simulated_output": plant.count,
                "reason": test.reason,
                "gap": gap,
                "dispatch": age,
            },
        )
        lost += int(not sent_ok)
        count += 1
        for r in rows:
            k = r["kind"]
            timings[k + "_age"].append((wall - r["source"]) / 1e6)
            timings[k + "_queue"].append((r["entry"] - r["receipt"]) / 1e6)
            if k == "rail":
                timings["rail_v"].append(r["value"][1])
            elif k == "view":
                timings["view_processing"].append((r["done"] - r["entry"]) / 1e6)
                if r["value"][0] is not None:
                    timings["rear_mm"].append(r["value"][0])
            else:
                timings["station_ma"].append(1000 * r["value"][0])
                timings["far_ma"].append(1000 * r["value"][1])
        work: float = time.monotonic() - begin
        for k, seconds_spent in zip(
            ("period", "late", "work", "off_cpu", "dispatch", "renewal"),
            (
                gap,
                begin - deadline,
                work,
                max(0, work - time.thread_time() + cpu),
                age,
                WATCHDOG - gap,
            ),
            strict=True,
        ):
            timings[k].append(seconds_spent * 1000)
        # Skip missed periods. Never replay a backlog of commands
        deadline += PERIOD * max(1, int((time.monotonic() - deadline) / PERIOD) + 1)
    for process in processes:
        process.join(timeout=5)
        if process.is_alive():
            process.terminate()
            process.join()
    return {
        "cycles": count,
        "lost": lost,
        "exit": [p.exitcode for p in processes],
        "voltages": len(timings["rail_v"]),
        "pairs": len(timings["feed_age"]),
        "images": len(timings["view_age"]),
        "poses": len(timings["rear_mm"]),
        "min_margin_ms": min(timings["renewal"]),
        "stress": stress,
        "reordered": synthetic.motion.timeline.reordered,
        "quantiles_ms_or_named_units": {k: distribution(v) for k, v in timings.items()},
    }


if __name__ == "__main__":
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path)
    parser.add_argument("calibration", type=Path, nargs="?")
    parser.add_argument("--verify", action="store_true")
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--stress", action="store_true")
    args: argparse.Namespace = parser.parse_args()
    if args.verify:
        print(verify(args.path))
        raise SystemExit
    if not args.calibration:
        parser.error("Supply a calibration directory")
    print(
        json.dumps(
            run(args.path, args.calibration, args.seconds, args.stress), indent=2
        )
    )
