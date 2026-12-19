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
import hashlib
import json
import os
import socket
import time
from multiprocessing import get_context
from multiprocessing import parent_process
from multiprocessing.process import BaseProcess
from pathlib import Path
from threading import Event
from threading import Thread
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
    pipe: socket.socket,
    calibration: Path | None,
    end: float,
    stress: bool,
    history: str = "",
) -> None:
    """A worker has subscriptions only. Parent never imports ROS."""
    # Leave the conductor's scheduling preference with the writer.
    # The production camera has bounded queues and its own process
    if end == float("inf") and os.nice(0) < 0:
        os.nice(-os.nice(0))
    import rclpy
    from rclpy.experimental.events_executor import EventsExecutor
    from rclpy.qos import QoSProfile
    from rclpy.qos import ReliabilityPolicy

    if end == float("inf") and history == "shared":
        from oasis_drivers.ros.station import local_camera_discovery

        local_camera_discovery()
    rclpy.init(args=[])
    node: Any = rclpy.create_node(
        (
            "train_shadow_history"
            if history
            else "train_shadow_camera" if calibration else "train_shadow_pairs"
        ),
        enable_rosout=False,
        start_parameter_services=False,
    )
    qos: Any = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

    callbacks: int = 0

    def emit(
        kind: str, stamp: int, info: dict[str, Any], entry: int, value: list[Any]
    ) -> None:
        send(
            pipe,
            {
                "kind": kind,
                "sequence": info.get("publication_sequence_number"),
                "callback": callbacks,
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

        def camera(msg: Any, meta: dict[str, Any]) -> None:
            nonlocal matched
            matched = msg.distortion_model == info["model"] and all(
                np.allclose(getattr(msg, k), info[k]) for k in ("k", "p", "d", "r")
            )

            if history:
                stamp: Any = msg.header.stamp
                emit(
                    "info",
                    stamp.sec * 10**9 + stamp.nanosec,
                    meta,
                    time.time_ns(),
                    [matched],
                )

        def frame(msg: Any, meta: dict[str, Any]) -> None:
            nonlocal last, callbacks
            callbacks += 1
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
            if history:
                native: np.ndarray = np.frombuffer(msg.data, np.uint8).reshape(
                    480, 640, 3
                )
                hit: View = detector.observe(native, native_rgb=True)
                last = stamp
                emit("history", stamp, meta, entry, [hit.rear, hit.clear])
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

        if history:
            # Half a second at 15 Hz, bounded independently of live delivery
            qos = QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT)
        if history in ("shared", "h264"):
            from importlib import import_module

            import av  # type: ignore[import-not-found]

            packet_type: Any = import_module(
                "ffmpeg_image_transport_msgs.msg"
            ).FFMPEGPacket

            decoder: Any = av.CodecContext.create("h264", "r")
            decoder.thread_count = 1

            def packet(msg: Any, meta: dict[str, Any]) -> None:
                nonlocal last, callbacks
                entry: int = time.time_ns()
                callbacks += 1
                stamp: int = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
                if stamp == last or not matched:
                    return
                last = stamp
                result: View = View(None, None)
                # This source is intra-only. Never assign a delayed, damaged
                # or reference-dependent picture the current packet's stamp
                if (
                    msg.flags & 1
                    and msg.encoding.split(";")[0] == "h264"
                    and (msg.width, msg.height) == (640, 480)
                ):
                    encoded: Any = av.Packet(msg.data)
                    encoded.pts = stamp
                    try:
                        images: list[Any] = decoder.decode(encoded)
                    except av.error.FFmpegError:
                        images = []
                        decoder.flush_buffers()
                    if len(images) == 1:
                        image: Any = images[0]
                        if (
                            image.pts == stamp
                            and image.key_frame
                            and not image.is_corrupt
                            and (image.width, image.height) == (640, 480)
                        ):
                            result = detector.observe(
                                image.to_ndarray(format="rgb24"), native_rgb=True
                            )
                emit(
                    "shared" if history == "shared" else "history",
                    stamp,
                    meta,
                    entry,
                    [result.rear, result.clear],
                )

            topic: str = BASE + "image_raw/h264"
            node.create_subscription(CameraInfo, topic + "/camera_info", camera, qos)
            node.create_subscription(packet_type, topic, packet, qos)
        else:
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
    parent: BaseProcess | None = parent_process()
    try:
        with EventsExecutor() as executor:
            executor.add_node(node)
            while time.monotonic() < end and (not parent or parent.is_alive()):
                if end == float("inf"):
                    try:
                        if not pipe.recv(1, socket.MSG_DONTWAIT):
                            break
                    except BlockingIOError:
                        pass
                executor.spin_once(timeout_sec=0.2)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def microphone(pipe: socket.socket, session: Path, seconds: int, stop: Event) -> None:
    """Native archive and optional live levels outside the writer process."""
    import numpy as np

    from oasis_drivers.cli.record_microphone import record as capture

    def monitor(stamp: int, data: bytes) -> bool:
        samples: np.ndarray = np.frombuffer(data, dtype="<i2").astype(float)
        rms: float = float(np.sqrt(np.mean(samples**2))) / 32768
        send(pipe, {"stamp": stamp, "level": rms, "done": time.monotonic()})
        return not stop.is_set()

    try:
        capture(session, seconds, monitor)
    except Exception as exc:
        send(pipe, {"error": str(exc)})


def record(pipe: socket.socket, path: Path, end: float, stress: bool) -> None:
    """Bounded IPC is lossy. Missing sequence numbers invalidate replay."""
    parent: BaseProcess | None = parent_process()
    pipe.settimeout(0.3)
    stop: Event = Event()
    mic: Thread | None = None
    with path.open("xb") as stream:
        sync: float = 0
        while time.monotonic() < end + 1:
            try:
                row: bytes = pipe.recv(65536)
            except TimeoutError:
                if parent and not parent.is_alive():
                    break
                continue
            if not row:
                break
            if row.startswith(b'{"audio_start":'):
                msg: dict[str, Any] = json.loads(row)
                if mic and mic.is_alive():
                    send(pipe, {"error": "microphone busy"})
                else:
                    stop = Event()
                    mic = Thread(
                        target=microphone,
                        args=(
                            pipe,
                            path.parent / str(int(msg["audio_start"])),
                            int(msg["seconds"]),
                            stop,
                        ),
                        daemon=True,
                    )
                    mic.start()
            elif row.startswith(b'{"audio_end":'):
                stop.set()
            stream.write(row + b"\n")
            if stress:
                # Drain bursts without a separate storage barrier per decision
                stream.flush()
                if time.monotonic() >= sync:
                    os.fsync(stream.fileno())
                    sync = time.monotonic() + WATCHDOG
        stream.flush()
        os.fsync(stream.fileno())
    stop.set()
    if mic:
        mic.join(timeout=1)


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
    history: tuple[Sample[View], ...] = tuple(
        Sample(*stamp(row), View(*row["value"]))
        for row in rows
        if row["kind"] in ("history", "shared")
    )
    if "shared" in latest:
        # Keep the single newest live observation. Every other timestamp
        # still enters scoring through the separate bounded history
        newest: Sample[View] = max(history, key=lambda f: f.source)
        frames = (newest,)
        history = tuple(f for f in history if f is not newest)
    return Inputs(now, views=frames, feed=pair, rail=rail, history=history)


def verify(path: Path) -> int:
    """Replay the passive and plant sides separately against a closed trace."""
    live: Controller = experiment()
    synthetic: Controller = experiment()
    plant: Plant = Plant()
    cycles: int = 0
    summary: dict[str, Any] = json.loads(path.with_suffix(".json").read_text())
    if summary.get("lost") or any(code != 0 for code in summary.get("exit", [])):
        raise ValueError("Recorder or worker failure")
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


def run(
    path: Path, calibration: Path, seconds: float, stress: bool, history: str = ""
) -> dict[str, Any]:
    if path.exists() or not 0 < seconds <= 3600:
        raise ValueError("Need a new trace and duration in (0,3600]")
    ctx: Any = get_context("spawn")
    incoming, worker = socket.socketpair(type=socket.SOCK_DGRAM)
    archive, camera_worker = socket.socketpair(type=socket.SOCK_DGRAM)
    archive.setblocking(False)
    writer, out = socket.socketpair(type=socket.SOCK_DGRAM)
    incoming.setblocking(False)
    start: float = time.monotonic()
    end: float = start + seconds
    processes: list[BaseProcess] = [
        ctx.Process(target=observe, args=(worker, folder, end, stress))
        for folder in (None, calibration)
    ]
    if history == "shared":
        processes.pop()
    elif stress:
        processes[1] = ctx.Process(
            target=stress_camera, args=(worker, calibration, end)
        )
    if history:
        processes.append(
            ctx.Process(
                target=observe, args=(camera_worker, calibration, end, False, history)
            )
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
            "history_age",
            "history_queue",
            "history_processing",
            "info_age",
            "info_queue",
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
        # A congested evidence stream cannot fill the feedback socket.
        # Drain feedback first and keep a single finite budget per tick
        for channel in (incoming, archive):
            for _ in range(BATCH - len(rows)):
                try:
                    row: dict[str, Any] = json.loads(channel.recv(4096))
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
        # Preserve the per-cycle split. Aggregated maxima cannot identify
        # whether a particular miss came from wakeup, work or waiting
        through_cpu: float = time.thread_time() - cpu
        sent_ok: bool = send(
            out,
            {
                "seq": count,
                "wall": wall,
                "now": now,
                "inputs": rows,
                "passive": passive.pwm,
                "study": {
                    "needed": synthetic.progress.needed,
                    "since": synthetic.progress.since,
                    "nominal_mm": synthetic.progress.nominal_mm,
                    "focused": synthetic.progress.focus,
                    "reliable": synthetic.passages.reliable,
                    "rejected": dict(synthetic.passages.rejected),
                    "lost": dict(synthetic.passages.lost),
                    "scored": synthetic.study.scored,
                    "excluded": dict(synthetic.study.exclusions),
                },
                "view_quality": live.motion.timeline.quality,
                "feed_quality": live.motion.feed.quality,
                "rest": live.motion.pose.resting(now),
                "simulated": test.pwm,
                "phase": test.phase,
                "simulated_output": plant.count,
                "reason": test.reason,
                "gap": gap,
                "dispatch": age,
                "through_cpu": through_cpu,
                "wake_late": begin - deadline,
                "input_elapsed": now + start - begin,
                "missed_dispatch": age >= DISPATCH,
            },
        )
        lost += int(not sent_ok)
        count += 1
        for r in rows:
            k = r["kind"]
            if k == "shared":
                k = "history"
            timings[k + "_age"].append((wall - r["source"]) / 1e6)
            timings[k + "_queue"].append((r["entry"] - r["receipt"]) / 1e6)
            if k == "info":
                continue
            if k == "history":
                timings["history_processing"].append((r["done"] - r["entry"]) / 1e6)
            elif k == "rail":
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
        process.join(timeout=15)
        if process.is_alive():
            process.terminate()
            process.join()
    return {
        "cycles": count,
        "lost": lost,
        "exit": [p.exitcode for p in processes],
        "voltages": len(timings["rail_v"]),
        "pairs": len(timings["feed_age"]),
        "history_frames": len(timings["history_age"]),
        "images": len(timings["view_age"]),
        "poses": len(timings["rear_mm"]),
        "min_margin_ms": min(timings["renewal"]),
        "stress": stress,
        "reordered": synthetic.motion.timeline.reordered,
        "quantiles_ms_or_named_units": {k: distribution(v) for k, v in timings.items()},
    }


def seal(path: Path, summary: dict[str, Any]) -> None:
    """Persist a closed passive trace. Any incomplete file fails verification."""
    with path.open("rb") as stream:
        os.fsync(stream.fileno())
        summary["sha256"] = hashlib.file_digest(stream, "sha256").hexdigest()
    with path.with_suffix(".json").open("x") as target:
        json.dump(summary, target, allow_nan=False)
        target.flush()
        os.fsync(target.fileno())
    directory: int = os.open(path.parent, os.O_RDONLY)
    try:
        os.fsync(directory)
    finally:
        os.close(directory)


def previous(path: Path) -> str:
    """Recover evidence only. Never restore a command or ownership."""
    summary: dict[str, Any] = json.loads(path.with_suffix(".json").read_text())
    with path.open("rb") as stream:
        digest: str = hashlib.file_digest(stream, "sha256").hexdigest()
    if digest != summary.get("sha256"):
        raise ValueError("Unsealed or damaged trace")
    verify(path)
    return digest


if __name__ == "__main__":
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path)
    parser.add_argument("calibration", type=Path, nargs="?")
    parser.add_argument("--verify", action="store_true")
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--stress", action="store_true")
    parser.add_argument("--history", choices=("raw", "h264", "shared"), default="")
    parser.add_argument("--seal", action="store_true")
    parser.add_argument("--previous", type=Path)
    args: argparse.Namespace = parser.parse_args()
    if args.verify:
        print(verify(args.path))
        raise SystemExit
    if not args.calibration:
        parser.error("Supply a calibration directory")
    if args.previous and not args.seal:
        parser.error("Use --seal for a continued recording")
    if args.seal and (
        args.path.suffix != ".jsonl" or args.path.with_suffix(".json").exists()
    ):
        parser.error("Need a new .jsonl segment and summary")
    prior: str | None = previous(args.previous) if args.previous else None
    result: dict[str, Any] = run(
        args.path, args.calibration, args.seconds, args.stress, args.history
    )
    if args.seal:
        result["previous"] = prior
        seal(args.path, result)
        previous(args.path)
    print(json.dumps(result, indent=2))
