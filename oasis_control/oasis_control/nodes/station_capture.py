################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Local, passive Station optical observer and bounded trace sink."""

from __future__ import annotations

import json
import os
import select
import socket
import time
from multiprocessing import parent_process
from multiprocessing.process import BaseProcess
from pathlib import Path
from threading import Event
from threading import Thread
from typing import Any

from oasis_control.train import contact
from oasis_control.train import stripe
from oasis_control.train.observations import View
from oasis_control.train.scheduling import bind
from oasis_control.train.station_grade import SURVEY
from oasis_drivers.hardware.station_camera import BINNED_FRAME

LEASE: float = 0.25
BASE: str = "/oasis/station/"


def send(pipe: socket.socket, row: dict[str, Any]) -> bool:
    try:
        pipe.send(json.dumps(row, allow_nan=False).encode(), socket.MSG_DONTWAIT)
        return True
    except OSError as exc:
        # Latest-only admission ends before detection. Losing even a
        # negative result here could allow the next fix to hide a loss.
        if row.get("kind") == "shared":
            raise BufferError("Station camera result queue unavailable") from exc
        return False


# The installed partial-board calibration predates the bridge. The passive
# full-board refit exceeds SideView.registered bounds. Keep this historical
# pairing until a new calibration has independent endpoint verification.
PANEL_SURVEY: str = "bb1c92f5d2411e35483aaaef3dfbe7ede386767ee49f06edb1416b1c3c04a326"


def paired_frame(frame: str, info: dict[str, Any]) -> bool:
    """Never let equal coefficients alone authorize another sensor mode."""
    expected: str | None = info.get("frame_id")
    if BINNED_FRAME in (frame, expected):
        return frame == expected
    return True


# Both readouts use the same optical frame and verified raw pixel mapping.
# Preserve the separate rectified projection and asset identity of 2L.12.
BINNED_CALIBRATION: str = stripe.BINNED
BINNED_PROJECTION: tuple[float, ...] = (
    454.5288844579618,
    0.0,
    309.58803036841607,
    0.0,
    0.0,
    460.81828080237585,
    202.63620379798633,
    0.0,
    0.0,
    0.0,
    1.0,
    0.0,
)


def camera_model(
    frame: str,
    info: dict[str, Any],
    registration: str | None,
    projection: tuple[float, ...],
) -> dict[str, Any]:
    """Match the surveyed readout before the exact K, D, R and P checks."""
    if (
        frame == "camera"
        and registration
        == "1b3de3274a7213a18c7c600af73e1a53e9ffd1eff0831cc140261bdb16f73512"
        and projection == BINNED_PROJECTION
        and info.get("frame") == frame
    ):
        return dict(info, p=projection, camera_calibration=BINNED_CALIBRATION)
    return info


def registered_value(value: list[Any], survey: str) -> tuple[list[Any], dict[str, Any]]:
    """Preserve legacy stripe and raw exit measurements outside the live fit."""
    valid: bool = survey == PANEL_SURVEY
    diagnostic: dict[str, Any] = {
        "registration_valid": valid,
        "panel_survey": PANEL_SURVEY,
        "track_survey": survey,
    }
    if valid:
        return value, diagnostic
    rear, clear, column = value
    diagnostic.update(
        legacy_rear_m=None if rear is None else rear / 1000, legacy_exit_px=column
    )
    # Occupancy is a separate checkerboard observation. A covered print
    # without a registered position must never become an empty image.
    return [None, clear, None], diagnostic


def native_value(measured: dict[str, Any]) -> list[Any]:
    """Only a positive contact establishes occupancy. Grid failure is unknown."""
    return [None, False if measured["status"] == "observed" else None, None]


def observe(
    pipe: socket.socket, calibration: Path, allowed: set[int] | None = None
) -> None:
    """Decode only complete self-contained pictures outside the writer."""
    from oasis_drivers.ros.discovery import use_local_discovery
    from oasis_drivers.telemetrix.motor_window import writer_id

    # Stay below the writer, bridge and meter, ahead of background builds.
    if allowed:
        bind(allowed, observer=True)
    priority: int = os.nice(0)
    if priority < -4:
        os.nice(-4 - priority)
    from oasis_control.nodes.station_direct import Direct

    script: str | None = os.environ.get("OASIS_STATION_STREAM")
    direct: Direct | None = Direct(Path(script)) if script else None
    use_local_discovery()
    import rclpy
    from rclpy.experimental.events_executor import EventsExecutor
    from rclpy.qos import QoSProfile
    from rclpy.qos import ReliabilityPolicy

    rclpy.init(args=[])
    node: Any = rclpy.create_node(
        "station_optical", enable_rosout=False, start_parameter_services=False
    )
    # Only this intra-only control view can discard obsolete frames.
    # Preserve the source stamp and sequence for gap and freshness checks.
    # The independent native recorder still needs every exposure.
    qos: Any = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    callbacks: int = 0
    last_sent: tuple[int, int] | None = None
    packet_cpu: int = 0

    def emit(
        kind: str,
        stamp: int,
        info: dict[str, Any],
        entry: int,
        value: list[Any],
        measured: dict[str, Any] | None = None,
        stages: dict[str, int] | None = None,
    ) -> None:
        nonlocal last_sent
        # Fit in the observer process. A slow numerical library must never
        # run on the serialized DualSense and command executor
        fit: dict[str, Any] | None = None
        if kind == "shared":
            value, registration = registered_value(value, SURVEY)
            rear: float | None = value[0]
            fit = optical.observe(
                stamp, rear / 1000 if rear is not None else None, time.time_ns()
            )
            fit.update(registration)
            if panel is not None:
                sample: dict[str, Any] = (
                    measured
                    if measured is not None
                    else {"s_m": None, "status": "invalid"}
                )
                trend: dict[str, Any] = physical.observe(
                    stamp, sample["s_m"], time.time_ns()
                )
                fit["contact"] = contact.measurement(sample, stamp, trend)
                fit["stripe"] = stripe.measurement(
                    fit["contact"],
                    info.get("publication_sequence_number", 0),
                    writer_id(info.get("publisher_gid")).hex(),
                )
        if kind == "shared":
            stages = dict(stages or {}, cpu_ns=time.thread_time_ns() - packet_cpu)
        send(
            pipe,
            {
                "kind": kind,
                "gid": writer_id(info.get("publisher_gid")).hex(),
                "counts": counts,
                "sequence": info.get("publication_sequence_number"),
                "callback": callbacks,
                "source": stamp,
                "publish": info["source_timestamp"],
                "receipt": info["received_timestamp"] or entry,
                "entry": entry,
                **(stages or {}),
                "done": time.time_ns(),
                "done_mono_ns": time.monotonic_ns(),
                "value": value,
                "fit": fit,
                "previous_sent": last_sent,
            },
        )

        # The following datagram can bound completion of this send.
        # Never treat processing completion as evidence of socket delivery
        if kind == "shared":
            last_sent = (stamp, time.time_ns())

    import cv2
    import numpy as np
    from sensor_msgs.msg import CameraInfo

    from oasis_control.measurement.optical import Optical
    from oasis_control.measurement.panel import Panel
    from oasis_control.train.camera import Camera

    cv2.setNumThreads(1)
    pinned: bool = contact.paired(
        SURVEY, (calibration / "intrinsics.json").read_bytes()
    )
    registered: bool = "print_in_T0_mm" in contact.SPEC
    if registered:
        from oasis_control.train.station_grade import XYZ

        if contact.SPEC["track_y_mm"] != XYZ[1][1] * 1000:
            raise ValueError("Station track offset mismatch")
    if registered and not pinned:
        raise ValueError("Mismatched Station installation")
    detector: Camera = (
        Camera(calibration, registration=contact.SPEC)
        if registered
        else Camera(calibration)
    )
    optical: Optical = Optical()
    physical: Optical = Optical()
    panel: Panel | None = Panel(contact.SPEC) if pinned else None
    info: dict[str, Any] = detector.info
    frame: str | None = None
    last: int = 0
    matched: bool = False
    counts: tuple[int, int] = (0, 0)

    previous: tuple[Any, ...] | None = None

    def camera(msg: Any, meta: dict[str, Any]) -> None:
        nonlocal matched, previous, counts, frame, info
        entry: int = time.time_ns()
        # Recheck every message byte-for-byte. Only repeat the floating
        # point calibration comparison if any coefficient changes
        fields: tuple[str, ...] = ("k", "p", "d", "r")
        current: tuple[Any, ...] = (
            msg.header.frame_id,
            msg.distortion_model,
            msg.width,
            msg.height,
            msg.binning_x,
            msg.binning_y,
            msg.roi.x_offset,
            msg.roi.y_offset,
            msg.roi.width,
            msg.roi.height,
            *(tuple(getattr(msg, k)) for k in fields),
        )
        if current != previous:
            frame = msg.header.frame_id
            info = camera_model(
                msg.header.frame_id,
                detector.info,
                contact.DIGEST if panel is not None else None,
                tuple(msg.p),
            )
            matched = (
                paired_frame(msg.header.frame_id, info)
                and msg.distortion_model == info["model"]
                and all(
                    len(getattr(msg, k)) == len(info[k])
                    and np.allclose(getattr(msg, k), info[k])
                    for k in fields
                )
            )
            if panel is not None:
                matched = bool(
                    matched
                    and (msg.width, msg.height) == (640, 480)
                    and max(msg.binning_x, msg.binning_y) <= 1
                    and not (msg.roi.x_offset or msg.roi.y_offset)
                    and (msg.roi.width, msg.roi.height) in ((0, 0), (640, 480))
                    and all(np.array_equal(getattr(msg, k), info[k]) for k in fields)
                )
            previous = current

        counts = (image_sub.get_publisher_count(), info_sub.get_publisher_count())
        unique: bool = counts == (1, 1)
        stamp: Any = msg.header.stamp
        emit(
            "info",
            stamp.sec * 10**9 + stamp.nanosec,
            meta,
            entry,
            [matched and unique],
        )

    from importlib import import_module

    import av  # type: ignore[import-not-found]

    packet_type: Any = import_module("ffmpeg_image_transport_msgs.msg").FFMPEGPacket

    decoder: Any = av.CodecContext.create("h264", "r")
    decoder.thread_count = 1

    def packet(msg: Any, meta: dict[str, Any]) -> None:
        nonlocal last, callbacks, packet_cpu
        packet_cpu = time.thread_time_ns()
        entry: int = time.time_ns()
        stages: dict[str, int] = {"entry_mono_ns": time.monotonic_ns()}
        callbacks += 1
        stamp: int = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if (
            not matched
            or stamp <= last
            or msg.header.frame_id != frame
            or not paired_frame(msg.header.frame_id, info)
        ):
            emit("shared", stamp, meta, entry, [None, None, None])
            return
        last = stamp
        result: View = View(None, None)
        measured: dict[str, Any] | None = None
        # This source is intra-only. Never assign a delayed, damaged
        # or reference-dependent picture the current packet's stamp
        if (
            msg.flags & 1
            and msg.encoding.split(";")[0] == "h264"
            and (msg.width, msg.height) == (640, 480)
        ):
            # A validated original is independent of the codec. Keep
            # the transport and camera identity checks above. Only a
            # decoded fallback can use video pixels, with all integrity
            # checks below. A native fix can never report clear track.
            if (
                direct
                and panel is not None
                and info.get("camera_calibration") == BINNED_CALIBRATION
            ):
                measured = direct.match(stamp)
                if measured is not None:
                    panel.native_edge(measured)
                    measured.update(
                        camera_frame=frame, camera_calibration=BINNED_CALIBRATION
                    )
                    stages["detected_ns"] = time.time_ns()
                    emit(
                        "shared",
                        stamp,
                        meta,
                        entry,
                        native_value(measured),
                        measured,
                        stages,
                    )
                    return
            encoded: Any = av.Packet(msg.data)
            encoded.pts = stamp
            try:
                images: list[Any] = decoder.decode(encoded)
                stages["decoded_ns"] = time.time_ns()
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
                    # A reversed RGB view forces copies on each OpenCV
                    # call. Decode in native panel order once. Only the
                    # historical fallback needs a packed RGB buffer.
                    rgb: np.ndarray
                    if panel is not None:
                        bgr: np.ndarray = image.to_ndarray(format="bgr24")
                        stages["pixels_ns"] = time.time_ns()
                        measured = panel.observe(bgr)
                        if info.get("camera_calibration") == BINNED_CALIBRATION:
                            measured.update(
                                camera_frame=frame,
                                camera_calibration=BINNED_CALIBRATION,
                            )
                        stages["detected_ns"] = time.time_ns()
                    else:
                        rgb = image.to_ndarray(format="rgb24")
                    if measured is None or (
                        measured["status"] == "missing" and not measured["candidates"]
                    ):
                        if panel is not None:
                            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                        result = detector.observe(rgb, native_rgb=True, source_ns=stamp)
                    elif measured["status"] != "grid":
                        # Never report an empty track from the old print grid
                        # when a partial end or competing edge is present
                        result = View(None, False)
        emit(
            "shared",
            stamp,
            meta,
            entry,
            [result.rear, result.clear, result.exit_px],
            measured,
            stages,
        )

    topic: str = BASE + "image_raw/h264"
    info_sub: Any = node.create_subscription(
        CameraInfo, topic + "/camera_info", camera, qos
    )
    image_sub: Any = node.create_subscription(packet_type, topic, packet, qos)
    parent: BaseProcess | None = parent_process()
    try:
        with EventsExecutor() as executor:
            executor.add_node(node)
            while parent and parent.is_alive():
                try:
                    if not pipe.recv(1, socket.MSG_DONTWAIT):
                        break
                except BlockingIOError:
                    pass
                executor.spin_once(timeout_sec=0.2)
    finally:
        if direct:
            direct.close()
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
    from oasis_drivers.audio.drain import Drain

    parent: BaseProcess | None = parent_process()
    # A socket-wide timeout polls for writability even on MSG_DONTWAIT.
    # Wait for input only, so an unread level cannot stall native capture
    pipe.setblocking(False)
    stop: Event = Event()
    mic: Thread | None = None
    with path.open("xb") as stream:
        sync: float = 0
        received: int = 0

        def persist(data: bytes) -> None:
            nonlocal sync
            stream.write(data + b"\n")
            if stress:
                stream.flush()
                if time.monotonic() >= sync or data.startswith(
                    (b'{"audio_end":', b'{"drain":')
                ):
                    os.fsync(stream.fileno())
                    sync = time.monotonic() + LEASE

        # At 20 Hz allow 25 s of slow commits, up to 32 MiB in flight
        with Drain(persist, 512) as queue:
            while time.monotonic() < end + 1:
                if not select.select([pipe], [], [], 0.3)[0]:
                    if parent and not parent.is_alive():
                        break
                    continue
                row: bytes = pipe.recv(65537)
                if len(row) > 65536:
                    raise BufferError("Oversized trace datagram")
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
                queue.offer(row)
                if stress and row.startswith(b'{"audio_end":'):
                    # Include the session boundary in the same durable FIFO
                    queue.offer(
                        json.dumps(
                            {
                                "drain": json.loads(row)["audio_end"],
                                "received": received,
                                "peak": queue.peak,
                                "written_before": queue.written,
                            }
                        ).encode()
                    )
                received += 1
        stream.flush()
        os.fsync(stream.fileno())
    stop.set()
    if mic:
        mic.join()
