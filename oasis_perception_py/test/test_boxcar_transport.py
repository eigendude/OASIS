################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""The light-weight transport retains the same image geometry."""

from pathlib import Path

import cv2
import numpy as np
import pytest
from oasis_perception.nodes.boxcar_video import decode_jpeg
from oasis_perception.train.video import FIXED_CAMERAS
from oasis_perception.train.video import decoded_bgr


FORMAT: str = "bgr8; jpeg compressed bgr8"


def test_decoded_camera_raster() -> None:
    storage: bytearray = bytearray(range(16))
    frame: np.ndarray = decoded_bgr(storage, "bgr8", 2, 2, 8, (2, 2))
    assert frame.shape == (2, 2, 3)
    assert frame.tolist() == [[[0, 1, 2], [3, 4, 5]], [[8, 9, 10], [11, 12, 13]]]
    assert np.shares_memory(frame, np.frombuffer(storage, dtype=np.uint8))
    with pytest.raises(ValueError):
        decoded_bgr(storage, "rgb8", 2, 2, 8, (2, 2))
    with pytest.raises(ValueError):
        decoded_bgr(storage, "bgr8", 2, 2, 8, (480, 640))
    with pytest.raises(ValueError):
        decoded_bgr(storage[:-1], "bgr8", 2, 2, 8, (2, 2))
    with pytest.raises(ValueError):
        decoded_bgr(storage[:8], "bgr8", 2, 2, 4, (2, 2))


def test_native_station_jpeg() -> None:
    a: np.ndarray = np.full((480, 640, 3), [10, 70, 200], np.uint8)
    ok, encoded = cv2.imencode(".jpg", a)
    assert ok
    payload: bytes = encoded.tobytes()
    assert np.max(cv2.absdiff(decode_jpeg(payload, FORMAT, (480, 640)), a)) < 4
    with pytest.raises(ValueError):
        decode_jpeg(payload, FORMAT, (640, 480))
    with pytest.raises(ValueError):
        decode_jpeg(payload, "png", (480, 640))
    with pytest.raises(ValueError):
        decode_jpeg(payload[:-1], FORMAT, (480, 640))
    with pytest.raises(ValueError):
        decode_jpeg(b"\xff\xd8\xff\xd9", FORMAT, (480, 640))


def test_archive_preserves_order_and_drains() -> None:
    from oasis_perception.motion.archive import Archive

    done: list[int] = []
    with Archive() as writer:
        writer.submit(lambda: done.append(1))
        writer.submit(lambda: done.append(2))
    assert done == [1, 2]


def test_archive_reports_write_failure() -> None:
    from oasis_perception.motion.archive import Archive

    def broken() -> None:
        raise OSError("disk")

    with Archive() as writer:
        writer.submit(broken)
        writer.submit(lambda: None)
    assert writer.failed == 1 and writer.written == 1


def test_overflow() -> None:
    from threading import Event

    from oasis_perception.motion.archive import Archive

    running, release = Event(), Event()

    def block() -> None:
        running.set()
        release.wait(2)

    with Archive(1) as writer:
        assert writer.submit(block)
        assert running.wait(1)
        assert writer.submit(lambda: None)
        assert not writer.submit(lambda: None)
        release.set()
    assert writer.written == 2 and writer.dropped == 1


def test_late_order_and_integrity(tmp_path: Path) -> None:
    from unittest.mock import Mock

    from oasis_perception.motion.archive import Clip
    from oasis_perception.motion.archive import verify
    from oasis_perception.nodes.boxcar_video import Recorder
    from sensor_msgs.msg import CompressedImage

    root = tmp_path / "clip"
    published: list[str] = []
    payload = cv2.imencode(".jpg", np.zeros((24, 32, 3), np.uint8))[1].tobytes()
    with Clip(root) as clip:
        recorder = Recorder(clip, published.append)
        recorder.camera = {"frame": "test", "width": 32, "height": 24}
        clip.store("intrinsics.json", recorder.camera)
        tracker = Mock()
        tracker.sample.side_effect = lambda t, px: {"stamp_ns": t}
        recorder.tracker = tracker
        for t in (5, 4, 5, 6):
            msg = CompressedImage()
            msg.format = FORMAT
            msg.header.frame_id = "test"
            msg.header.stamp.sec = t
            msg.data = list(payload)
            recorder.image(msg, {"source_timestamp": 123, "received_timestamp": 456})
    stats = verify(root)
    assert stats["reordered"] == stats["duplicates"] == 1
    assert (root / "4000000000.jpg").read_bytes() == payload
    assert published == ['{"stamp_ns": 5000000000}', '{"stamp_ns": 6000000000}']
    (root / "4000000000.jpg").write_bytes(b"broken")
    with pytest.raises(ValueError, match="Changed image"):
        verify(root)


def test_fixed_camera_calibration_follows_the_encoder() -> None:
    assert FIXED_CAMERAS["station"].camera_info == "station/image_raw/h264/camera_info"
    assert FIXED_CAMERAS["hallway"].camera_info == "hallway/hd/camera_info"
