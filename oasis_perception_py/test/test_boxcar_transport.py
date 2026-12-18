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

import cv2
import numpy as np
import pytest
from oasis_perception.nodes.boxcar_video import decode_jpeg


FORMAT: str = "bgr8; jpeg compressed bgr8"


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

    with pytest.raises(RuntimeError, match="archive write failed"):
        with Archive() as writer:
            writer.submit(broken)
