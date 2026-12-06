# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock
from unittest.mock import patch

import cv_bridge
import numpy as np
import pytest
from mediapipe.tasks.python.vision.core.image import Image as MediapipeImage
from mediapipe.tasks.python.vision.core.image import ImageFormat
from oasis_perception.nodes.pose_landmarker_node import PoseLandmarkerNode
from sensor_msgs.msg import Image


@pytest.mark.parametrize("encoding", ["bgr8", "rgb8"])
@pytest.mark.parametrize("use_gpu", [False, True])
def test_rgb_overlay_follows_submitted_timestamp(encoding: str, use_gpu: bool) -> None:
    node: PoseLandmarkerNode = object.__new__(PoseLandmarkerNode)
    node._context = Mock()
    node._use_gpu = use_gpu
    node._detector_lock = Lock()
    node._render_lock = Lock()
    node._rgb_overlay = node._publish_pose_image_enabled = True
    node._compressed = node._stopping = node._detector_busy = False
    node._last_submitted_timestamp_ms = node._dropped_pending_frames = 0
    node._pending_frame = node._pending_render_job = None
    node._stamp_map = {}
    node._pose_count = 1
    node._detector = Mock()
    node._cv_bridge = cv_bridge.CvBridge()
    node._pose_image_pub = Mock()
    smoother: Mock = Mock()
    smoother.get_smoothed_box.return_value = (0.1, 0.1, 0.9, 0.9)
    node._bbox_smoothers = [smoother]
    result: Mock = Mock()
    result.pose_landmarks = [[SimpleNamespace(x=0.5, y=0.5, z=0.0)]]
    callback_image: Mock = Mock()
    callback_image.numpy_view.side_effect = AssertionError("copied callback pixels")
    messages: list[Image] = []
    for sec in (1, 2, 3):
        msg: Image = Image(height=24, width=40, step=124, encoding=encoding)
        msg.header.stamp.sec = sec
        msg.data = (bytes([sec, 2, 9]) * 40 + b"pad!") * 24
        messages.append(msg)
        node._image_callback(msg)
        if sec == 1:
            image: MediapipeImage = node._detector.detect_async.call_args.args[0]
            assert image.image_format == (
                ImageFormat.SRGBA if use_gpu else ImageFormat.SRGB
            )
            if use_gpu:
                rgba: tuple[int, int, int, int] = (
                    (9, 2, sec, 255) if encoding == "bgr8" else (sec, 2, 9, 255)
                )
                assert tuple(image.numpy_view()[0, 0]) == rgba

    with patch.object(node, "_publish_pose_messages"):
        # The second frame was replaced while the first was in MediaPipe
        for sec in (1, 3):
            rgb: np.ndarray | None = node._stamp_map[sec * 1000][1]
            assert rgb is not None and rgb.flags.writeable
            node._result_callback(result, callback_image, sec * 1000)
            assert node._pending_render_job is not None
            assert node._pending_render_job.image is rgb
            node._render_pending_image()
            out: Image = node._pose_image_pub.publish.call_args.args[0]
            assert out.header.stamp.sec == sec and out.encoding == "rgb8"
            assert tuple(rgb[12, 20]) == (255, 138, 0)
            expected: tuple[int, int, int] = (
                (9, 2, sec) if encoding == "bgr8" else (sec, 2, 9)
            )
            assert tuple(rgb[0, 0]) == expected
            assert out.data.tobytes() == rgb.tobytes()
            assert (
                messages[sec - 1].data.tobytes()
                == (bytes([sec, 2, 9]) * 40 + b"pad!") * 24
            )
    assert not node._stamp_map


@pytest.mark.parametrize(
    ("encoding", "data", "expected"),
    [
        ("rgba8", bytes([17, 31, 47, 255]), (17, 31, 47, 255)),
        ("bgra8", bytes([47, 31, 17, 255]), (17, 31, 47, 255)),
        ("mono8", bytes([123]), (123, 123, 123, 255)),
        ("mono16", bytes([255, 255]), (255, 255, 255, 255)),
    ],
)
def test_gpu_accepts_raw_camera_encodings(
    encoding: str, data: bytes, expected: tuple[int, int, int, int]
) -> None:
    node: PoseLandmarkerNode = object.__new__(PoseLandmarkerNode)
    node._use_gpu = True
    node._cv_bridge = cv_bridge.CvBridge()
    msg: Image = Image(height=1, width=1, step=len(data), encoding=encoding, data=data)
    image_format, pixels = node._mediapipe_pixels(msg)
    assert image_format == ImageFormat.SRGBA
    assert tuple(pixels[0, 0]) == expected
