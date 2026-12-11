# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock
from unittest.mock import patch

import cv2
import cv_bridge
import numpy as np
import pytest
from mediapipe.tasks.python.vision.core.image import Image as MediapipeImage
from mediapipe.tasks.python.vision.core.image import ImageFormat
from oasis_perception.nodes.pose_landmarker_node import PoseLandmarkerNode
from sensor_msgs.msg import CompressedImage
from sensor_msgs.msg import Image
from std_msgs.msg import Header


@pytest.fixture
def pose_node() -> PoseLandmarkerNode:
    node: PoseLandmarkerNode = object.__new__(PoseLandmarkerNode)
    node._context = Mock()
    node._depth_worker = None
    node._latest_depth_overlay = None
    node._use_gpu = False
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
    node._pose_image_pub.get_num_subscribers.return_value = 1
    node._pose_landmarks_pub = Mock()
    node._scene_pub = Mock()
    smoother: Mock = Mock()
    smoother.update.return_value = (0.1, 0.1, 0.9, 0.9)
    smoother.get_smoothed_box.return_value = (0.1, 0.1, 0.9, 0.9)
    node._bbox_smoothers = [smoother]
    return node


@pytest.mark.parametrize("encoding", ["bgr8", "rgb8"])
@pytest.mark.parametrize("use_gpu", [False, True])
def test_rgb_overlay_follows_submitted_timestamp(
    pose_node: PoseLandmarkerNode, encoding: str, use_gpu: bool
) -> None:
    node: PoseLandmarkerNode = pose_node
    node._use_gpu = use_gpu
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


def test_no_image_readers_preserves_inference_and_pose_metadata(
    pose_node: PoseLandmarkerNode,
) -> None:
    node: PoseLandmarkerNode = pose_node
    node._pose_image_pub.get_num_subscribers.return_value = 0
    msg: Image = Image(height=2, width=1, step=4, encoding="rgb8")
    msg.data = bytes([1, 2, 3, 99, 4, 5, 6, 99])
    msg.header.stamp.sec = 1
    node._image_callback(msg)
    image: MediapipeImage = node._detector.detect_async.call_args.args[0]
    assert image.numpy_view().tolist() == [[[1, 2, 3]], [[4, 5, 6]]]
    assert node._stamp_map[1000][1] is None
    result: Mock = Mock()
    result.pose_landmarks = [[SimpleNamespace(x=0.5, y=0.5, z=0.0)]]
    node._result_callback(result, image, 1000)

    assert node._pending_render_job is None
    assert not node._detector_busy
    assert node._scene_pub.publish.call_args.args[0].header == msg.header
    assert len(node._scene_pub.publish.call_args.args[0].bounding_boxes) == 1
    assert node._pose_landmarks_pub.publish.call_args.args[0].header == msg.header
    assert len(node._pose_landmarks_pub.publish.call_args.args[0].poses) == 1
    node._pose_image_pub.publish.assert_not_called()


@pytest.mark.parametrize("compressed", [False, True])
def test_render_drops_disconnected_readers_and_resumes_on_a_fresh_result(
    pose_node: PoseLandmarkerNode, compressed: bool
) -> None:
    node: PoseLandmarkerNode = pose_node
    node._compressed = compressed
    node._rgb_overlay = not compressed
    readers: Mock = (
        node._pose_image_pub.get_subscription_count
        if compressed
        else node._pose_image_pub.get_num_subscribers
    )
    result: Mock = Mock()
    result.pose_landmarks = [[SimpleNamespace(x=0.5, y=0.5, z=0.0)]]
    pixels: np.ndarray = np.zeros((24, 40, 3), dtype=np.uint8)
    header: Header = Header()
    header.stamp.sec = 1
    readers.return_value = 1
    node._queue_render_job(result, pixels, header)
    assert node._pending_render_job is not None

    readers.return_value = 0
    with patch.object(node, "_publish_image") as render:
        node._render_pending_image()
        render.assert_not_called()
        node._queue_render_job(result, pixels, header)
        assert node._pending_render_job is None

    header.stamp.sec = 2
    readers.return_value = 1
    node._queue_render_job(result, pixels, header)
    node._render_pending_image()
    published: Image | CompressedImage = node._pose_image_pub.publish.call_args.args[0]
    assert published.header.stamp.sec == 2 and published.data
    assert isinstance(published, CompressedImage if compressed else Image)


def test_disconnect_while_drawing_skips_message_packing(
    pose_node: PoseLandmarkerNode,
) -> None:
    node: PoseLandmarkerNode = pose_node
    result: Mock = Mock()
    result.pose_landmarks = [[SimpleNamespace(x=0.5, y=0.5, z=0.0)]]
    pixels: np.ndarray = np.zeros((24, 40, 3), dtype=np.uint8)
    node._queue_render_job(result, pixels, Header())

    def disconnect(*args: object, **kwargs: object) -> None:
        node._pose_image_pub.get_num_subscribers.return_value = 0

    with (
        patch(
            "oasis_perception.nodes.pose_landmarker_node.draw_pose_landmarks",
            side_effect=disconnect,
        ) as draw,
        patch.object(node._cv_bridge, "cv2_to_imgmsg") as pack,
    ):
        node._render_pending_image()
    draw.assert_called_once()
    pack.assert_not_called()
    node._pose_image_pub.publish.assert_not_called()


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


@pytest.mark.parametrize("encoding", ["rgb8", "bgr8"])
@pytest.mark.parametrize("use_gpu", [False, True])
def test_pose_renders_on_registered_depth_with_masked_color_for_inference(
    pose_node: PoseLandmarkerNode,
    encoding: str,
    use_gpu: bool,
) -> None:
    n: PoseLandmarkerNode = pose_node
    n._use_gpu = use_gpu
    rng: np.random.Generator = np.random.default_rng(42)
    rgb: np.ndarray = rng.integers(0, 256, (1080, 1920, 3), dtype=np.uint8)
    z: np.ndarray = np.full(rgb.shape[:2], 1800, dtype=np.uint16)
    z[:, :500] = 0
    z[:, 1100:1500] = 3600
    z[:, 1500:] = 6000
    source: np.ndarray = (
        rgb if encoding == "rgb8" else cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    )
    color: Image = n._cv_bridge.cv2_to_imgmsg(source, encoding=encoding)
    depth: Image = n._cv_bridge.cv2_to_imgmsg(z, encoding="16UC1")
    color.header.frame_id = depth.header.frame_id = "rgb_optical"
    color.header.stamp.sec = depth.header.stamp.sec = 1
    n._depth_worker = Mock()
    n._image_callback(color, depth)
    infer: MediapipeImage = n._detector.detect_async.call_args.args[0]
    assert infer.numpy_view().shape == (240, 426, 4 if use_gpu else 3)
    masked: np.ndarray = rgb.copy()
    masked[z == 0] = 0
    np.testing.assert_array_equal(
        infer.numpy_view()[:, :, :3],
        cv2.resize(masked, (426, 240), interpolation=cv2.INTER_AREA),
    )
    result: Mock = Mock()
    result.pose_landmarks = [[SimpleNamespace(x=0.5, y=0.5, z=0.0)]]
    n._result_callback(result, infer, 1000)
    with (
        patch.object(n._pose_image_pub, "publish") as publish,
        patch.object(
            n._cv_bridge,
            "cv2_to_imgmsg",
            side_effect=AssertionError("repacked HD pixels"),
        ),
    ):
        n._render_depth_image(depth)
        assert publish.call_count == 1
    output: Image = publish.call_args.args[0]
    actual: np.ndarray = n._cv_bridge.imgmsg_to_cv2(output)
    assert actual.shape == rgb.shape and output.header == color.header
    assert not actual[:50, :500].any()
    assert np.all(actual[:50, 500:1100] == [42, 120, 142])
    assert np.all(actual[:50, 1100:1500] == [122, 209, 81])
    assert np.all(actual[:50, 1500:] == [253, 231, 37])
    assert actual[540, 960].tolist() == [255, 138, 0]
    assert n._pending_render_job is None

    # Depth keeps its own timestamp and refreshes between detector results.
    for sec, nsec, frame_id, has_pose in (
        (1, 150_000_000, "rgb_optical", True),
        (1, 150_000_001, "rgb_optical", False),
        (0, 999_999_999, "rgb_optical", False),
        (1, 10_000_000, "different_optical", False),
    ):
        depth.header.stamp.sec = sec
        depth.header.stamp.nanosec = nsec
        depth.header.frame_id = frame_id
        n._render_depth_image(depth)
        rendered: Image = n._pose_image_pub.publish.call_args.args[0]
        assert rendered.header == depth.header
        pixels: np.ndarray = n._cv_bridge.imgmsg_to_cv2(rendered)
        assert (pixels[540, 960].tolist() == [255, 138, 0]) == has_pose
