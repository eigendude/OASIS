################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

"""Exercise both pose graphs in a private ROS domain using the MediaPipe fixture."""

import argparse
import signal
import subprocess
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

import cv2
import rclpy
from ament_index_python.packages import get_package_prefix
from composition_interfaces.srv import LoadNode
from composition_interfaces.srv import UnloadNode
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image

from oasis_msgs.msg import CombinedPoseArray
from oasis_msgs.msg import PoseLandmarksArray


def spin_until(node: Node, ready: Callable[[], bool]) -> None:
    deadline: float = time.monotonic() + 25
    while not ready():
        if time.monotonic() >= deadline:
            raise TimeoutError("Timed out waiting for ROS graph or frame")
        rclpy.spin_once(node, timeout_sec=0.1)


def exercise(node: Node, image_path: str, gpu: bool, model: str, split: bool) -> None:
    manager: str = "/pose_test/_container/"
    loader: Any = node.create_client(LoadNode, manager + "load_node")
    unloader: Any = node.create_client(UnloadNode, manager + "unload_node")
    assert loader.wait_for_service(timeout_sec=20)

    def load(component: str, name: str, **options: Any) -> int:
        request: Any = LoadNode.Request()
        request.package_name = "oasis_perception_cpp"
        request.plugin_name = "oasis_perception::" + component
        request.node_name = name
        request.node_namespace = "/" + name
        request.parameters = [
            Parameter(key, value=value).to_parameter_msg()
            for key, value in options.items()
        ]
        request.extra_arguments = [
            Parameter("use_intra_process_comms", value=True).to_parameter_msg()
        ]
        future: Any = loader.call_async(request)
        spin_until(node, future.done)
        response: Any = future.result()
        assert response.success, response.error_message
        print("loaded", response.full_node_name, response.unique_id, flush=True)
        return int(response.unique_id)

    ids: list[int] = [
        load("ImageDownscalerComponent", "scale", system_id="test", max_width=640),
    ]
    combined: dict[str, Any] = {}
    bodies: dict[str, Any] = {}
    inputs: dict[str, Any] = {}
    names: tuple[str, str] = ("full", "lite")
    for name in names:
        ids.append(
            load(
                "PoseLandmarkerComponent",
                name,
                pose_model="lite" if name == "lite" else model,
                use_gpu=(gpu or split) and name == "full",
                cpu_refinement=split and name == "full",
                lazy_input=True,
            )
        )
        inputs[name] = node.create_publisher(Image, f"/{name}/image", 1)
        node.create_subscription(
            CombinedPoseArray,
            f"/{name}/combined_pose",
            lambda msg, key=name: combined.update({key: msg}),
            1,
        )
        node.create_subscription(
            PoseLandmarksArray,
            f"/{name}/pose_landmarks",
            lambda msg, key=name: bodies.update({key: msg}),
            1,
        )
    spin_until(
        node, lambda: all(pub.get_subscription_count() for pub in inputs.values())
    )

    frame: Any = cv2.imread(image_path)
    assert frame is not None
    pair: Any = cv2.hconcat([frame, frame])
    for index, count in enumerate((1, 1, 1, 0, 2, 2, 0)):
        pixels: Any = pair if count == 2 else frame if count else frame * 0
        pending: dict[str, Any] = {}
        combined.clear()
        bodies.clear()
        for name in names:
            image: Any = CvBridge().cv2_to_imgmsg(pixels, "bgr8")
            image.header.frame_id = name
            image.header.stamp.sec = 10 + index
            image.header.stamp.nanosec = 123456789
            pending[name] = image

        # Sensor QoS permits loss, especially during discovery. Retry only
        # incomplete streams and require both headers from this exact capture.
        deadline: float = time.monotonic() + 15
        while pending and time.monotonic() < deadline:
            for key, sample in pending.items():
                inputs[key].publish(sample)
            retry: float = time.monotonic() + 0.5
            while pending and time.monotonic() < retry:
                rclpy.spin_once(node, timeout_sec=0.05)
                for key in list(pending):
                    if (
                        key in combined
                        and key in bodies
                        and combined[key].header == pending[key].header
                        and bodies[key].header == pending[key].header
                    ):
                        del pending[key]
        assert not pending, list(pending)
        for name in names:
            result: Any = combined[name]
            assert result.header == bodies[name].header
            assert result.header.frame_id == name
            assert result.header.stamp == image.header.stamp
            assert len(result.poses) == len(bodies[name].poses)
            assert len(result.poses) == count
            if not count:
                print(name, "empty frame cleared")
                continue
            if count == 2:
                assert sorted(p.body[0].x < 0.5 for p in result.poses) == [False, True]
            for body, person in zip(bodies[name].poses, result.poses, strict=True):
                sizes: list[int] = [
                    len(part)
                    for part in (
                        person.body,
                        person.face,
                        person.left_hand,
                        person.right_hand,
                    )
                ]
                print(name, index, sizes, flush=True)
                assert sizes == [33, 478, 21, 21]
                assert list(person.body) == list(body.landmarks)
                for joint, refined in (
                    (0, person.face[1]),
                    (15, person.left_hand[0]),
                    (16, person.right_hand[0]),
                ):
                    assert abs(person.body[joint].x - refined.x) < 0.05
                    assert abs(person.body[joint].y - refined.y) < 0.05

    for uid in reversed(ids):
        future: Any = unloader.call_async(UnloadNode.Request(unique_id=uid))
        spin_until(node, future.done)
        assert future.result().success, future.result().error_message
    print("unloaded all components")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image")
    parser.add_argument(
        "--gpu", action="store_true", help="Run the full model on the GPU"
    )
    parser.add_argument("--model", choices=("heavy", "full"), default="heavy")
    parser.add_argument(
        "--split", action="store_true", help="Use GPU pose and CPU details"
    )
    args = parser.parse_args()
    prefix: Path = Path(get_package_prefix("rclcpp_components"))
    binary: Path = prefix / "lib/rclcpp_components/component_container"
    with rclpy.init(args=[]):
        node: Node = rclpy.create_node("probe_pose")
        proc: subprocess.Popen[bytes] = subprocess.Popen(
            [
                str(binary),
                "--isolated",
                "--executor-type",
                "events-cbg",
                "--ros-args",
                "-r",
                "__node:=pose_test",
                "-p",
                "thread_num:=2",
            ]
        )
        try:
            exercise(node, args.image, args.gpu, args.model, args.split)
        finally:
            node.destroy_node()
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
                    raise
        assert proc.returncode == 0, proc.returncode


if __name__ == "__main__":
    main()
