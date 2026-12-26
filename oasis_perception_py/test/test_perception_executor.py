################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

import os
from unittest.mock import patch

from launch.launch_description import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from oasis_perception.launch.perception_descriptions import PerceptionDescriptions


def test_perception_containers_give_each_component_its_own_executor() -> None:
    ld: LaunchDescription = LaunchDescription()
    component: ComposableNode = ComposableNode(package="test", plugin="TestComponent")
    with patch(
        "oasis_perception.launch.perception_descriptions.ComposableNodeContainer",
        wraps=ComposableNodeContainer,
    ) as container:
        PerceptionDescriptions.add_perception_components(ld, "test", [component])

    container.assert_called_once()
    args: list[str] = container.call_args.kwargs["arguments"]
    assert "--isolated" in args
    assert args[args.index("--executor-type") + 1] == "events-cbg"
    assert args[args.index("-p") + 1] == "thread_num:=2"


def test_capture_container_is_idle_without_local_consumers() -> None:
    ld: LaunchDescription = LaunchDescription()
    PerceptionDescriptions.add_perception_components(ld, "macbook", [])
    assert not ld.entities


def test_opencv_pool_is_local_to_train_and_hallway() -> None:
    component: ComposableNode = ComposableNode(package="test", plugin="TestComponent")
    key: str = "OPENCV_FOR_THREADS_NUM"
    defaults: dict[str, str] = {
        key: "3",
        "OPENCV_THREAD_POOL_ACTIVE_WAIT_WORKER": "0",
        "OPENCV_THREAD_POOL_ACTIVE_WAIT_MAIN": "0",
    }

    def environment(host: str, kinect: bool = False) -> dict[str, str]:
        with patch(
            "oasis_perception.launch.perception_descriptions.ComposableNodeContainer",
            wraps=ComposableNodeContainer,
        ) as container:
            PerceptionDescriptions.add_perception_components(
                LaunchDescription(), host, [component], has_kinect=kinect
            )
        env: dict[str, str] = container.call_args.kwargs["additional_env"]
        return env

    with patch.dict(os.environ):
        setting: str
        for setting in defaults:
            os.environ.pop(setting, None)
        assert defaults.items() <= environment("oceanplatform").items()
        assert defaults.keys().isdisjoint(os.environ)
        assert defaults.keys().isdisjoint(environment("vision"))
        assert defaults.keys().isdisjoint(environment("nas"))
        assert {**defaults, key: "8"}.items() <= environment("nas", True).items()
        os.environ[key] = "6"
        assert environment("oceanplatform")[key] == "6"
        assert environment("nas", True)[key] == "6"
