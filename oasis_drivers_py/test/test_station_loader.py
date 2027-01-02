################################################################################
#
#  Copyright (C) 2027 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import os
import sys
from collections.abc import Callable
from typing import Literal
from unittest.mock import MagicMock
from unittest.mock import patch

import pytest
from launch.launch_description import LaunchDescription
from launch_ros.descriptions import ComposableNode

from oasis_drivers.launch.driver_descriptions import DriverDescriptions
from oasis_drivers.launch.station_loader import load_once
from oasis_drivers.ros.discovery import DiscoveryRole


@pytest.mark.parametrize("role", [DiscoveryRole.DRIVER, DiscoveryRole.CAMERA])
def test_singleton(
    role: Literal[DiscoveryRole.DRIVER, DiscoveryRole.CAMERA],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setenv("OASIS_STATION_COMPACT_CONTAINER", "1")
    component: ComposableNode = ComposableNode(package="test", plugin="test::Fixture")
    ld: LaunchDescription = LaunchDescription()
    DriverDescriptions.add_driver_components(
        ld, "station", [component], container_role=role
    )
    container, loader = getattr(ld, "actions")
    assert container.kwargs["name"] == f"{role.value}_container_station"
    assert container.kwargs["on_exit"]
    assert container.kwargs["arguments"][-2:] == ["-p", "thread_num:=2"]
    assert not container.kwargs["composable_node_descriptions"]
    assert loader.kwargs == {"function": load_once, "args": [container, component]}
    with pytest.raises(ValueError, match="one component"):
        DriverDescriptions.add_driver_components(ld, "station", [component, component])
    other: LaunchDescription = LaunchDescription()
    DriverDescriptions.add_driver_components(other, "door", [component])
    (original,) = getattr(other, "actions")
    assert original.kwargs["composable_node_descriptions"] == [component]
    assert "thread_num:=2" not in original.kwargs["arguments"]


@pytest.mark.parametrize(
    "outcome", ["ok", "reject", "waiting", "inflight", "exception"]
)
def test_release_after_reply(outcome: str, monkeypatch: pytest.MonkeyPatch) -> None:
    import launch
    import rclpy

    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET")
    monkeypatch.setenv("ROS_STATIC_PEERS", "retained")
    context: MagicMock = MagicMock(is_shutdown=False)
    ros: MagicMock = MagicMock()
    container: MagicMock = MagicMock(node_name="/oasis/singleton")
    node: MagicMock = MagicMock()
    client: MagicMock = node.create_client.return_value
    reply: MagicMock = client.call_async.return_value
    reply.result.return_value.success = outcome != "reject"
    reply.done.side_effect = [False, True] if outcome != "inflight" else [False, False]
    executor: MagicMock = MagicMock()
    track: MagicMock = MagicMock()
    log: MagicMock = MagicMock()

    def init(args: list[str]) -> None:
        assert not args
        assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
        assert "ROS_STATIC_PEERS" not in os.environ

    def wait(timeout_sec: float) -> bool:
        assert timeout_sec > 0
        context.is_shutdown = outcome == "waiting"
        return not context.is_shutdown

    def spin(timeout_sec: float) -> None:
        assert timeout_sec > 0
        if outcome == "exception":
            raise RuntimeError("wait set")
        context.is_shutdown = outcome == "inflight"

    ros.init.side_effect = init
    client.wait_for_service.side_effect = wait
    executor.return_value.__enter__.return_value.spin_once.side_effect = spin
    with (
        patch.object(
            launch,
            "logging",
            MagicMock(get_logger=MagicMock(return_value=log)),
            create=True,
        ),
        patch.object(rclpy, "Context", return_value=ros, create=True),
        patch.object(rclpy, "create_node", create=True) as create,
        patch.dict(
            sys.modules,
            {
                "launch.logging": launch.logging,
                "composition_interfaces.srv": MagicMock(),
                "launch_ros.actions.load_composable_nodes": MagicMock(),
                "launch_ros.utilities": MagicMock(add_node_name=track),
                "rclpy.executors": MagicMock(SingleThreadedExecutor=executor),
            },
        ),
    ):
        create.return_value.__enter__.return_value = node
        load_once(context, container, MagicMock())
        assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "SUBNET"
        assert os.environ["ROS_STATIC_PEERS"] == "retained"
        ros.try_shutdown.assert_not_called()
        worker: Callable[[], None] = (
            context.asyncio_loop.run_in_executor.call_args.args[1]
        )
        if outcome == "exception":
            with pytest.raises(RuntimeError, match="wait set"):
                worker()
        else:
            worker()
        assert client.call_async.call_count == int(outcome != "waiting")
        assert reply.cancel.called == (outcome == "inflight")
        assert track.called == (outcome == "ok")
        assert log.error.called == (outcome == "reject")
        create.return_value.__exit__.assert_called_once()
        executor.return_value.__exit__.assert_called_once()
        ros.try_shutdown.assert_called_once()
