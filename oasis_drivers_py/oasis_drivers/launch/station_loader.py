################################################################################
#
#  Copyright (C) 2026-2027 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

"""Keep component loading clients on the local ROS graph."""

import os
from collections.abc import Iterator
from contextlib import contextmanager
from typing import Any

from launch.launch_context import LaunchContext
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

from oasis_drivers.ros.discovery import DISCOVERY_RANGE
from oasis_drivers.ros.discovery import STATIC_PEERS
from oasis_drivers.ros.discovery import use_local_discovery


def compact_container(host_id: str) -> bool:
    """Opt in per Station unit, including its own component loader."""
    return host_id == "station" and os.getenv("OASIS_STATION_COMPACT_CONTAINER") == "1"


@contextmanager
def _local_environment() -> Iterator[None]:
    """Restore discovery before launching or respawning any child."""
    previous: dict[str, str | None] = {
        key: os.environ.get(key) for key in (DISCOVERY_RANGE, STATIC_PEERS)
    }
    try:
        use_local_discovery()
        yield
    finally:
        for key, value in previous.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value


def local_loader(context: LaunchContext) -> None:
    """Initialize the cached launch adapter before networked drivers."""
    from launch_ros.ros_adapters import get_ros_node

    with _local_environment():
        get_ros_node(context)


def load_once(
    context: LaunchContext,
    container: ComposableNodeContainer,
    component: ComposableNode,
) -> None:
    """Keep a local participant only through the singleton load reply."""
    import launch.logging
    import rclpy
    from composition_interfaces.srv import LoadNode  # type: ignore[import-not-found]
    from launch_ros.actions.load_composable_nodes import (
        get_composable_node_load_request,
    )
    from launch_ros.utilities import add_node_name
    from rclpy.executors import SingleThreadedExecutor

    # Resolve substitutions, parameters and remaps on the launch thread,
    # exactly as LoadComposableNodes does. Never mutate env from a worker.
    request: Any = get_composable_node_load_request(component, context)
    if request is None or context.is_shutdown:
        return
    name: str = container.node_name
    logger: Any = launch.logging.get_logger(name)
    ros: rclpy.Context = rclpy.Context()
    with _local_environment():
        ros.init(args=[])

    def load() -> None:
        try:
            with (
                rclpy.create_node(
                    f"launch_ros_{os.getpid()}",
                    context=ros,
                    enable_rosout=False,
                    start_parameter_services=False,
                ) as node,
                SingleThreadedExecutor(context=ros) as executor,
            ):
                client: Any = node.create_client(
                    LoadNode, f"{name}/_container/load_node"
                )
                executor.add_node(node)
                while not context.is_shutdown:
                    if client.wait_for_service(timeout_sec=1.0):
                        break
                if context.is_shutdown:
                    return
                reply: Any = client.call_async(request)
                while not reply.done():
                    if context.is_shutdown:
                        reply.cancel()
                        return
                    executor.spin_once(timeout_sec=1.0)
                result: Any = reply.result()
                if not result.success:
                    logger.error(
                        f"Failed to load {request.plugin_name}: {result.error_message}"
                    )
                    return
                add_node_name(context, result.full_node_name or request.node_name)
                logger.info(
                    f"Loaded node '{result.full_node_name}' in container '{name}'"
                )
        finally:
            ros.try_shutdown()

    try:
        work: Any = context.asyncio_loop.run_in_executor(None, load)
    except BaseException:
        ros.try_shutdown()
        raise
    context.add_completion_future(work)
