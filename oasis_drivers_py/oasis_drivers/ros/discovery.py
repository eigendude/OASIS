################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

"""ROS discovery settings for launch children and local service processes."""

import logging
import os
import socket
from enum import Enum

from oasis_drivers.network.hosts import DOOR
from oasis_drivers.network.hosts import FALCON_ID
from oasis_drivers.network.hosts import MEGAPEGASUS
from oasis_drivers.network.hosts import PRECISION
from oasis_drivers.network.hosts import STATION
from oasis_drivers.network.hosts import STATION_ID


DISCOVERY_RANGE: str = "ROS_AUTOMATIC_DISCOVERY_RANGE"
STATIC_PEERS: str = "ROS_STATIC_PEERS"


# Only the launch adapter is local. Its children have their own scopes.
LOCAL_LOADER_HOSTS: frozenset[str] = frozenset((FALCON_ID, STATION_ID))


class DiscoveryRole(Enum):
    """Process roles. Driver and camera values also name their ROS containers."""

    DRIVER = "driver"
    CAMERA = "camera"
    SPEEDOMETER = "speedometer"
    AGENT_MONITOR = "agent_monitor"
    ENGINEER = "engineer"
    MAGNETOMETER = "magnetometer"
    COCKPIT = "cockpit"


# Limit routine discovery on Falcon's battery-powered Wi-Fi link.
# Missing roles inherit the fleet graph. An empty tuple means local only.
_TELEMETRY_DISPLAYS: tuple[str, ...] = (MEGAPEGASUS, DOOR)
_PEERS: dict[str, dict[DiscoveryRole, tuple[str, ...]]] = {
    FALCON_ID: {
        DiscoveryRole.DRIVER: _TELEMETRY_DISPLAYS,
        DiscoveryRole.CAMERA: (PRECISION,),
        DiscoveryRole.SPEEDOMETER: _TELEMETRY_DISPLAYS,
        DiscoveryRole.AGENT_MONITOR: (DOOR,),
        DiscoveryRole.ENGINEER: (STATION,),
        DiscoveryRole.MAGNETOMETER: (),
        DiscoveryRole.COCKPIT: (),
    },
}


def discovery_env(host_id: str, role: DiscoveryRole) -> dict[str, str]:
    """Return child overrides only when the service uses ordinary subnet discovery."""
    peers: tuple[str, ...] | None = _PEERS.get(host_id, {}).get(role)
    if (
        peers is None
        or os.getenv("ROS_DISCOVERY_SERVER")
        or os.getenv("ROS2_EASY_MODE")
    ):
        return {}
    if os.getenv(DISCOVERY_RANGE, "SUBNET") != "SUBNET":
        return {}

    # Resolve before launching. An unresolved ROS_STATIC_PEERS entry prevents
    # Fast DDS from initializing, so retain the service defaults on failure
    try:
        addresses: list[str] = [socket.gethostbyname(peer) for peer in peers]
    except OSError as error:
        logging.getLogger(__name__).warning(
            "Keeping inherited discovery for %s %s (%s): %s",
            host_id,
            role.value,
            peers,
            error,
        )
        return {}

    # Explicitly clear inherited peers for a local-only child
    return {DISCOVERY_RANGE: "LOCALHOST", STATIC_PEERS: ";".join(addresses)}


def use_local_discovery() -> None:
    """Restrict the current process before initializing its local ROS context."""
    os.environ[DISCOVERY_RANGE] = "LOCALHOST"
    os.environ.pop(STATIC_PEERS, None)
