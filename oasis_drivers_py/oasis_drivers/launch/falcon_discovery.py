################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

"""Limit routine discovery on the battery-powered Falcon Wi-Fi link."""

import logging
import os
import socket


def falcon_discovery(host_id: str, *peers: str) -> dict[str, str]:
    """Use local discovery plus the named consumers for a Falcon process."""
    if (
        host_id != "falcon"
        or os.getenv("ROS_DISCOVERY_SERVER")
        or os.getenv("ROS2_EASY_MODE")
    ):
        return {}
    if os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET") != "SUBNET":
        return {}

    # Resolve before launching. An unresolved ROS_STATIC_PEERS entry prevents
    # Fast DDS from initializing, so retain the service defaults on failure
    try:
        addresses: list[str] = [socket.gethostbyname(peer) for peer in peers]
    except OSError as error:
        logging.getLogger(__name__).warning(
            "Keeping inherited Falcon discovery for %s (%s)", peers, error
        )
        return {}

    # Explicitly clear inherited peers for a local-only child
    return {
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
        "ROS_STATIC_PEERS": ";".join(addresses),
    }
